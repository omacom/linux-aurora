// SPDX-License-Identifier: GPL-2.0 OR BSD-2-Clause
/*
 * KUnit tests for the Type-C mux decisions of the Apple Type-C PHY driver.
 * This file is included from atc.c so that it can test static functions.
 */

#include <kunit/device.h>
#include <kunit/of.h>
#include <kunit/static_stub.h>
#include <kunit/test.h>

static struct apple_atcphy *atcphy_test_alloc(struct kunit *test, bool fixed_usb2)
{
	struct apple_atcphy *atcphy;

	atcphy = kunit_kzalloc(test, sizeof(*atcphy), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, atcphy);
	atcphy->hw = &atcphy_hw_t8103;
	atcphy->fixed_usb2 = fixed_usb2;
	atcphy->mode = APPLE_ATCPHY_MODE_USB3_DP;
	atcphy->pipe_state = ATCPHY_PIPEHANDLER_STATE_USB3;
	atcphy->host_active = fixed_usb2;

	return atcphy;
}

/* The mode lookup reports unsupported states against the PHY device */
static struct apple_atcphy *atcphy_test_alloc_dev(struct kunit *test, bool fixed_usb2)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc(test, fixed_usb2);

	atcphy->dev = kunit_device_register(test, "atcphy-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, atcphy->dev);

	return atcphy;
}

static void atcphy_test_target_mode(struct kunit *test)
{
	struct typec_altmode dp = { .svid = USB_TYPEC_DP_SID };
	struct typec_mux_state state = {};
	struct apple_atcphy *atcphy = atcphy_test_alloc_dev(test, false);

	state.mode = TYPEC_STATE_SAFE;
	KUNIT_EXPECT_EQ(test, atcphy_typec_target_mode(atcphy, &state), APPLE_ATCPHY_MODE_OFF);

	state.mode = TYPEC_STATE_USB;
	KUNIT_EXPECT_EQ(test, atcphy_typec_target_mode(atcphy, &state), APPLE_ATCPHY_MODE_USB3);

	state.alt = &dp;
	state.mode = TYPEC_DP_STATE_C;
	KUNIT_EXPECT_EQ(test, atcphy_typec_target_mode(atcphy, &state), APPLE_ATCPHY_MODE_DP);
	state.mode = TYPEC_DP_STATE_D;
	KUNIT_EXPECT_EQ(test, atcphy_typec_target_mode(atcphy, &state),
			APPLE_ATCPHY_MODE_USB3_DP);
	state.mode = TYPEC_DP_STATE_E;
	KUNIT_EXPECT_EQ(test, atcphy_typec_target_mode(atcphy, &state), APPLE_ATCPHY_MODE_DP);
	state.mode = TYPEC_DP_STATE_A;
	KUNIT_EXPECT_EQ(test, atcphy_typec_target_mode(atcphy, &state), APPLE_ATCPHY_MODE_OFF);
}

/* A port behind a fixed hub keeps USB2 for its hub whenever a mode turns the PHY off */
static void atcphy_test_target_mode_fixed_hub(struct kunit *test)
{
	struct typec_altmode dp = { .svid = USB_TYPEC_DP_SID };
	struct typec_mux_state state = {};
	struct apple_atcphy *atcphy = atcphy_test_alloc_dev(test, true);

	state.mode = TYPEC_STATE_SAFE;
	KUNIT_EXPECT_EQ(test, atcphy_typec_target_mode(atcphy, &state), APPLE_ATCPHY_MODE_USB2);

	state.alt = &dp;
	state.mode = TYPEC_DP_STATE_A;
	KUNIT_EXPECT_EQ(test, atcphy_typec_target_mode(atcphy, &state), APPLE_ATCPHY_MODE_USB2);
	state.mode = TYPEC_DP_STATE_D;
	KUNIT_EXPECT_EQ(test, atcphy_typec_target_mode(atcphy, &state),
			APPLE_ATCPHY_MODE_USB3_DP);
}

static void atcphy_test_target_mode_t8132(struct kunit *test)
{
	struct typec_altmode dp = { .svid = USB_TYPEC_DP_SID };
	struct typec_mux_state state = { .mode = TYPEC_STATE_USB };
	struct apple_atcphy *atcphy = atcphy_test_alloc_dev(test, false);

	atcphy->hw = &atcphy_hw_t8132;
	KUNIT_EXPECT_EQ(test, atcphy_typec_target_mode(atcphy, &state), APPLE_ATCPHY_MODE_USB2);
	state.alt = &dp;
	state.mode = TYPEC_DP_STATE_D;
	KUNIT_EXPECT_EQ(test, atcphy_typec_target_mode(atcphy, &state), APPLE_ATCPHY_MODE_USB2);
	/* No DisplayPort-only lanes: the USB2 beside them still runs. */
	state.mode = TYPEC_DP_STATE_C;
	KUNIT_EXPECT_EQ(test, atcphy_typec_target_mode(atcphy, &state), APPLE_ATCPHY_MODE_USB2);
	state.mode = TYPEC_DP_STATE_E;
	KUNIT_EXPECT_EQ(test, atcphy_typec_target_mode(atcphy, &state), APPLE_ATCPHY_MODE_USB2);
	/* SuperSpeed without the DP calibration: pin assignment D runs USB3. */
	atcphy->t8132_ss = true;
	atcphy->ss_tunables = true;
	state.mode = TYPEC_DP_STATE_D;
	KUNIT_EXPECT_EQ(test, atcphy_typec_target_mode(atcphy, &state), APPLE_ATCPHY_MODE_USB3);
	state.mode = TYPEC_DP_STATE_C;
	KUNIT_EXPECT_EQ(test, atcphy_typec_target_mode(atcphy, &state), APPLE_ATCPHY_MODE_USB2);
	state.alt = NULL;
	state.mode = TYPEC_STATE_SAFE;
	KUNIT_EXPECT_EQ(test, atcphy_typec_target_mode(atcphy, &state), APPLE_ATCPHY_MODE_OFF);
}

/*
 * No SuperSpeed device mode (T8132): a device role keeps the lanes on USB2
 * while preserving the partner's requested mode.
 */
static void atcphy_test_t8132_device_role_usb2(struct kunit *test)
{
	struct typec_altmode dp = { .svid = USB_TYPEC_DP_SID };
	struct typec_mux_state state = { .mode = TYPEC_STATE_USB };
	struct apple_atcphy *atcphy = atcphy_test_alloc_dev(test, false);

	atcphy->hw = &atcphy_hw_t8132;
	atcphy->t8132_ss = true;
	atcphy->ss_tunables = true;
	atcphy->t8132_dp_alt = true;
	KUNIT_EXPECT_EQ(test, atcphy_usb2_device_mode(APPLE_ATCPHY_MODE_USB3),
			APPLE_ATCPHY_MODE_USB2);
	KUNIT_EXPECT_EQ(test, atcphy_usb2_device_mode(APPLE_ATCPHY_MODE_USB3_DP),
			APPLE_ATCPHY_MODE_USB2);
	KUNIT_EXPECT_EQ(test, atcphy_usb2_device_mode(APPLE_ATCPHY_MODE_DP),
			APPLE_ATCPHY_MODE_DP);
	KUNIT_EXPECT_EQ(test, atcphy_usb2_device_mode(APPLE_ATCPHY_MODE_USB2),
			APPLE_ATCPHY_MODE_USB2);
	KUNIT_EXPECT_EQ(test, atcphy_usb2_device_mode(APPLE_ATCPHY_MODE_OFF),
			APPLE_ATCPHY_MODE_OFF);

	/* Target mode preserves the partner's request so a host swap can restore SuperSpeed. */
	atcphy->usb2_device = true;
	KUNIT_EXPECT_EQ(test, atcphy_typec_target_mode(atcphy, &state), APPLE_ATCPHY_MODE_USB3);
	atcphy->mode = APPLE_ATCPHY_MODE_USB2;
	KUNIT_EXPECT_TRUE(test, atcphy_mux_in_mode(atcphy, APPLE_ATCPHY_MODE_USB3));
	KUNIT_EXPECT_TRUE(test, atcphy_mux_in_mode(atcphy, APPLE_ATCPHY_MODE_USB3_DP));
	KUNIT_EXPECT_FALSE(test, atcphy_mux_in_mode(atcphy, APPLE_ATCPHY_MODE_OFF));
	atcphy->usb2_device = false;
	KUNIT_EXPECT_FALSE(test, atcphy_mux_in_mode(atcphy, APPLE_ATCPHY_MODE_USB3));

	state.alt = &dp;
	state.mode = TYPEC_DP_STATE_C;
	KUNIT_EXPECT_EQ(test, atcphy_typec_target_mode(atcphy, &state), APPLE_ATCPHY_MODE_DP);
	state.alt = NULL;
	state.mode = TYPEC_STATE_SAFE;
	KUNIT_EXPECT_EQ(test, atcphy_typec_target_mode(atcphy, &state), APPLE_ATCPHY_MODE_OFF);
}

/* .validate tells dwc3-apple whether the USB3 PHY can carry a SuperSpeed device. */
static void atcphy_test_usb3_validate_device(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_dev(test, false);
	struct phy *phy = kunit_kzalloc(test, sizeof(*phy), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, phy);
	dev_set_drvdata(&phy->dev, atcphy);
	atcphy->hw = &atcphy_hw_t8132;
	KUNIT_EXPECT_EQ(test, atcphy_usb3_validate(phy, PHY_MODE_USB_HOST, 0, NULL), 0);
	KUNIT_EXPECT_EQ(test, atcphy_usb3_validate(phy, PHY_MODE_USB_DEVICE, 0, NULL), -EOPNOTSUPP);
	atcphy->hw = &atcphy_hw_t8122;
	KUNIT_EXPECT_EQ(test, atcphy_usb3_validate(phy, PHY_MODE_USB_HOST, 0, NULL), 0);
	KUNIT_EXPECT_EQ(test, atcphy_usb3_validate(phy, PHY_MODE_USB_DEVICE, 0, NULL), -EOPNOTSUPP);
	atcphy->hw = &atcphy_hw_t8103;
	KUNIT_EXPECT_EQ(test, atcphy_usb3_validate(phy, PHY_MODE_USB_HOST, 0, NULL), 0);
	KUNIT_EXPECT_EQ(test, atcphy_usb3_validate(phy, PHY_MODE_USB_DEVICE, 0, NULL), -EOPNOTSUPP);
	atcphy->hw = &atcphy_hw_t6030;
	KUNIT_EXPECT_EQ(test, atcphy_usb3_validate(phy, PHY_MODE_USB_DEVICE, 0, NULL), 0);
	KUNIT_EXPECT_EQ(test, atcphy_usb3_validate(phy, PHY_MODE_DP, 0, NULL), -EOPNOTSUPP);
}

/* Without the CIO calibration, a T8132 port serves a USB4 or TBT partner's USB2 */
static void atcphy_test_target_mode_t8132_cio(struct kunit *test)
{
	struct typec_altmode tbt = { .svid = USB_TYPEC_TBT_SID };
	struct enter_usb_data eusb = {
		.eudo = FIELD_PREP(EUDO_USB_MODE_MASK, EUDO_USB_MODE_USB4),
	};
	struct typec_mux_state state = { .mode = TYPEC_MODE_USB4, .data = &eusb };
	struct apple_atcphy *atcphy = atcphy_test_alloc_dev(test, false);

	atcphy->hw = &atcphy_hw_t8132;
	KUNIT_EXPECT_EQ(test, atcphy_typec_target_mode(atcphy, &state), APPLE_ATCPHY_MODE_USB2);
	state.alt = &tbt;
	state.mode = TYPEC_TBT_MODE;
	state.data = NULL;
	KUNIT_EXPECT_EQ(test, atcphy_typec_target_mode(atcphy, &state), APPLE_ATCPHY_MODE_USB2);
	/* The same on a SuperSpeed port. */
	atcphy->t8132_ss = true;
	atcphy->ss_tunables = true;
	KUNIT_EXPECT_EQ(test, atcphy_typec_target_mode(atcphy, &state), APPLE_ATCPHY_MODE_USB2);
	state.alt = NULL;
	state.mode = TYPEC_MODE_USB4;
	state.data = &eusb;
	KUNIT_EXPECT_EQ(test, atcphy_typec_target_mode(atcphy, &state), APPLE_ATCPHY_MODE_USB2);

	/* With the calibration, the link itself is served. */
	atcphy->cio_tunables = true;
	KUNIT_EXPECT_EQ(test, atcphy_typec_target_mode(atcphy, &state), APPLE_ATCPHY_MODE_USB4);
	state.alt = &tbt;
	state.mode = TYPEC_TBT_MODE;
	state.data = NULL;
	KUNIT_EXPECT_EQ(test, atcphy_typec_target_mode(atcphy, &state), APPLE_ATCPHY_MODE_TBT);
}

static void atcphy_test_noop_same_mode(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc(test, true);

	/* A DisplayPort HPD or status update keeps the pin assignment */
	KUNIT_EXPECT_TRUE(test, atcphy_mux_is_noop(atcphy, APPLE_ATCPHY_MODE_USB3_DP));

	/* The same holds while the controller does not use the USB3 PHY */
	atcphy->host_active = false;
	atcphy->pipe_state = ATCPHY_PIPEHANDLER_STATE_DUMMY;
	KUNIT_EXPECT_TRUE(test, atcphy_mux_is_noop(atcphy, APPLE_ATCPHY_MODE_USB3_DP));

	/* Ports without a fixed hub never route the PIPE from the mux */
	atcphy = atcphy_test_alloc(test, false);
	atcphy->pipe_state = ATCPHY_PIPEHANDLER_STATE_DUMMY;
	atcphy->pipe_pending = true;
	KUNIT_EXPECT_TRUE(test, atcphy_mux_is_noop(atcphy, APPLE_ATCPHY_MODE_USB3_DP));

	/* A mode without USB3 leaves the SuperSpeed port off */
	atcphy = atcphy_test_alloc(test, true);
	atcphy->mode = APPLE_ATCPHY_MODE_DP;
	atcphy->pipe_state = ATCPHY_PIPEHANDLER_STATE_DUMMY;
	atcphy->usb3_port_off = true;
	KUNIT_EXPECT_TRUE(test, atcphy_mux_is_noop(atcphy, APPLE_ATCPHY_MODE_DP));
}

static void atcphy_test_noop_needs_work(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc(test, true);

	/* A new pin assignment or the safe state rebuild the lanes */
	KUNIT_EXPECT_FALSE(test, atcphy_mux_is_noop(atcphy, APPLE_ATCPHY_MODE_DP));
	KUNIT_EXPECT_FALSE(test, atcphy_mux_is_noop(atcphy, APPLE_ATCPHY_MODE_USB2));

	/* So does a failed transition or an orientation change */
	atcphy->mode_dirty = true;
	KUNIT_EXPECT_FALSE(test, atcphy_mux_is_noop(atcphy, APPLE_ATCPHY_MODE_USB3_DP));
	atcphy->mode_dirty = false;

	/* A running controller is still owed its USB3 backend */
	atcphy->pipe_state = ATCPHY_PIPEHANDLER_STATE_DUMMY;
	KUNIT_EXPECT_FALSE(test, atcphy_mux_is_noop(atcphy, APPLE_ATCPHY_MODE_USB3_DP));

	/* or a handoff that has not completed */
	atcphy->pipe_state = ATCPHY_PIPEHANDLER_STATE_USB3;
	atcphy->pipe_pending = true;
	KUNIT_EXPECT_FALSE(test, atcphy_mux_is_noop(atcphy, APPLE_ATCPHY_MODE_USB3_DP));
	atcphy->pipe_pending = false;

	/* or its SuperSpeed port, still off since the last handoff */
	atcphy->usb3_port_off = true;
	KUNIT_EXPECT_FALSE(test, atcphy_mux_is_noop(atcphy, APPLE_ATCPHY_MODE_USB3_DP));
}

/* The controller's SuperSpeed port only runs on a completed USB3 route */
static void atcphy_test_usb3_port_ready(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc(test, true);

	KUNIT_EXPECT_TRUE(test, atcphy_usb3_port_ready(atcphy));

	atcphy->mode_dirty = true;
	KUNIT_EXPECT_FALSE(test, atcphy_usb3_port_ready(atcphy));
	atcphy->mode_dirty = false;

	atcphy->pipe_pending = true;
	KUNIT_EXPECT_FALSE(test, atcphy_usb3_port_ready(atcphy));
	atcphy->pipe_pending = false;

	atcphy->pipe_state = ATCPHY_PIPEHANDLER_STATE_DUMMY;
	KUNIT_EXPECT_FALSE(test, atcphy_usb3_port_ready(atcphy));
	atcphy->pipe_state = ATCPHY_PIPEHANDLER_STATE_USB3;

	atcphy->host_active = false;
	KUNIT_EXPECT_FALSE(test, atcphy_usb3_port_ready(atcphy));

	/* A Type-C port's controller is never handled here */
	atcphy = atcphy_test_alloc(test, false);
	atcphy->host_active = true;
	KUNIT_EXPECT_FALSE(test, atcphy_usb3_port_ready(atcphy));
}

static void atcphy_test_cancel_port_work(void *data)
{
	struct apple_atcphy *atcphy = data;

	cancel_delayed_work_sync(&atcphy->usb3_port_work);
	cancel_delayed_work_sync(&atcphy->pipe_retry_work);
}

/*
 * A J700-style PHY behind a fixed hub, in DisplayPort + USB3 with the PIPE on
 * USB3 for a running host, but without a device tree node. A mux update that
 * goes for the USB3 root hub then fails with -ENODEV at the controller lookup,
 * before any register access, which tells the two paths apart.
 */
static struct apple_atcphy *atcphy_test_alloc_fixed_hub(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_dev(test, true);
	int ret;

	INIT_DELAYED_WORK(&atcphy->usb3_port_work, atcphy_usb3_port_work);
	INIT_DELAYED_WORK(&atcphy->pipe_retry_work, atcphy_pipe_retry_work);
	ret = kunit_add_action_or_reset(test, atcphy_test_cancel_port_work, atcphy);
	KUNIT_ASSERT_EQ(test, ret, 0);

	atcphy->hw = &atcphy_hw_t8140;
	/* The lane and DisplayPort tunables a J700 has */
	atcphy->ss_tunables = true;
	atcphy->dp_tunables = true;
	mutex_init(&atcphy->lock);

	return atcphy;
}

static const struct typec_altmode atcphy_test_dp = { .svid = USB_TYPEC_DP_SID };

static int atcphy_test_update_dp(struct apple_atcphy *atcphy, unsigned long pin)
{
	struct typec_mux_state state = {
		.alt = (struct typec_altmode *)&atcphy_test_dp,
		.mode = pin,
	};

	return atcphy_mux_update(atcphy, &state);
}

static void atcphy_test_update_skips_usb(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_fixed_hub(test);

	/* An HPD or status update with the same pin assignment */
	KUNIT_EXPECT_EQ(test, atcphy_test_update_dp(atcphy, TYPEC_DP_STATE_D), 0);
	KUNIT_EXPECT_EQ(test, atcphy->mode, APPLE_ATCPHY_MODE_USB3_DP);
	KUNIT_EXPECT_FALSE(test, atcphy->mode_dirty);

	/* The orientation the lanes already use */
	KUNIT_EXPECT_EQ(test, atcphy_set_orientation(atcphy, TYPEC_ORIENTATION_NORMAL), 0);
	KUNIT_EXPECT_EQ(test, atcphy_test_update_dp(atcphy, TYPEC_DP_STATE_D), 0);
}

static void atcphy_test_update_takes_usb(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_fixed_hub(test);

	/* A new pin assignment */
	KUNIT_EXPECT_EQ(test, atcphy_test_update_dp(atcphy, TYPEC_DP_STATE_C), -ENODEV);
	KUNIT_EXPECT_EQ(test, atcphy->mode, APPLE_ATCPHY_MODE_USB3_DP);

	/* A PIPE handoff that has not completed */
	atcphy->pipe_pending = true;
	KUNIT_EXPECT_EQ(test, atcphy_test_update_dp(atcphy, TYPEC_DP_STATE_D), -ENODEV);
	atcphy->pipe_pending = false;

	/* A running host whose PIPE is not on the USB3 backend */
	atcphy->pipe_state = ATCPHY_PIPEHANDLER_STATE_DUMMY;
	KUNIT_EXPECT_EQ(test, atcphy_test_update_dp(atcphy, TYPEC_DP_STATE_D), -ENODEV);
	atcphy->pipe_state = ATCPHY_PIPEHANDLER_STATE_USB3;

	/* A cable flip moves the USB3 and DisplayPort lanes */
	KUNIT_EXPECT_EQ(test, atcphy_set_orientation(atcphy, TYPEC_ORIENTATION_REVERSE), 0);
	KUNIT_EXPECT_TRUE(test, atcphy->mode_dirty);
	KUNIT_EXPECT_EQ(test, atcphy_test_update_dp(atcphy, TYPEC_DP_STATE_D), -ENODEV);
}

/*
 * The steps of a mux update on a fixed-hub port, recorded by static stubs
 * for the USB side and for the locked mode change: g(et the root hub),
 * 0 (SuperSpeed port off), m(ode change) and 1 (SuperSpeed port on).
 */
struct atcphy_test_steps {
	char log[16];
	int pm_get_ret;
	int port_off_ret;
	int port_on_ret;
	int mode_ret;
	bool mode_port_on;
};

static struct atcphy_test_steps *atcphy_test_steps(void)
{
	return kunit_get_current_test()->priv;
}

static void atcphy_test_step(char step)
{
	struct atcphy_test_steps *steps = atcphy_test_steps();
	size_t len = strlen(steps->log);

	if (len < sizeof(steps->log) - 1)
		steps->log[len] = step;
}

static int atcphy_test_pm_get(struct apple_atcphy *atcphy, struct atcphy_usb3_pm *pm)
{
	atcphy_test_step('g');
	return atcphy_test_steps()->pm_get_ret;
}

static int atcphy_test_port_off(struct apple_atcphy *atcphy, struct atcphy_usb3_pm *pm)
{
	atcphy_test_step('0');
	return atcphy_test_steps()->port_off_ret;
}

static int atcphy_test_port_on(struct apple_atcphy *atcphy, struct atcphy_usb3_pm *pm)
{
	atcphy_test_step('1');
	return atcphy_test_steps()->port_on_ret;
}

static int atcphy_test_mode(struct apple_atcphy *atcphy, enum atcphy_mode target_mode,
			    bool *port_on)
{
	atcphy_test_step('m');
	*port_on = atcphy_test_steps()->mode_port_on;
	return atcphy_test_steps()->mode_ret;
}

/* Retries stay queued until a test runs them, in its own context. */
static unsigned long atcphy_test_retry_delay(unsigned int retry)
{
	return MAX_JIFFY_OFFSET;
}

static bool atcphy_test_run_retry(struct apple_atcphy *atcphy)
{
	if (!cancel_delayed_work_sync(&atcphy->usb3_port_work))
		return false;
	atcphy_usb3_port_work(&atcphy->usb3_port_work.work);
	return true;
}

static struct atcphy_test_steps *atcphy_test_stub_steps(struct kunit *test)
{
	struct atcphy_test_steps *steps = kunit_kzalloc(test, sizeof(*steps), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, steps);
	test->priv = steps;
	kunit_activate_static_stub(test, atcphy_usb3_pm_get, atcphy_test_pm_get);
	kunit_activate_static_stub(test, atcphy_usb3_port_off, atcphy_test_port_off);
	kunit_activate_static_stub(test, atcphy_usb3_port_on, atcphy_test_port_on);
	kunit_activate_static_stub(test, atcphy_mux_set_locked, atcphy_test_mode);
	kunit_activate_static_stub(test, atcphy_usb3_port_retry_delay, atcphy_test_retry_delay);

	return steps;
}

/* The SuperSpeed port goes down before the PHY changes and comes back after it */
static void atcphy_test_update_port_order(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_fixed_hub(test);
	struct atcphy_test_steps *steps = atcphy_test_stub_steps(test);

	/* A new pin assignment with USB3 routed again */
	steps->mode_port_on = true;
	KUNIT_EXPECT_EQ(test, atcphy_test_update_dp(atcphy, TYPEC_DP_STATE_C), 0);
	KUNIT_EXPECT_STREQ(test, steps->log, "g0m1");
	KUNIT_EXPECT_FALSE(test, atcphy->usb3_port_off);

	/* An update keeping the mode touches neither */
	memset(steps->log, 0, sizeof(steps->log));
	KUNIT_EXPECT_EQ(test, atcphy_test_update_dp(atcphy, TYPEC_DP_STATE_D), 0);
	KUNIT_EXPECT_STREQ(test, steps->log, "");

	/* A mode without USB3: the port stays down */
	steps->mode_port_on = false;
	KUNIT_EXPECT_EQ(test, atcphy_test_update_dp(atcphy, TYPEC_DP_STATE_C), 0);
	KUNIT_EXPECT_STREQ(test, steps->log, "g0m");
	KUNIT_EXPECT_TRUE(test, atcphy->usb3_port_off);
}

/* No PIPE or lane work unless the port went down, and no port up after a failure */
static void atcphy_test_update_port_failure(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_fixed_hub(test);
	struct atcphy_test_steps *steps = atcphy_test_stub_steps(test);

	steps->port_off_ret = -EPIPE;
	KUNIT_EXPECT_EQ(test, atcphy_test_update_dp(atcphy, TYPEC_DP_STATE_C), -EPIPE);
	KUNIT_EXPECT_STREQ(test, steps->log, "g0");

	memset(steps->log, 0, sizeof(steps->log));
	steps->port_off_ret = 0;
	steps->mode_ret = -ETIMEDOUT;
	KUNIT_EXPECT_EQ(test, atcphy_test_update_dp(atcphy, TYPEC_DP_STATE_C), -ETIMEDOUT);
	KUNIT_EXPECT_STREQ(test, steps->log, "g0m");

	/* A change refused before it touched the USB3 route brings the port back */
	memset(steps->log, 0, sizeof(steps->log));
	steps->mode_ret = -EOPNOTSUPP;
	steps->mode_port_on = true;
	KUNIT_EXPECT_EQ(test, atcphy_test_update_dp(atcphy, TYPEC_DP_STATE_C), -EOPNOTSUPP);
	KUNIT_EXPECT_STREQ(test, steps->log, "g0m1");

	/* and if that fails, the Type-C core must not take the refusal for success */
	memset(steps->log, 0, sizeof(steps->log));
	steps->port_on_ret = -ENOMEM;
	KUNIT_EXPECT_EQ(test, atcphy_test_update_dp(atcphy, TYPEC_DP_STATE_C), -ENOMEM);
	KUNIT_EXPECT_STREQ(test, steps->log, "g0m1");
	steps->port_on_ret = 0;

	/* A hub that cannot switch the port is no success the Type-C core skips */
	memset(steps->log, 0, sizeof(steps->log));
	steps->port_off_ret = -EOPNOTSUPP;
	KUNIT_EXPECT_EQ(test, atcphy_test_update_dp(atcphy, TYPEC_DP_STATE_C), -ENODEV);
	KUNIT_EXPECT_STREQ(test, steps->log, "g0");
}

/* A port owed only its power is brought up, and USB alone never fails the display */
static void atcphy_test_update_port_owed(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_fixed_hub(test);
	struct atcphy_test_steps *steps = atcphy_test_stub_steps(test);

	atcphy->usb3_port_off = true;

	/* An update keeping the pin assignment */
	steps->mode_port_on = true;
	KUNIT_EXPECT_EQ(test, atcphy_test_update_dp(atcphy, TYPEC_DP_STATE_D), 0);
	KUNIT_EXPECT_STREQ(test, steps->log, "g0m1");
	KUNIT_EXPECT_FALSE(test, atcphy->usb3_port_off);
	atcphy->usb3_port_off = true;

	/* The same, with the root hub gone */
	memset(steps->log, 0, sizeof(steps->log));
	steps->pm_get_ret = -ENODEV;
	KUNIT_EXPECT_EQ(test, atcphy_test_update_dp(atcphy, TYPEC_DP_STATE_D), 0);
	KUNIT_EXPECT_STREQ(test, steps->log, "g");

	/* or failing to take the port down */
	memset(steps->log, 0, sizeof(steps->log));
	steps->pm_get_ret = 0;
	steps->port_off_ret = -EPIPE;
	KUNIT_EXPECT_EQ(test, atcphy_test_update_dp(atcphy, TYPEC_DP_STATE_D), 0);
	KUNIT_EXPECT_STREQ(test, steps->log, "g0");

	/* A new pin assignment still needs the USB side */
	memset(steps->log, 0, sizeof(steps->log));
	steps->pm_get_ret = -ENODEV;
	KUNIT_EXPECT_EQ(test, atcphy_test_update_dp(atcphy, TYPEC_DP_STATE_C), -ENODEV);
	KUNIT_EXPECT_STREQ(test, steps->log, "g");

	/* A failed mode change is no USB failure */
	memset(steps->log, 0, sizeof(steps->log));
	steps->pm_get_ret = 0;
	steps->port_off_ret = 0;
	steps->mode_ret = -EIO;
	steps->mode_port_on = false;
	KUNIT_EXPECT_EQ(test, atcphy_test_update_dp(atcphy, TYPEC_DP_STATE_D), -EIO);
	KUNIT_EXPECT_STREQ(test, steps->log, "g0m");
}

/* A power-on owed after a USB failure is retried, while it is owed, a few times */
static void atcphy_test_update_port_retry(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_fixed_hub(test);
	struct atcphy_test_steps *steps = atcphy_test_stub_steps(test);
	unsigned int i;

	atcphy->usb3_port_off = true;
	steps->mode_port_on = true;

	/* Out of memory for the hub request: the update keeps the display */
	steps->port_on_ret = -ENOMEM;
	KUNIT_EXPECT_EQ(test, atcphy_test_update_dp(atcphy, TYPEC_DP_STATE_D), 0);
	KUNIT_EXPECT_STREQ(test, steps->log, "g0m1");

	/* and with no further Type-C event, the retry brings the port up */
	memset(steps->log, 0, sizeof(steps->log));
	steps->port_on_ret = 0;
	KUNIT_EXPECT_TRUE(test, atcphy_test_run_retry(atcphy));
	KUNIT_EXPECT_STREQ(test, steps->log, "g1");
	KUNIT_EXPECT_FALSE(test, atcphy->usb3_port_off);
	KUNIT_EXPECT_FALSE(test, atcphy_test_run_retry(atcphy));

	/* A retry finding the host gone leaves the port to the next host */
	atcphy->usb3_port_off = true;
	steps->port_on_ret = -ENOMEM;
	KUNIT_EXPECT_EQ(test, atcphy_test_update_dp(atcphy, TYPEC_DP_STATE_D), 0);
	atcphy->host_active = false;
	memset(steps->log, 0, sizeof(steps->log));
	KUNIT_EXPECT_TRUE(test, atcphy_test_run_retry(atcphy));
	KUNIT_EXPECT_STREQ(test, steps->log, "g");
	KUNIT_EXPECT_FALSE(test, atcphy_test_run_retry(atcphy));
	atcphy->host_active = true;

	/* A port that keeps failing is given up after a few retries */
	memset(steps->log, 0, sizeof(steps->log));
	KUNIT_EXPECT_EQ(test, atcphy_test_update_dp(atcphy, TYPEC_DP_STATE_D), 0);
	for (i = 0; i < ATCPHY_USB3_PORT_RETRIES; i++)
		KUNIT_EXPECT_TRUE(test, atcphy_test_run_retry(atcphy));
	KUNIT_EXPECT_FALSE(test, atcphy_test_run_retry(atcphy));
	KUNIT_EXPECT_STREQ(test, steps->log, "g0m1g1g1g1g1g1");
	KUNIT_EXPECT_TRUE(test, atcphy->usb3_port_off);

	/* A mode change fails on the last step, and is retried from there too */
	memset(steps->log, 0, sizeof(steps->log));
	KUNIT_EXPECT_EQ(test, atcphy_test_update_dp(atcphy, TYPEC_DP_STATE_C), -ENOMEM);
	steps->port_on_ret = 0;
	KUNIT_EXPECT_TRUE(test, atcphy_test_run_retry(atcphy));
	KUNIT_EXPECT_STREQ(test, steps->log, "g0m1g1");
	KUNIT_EXPECT_FALSE(test, atcphy->usb3_port_off);
}

/* Only a power-on still owed is retried, and not once the host is gone */
static void atcphy_test_update_port_unowed(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_fixed_hub(test);
	struct atcphy_test_steps *steps = atcphy_test_stub_steps(test);

	/* No port held off: a root hub not bound yet leaves nothing to retry */
	steps->pm_get_ret = -EAGAIN;
	KUNIT_EXPECT_EQ(test, atcphy_test_update_dp(atcphy, TYPEC_DP_STATE_C), -EAGAIN);
	KUNIT_EXPECT_STREQ(test, steps->log, "g");
	KUNIT_EXPECT_FALSE(test, atcphy_test_run_retry(atcphy));

	/* A port held off behind a root hub not bound yet is retried */
	atcphy->usb3_port_off = true;
	memset(steps->log, 0, sizeof(steps->log));
	KUNIT_EXPECT_EQ(test, atcphy_test_update_dp(atcphy, TYPEC_DP_STATE_D), 0);
	KUNIT_EXPECT_TRUE(test, atcphy_test_run_retry(atcphy));
	KUNIT_EXPECT_STREQ(test, steps->log, "gg");

	/* until the host is gone: the next host powers its port itself */
	steps->pm_get_ret = -ENODEV;
	KUNIT_EXPECT_TRUE(test, atcphy_test_run_retry(atcphy));
	KUNIT_EXPECT_FALSE(test, atcphy_test_run_retry(atcphy));
	KUNIT_EXPECT_STREQ(test, steps->log, "ggg");
	KUNIT_EXPECT_TRUE(test, atcphy->usb3_port_off);

	/* A dead controller fails the power-on itself the same way */
	steps->pm_get_ret = 0;
	steps->mode_port_on = true;
	steps->port_on_ret = -ESHUTDOWN;
	memset(steps->log, 0, sizeof(steps->log));
	KUNIT_EXPECT_EQ(test, atcphy_test_update_dp(atcphy, TYPEC_DP_STATE_D), 0);
	KUNIT_EXPECT_STREQ(test, steps->log, "g0m1");
	KUNIT_EXPECT_FALSE(test, atcphy_test_run_retry(atcphy));
}

/* Post-sleep SuperSpeed reapply runs only when needed and skips unowed retries */
static void atcphy_test_sleep_ss_up(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_fixed_hub(test);
	struct atcphy_test_steps *steps = atcphy_test_stub_steps(test);

	/* Dead sleep state: skip until recovered */
	atcphy->mode = APPLE_ATCPHY_MODE_USB2;
	atcphy->typec_mode = APPLE_ATCPHY_MODE_USB3;
	atcphy->sleep_ss_down = true;
	atcphy->sleep_dead = true;
	atcphy_sleep_ss_up(atcphy);
	KUNIT_EXPECT_TRUE(test, atcphy->sleep_ss_down);
	KUNIT_EXPECT_STREQ(test, steps->log, "");

	/* Fallback to USB2 during restore: second attempt reapplies USB3 */
	atcphy->sleep_dead = false;
	steps->mode_port_on = true;
	atcphy_sleep_ss_up(atcphy);
	KUNIT_EXPECT_FALSE(test, atcphy->sleep_ss_down);
	KUNIT_EXPECT_STREQ(test, steps->log, "g0m1");
	KUNIT_EXPECT_FALSE(test, atcphy->usb3_port_off);
	KUNIT_EXPECT_FALSE(test, atcphy_test_run_retry(atcphy));

	/* Second attempt failing on mode configure does not schedule a USB retry */
	memset(steps->log, 0, sizeof(steps->log));
	atcphy->mode = APPLE_ATCPHY_MODE_USB2;
	atcphy->typec_mode = APPLE_ATCPHY_MODE_USB3;
	atcphy->sleep_ss_down = true;
	steps->mode_port_on = false;
	steps->mode_ret = -ETIMEDOUT;
	atcphy_sleep_ss_up(atcphy);
	KUNIT_EXPECT_FALSE(test, atcphy->sleep_ss_down);
	KUNIT_EXPECT_STREQ(test, steps->log, "g0m");
	KUNIT_EXPECT_FALSE(test, atcphy_test_run_retry(atcphy));

	/* Second attempt failing before taking the port down leaves nothing to retry */
	memset(steps->log, 0, sizeof(steps->log));
	atcphy->usb3_port_off = false;
	atcphy->sleep_ss_down = true;
	steps->mode_ret = 0;
	steps->pm_get_ret = -EAGAIN;
	atcphy_sleep_ss_up(atcphy);
	KUNIT_EXPECT_FALSE(test, atcphy->sleep_ss_down);
	KUNIT_EXPECT_STREQ(test, steps->log, "g");
	KUNIT_EXPECT_FALSE(test, atcphy_test_run_retry(atcphy));

	/* Already in the target mode with PIPE routed: no mux update needed */
	memset(steps->log, 0, sizeof(steps->log));
	steps->pm_get_ret = 0;
	atcphy->mode = APPLE_ATCPHY_MODE_USB3;
	atcphy->typec_mode = APPLE_ATCPHY_MODE_USB3;
	atcphy->pipe_state = ATCPHY_PIPEHANDLER_STATE_USB3;
	atcphy->sleep_ss_down = true;
	atcphy_sleep_ss_up(atcphy);
	KUNIT_EXPECT_FALSE(test, atcphy->sleep_ss_down);
	KUNIT_EXPECT_STREQ(test, steps->log, "");
}

/* A mode the PHY cannot run is turned down before USB3 goes down for it */
static void atcphy_test_update_unsupported(struct kunit *test)
{
	struct typec_altmode tbt = { .svid = USB_TYPEC_TBT_SID };
	struct typec_mux_state state = { .alt = &tbt, .mode = TYPEC_STATE_MODAL };
	struct apple_atcphy *atcphy = atcphy_test_alloc_fixed_hub(test);
	struct atcphy_test_steps *steps = atcphy_test_stub_steps(test);

	/* Thunderbolt, which this PHY does not have */
	KUNIT_EXPECT_EQ(test, atcphy_mux_update(atcphy, &state), -EOPNOTSUPP);
	KUNIT_EXPECT_STREQ(test, steps->log, "");

	/* DisplayPort without its tunables */
	atcphy->dp_tunables = false;
	KUNIT_EXPECT_EQ(test, atcphy_test_update_dp(atcphy, TYPEC_DP_STATE_C), -EOPNOTSUPP);
	KUNIT_EXPECT_STREQ(test, steps->log, "");
	KUNIT_EXPECT_FALSE(test, atcphy->usb3_port_off);
}

/* The locked mode change as it reports the port: up once the PHY took it down */
static int atcphy_test_mode_ready(struct apple_atcphy *atcphy, enum atcphy_mode target_mode,
				  bool *port_on)
{
	atcphy_test_step('m');
	*port_on = atcphy->usb3_port_off && atcphy_test_steps()->mode_port_on;
	return atcphy_test_steps()->mode_ret;
}

/* A port that userspace switched off while the PHY had it down stays off */
static void atcphy_test_update_port_taken(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_fixed_hub(test);
	struct atcphy_test_steps *steps = atcphy_test_stub_steps(test);

	kunit_activate_static_stub(test, atcphy_mux_set_locked, atcphy_test_mode_ready);
	steps->mode_port_on = true;

	/* Unplugged, with the port down for the PHY, then disabled through sysfs */
	atcphy->mode = APPLE_ATCPHY_MODE_USB2;
	atcphy->pipe_state = ATCPHY_PIPEHANDLER_STATE_DUMMY;
	atcphy->usb3_port_off = true;

	/* The replug finds the port off for someone else, and leaves it to them */
	steps->port_off_ret = 1;
	KUNIT_EXPECT_EQ(test, atcphy_test_update_dp(atcphy, TYPEC_DP_STATE_D), 0);
	KUNIT_EXPECT_STREQ(test, steps->log, "g0m");
	KUNIT_EXPECT_FALSE(test, atcphy->usb3_port_off);

	/* Disabled while the PHY moved the lanes: nothing is owed afterwards */
	memset(steps->log, 0, sizeof(steps->log));
	steps->port_off_ret = 0;
	steps->port_on_ret = 1;
	KUNIT_EXPECT_EQ(test, atcphy_test_update_dp(atcphy, TYPEC_DP_STATE_C), 0);
	KUNIT_EXPECT_STREQ(test, steps->log, "g0m1");
	KUNIT_EXPECT_FALSE(test, atcphy->usb3_port_off);
}

/* The root hub, once another update that held it has brought the port up again */
static int atcphy_test_pm_get_after_other(struct apple_atcphy *atcphy,
					  struct atcphy_usb3_pm *pm)
{
	atcphy_test_step('g');
	guard(mutex)(&atcphy->lock);
	atcphy->usb3_port_off = false;
	return 0;
}

/* An update that waited for another one doing the same change leaves the port alone */
static void atcphy_test_update_after_other(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_fixed_hub(test);
	struct atcphy_test_steps *steps = atcphy_test_stub_steps(test);

	kunit_activate_static_stub(test, atcphy_usb3_pm_get, atcphy_test_pm_get_after_other);
	steps->mode_port_on = true;

	/* The lanes and the PIPE are in place, the port still owed by the other update */
	atcphy->usb3_port_off = true;
	KUNIT_EXPECT_EQ(test, atcphy_test_update_dp(atcphy, TYPEC_DP_STATE_D), 0);
	KUNIT_EXPECT_STREQ(test, steps->log, "g");
	KUNIT_EXPECT_FALSE(test, atcphy->usb3_port_off);
	KUNIT_EXPECT_EQ(test, atcphy->typec_mode, APPLE_ATCPHY_MODE_USB3_DP);
}

/*
 * Zeroed memory in place of the core, PIPE handler and USB2 PHY registers:
 * enough to park the PIPE and power the PHY off, with a PIPE lock request
 * that is never acknowledged.
 */
static void atcphy_test_fake_regs(struct kunit *test, struct apple_atcphy *atcphy)
{
	void *core = kunit_kzalloc(test, ATCPHY_MISC + 4, GFP_KERNEL);
	void *pipehandler = kunit_kzalloc(test, PIPEHANDLER_NONSELECTED_OVERRIDE + 4, GFP_KERNEL);
	void *usb2phy = kunit_kzalloc(test, USB2PHY_MISCTUNE + 4, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, core);
	KUNIT_ASSERT_NOT_NULL(test, pipehandler);
	KUNIT_ASSERT_NOT_NULL(test, usb2phy);
	atcphy->regs.core = (__force void __iomem *)core;
	atcphy->regs.pipehandler = (__force void __iomem *)pipehandler;
	atcphy->regs.usb2phy = (__force void __iomem *)usb2phy;
}

/* The locked mode change reports a port that can come up again */
static void atcphy_test_set_port_on(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_fixed_hub(test);
	bool port_on = true;

	/* The port was not taken down */
	KUNIT_EXPECT_EQ(test, atcphy_mux_set_locked(atcphy, APPLE_ATCPHY_MODE_USB3_DP, &port_on),
			0);
	KUNIT_EXPECT_FALSE(test, port_on);

	/* The port is down and the PIPE already on the USB3 backend */
	atcphy->usb3_port_off = true;
	KUNIT_EXPECT_EQ(test, atcphy_mux_set_locked(atcphy, APPLE_ATCPHY_MODE_USB3_DP, &port_on),
			0);
	KUNIT_EXPECT_TRUE(test, port_on);

	/* A change that failed, here an unplug whose PIPE lock was refused */
	atcphy_test_fake_regs(test, atcphy);
	KUNIT_EXPECT_EQ(test, atcphy_mux_set_locked(atcphy, APPLE_ATCPHY_MODE_USB2, &port_on),
			-ETIMEDOUT);
	KUNIT_EXPECT_TRUE(test, atcphy->mode_dirty);
	KUNIT_EXPECT_FALSE(test, port_on);
}

/* A host that starts up powers its SuperSpeed port on itself */
static void atcphy_test_host_start(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_fixed_hub(test);
	struct phy *phy = kunit_kzalloc(test, sizeof(*phy), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, phy);
	phy_set_drvdata(phy, atcphy);
	atcphy->usb3_port_off = true;

	KUNIT_EXPECT_EQ(test, atcphy_usb3_set_mode(phy, PHY_MODE_USB_HOST, 0), 0);
	KUNIT_EXPECT_FALSE(test, atcphy->usb3_port_off);
	KUNIT_EXPECT_TRUE(test, atcphy_mux_is_noop(atcphy, APPLE_ATCPHY_MODE_USB3_DP));
}

/* A fixed-hub PHY whose USB3 handoff failed while the host was up */
static struct apple_atcphy *atcphy_test_alloc_failed_handoff(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_fixed_hub(test);

	atcphy_test_fake_regs(test, atcphy);
	atcphy->pipe_pending = true;
	atcphy->usb3_port_off = true;

	/* The running host has to acknowledge the PIPE lock */
	scoped_guard(mutex, &atcphy->lock)
		KUNIT_EXPECT_EQ(test, atcphy_park_pipehandler(atcphy, false), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, atcphy->pipe_state, ATCPHY_PIPEHANDLER_STATE_USB3);
	KUNIT_EXPECT_TRUE(test, atcphy->pipe_pending);

	return atcphy;
}

static int atcphy_test_count_refused_lock(struct apple_atcphy *atcphy);

/* Once dwc3 has stopped, its USB3 PHY power-off parks the PIPE without one */
static void atcphy_test_stopped_power_off_common(struct kunit *test, bool dp)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_failed_handoff(test);
	struct phy *phy = kunit_kzalloc(test, sizeof(*phy), GFP_KERNEL);
	unsigned int requests = 0;

	KUNIT_ASSERT_NOT_NULL(test, phy);
	phy_set_drvdata(phy, atcphy);
	if (dp) {
		atcphy->typec_mode = APPLE_ATCPHY_MODE_USB3_DP;
	} else {
		atcphy->mode = APPLE_ATCPHY_MODE_USB3;
		atcphy->typec_mode = APPLE_ATCPHY_MODE_USB3;
	}

	/* The stopped controller can't acknowledge a lock, so none is asked for. */
	test->priv = &requests;
	kunit_activate_static_stub(test, atcphy_pipehandler_lock, atcphy_test_count_refused_lock);
	KUNIT_EXPECT_EQ(test, atcphy_usb3_power_off(phy), 0);
	KUNIT_EXPECT_EQ(test, requests, 0U);
	KUNIT_EXPECT_EQ(test, atcphy->pipe_state, ATCPHY_PIPEHANDLER_STATE_DUMMY);
	KUNIT_EXPECT_FALSE(test, atcphy->pipe_pending);
	KUNIT_EXPECT_EQ(test, atcphy->mode,
			dp ? APPLE_ATCPHY_MODE_USB3_DP : APPLE_ATCPHY_MODE_OFF);
	KUNIT_EXPECT_FALSE(test, atcphy->host_active);
	KUNIT_EXPECT_FALSE(test, atcphy->usb3_port_off);
}

static void atcphy_test_stopped_power_off(struct kunit *test)
{
	atcphy_test_stopped_power_off_common(test, false);
}

/* USB shutdown must leave an active DisplayPort link powered. */
static void atcphy_test_stopped_power_off_dp(struct kunit *test)
{
	atcphy_test_stopped_power_off_common(test, true);
}

/* and so does the reset that dwc3 asserts once it has stopped */
static void atcphy_test_stopped_reset(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_failed_handoff(test);
	u32 aon;

	KUNIT_EXPECT_EQ(test, atcphy_dwc3_reset_assert(&atcphy->rcdev, 0), 0);
	KUNIT_EXPECT_EQ(test, atcphy->pipe_state, ATCPHY_PIPEHANDLER_STATE_DUMMY);
	KUNIT_EXPECT_FALSE(test, atcphy->pipe_pending);
	KUNIT_EXPECT_FALSE(test, atcphy->host_active);
	KUNIT_EXPECT_FALSE(test, atcphy->usb3_port_off);
	aon = readl(atcphy->regs.pipehandler + PIPEHANDLER_AON_GEN);
	KUNIT_EXPECT_TRUE(test, aon & PIPEHANDLER_AON_GEN_DWC3_FORCE_CLAMP_EN);
	KUNIT_EXPECT_FALSE(test, aon & PIPEHANDLER_AON_GEN_DWC3_RESET_N);
}

static int atcphy_test_count_refused_lock(struct apple_atcphy *atcphy)
{
	unsigned int *requests = kunit_get_current_test()->priv;

	(*requests)++;
	return -ETIMEDOUT;
}

static struct apple_atcphy *atcphy_test_alloc_legacy_pipe(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_dev(test, false);
	void *lpdptx = kunit_kzalloc(test, LPDPTX_AUX_CONTROL + 4, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, lpdptx);
	mutex_init(&atcphy->lock);
	atcphy_test_fake_regs(test, atcphy);
	atcphy->regs.lpdptx = (__force void __iomem *)lpdptx;
	atcphy->host_active = true;
	kunit_activate_static_stub(test, atcphy_pipehandler_lock,
				   atcphy_test_count_refused_lock);

	return atcphy;
}

/* Ordinary M1/M2 ports have no PIPE ACK clock once xHCI has stopped. */
static void atcphy_test_legacy_stopped_power_off(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_legacy_pipe(test);
	struct phy *phy = kunit_kzalloc(test, sizeof(*phy), GFP_KERNEL);
	unsigned int requests = 0;

	KUNIT_ASSERT_NOT_NULL(test, phy);
	phy_set_drvdata(phy, atcphy);
	test->priv = &requests;

	for (unsigned int pending = 0; pending < 2; pending++) {
		for (unsigned int dp = 0; dp < 2; dp++) {
			atcphy->mode = dp ? APPLE_ATCPHY_MODE_USB3_DP : APPLE_ATCPHY_MODE_USB3;
			atcphy->pipe_state = ATCPHY_PIPEHANDLER_STATE_USB3;
			atcphy->pipe_pending = pending;
			atcphy->host_active = true;
			KUNIT_ASSERT_EQ(test, atcphy_usb3_power_off(phy), 0);
			KUNIT_EXPECT_EQ(test, requests, 0U);
			KUNIT_EXPECT_EQ(test, atcphy->pipe_state, ATCPHY_PIPEHANDLER_STATE_DUMMY);
			KUNIT_EXPECT_FALSE(test, atcphy->pipe_pending);
			KUNIT_EXPECT_FALSE(test, atcphy->host_active);
			KUNIT_EXPECT_EQ(test, atcphy->mode,
					dp ? APPLE_ATCPHY_MODE_USB3_DP : APPLE_ATCPHY_MODE_OFF);
		}
	}
}

static void atcphy_test_legacy_stopped_reset(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_legacy_pipe(test);
	unsigned int requests = 0;
	u32 aon;

	test->priv = &requests;
	atcphy->pipe_pending = true;
	KUNIT_ASSERT_EQ(test, atcphy_dwc3_reset_assert(&atcphy->rcdev, 0), 0);
	KUNIT_EXPECT_EQ(test, requests, 0U);
	KUNIT_EXPECT_EQ(test, atcphy->pipe_state, ATCPHY_PIPEHANDLER_STATE_DUMMY);
	KUNIT_EXPECT_FALSE(test, atcphy->pipe_pending);
	KUNIT_EXPECT_FALSE(test, atcphy->host_active);
	aon = readl(atcphy->regs.pipehandler + PIPEHANDLER_AON_GEN);
	KUNIT_EXPECT_TRUE(test, aon & PIPEHANDLER_AON_GEN_DWC3_FORCE_CLAMP_EN);
	KUNIT_EXPECT_FALSE(test, aon & PIPEHANDLER_AON_GEN_DWC3_RESET_N);
}

/* Neither a live pending handoff nor USB3 host setup may bypass the ACK. */
static void atcphy_test_legacy_live_lock(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_legacy_pipe(test);
	unsigned int requests = 0;

	test->priv = &requests;
	atcphy->pipe_pending = true;
	scoped_guard(mutex, &atcphy->lock)
		KUNIT_EXPECT_EQ(test, atcphy_park_pipehandler(atcphy, false), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, requests, 1U);
	KUNIT_EXPECT_EQ(test, atcphy->pipe_state, ATCPHY_PIPEHANDLER_STATE_USB3);
	KUNIT_EXPECT_TRUE(test, atcphy->pipe_pending);
	KUNIT_EXPECT_TRUE(test, atcphy->mode_dirty);

	atcphy->mode_dirty = false;
	scoped_guard(mutex, &atcphy->lock)
		KUNIT_EXPECT_EQ(test, atcphy_configure_pipehandler(atcphy, true), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, requests, 2U);
	KUNIT_EXPECT_TRUE(test, atcphy->pipe_pending);
}

/* A SuperSpeed problem does not keep the host behind a fixed hub from starting */
static void atcphy_test_host_start_without_usb3(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_fixed_hub(test);
	struct phy *phy = kunit_kzalloc(test, sizeof(*phy), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, phy);
	phy_set_drvdata(phy, atcphy);
	kunit_activate_static_stub(test, atcphy_usb3_port_retry_delay, atcphy_test_retry_delay);
	atcphy_test_fake_regs(test, atcphy);
	atcphy->host_active = false;

	/* An unfinished lane change: the PIPE stays parked for the next mux update */
	atcphy->mode_dirty = true;
	atcphy->pipe_state = ATCPHY_PIPEHANDLER_STATE_DUMMY;
	KUNIT_EXPECT_EQ(test, atcphy_usb3_set_mode(phy, PHY_MODE_USB_HOST, 0), 0);
	KUNIT_EXPECT_TRUE(test, atcphy->host_active);
	KUNIT_EXPECT_TRUE(test, atcphy->mode_dirty);
	KUNIT_EXPECT_EQ(test, atcphy->pipe_state, ATCPHY_PIPEHANDLER_STATE_DUMMY);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&atcphy->pipe_retry_work));

	/* A handoff that cannot finish, as the PIPE lock is refused */
	atcphy->mode_dirty = false;
	atcphy->pipe_state = ATCPHY_PIPEHANDLER_STATE_USB3;
	atcphy->pipe_pending = true;
	KUNIT_EXPECT_EQ(test, atcphy_usb3_set_mode(phy, PHY_MODE_USB_HOST, 0), 0);
	KUNIT_EXPECT_TRUE(test, atcphy->pipe_pending);
	/* Left on the USB3 backend, the PIPE has the lanes wait for the next mux update */
	KUNIT_EXPECT_TRUE(test, atcphy->mode_dirty);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&atcphy->pipe_retry_work));

	/* A Type-C port's controller still waits for the lanes */
	atcphy = atcphy_test_alloc(test, false);
	atcphy->hw = &atcphy_hw_t8140;
	mutex_init(&atcphy->lock);
	phy_set_drvdata(phy, atcphy);
	atcphy->mode_dirty = true;
	KUNIT_EXPECT_EQ(test, atcphy_usb3_set_mode(phy, PHY_MODE_USB_HOST, 0), -EBUSY);
}

/*
 * The controller as the PIPE lock sees it: while @held, as through the PD
 * elections of a Mac taking another data role, it does not acknowledge the
 * lock. The USB side stubs share @steps.
 */
struct atcphy_test_election {
	struct atcphy_test_steps steps;
	bool held;
};

static int atcphy_test_lock(struct apple_atcphy *atcphy)
{
	struct atcphy_test_election *election = kunit_get_current_test()->priv;

	return election->held ? -ETIMEDOUT : 0;
}

/* The host BIST of a USB3 handoff, which zeroed registers cannot run */
static int atcphy_test_bist(struct apple_atcphy *atcphy)
{
	return 0;
}

/* The lane change, as far as the PIPE handling depends on it */
static int atcphy_test_lanes(struct apple_atcphy *atcphy, enum atcphy_mode mode)
{
	lockdep_assert_held(&atcphy->lock);
	atcphy->mode = mode;
	atcphy->mode_dirty = false;
	return 0;
}

/*
 * The rear port of a J700 with a Mac on it: USB3, with the PIPE on the USB3
 * backend of the running host. The real mode change runs between the recorded
 * USB side steps of atcphy_test_stub_steps().
 */
static struct apple_atcphy *atcphy_test_alloc_election(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_fixed_hub(test);
	struct atcphy_test_election *election;

	election = kunit_kzalloc(test, sizeof(*election), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, election);
	test->priv = election;
	kunit_activate_static_stub(test, atcphy_pipehandler_lock, atcphy_test_lock);
	kunit_activate_static_stub(test, atcphy_configure_pipehandler_usb3_host_t8122,
				   atcphy_test_bist);
	kunit_activate_static_stub(test, atcphy_configure, atcphy_test_lanes);
	kunit_activate_static_stub(test, atcphy_usb3_pm_get, atcphy_test_pm_get);
	kunit_activate_static_stub(test, atcphy_usb3_port_off, atcphy_test_port_off);
	kunit_activate_static_stub(test, atcphy_usb3_port_on, atcphy_test_port_on);
	kunit_activate_static_stub(test, atcphy_usb3_port_retry_delay, atcphy_test_retry_delay);
	atcphy_test_fake_regs(test, atcphy);
	atcphy->mode = APPLE_ATCPHY_MODE_USB3;
	atcphy->typec_mode = APPLE_ATCPHY_MODE_USB3;

	return atcphy;
}

static const struct typec_mux_state atcphy_test_safe = { .mode = TYPEC_STATE_SAFE };
static const struct typec_mux_state atcphy_test_usb = { .mode = TYPEC_STATE_USB };

/* A refused PIPE change leaves the port down, and nothing queued */
static void atcphy_test_election_refused(struct kunit *test, struct apple_atcphy *atcphy,
					 const struct typec_mux_state *state)
{
	struct atcphy_test_election *election = test->priv;

	memset(election->steps.log, 0, sizeof(election->steps.log));
	KUNIT_EXPECT_EQ(test, atcphy_mux_update(atcphy, state), -ETIMEDOUT);
	KUNIT_EXPECT_STREQ(test, election->steps.log, "g0");
	KUNIT_EXPECT_TRUE(test, atcphy->usb3_port_off);
	KUNIT_EXPECT_FALSE(test, atcphy_usb3_port_ready(atcphy));
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&atcphy->usb3_port_work));
}

/* The safe state and then the USB state, as the Type-C driver applies them again */
static void atcphy_test_election_redrive(struct kunit *test, struct apple_atcphy *atcphy)
{
	struct atcphy_test_election *election = test->priv;
	char *log = election->steps.log;

	memset(log, 0, sizeof(election->steps.log));
	KUNIT_EXPECT_EQ(test, atcphy_mux_update(atcphy, &atcphy_test_safe), 0);
	KUNIT_EXPECT_STREQ(test, log, "g0");
	KUNIT_EXPECT_EQ(test, atcphy->mode, APPLE_ATCPHY_MODE_USB2);
	KUNIT_EXPECT_FALSE(test, atcphy->mode_dirty);
	KUNIT_EXPECT_EQ(test, atcphy->pipe_state, ATCPHY_PIPEHANDLER_STATE_DUMMY);
	KUNIT_EXPECT_TRUE(test, atcphy->usb3_port_off);

	memset(log, 0, sizeof(election->steps.log));
	KUNIT_EXPECT_EQ(test, atcphy_mux_update(atcphy, &atcphy_test_usb), 0);
	KUNIT_EXPECT_STREQ(test, log, "g01");
	KUNIT_EXPECT_EQ(test, atcphy->mode, APPLE_ATCPHY_MODE_USB3);
	KUNIT_EXPECT_EQ(test, atcphy->pipe_state, ATCPHY_PIPEHANDLER_STATE_USB3);
	KUNIT_EXPECT_FALSE(test, atcphy->pipe_pending);
	KUNIT_EXPECT_FALSE(test, atcphy->usb3_port_off);
	KUNIT_EXPECT_TRUE(test, atcphy_usb3_port_ready(atcphy));
}

/*
 * SuperSpeed comes back after a data role swap whose safe state found the PIPE
 * held, however many times it was refused, once the Type-C driver applies its
 * whole state again after the elections.
 */
static void atcphy_test_election_held_safe(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_election(test);
	struct atcphy_test_election *election = test->priv;
	unsigned int i;

	election->held = true;
	/* Many more times than the Type-C driver used to retry */
	for (i = 0; i < 8; i++)
		atcphy_test_election_refused(test, atcphy, &atcphy_test_safe);
	/* The PIPE could not be parked, so the lanes were left alone */
	KUNIT_EXPECT_TRUE(test, atcphy->mode_dirty);
	KUNIT_EXPECT_EQ(test, atcphy->pipe_state, ATCPHY_PIPEHANDLER_STATE_USB3);

	election->held = false;
	atcphy_test_election_redrive(test, atcphy);
}

/* The same if the elections go on into the USB state that follows the safe one */
static void atcphy_test_election_held_usb(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_election(test);
	struct atcphy_test_election *election = test->priv;

	election->held = true;
	atcphy_test_election_refused(test, atcphy, &atcphy_test_safe);
	election->held = false;
	KUNIT_EXPECT_EQ(test, atcphy_mux_update(atcphy, &atcphy_test_safe), 0);
	KUNIT_EXPECT_EQ(test, atcphy->pipe_state, ATCPHY_PIPEHANDLER_STATE_DUMMY);

	/* The lanes are rebuilt for USB3, but the PIPE cannot follow */
	election->held = true;
	atcphy_test_election_refused(test, atcphy, &atcphy_test_usb);
	KUNIT_EXPECT_EQ(test, atcphy->mode, APPLE_ATCPHY_MODE_USB3);
	KUNIT_EXPECT_EQ(test, atcphy->pipe_state, ATCPHY_PIPEHANDLER_STATE_DUMMY);

	election->held = false;
	atcphy_test_election_redrive(test, atcphy);
}

/* First pin-D handoff after probe: USB2 lanes and a parked PIPE. */
static void atcphy_test_boot_pipe_retry(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_election(test);
	struct atcphy_test_election *election = test->priv;

	atcphy->mode = APPLE_ATCPHY_MODE_USB2;
	atcphy->typec_mode = APPLE_ATCPHY_MODE_USB2;
	atcphy->pipe_state = ATCPHY_PIPEHANDLER_STATE_DUMMY;
	election->held = true;
	KUNIT_ASSERT_EQ(test, atcphy_test_update_dp(atcphy, TYPEC_DP_STATE_D), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, atcphy->mode, APPLE_ATCPHY_MODE_USB3_DP);
	KUNIT_EXPECT_EQ(test, atcphy->pipe_state, ATCPHY_PIPEHANDLER_STATE_DUMMY);
	KUNIT_EXPECT_TRUE(test, atcphy->pipe_pending);
	KUNIT_EXPECT_TRUE(test, atcphy->usb3_port_off);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&atcphy->usb3_port_work));

	/* The same request must finish the handoff, not use the mode cache. */
	election->held = false;
	memset(election->steps.log, 0, sizeof(election->steps.log));
	KUNIT_ASSERT_EQ(test, atcphy_test_update_dp(atcphy, TYPEC_DP_STATE_D), 0);
	KUNIT_EXPECT_STREQ(test, election->steps.log, "g01");
	KUNIT_EXPECT_TRUE(test, atcphy_usb3_port_ready(atcphy));
	KUNIT_EXPECT_FALSE(test, atcphy->usb3_port_off);
	KUNIT_EXPECT_FALSE(test, atcphy->pipe_pending);
}

/* The controller as xHCI's probe finds it: halted, it doesn't acknowledge the lock */
static int atcphy_test_lock_halted(struct apple_atcphy *atcphy)
{
	return -ETIMEDOUT;
}

/* A Type-C update into DisplayPort that ran while the retry waited for the root hub */
static int atcphy_test_pm_get_mode_changed(struct apple_atcphy *atcphy,
					   struct atcphy_usb3_pm *pm)
{
	atcphy_test_step('g');
	guard(mutex)(&atcphy->lock);
	atcphy->typec_mode = APPLE_ATCPHY_MODE_USB3_DP;
	return 0;
}

/* An unplug that ran while the update waited for the root hub */
static int atcphy_test_pm_get_unplugged(struct apple_atcphy *atcphy, struct atcphy_usb3_pm *pm)
{
	atcphy_test_step('g');
	guard(mutex)(&atcphy->lock);
	atcphy->typec_mode = APPLE_ATCPHY_MODE_OFF;
	return 0;
}

/*
 * A J700 host that starts after a rebind, or a sleep that stopped it, with the mux
 * already in USB3: xHCI routes the PIPE before the controller runs, which refuses
 * the lock. The host starts with the handoff owed, and it is retried as a mux update
 * to the same mode, with the SuperSpeed port off, until it gets through.
 */
static void atcphy_test_host_start_pipe_retry(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_fixed_hub(test);
	struct atcphy_test_steps *steps = atcphy_test_stub_steps(test);
	struct phy *phy = kunit_kzalloc(test, sizeof(*phy), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, phy);
	phy_set_drvdata(phy, atcphy);
	kunit_activate_static_stub(test, atcphy_pipehandler_lock, atcphy_test_lock_halted);
	atcphy_test_fake_regs(test, atcphy);
	atcphy->mode = APPLE_ATCPHY_MODE_USB3;
	atcphy->typec_mode = APPLE_ATCPHY_MODE_USB3;
	atcphy->pipe_state = ATCPHY_PIPEHANDLER_STATE_DUMMY;

	KUNIT_EXPECT_EQ(test, atcphy_usb3_set_mode(phy, PHY_MODE_USB_HOST, 0), 0);
	KUNIT_EXPECT_TRUE(test, atcphy->host_active);
	KUNIT_EXPECT_TRUE(test, atcphy->pipe_pending);
	KUNIT_EXPECT_FALSE(test, atcphy->mode_dirty);
	KUNIT_EXPECT_STREQ(test, steps->log, "");

	/* Still refused: queued again */
	steps->mode_ret = -ETIMEDOUT;
	KUNIT_ASSERT_TRUE(test, cancel_delayed_work_sync(&atcphy->pipe_retry_work));
	atcphy_pipe_retry_work(&atcphy->pipe_retry_work.work);
	KUNIT_EXPECT_STREQ(test, steps->log, "g0m");

	/* The controller runs: done, nothing queued */
	steps->mode_ret = 0;
	steps->mode_port_on = true;
	memset(steps->log, 0, sizeof(steps->log));
	KUNIT_ASSERT_TRUE(test, cancel_delayed_work_sync(&atcphy->pipe_retry_work));
	atcphy_pipe_retry_work(&atcphy->pipe_retry_work.work);
	KUNIT_EXPECT_STREQ(test, steps->log, "g0m1");
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&atcphy->pipe_retry_work));

	/* No root hub yet: queued again while retries are left */
	atcphy->usb3_port_off = false;
	atcphy->pipe_retries = 1;
	steps->pm_get_ret = -EAGAIN;
	memset(steps->log, 0, sizeof(steps->log));
	atcphy_pipe_retry_work(&atcphy->pipe_retry_work.work);
	KUNIT_EXPECT_STREQ(test, steps->log, "g");
	KUNIT_EXPECT_EQ(test, atcphy->pipe_retries, 0U);
	KUNIT_ASSERT_TRUE(test, cancel_delayed_work_sync(&atcphy->pipe_retry_work));

	/* Out of retries, or another error: given up */
	atcphy_pipe_retry_work(&atcphy->pipe_retry_work.work);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&atcphy->pipe_retry_work));
	atcphy->pipe_retries = 1;
	steps->pm_get_ret = -ENODEV;
	atcphy_pipe_retry_work(&atcphy->pipe_retry_work.work);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&atcphy->pipe_retry_work));

	/* A Type-C update that changed the mode first wins: the retry does nothing */
	atcphy->typec_mode = APPLE_ATCPHY_MODE_USB3_DP;
	steps->pm_get_ret = 0;
	memset(steps->log, 0, sizeof(steps->log));
	KUNIT_EXPECT_EQ(test, __atcphy_mux_update_to(atcphy, APPLE_ATCPHY_MODE_USB3, true), 0);
	KUNIT_EXPECT_STREQ(test, steps->log, "");

	/* So does one that changed it while the retry waited for the root hub */
	atcphy->typec_mode = APPLE_ATCPHY_MODE_USB3;
	kunit_activate_static_stub(test, atcphy_usb3_pm_get, atcphy_test_pm_get_mode_changed);
	atcphy->pipe_retries = 1;
	atcphy_pipe_retry_work(&atcphy->pipe_retry_work.work);
	KUNIT_EXPECT_STREQ(test, steps->log, "g");
	KUNIT_EXPECT_EQ(test, atcphy->mode, APPLE_ATCPHY_MODE_USB3);
	KUNIT_EXPECT_EQ(test, atcphy->typec_mode, APPLE_ATCPHY_MODE_USB3_DP);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&atcphy->pipe_retry_work));

	/* A host gone by then leaves nothing to retry */
	atcphy->host_active = false;
	steps->pm_get_ret = 0;
	memset(steps->log, 0, sizeof(steps->log));
	atcphy_pipe_retry_work(&atcphy->pipe_retry_work.work);
	KUNIT_EXPECT_STREQ(test, steps->log, "");
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&atcphy->pipe_retry_work));
}

/*
 * After a sleep in place the SuperSpeed side applies the mode from before the sleep again,
 * and may wait for the root hub behind a Type-C update. One that changed the mode meanwhile,
 * a DisplayPort entry or an unplug, wins: the lanes don't switch back.
 */
static void atcphy_test_sleep_ss_up_mode_changed(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_fixed_hub(test);
	struct atcphy_test_steps *steps = atcphy_test_stub_steps(test);

	/* The wake left USB2 set up, so USB3 is owed, behind a DisplayPort entry */
	atcphy->mode = APPLE_ATCPHY_MODE_USB2;
	atcphy->typec_mode = APPLE_ATCPHY_MODE_USB3;
	atcphy->sleep_ss_down = true;
	steps->mode_port_on = true;
	kunit_activate_static_stub(test, atcphy_usb3_pm_get, atcphy_test_pm_get_mode_changed);
	atcphy_sleep_ss_up(atcphy);
	KUNIT_EXPECT_FALSE(test, atcphy->sleep_ss_down);
	KUNIT_EXPECT_STREQ(test, steps->log, "g");
	KUNIT_EXPECT_EQ(test, atcphy->typec_mode, APPLE_ATCPHY_MODE_USB3_DP);
	KUNIT_EXPECT_FALSE(test, atcphy->usb3_port_off);
	KUNIT_EXPECT_FALSE(test, atcphy_test_run_retry(atcphy));

	/* The same behind an unplug */
	memset(steps->log, 0, sizeof(steps->log));
	atcphy->typec_mode = APPLE_ATCPHY_MODE_USB3;
	atcphy->sleep_ss_down = true;
	kunit_activate_static_stub(test, atcphy_usb3_pm_get, atcphy_test_pm_get_unplugged);
	atcphy_sleep_ss_up(atcphy);
	KUNIT_EXPECT_FALSE(test, atcphy->sleep_ss_down);
	KUNIT_EXPECT_STREQ(test, steps->log, "g");
	KUNIT_EXPECT_EQ(test, atcphy->typec_mode, APPLE_ATCPHY_MODE_OFF);
	KUNIT_EXPECT_FALSE(test, atcphy->usb3_port_off);
	KUNIT_EXPECT_FALSE(test, atcphy_test_run_retry(atcphy));

	/* With the mode unchanged it is applied as before */
	memset(steps->log, 0, sizeof(steps->log));
	atcphy->typec_mode = APPLE_ATCPHY_MODE_USB3;
	atcphy->sleep_ss_down = true;
	kunit_activate_static_stub(test, atcphy_usb3_pm_get, atcphy_test_pm_get);
	atcphy_sleep_ss_up(atcphy);
	KUNIT_EXPECT_STREQ(test, steps->log, "g0m1");
	KUNIT_EXPECT_EQ(test, atcphy->typec_mode, APPLE_ATCPHY_MODE_USB3);
}

/*
 * Only the fixed-hub ports of a J700 have the Type-C driver retry a timeout
 * until it passes; every M1 and M2 port, and fixed-hub ports on other PHYs,
 * keep its bounded retries.
 */
static void atcphy_test_transient_timeouts(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc(test, true);

	atcphy->hw = &atcphy_hw_t8140;
	KUNIT_EXPECT_TRUE(test, atcphy_mux_transient_timeouts(atcphy));
	atcphy->fixed_usb2 = false;
	KUNIT_EXPECT_FALSE(test, atcphy_mux_transient_timeouts(atcphy));

	atcphy->hw = &atcphy_hw_t8103;
	KUNIT_EXPECT_FALSE(test, atcphy_mux_transient_timeouts(atcphy));
	atcphy->hw = &atcphy_hw_t8122;
	KUNIT_EXPECT_FALSE(test, atcphy_mux_transient_timeouts(atcphy));
	atcphy->fixed_usb2 = true;
	KUNIT_EXPECT_FALSE(test, atcphy_mux_transient_timeouts(atcphy));
	atcphy->hw = &atcphy_hw_t8142;
	KUNIT_EXPECT_FALSE(test, atcphy_mux_transient_timeouts(atcphy));
}

#if IS_REACHABLE(CONFIG_USB)
/* Only the controller's SuperSpeed root hub is ever handed the port changes */
static void atcphy_test_usb3_root(struct kunit *test)
{
	struct device *controller = kunit_kzalloc(test, 2 * sizeof(*controller), GFP_KERNEL);
	struct usb_bus *bus = kunit_kzalloc(test, 2 * sizeof(*bus), GFP_KERNEL);
	struct usb_device *udev = kunit_kzalloc(test, 2 * sizeof(*udev), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, controller);
	KUNIT_ASSERT_NOT_NULL(test, bus);
	KUNIT_ASSERT_NOT_NULL(test, udev);
	bus[0].sysdev = &controller[0];
	bus[1].sysdev = &controller[1];

	udev[0].bus = &bus[0];
	udev[0].speed = USB_SPEED_SUPER_PLUS;
	KUNIT_EXPECT_TRUE(test, atcphy_usb3_is_root(&udev[0], &controller[0]));

	/* The USB2 root hub, with the fixed hub on it */
	udev[1].bus = &bus[0];
	udev[1].speed = USB_SPEED_HIGH;
	KUNIT_EXPECT_FALSE(test, atcphy_usb3_is_root(&udev[1], &controller[0]));

	/* A device on the SuperSpeed root port */
	udev[1].speed = USB_SPEED_SUPER;
	udev[1].parent = &udev[0];
	KUNIT_EXPECT_FALSE(test, atcphy_usb3_is_root(&udev[1], &controller[0]));

	/* The SuperSpeed root hub of another controller */
	KUNIT_EXPECT_FALSE(test, atcphy_usb3_is_root(&udev[0], &controller[1]));
}
#endif

/* USB shutdown can turn the lanes off before the SAFE mux request arrives. */
static struct apple_atcphy *atcphy_test_alloc_powered_off(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_dev(test, false);

	atcphy->hw = &atcphy_hw_t8103;
	atcphy->mode = APPLE_ATCPHY_MODE_OFF;
	atcphy->pipe_state = ATCPHY_PIPEHANDLER_STATE_DUMMY;
	atcphy->typec_mode = APPLE_ATCPHY_MODE_USB3;
	mutex_init(&atcphy->lock);

	return atcphy;
}

static void atcphy_test_safe_after_poweroff(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_powered_off(test);
	struct typec_mux_state safe = { .mode = TYPEC_STATE_SAFE };

	KUNIT_EXPECT_EQ(test, atcphy_mux_update(atcphy, &safe), 0);
	KUNIT_EXPECT_EQ(test, atcphy->typec_mode, APPLE_ATCPHY_MODE_OFF);
	KUNIT_EXPECT_EQ(test, atcphy->pipe_state, ATCPHY_PIPEHANDLER_STATE_DUMMY);
}

/* The locked recheck must also record SAFE if shutdown raced the mode lookup. */
static void atcphy_test_locked_safe_after_poweroff(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_powered_off(test);
	bool port_on;

	KUNIT_EXPECT_EQ(test, atcphy_mux_set_locked(atcphy, APPLE_ATCPHY_MODE_OFF, &port_on), 0);
	KUNIT_EXPECT_EQ(test, atcphy->typec_mode, APPLE_ATCPHY_MODE_OFF);
}

struct atcphy_test_configure {
	unsigned int calls;
	unsigned int lane_requests;
};

/* Count lane requests instead of touching MMIO, including stale USB3 requests. */
static int atcphy_test_configure_stub(struct apple_atcphy *atcphy, enum atcphy_mode mode)
{
	struct kunit *test = kunit_get_current_test();
	struct atcphy_test_configure *config = test->priv;

	lockdep_assert_held(&atcphy->lock);
	config->calls++;
	if (mode != APPLE_ATCPHY_MODE_OFF) {
		config->lane_requests++;
		return -EINVAL;
	}
	return 0;
}

/* Rebinding after a failed role shutdown must not touch a live PIPE. */
static void atcphy_test_safe_live_pipe(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_dev(test, false);
	struct atcphy_test_configure config = {};
	bool port_on;

	test->priv = &config;
	kunit_activate_static_stub(test, atcphy_configure, atcphy_test_configure_stub);
	atcphy->hw = &atcphy_hw_t8103;
	atcphy->typec_mode = APPLE_ATCPHY_MODE_USB3;
	mutex_init(&atcphy->lock);
	KUNIT_EXPECT_EQ(test, atcphy_mux_set_locked(atcphy, APPLE_ATCPHY_MODE_OFF, &port_on),
			-EBUSY);
	KUNIT_EXPECT_EQ(test, config.calls, 0U);
	KUNIT_EXPECT_EQ(test, atcphy->mode, APPLE_ATCPHY_MODE_USB3_DP);
	KUNIT_EXPECT_EQ(test, atcphy->typec_mode, APPLE_ATCPHY_MODE_USB3);
	KUNIT_EXPECT_EQ(test, atcphy->pipe_state, ATCPHY_PIPEHANDLER_STATE_USB3);
}

static void atcphy_test_usb2_init_after_safe(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_powered_off(test);
	struct typec_mux_state safe = { .mode = TYPEC_STATE_SAFE };
	struct atcphy_test_configure config = {};
	struct phy *phy;

	phy = kunit_kzalloc(test, sizeof(*phy), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, phy);
	phy_set_drvdata(phy, atcphy);
	test->priv = &config;
	kunit_activate_static_stub(test, atcphy_configure, atcphy_test_configure_stub);

	KUNIT_ASSERT_EQ(test, atcphy_mux_update(atcphy, &safe), 0);
	KUNIT_EXPECT_EQ(test, atcphy_usb2_init(phy), 0);
	KUNIT_EXPECT_EQ(test, config.calls, 1U);
	KUNIT_EXPECT_EQ(test, config.lane_requests, 0U);
	KUNIT_EXPECT_EQ(test, atcphy->mode, APPLE_ATCPHY_MODE_OFF);
}

/* An idle T8132 PHY may let its domain drop; anything it still runs holds it. */
static void atcphy_test_t8132_rpm_busy(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc(test, false);

	atcphy->hw = &atcphy_hw_t8132;
	atcphy->mode = APPLE_ATCPHY_MODE_OFF;
	atcphy->pipe_state = ATCPHY_PIPEHANDLER_STATE_DUMMY;
	KUNIT_EXPECT_FALSE(test, atcphy_rpm_busy(atcphy));

	atcphy->mode = APPLE_ATCPHY_MODE_USB2;
	KUNIT_EXPECT_TRUE(test, atcphy_rpm_busy(atcphy));
	atcphy->mode = APPLE_ATCPHY_MODE_OFF;

	atcphy->host_active = true;
	KUNIT_EXPECT_TRUE(test, atcphy_rpm_busy(atcphy));
	atcphy->host_active = false;

	atcphy->pipe_pending = true;
	KUNIT_EXPECT_TRUE(test, atcphy_rpm_busy(atcphy));
	atcphy->pipe_pending = false;

	atcphy->pipe_state = ATCPHY_PIPEHANDLER_STATE_USB3;
	KUNIT_EXPECT_TRUE(test, atcphy_rpm_busy(atcphy));
	atcphy->pipe_state = ATCPHY_PIPEHANDLER_STATE_DUMMY;

	/* A failed USB3 admission keeps its common-power epoch */
	atcphy->t8132_common_owned = true;
	KUNIT_EXPECT_TRUE(test, atcphy_rpm_busy(atcphy));
}

#ifdef CONFIG_SUSPEND
struct atcphy_test_suspend_off {
	unsigned int calls;
	int ret;
};

static int atcphy_test_suspend_off_stub(struct apple_atcphy *atcphy,
					enum atcphy_mode mode)
{
	struct kunit *test = kunit_get_current_test();
	struct atcphy_test_suspend_off *st = test->priv;

	lockdep_assert_held(&atcphy->lock);
	st->calls++;
	if (mode != APPLE_ATCPHY_MODE_OFF)
		return -EINVAL;
	if (st->ret)
		return st->ret;
	atcphy->mode = APPLE_ATCPHY_MODE_OFF;
	atcphy->t8132_common_owned = false;
	return 0;
}

/*
 * An epoch with DWC3 running, or in CIO mode with the domain held, survives
 * suspend-to-idle only; without either, or incomplete, never.
 */
static void atcphy_test_t8132_system_suspend(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_powered_off(test);
	suspend_state_t target = pm_suspend_target_state;

	atcphy->hw = &atcphy_hw_t8132;
	atcphy->t8132_ss = true;
	dev_set_drvdata(atcphy->dev, atcphy);

	/* A charger's cable sets an orientation and no mode: nothing to finish */
	atcphy->mode = APPLE_ATCPHY_MODE_OFF;
	atcphy->typec_mode = APPLE_ATCPHY_MODE_OFF;
	atcphy->pipe_state = ATCPHY_PIPEHANDLER_STATE_DUMMY;
	KUNIT_ASSERT_EQ(test, atcphy_set_orientation(atcphy, atcphy->swap_lanes ?
						     TYPEC_ORIENTATION_NORMAL :
						     TYPEC_ORIENTATION_REVERSE), 0);
	KUNIT_ASSERT_TRUE(test, atcphy->mode_dirty);
	pm_suspend_target_state = PM_SUSPEND_MEM;
	KUNIT_EXPECT_EQ(test, atcphy_suspend(atcphy->dev), 0);
	KUNIT_EXPECT_EQ(test, atcphy_resume(atcphy->dev), 0);
	pm_suspend_target_state = PM_SUSPEND_TO_IDLE;
	KUNIT_EXPECT_EQ(test, atcphy_suspend(atcphy->dev), 0);
	KUNIT_EXPECT_EQ(test, atcphy_resume(atcphy->dev), 0);

	/* A mode still to be entered, a PIPE failure or a powered block is */
	atcphy->mode_dirty = true;
	atcphy->typec_mode = APPLE_ATCPHY_MODE_USB3;
	KUNIT_EXPECT_EQ(test, atcphy_suspend(atcphy->dev), -EBUSY);
	atcphy->typec_mode = APPLE_ATCPHY_MODE_OFF;
	atcphy->pipe_dirty = true;
	KUNIT_EXPECT_EQ(test, atcphy_suspend(atcphy->dev), -EBUSY);
	atcphy->pipe_dirty = false;
	atcphy->t8132_common_owned = true;
	KUNIT_EXPECT_EQ(test, atcphy_suspend(atcphy->dev), -EBUSY);
	KUNIT_EXPECT_FALSE(test, atcphy->t8132_suspended);
	atcphy->t8132_common_owned = false;
	atcphy->mode_dirty = false;

	/* With DWC3 held in reset, nothing holds the domain */
	atcphy->t8132_common_owned = true;
	KUNIT_EXPECT_EQ(test, atcphy_suspend(atcphy->dev), -EBUSY);
	KUNIT_EXPECT_FALSE(test, atcphy->t8132_suspended);

	/* A running DWC3 does, as a host or as a device */
	atcphy->host_active = true;
	atcphy->dwc3_running = true;
	KUNIT_EXPECT_EQ(test, atcphy_suspend(atcphy->dev), 0);
	KUNIT_EXPECT_TRUE(test, atcphy->t8132_suspended);
	KUNIT_EXPECT_EQ(test, atcphy_resume(atcphy->dev), 0);
	KUNIT_EXPECT_FALSE(test, atcphy->t8132_suspended);

	pm_suspend_target_state = PM_SUSPEND_MEM;
	KUNIT_EXPECT_EQ(test, atcphy_suspend(atcphy->dev), -EBUSY);
	KUNIT_EXPECT_FALSE(test, atcphy->t8132_suspended);

	/* In CIO mode, without DWC3, only a held domain survives suspend-to-idle */
	atcphy->host_active = false;
	atcphy->dwc3_running = false;
	atcphy->mode = APPLE_ATCPHY_MODE_USB4;
	pm_suspend_target_state = PM_SUSPEND_TO_IDLE;
	KUNIT_EXPECT_EQ(test, atcphy_suspend(atcphy->dev), -EBUSY);
	KUNIT_EXPECT_FALSE(test, atcphy->pd_hold_sleep);

	/* Only the pointer is used: a held domain is never given up to genpd */
	atcphy->pd_hold = atcphy->dev;
	KUNIT_EXPECT_EQ(test, atcphy_suspend(atcphy->dev), 0);
	KUNIT_EXPECT_TRUE(test, atcphy->pd_hold_sleep);
	scoped_guard(mutex, &atcphy->lock)
		atcphy_pd_hold_release(atcphy);
	KUNIT_EXPECT_FALSE(test, atcphy->pd_hold_released);
	KUNIT_EXPECT_EQ(test, atcphy_resume(atcphy->dev), 0);
	KUNIT_EXPECT_FALSE(test, atcphy->t8132_suspended);
	KUNIT_EXPECT_FALSE(test, atcphy->pd_hold_sleep);

	pm_suspend_target_state = PM_SUSPEND_MEM;
	KUNIT_EXPECT_EQ(test, atcphy_suspend(atcphy->dev), -EBUSY);
	KUNIT_EXPECT_FALSE(test, atcphy->pd_hold_sleep);

	/*
	 * Deep sleep with an idle non-CIO common epoch (e.g. DP-alt re-entered
	 * after resume while DWC3 stayed stopped on back-to-back suspend)
	 * tears the common block down cleanly instead of refusing with -EBUSY.
	 */
	{
		struct atcphy_test_suspend_off st = {};

		test->priv = &st;
		kunit_activate_static_stub(test, atcphy_configure,
					   atcphy_test_suspend_off_stub);
		atcphy->mode = APPLE_ATCPHY_MODE_DP;
		atcphy->t8132_common_owned = true;
		atcphy->dwc3_running = false;
		atcphy->cio_powered = false;
		atcphy->pipe_pending = false;
		atcphy->pipe_state = ATCPHY_PIPEHANDLER_STATE_DUMMY;
		atcphy->t8132_failed = false;
		KUNIT_EXPECT_EQ(test, atcphy_suspend(atcphy->dev), 0);
		KUNIT_EXPECT_EQ(test, st.calls, 1U);
		KUNIT_EXPECT_FALSE(test, atcphy->t8132_common_owned);
		KUNIT_EXPECT_TRUE(test, atcphy->t8132_suspended);
		KUNIT_EXPECT_EQ(test, atcphy_resume(atcphy->dev), 0);
		KUNIT_EXPECT_FALSE(test, atcphy->t8132_suspended);

		/* Teardown failure propagates and leaves the PHY unsuspended. */
		atcphy->mode = APPLE_ATCPHY_MODE_DP;
		atcphy->t8132_common_owned = true;
		st.ret = -EIO;
		KUNIT_EXPECT_EQ(test, atcphy_suspend(atcphy->dev), -EIO);
		KUNIT_EXPECT_EQ(test, st.calls, 2U);
		KUNIT_EXPECT_FALSE(test, atcphy->t8132_suspended);

		/* Failed-controller state must not enter teardown. */
		st.ret = 0;
		atcphy->t8132_failed = true;
		KUNIT_EXPECT_EQ(test, atcphy_suspend(atcphy->dev), -EBUSY);
		KUNIT_EXPECT_EQ(test, st.calls, 2U);
		kunit_deactivate_static_stub(test, atcphy_configure);
	}

	pm_suspend_target_state = target;
}

static void atcphy_test_cio_pd_hold_eligibility(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_powered_off(test);

	atcphy->hw = &atcphy_hw_t8142;
	KUNIT_EXPECT_TRUE(test, atcphy_needs_pd_hold(atcphy));

	atcphy->dp_only = true;
	KUNIT_EXPECT_FALSE(test, atcphy_needs_pd_hold(atcphy));
	atcphy->dp_only = false;

	atcphy->fixed_usb3 = true;
	KUNIT_EXPECT_FALSE(test, atcphy_needs_pd_hold(atcphy));
	atcphy->fixed_usb3 = false;

	atcphy->hw = &atcphy_hw_t8103;
	KUNIT_EXPECT_TRUE(test, atcphy_needs_pd_hold(atcphy));
	atcphy->hw = &atcphy_hw_t8122;
	KUNIT_EXPECT_TRUE(test, atcphy_needs_pd_hold(atcphy));
	atcphy->hw = &atcphy_hw_t6030;
	KUNIT_EXPECT_TRUE(test, atcphy_needs_pd_hold(atcphy));

	atcphy->hw = &atcphy_hw_t8140;
	KUNIT_EXPECT_FALSE(test, atcphy_needs_pd_hold(atcphy));
	atcphy->hw = &atcphy_hw_t8152;
	KUNIT_EXPECT_FALSE(test, atcphy_needs_pd_hold(atcphy));

	atcphy->hw = &atcphy_hw_t8132;
	KUNIT_EXPECT_FALSE(test, atcphy_needs_pd_hold(atcphy));
	atcphy->t8132_ss = true;
	KUNIT_EXPECT_FALSE(test, atcphy_needs_pd_hold(atcphy));
	atcphy->cio_tunables = true;
	KUNIT_EXPECT_TRUE(test, atcphy_needs_pd_hold(atcphy));
}

static void atcphy_test_usb4_cio_pd_hold_suspend(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_powered_off(test);
	suspend_state_t target = pm_suspend_target_state;

	atcphy->hw = &atcphy_hw_t8142;
	dev_set_drvdata(atcphy->dev, atcphy);

	/* Without a hold device, CIO mode cannot arm pd_hold_sleep */
	atcphy->mode = APPLE_ATCPHY_MODE_USB4;
	pm_suspend_target_state = PM_SUSPEND_TO_IDLE;
	KUNIT_EXPECT_EQ(test, atcphy_suspend(atcphy->dev), 0);
	KUNIT_EXPECT_FALSE(test, atcphy->pd_hold_sleep);

	/* With a hold device, s2idle in USB4/TBT keeps the domain held */
	atcphy->pd_hold = atcphy->dev;
	KUNIT_EXPECT_EQ(test, atcphy_suspend(atcphy->dev), 0);
	KUNIT_EXPECT_TRUE(test, atcphy->pd_hold_sleep);
	scoped_guard(mutex, &atcphy->lock)
		atcphy_pd_hold_release(atcphy);
	KUNIT_EXPECT_FALSE(test, atcphy->pd_hold_released);
	KUNIT_EXPECT_EQ(test, atcphy_resume(atcphy->dev), 0);
	KUNIT_EXPECT_FALSE(test, atcphy->pd_hold_sleep);

	atcphy->mode = APPLE_ATCPHY_MODE_TBT;
	KUNIT_EXPECT_EQ(test, atcphy_suspend(atcphy->dev), 0);
	KUNIT_EXPECT_TRUE(test, atcphy->pd_hold_sleep);
	KUNIT_EXPECT_EQ(test, atcphy_resume(atcphy->dev), 0);

	/* Non-CIO modes, deep sleep, and router-managed CIO sleep release it */
	atcphy->mode = APPLE_ATCPHY_MODE_USB3;
	KUNIT_EXPECT_EQ(test, atcphy_suspend(atcphy->dev), 0);
	KUNIT_EXPECT_FALSE(test, atcphy->pd_hold_sleep);

	atcphy->mode = APPLE_ATCPHY_MODE_USB4;
	pm_suspend_target_state = PM_SUSPEND_MEM;
	KUNIT_EXPECT_EQ(test, atcphy_suspend(atcphy->dev), 0);
	KUNIT_EXPECT_FALSE(test, atcphy->pd_hold_sleep);

	pm_suspend_target_state = PM_SUSPEND_TO_IDLE;
	atcphy->cio_sleep.prepared = true;
	KUNIT_EXPECT_EQ(test, atcphy_suspend(atcphy->dev), 0);
	KUNIT_EXPECT_FALSE(test, atcphy->pd_hold_sleep);

	pm_suspend_target_state = target;
}

/*
 * The router's CIO sleep, for which the PHY powers down: every deep sleep, and a
 * suspend-to-idle only once the router's owner planned it (a PCIe tunnel up behind it,
 * linux#5299). The USB controller reads the plan to stop its host first.
 */
static void atcphy_test_cio_sleep_s2idle_plan(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_powered_off(test);
	suspend_state_t target = pm_suspend_target_state;
	struct phy *cio, *usb2;

	cio = kunit_kzalloc(test, sizeof(*cio), GFP_KERNEL);
	usb2 = kunit_kzalloc(test, sizeof(*usb2), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, cio);
	KUNIT_ASSERT_NOT_NULL(test, usb2);
	cio->ops = &apple_atc_usb3_phy_ops;
	usb2->ops = &apple_atc_usb2_phy_ops;
	phy_set_drvdata(cio, atcphy);
	phy_set_drvdata(usb2, atcphy);
	atcphy->hw = &atcphy_hw_t8132;
	atcphy->t8132_ss = true;
	atcphy->t8132_common_owned = true;
	atcphy->cio_tunables = true;
	atcphy->mode = APPLE_ATCPHY_MODE_USB4;

	/* Not a system sleep: nothing to prepare */
	pm_suspend_target_state = PM_SUSPEND_ON;
	KUNIT_EXPECT_EQ(test, apple_atcphy_cio_prepare(cio), -EOPNOTSUPP);

	/* A deep sleep takes it, plan or not, as before */
	pm_suspend_target_state = PM_SUSPEND_MEM;
	KUNIT_EXPECT_EQ(test, apple_atcphy_cio_prepare(cio), 0);
	KUNIT_EXPECT_TRUE(test, atcphy->cio_sleep.prepared);
	KUNIT_EXPECT_EQ(test, apple_atcphy_cio_finish(cio), 0);
	KUNIT_EXPECT_FALSE(test, atcphy->cio_sleep.prepared);

	/* A suspend-to-idle keeps the link unless its router's owner planned the CIO sleep */
	pm_suspend_target_state = PM_SUSPEND_TO_IDLE;
	KUNIT_EXPECT_FALSE(test, apple_atcphy_cio_sleep_planned(usb2));
	KUNIT_EXPECT_EQ(test, apple_atcphy_cio_prepare(cio), -EOPNOTSUPP);
	KUNIT_EXPECT_FALSE(test, atcphy->cio_sleep.prepared);

	apple_atcphy_cio_sleep_plan(cio, true);
	KUNIT_EXPECT_TRUE(test, apple_atcphy_cio_sleep_planned(usb2));
	KUNIT_EXPECT_EQ(test, apple_atcphy_cio_prepare(cio), 0);
	KUNIT_EXPECT_TRUE(test, atcphy->cio_sleep.prepared);
	KUNIT_EXPECT_EQ(test, apple_atcphy_cio_finish(cio), 0);

	/* The plan ends with the sleep */
	apple_atcphy_cio_sleep_plan(cio, false);
	KUNIT_EXPECT_FALSE(test, apple_atcphy_cio_sleep_planned(usb2));
	KUNIT_EXPECT_EQ(test, apple_atcphy_cio_prepare(cio), -EOPNOTSUPP);

	/* Only this PHY's own handles carry the plan */
	KUNIT_EXPECT_FALSE(test, apple_atcphy_cio_sleep_planned(cio));
	KUNIT_EXPECT_FALSE(test, apple_atcphy_cio_sleep_planned(NULL));
	apple_atcphy_cio_sleep_plan(usb2, true);
	KUNIT_EXPECT_FALSE(test, apple_atcphy_cio_sleep_planned(usb2));

	pm_suspend_target_state = target;
}
#endif

/* The hold follows the busy state, with one reference at most. */
static void atcphy_test_t8132_rpm_hold(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_powered_off(test);

	atcphy->hw = &atcphy_hw_t8132;
	atcphy->idle_rpm = true;
	atcphy->mode = APPLE_ATCPHY_MODE_USB2;
	atcphy_rpm_sync(atcphy);
	KUNIT_EXPECT_TRUE(test, atcphy->rpm_held);
	KUNIT_EXPECT_EQ(test, atomic_read(&atcphy->dev->power.usage_count), 1);
	atcphy_rpm_sync(atcphy);
	KUNIT_EXPECT_EQ(test, atomic_read(&atcphy->dev->power.usage_count), 1);

	atcphy->mode = APPLE_ATCPHY_MODE_OFF;
	atcphy_rpm_sync(atcphy);
	KUNIT_EXPECT_FALSE(test, atcphy->rpm_held);
	KUNIT_EXPECT_EQ(test, atomic_read(&atcphy->dev->power.usage_count), 0);

	/* Unbind drops a hold that is still taken */
	atcphy->mode = APPLE_ATCPHY_MODE_USB2;
	atcphy_rpm_sync(atcphy);
	atcphy_rpm_release(atcphy);
	KUNIT_EXPECT_FALSE(test, atcphy->rpm_held);
	KUNIT_EXPECT_EQ(test, atomic_read(&atcphy->dev->power.usage_count), 0);
}

/* Record the mode a restore asks for, without touching MMIO. */
static int atcphy_test_configure_record(struct apple_atcphy *atcphy, enum atcphy_mode mode)
{
	struct kunit *test = kunit_get_current_test();
	struct atcphy_test_configure *config = test->priv;

	lockdep_assert_held(&atcphy->lock);
	config->calls++;
	if (mode != APPLE_ATCPHY_MODE_OFF)
		config->lane_requests++;
	atcphy->mode = mode;
	return 0;
}

/* A T8132 PHY whose domain was off: zeroed memory stands in for the reset block. */
static struct apple_atcphy *atcphy_test_alloc_t8132_pd_off(struct kunit *test,
							   enum atcphy_mode mode)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_powered_off(test);
	void *core = kunit_kzalloc(test, ATCPHY_MISC + 4, GFP_KERNEL);
	void *pipehandler = kunit_kzalloc(test, PIPEHANDLER_T8132_USB2_CONFIG + 4, GFP_KERNEL);
	void *usb2phy = kunit_kzalloc(test, USB2PHY_MISCTUNE + 4, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, core);
	KUNIT_ASSERT_NOT_NULL(test, pipehandler);
	KUNIT_ASSERT_NOT_NULL(test, usb2phy);
	atcphy->regs.core = (__force void __iomem *)core;
	atcphy->regs.pipehandler = (__force void __iomem *)pipehandler;
	atcphy->regs.usb2phy = (__force void __iomem *)usb2phy;
	atcphy->hw = &atcphy_hw_t8132;
	atcphy->mode = mode;
	atcphy->pd_was_off = true;

	return atcphy;
}

/* The probe baseline comes back: controller in reset, USB2 off, dummy PIPE clock on. */
static void atcphy_test_t8132_restore_idle(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_t8132_pd_off(test, APPLE_ATCPHY_MODE_OFF);
	struct atcphy_test_configure config = {};
	u32 aon;

	test->priv = &config;
	kunit_activate_static_stub(test, atcphy_configure, atcphy_test_configure_record);
	scoped_guard(mutex, &atcphy->lock)
		KUNIT_EXPECT_EQ(test, atcphy_restore_after_pd_off(atcphy), 0);

	KUNIT_EXPECT_FALSE(test, atcphy->pd_was_off);
	KUNIT_EXPECT_EQ(test, config.calls, 0U);
	KUNIT_EXPECT_EQ(test, atcphy->mode, APPLE_ATCPHY_MODE_OFF);
	KUNIT_EXPECT_EQ(test, atcphy->pipe_state, ATCPHY_PIPEHANDLER_STATE_DUMMY);
	aon = readl(atcphy->regs.pipehandler + PIPEHANDLER_AON_GEN);
	KUNIT_EXPECT_FALSE(test, aon & PIPEHANDLER_AON_GEN_DWC3_RESET_N);
	KUNIT_EXPECT_TRUE(test, aon & PIPEHANDLER_AON_GEN_DWC3_FORCE_CLAMP_EN);
	KUNIT_EXPECT_TRUE(test, readl(atcphy->regs.pipehandler + PIPEHANDLER_T8132_USB2_CONFIG) &
			  PIPEHANDLER_T8132_USB2_CONFIG_EN);
	KUNIT_EXPECT_TRUE(test, readl(atcphy->regs.usb2phy + USB2PHY_CTL) & USB2PHY_CTL_SIDDQ);
	/* As at probe, the common block is left for a USB3 admission to acquire. */
	KUNIT_EXPECT_EQ(test, readl(atcphy->regs.core + ATCPHY_POWER_CTRL), 0U);

	/* Nothing to do once the state is back. */
	scoped_guard(mutex, &atcphy->lock)
		KUNIT_EXPECT_EQ(test, atcphy_restore_after_pd_off(atcphy), 0);
	KUNIT_EXPECT_EQ(test, config.calls, 0U);
}

/* After the baseline, the mode the Type-C mux selected is requested again. */
static void atcphy_test_t8132_restore_mode(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_t8132_pd_off(test, APPLE_ATCPHY_MODE_USB2);
	struct atcphy_test_configure config = {};

	test->priv = &config;
	kunit_activate_static_stub(test, atcphy_configure, atcphy_test_configure_record);
	scoped_guard(mutex, &atcphy->lock)
		KUNIT_EXPECT_EQ(test, atcphy_restore_after_pd_off(atcphy), 0);

	KUNIT_EXPECT_EQ(test, config.calls, 1U);
	KUNIT_EXPECT_EQ(test, config.lane_requests, 1U);
	KUNIT_EXPECT_EQ(test, atcphy->mode, APPLE_ATCPHY_MODE_USB2);
	KUNIT_EXPECT_FALSE(test, readl(atcphy->regs.pipehandler + PIPEHANDLER_AON_GEN) &
			   PIPEHANDLER_AON_GEN_DWC3_RESET_N);
}

static int atcphy_test_configure_timeout(struct apple_atcphy *atcphy, enum atcphy_mode mode)
{
	struct kunit *test = kunit_get_current_test();
	struct atcphy_test_configure *config = test->priv;

	lockdep_assert_held(&atcphy->lock);
	config->calls++;
	return -ETIMEDOUT;
}

static struct apple_atcphy *atcphy_test_alloc_t6030_pd_off(struct kunit *test,
							   enum atcphy_mode mode,
							   bool dp_only)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_powered_off(test);
	void *core = kunit_kzalloc(test, ATCPHY_MISC + 4, GFP_KERNEL);
	void *pipehandler = kunit_kzalloc(test, PIPEHANDLER_T8132_USB2_CONFIG + 4, GFP_KERNEL);
	void *usb2phy = kunit_kzalloc(test, USB2PHY_MISCTUNE + 4, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, core);
	KUNIT_ASSERT_NOT_NULL(test, pipehandler);
	KUNIT_ASSERT_NOT_NULL(test, usb2phy);
	atcphy->regs.core = (__force void __iomem *)core;
	atcphy->regs.pipehandler = (__force void __iomem *)pipehandler;
	atcphy->regs.usb2phy = (__force void __iomem *)usb2phy;
	atcphy->hw = &atcphy_hw_t6030;
	atcphy->dp_only = dp_only;
	atcphy->mode = mode;
	atcphy->pd_was_off = true;
	dev_set_drvdata(atcphy->dev, atcphy);

	return atcphy;
}

/*
 * A failed PIPE park during T6030 cold restore must keep pd_was_off pending,
 * avoid falsely recording DUMMY, and prevent DWC3 reset deassert from releasing
 * the controller.
 */
static void atcphy_test_t6030_restore_pipe_park_fail(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_t6030_pd_off(test, APPLE_ATCPHY_MODE_OFF,
								     false);

	atcphy->pipe_state = ATCPHY_PIPEHANDLER_STATE_USB3;
	writel(PIPEHANDLER_LOCK_EN, atcphy->regs.pipehandler + PIPEHANDLER_LOCK_ACK);

	KUNIT_EXPECT_EQ(test, atcphy_dwc3_reset_deassert(&atcphy->rcdev, 0), -ETIMEDOUT);
	KUNIT_EXPECT_TRUE(test, atcphy->pd_was_off);
	KUNIT_EXPECT_TRUE(test, atcphy->pipe_pending);
	KUNIT_EXPECT_NE(test, atcphy->pipe_state, ATCPHY_PIPEHANDLER_STATE_DUMMY);
	KUNIT_EXPECT_FALSE(test, atcphy->dwc3_running);
	KUNIT_EXPECT_FALSE(test, readl(atcphy->regs.pipehandler + PIPEHANDLER_AON_GEN) &
			   PIPEHANDLER_AON_GEN_DWC3_RESET_N);
}

/*
 * A failed mode replay during DP-only resume must preserve the target mode and
 * pd_was_off, propagate the error, and replay the mode on the next restore.
 */
static void atcphy_test_t6030_restore_dp_mode_fail(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_t6030_pd_off(test, APPLE_ATCPHY_MODE_DP,
								     true);
	struct atcphy_test_configure config = {};

	test->priv = &config;
	kunit_activate_static_stub(test, atcphy_configure, atcphy_test_configure_timeout);
	KUNIT_EXPECT_EQ(test, atcphy_resume(atcphy->dev), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, config.calls, 1U);
	KUNIT_EXPECT_EQ(test, atcphy->mode, APPLE_ATCPHY_MODE_DP);
	KUNIT_EXPECT_TRUE(test, atcphy->pd_was_off);
	KUNIT_EXPECT_TRUE(test, atcphy->pd_state_forgotten);

	kunit_activate_static_stub(test, atcphy_configure, atcphy_test_configure_record);
	KUNIT_EXPECT_EQ(test, atcphy_resume(atcphy->dev), 0);
	KUNIT_EXPECT_EQ(test, config.calls, 2U);
	KUNIT_EXPECT_EQ(test, config.lane_requests, 1U);
	KUNIT_EXPECT_EQ(test, atcphy->mode, APPLE_ATCPHY_MODE_DP);
	KUNIT_EXPECT_FALSE(test, atcphy->pd_was_off);
	KUNIT_EXPECT_FALSE(test, atcphy->pd_state_forgotten);
}

struct atcphy_test_sleep_flags {
	bool fw_resume;
	bool cold_restore;
};

static bool atcphy_test_resume_via_firmware(void)
{
	struct kunit *test = kunit_get_current_test();
	struct atcphy_test_sleep_flags *flags = test->priv;

	return flags->fw_resume;
}

static bool atcphy_test_hibernate_restored_cold(void)
{
	struct kunit *test = kunit_get_current_test();
	struct atcphy_test_sleep_flags *flags = test->priv;

	return flags->cold_restore;
}

/*
 * A cold hibernation restore resets the PHY power domains across reboot even
 * though pm_resume_via_firmware() is false. Ensure restore_noirq marks
 * pd_was_off (and clears pd_state_forgotten) for restore-capable variants,
 * while leaving s2idle/thaw, cio_sleep.prepared, and T8152 untouched.
 */
static void atcphy_test_resume_noirq_hibernation_cold_restore(struct kunit *test)
{
	static const struct {
		const struct atcphy_hw *hw;
		const char *compat;
		bool expect_pd_off;
	} cases[] = {
		{ &atcphy_hw_t8103, NULL, true },
		{ &atcphy_hw_t8122, NULL, true },
		{ &atcphy_hw_t6030, NULL, true },
		{ &atcphy_hw_t8132, NULL, true },
		{ &atcphy_hw_t8140, NULL, true },
		{ &atcphy_hw_t8142, "apple,t8142-atcphy", true },
		{ &atcphy_hw_t8152, NULL, false },
	};
	struct apple_atcphy *atcphy = atcphy_test_alloc_t6030_pd_off(test, APPLE_ATCPHY_MODE_DP,
								     true);
	struct atcphy_test_sleep_flags flags = {};
	struct atcphy_test_configure config = {};

	test->priv = &flags;
	kunit_activate_static_stub(test, atcphy_resume_via_firmware,
				   atcphy_test_resume_via_firmware);
	kunit_activate_static_stub(test, atcphy_hibernate_restored_cold,
				   atcphy_test_hibernate_restored_cold);

	/*
	 * Cold hibernation restore: fw_resume=false, cold_restore=true.
	 * .restore_noirq marks pd_was_off; .resume_noirq and .thaw_noirq must
	 * ignore the sticky cold_restore flag so later s2idle or refused-s2ram
	 * wakes do not tear down live controllers.
	 */
	flags.fw_resume = false;
	flags.cold_restore = true;
	for (size_t i = 0; i < ARRAY_SIZE(cases); i++) {
		struct property compatible = { .name = "compatible" };
		struct device_node np = { .properties = &compatible };

		atcphy->hw = cases[i].hw;
		atcphy->np = NULL;
		if (cases[i].compat) {
			compatible.value = (void *)cases[i].compat;
			compatible.length = strlen(cases[i].compat) + 1;
			atcphy->np = &np;
		}
		atcphy->cio_sleep.prepared = false;
		atcphy->pd_was_off = false;
		atcphy->pd_state_forgotten = true;

		KUNIT_EXPECT_EQ(test, atcphy_sleep_resume_noirq(atcphy->dev), 0);
		KUNIT_EXPECT_FALSE(test, atcphy->pd_was_off);
		KUNIT_EXPECT_TRUE(test, atcphy->pd_state_forgotten);

		KUNIT_EXPECT_EQ(test, atcphy_resume_noirq(atcphy->dev), 0);
		KUNIT_EXPECT_FALSE(test, atcphy->pd_was_off);
		KUNIT_EXPECT_TRUE(test, atcphy->pd_state_forgotten);

		KUNIT_EXPECT_EQ(test, atcphy_restore_noirq(atcphy->dev), 0);
		KUNIT_EXPECT_EQ(test, atcphy->pd_was_off, cases[i].expect_pd_off);
		KUNIT_EXPECT_EQ(test, atcphy->pd_state_forgotten, !cases[i].expect_pd_off);
	}

	/* ACIO-managed sleep handoff owns PHY restore itself. */
	atcphy->hw = &atcphy_hw_t6030;
	atcphy->np = NULL;
	atcphy->cio_sleep.prepared = true;
	atcphy->pd_was_off = false;
	atcphy->pd_state_forgotten = false;
	KUNIT_EXPECT_EQ(test, atcphy_restore_noirq(atcphy->dev), 0);
	KUNIT_EXPECT_FALSE(test, atcphy->pd_was_off);
	atcphy->cio_sleep.prepared = false;

	/* In-place thaw / test_resume / s2idle: neither fw_resume nor cold_restore. */
	flags.fw_resume = false;
	flags.cold_restore = false;
	for (size_t i = 0; i < ARRAY_SIZE(cases); i++) {
		struct property compatible = { .name = "compatible" };
		struct device_node np = { .properties = &compatible };

		atcphy->hw = cases[i].hw;
		atcphy->np = NULL;
		if (cases[i].compat) {
			compatible.value = (void *)cases[i].compat;
			compatible.length = strlen(cases[i].compat) + 1;
			atcphy->np = &np;
		}
		atcphy->pd_was_off = false;
		atcphy->pd_state_forgotten = false;

		KUNIT_EXPECT_EQ(test, atcphy_restore_noirq(atcphy->dev), 0);
		KUNIT_EXPECT_FALSE(test, atcphy->pd_was_off);

		KUNIT_EXPECT_EQ(test, atcphy_resume_noirq(atcphy->dev), 0);
		KUNIT_EXPECT_FALSE(test, atcphy->pd_was_off);

		KUNIT_EXPECT_EQ(test, atcphy_sleep_resume_noirq(atcphy->dev), 0);
		KUNIT_EXPECT_FALSE(test, atcphy->pd_was_off);
	}

	/* Firmware deep sleep marks pd_was_off on .resume_noirq, not .restore_noirq. */
	flags.fw_resume = true;
	flags.cold_restore = false;
	for (size_t i = 0; i < ARRAY_SIZE(cases); i++) {
		struct property compatible = { .name = "compatible" };
		struct device_node np = { .properties = &compatible };

		atcphy->hw = cases[i].hw;
		atcphy->np = NULL;
		if (cases[i].compat) {
			compatible.value = (void *)cases[i].compat;
			compatible.length = strlen(cases[i].compat) + 1;
			atcphy->np = &np;
		}
		atcphy->pd_was_off = false;
		atcphy->pd_state_forgotten = true;

		KUNIT_EXPECT_EQ(test, atcphy_restore_noirq(atcphy->dev), 0);
		KUNIT_EXPECT_FALSE(test, atcphy->pd_was_off);
		KUNIT_EXPECT_TRUE(test, atcphy->pd_state_forgotten);

		KUNIT_EXPECT_EQ(test, atcphy_sleep_resume_noirq(atcphy->dev), 0);
		KUNIT_EXPECT_EQ(test, atcphy->pd_was_off, cases[i].expect_pd_off);
		KUNIT_EXPECT_EQ(test, atcphy->pd_state_forgotten, !cases[i].expect_pd_off);
	}

	/* End-to-end restore_noirq -> restore replays the tracked DP mode on cold restore. */
	flags.fw_resume = false;
	flags.cold_restore = true;
	atcphy->hw = &atcphy_hw_t6030;
	atcphy->np = NULL;
	atcphy->dp_only = true;
	atcphy->mode = APPLE_ATCPHY_MODE_DP;
	atcphy->pd_was_off = false;
	atcphy->pd_state_forgotten = false;
	KUNIT_EXPECT_EQ(test, atcphy_restore_noirq(atcphy->dev), 0);
	KUNIT_EXPECT_TRUE(test, atcphy->pd_was_off);

	kunit_deactivate_static_stub(test, atcphy_resume_via_firmware);
	kunit_deactivate_static_stub(test, atcphy_hibernate_restored_cold);
	test->priv = &config;
	kunit_activate_static_stub(test, atcphy_configure, atcphy_test_configure_record);
	KUNIT_EXPECT_EQ(test, atcphy_resume(atcphy->dev), 0);
	KUNIT_EXPECT_EQ(test, config.calls, 1U);
	KUNIT_EXPECT_EQ(test, config.lane_requests, 1U);
	KUNIT_EXPECT_EQ(test, atcphy->mode, APPLE_ATCPHY_MODE_DP);
	KUNIT_EXPECT_FALSE(test, atcphy->pd_was_off);
	KUNIT_EXPECT_FALSE(test, atcphy->pd_state_forgotten);
}

static void atcphy_test_t8103_usb3_machine_scope(struct kunit *test)
{
	static const struct {
		const char *compatible;
		bool enabled;
	} cases[] = {
		{ "apple,t8103", true },
		{ "apple,t6000", false },
		{ "apple,t6001", false },
		{ "apple,t6002", false },
		{ "apple,t8112", false },
		{ "apple,t6020", false },
		{ "apple,t6021", false },
		{ "apple,t6022", false },
		{ "apple,t8122", false },
		{ "apple,t6030", false },
		{ "apple,t6031", false },
		{ "apple,t6034", false },
		{ "apple,t8140", false },
		{ "apple,t8142", false },
	};
	struct property compatible = { .name = "compatible" };
	struct device_node root = { .properties = &compatible };

	for (size_t i = 0; i < ARRAY_SIZE(cases); i++) {
		compatible.value = (void *)cases[i].compatible;
		compatible.length = strlen(cases[i].compatible) + 1;
		/* M2 and Pro/Max PHYs select this same fallback hardware row. */
		KUNIT_EXPECT_EQ(test, atcphy_has_t8103_usb3_workaround(&atcphy_hw_t8103, &root),
				cases[i].enabled);
		KUNIT_EXPECT_FALSE(test,
			atcphy_has_t8103_usb3_workaround(&atcphy_hw_t8122, &root));
	}
}

static const struct atcphy_hw *atcphy_test_match_hw(struct kunit *test,
						    const struct device_node *np)
{
	const struct of_device_id *match = of_match_node(atcphy_match, np);

	KUNIT_ASSERT_NOT_NULL(test, match);
	return match->data;
}

/*
 * Runtime idle power-off requires an explicit DT capability (apple,idle-power-off)
 * unless the hardware variant already defaults it on for older DTs, and a
 * power-domain hierarchy that can drop. T8112 ATC1 lacks apple,always-on on
 * ps_atc1_common (its PCIe child holds it) and must stay runtime-active unless
 * explicitly capable.
 */
static void atcphy_test_idle_power_off_dt(struct kunit *test)
{
	struct device_node *np;
	const struct atcphy_hw *hw;

	KUNIT_ASSERT_EQ(test, 0, of_overlay_apply_kunit(test, atc_idle_pm_test));

	np = of_find_node_by_path("/atc-idle-pm-test/atcphy1-t8112");
	KUNIT_ASSERT_NOT_NULL(test, np);
	of_node_put_kunit(test, np);
	hw = atcphy_test_match_hw(test, np);
	KUNIT_EXPECT_PTR_EQ(test, hw, &atcphy_hw_t8103);
	KUNIT_EXPECT_FALSE(test, atcphy_can_idle_power_off(hw, np, false));

	np = of_find_node_by_path("/atc-idle-pm-test/atcphy1-t8112-capable");
	KUNIT_ASSERT_NOT_NULL(test, np);
	of_node_put_kunit(test, np);
	hw = atcphy_test_match_hw(test, np);
	KUNIT_EXPECT_TRUE(test, atcphy_can_idle_power_off(hw, np, false));

	np = of_find_node_by_path("/atc-idle-pm-test/atcphy0-t8103");
	KUNIT_ASSERT_NOT_NULL(test, np);
	of_node_put_kunit(test, np);
	hw = atcphy_test_match_hw(test, np);
	KUNIT_EXPECT_TRUE(test, atcphy_can_idle_power_off(hw, np, false));
	/* T8122 and T6030 use the same DT opt-in as T8103. */
	KUNIT_EXPECT_TRUE(test, atcphy_can_idle_power_off(&atcphy_hw_t8122, np, false));
	KUNIT_EXPECT_TRUE(test, atcphy_can_idle_power_off(&atcphy_hw_t6030, np, false));
	/* Variants without state restoration never idle-power-off even if DT asks. */
	KUNIT_EXPECT_FALSE(test, atcphy_can_idle_power_off(&atcphy_hw_t8152, np, false));

	np = of_find_node_by_path("/atc-idle-pm-test/atcphy0-t8103-legacy");
	KUNIT_ASSERT_NOT_NULL(test, np);
	of_node_put_kunit(test, np);
	hw = atcphy_test_match_hw(test, np);
	KUNIT_EXPECT_FALSE(test, atcphy_can_idle_power_off(hw, np, false));
	KUNIT_EXPECT_FALSE(test, atcphy_can_idle_power_off(&atcphy_hw_t8122, np, false));
	KUNIT_EXPECT_FALSE(test, atcphy_can_idle_power_off(&atcphy_hw_t6030, np, false));

	np = of_find_node_by_path("/atc-idle-pm-test/atcphy0-t8103-aon");
	KUNIT_ASSERT_NOT_NULL(test, np);
	of_node_put_kunit(test, np);
	hw = atcphy_test_match_hw(test, np);
	KUNIT_EXPECT_FALSE(test, atcphy_can_idle_power_off(hw, np, false));

	np = of_find_node_by_path("/atc-idle-pm-test/atcphy0-t8132");
	KUNIT_ASSERT_NOT_NULL(test, np);
	of_node_put_kunit(test, np);
	hw = atcphy_test_match_hw(test, np);
	KUNIT_EXPECT_PTR_EQ(test, hw, &atcphy_hw_t8132);
	KUNIT_EXPECT_TRUE(test, atcphy_can_idle_power_off(hw, np, false));

	/* T6030 DP-only PHY attaches to ps_atc3_usb (parents ps_atc3_usb_aon, ps_atc3_common). */
	np = of_find_node_by_path("/atc-idle-pm-test/atcphy3-t6030-dp-usb");
	KUNIT_ASSERT_NOT_NULL(test, np);
	of_node_put_kunit(test, np);
	hw = atcphy_test_match_hw(test, np);
	KUNIT_EXPECT_PTR_EQ(test, hw, &atcphy_hw_t6030);
	KUNIT_EXPECT_TRUE(test, atcphy_can_idle_power_off(hw, np, true));

	/* T6030 DP-only PHY attaches directly to ps_atc3_common under always-on ps_lw30. */
	np = of_find_node_by_path("/atc-idle-pm-test/atcphy3-t6030-dp");
	KUNIT_ASSERT_NOT_NULL(test, np);
	of_node_put_kunit(test, np);
	hw = atcphy_test_match_hw(test, np);
	KUNIT_EXPECT_PTR_EQ(test, hw, &atcphy_hw_t6030);
	KUNIT_EXPECT_TRUE(test, atcphy_can_idle_power_off(hw, np, true));
	KUNIT_EXPECT_FALSE(test, atcphy_can_idle_power_off(hw, np, false));

	np = of_find_node_by_path("/atc-idle-pm-test/atcphy3-t6030-dp-aon");
	KUNIT_ASSERT_NOT_NULL(test, np);
	of_node_put_kunit(test, np);
	hw = atcphy_test_match_hw(test, np);
	KUNIT_EXPECT_FALSE(test, atcphy_can_idle_power_off(hw, np, true));

	KUNIT_EXPECT_FALSE(test, atcphy_can_idle_power_off(&atcphy_hw_t8103, NULL, false));
	KUNIT_EXPECT_FALSE(test, atcphy_can_idle_power_off(&atcphy_hw_t6030, NULL, true));
}

static struct kunit_case atcphy_mux_test_cases[] = {
	KUNIT_CASE(atcphy_test_t8103_usb3_machine_scope),
	KUNIT_CASE(atcphy_test_idle_power_off_dt),
	KUNIT_CASE(atcphy_test_target_mode),
	KUNIT_CASE(atcphy_test_target_mode_fixed_hub),
	KUNIT_CASE(atcphy_test_target_mode_t8132),
	KUNIT_CASE(atcphy_test_t8132_device_role_usb2),
	KUNIT_CASE(atcphy_test_usb3_validate_device),
	KUNIT_CASE(atcphy_test_target_mode_t8132_cio),
	KUNIT_CASE(atcphy_test_noop_same_mode),
	KUNIT_CASE(atcphy_test_noop_needs_work),
	KUNIT_CASE(atcphy_test_usb3_port_ready),
	KUNIT_CASE(atcphy_test_update_skips_usb),
	KUNIT_CASE(atcphy_test_update_takes_usb),
	KUNIT_CASE(atcphy_test_update_port_order),
	KUNIT_CASE(atcphy_test_update_port_failure),
	KUNIT_CASE(atcphy_test_update_port_owed),
	KUNIT_CASE(atcphy_test_update_port_retry),
	KUNIT_CASE(atcphy_test_update_port_unowed),
	KUNIT_CASE(atcphy_test_sleep_ss_up),
	KUNIT_CASE(atcphy_test_update_unsupported),
	KUNIT_CASE(atcphy_test_update_port_taken),
	KUNIT_CASE(atcphy_test_update_after_other),
	KUNIT_CASE(atcphy_test_set_port_on),
	KUNIT_CASE(atcphy_test_host_start),
	KUNIT_CASE(atcphy_test_stopped_power_off),
	KUNIT_CASE(atcphy_test_stopped_power_off_dp),
	KUNIT_CASE(atcphy_test_stopped_reset),
	KUNIT_CASE(atcphy_test_legacy_stopped_power_off),
	KUNIT_CASE(atcphy_test_legacy_stopped_reset),
	KUNIT_CASE(atcphy_test_legacy_live_lock),
	KUNIT_CASE(atcphy_test_host_start_without_usb3),
	KUNIT_CASE(atcphy_test_host_start_pipe_retry),
	KUNIT_CASE(atcphy_test_sleep_ss_up_mode_changed),
	KUNIT_CASE(atcphy_test_election_held_safe),
	KUNIT_CASE(atcphy_test_election_held_usb),
	KUNIT_CASE(atcphy_test_boot_pipe_retry),
	KUNIT_CASE(atcphy_test_transient_timeouts),
#if IS_REACHABLE(CONFIG_USB)
	KUNIT_CASE(atcphy_test_usb3_root),
#endif
	KUNIT_CASE(atcphy_test_safe_after_poweroff),
	KUNIT_CASE(atcphy_test_locked_safe_after_poweroff),
	KUNIT_CASE(atcphy_test_safe_live_pipe),
	KUNIT_CASE(atcphy_test_usb2_init_after_safe),
	{}
};

static struct kunit_suite atcphy_mux_test_suite = {
	.name = "phy-apple-atc-mux",
	.test_cases = atcphy_mux_test_cases,
};

kunit_test_suite(atcphy_mux_test_suite);

static struct kunit_case atcphy_t8132_pm_test_cases[] = {
	KUNIT_CASE(atcphy_test_t8132_rpm_busy),
	KUNIT_CASE(atcphy_test_t8132_rpm_hold),
	KUNIT_CASE(atcphy_test_t8132_restore_idle),
	KUNIT_CASE(atcphy_test_t8132_restore_mode),
	KUNIT_CASE(atcphy_test_t6030_restore_pipe_park_fail),
	KUNIT_CASE(atcphy_test_t6030_restore_dp_mode_fail),
	KUNIT_CASE(atcphy_test_resume_noirq_hibernation_cold_restore),
#ifdef CONFIG_SUSPEND
	KUNIT_CASE(atcphy_test_t8132_system_suspend),
	KUNIT_CASE(atcphy_test_cio_pd_hold_eligibility),
	KUNIT_CASE(atcphy_test_usb4_cio_pd_hold_suspend),
	KUNIT_CASE(atcphy_test_cio_sleep_s2idle_plan),
#endif
	{}
};

static struct kunit_suite atcphy_t8132_pm_test_suite = {
	.name = "phy-apple-atc-t8132-pm",
	.test_cases = atcphy_t8132_pm_test_cases,
};

kunit_test_suite(atcphy_t8132_pm_test_suite);

#define ATCPHY_TEST_T8152_LANE0_UP                                            \
	(ACIOPHY_T8152_AON_LANE_SLEEP_SMALL | ACIOPHY_T8152_AON_LANE_SLEEP_BIG |  \
	 ACIOPHY_T8152_AON_LANE_AHB_RESET_N)

/*
 * A T8152 fixed-USB3 PHY over zeroed memory in place of its ATC window, up to
 * the sync reset. Its USB controller's DARTs sit at the T8103 offsets of the
 * power and reset block: mark those words to see that nothing writes them.
 */
static struct apple_atcphy *atcphy_test_alloc_t8152(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_dev(test, false);
	void *core = kunit_kzalloc(test, ATCPHY_T8152_SYNC_RESET + 4, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, core);
	atcphy->regs.core = (__force void __iomem *)core;
	atcphy->hw = &atcphy_hw_t8152;
	atcphy->fixed_usb3 = true;
	writel(0xdeadbeef, atcphy->regs.core + ATCPHY_POWER_CTRL);
	writel(0xdeadbeef, atcphy->regs.core + ATCPHY_MISC);

	return atcphy;
}

static void atcphy_test_t8152_untouched(struct kunit *test, struct apple_atcphy *atcphy)
{
	KUNIT_EXPECT_EQ(test, readl(atcphy->regs.core + ATCPHY_POWER_CTRL), 0xdeadbeefU);
	KUNIT_EXPECT_EQ(test, readl(atcphy->regs.core + ATCPHY_MISC), 0xdeadbeefU);
}

/* USB3: lane 0 powered up, crossbar 0x110, no lane mode register, lane swap bit 1 */
static void atcphy_test_t8152_lanes(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_t8152(test);
	void __iomem *core = atcphy->regs.core;

	writel(ACIOPHY_T8152_AON_LANE_CLAMP_EN, core + ACIOPHY_T8152_AON_LANE0);
	writel(ATCPHY_T8152_MISC_LANE_SWAP, core + ATCPHY_T8152_CFG_OFFSET + ATCPHY_MISC);

	atcphy_lanes_up_t8152(atcphy, APPLE_ATCPHY_MODE_USB3);
	KUNIT_EXPECT_EQ(test, readl(core + ACIOPHY_T8152_AON_LANE0), ATCPHY_TEST_T8152_LANE0_UP);
	KUNIT_EXPECT_EQ(test, readl(core + ACIOPHY_T8152_AON_SLEEP_CTRL2),
			ACIOPHY_T8152_AON_SLEEP_CTRL2_RXA_LFPS_SMALL(0) |
			ACIOPHY_T8152_AON_SLEEP_CTRL2_RXA_LFPS_BIG(0));
	KUNIT_EXPECT_EQ(test, readl(core + ACIOPHY_CROSSBAR_T8103), 0x110U);

	KUNIT_EXPECT_EQ(test, atcphy_configure_lanes(atcphy, APPLE_ATCPHY_MODE_USB3), 0);
	KUNIT_EXPECT_EQ(test, readl(core + ACIOPHY_CROSSBAR_T8103), 0x110U);
	KUNIT_EXPECT_EQ(test, readl(core + ACIOPHY_LANE_MODE_T8103), 0U);
	KUNIT_EXPECT_EQ(test, readl(core + ATCPHY_T8152_CFG_OFFSET + ATCPHY_MISC), 0U);
	atcphy_test_t8152_untouched(test, atcphy);
}

/* Power-up and power-down go to the block at 0x60000 and the sync reset at 0x60030 */
static void atcphy_test_t8152_power(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_t8152(test);
	void __iomem *core = atcphy->regs.core;
	u32 ctrl = ATCPHY_T8152_CFG_OFFSET + ATCPHY_POWER_CTRL;
	u32 stat = ATCPHY_T8152_CFG_OFFSET + ATCPHY_POWER_STAT;

	writel(ATCPHY_POWER_CLAMP_EN, core + ctrl);
	writel(ATCPHY_POWER_SLEEP_SMALL | ATCPHY_POWER_SLEEP_BIG, core + stat);
	KUNIT_EXPECT_EQ(test, atcphy_power_on(atcphy), 0);
	KUNIT_EXPECT_EQ(test, readl(core + ctrl), ATCPHY_POWER_SLEEP_SMALL |
			ATCPHY_POWER_SLEEP_BIG | ATCPHY_POWER_APB_RESET_N);
	KUNIT_EXPECT_EQ(test, readl(core + ATCPHY_T8152_SYNC_RESET), ATCPHY_MISC_RESET_N);
	atcphy_test_t8152_untouched(test, atcphy);

	writel(ATCPHY_TEST_T8152_LANE0_UP, core + ACIOPHY_T8152_AON_LANE0);
	writel(0, core + stat);
	KUNIT_EXPECT_EQ(test, atcphy_power_off(atcphy), 0);
	KUNIT_EXPECT_EQ(test, readl(core + ctrl), ATCPHY_POWER_CLAMP_EN);
	KUNIT_EXPECT_EQ(test, readl(core + ATCPHY_T8152_SYNC_RESET), 0U);
	KUNIT_EXPECT_EQ(test, readl(core + ACIOPHY_T8152_AON_LANE0),
			ACIOPHY_T8152_AON_LANE_CLAMP_EN);
	atcphy_test_t8152_untouched(test, atcphy);
}

/*
 * The T8152 PIPE handler does not acknowledge the lock: the request is made
 * and the PIPE changes under it without waiting. Its release then finds the
 * acknowledge clear at once.
 */
static void atcphy_test_t8152_pipe_lock(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_t8152(test);
	void *pipehandler = kunit_kzalloc(test, PIPEHANDLER_NONSELECTED_OVERRIDE + 4,
					  GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, pipehandler);
	atcphy->regs.pipehandler = (__force void __iomem *)pipehandler;
	KUNIT_EXPECT_EQ(test, atcphy_pipehandler_lock(atcphy), 0);
	KUNIT_EXPECT_EQ(test, readl(atcphy->regs.pipehandler + PIPEHANDLER_LOCK_REQ),
			PIPEHANDLER_LOCK_EN);
	KUNIT_EXPECT_EQ(test, atcphy_pipehandler_unlock(atcphy), 0);
	KUNIT_EXPECT_EQ(test, readl(atcphy->regs.pipehandler + PIPEHANDLER_LOCK_REQ), 0U);
}

/*
 * Without its tunables (a loader that copies none) a T8152 PHY runs USB2
 * alone: every other mode is refused before a register is written.
 */
static void atcphy_test_t8152_no_tunables(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_t8152(test);
	void __iomem *core = atcphy->regs.core;
	static const enum atcphy_mode refused[] = {
		APPLE_ATCPHY_MODE_USB3, APPLE_ATCPHY_MODE_USB3_DP, APPLE_ATCPHY_MODE_USB4,
		APPLE_ATCPHY_MODE_TBT, APPLE_ATCPHY_MODE_DP,
	};

	atcphy->ss_tunables = false;
	writel(ACIOPHY_T8152_AON_LANE_CLAMP_EN, core + ACIOPHY_T8152_AON_LANE0);
	mutex_init(&atcphy->lock);
	guard(mutex)(&atcphy->lock);
	for (size_t i = 0; i < ARRAY_SIZE(refused); i++)
		KUNIT_EXPECT_EQ(test, atcphy_configure(atcphy, refused[i]), -EOPNOTSUPP);
	/* USB4 from the Type-C mux: refused before the power domains come up */
	KUNIT_EXPECT_EQ(test, atcphy_cio_start(atcphy, APPLE_ATCPHY_MODE_USB4), -EOPNOTSUPP);
	KUNIT_EXPECT_FALSE(test, atcphy->cio_powered);
	KUNIT_EXPECT_EQ(test, readl(core + ACIOPHY_T8152_AON_LANE0),
			ACIOPHY_T8152_AON_LANE_CLAMP_EN);
	KUNIT_EXPECT_EQ(test, readl(core + ACIOPHY_CROSSBAR_T8103), 0U);
	atcphy_test_t8152_untouched(test, atcphy);
}

/* Both LFPS receivers of a lane on */
static u32 atcphy_test_t8152_lfps(unsigned int lane)
{
	return ACIOPHY_T8152_AON_SLEEP_CTRL2_RXA_LFPS_SMALL(lane) |
	       ACIOPHY_T8152_AON_SLEEP_CTRL2_RXA_LFPS_BIG(lane);
}

/*
 * CIO on a rear port: both lanes powered up one after the other, the USB4
 * crossbar by the orientation, the lane swap for a reversed plug too, and on
 * the way down both lanes clamped, their LFPS receivers off and AUX clamped.
 */
static void atcphy_test_t8152_cio_lanes(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_t8152(test);
	void __iomem *core = atcphy->regs.core;
	u32 ctrl = ATCPHY_T8152_CFG_OFFSET + ATCPHY_POWER_CTRL;
	u32 misc = ATCPHY_T8152_CFG_OFFSET + ATCPHY_MISC;

	atcphy->fixed_usb3 = false;
	atcphy->cio_only = true;
	for (int reversed = 0; reversed < 2; reversed++) {
		atcphy->swap_lanes = reversed;
		writel(ACIOPHY_T8152_AON_LANE_CLAMP_EN, core + ACIOPHY_T8152_AON_LANE(0));
		writel(ACIOPHY_T8152_AON_LANE_CLAMP_EN, core + ACIOPHY_T8152_AON_LANE(1));
		writel(ACIOPHY_T8152_AON_SLEEP_CTRL2_AUX_CLAMP_EN,
		       core + ACIOPHY_T8152_AON_SLEEP_CTRL2);
		writel(reversed ? 0 : ATCPHY_T8152_MISC_LANE_SWAP, core + misc);
		writel(ACIOPHY_CROSSBAR_DP_SINGLE_PMA_UNK100 << 5 | ACIOPHY_CROSSBAR_DP_BOTH_PMA,
		       core + ACIOPHY_CROSSBAR_T8103);

		atcphy_lanes_up_t8152(atcphy, APPLE_ATCPHY_MODE_USB4);
		KUNIT_EXPECT_EQ(test, readl(core + ACIOPHY_T8152_AON_LANE(0)),
				ATCPHY_TEST_T8152_LANE0_UP);
		KUNIT_EXPECT_EQ(test, readl(core + ACIOPHY_T8152_AON_LANE(1)),
				ATCPHY_TEST_T8152_LANE0_UP);
		KUNIT_EXPECT_EQ(test, readl(core + ACIOPHY_T8152_AON_SLEEP_CTRL2),
				ACIOPHY_T8152_AON_SLEEP_CTRL2_AUX_CLAMP_EN |
				atcphy_test_t8152_lfps(0) | atcphy_test_t8152_lfps(1));
		KUNIT_EXPECT_EQ(test, readl(core + ACIOPHY_CROSSBAR_T8103),
				(u32)ACIOPHY_CROSSBAR_DP_BOTH_PMA | reversed);

		KUNIT_EXPECT_EQ(test, atcphy_configure_lanes(atcphy, APPLE_ATCPHY_MODE_USB4), 0);
		KUNIT_EXPECT_EQ(test, readl(core + ACIOPHY_CROSSBAR_T8103), (u32)reversed);
		KUNIT_EXPECT_EQ(test, readl(core + misc),
				reversed ? ATCPHY_T8152_MISC_LANE_SWAP : 0U);

		atcphy->mode = APPLE_ATCPHY_MODE_USB4;
		writel(ATCPHY_POWER_APB_RESET_N, core + ctrl);
		atcphy_lanes_down_t8152(atcphy);
		KUNIT_EXPECT_EQ(test, readl(core + ACIOPHY_T8152_AON_LANE(0)),
				ACIOPHY_T8152_AON_LANE_CLAMP_EN);
		KUNIT_EXPECT_EQ(test, readl(core + ACIOPHY_T8152_AON_LANE(1)),
				ACIOPHY_T8152_AON_LANE_CLAMP_EN);
		KUNIT_EXPECT_EQ(test, readl(core + ACIOPHY_T8152_AON_SLEEP_CTRL2),
				ACIOPHY_T8152_AON_SLEEP_CTRL2_AUX_CLAMP_EN);
		atcphy->mode = APPLE_ATCPHY_MODE_OFF;
		atcphy_test_t8152_untouched(test, atcphy);
	}
}

/* A lane power-down with the register bus in reset leaves the lanes alone */
static void atcphy_test_t8152_lanes_bus_reset(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_t8152(test);
	void __iomem *core = atcphy->regs.core;

	writel(ATCPHY_TEST_T8152_LANE0_UP, core + ACIOPHY_T8152_AON_LANE0);
	writel(ATCPHY_POWER_CLAMP_EN, core + ATCPHY_T8152_CFG_OFFSET + ATCPHY_POWER_CTRL);
	atcphy_lanes_down_t8152(atcphy);
	KUNIT_EXPECT_EQ(test, readl(core + ACIOPHY_T8152_AON_LANE0), ATCPHY_TEST_T8152_LANE0_UP);
}

/* USB3, USB4 and Thunderbolt map to their modes; DP and SAFE leave the PHY off. */
static void atcphy_test_cio_target_mode(struct kunit *test)
{
	struct typec_altmode dp = { .svid = USB_TYPEC_DP_SID };
	struct typec_altmode tbt = { .svid = USB_TYPEC_TBT_SID };
	struct enter_usb_data usb4 = { .eudo = FIELD_PREP(EUDO_USB_MODE_MASK, EUDO_USB_MODE_USB4) };
	struct enter_usb_data usb3 = { .eudo = FIELD_PREP(EUDO_USB_MODE_MASK, EUDO_USB_MODE_USB3) };
	struct enter_usb_data usb2 = { .eudo = FIELD_PREP(EUDO_USB_MODE_MASK, EUDO_USB_MODE_USB2) };
	struct typec_mux_state state = { .mode = TYPEC_MODE_USB4, .data = &usb4 };

	KUNIT_EXPECT_EQ(test, atcphy_cio_target_mode(&state), APPLE_ATCPHY_MODE_USB4);
	state.data = &usb3;
	KUNIT_EXPECT_EQ(test, atcphy_cio_target_mode(&state), APPLE_ATCPHY_MODE_USB3);
	state.data = &usb2;
	KUNIT_EXPECT_EQ(test, atcphy_cio_target_mode(&state), APPLE_ATCPHY_MODE_OFF);
	state.data = NULL;
	KUNIT_EXPECT_EQ(test, atcphy_cio_target_mode(&state), APPLE_ATCPHY_MODE_OFF);
	state.alt = &tbt;
	state.mode = TYPEC_TBT_MODE;
	KUNIT_EXPECT_EQ(test, atcphy_cio_target_mode(&state), APPLE_ATCPHY_MODE_TBT);
	state.mode = TYPEC_STATE_SAFE;
	KUNIT_EXPECT_EQ(test, atcphy_cio_target_mode(&state), APPLE_ATCPHY_MODE_OFF);
	state.alt = &dp;
	state.mode = TYPEC_DP_STATE_D;
	KUNIT_EXPECT_EQ(test, atcphy_cio_target_mode(&state), APPLE_ATCPHY_MODE_OFF);
	state.alt = NULL;
	state.mode = TYPEC_STATE_USB;
	KUNIT_EXPECT_EQ(test, atcphy_cio_target_mode(&state), APPLE_ATCPHY_MODE_USB3);
	state.mode = TYPEC_STATE_SAFE;
	KUNIT_EXPECT_EQ(test, atcphy_cio_target_mode(&state), APPLE_ATCPHY_MODE_OFF);
}

/* Reversed USB3 on a Type-C port powers up lane 1 alone with swapped crossbar and lane swap. */
static void atcphy_test_t8152_usb3_reversed_lanes(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_t8152(test);
	void __iomem *core = atcphy->regs.core;
	u32 ctrl = ATCPHY_T8152_CFG_OFFSET + ATCPHY_POWER_CTRL;
	u32 misc = ATCPHY_T8152_CFG_OFFSET + ATCPHY_MISC;

	atcphy->fixed_usb3 = false;
	atcphy->cio_only = true;
	atcphy->swap_lanes = true;
	writel(ACIOPHY_T8152_AON_LANE_CLAMP_EN, core + ACIOPHY_T8152_AON_LANE(0));
	writel(ACIOPHY_T8152_AON_LANE_CLAMP_EN, core + ACIOPHY_T8152_AON_LANE(1));
	writel(ACIOPHY_T8152_AON_SLEEP_CTRL2_AUX_CLAMP_EN,
	       core + ACIOPHY_T8152_AON_SLEEP_CTRL2);
	writel(0, core + misc);

	atcphy_lanes_up_t8152(atcphy, APPLE_ATCPHY_MODE_USB3);
	KUNIT_EXPECT_EQ(test, readl(core + ACIOPHY_T8152_AON_LANE(0)),
			ACIOPHY_T8152_AON_LANE_CLAMP_EN);
	KUNIT_EXPECT_EQ(test, readl(core + ACIOPHY_T8152_AON_LANE(1)),
			ATCPHY_TEST_T8152_LANE0_UP);
	KUNIT_EXPECT_EQ(test, readl(core + ACIOPHY_T8152_AON_SLEEP_CTRL2),
			ACIOPHY_T8152_AON_SLEEP_CTRL2_AUX_CLAMP_EN |
			atcphy_test_t8152_lfps(1));
	KUNIT_EXPECT_EQ(test, readl(core + ACIOPHY_CROSSBAR_T8103), 0x111U);

	KUNIT_EXPECT_EQ(test, atcphy_configure_lanes(atcphy, APPLE_ATCPHY_MODE_USB3), 0);
	KUNIT_EXPECT_EQ(test, readl(core + ACIOPHY_CROSSBAR_T8103), 0x111U);
	KUNIT_EXPECT_EQ(test, readl(core + misc), ATCPHY_T8152_MISC_LANE_SWAP);

	atcphy->mode = APPLE_ATCPHY_MODE_USB3;
	writel(ATCPHY_POWER_APB_RESET_N, core + ctrl);
	atcphy_lanes_down_t8152(atcphy);
	KUNIT_EXPECT_EQ(test, readl(core + ACIOPHY_T8152_AON_LANE(0)),
			ACIOPHY_T8152_AON_LANE_CLAMP_EN);
	KUNIT_EXPECT_EQ(test, readl(core + ACIOPHY_T8152_AON_LANE(1)),
			ACIOPHY_T8152_AON_LANE_CLAMP_EN);
	KUNIT_EXPECT_EQ(test, readl(core + ACIOPHY_T8152_AON_SLEEP_CTRL2),
			ACIOPHY_T8152_AON_SLEEP_CTRL2_AUX_CLAMP_EN);
	atcphy_test_t8152_untouched(test, atcphy);
}

/* TBT uses both CIO lanes without a PIPE backend; USB4 and USB3 use PIPE. */
static void atcphy_test_t8152_tbt_and_usb4_pipe(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_t8152(test);
	void __iomem *core = atcphy->regs.core;

	atcphy->fixed_usb3 = false;
	atcphy->cio_only = true;
	KUNIT_EXPECT_TRUE(test, atcphy_cio_mode_uses_pipe(atcphy, APPLE_ATCPHY_MODE_USB3));
	KUNIT_EXPECT_TRUE(test, atcphy_cio_mode_uses_pipe(atcphy, APPLE_ATCPHY_MODE_USB4));
	KUNIT_EXPECT_FALSE(test, atcphy_cio_mode_uses_pipe(atcphy, APPLE_ATCPHY_MODE_TBT));
	KUNIT_EXPECT_FALSE(test, atcphy_cio_mode_uses_pipe(atcphy, APPLE_ATCPHY_MODE_OFF));

	writel(ACIOPHY_T8152_AON_LANE_CLAMP_EN, core + ACIOPHY_T8152_AON_LANE(0));
	writel(ACIOPHY_T8152_AON_LANE_CLAMP_EN, core + ACIOPHY_T8152_AON_LANE(1));
	writel(ACIOPHY_T8152_AON_SLEEP_CTRL2_AUX_CLAMP_EN,
	       core + ACIOPHY_T8152_AON_SLEEP_CTRL2);
	atcphy->swap_lanes = true;
	atcphy_lanes_up_t8152(atcphy, APPLE_ATCPHY_MODE_TBT);
	KUNIT_EXPECT_EQ(test, readl(core + ACIOPHY_T8152_AON_LANE(0)),
			ATCPHY_TEST_T8152_LANE0_UP);
	KUNIT_EXPECT_EQ(test, readl(core + ACIOPHY_T8152_AON_LANE(1)),
			ATCPHY_TEST_T8152_LANE0_UP);
	KUNIT_EXPECT_EQ(test, readl(core + ACIOPHY_CROSSBAR_T8103), 1U);
}

/* Pin D USB3 lane bring-up/teardown leaves the active DP lane and AUX bits intact. */
static void atcphy_test_t8152_dp_usb3_lane(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_t8152(test);
	void __iomem *core = atcphy->regs.core;
	u32 ctrl = ATCPHY_T8152_CFG_OFFSET + ATCPHY_POWER_CTRL;
	u32 dp_aux_and_lane0 = ACIOPHY_T8152_AON_SLEEP_CTRL2_AUX_SLEEP_SMALL |
			       ACIOPHY_T8152_AON_SLEEP_CTRL2_AUX_SLEEP_BIG |
			       atcphy_test_t8152_lfps(0);

	writel(ATCPHY_POWER_APB_RESET_N, core + ctrl);
	writel(ATCPHY_TEST_T8152_LANE0_UP, core + ACIOPHY_T8152_AON_LANE(0));
	writel(ACIOPHY_T8152_AON_LANE_CLAMP_EN, core + ACIOPHY_T8152_AON_LANE(1));
	writel(dp_aux_and_lane0, core + ACIOPHY_T8152_AON_SLEEP_CTRL2);

	atcphy_cio_dp_usb3_lane_up(atcphy, 1);
	KUNIT_EXPECT_EQ(test, readl(core + ACIOPHY_T8152_AON_LANE(0)),
			ATCPHY_TEST_T8152_LANE0_UP);
	KUNIT_EXPECT_EQ(test, readl(core + ACIOPHY_T8152_AON_LANE(1)),
			ATCPHY_TEST_T8152_LANE0_UP);
	KUNIT_EXPECT_EQ(test, readl(core + ACIOPHY_T8152_AON_SLEEP_CTRL2),
			dp_aux_and_lane0 | atcphy_test_t8152_lfps(1));

	atcphy_cio_dp_usb3_lane_down(atcphy, 1);
	KUNIT_EXPECT_EQ(test, readl(core + ACIOPHY_T8152_AON_LANE(0)),
			ATCPHY_TEST_T8152_LANE0_UP);
	KUNIT_EXPECT_EQ(test, readl(core + ACIOPHY_T8152_AON_LANE(1)),
			ACIOPHY_T8152_AON_LANE_CLAMP_EN);
	KUNIT_EXPECT_EQ(test, readl(core + ACIOPHY_T8152_AON_SLEEP_CTRL2),
			dp_aux_and_lane0);
}

/* The PHY is idle only as its power-up leaves it */
static void atcphy_test_t8152_cio_idle(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_t8152(test);
	void __iomem *core = atcphy->regs.core;
	u32 ctrl = ATCPHY_T8152_CFG_OFFSET + ATCPHY_POWER_CTRL;
	u32 stat = ATCPHY_T8152_CFG_OFFSET + ATCPHY_POWER_STAT;

	writel(ATCPHY_POWER_CLAMP_EN, core + ctrl);
	KUNIT_EXPECT_TRUE(test, atcphy_cio_idle(atcphy));
	/* the display driver's DisplayPort setup */
	writel(0x1b, core + ctrl);
	KUNIT_EXPECT_FALSE(test, atcphy_cio_idle(atcphy));
	writel(ATCPHY_POWER_CLAMP_EN, core + ctrl);
	writel(ATCPHY_POWER_SLEEP_SMALL, core + stat);
	KUNIT_EXPECT_FALSE(test, atcphy_cio_idle(atcphy));
	writel(0, core + stat);
	writel(ATCPHY_MISC_RESET_N, core + ATCPHY_T8152_SYNC_RESET);
	KUNIT_EXPECT_FALSE(test, atcphy_cio_idle(atcphy));
}

/*
 * T8152 Type-C eUSB2 hotplug reset: leaves a live boot connection untouched,
 * resets the eUSB2 PHY after a disconnect->reconnect cycle, and resets on
 * initial attach when HOSTDISCONNECT is latched (port empty at boot).
 */
static void atcphy_test_t8152_usb2_hotplug_reset(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_t8152(test);
	void *usb2phy_buf, *usb2evt_buf;
	void __iomem *usb2phy;
	void __iomem *usb2evt;
	u32 sig_host = USB2PHY_SIG_HOST | USB2PHY_SIG_VBUSDET_FORCE_VAL |
		       USB2PHY_SIG_VBUSDET_FORCE_EN;

	usb2phy_buf = kunit_kzalloc(test, 0x40, GFP_KERNEL);
	usb2evt_buf = kunit_kzalloc(test, 0x40, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, usb2phy_buf);
	KUNIT_ASSERT_NOT_NULL(test, usb2evt_buf);
	usb2phy = (__force void __iomem *)usb2phy_buf;
	usb2evt = (__force void __iomem *)usb2evt_buf;
	atcphy->cio_only = true;
	atcphy->regs.usb2phy = usb2phy;
	atcphy->regs.usb2evt = usb2evt;
	mutex_init(&atcphy->lock);

	/* Live boot connection (HOSTDISCONNECT clear): no reset on initial orientation */
	writel(USB2PHY_USBCTL_RUN, usb2phy + USB2PHY_USBCTL);
	writel(sig_host, usb2phy + USB2PHY_SIG);
	writel(1, usb2evt + USB2EVT_UTMI_CNT);
	KUNIT_EXPECT_EQ(test, atcphy_set_orientation(atcphy, TYPEC_ORIENTATION_NORMAL), 0);
	KUNIT_EXPECT_EQ(test, readl(usb2evt + ATCPHY_EVT_USB2_CTL), 0U);

	/* Unplug marks reset pending; replug re-initializes the eUSB2 PHY */
	KUNIT_EXPECT_EQ(test, atcphy_set_orientation(atcphy, TYPEC_ORIENTATION_NONE), 0);
	KUNIT_EXPECT_TRUE(test, atcphy->usb2_need_reset);
	KUNIT_EXPECT_EQ(test, atcphy_set_orientation(atcphy, TYPEC_ORIENTATION_REVERSE), 0);
	KUNIT_EXPECT_FALSE(test, atcphy->usb2_need_reset);
	KUNIT_EXPECT_EQ(test, readl(usb2phy + USB2PHY_USBCTL) & USB2PHY_USBCTL_USB_MODE,
			(u32)USB2PHY_USBCTL_RUN);
	KUNIT_EXPECT_EQ(test, readl(usb2phy + USB2PHY_CTL), (u32)USB2PHY_CTL_APB_RESET_N);
	KUNIT_EXPECT_EQ(test, readl(usb2phy + USB2PHY_SIG) & sig_host, sig_host);
	KUNIT_EXPECT_EQ(test, readl(usb2evt + ATCPHY_EVT_USB2_CTL),
			(u32)(ATCPHY_EVT_USB2_CTL_LOAD_CNT | ATCPHY_EVT_USB2_CTL_EVT_EN));

	/* First hotplug into a port that was empty at boot (HOSTDISCONNECT latched) */
	writel(0, usb2evt + ATCPHY_EVT_USB2_CTL);
	writel(sig_host | USB2PHY_SIG_HOSTDISCONNECT, usb2phy + USB2PHY_SIG);
	KUNIT_EXPECT_EQ(test, atcphy_set_orientation(atcphy, TYPEC_ORIENTATION_NORMAL), 0);
	KUNIT_EXPECT_EQ(test, readl(usb2evt + ATCPHY_EVT_USB2_CTL),
			(u32)(ATCPHY_EVT_USB2_CTL_LOAD_CNT | ATCPHY_EVT_USB2_CTL_EVT_EN));
}

static int atcphy_test_t8152_lock_ok(struct apple_atcphy *atcphy)
{
	return 0;
}

static int atcphy_test_t8152_configure_checked(struct apple_atcphy *atcphy,
					       enum atcphy_mode mode)
{
	if (atcphy->pipe_pending)
		return -EBUSY;
	atcphy->mode = mode;
	atcphy->mode_dirty = false;
	return 0;
}

/*
 * A failed USB3 PIPE routing leaves pipe_state at DUMMY with pipe_pending set.
 * atcphy_cio_in_mode() must reject pipe_pending, and atcphy_cio_stop() must
 * still park the pipehandler so atcphy_configure(OFF) does not wedge at -EBUSY.
 */
static void atcphy_test_t8152_pipe_pending_rollback(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_t8152(test);
	struct dev_pm_domain_list empty_pds = { .num_pds = 0 };
	void *pipehandler = kunit_kzalloc(test, 0x40, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, pipehandler);
	mutex_init(&atcphy->lock);
	atcphy->regs.pipehandler = (__force void __iomem *)pipehandler;
	atcphy->cio_only = true;
	atcphy->cio_pds = &empty_pds;
	atcphy->usb3_tunables = true;
	atcphy->host_active = true;
	atcphy->cio_powered = true;
	atcphy->mode = APPLE_ATCPHY_MODE_USB3;
	atcphy->pipe_state = ATCPHY_PIPEHANDLER_STATE_DUMMY;
	atcphy->pipe_pending = true;

	KUNIT_EXPECT_FALSE(test, atcphy_cio_in_mode(atcphy, APPLE_ATCPHY_MODE_USB3));
	KUNIT_EXPECT_FALSE(test, atcphy_cio_in_mode(atcphy, APPLE_ATCPHY_MODE_OFF));

	kunit_activate_static_stub(test, atcphy_pipehandler_lock,
				   atcphy_test_t8152_lock_ok);
	kunit_activate_static_stub(test, atcphy_configure,
				   atcphy_test_t8152_configure_checked);

	scoped_guard(mutex, &atcphy->lock)
		KUNIT_EXPECT_EQ(test, atcphy_cio_stop(atcphy), 0);

	KUNIT_EXPECT_FALSE(test, atcphy->pipe_pending);
	KUNIT_EXPECT_EQ(test, atcphy->pipe_state, ATCPHY_PIPEHANDLER_STATE_DUMMY);
	KUNIT_EXPECT_EQ(test, atcphy->mode, APPLE_ATCPHY_MODE_OFF);
	KUNIT_EXPECT_FALSE(test, atcphy->cio_powered);
	KUNIT_EXPECT_TRUE(test, atcphy_cio_in_mode(atcphy, APPLE_ATCPHY_MODE_OFF));
}

static int atcphy_test_t8152_lock_fail(struct apple_atcphy *atcphy)
{
	return -ETIMEDOUT;
}

/* Failed PIPE park in Pin D USB3 teardown must not power down the active USB3 lane. */
static void atcphy_test_t8152_dp_usb3_stop_park_fail(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_t8152(test);
	void __iomem *core = atcphy->regs.core;
	void *pipehandler = kunit_kzalloc(test, 0x40, GFP_KERNEL);
	u32 ctrl = ATCPHY_T8152_CFG_OFFSET + ATCPHY_POWER_CTRL;

	KUNIT_ASSERT_NOT_NULL(test, pipehandler);
	mutex_init(&atcphy->lock);
	atcphy->regs.pipehandler = (__force void __iomem *)pipehandler;
	atcphy->host_active = true;
	atcphy->dp_usb3_active = true;
	atcphy->dp_usb3_lane = 1;
	atcphy->mode = APPLE_ATCPHY_MODE_USB3_DP;
	atcphy->pipe_state = ATCPHY_PIPEHANDLER_STATE_USB3;
	atcphy->pipe_pending = true;

	writel(ATCPHY_POWER_APB_RESET_N, core + ctrl);
	writel(ATCPHY_TEST_T8152_LANE0_UP, core + ACIOPHY_T8152_AON_LANE(1));

	kunit_activate_static_stub(test, atcphy_pipehandler_lock,
				   atcphy_test_t8152_lock_fail);

	KUNIT_EXPECT_EQ(test, atcphy_cio_dp_usb3_stop(atcphy), -ETIMEDOUT);
	KUNIT_EXPECT_TRUE(test, atcphy->dp_usb3_active);
	KUNIT_EXPECT_EQ(test, atcphy->mode, APPLE_ATCPHY_MODE_USB3_DP);
	KUNIT_EXPECT_EQ(test, readl(core + ACIOPHY_T8152_AON_LANE(1)),
			ATCPHY_TEST_T8152_LANE0_UP);
}

static int atcphy_test_t8152_pm_get_ok(struct apple_atcphy *atcphy,
				       struct atcphy_usb3_pm *pm)
{
	return 0;
}

static int atcphy_test_t8152_port_off_fail(struct apple_atcphy *atcphy,
					   struct atcphy_usb3_pm *pm)
{
	return -EIO;
}

static int atcphy_test_t8152_port_off_ok(struct apple_atcphy *atcphy,
					 struct atcphy_usb3_pm *pm)
{
	return 1;
}

/* Failed SuperSpeed port-off in Pin D USB3 teardown must abort before parking or lane down. */
static void atcphy_test_t8152_dp_usb3_stop_port_off_fail(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_t8152(test);
	void __iomem *core = atcphy->regs.core;
	void *pipehandler = kunit_kzalloc(test, 0x40, GFP_KERNEL);
	u32 ctrl = ATCPHY_T8152_CFG_OFFSET + ATCPHY_POWER_CTRL;

	KUNIT_ASSERT_NOT_NULL(test, pipehandler);
	mutex_init(&atcphy->lock);
	atcphy->regs.pipehandler = (__force void __iomem *)pipehandler;
	atcphy->host_active = true;
	atcphy->dp_usb3_active = true;
	atcphy->dp_usb3_lane = 1;
	atcphy->mode = APPLE_ATCPHY_MODE_USB3_DP;
	atcphy->pipe_state = ATCPHY_PIPEHANDLER_STATE_USB3;

	writel(ATCPHY_POWER_APB_RESET_N, core + ctrl);
	writel(ATCPHY_TEST_T8152_LANE0_UP, core + ACIOPHY_T8152_AON_LANE(1));

	kunit_activate_static_stub(test, atcphy_usb3_pm_get,
				   atcphy_test_t8152_pm_get_ok);
	kunit_activate_static_stub(test, atcphy_usb3_port_off,
				   atcphy_test_t8152_port_off_fail);

	KUNIT_EXPECT_EQ(test, atcphy_cio_dp_usb3_stop(atcphy), -EIO);
	KUNIT_EXPECT_TRUE(test, atcphy->dp_usb3_active);
	KUNIT_EXPECT_EQ(test, atcphy->mode, APPLE_ATCPHY_MODE_USB3_DP);
	KUNIT_EXPECT_EQ(test, atcphy->pipe_state, ATCPHY_PIPEHANDLER_STATE_USB3);
	KUNIT_EXPECT_EQ(test, readl(core + ACIOPHY_T8152_AON_LANE(1)),
			ATCPHY_TEST_T8152_LANE0_UP);
}

/* A partially rolled-back Pin D USB3 route must retry rather than return false success. */
static void atcphy_test_t8152_dp_usb3_sync_partial_rollback_retry(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_t8152(test);
	void __iomem *core = atcphy->regs.core;
	void *pipehandler = kunit_kzalloc(test, 0x40, GFP_KERNEL);
	u32 ctrl = ATCPHY_T8152_CFG_OFFSET + ATCPHY_POWER_CTRL;

	KUNIT_ASSERT_NOT_NULL(test, pipehandler);
	mutex_init(&atcphy->lock);
	atcphy->regs.pipehandler = (__force void __iomem *)pipehandler;
	atcphy->display_owned = true;
	atcphy->dp_usb3_wanted = true;
	atcphy->dp_lanes = 2;
	atcphy->usb3_tunables = true;
	atcphy->host_active = true;
	atcphy->dp_usb3_active = true;
	atcphy->dp_usb3_lane = 1;
	atcphy->mode = APPLE_ATCPHY_MODE_USB3_DP;
	atcphy->pipe_state = ATCPHY_PIPEHANDLER_STATE_DUMMY;
	atcphy->pipe_pending = true;

	writel(ATCPHY_POWER_APB_RESET_N, core + ctrl);
	writel(ATCPHY_TEST_T8152_LANE0_UP, core + ACIOPHY_T8152_AON_LANE(1));

	kunit_activate_static_stub(test, atcphy_usb3_pm_get,
				   atcphy_test_t8152_pm_get_ok);
	kunit_activate_static_stub(test, atcphy_usb3_port_off,
				   atcphy_test_t8152_port_off_ok);
	kunit_activate_static_stub(test, atcphy_pipehandler_lock,
				   atcphy_test_t8152_lock_fail);

	/* Still failing lock must propagate error, never return 0. */
	KUNIT_EXPECT_EQ(test, atcphy_cio_dp_usb3_sync(atcphy), -ETIMEDOUT);
	KUNIT_EXPECT_TRUE(test, atcphy->dp_usb3_active);
	KUNIT_EXPECT_TRUE(test, atcphy->pipe_pending);

	/* Once lock succeeds, retry completes the USB3 PIPE route cleanly. */
	kunit_deactivate_static_stub(test, atcphy_pipehandler_lock);
	writel(ACIOPHY_T8152_BIST_STATUS1_LN0_PHY_STATUS,
	       core + ACIOPHY_T8152_BIST_STATUS1);

	KUNIT_EXPECT_EQ(test, atcphy_cio_dp_usb3_sync(atcphy), 0);
	KUNIT_EXPECT_TRUE(test, atcphy->dp_usb3_active);
	KUNIT_EXPECT_FALSE(test, atcphy->pipe_pending);
	KUNIT_EXPECT_EQ(test, atcphy->pipe_state, ATCPHY_PIPEHANDLER_STATE_USB3);
}

static struct kunit_case atcphy_t8152_test_cases[] = {
	KUNIT_CASE(atcphy_test_t8152_lanes),
	KUNIT_CASE(atcphy_test_t8152_no_tunables),
	KUNIT_CASE(atcphy_test_t8152_power),
	KUNIT_CASE(atcphy_test_t8152_pipe_lock),
	KUNIT_CASE(atcphy_test_t8152_cio_lanes),
	KUNIT_CASE(atcphy_test_t8152_lanes_bus_reset),
	KUNIT_CASE(atcphy_test_cio_target_mode),
	KUNIT_CASE(atcphy_test_t8152_usb3_reversed_lanes),
	KUNIT_CASE(atcphy_test_t8152_tbt_and_usb4_pipe),
	KUNIT_CASE(atcphy_test_t8152_dp_usb3_lane),
	KUNIT_CASE(atcphy_test_t8152_cio_idle),
	KUNIT_CASE(atcphy_test_t8152_usb2_hotplug_reset),
	KUNIT_CASE(atcphy_test_t8152_pipe_pending_rollback),
	KUNIT_CASE(atcphy_test_t8152_dp_usb3_stop_park_fail),
	KUNIT_CASE(atcphy_test_t8152_dp_usb3_stop_port_off_fail),
	KUNIT_CASE(atcphy_test_t8152_dp_usb3_sync_partial_rollback_retry),
	{}
};

static struct kunit_suite atcphy_t8152_test_suite = {
	.name = "phy-apple-atc-t8152",
	.test_cases = atcphy_t8152_test_cases,
};

kunit_test_suite(atcphy_t8152_test_suite);

static struct apple_atcphy *atcphy_test_alloc_t8103_dp(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_dev(test, false);
	void *core = kunit_kzalloc(test, 0x15000, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, core);
	mutex_init(&atcphy->lock);
	atcphy->regs.core = (__force void __iomem *)core;
	atcphy->hw = &atcphy_hw_t8103;
	atcphy->dp_link_rate = ATCPHY_DP_LINK_RATE_HBR2;
	return atcphy;
}

static void atcphy_test_t8103_dp_prime_lane(void __iomem *core, enum atcphy_lane lane)
{
	void __iomem *tx_shm = core + (lane == APPLE_ATCPHY_LANE_0 ?
				       LN0_AUSPMA_TX_SHM : LN1_AUSPMA_TX_SHM);
	void __iomem *rx_shm = core + (lane == APPLE_ATCPHY_LANE_0 ?
				       LN0_AUSPMA_RX_SHM : LN1_AUSPMA_RX_SHM);
	void __iomem *rx_top = core + (lane == APPLE_ATCPHY_LANE_0 ?
				       LN0_AUSPMA_RX_TOP : LN1_AUSPMA_RX_TOP);

	writel(LN_TXA_CLK_EN, tx_shm + LN_AUSPMA_TX_SHM_TXA_CFG_MAIN_REG1);
	writel(LN_TX_EN, rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TERM_CTRL19);
	writel(LN_RX_TXMODE, rx_top + LN_AUSPMA_RX_TOP_TJ_CFG_RX_TXMODE);
}

static void atcphy_test_t8103_dp_expect_stopped(struct kunit *test, void __iomem *core,
						enum atcphy_lane lane, bool stopped)
{
	void __iomem *tx_shm = core + (lane == APPLE_ATCPHY_LANE_0 ?
				       LN0_AUSPMA_TX_SHM : LN1_AUSPMA_TX_SHM);
	void __iomem *rx_shm = core + (lane == APPLE_ATCPHY_LANE_0 ?
				       LN0_AUSPMA_RX_SHM : LN1_AUSPMA_RX_SHM);
	void __iomem *rx_top = core + (lane == APPLE_ATCPHY_LANE_0 ?
				       LN0_AUSPMA_RX_TOP : LN1_AUSPMA_RX_TOP);

	if (stopped) {
		KUNIT_EXPECT_EQ(test, readl(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG0),
				(u32)(LN_TXA_HIZ | LN_TXA_HIZ_OV));
		KUNIT_EXPECT_EQ(test, readl(tx_shm + LN_AUSPMA_TX_SHM_TXA_CFG_MAIN_REG1) &
				LN_TXA_CLK_EN, 0U);
		KUNIT_EXPECT_EQ(test, readl(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TERM_CTRL19) &
				LN_TX_EN, 0U);
		KUNIT_EXPECT_EQ(test, readl(rx_top + LN_AUSPMA_RX_TOP_TJ_CFG_RX_TXMODE) &
				LN_RX_TXMODE, 0U);
	} else {
		KUNIT_EXPECT_EQ(test, readl(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG0), 0U);
		KUNIT_EXPECT_EQ(test, readl(tx_shm + LN_AUSPMA_TX_SHM_TXA_CFG_MAIN_REG1),
				(u32)LN_TXA_CLK_EN);
		KUNIT_EXPECT_EQ(test, readl(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TERM_CTRL19),
				(u32)LN_TX_EN);
		KUNIT_EXPECT_EQ(test, readl(rx_top + LN_AUSPMA_RX_TOP_TJ_CFG_RX_TXMODE),
				(u32)LN_RX_TXMODE);
	}
}

static void atcphy_test_t8103_dp_stop(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_t8103_dp(test);
	void __iomem *core = atcphy->regs.core;
	u32 apb;

	/* USB3+DP normal orientation: only lane 1 carries DP; lane 0 stays untouched. */
	atcphy->mode = APPLE_ATCPHY_MODE_USB3_DP;
	atcphy->swap_lanes = false;
	atcphy_test_t8103_dp_prime_lane(core, APPLE_ATCPHY_LANE_0);
	atcphy_test_t8103_dp_prime_lane(core, APPLE_ATCPHY_LANE_1);
	writel(AUSPLL_CLKOUT_MASTER_DRVR_EN, core + AUSPLL_CLKOUT_MASTER);
	writel(AUSPLL_APB_CMD_OVERRIDE_ACK, core + AUSPLL_APB_CMD_OVERRIDE);

	KUNIT_EXPECT_EQ(test, atcphy_dp_stop(atcphy), 0);
	KUNIT_EXPECT_EQ(test, atcphy->dp_link_rate, -1);
	KUNIT_EXPECT_EQ(test, readl(core + ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0) &
			DP_PMA_BYTECLK_RESET, (u32)DP_PMA_BYTECLK_RESET);
	KUNIT_EXPECT_EQ(test, readl(core + AUSPLL_CLKOUT_MASTER), 0U);
	apb = readl(core + AUSPLL_APB_CMD_OVERRIDE);
	{
		u32 cmd = FIELD_GET(AUSPLL_APB_CMD_OVERRIDE_CMD, apb);

		KUNIT_EXPECT_EQ(test, cmd, 3U);
	}
	KUNIT_EXPECT_EQ(test, apb & AUSPLL_APB_CMD_OVERRIDE_REQ, 0U);
	atcphy_test_t8103_dp_expect_stopped(test, core, APPLE_ATCPHY_LANE_0, false);
	atcphy_test_t8103_dp_expect_stopped(test, core, APPLE_ATCPHY_LANE_1, true);

	/* Repeated stop is a no-op once dp_link_rate is cleared. */
	writel(AUSPLL_CLKOUT_MASTER_DRVR_EN, core + AUSPLL_CLKOUT_MASTER);
	KUNIT_EXPECT_EQ(test, atcphy_dp_stop(atcphy), 0);
	KUNIT_EXPECT_EQ(test, readl(core + AUSPLL_CLKOUT_MASTER),
			(u32)AUSPLL_CLKOUT_MASTER_DRVR_EN);

	/* 4-lane DP stops both lanes. */
	atcphy->mode = APPLE_ATCPHY_MODE_DP;
	atcphy->dp_link_rate = ATCPHY_DP_LINK_RATE_HBR3;
	atcphy_test_t8103_dp_prime_lane(core, APPLE_ATCPHY_LANE_0);
	atcphy_test_t8103_dp_prime_lane(core, APPLE_ATCPHY_LANE_1);
	writel(0, core + LN0_AUSPMA_TX_SHM + LN_AUSPMA_TX_SHM_TXA_IMP_REG0);
	writel(0, core + LN1_AUSPMA_TX_SHM + LN_AUSPMA_TX_SHM_TXA_IMP_REG0);
	KUNIT_EXPECT_EQ(test, atcphy_dp_stop(atcphy), 0);
	KUNIT_EXPECT_EQ(test, atcphy->dp_link_rate, -1);
	atcphy_test_t8103_dp_expect_stopped(test, core, APPLE_ATCPHY_LANE_0, true);
	atcphy_test_t8103_dp_expect_stopped(test, core, APPLE_ATCPHY_LANE_1, true);
}

static void atcphy_test_t8103_dp_stop_guards(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_t8103_dp(test);
	void __iomem *core = atcphy->regs.core;

	writel(AUSPLL_CLKOUT_MASTER_DRVR_EN, core + AUSPLL_CLKOUT_MASTER);

	atcphy->mode_dirty = true;
	KUNIT_EXPECT_EQ(test, atcphy_dp_stop(atcphy), -EBUSY);
	atcphy->mode_dirty = false;

	atcphy->pipe_pending = true;
	KUNIT_EXPECT_EQ(test, atcphy_dp_stop(atcphy), -EBUSY);
	atcphy->pipe_pending = false;

	atcphy->tunnel_clock_on = true;
	KUNIT_EXPECT_EQ(test, atcphy_dp_stop(atcphy), -EBUSY);
	atcphy->tunnel_clock_on = false;

	atcphy->tunnel_saved = true;
	KUNIT_EXPECT_EQ(test, atcphy_dp_stop(atcphy), -EBUSY);
	atcphy->tunnel_saved = false;

	KUNIT_EXPECT_EQ(test, atcphy->dp_link_rate, ATCPHY_DP_LINK_RATE_HBR2);
	KUNIT_EXPECT_EQ(test, readl(core + AUSPLL_CLKOUT_MASTER),
			(u32)AUSPLL_CLKOUT_MASTER_DRVR_EN);

	/* Non-DP mode clears cached rate without touching DP registers. */
	atcphy->mode = APPLE_ATCPHY_MODE_USB3;
	KUNIT_EXPECT_EQ(test, atcphy_dp_stop(atcphy), 0);
	KUNIT_EXPECT_EQ(test, atcphy->dp_link_rate, -1);
	KUNIT_EXPECT_EQ(test, readl(core + AUSPLL_CLKOUT_MASTER),
			(u32)AUSPLL_CLKOUT_MASTER_DRVR_EN);
}

static void atcphy_test_dpphy_submode(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_t8103_dp(test);
	struct phy *phy = kunit_kzalloc(test, sizeof(*phy), GFP_KERNEL);
	union phy_configure_opts opts = {};

	KUNIT_ASSERT_NOT_NULL(test, phy);
	phy_set_drvdata(phy, atcphy);
	atcphy->mode = APPLE_ATCPHY_MODE_DP;

	KUNIT_EXPECT_EQ(test, atcphy_dpphy_set_mode(phy, PHY_MODE_DP, 0), 0);
	KUNIT_EXPECT_EQ(test, atcphy_dpphy_set_mode(phy, PHY_MODE_DP, 1), 0);
	KUNIT_EXPECT_EQ(test, atcphy_dpphy_set_mode(phy, PHY_MODE_USB_HOST, 0), -EINVAL);

	KUNIT_EXPECT_EQ(test, atcphy_dpphy_validate(phy, PHY_MODE_DP, 1, &opts), 0);
	KUNIT_EXPECT_EQ(test, opts.dp.lanes, 4U);
	KUNIT_EXPECT_EQ(test, atcphy_dpphy_validate(phy, PHY_MODE_USB_HOST, 0, &opts), -EINVAL);
}

static void atcphy_test_t8103_bist_reentry_and_usb3_dp_recovery(struct kunit *test)
{
	struct apple_atcphy *atcphy = atcphy_test_alloc_t8103_dp(test);
	struct phy *phy = kunit_kzalloc(test, sizeof(*phy), GFP_KERNEL);
	void *pipe = kunit_kzalloc(test, 0x100, GFP_KERNEL);
	void __iomem *core = atcphy->regs.core;
	void __iomem *pipe_io;

	KUNIT_ASSERT_NOT_NULL(test, phy);
	KUNIT_ASSERT_NOT_NULL(test, pipe);
	pipe_io = (__force void __iomem *)pipe;
	atcphy->regs.pipehandler = pipe_io;
	phy_set_drvdata(phy, atcphy);

	/*
	 * Simulate T6000/T8103 in USB3_DP: first host BIST leaves every BIST
	 * register clean so a second BIST after DP-preserving usb3_power_off()
	 * starts from the exact same post-reset state.
	 */
	atcphy->mode = APPLE_ATCPHY_MODE_USB3_DP;
	atcphy->typec_mode = APPLE_ATCPHY_MODE_USB3_DP;
	writel(ACIOPHY_TOP_PHY_STAT_LN0_UNK0, core + ACIOPHY_TOP_PHY_STAT);
	writel(PIPEHANDLER_NATIVE_RESET | FIELD_PREP(PIPEHANDLER_NATIVE_POWER_DOWN, 2),
	       pipe_io + PIPEHANDLER_NONSELECTED_OVERRIDE);

	KUNIT_EXPECT_EQ(test, atcphy_configure_pipehandler_usb3_host_t8103(atcphy), 0);
	KUNIT_EXPECT_EQ(test, readl(core + ACIOPHY_TOP_BIST_CIOPHY_CFG1), 0U);
	KUNIT_EXPECT_EQ(test, readl(core + ACIOPHY_TOP_BIST_OV_CFG), 0U);
	KUNIT_EXPECT_EQ(test, readl(core + ACIOPHY_TOP_BIST_PHY_CFG0) &
			(u32)ACIOPHY_TOP_BIST_PHY_CFG0_LN0_RESET_N, 0U);
	KUNIT_EXPECT_EQ(test, readl(core + ACIOPHY_TOP_BIST_PHY_CFG1) &
			(u32)ACIOPHY_TOP_BIST_PHY_CFG1_LN0_PWR_DOWN, 0U);
	KUNIT_EXPECT_EQ(test, readl(pipe_io + PIPEHANDLER_NONSELECTED_OVERRIDE) &
			(u32)PIPEHANDLER_NATIVE_RESET, 0U);

	/* Park PIPE via usb3_power_off() in USB3_DP; DP lanes stay active. */
	atcphy->pipe_state = ATCPHY_PIPEHANDLER_STATE_USB3;
	KUNIT_EXPECT_EQ(test, atcphy_usb3_power_off(phy), 0);
	KUNIT_EXPECT_EQ(test, atcphy->mode, APPLE_ATCPHY_MODE_USB3_DP);
	KUNIT_EXPECT_EQ(test, atcphy->pipe_state, ATCPHY_PIPEHANDLER_STATE_DUMMY);
	KUNIT_EXPECT_NE(test, readl(pipe_io + PIPEHANDLER_NONSELECTED_OVERRIDE) &
			(u32)PIPEHANDLER_NATIVE_RESET, 0U);

	/* Second BIST succeeds and leaves BIST registers clean. */
	KUNIT_EXPECT_EQ(test, atcphy_configure_pipehandler_usb3_host_t8103(atcphy), 0);
	KUNIT_EXPECT_EQ(test, readl(core + ACIOPHY_TOP_BIST_CIOPHY_CFG1), 0U);
	KUNIT_EXPECT_EQ(test, readl(pipe_io + PIPEHANDLER_NONSELECTED_OVERRIDE) &
			(u32)PIPEHANDLER_NATIVE_RESET, 0U);

	/*
	 * A PIPE/BIST-only failure sets mode_dirty + pipe_dirty; parking via
	 * usb3_power_off() clears both without dropping USB3_DP, whereas a real
	 * lane-dirty mark (pipe_dirty == false) is preserved.
	 */
	atcphy->mode_dirty = true;
	atcphy->pipe_dirty = true;
	atcphy->pipe_pending = true;
	KUNIT_EXPECT_EQ(test, atcphy_usb3_power_off(phy), 0);
	KUNIT_EXPECT_EQ(test, atcphy->mode, APPLE_ATCPHY_MODE_USB3_DP);
	KUNIT_EXPECT_FALSE(test, atcphy->pipe_pending);
	KUNIT_EXPECT_FALSE(test, atcphy->mode_dirty);
	KUNIT_EXPECT_FALSE(test, atcphy->pipe_dirty);

	atcphy->mode_dirty = true;
	atcphy->pipe_dirty = false;
	KUNIT_EXPECT_EQ(test, atcphy_usb3_power_off(phy), 0);
	KUNIT_EXPECT_EQ(test, atcphy->mode, APPLE_ATCPHY_MODE_USB3_DP);
	KUNIT_EXPECT_TRUE(test, atcphy->mode_dirty);
	KUNIT_EXPECT_FALSE(test, atcphy->pipe_dirty);
}

static struct kunit_case atcphy_t8103_dp_test_cases[] = {
	KUNIT_CASE(atcphy_test_t8103_dp_stop),
	KUNIT_CASE(atcphy_test_t8103_dp_stop_guards),
	KUNIT_CASE(atcphy_test_dpphy_submode),
	KUNIT_CASE(atcphy_test_t8103_bist_reentry_and_usb3_dp_recovery),
	{}
};

static struct kunit_suite atcphy_t8103_dp_test_suite = {
	.name = "phy-apple-atc-t8103-dp",
	.test_cases = atcphy_t8103_dp_test_cases,
};

kunit_test_suite(atcphy_t8103_dp_test_suite);
