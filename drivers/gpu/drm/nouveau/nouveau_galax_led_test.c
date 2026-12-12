// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * KUnit tests for the GALAX I2C 0x45 RGB LED controller protocol and GPIO
 * output-enable state machine.
 */

#include <kunit/test.h>
#include <linux/errno.h>
#include <linux/string.h>

#include "nouveau_galax_led.h"

struct mock_write {
	u8 reg;
	u8 val;
};

struct mock_galax {
	u8 regs[256];
	bool ext_enabled;
	int ext_set_calls;
	int fail_read_reg;
	int fail_write_on_call;
	int write_calls;
	int fail_ext_set;
	struct mock_write log[32];
	size_t log_len;
	bool gpio_enabled_before_rgb;
	bool apply_seen_before_gpio;
};

static void mock_init(struct mock_galax *m)
{
	memset(m, 0, sizeof(*m));
	m->regs[NOUVEAU_GALAX_LED_REG_ID] = NOUVEAU_GALAX_LED_ID_VAL;
	/* Cold-boot auto mode: reg 0x0f reads 0x08 (bit 0 mirrors reg 0x01). */
	m->regs[NOUVEAU_GALAX_LED_REG_STATUS] = NOUVEAU_GALAX_LED_STATUS_VAL;
	m->fail_read_reg = -1;
	m->fail_write_on_call = -1;
}

static int mock_reg_read(void *ctx, u8 reg, u8 *val)
{
	struct mock_galax *m = ctx;

	if (m->fail_read_reg == reg)
		return -ENXIO;
	*val = m->regs[reg];
	return 0;
}

static int mock_reg_write(void *ctx, u8 reg, u8 val)
{
	struct mock_galax *m = ctx;

	m->write_calls++;
	if (m->fail_write_on_call == m->write_calls)
		return -EIO;
	if (m->log_len < ARRAY_SIZE(m->log)) {
		m->log[m->log_len].reg = reg;
		m->log[m->log_len].val = val;
		m->log_len++;
	}
	m->regs[reg] = val;
	return 0;
}

static int mock_ext_enable_set(void *ctx, bool enable)
{
	struct mock_galax *m = ctx;

	if (m->fail_ext_set)
		return m->fail_ext_set;
	if (enable) {
		if (m->write_calls < 7)
			m->gpio_enabled_before_rgb = true;
		if (m->regs[NOUVEAU_GALAX_LED_REG_APPLY] ==
		    NOUVEAU_GALAX_LED_APPLY_VAL)
			m->apply_seen_before_gpio = true;
	}
	m->ext_enabled = enable;
	m->ext_set_calls++;
	return 0;
}

static int mock_ext_enable_get(void *ctx, bool *enabled)
{
	struct mock_galax *m = ctx;

	*enabled = m->ext_enabled;
	return 0;
}

static const struct nouveau_galax_led_ops mock_ops = {
	.reg_read = mock_reg_read,
	.reg_write = mock_reg_write,
	.ext_enable_set = mock_ext_enable_set,
	.ext_enable_get = mock_ext_enable_get,
};

static void galax_led_probe_readonly_and_defaults(struct kunit *test)
{
	struct mock_galax m;
	struct nouveau_galax_led_state st;
	int ret;

	mock_init(&m);
	ret = nouveau_galax_led_probe(&mock_ops, &m, &st);
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_TRUE(test, st.present);
	KUNIT_EXPECT_FALSE(test, st.user_active);
	KUNIT_EXPECT_EQ(test, m.write_calls, 0);
	KUNIT_EXPECT_EQ(test, m.ext_set_calls, 0);
	KUNIT_EXPECT_EQ(test, st.intensity[0], 255);
	KUNIT_EXPECT_EQ(test, st.intensity[1], 255);
	KUNIT_EXPECT_EQ(test, st.intensity[2], 255);
	KUNIT_EXPECT_EQ(test, st.brightness, 255);

	/* Dark host-controlled state (reg 0x0f == 0x09) read back without writes. */
	mock_init(&m);
	m.ext_enabled = true;
	m.regs[NOUVEAU_GALAX_LED_REG_CTRL] = NOUVEAU_GALAX_LED_CTRL_HOST;
	m.regs[NOUVEAU_GALAX_LED_REG_STATUS] =
		NOUVEAU_GALAX_LED_STATUS_VAL | NOUVEAU_GALAX_LED_CTRL_HOST;
	ret = nouveau_galax_led_probe(&mock_ops, &m, &st);
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, st.brightness, 0);
	KUNIT_EXPECT_EQ(test, m.write_calls, 0);

	/* Non-zero MCU RGB populates initial multi_intensity. */
	mock_init(&m);
	m.ext_enabled = true;
	m.regs[NOUVEAU_GALAX_LED_REG_CTRL] = NOUVEAU_GALAX_LED_CTRL_HOST;
	m.regs[NOUVEAU_GALAX_LED_REG_STATUS] =
		NOUVEAU_GALAX_LED_STATUS_VAL | NOUVEAU_GALAX_LED_CTRL_HOST;
	m.regs[NOUVEAU_GALAX_LED_REG_R] = 0x12;
	m.regs[NOUVEAU_GALAX_LED_REG_G] = 0x34;
	m.regs[NOUVEAU_GALAX_LED_REG_B] = 0x56;
	ret = nouveau_galax_led_probe(&mock_ops, &m, &st);
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, st.intensity[0], 0x12);
	KUNIT_EXPECT_EQ(test, st.intensity[1], 0x34);
	KUNIT_EXPECT_EQ(test, st.intensity[2], 0x56);
	KUNIT_EXPECT_EQ(test, st.brightness, 255);
}

static void galax_led_probe_rejects_non_galax(struct kunit *test)
{
	struct mock_galax m;
	struct nouveau_galax_led_state st;

	mock_init(&m);
	m.regs[NOUVEAU_GALAX_LED_REG_ID] = 0x00;
	KUNIT_EXPECT_EQ(test, nouveau_galax_led_probe(&mock_ops, &m, &st), -ENODEV);
	KUNIT_EXPECT_FALSE(test, st.present);

	mock_init(&m);
	m.regs[NOUVEAU_GALAX_LED_REG_STATUS] = 0xff;
	KUNIT_EXPECT_EQ(test, nouveau_galax_led_probe(&mock_ops, &m, &st), -ENODEV);
	KUNIT_EXPECT_FALSE(test, st.present);

	mock_init(&m);
	m.fail_read_reg = NOUVEAU_GALAX_LED_REG_ID;
	KUNIT_EXPECT_EQ(test, nouveau_galax_led_probe(&mock_ops, &m, &st), -ENXIO);
	KUNIT_EXPECT_FALSE(test, st.present);
}

static void galax_led_apply_sequence_and_off(struct kunit *test)
{
	struct mock_galax m;
	struct nouveau_galax_led_state st;
	int ret;

	mock_init(&m);
	KUNIT_ASSERT_EQ(test, nouveau_galax_led_probe(&mock_ops, &m, &st), 0);

	ret = nouveau_galax_led_apply_rgb(&mock_ops, &m, &st, 200, 0xaa, 0x55, 0x10);
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_TRUE(test, st.user_active);
	KUNIT_EXPECT_TRUE(test, m.ext_enabled);
	KUNIT_EXPECT_FALSE(test, m.gpio_enabled_before_rgb);
	KUNIT_EXPECT_FALSE(test, m.apply_seen_before_gpio);
	KUNIT_ASSERT_EQ(test, m.log_len, 8);
	KUNIT_EXPECT_EQ(test, m.log[0].reg, NOUVEAU_GALAX_LED_REG_CTRL);
	KUNIT_EXPECT_EQ(test, m.log[0].val, NOUVEAU_GALAX_LED_CTRL_HOST);
	KUNIT_EXPECT_EQ(test, m.log[1].reg, NOUVEAU_GALAX_LED_REG_MODE_R);
	KUNIT_EXPECT_EQ(test, m.log[1].val, NOUVEAU_GALAX_LED_MODE_STATIC);
	KUNIT_EXPECT_EQ(test, m.log[2].reg, NOUVEAU_GALAX_LED_REG_MODE_G);
	KUNIT_EXPECT_EQ(test, m.log[2].val, NOUVEAU_GALAX_LED_MODE_STATIC);
	KUNIT_EXPECT_EQ(test, m.log[3].reg, NOUVEAU_GALAX_LED_REG_MODE_B);
	KUNIT_EXPECT_EQ(test, m.log[3].val, NOUVEAU_GALAX_LED_MODE_STATIC);
	KUNIT_EXPECT_EQ(test, m.log[4].reg, NOUVEAU_GALAX_LED_REG_R);
	KUNIT_EXPECT_EQ(test, m.log[4].val, 0xaa);
	KUNIT_EXPECT_EQ(test, m.log[5].reg, NOUVEAU_GALAX_LED_REG_G);
	KUNIT_EXPECT_EQ(test, m.log[5].val, 0x55);
	KUNIT_EXPECT_EQ(test, m.log[6].reg, NOUVEAU_GALAX_LED_REG_B);
	KUNIT_EXPECT_EQ(test, m.log[6].val, 0x10);
	KUNIT_EXPECT_EQ(test, m.log[7].reg, NOUVEAU_GALAX_LED_REG_APPLY);
	KUNIT_EXPECT_EQ(test, m.log[7].val, NOUVEAU_GALAX_LED_APPLY_VAL);

	/* Turning LED off writes 0,0,0 and keeps ext_enable active (dark). */
	m.log_len = 0;
	ret = nouveau_galax_led_apply_rgb(&mock_ops, &m, &st, 0, 0, 0, 0);
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_TRUE(test, st.user_active);
	KUNIT_EXPECT_TRUE(test, m.ext_enabled);
	KUNIT_EXPECT_EQ(test, st.brightness, 0);
	KUNIT_EXPECT_EQ(test, m.regs[NOUVEAU_GALAX_LED_REG_R], 0);
	KUNIT_EXPECT_EQ(test, m.regs[NOUVEAU_GALAX_LED_REG_G], 0);
	KUNIT_EXPECT_EQ(test, m.regs[NOUVEAU_GALAX_LED_REG_B], 0);
}

static void galax_led_error_does_not_enable_gpio(struct kunit *test)
{
	struct mock_galax m;
	struct nouveau_galax_led_state st;
	int ret;

	mock_init(&m);
	KUNIT_ASSERT_EQ(test, nouveau_galax_led_probe(&mock_ops, &m, &st), 0);

	m.fail_write_on_call = 5; /* Fail on REG_R write */
	ret = nouveau_galax_led_apply_rgb(&mock_ops, &m, &st, 255, 10, 20, 30);
	KUNIT_EXPECT_EQ(test, ret, -EIO);
	KUNIT_EXPECT_FALSE(test, st.user_active);
	KUNIT_EXPECT_FALSE(test, m.ext_enabled);
	KUNIT_EXPECT_EQ(test, m.ext_set_calls, 0);

	/* GPIO failure leaves user_active false. */
	mock_init(&m);
	KUNIT_ASSERT_EQ(test, nouveau_galax_led_probe(&mock_ops, &m, &st), 0);
	m.fail_ext_set = -ENODEV;
	ret = nouveau_galax_led_apply_rgb(&mock_ops, &m, &st, 255, 10, 20, 30);
	KUNIT_EXPECT_EQ(test, ret, -ENODEV);
	KUNIT_EXPECT_FALSE(test, st.user_active);
}

static void galax_led_resume_and_ext_enable_coordination(struct kunit *test)
{
	struct mock_galax m;
	struct nouveau_galax_led_state st;

	mock_init(&m);
	KUNIT_ASSERT_EQ(test, nouveau_galax_led_probe(&mock_ops, &m, &st), 0);

	/* Untouched boot state: resume performs zero writes. */
	KUNIT_EXPECT_EQ(test, nouveau_galax_led_resume(&mock_ops, &m, &st), 0);
	KUNIT_EXPECT_EQ(test, m.write_calls, 0);
	KUNIT_EXPECT_EQ(test, m.ext_set_calls, 0);

	/* User sets LED off (0,0,0): resume re-applies off + ext_enable. */
	KUNIT_ASSERT_EQ(test, nouveau_galax_led_apply_rgb(&mock_ops, &m, &st,
							  0, 0, 0, 0), 0);
	m.ext_enabled = false;
	m.regs[NOUVEAU_GALAX_LED_REG_CTRL] = 0;
	m.write_calls = 0;
	KUNIT_EXPECT_EQ(test, nouveau_galax_led_resume(&mock_ops, &m, &st), 0);
	KUNIT_EXPECT_EQ(test, m.write_calls, 8);
	KUNIT_EXPECT_TRUE(test, m.ext_enabled);

	/* Explicit ext-led-enable=0 clears user_active so resume won't fight. */
	nouveau_galax_led_notify_ext_enable(&st, false);
	m.write_calls = 0;
	m.ext_enabled = false;
	KUNIT_EXPECT_EQ(test, nouveau_galax_led_resume(&mock_ops, &m, &st), 0);
	KUNIT_EXPECT_EQ(test, m.write_calls, 0);
	KUNIT_EXPECT_FALSE(test, m.ext_enabled);

	/* restore_auto returns MCU to auto and releases GPIO. */
	KUNIT_ASSERT_EQ(test, nouveau_galax_led_apply_rgb(&mock_ops, &m, &st,
							  255, 1, 2, 3), 0);
	KUNIT_EXPECT_EQ(test, nouveau_galax_led_restore_auto(&mock_ops, &m, &st), 0);
	KUNIT_EXPECT_FALSE(test, st.user_active);
	KUNIT_EXPECT_FALSE(test, m.ext_enabled);
	KUNIT_EXPECT_EQ(test, m.regs[NOUVEAU_GALAX_LED_REG_CTRL],
			NOUVEAU_GALAX_LED_CTRL_AUTO);
}

static struct kunit_case galax_led_test_cases[] = {
	KUNIT_CASE(galax_led_probe_readonly_and_defaults),
	KUNIT_CASE(galax_led_probe_rejects_non_galax),
	KUNIT_CASE(galax_led_apply_sequence_and_off),
	KUNIT_CASE(galax_led_error_does_not_enable_gpio),
	KUNIT_CASE(galax_led_resume_and_ext_enable_coordination),
	{}
};

static struct kunit_suite galax_led_test_suite = {
	.name = "nouveau-galax-led",
	.test_cases = galax_led_test_cases,
};

kunit_test_suite(galax_led_test_suite);

MODULE_DESCRIPTION("KUnit tests for nouveau GALAX RGB LED controller");
MODULE_LICENSE("Dual MIT/GPL");
