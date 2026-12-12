// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Protocol and state management for the I2C 0x45 RGB LED controller found on
 * GALAX/KFA2 Pascal boards (paired with DCB GPIO 0x6b output enable).
 */

#include <linux/errno.h>
#include <linux/export.h>
#include <linux/module.h>
#include <linux/string.h>

#include "nouveau_galax_led.h"

int nouveau_galax_led_probe(const struct nouveau_galax_led_ops *ops, void *ctx,
			    struct nouveau_galax_led_state *st)
{
	u8 id = 0, status = 0, ctrl = 0, r = 0, g = 0, b = 0;
	bool ext_enabled = false;
	int ret;

	if (!ops || !ops->reg_read || !ops->reg_write ||
	    !ops->ext_enable_set || !ops->ext_enable_get || !st)
		return -EINVAL;

	memset(st, 0, sizeof(*st));

	ret = ops->reg_read(ctx, NOUVEAU_GALAX_LED_REG_ID, &id);
	if (ret)
		return ret;
	if (id != NOUVEAU_GALAX_LED_ID_VAL)
		return -ENODEV;

	ret = ops->reg_read(ctx, NOUVEAU_GALAX_LED_REG_STATUS, &status);
	if (ret)
		return ret;
	if ((status & NOUVEAU_GALAX_LED_STATUS_MASK) !=
	    NOUVEAU_GALAX_LED_STATUS_VAL)
		return -ENODEV;

	ret = ops->reg_read(ctx, NOUVEAU_GALAX_LED_REG_CTRL, &ctrl);
	if (ret)
		return ret;
	ret = ops->reg_read(ctx, NOUVEAU_GALAX_LED_REG_R, &r);
	if (ret)
		return ret;
	ret = ops->reg_read(ctx, NOUVEAU_GALAX_LED_REG_G, &g);
	if (ret)
		return ret;
	ret = ops->reg_read(ctx, NOUVEAU_GALAX_LED_REG_B, &b);
	if (ret)
		return ret;

	ret = ops->ext_enable_get(ctx, &ext_enabled);
	if (ret)
		return ret;

	st->present = true;
	st->user_active = false;
	if (r || g || b) {
		st->intensity[0] = r;
		st->intensity[1] = g;
		st->intensity[2] = b;
	} else {
		st->intensity[0] = 255;
		st->intensity[1] = 255;
		st->intensity[2] = 255;
	}

	st->applied_rgb[0] = r;
	st->applied_rgb[1] = g;
	st->applied_rgb[2] = b;

	if (ext_enabled && (ctrl & NOUVEAU_GALAX_LED_CTRL_HOST))
		st->brightness = (r || g || b) ? 255 : 0;
	else
		st->brightness = 255;

	return 0;
}
EXPORT_SYMBOL_GPL(nouveau_galax_led_probe);

int nouveau_galax_led_apply_rgb(const struct nouveau_galax_led_ops *ops,
				void *ctx, struct nouveau_galax_led_state *st,
				u8 brightness, u8 r, u8 g, u8 b)
{
	static const struct {
		u8 reg;
		u8 val;
	} setup[] = {
		{ NOUVEAU_GALAX_LED_REG_CTRL, NOUVEAU_GALAX_LED_CTRL_HOST },
		{ NOUVEAU_GALAX_LED_REG_MODE_R, NOUVEAU_GALAX_LED_MODE_STATIC },
		{ NOUVEAU_GALAX_LED_REG_MODE_G, NOUVEAU_GALAX_LED_MODE_STATIC },
		{ NOUVEAU_GALAX_LED_REG_MODE_B, NOUVEAU_GALAX_LED_MODE_STATIC },
	};
	unsigned int i;
	int ret;

	if (!ops || !ops->reg_write || !ops->ext_enable_set || !st ||
	    !st->present)
		return -EINVAL;

	for (i = 0; i < ARRAY_SIZE(setup); i++) {
		ret = ops->reg_write(ctx, setup[i].reg, setup[i].val);
		if (ret)
			return ret;
	}

	ret = ops->reg_write(ctx, NOUVEAU_GALAX_LED_REG_R, r);
	if (ret)
		return ret;
	ret = ops->reg_write(ctx, NOUVEAU_GALAX_LED_REG_G, g);
	if (ret)
		return ret;
	ret = ops->reg_write(ctx, NOUVEAU_GALAX_LED_REG_B, b);
	if (ret)
		return ret;

	/*
	 * Enable the controller output GPIO only after mode and RGB registers
	 * are programmed, then commit with REG_APPLY (0x30 = 0x07).
	 */
	ret = ops->ext_enable_set(ctx, true);
	if (ret)
		return ret;

	ret = ops->reg_write(ctx, NOUVEAU_GALAX_LED_REG_APPLY,
			     NOUVEAU_GALAX_LED_APPLY_VAL);
	if (ret)
		return ret;

	WRITE_ONCE(st->user_active, true);
	st->brightness = brightness;
	st->applied_rgb[0] = r;
	st->applied_rgb[1] = g;
	st->applied_rgb[2] = b;
	return 0;
}
EXPORT_SYMBOL_GPL(nouveau_galax_led_apply_rgb);

int nouveau_galax_led_restore_auto(const struct nouveau_galax_led_ops *ops,
				   void *ctx,
				   struct nouveau_galax_led_state *st)
{
	int ret;

	if (!ops || !ops->reg_write || !ops->ext_enable_set || !st ||
	    !st->present)
		return -EINVAL;

	ret = ops->ext_enable_set(ctx, false);
	if (ret)
		return ret;
	ret = ops->reg_write(ctx, NOUVEAU_GALAX_LED_REG_CTRL,
			     NOUVEAU_GALAX_LED_CTRL_AUTO);
	if (ret)
		return ret;
	ret = ops->reg_write(ctx, NOUVEAU_GALAX_LED_REG_APPLY,
			     NOUVEAU_GALAX_LED_APPLY_VAL);
	if (ret)
		return ret;

	WRITE_ONCE(st->user_active, false);
	return 0;
}
EXPORT_SYMBOL_GPL(nouveau_galax_led_restore_auto);

int nouveau_galax_led_resume(const struct nouveau_galax_led_ops *ops,
			     void *ctx, struct nouveau_galax_led_state *st)
{
	if (!ops || !st || !st->present)
		return 0;

	/* Leave VBIOS default state untouched if userspace never configured RGB. */
	if (!READ_ONCE(st->user_active))
		return 0;

	return nouveau_galax_led_apply_rgb(ops, ctx, st, st->brightness,
					   st->applied_rgb[0],
					   st->applied_rgb[1],
					   st->applied_rgb[2]);
}
EXPORT_SYMBOL_GPL(nouveau_galax_led_resume);

void nouveau_galax_led_notify_ext_enable(struct nouveau_galax_led_state *st,
					 bool enabled)
{
	if (!st || !st->present)
		return;
	if (!enabled)
		WRITE_ONCE(st->user_active, false);
}
EXPORT_SYMBOL_GPL(nouveau_galax_led_notify_ext_enable);

MODULE_DESCRIPTION("Nouveau GALAX RGB LED controller protocol helpers");
MODULE_LICENSE("Dual MIT/GPL");
