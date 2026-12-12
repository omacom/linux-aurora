/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef __NOUVEAU_GALAX_LED_H__
#define __NOUVEAU_GALAX_LED_H__

#include <linux/types.h>

#define NOUVEAU_GALAX_LED_I2C_ADDR	0x45

#define NOUVEAU_GALAX_LED_REG_ID	0x00
#define NOUVEAU_GALAX_LED_ID_VAL	0x33
#define NOUVEAU_GALAX_LED_REG_CTRL	0x01
#define NOUVEAU_GALAX_LED_CTRL_AUTO	0x00
#define NOUVEAU_GALAX_LED_CTRL_HOST	0x01
#define NOUVEAU_GALAX_LED_REG_STATUS	0x0f
#define NOUVEAU_GALAX_LED_STATUS_MASK	0xfe
#define NOUVEAU_GALAX_LED_STATUS_VAL	0x08

#define NOUVEAU_GALAX_LED_REG_APPLY	0x30
#define NOUVEAU_GALAX_LED_APPLY_VAL	0x07
#define NOUVEAU_GALAX_LED_REG_MODE_R	0x31
#define NOUVEAU_GALAX_LED_REG_MODE_G	0x32
#define NOUVEAU_GALAX_LED_REG_MODE_B	0x33
#define NOUVEAU_GALAX_LED_MODE_STATIC	0x03
#define NOUVEAU_GALAX_LED_REG_R		0x34
#define NOUVEAU_GALAX_LED_REG_G		0x35
#define NOUVEAU_GALAX_LED_REG_B		0x36

struct nouveau_galax_led_ops {
	int (*reg_read)(void *ctx, u8 reg, u8 *val);
	int (*reg_write)(void *ctx, u8 reg, u8 val);
	int (*ext_enable_set)(void *ctx, bool enable);
	int (*ext_enable_get)(void *ctx, bool *enabled);
};

struct nouveau_galax_led_state {
	bool present;
	bool user_active;
	u8 intensity[3];
	u8 brightness;
	u8 applied_rgb[3];
};

int nouveau_galax_led_probe(const struct nouveau_galax_led_ops *ops, void *ctx,
			    struct nouveau_galax_led_state *st);
int nouveau_galax_led_apply_rgb(const struct nouveau_galax_led_ops *ops,
				void *ctx, struct nouveau_galax_led_state *st,
				u8 brightness, u8 r, u8 g, u8 b);
int nouveau_galax_led_restore_auto(const struct nouveau_galax_led_ops *ops,
				   void *ctx,
				   struct nouveau_galax_led_state *st);
int nouveau_galax_led_resume(const struct nouveau_galax_led_ops *ops,
			     void *ctx, struct nouveau_galax_led_state *st);
void nouveau_galax_led_notify_ext_enable(struct nouveau_galax_led_state *st,
					 bool enabled);

#endif
