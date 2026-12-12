/*
 * Copyright (C) 2016 Martin Peres
 *
 * Permission is hereby granted, free of charge, to any person obtaining
 * a copy of this software and associated documentation files (the
 * "Software"), to deal in the Software without restriction, including
 * without limitation the rights to use, copy, modify, merge, publish,
 * distribute, sublicense, and/or sell copies of the Software, and to
 * permit persons to whom the Software is furnished to do so, subject to
 * the following conditions:
 *
 * The above copyright notice and this permission notice (including the
 * next paragraph) shall be included in all copies or substantial
 * portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.
 * IN NO EVENT SHALL THE COPYRIGHT OWNER(S) AND/OR ITS SUPPLIERS BE
 * LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION
 * OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION
 * WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
 *
 */

/*
 * Authors:
 *  Martin Peres <martin.peres@free.fr>
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/leds.h>
#include <linux/led-class-multicolor.h>

#include "nouveau_led.h"
#include <nvkm/subdev/gpio.h>
#include <nvkm/subdev/i2c.h>

static enum led_brightness
nouveau_led_get_brightness(struct led_classdev *led)
{
	struct drm_device *drm_dev = container_of(led, struct nouveau_led, led)->dev;
	struct nouveau_drm *drm = nouveau_drm(drm_dev);
	struct nvif_object *device = &drm->client.device.object;
	u32 div, duty;

	div =  nvif_rd32(device, 0x61c880) & 0x00ffffff;
	duty = nvif_rd32(device, 0x61c884) & 0x00ffffff;

	if (div > 0)
		return duty * LED_FULL / div;
	else
		return 0;
}

static void
nouveau_led_set_brightness(struct led_classdev *led, enum led_brightness value)
{
	struct drm_device *drm_dev = container_of(led, struct nouveau_led, led)->dev;
	struct nouveau_drm *drm = nouveau_drm(drm_dev);
	struct nvif_object *device = &drm->client.device.object;

	u32 input_clk = 27e6; /* PDISPLAY.SOR[1].PWM is connected to the crystal */
	u32 freq = 100; /* this is what nvidia uses and it should be good-enough */
	u32 div, duty;

	div = input_clk / freq;
	duty = value * div / LED_FULL;

	/* for now, this is safe to directly poke those registers because:
	 *  - A: nvidia never puts the logo led to any other PWM controler
	 *       than PDISPLAY.SOR[1].PWM.
	 *  - B: nouveau does not touch these registers anywhere else
	 */
	nvif_wr32(device, 0x61c880, div);
	nvif_wr32(device, 0x61c884, 0xc0000000 | duty);
}


/*
 * Some boards (e.g. a GALAX GTX 1080 EXOC) have their own RGB LED controller
 * on a GPU I2C bus.  Its outputs only reach the LEDs while the DCB GPIO with
 * function 0x6b is in logical state 0 (on that board: line driven low); in
 * the VBIOS default state 1 the LEDs show the board's fixed lighting and
 * ignore the controller.  Expose that GPIO as an on/off LED class device so
 * userspace that programs the controller can enable its output.  The VBIOS
 * default (off) is kept until userspace asks otherwise.
 */
static enum led_brightness
nouveau_led_ext_enable_get(struct led_classdev *led)
{
	struct nouveau_led *nled = container_of(led, struct nouveau_led, ext_enable);
	struct nvkm_gpio *gpio = nvxx_gpio(nouveau_drm(nled->dev));
	int ret;

	ret = nvkm_gpio_get(gpio, 0, DCB_GPIO_EXT_LED_ENABLE, nled->ext_enable_line);
	return ret == 0 ? LED_ON : LED_OFF;
}

static void
nouveau_led_ext_enable_set(struct led_classdev *led, enum led_brightness value)
{
	struct nouveau_led *nled = container_of(led, struct nouveau_led, ext_enable);
	struct nvkm_gpio *gpio = nvxx_gpio(nouveau_drm(nled->dev));

	nvkm_gpio_set(gpio, 0, DCB_GPIO_EXT_LED_ENABLE, nled->ext_enable_line,
		      value ? 0 : 1);
#if IS_REACHABLE(CONFIG_LEDS_CLASS_MULTICOLOR)
	nouveau_galax_led_notify_ext_enable(&nled->galax, value != 0);
#endif
}

#if IS_REACHABLE(CONFIG_LEDS_CLASS_MULTICOLOR)
static bool
nouveau_led_device_lost(struct nouveau_led *nled)
{
	struct nvkm_device *device = nvxx_device(nouveau_drm(nled->dev));

	return nvkm_rd32(device, 0x000000) == 0xffffffff;
}

static int
nouveau_led_galax_reg_read(void *ctx, u8 reg, u8 *val)
{
	struct nouveau_led *nled = ctx;
	struct i2c_msg msgs[2] = {
		{
			.addr = NOUVEAU_GALAX_LED_I2C_ADDR,
			.flags = 0,
			.len = 1,
			.buf = &reg,
		},
		{
			.addr = NOUVEAU_GALAX_LED_I2C_ADDR,
			.flags = I2C_M_RD,
			.len = 1,
			.buf = val,
		},
	};
	int ret;

	if (nouveau_led_device_lost(nled))
		return -ENODEV;

	ret = i2c_transfer(&nled->galax_bus->i2c, msgs, ARRAY_SIZE(msgs));
	if (ret < 0)
		return ret;
	return ret == ARRAY_SIZE(msgs) ? 0 : -EIO;
}

static int
nouveau_led_galax_reg_write(void *ctx, u8 reg, u8 val)
{
	struct nouveau_led *nled = ctx;
	u8 buf[2] = { reg, val };
	struct i2c_msg msg = {
		.addr = NOUVEAU_GALAX_LED_I2C_ADDR,
		.flags = 0,
		.len = sizeof(buf),
		.buf = buf,
	};
	int ret;

	if (nouveau_led_device_lost(nled))
		return -ENODEV;

	ret = i2c_transfer(&nled->galax_bus->i2c, &msg, 1);
	if (ret < 0)
		return ret;
	if (ret != 1)
		return -EIO;

	usleep_range(5000, 6000);
	return 0;
}

static int
nouveau_led_galax_ext_enable_set(void *ctx, bool enable)
{
	struct nouveau_led *nled = ctx;
	struct nvkm_gpio *gpio = nvxx_gpio(nouveau_drm(nled->dev));

	if (nouveau_led_device_lost(nled))
		return -ENODEV;

	return nvkm_gpio_set(gpio, 0, DCB_GPIO_EXT_LED_ENABLE,
			     nled->ext_enable_line, enable ? 0 : 1);
}

static int
nouveau_led_galax_ext_enable_get(void *ctx, bool *enabled)
{
	struct nouveau_led *nled = ctx;
	struct nvkm_gpio *gpio = nvxx_gpio(nouveau_drm(nled->dev));
	int ret;

	if (nouveau_led_device_lost(nled))
		return -ENODEV;

	ret = nvkm_gpio_get(gpio, 0, DCB_GPIO_EXT_LED_ENABLE,
			    nled->ext_enable_line);
	if (ret < 0)
		return ret;
	*enabled = (ret == 0);
	return 0;
}

static const struct nouveau_galax_led_ops nouveau_galax_led_hw_ops = {
	.reg_read = nouveau_led_galax_reg_read,
	.reg_write = nouveau_led_galax_reg_write,
	.ext_enable_set = nouveau_led_galax_ext_enable_set,
	.ext_enable_get = nouveau_led_galax_ext_enable_get,
};

static int
nouveau_led_galax_set_blocking(struct led_classdev *led_cdev,
			       enum led_brightness brightness)
{
	struct led_classdev_mc *mc = lcdev_to_mccdev(led_cdev);
	struct nouveau_led *nled = container_of(mc, struct nouveau_led, galax_mc);
	u8 r, g, b;
	int ret;

	mutex_lock(&nled->galax_lock);
	led_mc_calc_color_components(mc, brightness);
	r = min_t(u32, mc->subled_info[0].brightness, 255);
	g = min_t(u32, mc->subled_info[1].brightness, 255);
	b = min_t(u32, mc->subled_info[2].brightness, 255);

	ret = nouveau_galax_led_apply_rgb(&nouveau_galax_led_hw_ops, nled,
					  &nled->galax, brightness, r, g, b);
	mutex_unlock(&nled->galax_lock);
	return ret;
}

static void
nouveau_led_galax_init(struct drm_device *dev, struct nouveau_led *nled)
{
	struct nouveau_drm *drm = nouveau_drm(dev);
	struct nvkm_i2c *i2c = nvxx_i2c(drm);
	struct nvkm_i2c_bus *bus;
	int ret;

	if (!i2c || !nled->has_ext_enable)
		return;

	bus = nvkm_i2c_bus_find(i2c, NVKM_I2C_BUS_CCB(1));
	if (!bus)
		return;

	mutex_init(&nled->galax_lock);
	nled->galax_bus = bus;

	ret = nouveau_galax_led_probe(&nouveau_galax_led_hw_ops, nled,
				      &nled->galax);
	if (ret) {
		NV_DEBUG(drm, "galax-led: probe skipped (%d)\n", ret);
		mutex_destroy(&nled->galax_lock);
		nled->galax_bus = NULL;
		return;
	}

	nled->galax_subleds[0].color_index = LED_COLOR_ID_RED;
	nled->galax_subleds[0].intensity = nled->galax.intensity[0];
	nled->galax_subleds[1].color_index = LED_COLOR_ID_GREEN;
	nled->galax_subleds[1].intensity = nled->galax.intensity[1];
	nled->galax_subleds[2].color_index = LED_COLOR_ID_BLUE;
	nled->galax_subleds[2].intensity = nled->galax.intensity[2];

	nled->galax_mc.subled_info = nled->galax_subleds;
	nled->galax_mc.num_colors = ARRAY_SIZE(nled->galax_subleds);
	nled->galax_mc.led_cdev.name = "nvidia-galax:rgb:card";
	nled->galax_mc.led_cdev.max_brightness = 255;
	nled->galax_mc.led_cdev.brightness = nled->galax.brightness;
	nled->galax_mc.led_cdev.brightness_set_blocking =
		nouveau_led_galax_set_blocking;

	ret = led_classdev_multicolor_register(dev->dev, &nled->galax_mc);
	if (ret) {
		NV_WARN(drm, "failed to register GALAX RGB LED (%d)\n", ret);
		mutex_destroy(&nled->galax_lock);
		nled->galax_bus = NULL;
		return;
	}

	nled->has_galax_rgb = true;
	NV_INFO(drm, "galax-led: registered %s\n",
		nled->galax_mc.led_cdev.name);
}
#endif

int
nouveau_led_init(struct drm_device *dev)
{
	struct nouveau_drm *drm = nouveau_drm(dev);
	struct nvkm_gpio *gpio = nvxx_gpio(drm);
	struct dcb_gpio_func logo_led, ext_enable;
	bool has_logo, has_ext;
	int ret;

	if (!gpio)
		return 0;

	/* check that there is a GPIO controlling the logo LED */
	has_logo = !nvkm_gpio_find(gpio, 0, DCB_GPIO_LOGO_LED_PWM, 0xff, &logo_led);
	has_ext = !nvkm_gpio_find(gpio, 0, DCB_GPIO_EXT_LED_ENABLE, 0xff, &ext_enable);
	if (!has_logo && !has_ext)
		return 0;

	drm->led = kzalloc_obj(*drm->led);
	if (!drm->led)
		return -ENOMEM;
	drm->led->dev = dev;

	if (has_logo) {
		drm->led->led.name = "nvidia-logo";
		drm->led->led.max_brightness = 255;
		drm->led->led.brightness_get = nouveau_led_get_brightness;
		drm->led->led.brightness_set = nouveau_led_set_brightness;

		ret = led_classdev_register(dev->dev, &drm->led->led);
		if (ret)
			goto err_free;
		drm->led->has_logo = true;
	}

	if (has_ext) {
		drm->led->ext_enable_line = ext_enable.line;
		drm->led->ext_enable.name = "nvidia-ext-led-enable";
		drm->led->ext_enable.max_brightness = 1;
		drm->led->ext_enable.brightness_get = nouveau_led_ext_enable_get;
		drm->led->ext_enable.brightness_set = nouveau_led_ext_enable_set;

		ret = led_classdev_register(dev->dev, &drm->led->ext_enable);
		if (ret)
			goto err_logo;
		drm->led->has_ext_enable = true;

#if IS_REACHABLE(CONFIG_LEDS_CLASS_MULTICOLOR)
		nouveau_led_galax_init(dev, drm->led);
#endif
	}

	return 0;

err_logo:
	if (drm->led->has_logo)
		led_classdev_unregister(&drm->led->led);
err_free:
	kfree(drm->led);
	drm->led = NULL;
	return ret;
}

void
nouveau_led_suspend(struct drm_device *dev)
{
	struct nouveau_drm *drm = nouveau_drm(dev);

	if (!drm->led)
		return;
	if (drm->led->has_logo)
		led_classdev_suspend(&drm->led->led);
	if (drm->led->has_ext_enable)
		led_classdev_suspend(&drm->led->ext_enable);
}

/*
 * GPIO reset on resume returns the enable GPIO to its VBIOS default; the
 * LED core re-applies the saved brightness here.
 */
void
nouveau_led_resume(struct drm_device *dev)
{
	struct nouveau_drm *drm = nouveau_drm(dev);

	if (!drm->led)
		return;
	if (drm->led->has_logo)
		led_classdev_resume(&drm->led->led);
	if (drm->led->has_ext_enable)
		led_classdev_resume(&drm->led->ext_enable);
#if IS_REACHABLE(CONFIG_LEDS_CLASS_MULTICOLOR)
	if (drm->led->has_galax_rgb) {
		mutex_lock(&drm->led->galax_lock);
		(void)nouveau_galax_led_resume(&nouveau_galax_led_hw_ops,
					       drm->led, &drm->led->galax);
		mutex_unlock(&drm->led->galax_lock);
	}
#endif
}

void
nouveau_led_fini(struct drm_device *dev)
{
	struct nouveau_drm *drm = nouveau_drm(dev);

	if (!drm->led)
		return;
#if IS_REACHABLE(CONFIG_LEDS_CLASS_MULTICOLOR)
	if (drm->led->has_galax_rgb) {
		led_classdev_multicolor_unregister(&drm->led->galax_mc);
		mutex_destroy(&drm->led->galax_lock);
	}
#endif
	if (drm->led->has_ext_enable)
		led_classdev_unregister(&drm->led->ext_enable);
	if (drm->led->has_logo)
		led_classdev_unregister(&drm->led->led);
	kfree(drm->led);
	drm->led = NULL;
}
