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

#include <linux/leds.h>

#include "nouveau_led.h"
#include <nvkm/subdev/gpio.h>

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
}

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
}

void
nouveau_led_fini(struct drm_device *dev)
{
	struct nouveau_drm *drm = nouveau_drm(dev);

	if (!drm->led)
		return;
	if (drm->led->has_ext_enable)
		led_classdev_unregister(&drm->led->ext_enable);
	if (drm->led->has_logo)
		led_classdev_unregister(&drm->led->led);
	kfree(drm->led);
	drm->led = NULL;
}
