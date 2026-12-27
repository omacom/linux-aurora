// SPDX-License-Identifier: GPL-2.0-only

#include <linux/component.h>
#include <linux/iopoll.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_bridge.h>
#include <drm/drm_bridge_connector.h>
#include <drm/drm_drv.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modeset_helper.h>
#include <drm/drm_of.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>
#include <video/mipi_display.h>

#include "adp-mipi.h"

#define ADP_INT_STATUS 0x34
#define ADP_INT_STATUS_INT_MASK 0x7
#define ADP_INT_STATUS_VBLANK 0x1
#define ADP_CTRL 0x100
#define ADP_CTRL_VBLANK_ON 0x12
#define ADP_CTRL_FIFO_ON 0x601
#define ADP_SCREEN_SIZE 0x0c
#define ADP_SCREEN_HSIZE GENMASK(15, 0)
#define ADP_SCREEN_VSIZE GENMASK(31, 16)

#define ADBE_FIFO 0x10c0
#define ADBE_FIFO_SYNC 0xc0000000

#define ADBE_BLEND_BYPASS 0x2020
#define ADBE_BLEND_EN1 0x2028
#define ADBE_BLEND_EN2 0x2074
#define ADBE_BLEND_EN3 0x202c
#define ADBE_BLEND_EN4 0x2034
#define ADBE_MASK_BUF 0x2200

#define ADBE_SRC_START 0x4040
#define ADBE_SRC_SIZE 0x4048
#define ADBE_DST_START 0x4050
#define ADBE_DST_SIZE 0x4054
#define ADBE_STRIDE 0x4038
#define ADBE_FB_BASE 0x4030

#define ADBE_LAYER_EN1 0x4020
#define ADBE_LAYER_EN2 0x4068
#define ADBE_LAYER_EN3 0x40b4
#define ADBE_LAYER_EN4 0x40f4
#define ADBE_SCALE_CTL 0x40ac
#define ADBE_SCALE_CTL_BYPASS 0x100000

#define ADBE_LAYER_CTL 0x1038
#define ADBE_LAYER_CTL_ENABLE 0x10000

#define ADBE_PIX_FMT 0x402c
#define ADBE_PIX_FMT_XRGB32 0x53e4001

static int adp_open(struct inode *inode, struct file *filp)
{
	/*
	 * The modesetting driver does not check the non-desktop connector
	 * property and keeps the device open and locked. If the touchbar daemon
	 * opens the device first, modesetting breaks the whole X session.
	 * Simply refuse to open the device for X11 server processes as
	 * workaround.
	 */
	if (current->comm[0] == 'X')
		return -EBUSY;

	return drm_open(inode, filp);
}

static const struct file_operations adp_fops = {
	.owner          = THIS_MODULE,
	.open           = adp_open,
	.release        = drm_release,
	.unlocked_ioctl = drm_ioctl,
	.compat_ioctl   = drm_compat_ioctl,
	.poll           = drm_poll,
	.read           = drm_read,
	.llseek         = noop_llseek,
	.mmap           = drm_gem_mmap,
	.fop_flags      = FOP_UNSIGNED_OFFSET,
	DRM_GEM_DMA_UNMAPPED_AREA_FOPS
};

static int adp_drm_gem_dumb_create(struct drm_file *file_priv,
					struct drm_device *drm,
					struct drm_mode_create_dumb *args)
{
	args->height = ALIGN(args->height, 64);
	args->size = args->pitch * args->height;

	return drm_gem_dma_dumb_create_internal(file_priv, drm, args);
}

static const struct drm_driver adp_driver = {
	.driver_features = DRIVER_GEM | DRIVER_MODESET | DRIVER_ATOMIC,
	.fops = &adp_fops,
	DRM_GEM_DMA_DRIVER_OPS_VMAP_WITH_DUMB_CREATE(adp_drm_gem_dumb_create),
	.name = "adp",
	.desc = "Apple Display Pipe DRM Driver",
	.major = 0,
	.minor = 1,
};

struct adp_drv_private {
	struct drm_device drm;
	struct drm_crtc crtc;
	struct drm_encoder *encoder;
	struct drm_connector *connector;
	struct drm_bridge *next_bridge;
	void __iomem *be;
	void __iomem *fe;
	u32 *mask_buf;
	u64 mask_buf_size;
	dma_addr_t mask_iova;
	int be_irq;
	int fe_irq;
	struct drm_pending_vblank_event *event;
	struct mipi_dsi_device *summit;
	bool command_scanout;
	bool dcs_after_power_loss;
};

#define to_adp(x) container_of(x, struct adp_drv_private, drm)
#define crtc_to_adp(x) container_of(x, struct adp_drv_private, crtc)

static bool adp_restore_video_mode(struct adp_drv_private *adp);

static int adp_plane_atomic_check(struct drm_plane *plane,
				    struct drm_atomic_commit *state)
{
	struct drm_plane_state *new_plane_state;
	struct drm_crtc_state *crtc_state;

	new_plane_state = drm_atomic_get_new_plane_state(state, plane);

	if (!new_plane_state->crtc)
		return 0;

	crtc_state = drm_atomic_get_crtc_state(state, new_plane_state->crtc);
	if (IS_ERR(crtc_state))
		return PTR_ERR(crtc_state);

	return drm_atomic_helper_check_plane_state(new_plane_state,
						   crtc_state,
						   DRM_PLANE_NO_SCALING,
						   DRM_PLANE_NO_SCALING,
						   true, true);
}

/*
 * With the display pipe reset, send the composed primary plane directly
 * to Summit's GRAM. The fixed panel is 60 columns by 2008 rows.
 */
#define SUMMIT_WIDTH 60
#define SUMMIT_HEIGHT 2008
#define SUMMIT_SCREEN_SIZE ((SUMMIT_HEIGHT << 16) | SUMMIT_WIDTH)

static int adp_write_summit(struct adp_drv_private *adp, struct drm_plane_state *plane)
{
	struct drm_framebuffer *fb = plane ? plane->fb : NULL;
	struct drm_shadow_plane_state *shadow;
	u8 packet[1 + SUMMIT_WIDTH * 3];
	u32 row[SUMMIT_WIDTH];
	int x, y, width = 0, ret;

	if (fb && plane->visible) {
		shadow = to_drm_shadow_plane_state(plane);
		width = drm_rect_width(&plane->dst);
		if (plane->dst.x1 < 0 || plane->dst.x2 > SUMMIT_WIDTH ||
		    plane->dst.y1 < 0 || plane->dst.y2 > SUMMIT_HEIGHT)
			return -EINVAL;
		ret = drm_gem_fb_begin_cpu_access(fb, DMA_FROM_DEVICE);
		if (ret)
			return ret;
	}

	adp_mipi_frame_begin(adp->summit->host);
	ret = mipi_dsi_dcs_set_column_address(adp->summit, 0, SUMMIT_WIDTH - 1);
	if (ret < 0)
		goto out;
	ret = mipi_dsi_dcs_set_page_address(adp->summit, 0, SUMMIT_HEIGHT - 1);
	if (ret < 0)
		goto out;

	for (y = 0; y < SUMMIT_HEIGHT; y++) {
		packet[0] = y ? MIPI_DCS_WRITE_MEMORY_CONTINUE : MIPI_DCS_WRITE_MEMORY_START;
		memset(packet + 1, 0, sizeof(packet) - 1);
		if (width && y >= plane->dst.y1 && y < plane->dst.y2) {
			unsigned int src_y = (plane->src.y1 >> 16) + y - plane->dst.y1;
			size_t off = src_y * fb->pitches[0] + (plane->src.x1 >> 16) * 4;
			u8 *rgb = &packet[1 + 3 * plane->dst.x1];

			iosys_map_memcpy_from(row, &shadow->data[0], off, width * sizeof(*row));
			for (x = 0; x < width; x++) {
				*rgb++ = row[x] >> 16;
				*rgb++ = row[x] >> 8;
				*rgb++ = row[x];
			}
		}

		ret = mipi_dsi_dcs_write_buffer(adp->summit, packet, sizeof(packet));
		if (ret < 0)
			break;
		cond_resched();
	}
out:
	adp_mipi_frame_end(adp->summit->host);
	if (width)
		drm_gem_fb_end_cpu_access(fb, DMA_FROM_DEVICE);
	return ret < 0 ? ret : 0;
}

static void adp_plane_atomic_update(struct drm_plane *plane,
				    struct drm_atomic_commit *state)
{
	struct adp_drv_private *adp;
	struct drm_rect src_rect;
	struct drm_gem_dma_object *obj;
	struct drm_framebuffer *fb;
	struct drm_plane_state *new_state = drm_atomic_get_new_plane_state(state, plane);
	u32 src_pos, src_size, dst_pos, dst_size;

	if (!plane || !new_state)
		return;

	fb = new_state->fb;
	if (!fb)
		return;
	adp = to_adp(plane->dev);

	if (adp->command_scanout) {
		int ret = adp_write_summit(adp, new_state);

		if (ret)
			drm_err_ratelimited(&adp->drm, "Summit frame transfer failed: %d\n", ret);
		return;
	}

	drm_rect_fp_to_int(&src_rect, &new_state->src);
	src_pos = src_rect.x1 << 16 | src_rect.y1;
	dst_pos = new_state->dst.x1 << 16 | new_state->dst.y1;
	src_size = drm_rect_width(&src_rect) << 16 | drm_rect_height(&src_rect);
	dst_size = drm_rect_width(&new_state->dst) << 16 |
		drm_rect_height(&new_state->dst);
	writel(src_pos, adp->be + ADBE_SRC_START);
	writel(src_size, adp->be + ADBE_SRC_SIZE);
	writel(dst_pos, adp->be + ADBE_DST_START);
	writel(dst_size, adp->be + ADBE_DST_SIZE);
	writel(fb->pitches[0], adp->be + ADBE_STRIDE);
	obj = drm_fb_dma_get_gem_obj(fb, 0);
	if (obj)
		writel(obj->dma_addr + fb->offsets[0], adp->be + ADBE_FB_BASE);

	writel(BIT(0), adp->be + ADBE_LAYER_EN1);
	writel(BIT(0), adp->be + ADBE_LAYER_EN2);
	writel(BIT(0), adp->be + ADBE_LAYER_EN3);
	writel(BIT(0), adp->be + ADBE_LAYER_EN4);
	writel(ADBE_SCALE_CTL_BYPASS, adp->be + ADBE_SCALE_CTL);
	writel(ADBE_LAYER_CTL_ENABLE | BIT(0), adp->be + ADBE_LAYER_CTL);
	writel(ADBE_PIX_FMT_XRGB32, adp->be + ADBE_PIX_FMT);
}

static void adp_plane_atomic_disable(struct drm_plane *plane,
				     struct drm_atomic_commit *state)
{
	struct adp_drv_private *adp = to_adp(plane->dev);

	if (adp->command_scanout) {
		if (adp->crtc.state->active && adp_write_summit(adp, NULL))
			drm_err_ratelimited(&adp->drm, "Summit frame clear failed\n");
		return;
	}

	writel(0x0, adp->be + ADBE_LAYER_EN1);
	writel(0x0, adp->be + ADBE_LAYER_EN2);
	writel(0x0, adp->be + ADBE_LAYER_EN3);
	writel(0x0, adp->be + ADBE_LAYER_EN4);
	writel(ADBE_LAYER_CTL_ENABLE, adp->be + ADBE_LAYER_CTL);
}

static const struct drm_plane_helper_funcs adp_plane_helper_funcs = {
	.atomic_check = adp_plane_atomic_check,
	.atomic_update = adp_plane_atomic_update,
	.atomic_disable = adp_plane_atomic_disable,
	DRM_GEM_SHADOW_PLANE_HELPER_FUNCS
};

static const struct drm_plane_funcs adp_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	DRM_GEM_SHADOW_PLANE_FUNCS
};

static const u32 plane_formats[] = {
	DRM_FORMAT_XRGB8888,
};

#define ALL_CRTCS 1

static struct drm_plane *adp_plane_new(struct adp_drv_private *adp)
{
	struct drm_device *drm = &adp->drm;
	struct drm_plane *plane;

	plane = __drmm_universal_plane_alloc(drm, sizeof(struct drm_plane), 0,
					     ALL_CRTCS, &adp_plane_funcs,
					     plane_formats, ARRAY_SIZE(plane_formats),
					     NULL, DRM_PLANE_TYPE_PRIMARY, "plane");
	if (IS_ERR(plane)) {
		drm_err(drm, "failed to allocate plane");
		return plane;
	}

	drm_plane_helper_add(plane, &adp_plane_helper_funcs);
	return plane;
}

static void adp_enable_vblank(struct adp_drv_private *adp)
{
	u32 cur_ctrl;

	writel(ADP_INT_STATUS_INT_MASK, adp->fe + ADP_INT_STATUS);

	cur_ctrl = readl(adp->fe + ADP_CTRL);
	writel(cur_ctrl | ADP_CTRL_VBLANK_ON, adp->fe + ADP_CTRL);
}

static int adp_crtc_enable_vblank(struct drm_crtc *crtc)
{
	struct drm_device *dev = crtc->dev;
	struct adp_drv_private *adp = to_adp(dev);

	if (adp->command_scanout)
		return drm_crtc_vblank_start_timer(crtc);

	adp_enable_vblank(adp);

	return 0;
}

static void adp_disable_vblank(struct adp_drv_private *adp)
{
	u32 cur_ctrl;

	cur_ctrl = readl(adp->fe + ADP_CTRL);
	writel(cur_ctrl & ~ADP_CTRL_VBLANK_ON, adp->fe + ADP_CTRL);
	writel(ADP_INT_STATUS_INT_MASK, adp->fe + ADP_INT_STATUS);
}

static void adp_crtc_disable_vblank(struct drm_crtc *crtc)
{
	struct drm_device *dev = crtc->dev;
	struct adp_drv_private *adp = to_adp(dev);

	if (adp->command_scanout)
		drm_crtc_vblank_cancel_timer(crtc);
	else
		adp_disable_vblank(adp);
}

static void adp_crtc_atomic_enable(struct drm_crtc *crtc,
				   struct drm_atomic_commit *state)
{
	struct adp_drv_private *adp = crtc_to_adp(crtc);

	if (!adp->command_scanout) {
		writel(BIT(0), adp->be + ADBE_BLEND_EN2);
		writel(BIT(4), adp->be + ADBE_BLEND_EN1);
		writel(BIT(0), adp->be + ADBE_BLEND_EN3);
		writel(BIT(0), adp->be + ADBE_BLEND_BYPASS);
		writel(BIT(0), adp->be + ADBE_BLEND_EN4);
	}
	drm_crtc_vblank_on(crtc);
}

static void adp_crtc_atomic_disable(struct drm_crtc *crtc,
				    struct drm_atomic_commit *state)
{
	struct adp_drv_private *adp = crtc_to_adp(crtc);
	struct drm_crtc_state *old_state = drm_atomic_get_old_crtc_state(state, crtc);

	drm_atomic_helper_disable_planes_on_crtc(old_state, false);

	if (!adp->command_scanout) {
		writel(0x0, adp->be + ADBE_BLEND_EN2);
		writel(0x0, adp->be + ADBE_BLEND_EN1);
		writel(0x0, adp->be + ADBE_BLEND_EN3);
		writel(0x0, adp->be + ADBE_BLEND_BYPASS);
		writel(0x0, adp->be + ADBE_BLEND_EN4);
	}
	drm_crtc_vblank_off(crtc);
}

static void adp_crtc_atomic_flush(struct drm_crtc *crtc,
				  struct drm_atomic_commit *state)
{
	u32 frame_num = 1;
	unsigned long flags;
	struct adp_drv_private *adp = crtc_to_adp(crtc);
	struct drm_crtc_state *new_state = drm_atomic_get_new_crtc_state(state, crtc);
	u64 new_size = ALIGN(new_state->mode.hdisplay *
			     new_state->mode.vdisplay * 4, PAGE_SIZE);

	if (adp->command_scanout) {
		spin_lock_irqsave(&crtc->dev->event_lock, flags);
		if (new_state->event) {
			drm_crtc_send_vblank_event(crtc, new_state->event);
			new_state->event = NULL;
		}
		spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
		return;
	}

	if (new_size != adp->mask_buf_size) {
		if (adp->mask_buf)
			dma_free_coherent(crtc->dev->dev, adp->mask_buf_size,
					  adp->mask_buf, adp->mask_iova);
		adp->mask_buf = NULL;
		if (new_size != 0) {
			adp->mask_buf = dma_alloc_coherent(crtc->dev->dev, new_size,
							   &adp->mask_iova, GFP_KERNEL);
			memset(adp->mask_buf, 0xFF, new_size);
			writel(adp->mask_iova, adp->be + ADBE_MASK_BUF);
		}
		adp->mask_buf_size = new_size;
	}
	writel(ADBE_FIFO_SYNC | frame_num, adp->be + ADBE_FIFO);
	//FIXME: use adbe flush interrupt
	if (crtc->state->event) {
		struct drm_pending_vblank_event *event = crtc->state->event;

		crtc->state->event = NULL;
		spin_lock_irqsave(&crtc->dev->event_lock, flags);

		if (drm_crtc_vblank_get(crtc) != 0)
			drm_crtc_send_vblank_event(crtc, event);
		else
			adp->event = event;

		spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
	}
}

static const struct drm_crtc_funcs adp_crtc_funcs = {
	.destroy = drm_crtc_cleanup,
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.reset = drm_atomic_helper_crtc_reset,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_crtc_destroy_state,
	.enable_vblank = adp_crtc_enable_vblank,
	.disable_vblank = adp_crtc_disable_vblank,
};


static const struct drm_crtc_helper_funcs adp_crtc_helper_funcs = {
	.atomic_enable = adp_crtc_atomic_enable,
	.atomic_disable = adp_crtc_atomic_disable,
	.atomic_flush = adp_crtc_atomic_flush,
};

static int adp_setup_crtc(struct adp_drv_private *adp)
{
	struct drm_device *drm = &adp->drm;
	struct drm_plane *primary;
	int ret;

	primary = adp_plane_new(adp);
	if (IS_ERR(primary))
		return PTR_ERR(primary);

	ret = drm_crtc_init_with_planes(drm, &adp->crtc, primary,
					NULL, &adp_crtc_funcs, NULL);
	if (ret)
		return ret;

	drm_crtc_helper_add(&adp->crtc, &adp_crtc_helper_funcs);
	return 0;
}

static const struct drm_mode_config_funcs adp_mode_config_funcs = {
	.fb_create = drm_gem_fb_create_with_dirty,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

static int adp_setup_mode_config(struct adp_drv_private *adp)
{
	struct drm_device *drm = &adp->drm;
	int ret;
	u32 size;

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;

	/*
	 * Query screen size restrict the frame buffer size to the screen size
	 * aligned to the next multiple of 64. This is not necessary but can be
	 * used as simple check for non-desktop devices.
	 * Xorg's modesetting driver does not care about the connector
	 * "non-desktop" property. The max frame buffer width or height can be
	 * easily checked and a device can be reject if the max width/height is
	 * smaller than 120 for example.
	 * Any touchbar daemon is not limited by this small framebuffer size.
	 */
	size = readl(adp->fe + ADP_SCREEN_SIZE);

	if (adp->command_scanout)
		size = SUMMIT_SCREEN_SIZE;

	drm->mode_config.min_width = 32;
	drm->mode_config.min_height = 32;
	drm->mode_config.max_width = ALIGN(FIELD_GET(ADP_SCREEN_HSIZE, size), 64);
	drm->mode_config.max_height = ALIGN(FIELD_GET(ADP_SCREEN_VSIZE, size), 64);
	drm->mode_config.preferred_depth = 24;
	drm->mode_config.prefer_shadow = 0;
	drm->mode_config.funcs = &adp_mode_config_funcs;

	ret = adp_setup_crtc(adp);
	if (ret) {
		drm_err(drm, "failed to create crtc");
		return ret;
	}

	adp->encoder = drmm_plain_encoder_alloc(drm, NULL, DRM_MODE_ENCODER_DSI, NULL);
	if (IS_ERR(adp->encoder)) {
		drm_err(drm, "failed to init encoder");
		return PTR_ERR(adp->encoder);
	}
	adp->encoder->possible_crtcs = ALL_CRTCS;

	ret = drm_bridge_attach(adp->encoder, adp->next_bridge, NULL,
				DRM_BRIDGE_ATTACH_NO_CONNECTOR);
	if (ret) {
		drm_err(drm, "failed to init bridge chain");
		return ret;
	}

	adp->connector = drm_bridge_connector_init(drm, adp->encoder);
	if (IS_ERR(adp->connector))
		return PTR_ERR(adp->connector);

	ret = drm_vblank_init(drm, drm->mode_config.num_crtc);
	if (ret < 0) {
		drm_err(drm, "failed to initialize vblank");
		return ret;
	}

	drm_mode_config_reset(drm);

	return 0;
}

static int adp_parse_of(struct platform_device *pdev, struct adp_drv_private *adp)
{
	struct device *dev = &pdev->dev;

	adp->be = devm_platform_ioremap_resource_byname(pdev, "be");
	if (IS_ERR(adp->be)) {
		dev_err(dev, "failed to map display backend mmio");
		return PTR_ERR(adp->be);
	}

	adp->fe = devm_platform_ioremap_resource_byname(pdev, "fe");
	if (IS_ERR(adp->fe)) {
		dev_err(dev, "failed to map display pipe mmio");
		return PTR_ERR(adp->fe);
	}

	adp->be_irq = platform_get_irq_byname(pdev, "be");
	if (adp->be_irq < 0)
		return adp->be_irq;

	adp->fe_irq = platform_get_irq_byname(pdev, "fe");
	if (adp->fe_irq < 0)
		return adp->fe_irq;

	adp->dcs_after_power_loss = of_property_read_bool(dev->of_node,
							  "apple,dcs-scanout-after-power-loss");
	return 0;
}

static irqreturn_t adp_fe_irq(int irq, void *arg)
{
	struct adp_drv_private *adp = (struct adp_drv_private *)arg;
	u32 int_status;
	u32 int_ctl;

	int_status = readl(adp->fe + ADP_INT_STATUS);
	if (int_status & ADP_INT_STATUS_VBLANK) {
		drm_crtc_handle_vblank(&adp->crtc);
		spin_lock(&adp->crtc.dev->event_lock);
		if (adp->event) {
			int_ctl = readl(adp->fe + ADP_CTRL);
			if ((int_ctl & 0xF00) == 0x600) {
				drm_crtc_send_vblank_event(&adp->crtc, adp->event);
				adp->event = NULL;
				drm_crtc_vblank_put(&adp->crtc);
			}
		}
		spin_unlock(&adp->crtc.dev->event_lock);
	}

	writel(int_status, adp->fe + ADP_INT_STATUS);


	return IRQ_HANDLED;
}

static int adp_drm_bind(struct device *dev)
{
	struct drm_device *drm = dev_get_drvdata(dev);
	struct adp_drv_private *adp = to_adp(drm);
	int err;

	if (adp->summit && readl(adp->fe + ADP_SCREEN_SIZE) != SUMMIT_SCREEN_SIZE) {
		if (adp_restore_video_mode(adp)) {
			drm_info(drm, "video-mode scanout restored after display pipe power loss\n");
		} else {
			adp->command_scanout = true;
			drm_info(drm, "using DCS frame transfers after display pipe power loss\n");
		}
	}
	if (!adp->command_scanout)
		writel(ADP_CTRL_FIFO_ON, adp->fe + ADP_CTRL);

	adp->next_bridge = drmm_of_get_bridge(&adp->drm, dev->of_node, 0, 0);
	if (IS_ERR(adp->next_bridge)) {
		dev_err(dev, "failed to find next bridge");
		return PTR_ERR(adp->next_bridge);
	}

	err = adp_setup_mode_config(adp);
	if (err < 0)
		return err;

	err = request_irq(adp->fe_irq, adp_fe_irq, 0, "adp-fe", adp);
	if (err)
		return err;

	err = drm_dev_register(&adp->drm, 0);
	if (err)
		return err;

	return 0;
}

static void adp_drm_unbind(struct device *dev)
{
	struct drm_device *drm = dev_get_drvdata(dev);
	struct adp_drv_private *adp = to_adp(drm);

	drm_dev_unregister(drm);
	drm_atomic_helper_shutdown(drm);
	free_irq(adp->fe_irq, adp);
}

static const struct component_master_ops adp_master_ops = {
	.bind	= adp_drm_bind,
	.unbind = adp_drm_unbind,
};

static int compare_dev(struct device *dev, void *data)
{
	return dev->of_node == data;
}

static void adp_put_summit(void *data)
{
	struct mipi_dsi_device *dsi = data;

	put_device(&dsi->dev);
}

static int adp_probe(struct platform_device *pdev)
{
	struct device_node *port;
	struct component_match *match = NULL;
	struct adp_drv_private *adp;
	int err;

	adp = devm_drm_dev_alloc(&pdev->dev, &adp_driver, struct adp_drv_private, drm);
	if (IS_ERR(adp))
		return PTR_ERR(adp);

	dev_set_drvdata(&pdev->dev, &adp->drm);

	err = adp_parse_of(pdev, adp);
	if (err < 0)
		return err;

	port = of_graph_get_remote_node(pdev->dev.of_node, 0, 0);
	if (!port)
		return -ENODEV;

	{
		struct device_node *panel = of_graph_get_remote_node(port, 1, 0);

		if (of_device_is_compatible(panel, "apple,summit")) {
			struct mipi_dsi_device *summit;

			summit = of_find_mipi_dsi_device_by_node(panel);
			if (!summit) {
				err = -EPROBE_DEFER;
			} else if (adp_mipi_can_resume(summit->host)) {
				adp->summit = summit;
				err = devm_add_action_or_reset(&pdev->dev,
							       adp_put_summit, summit);
			} else {
				put_device(&summit->dev);
			}
		}
		of_node_put(panel);
		if (err) {
			of_node_put(port);
			return err;
		}
	}
	drm_of_component_match_add(&pdev->dev, &match, compare_dev, port);
	of_node_put(port);

	return component_master_add_with_match(&pdev->dev, &adp_master_ops, match);
}

static void adp_remove(struct platform_device *pdev)
{
	component_master_del(&pdev->dev, &adp_master_ops);
	dev_set_drvdata(&pdev->dev, NULL);
}

static const struct of_device_id adp_of_match[] = {
	{ .compatible = "apple,h7-display-pipe", },
	{ },
};
MODULE_DEVICE_TABLE(of, adp_of_match);

static int adp_suspend(struct device *dev)
{
	struct drm_device *drm = dev_get_drvdata(dev);

	if (!drm || !drm->registered || !to_adp(drm)->summit)
		return 0;
	return drm_mode_config_helper_suspend(drm);
}

/*
 * Post-power-loss re-init of the display pipeline. A suspend deep enough to
 * power the dispdfr_fe/_be/mipi_dsi domains off leaves the frontend and the
 * backend unconfigured: the frontend holds no mode and SCREEN_SIZE reads
 * zero. The atomic update path only reprograms per-frame registers, so
 * nothing in this driver rewrites the mode words after a resume; without
 * them, scanout has to fall back to DCS command transfers.
 *
 * The word lists below replay the pipe's mode setup, from a capture of the
 * machine's own wake path (our hypervisor MMIO write trace of a macOS wake
 * on the J293 Touch Bar machine in our lab). Registers the driver already
 * names are written with its defines. The remaining words are replayed in
 * capture order: their exact function is not identified yet, so they are
 * kept as captured rather than given guessed field names. The DSI/DPHY and
 * panel half is restored by adpdrm-mipi's resume and the DART by its own
 * driver; both run before the PM complete phase this is called from.
 *
 * ADP_CTRL keeps the driver's FIFO_ON (0x601) instead of the capture's
 * 0x401: the FE interrupt handler only delivers vblank events with 0x600
 * set.
 */
struct adp_reinit_word {
	u32 off;
	u32 val;
};

static const struct adp_reinit_word adp_be_reinit[] = {
	/* pipe enable words */
	{ 0x108c,		0x00000000 },
	{ ADBE_BLEND_EN2,	BIT(0) },
	{ ADBE_LAYER_EN4,	BIT(0) },
	{ 0x60f4,		BIT(0) },	/* second plane's copy of ADBE_LAYER_EN4 (+0x2000) */
	{ 0x1048,		0x00000011 },
	{ 0x1030,		(SUMMIT_WIDTH << 16) | SUMMIT_HEIGHT },	/* backend size word: word order swapped vs the frontend's */
	{ 0x2024,		0x00000000 },
	{ ADBE_LAYER_CTL,	ADBE_LAYER_CTL_ENABLE },
	{ ADBE_BLEND_EN2,	BIT(0) },
	{ ADBE_BLEND_EN4,	BIT(0) },
	/* mode setup words */
	{ 0x1050,		0x0020111f },
	{ 0x1054,		0x060e06ce },
	{ 0x1058,		0x04600101 },
	{ 0x105c,		0x00be00b6 },
	{ 0x1060,		0x0082007a },
	{ 0x1078,		0x00000111 },
	{ 0x107c,		0x00160001 },
	/* per-plane words: plane 0 at 0x40xx, plane 1 at 0x60xx */
	{ 0x4024,		0x000301d3 },
	{ 0x4028,		0x000301d3 },
	{ 0x6024,		0x000301d3 },
	{ 0x6028,		0x000301d3 },
	{ 0x20ac,		0x000006e0 },
	/* words near the FIFO block; function not identified */
	{ 0x110c,		0x00000001 },
	{ 0x1110,		0x00000008 },
	{ 0x1114,		0x00000002 },
	{ 0x1118,		0x0a3f0000 },
	{ 0x111c,		0x00000aab },
	{ 0x1120,		0x00000000 },
	{ 0x1124,		0x00000000 },
	{ 0x1128,		0x00000032 },
	{ 0x112c,		0x00000000 },
	/* paired words at 0x5c80/0x7c80; function not identified */
	{ 0x5c80,		0x00000002 },
	{ 0x7c80,		0x00000002 },
};

static const struct adp_reinit_word adp_fe_reinit[] = {
	{ 0x0004,		0x6a700000 },
	{ ADP_SCREEN_SIZE,	SUMMIT_SCREEN_SIZE },
	{ 0x0010,		0x012c0020 },
	{ 0x0014,		0x00020008 },
	{ 0x0018,		0x00080008 },
	{ 0x0024,		0x000100fa },
	{ 0x0028,		0x00090000 },
	{ 0x002c,		0x00000000 },
	{ 0x0020,		0x00000000 },
	{ 0x0044,		0x00000000 },
	{ 0x0048,		0x00000000 },
	{ 0x004c,		0x00000000 },
	{ 0x0050,		0x00000000 },
	{ ADP_INT_STATUS,	0x00040000 },	/* captured interrupt word; source not identified */
	{ 0x0104,		0x00000000 },
	{ 0x0108,		SUMMIT_SCREEN_SIZE },	/* second frontend size word */
	{ 0x0008,		0x2000e400 },
};

/* Backend words that start scanout at the end of the capture's kick:
 * 0x1028 cleared, then the 0x102c mask value. Function not identified. */
static const struct adp_reinit_word adp_be_kick[] = {
	{ 0x1028, 0x00000000 },
	{ 0x102c, 0x00010fff },
};

static int adp_reinit_video_mode(struct adp_drv_private *adp)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(adp_be_reinit); i++)
		writel(adp_be_reinit[i].val, adp->be + adp_be_reinit[i].off);
	for (i = 0; i < ARRAY_SIZE(adp_fe_reinit); i++)
		writel(adp_fe_reinit[i].val, adp->fe + adp_fe_reinit[i].off);

	/* The backend lost the mask buffer base with the rest of its state;
	 * the atomic resume only rewrites it when the mode size changes. */
	if (adp->mask_buf)
		writel(adp->mask_iova, adp->be + ADBE_MASK_BUF);

	writel(ADP_CTRL_FIFO_ON, adp->fe + ADP_CTRL);
	for (i = 0; i < ARRAY_SIZE(adp_be_kick); i++)
		writel(adp_be_kick[i].val, adp->be + adp_be_kick[i].off);

	/* The frontend holds SCREEN_SIZE only while configured and powered:
	 * the readback is the proof that the re-init took. */
	if (readl(adp->fe + ADP_SCREEN_SIZE) != SUMMIT_SCREEN_SIZE)
		return -ENODEV;

	/* Acknowledge the frontend interrupt state of the capture: the low
	 * bits are the known sources; bit 18 appears in every wake capture,
	 * its source is not identified. */
	writel(BIT(18) | ADP_INT_STATUS_INT_MASK, adp->fe + ADP_INT_STATUS);
	writel(0xe4a, adp->be + 0x1028);	/* backend ack word from the capture */
	adp->command_scanout = false;
	return 0;
}

/*
 * After the pipe lost power: true where video-mode scanout was restored, false
 * where frames go out as DCS command transfers instead. A pipe whose DT asks for
 * those isn't re-initialized: its re-init can read back right and still send no
 * frame.
 */
static bool adp_restore_video_mode(struct adp_drv_private *adp)
{
	if (!adp->summit || adp->dcs_after_power_loss)
		return false;
	return adp_reinit_video_mode(adp) == 0;
}

static void adp_complete(struct device *dev)
{
	struct drm_device *drm = dev_get_drvdata(dev);
	struct adp_drv_private *adp;
	int ret;

	if (!drm || !drm->registered || !drm->mode_config.suspend_state)
		return;
	adp = to_adp(drm);
	if (readl(adp->fe + ADP_SCREEN_SIZE) != SUMMIT_SCREEN_SIZE) {
		if (adp_restore_video_mode(adp)) {
			drm_info(drm, "video-mode scanout restored after display pipe power loss\n");
		} else {
			/* Once: a pipe in DCS mode reads as unconfigured at every wake */
			if (!adp->command_scanout)
				drm_info(drm, "using DCS frame transfers after display pipe power loss\n");
			adp->command_scanout = true;
		}
	}
	ret = drm_mode_config_helper_resume(drm);
	if (ret)
		drm_err(drm, "restoring Summit scanout failed: %d\n", ret);
}

static const struct dev_pm_ops adp_pm_ops = {
	.suspend = pm_sleep_ptr(adp_suspend),
	.complete = pm_sleep_ptr(adp_complete),
};

static struct platform_driver adp_platform_driver = {
	.driver = {
		.name = "adp",
		.pm = pm_sleep_ptr(&adp_pm_ops),
		.of_match_table = adp_of_match,
	},
	.probe = adp_probe,
	.remove = adp_remove,
};

module_platform_driver(adp_platform_driver);

MODULE_DESCRIPTION("Apple Display Pipe DRM driver");
MODULE_LICENSE("GPL");
