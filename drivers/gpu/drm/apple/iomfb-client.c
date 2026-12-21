// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Common RTKit shared-memory, contiguous DMA/PIODMA buffer pool, and
 * flip-event helpers shared by the native 14.7 and 26.6 DCPLink clients.
 *
 * Copyright The Asahi Linux Contributors
 * Based on the M3 Pro DCP lab client by Eryk Wieliczko.
 */

#include <linux/align.h>
#include <linux/completion.h>
#include <linux/dev_printk.h>
#include <linux/dma-fence.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/iommu.h>
#include <linux/log2.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_device.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/scatterlist.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/soc/apple/rtkit.h>
#include <linux/spinlock.h>
#include <linux/unaligned.h>

#include <drm/drm_device.h>
#include <drm/drm_file.h>
#include <drm/drm_modes.h>
#include <drm/drm_vblank.h>

#include "dcp.h"
#include "dcp-internal.h"
#include "iomfb-client.h"
#include "iomfb-properties.h"
#include "parser.h"

#define IOMFB_CLIENT_ALLOC_FLAGS	0x703
#define IOMFB_CLIENT_MAX_BUFFER		SZ_16M
#define IOMFB_CLIENT_MAX_BUFFER_BYTES	SZ_64M

/*
 * Buffers the firmware already owns must lie in a reserved region the boot
 * loader described, and be mapped linearly there. The OS log is a physical
 * address, not a DART address.
 */
int iomfb_client_shmem_setup(struct device *dev, struct apple_rtkit_shmem *bfr)
{
	struct iommu_domain *domain = iommu_get_domain_for_dev(dev);
	phys_addr_t phys;
	int i;

	if (!bfr->size || bfr->size > SZ_16M || !domain)
		return -EINVAL;
	if (!bfr->iova) {
		bfr->buffer = dma_alloc_coherent(dev, bfr->size, &bfr->iova, GFP_KERNEL);
		if (!bfr->buffer)
			return -ENOMEM;
		memset(bfr->buffer, 0, bfr->size);
		dma_wmb();
		return 0;
	}
	phys = iommu_iova_to_phys(domain, bfr->iova);
	for (i = 0; ; i++) {
		struct device_node *node = of_parse_phandle(dev->of_node, "memory-region", i);
		struct resource res;
		size_t off;
		bool oslog, valid;

		if (!node)
			return -ERANGE;
		oslog = of_property_read_bool(node, "apple,dcp-os-log");
		valid = !of_address_to_resource(node, 0, &res);
		of_node_put(node);
		if (!valid)
			continue;
		if (oslog && bfr->iova == res.start)
			phys = res.start;
		if (phys < res.start || phys > res.end || bfr->size - 1 > res.end - phys)
			continue;
		if (!oslog) {
			for (off = 0; off < bfr->size; off += SZ_16K)
				if (iommu_iova_to_phys(domain, bfr->iova + off) != phys + off)
					return -ERANGE;
			if (iommu_iova_to_phys(domain, bfr->iova + bfr->size - 1) !=
			    phys + bfr->size - 1)
				return -ERANGE;
		}
		bfr->buffer = memremap(phys, bfr->size, MEMREMAP_WB);
		if (!bfr->buffer)
			return -ENOMEM;
		bfr->is_mapped = true;
		dev_dbg(dev, "RTKit buffer at %pad: %pa, %zu bytes\n", &bfr->iova, &phys,
			bfr->size);
		return 0;
	}
}

void iomfb_client_shmem_destroy(struct device *dev, struct apple_rtkit_shmem *bfr)
{
	if (bfr->is_mapped)
		memunmap(bfr->buffer);
	else
		dma_free_coherent(dev, bfr->size, bfr->buffer, bfr->iova);
}

/* Releases helper waiters without reporting a completed flip. */
void iomfb_client_cancel_event(struct apple_dcp *dcp)
{
	struct apple_crtc *crtc = dcp->crtc;
	struct drm_pending_vblank_event *event;
	unsigned long flags;

	spin_lock_irqsave(&crtc->base.dev->event_lock, flags);
	event = crtc->event;
	crtc->event = NULL;
	spin_unlock_irqrestore(&crtc->base.dev->event_lock, flags);
	if (!event)
		return;
	if (event->base.fence) {
		dma_fence_set_error(event->base.fence, -EIO);
		dma_fence_signal(event->base.fence);
	}
	if (event->base.completion) {
		complete_all(event->base.completion);
		if (event->base.completion_release)
			event->base.completion_release(event->base.completion);
		event->base.completion = NULL;
	}
	drm_event_cancel_free(crtc->base.dev, &event->base);
}

/*
 * Handles firmware D451 allocate-buffer callbacks (20-byte request, 28-byte
 * reply), allocating a physically contiguous buffer tracked until reboot.
 */
int iomfb_client_alloc_buffer(struct device *dev, struct iomfb_client_pool *pool,
			      const u8 *in, u8 *out)
{
	u32 flags = get_unaligned_le32(in);
	u64 request = get_unaligned_le64(in + 4);
	u32 alignment = get_unaligned_le32(in + 12);
	struct iomfb_client_buffer *buf;
	struct sg_table table;
	dma_addr_t iova;
	phys_addr_t phys;
	size_t size;
	void *cpu;
	u32 id;
	int ret;

	dev_dbg(dev, "allocation flags %#x size %llu alignment %u\n",
		flags, request, alignment);
	if (flags != IOMFB_CLIENT_ALLOC_FLAGS || !is_power_of_2(alignment) ||
	    alignment > SZ_16K || in[16] || in[17] || in[18] ||
	    !request || request > IOMFB_CLIENT_MAX_BUFFER)
		return -EINVAL;

	size = ALIGN(request, SZ_16K);
	if (pool->count == IOMFB_CLIENT_MAX_BUFFERS ||
	    pool->bytes + size > IOMFB_CLIENT_MAX_BUFFER_BYTES)
		return -ENOSPC;

	/*
	 * Contiguous memory comes from the CMA area first and from the page
	 * allocator when that is in use: the CMA miss is not a failure.
	 */
	cpu = dma_alloc_attrs(dev, size, &iova, GFP_KERNEL | __GFP_NOWARN,
			      DMA_ATTR_FORCE_CONTIGUOUS);
	if (!cpu) {
		dev_err(dev, "no contiguous memory for a %zu byte DCP buffer\n", size);
		return -ENOMEM;
	}
	ret = dma_get_sgtable_attrs(dev, &table, cpu, iova, size,
				    DMA_ATTR_FORCE_CONTIGUOUS);
	if (ret)
		goto free;
	if (table.orig_nents != 1 || table.sgl->length < size) {
		sg_free_table(&table);
		ret = -ERANGE;
		goto free;
	}
	phys = sg_phys(table.sgl);
	sg_free_table(&table);
	if ((phys | iova) & (alignment - 1)) {
		ret = -EINVAL;
		goto free;
	}

	memset(cpu, 0, size);
	dma_wmb();
	buf = &pool->buffers[pool->count];
	buf->cpu = cpu;
	buf->iova = iova;
	buf->phys = phys;
	buf->size = size;
	pool->bytes += size;
	/* The firmware takes id 0 as a failure. */
	id = ++pool->count;
	dev_info(dev, "DCP buffer %u: %zu bytes at %pad\n", id, size, &iova);

	put_unaligned_le64(buf->phys, out);
	put_unaligned_le64(buf->iova, out + 8);
	put_unaligned_le64(buf->size, out + 16);
	put_unaligned_le32(id, out + 24);
	return 0;

free:
	dma_free_attrs(dev, size, cpu, iova, DMA_ATTR_FORCE_CONTIGUOUS);
	return ret;
}

/* Maps a firmware buffer at the same address for the PIODMA stream. */
int iomfb_client_map_piodma(struct device *dev, struct iomfb_client_pool *pool,
			    const char *handoff_prop, u64 id, dma_addr_t *iova)
{
	struct iomfb_client_buffer *buf;
	struct device_node *node;
	size_t offset;
	u32 marker;
	int ret;

	if (!id || id > pool->count)
		return -EINVAL;
	buf = &pool->buffers[id - 1];
	if (buf->retired)
		return -EINVAL;
	if (buf->piodma_mapped) {
		*iova = buf->iova;
		return 0;
	}
	if (!pool->piodma) {
		/* The display gate adds an external pipe's piodma with its DART. */
		node = of_get_child_by_name(dev->of_node, "piodma");
		if (!node || !of_device_is_available(node) || !handoff_prop ||
		    of_property_read_u32(node, handoff_prop, &marker) || marker != 1) {
			of_node_put(node);
			return -ENODEV;
		}
		pool->piodma = of_platform_device_create(node, NULL, dev);
		if (!pool->piodma) {
			of_node_put(node);
			return -ENOMEM;
		}
		ret = dma_set_mask_and_coherent(&pool->piodma->dev, DMA_BIT_MASK(42));
		if (!ret)
			ret = of_dma_configure(&pool->piodma->dev, node, true);
		of_node_put(node);
		/* Never destroy a device attached to a locked DART stream. */
		if (ret)
			return ret;
		pool->piodma_domain = iommu_get_domain_for_dev(&pool->piodma->dev);
	}
	if (IS_ERR_OR_NULL(pool->piodma_domain))
		return -EIO;
	ret = iommu_map(pool->piodma_domain, buf->iova, buf->phys, buf->size,
			IOMMU_READ | IOMMU_WRITE, GFP_KERNEL);
	if (ret)
		return ret;
	/*
	 * Verify contiguous 16 KiB translation; leave any mapped entries intact
	 * on mismatch rather than tearing down a locked PIODMA DART stream.
	 */
	for (offset = 0; offset < buf->size; offset += SZ_16K)
		if (iommu_iova_to_phys(pool->piodma_domain, buf->iova + offset) !=
		    buf->phys + offset)
			return -EIO;
	buf->piodma_mapped = true;
	dev_info(dev, "PIODMA mapped DCP buffer %llu: %zu bytes at %pad\n",
		 id, buf->size, &buf->iova);
	*iova = buf->iova;
	return 0;
}

/* Release: the buffer stays allocated and mapped until reboot. */
int iomfb_client_retire_buffer(struct iomfb_client_pool *pool,
			       const u8 *in, u8 *out)
{
	u32 id = get_unaligned_le32(in);

	if (!id || id > pool->count || pool->buffers[id - 1].retired)
		return -EINVAL;
	pool->buffers[id - 1].retired = true;
	out[0] = 1;
	return 0;
}

/*
 * Selects the boot panel's native timing (less hidden notch rows) from the
 * firmware-published PreferredTimingElements raw property.
 */
int iomfb_client_select_timing(struct apple_dcp *dcp,
			       struct iomfb_properties *props,
			       u32 panel_width, u32 panel_height,
			       bool promotion, bool zero_vrr_fallback,
			       bool log_bringup,
			       struct dcp_display_mode *out)
{
	struct dcp_display_mode *modes, *best = NULL;
	struct iomfb_raw_property *raw;
	struct dcp_parse_ctx ctx;
	unsigned int count, i;
	int ret;

	raw = iomfb_property_find(props, 0, "PreferredTimingElements");
	if (!raw)
		return -ENODATA;
	ret = parse(raw->data, raw->size, &ctx);
	if (ret)
		return ret;
	ctx.dcp = dcp;
	ctx.zero_vrr_range_fallback = zero_vrr_fallback;
	modes = enumerate_modes(&ctx, &count, dcp->panel.width_mm, dcp->panel.height_mm,
				dcp->notch_height, true, false);
	if (IS_ERR(modes))
		return PTR_ERR(modes);
	for (i = 0; i < count; i++) {
		struct drm_display_mode *m = &modes[i].mode;
		int hz = drm_mode_vrefresh(m);

		if (log_bringup)
			dev_info(dcp->dev, "timing %u/%u: " DRM_MODE_FMT "%s\n", i + 1, count,
				 DRM_MODE_ARG(m),
				 m->type & DRM_MODE_TYPE_PREFERRED ? " best" : "");
		else
			dev_dbg(dcp->dev, "timing %u/%u: " DRM_MODE_FMT "%s\n", i + 1, count,
				DRM_MODE_ARG(m),
				m->type & DRM_MODE_TYPE_PREFERRED ? " best" : "");
		if (m->hdisplay != panel_width ||
		    m->vdisplay != panel_height - dcp->notch_height ||
		    (hz != 60 && (hz != 120 || !promotion)))
			continue;
		if (!best || (m->type & DRM_MODE_TYPE_PREFERRED))
			best = &modes[i];
	}
	if (!best) {
		dev_err(dcp->dev, "no %ux%u timing at 60%s Hz among %u\n", panel_width,
			panel_height - dcp->notch_height,
			promotion ? " or 120" : "", count);
		kfree(modes);
		return -EINVAL;
	}
	*out = *best;
	kfree(modes);
	return 0;
}
