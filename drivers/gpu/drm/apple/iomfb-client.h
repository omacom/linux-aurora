/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/* Copyright The Asahi Linux Contributors */

#ifndef APPLE_IOMFB_CLIENT_H
#define APPLE_IOMFB_CLIENT_H

#include <linux/types.h>

struct apple_dcp;
struct apple_rtkit_shmem;
struct dcp_display_mode;
struct device;
struct iomfb_properties;
struct iommu_domain;
struct platform_device;

#define IOMFB_CLIENT_MAX_BUFFERS	64

struct iomfb_client_buffer {
	void *cpu;
	dma_addr_t iova;
	phys_addr_t phys;
	size_t size;
	bool retired;
	bool piodma_mapped;
};

struct iomfb_client_pool {
	struct iomfb_client_buffer buffers[IOMFB_CLIENT_MAX_BUFFERS];
	u32 count;
	u64 bytes;
	struct platform_device *piodma;
	struct iommu_domain *piodma_domain;
};

int iomfb_client_shmem_setup(struct device *dev, struct apple_rtkit_shmem *bfr);
void iomfb_client_shmem_destroy(struct device *dev, struct apple_rtkit_shmem *bfr);
void iomfb_client_cancel_event(struct apple_dcp *dcp);

int iomfb_client_alloc_buffer(struct device *dev, struct iomfb_client_pool *pool,
			      const u8 *in, u8 *out);
int iomfb_client_map_piodma(struct device *dev, struct iomfb_client_pool *pool,
			    const char *handoff_prop, u64 id, dma_addr_t *iova);
int iomfb_client_retire_buffer(struct iomfb_client_pool *pool,
			       const u8 *in, u8 *out);

int iomfb_client_select_timing(struct apple_dcp *dcp,
			       struct iomfb_properties *props,
			       u32 panel_width, u32 panel_height,
			       bool promotion, bool zero_vrr_fallback,
			       bool log_bringup,
			       struct dcp_display_mode *out);

#endif
