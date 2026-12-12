/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Apple AVE auxiliary DMA fault counter sharing between apple-ave-dma and
 * apple-ave.
 *
 * Copyright The Aurora Silicon Contributors
 */
#ifndef _APPLE_AVE_DMA_H_
#define _APPLE_AVE_DMA_H_

#include <linux/types.h>

struct apple_ave_dma_faults;
struct device_node;

struct apple_ave_dma_faults *
apple_ave_dma_faults_get(struct device_node *sys_pd);
void apple_ave_dma_faults_put(struct apple_ave_dma_faults *faults);
u64 apple_ave_dma_fault_count(const struct apple_ave_dma_faults *faults);
u64 apple_ave_dma_fault_sync(struct apple_ave_dma_faults *faults);
#if IS_ENABLED(CONFIG_VIDEO_APPLE_AVE_CMD_KUNIT_TEST)
void apple_ave_dma_fault_record(struct apple_ave_dma_faults *faults);
#endif

#endif
