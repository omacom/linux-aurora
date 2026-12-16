/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef AURORA_TRACE_API_H
#define AURORA_TRACE_API_H

#include <linux/types.h>

struct dma_fence;

void aurora_trace_kick(u8 phase, u32 qid, u32 count, s32 result);
void aurora_trace_doorbell(u8 phase, u32 dm, u8 prio, s32 result);
void aurora_trace_irq(u8 phase, u8 is_sec, u8 ep, u64 msg);
void aurora_trace_publish(u8 engine, u32 qid, u64 stamp, struct dma_fence *fence,
			  u8 barriers);
void aurora_trace_keep(u32 uq, u32 qid, u8 engine, u32 index, u8 reason,
		       struct dma_fence *fence, u32 depth);
bool aurora_trace_vm_bind_enabled(void);
void aurora_trace_vm_bind(u8 phase, u32 ops, u64 pages, u64 value, s32 result);
bool aurora_trace_complete_enabled(void);
void aurora_trace_complete(u32 qid, u64 stamp, u64 hw_stamp, u64 gpu_start,
			   u64 gpu_end, struct dma_fence *fence);

#endif
