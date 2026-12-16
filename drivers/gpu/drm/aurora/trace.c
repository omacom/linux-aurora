// SPDX-License-Identifier: GPL-2.0-only
#include <linux/dma-fence.h>
#include <linux/ktime.h>

#ifdef CONFIG_ARM64
#include <asm/arch_timer.h>
#endif

#include "trace_api.h"

#define CREATE_TRACE_POINTS
#include "trace.h"

static inline u64 aurora_trace_counter(void)
{
#ifdef CONFIG_ARM64
	return __arch_counter_get_cntvct();
#else
	return ktime_get_ns();
#endif
}

void aurora_trace_kick(u8 phase, u32 qid, u32 count, s32 result)
{
	if (trace_aurora_kick_enabled())
		trace_aurora_kick(phase, qid, count, result,
				  aurora_trace_counter());
}

void aurora_trace_doorbell(u8 phase, u32 dm, u8 prio, s32 result)
{
	if (trace_aurora_doorbell_enabled())
		trace_aurora_doorbell(phase, dm, prio, result,
				      aurora_trace_counter());
}

void aurora_trace_irq(u8 phase, u8 is_sec, u8 ep, u64 msg)
{
	if (trace_aurora_irq_enabled())
		trace_aurora_irq(phase, is_sec, ep, msg,
				 aurora_trace_counter());
}

void aurora_trace_publish(u8 engine, u32 qid, u64 stamp, struct dma_fence *fence,
			  u8 barriers)
{
	if (trace_aurora_publish_enabled())
		trace_aurora_publish(engine, qid, stamp, fence ? fence->context : 0,
				     fence ? fence->seqno : 0, barriers,
				     aurora_trace_counter());
}

void aurora_trace_keep(u32 uq, u32 qid, u8 engine, u32 index, u8 reason,
		       struct dma_fence *fence, u32 depth)
{
	if (trace_aurora_keep_enabled())
		trace_aurora_keep(uq, qid, engine, index, reason,
				  fence ? fence->context : 0,
				  fence ? fence->seqno : 0, depth,
				  aurora_trace_counter());
}

bool aurora_trace_vm_bind_enabled(void)
{
	return trace_aurora_vm_bind_enabled();
}

void aurora_trace_vm_bind(u8 phase, u32 ops, u64 pages, u64 value, s32 result)
{
	if (trace_aurora_vm_bind_enabled())
		trace_aurora_vm_bind(phase, ops, pages, value, result,
				     aurora_trace_counter());
}

bool aurora_trace_complete_enabled(void)
{
	return trace_aurora_complete_enabled();
}

void aurora_trace_complete(u32 qid, u64 stamp, u64 hw_stamp, u64 gpu_start,
			   u64 gpu_end, struct dma_fence *fence)
{
	if (trace_aurora_complete_enabled())
		trace_aurora_complete(qid, stamp, hw_stamp, gpu_start, gpu_end,
				      fence ? fence->context : 0,
				      fence ? fence->seqno : 0,
				      aurora_trace_counter());
}
