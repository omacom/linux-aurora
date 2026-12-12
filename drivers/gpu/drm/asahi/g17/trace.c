// SPDX-License-Identifier: GPL-2.0-only OR MIT
#include <linux/dma-fence.h>
#include <asm/arch_timer.h>
#include <linux/math64.h>

#include "trace_api.h"

#define CREATE_TRACE_POINTS
#include "trace.h"

void asahi_g17_trace_submit(u8 phase, u64 submit_id, u32 ctx, u32 inputs,
			    u32 outputs, s32 result, struct dma_fence *fence)
{
	if (trace_aurora_g17_submit_enabled())
		trace_aurora_g17_submit(phase, submit_id, ctx, inputs, outputs,
				       result, fence ? fence->context : 0,
				       fence ? fence->seqno : 0,
				       __arch_counter_get_cntvct());
}

void asahi_g17_trace_output(s32 result, struct dma_fence *fence)
{
	if (trace_aurora_g17_output_enabled())
		trace_aurora_g17_output(result, fence ? fence->context : 0,
				       fence ? fence->seqno : 0,
				       __arch_counter_get_cntvct());
}

bool asahi_g17_trace_publish_enabled(void)
{
	return trace_aurora_g17_publish_enabled();
}

void asahi_g17_trace_publish(u8 engine, u8 qid, u32 ordinal, u32 ctx, u64 seq,
			     struct dma_fence *fence)
{
	trace_aurora_g17_publish(engine, qid, ordinal, ctx, seq,
				fence ? fence->context : 0, fence ? fence->seqno : 0,
				__arch_counter_get_cntvct());
}

void asahi_g17_trace_complete(u8 engine, u8 qid, u32 ordinal, u32 ctx, u64 seq,
			      u64 gpu_start, u64 gpu_end)
{
	if (trace_aurora_g17_complete_enabled())
		trace_aurora_g17_complete(engine, qid, ordinal, ctx, seq, gpu_start,
					 gpu_end, __arch_counter_get_cntvct());
}

void asahi_g17_trace_bind(u8 engine, u8 qid, u32 ctx, u8 kind)
{
	trace_aurora_g17_bind(engine, qid, ctx, kind);
}

bool asahi_g17_trace_doorbell_enabled(void)
{
	return trace_aurora_g17_doorbell_enabled();
}

void asahi_g17_trace_doorbell(u8 engine, u32 power)
{
	trace_aurora_g17_doorbell(engine, power, __arch_counter_get_cntvct());
}

void asahi_g17_trace_message(u8 kind, u64 value)
{
	if (trace_aurora_g17_message_enabled())
		trace_aurora_g17_message(kind, value, __arch_counter_get_cntvct());
}

void asahi_g17_trace_event(u8 phase)
{
	if (trace_aurora_g17_event_enabled())
		trace_aurora_g17_event(phase, __arch_counter_get_cntvct());
}

void asahi_g17_trace_teardown(u8 kind, u64 a, u64 b, u64 c)
{
	if (trace_aurora_g17_teardown_enabled())
		trace_aurora_g17_teardown(kind, a, b, c);
}

bool asahi_g17_trace_report_enabled(void)
{
	return trace_aurora_g17_report_enabled();
}

void asahi_g17_trace_report(u8 role, u8 ring, const u32 *words)
{
	trace_aurora_g17_report(role, ring, words, __arch_counter_get_cntvct());
}

void asahi_g17_trace_inputs(u32 ctx, u64 seq, u8 phase, u32 inputs, u32 sources,
			    u32 waits, bool converted)
{
    if (trace_aurora_g17_inputs_enabled())
	trace_aurora_g17_inputs(ctx, seq, phase, inputs, sources, waits,
			      converted, __arch_counter_get_cntvct());
}

void asahi_g17_trace_schedule(u8 engine, u32 ctx, u64 seq, u8 phase, s32 detail)
{
    if (trace_aurora_g17_schedule_enabled())
	trace_aurora_g17_schedule(engine, ctx, seq, phase, detail,
				__arch_counter_get_cntvct());
}

/*
 * The CPU's virtual counter in ticks of `hz`: the firmware stamps command
 * execution with the same system time base at its own rate (24 MHz, while the
 * CPU counter runs at 1 GHz on T6040 and T8140; both read the same seconds).
 */
u64 asahi_g17_firmware_clock(u64 hz)
{
	return mul_u64_u64_div_u64(__arch_counter_get_cntvct(), hz, arch_timer_get_cntfrq());
}
