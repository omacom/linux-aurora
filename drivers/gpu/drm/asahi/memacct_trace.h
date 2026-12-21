/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#undef TRACE_SYSTEM
#define TRACE_SYSTEM aurora_gpu

#if !defined(AURORA_MEMACCT_TRACE_H) || defined(TRACE_HEADER_MULTI_READ)
#define AURORA_MEMACCT_TRACE_H

#include <linux/limits.h>
#include <linux/tracepoint.h>

#ifndef TRACE_HEADER_MULTI_READ
void asahi_trace_memory_refused(u64 bytes, u64 used, u64 kernel, u64 limit,
				bool device, bool unreclaimable, bool transfer);
#endif

TRACE_EVENT(aurora_gpu_memory_refused,
	TP_PROTO(u64 bytes, u64 used, u64 kernel, u64 limit,
		 bool device, bool unreclaimable, bool transfer),
	TP_ARGS(bytes, used, kernel, limit, device, unreclaimable, transfer),
	TP_STRUCT__entry(
		__field(u64, bytes)
		__field(u64, used)
		__field(u64, kernel)
		__field(u64, limit)
		__field(bool, device)
		__field(bool, unreclaimable)
		__field(bool, transfer)
		__field(bool, overflow)
	),
	TP_fast_assign(
		__entry->bytes = bytes;
		__entry->used = used;
		__entry->kernel = kernel;
		__entry->limit = limit;
		__entry->device = device;
		__entry->unreclaimable = unreclaimable;
		__entry->transfer = transfer;
		__entry->overflow = bytes > U64_MAX - used;
	),
	TP_printk("op=%s scope=%s budget=%s bytes=%llu used=%llu kernel=%llu limit=%llu overflow=%d",
		  __entry->transfer ? "transfer" : "reserve",
		  __entry->device ? "device" : "client",
		  __entry->unreclaimable ? "unreclaimable" : "committed",
		  __entry->bytes, __entry->used, __entry->kernel, __entry->limit,
		  __entry->overflow)
);

#endif

#undef TRACE_INCLUDE_PATH
#define TRACE_INCLUDE_PATH .
#undef TRACE_INCLUDE_FILE
#define TRACE_INCLUDE_FILE memacct_trace
#include <trace/define_trace.h>
