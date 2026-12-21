// SPDX-License-Identifier: GPL-2.0-only OR MIT
#define CREATE_TRACE_POINTS
#include "memacct_trace.h"

void asahi_trace_memory_refused(u64 bytes, u64 used, u64 kernel, u64 limit,
				bool device, bool unreclaimable, bool transfer)
{
	trace_aurora_gpu_memory_refused(bytes, used, kernel, limit, device,
					unreclaimable, transfer);
}
