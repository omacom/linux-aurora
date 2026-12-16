/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#undef TRACE_SYSTEM
#define TRACE_SYSTEM macsmc_reboot

#if !defined(_TRACE_MACSMC_REBOOT_H) || defined(TRACE_HEADER_MULTI_READ)
#define _TRACE_MACSMC_REBOOT_H

#include <linux/tracepoint.h>

TRACE_EVENT(macsmc_reboot_mess,
	    TP_PROTO(bool valid, int error, u8 raw_value, bool read_attempted),
	    TP_ARGS(valid, error, raw_value, read_attempted),

	    TP_STRUCT__entry(__field(bool, valid)
			     __field(int, error)
			     __field(u8, raw_value)
			     __field(bool, read_attempted)
	    ),

	    TP_fast_assign(__entry->valid = valid;
			   __entry->error = error;
			   __entry->raw_value = raw_value;
			   __entry->read_attempted = read_attempted;
	    ),

	    TP_printk("valid=%d errno=%d raw_value=0x%02x read_attempted=%d",
		      __entry->valid, __entry->error, __entry->raw_value,
		      __entry->read_attempted)
);

#endif /* _TRACE_MACSMC_REBOOT_H */

#include <trace/define_trace.h>
