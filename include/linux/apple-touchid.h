/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * Touch ID sensor busy state, shared by the SEP driver (which drives the
 * sensor) and the SMC input driver (which reports the power key it sits on).
 */
#ifndef _LINUX_APPLE_TOUCHID_H
#define _LINUX_APPLE_TOUCHID_H

#include <linux/types.h>

/* How long after a capture ends a power key press still counts as part of it. */
#define APPLE_TOUCHID_GRACE_MS	1000

#if IS_ENABLED(CONFIG_APPLE_TOUCHID_BUSY)
void apple_touchid_busy_begin(void);
void apple_touchid_busy_end(void);
bool apple_touchid_busy(u64 at_ns);
#else
static inline void apple_touchid_busy_begin(void) { }
static inline void apple_touchid_busy_end(void) { }
static inline bool apple_touchid_busy(u64 at_ns) { return false; }
#endif

#endif /* _LINUX_APPLE_TOUCHID_H */
