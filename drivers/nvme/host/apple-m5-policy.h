/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _APPLE_NVME_M5_POLICY_H_
#define _APPLE_NVME_M5_POLICY_H_
#include <linux/atomic.h>
#include <linux/completion.h>
#include <linux/ktime.h>

struct apple_nvme_m5_policy {
	u32 flush_nsid;
	u32 shn;
	unsigned int drain_ms, flush_ms, shn_ms, shn_max_ms, wd2_margin_ms, rebuild_ms;
};

/* T6050's ANS2 in a system sleep: the namespace flushed, the controller's shutdown, the bounds. */
static const struct apple_nvme_m5_policy apple_nvme_t6050_sleep_policy = {
	.flush_nsid = 1,
	.shn = NVME_CC_SHN_MASK,
	.drain_ms = 1000,
	.flush_ms = 10000,
	/*
	 * As long as macOS waits for it, from its device suspend: the controller saves its
	 * context first, which can take seconds (1.7 s in one macOS sleep). Capped well
	 * inside T6050's 120 s WD2 sleep watchdog (WDT_SUSPEND_SECS) with rollback margin.
	 */
	.shn_ms = 35000,
	.shn_max_ms = 60000,
	.wd2_margin_ms = 20000,
	.rebuild_ms = 10000,
};

enum apple_nvme_m5_phase {
	APPLE_M5_ANS_LIVE,
	APPLE_M5_ANS_PREPARING,
	APPLE_M5_ANS_PREPARED,
	APPLE_M5_ANS_FINAL,
	APPLE_M5_ANS_STARTING,
	APPLE_M5_ANS_REBUILDING,
	APPLE_M5_ANS_FAILED,
};

struct request_queue;

struct apple_nvme_m5_sleep {
	enum apple_nvme_m5_phase phase;
	atomic64_t submissions;
	bool registered, frozen, admin_frozen, held;
	/* The shutdown notification issued/completed at suspend_late, and timing */
	bool shn_issued, shn_done;
	ktime_t rebuild_deadline;
	s64 shn_us;
	int stop_error, flush_result;
	/* From apple,sleep-wake-delay-ms: the wait before the restart after a sleep */
	u32 wake_delay_ms;
	struct completion flush_done, rebuild_done;
	int rebuild_result;
	bool rebuild_active, rebuild_after_wake, rebuild_aborted, rebuild_pinned;
	struct request_queue *flushed_queue;
};
#endif
