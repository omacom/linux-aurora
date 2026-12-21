/* SPDX-License-Identifier: (GPL-2.0-only OR MIT) AND GPL-2.0-only */
/*
 * Apple RTKit IPC library
 * Copyright (C) The Asahi Linux Contributors
 */

#ifndef _APPLE_RTKIT_INTERAL_H
#define _APPLE_RTKIT_INTERAL_H

#include <linux/atomic.h>
#include <linux/bitfield.h>
#include <linux/bitmap.h>
#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/kfifo.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/soc/apple/mailbox.h>
#include <linux/soc/apple/rtkit.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>

#define APPLE_RTKIT_APP_ENDPOINT_START 0x20
#define APPLE_RTKIT_MAX_ENDPOINTS 0x100
#define APPLE_RTKIT_CRASHLOG_HEADER_FOURCC 0x434c4845
/* A container of crashlogs (one per task or core): 'CLGH'. */
#define APPLE_RTKIT_CRASHLOG_CONTAINER_FOURCC 0x434c4748

struct apple_rtkit_crashlog_header {
	u32 fourcc;
	u32 version;
	u32 size;
	u32 flags;
	u8 _unk[16];
};

static_assert(sizeof(struct apple_rtkit_crashlog_header) == 0x20);

enum apple_rtkit_ioreport_state {
	APPLE_RTKIT_IOREPORT_IDLE = 0,
	APPLE_RTKIT_IOREPORT_WAITING,
	APPLE_RTKIT_IOREPORT_TIMED_OUT,
};

struct apple_rtkit {
	void *cookie;
	const struct apple_rtkit_ops *ops;
	struct device *dev;

	struct apple_mbox *mbox;

	struct completion epmap_completion;
	struct completion coreanalytics_completion;
	struct completion ioreport_completion;
	struct completion iop_pwr_ack_completion;
	struct completion ap_pwr_ack_completion;
	struct completion strict_idle_done;

	/* Serializes IOReport snapshot requests and shared buffer reads. */
	struct mutex ioreport_lock;
	/* Serializes ioreport_state transitions and ioreport_completion. */
	spinlock_t ioreport_state_lock;
	enum apple_rtkit_ioreport_state ioreport_state;
	unsigned int ioreport_timeout_ms;
	bool strict_idle_waiting, strict_idle_poisoned, strict_retained_buffers;
	/* Firmware 27 sleep callbacks accepted, including queued work and reply ACKs. */
	atomic_t v27_jobs;
	bool v27_rx_failed;

	int boot_result;
	int version;
	/* How long to wait for each handshake reply from the co-processor. */
	unsigned int handshake_timeout_ms;
	/* With handshake_deadline_set, no handshake wait runs past this (jiffies). */
	unsigned long handshake_deadline;
	bool handshake_deadline_set;

	unsigned int iop_power_state;
	unsigned int ap_power_state;
	bool pwrgate_wake_pending;
	bool crashed;
	bool shutting_down;
	/*
	 * apple,sync-syslog-ack (AsahiLinux/linux#607, the T8122 dcpext):
	 * acknowledge syslog and ioreport traffic ahead of other receive work,
	 * hand out kdebug buffers, and poll the mailbox while waiting.
	 */
	bool sync_syslog_ack;
	/*
	 * Echo each OSLOG channel-0 counter, as macOS does. On unless the node has
	 * apple,sync-syslog-ack or the client turned it off; off drops the counters.
	 */
	bool oslog_echo;
	/* A counter queued for the receive work and not yet echoed. */
	u64 oslog_owed;
	/* The polled idle's receipts: how many, and the last one. */
	unsigned int polled_seen;
	struct apple_mbox_msg polled_last;
	/* What apple_rtkit_polled_exchange() waits for. */
	u8 polled_ep;
	u64 polled_mask, polled_want;
	bool polled_matched;
	/*
	 * Echoes owed while polling with the send FIFO full, oldest first, and the
	 * error that lost one. Filled by the receive callback, drained by the wait.
	 */
	DECLARE_KFIFO(polled_echoes, struct apple_mbox_msg, 32);
	int polled_echo_err;
	/* Device interrupts are off: poll the mailbox while waiting. */
	bool poll_waits;
	/* The firmware is restarting with its buffers and rings still in place. */
	bool warm_restart;
	u32 warm_last_mask;
	/* Opt-in ANS transaction; all other clients retain their old policy. */
	bool ans_hold, ans_wake, ans_hello;
	u8 ans_map_next;
	int ans_error;
	/* A port that only answers the co-processor, see apple_rtkit_port_handshake(). */
	bool port_only;
	/* Opt-in M5 scope; RX is synchronized/masked while active. Timeout keeps
	 * ap_pending until an actual matching ACK, even after leaving the scope.
	 * The preallocated queue is replayed by the ordered worker after end.
	 */
	struct {
		bool active, ap_pending, tracked, notification;
		atomic_t jobs;
		u8 endpoint;
		u64 (*stamp)(void);
		unsigned int ap_target;
		int error;
		DECLARE_KFIFO(deferred, struct apple_mbox_msg, 64);
		struct work_struct work;
	} m5_saved;
	DECLARE_KFIFO(sync_ack_fifo, struct apple_mbox_msg, 64);
	struct work_struct sync_ack_work;

	DECLARE_BITMAP(endpoints, APPLE_RTKIT_MAX_ENDPOINTS);
	/* Endpoints started in this session; kept by a retained wake. */
	DECLARE_BITMAP(started, APPLE_RTKIT_MAX_ENDPOINTS);
	/*
	 * apple_rtkit_wake_retained() in progress: the endpoint map is answered
	 * with the started endpoints and nothing is started again; a QUIESCED
	 * report gets one ON request.
	 */
	bool retained_wake;
	bool retained_on_sent;

	struct apple_rtkit_shmem ioreport_buffer;
	struct apple_rtkit_shmem coreanalytics_buffer;
	struct apple_rtkit_shmem crashlog_buffer;
	struct apple_rtkit_shmem oslog_buffer;
	struct apple_rtkit_shmem kdebug_buffer0;
	struct apple_rtkit_shmem kdebug_buffer1;
	struct apple_rtkit_shmem pmp_aux_buffer;
	bool pmp_registry_v2;
	/* J714s: endpoint 7's CoreAnalytics event acknowledged (apple_rtkit_pmp_aux_rx()) */
	bool pmp_ca_event_ack;

	struct apple_rtkit_shmem syslog_buffer;
	char *syslog_msg_buffer;
	size_t syslog_n_entries;
	size_t syslog_msg_size;
	/* Session inherited from the bootloader: INIT geometry never observed. */
	bool syslog_inherited;
	bool crashlog_inherited;
	/* Retained crashlog buffer awaiting the restarted firmware's request. */
	bool crashlog_retained;
	/* The crash log buffer is the firmware's own, mapped here when it crashed. */
	bool crashlog_placed;

	/* A crash reported before the crashlog buffer was mapped: the log is
	 * read once the co-processor has written it. */
	struct delayed_work crashlog_late_work;
	unsigned int crashlog_late_polls;

	struct workqueue_struct *wq;
};

void apple_rtkit_crashlog_dump(struct apple_rtkit *rtk, u8 *bfr, size_t size);
int apple_rtkit_crashlog_locate(const u8 *bfr, size_t size, size_t *log_offset,
				u32 *log_id, unsigned int *depth);

#endif
