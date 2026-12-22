/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * Apple RTKit IPC Library
 * Copyright (C) The Asahi Linux Contributors
 *
 * Apple's SoCs come with various co-processors running their RTKit operating
 * system. This protocol library is used by client drivers to use the
 * features provided by them.
 */
#ifndef _LINUX_APPLE_RTKIT_H_
#define _LINUX_APPLE_RTKIT_H_

#include <linux/bits.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/types.h>
#include <linux/mailbox_client.h>

/*
 * Struct to represent implementation-specific RTKit operations.
 *
 * @buffer:    Shared memory buffer allocated inside normal RAM.
 * @iomem:     Shared memory buffer controlled by the co-processors.
 * @size:      Size of the shared memory buffer.
 * @iova:      Device VA of shared memory buffer.
 * @is_mapped: Shared memory buffer is managed by the co-processor.
 * @needs_dma_sync: The buffer is a streaming DMA mapping of normal RAM made by
 *                  the parent driver's shmem_setup, with @iova as its DMA
 *                  handle. RTKit synchronizes it for the CPU before reading.
 *                  Never set this for coherent allocations or for iomem.
 * @private:   Private data pointer for the parent driver.
 */

struct apple_rtkit_shmem {
	void *buffer;
	void __iomem *iomem;
	size_t size;
	dma_addr_t iova;
	bool is_mapped;
	bool needs_dma_sync;
	void *private;
};

/* A buffer already negotiated by the previous owner of a running session. */
struct apple_rtkit_inherited_buffer {
	u8 endpoint;
	struct apple_rtkit_shmem shmem;
};

/*
 * The co-processor places its shared buffers itself. A buffer request that
 * carries an IOVA is set up with shmem_setup and acknowledged by sending the
 * request back unchanged. The crashlog endpoint is started while the endpoint
 * map is handled, before the map is acknowledged.
 */
#define APPLE_RTKIT_COPROC_PLACES_BUFFERS	BIT(0)

/* This client requires endpoint 7 setup before IOP power can be acknowledged. */
#define APPLE_RTKIT_NEEDS_COREANALYTICS	BIT(1)

/*
 * The co-processor keeps its crash buffer in memory it maps itself (the T8142
 * AOP) and asks for it with that IOVA: take the buffer as the firmware's,
 * without a CPU mapping, and acknowledge the request unchanged.
 */
#define APPLE_RTKIT_FIRMWARE_OWNED_CRASHLOG	BIT(2)

/* Start the crashlog endpoint before acknowledging its endpoint map. */
#define APPLE_RTKIT_EARLY_CRASHLOG		BIT(3)

/*
 * The co-processor places its syslog and oslog buffers itself and offers them with their IOVA
 * (the T6050 AOP2): take each as the firmware's, without a CPU mapping, and answer nothing.
 * Its log messages are still acknowledged, unread.
 */
#define APPLE_RTKIT_FIRMWARE_OWNED_LOGS		BIT(4)

/*
 * The client's recv_message_early callback is safe in true hard-IRQ context
 * under a raw_spinlock_t (no sleeping locks, no allocations, no non-raw
 * spinlocks), allowing a threaded mailbox such as G17 to drain normal
 * application notifications directly in the primary hard-IRQ handler.
 */
#define APPLE_RTKIT_RECV_EARLY_RAW		BIT(5)

/* Host buffer replies carry the low bits of a sign-extended device VA. */
#define APPLE_RTKIT_SIGNED_IOVA			BIT(6)

/*
 * Struct to represent implementation-specific RTKit operations.
 *
 * @flags:         Combination of APPLE_RTKIT_* flags describing the
 *                 co-processor.
 * @crashed:       Called when the co-processor has crashed. Runs in process
 *                 context.
 * @recv_message:  Function called when a message from RTKit is received
 *                 on a non-system endpoint. Called from a worker thread.
 * @recv_message_timed: Like recv_message, carrying the monotonic nanosecond
 *                 timestamp captured before deferring normal mailbox RX.
 *                 Preferred over recv_message when that timestamp is known.
 *                 Sleep-buffered packets lack a saved receive timestamp:
 *                 they use recv_message if provided, otherwise this callback
 *                 receives zero to report that the timestamp is unavailable.
 * @recv_message_early:
 *                 Like recv_message, but called from atomic context. It
 *                 should return true if it handled the message. If it
 *                 returns false, the message will be passed on to the
 *                 worker thread.
 * @shmem_setup:   Setup shared memory buffer. A nonzero input iova requests a
 *                 mapping of firmware-owned memory; validate the ownership
 *                 before mapping it. Otherwise allocate a Linux-owned buffer.
 *                 On failure undo any partial setup. Do not retain the
 *                 descriptor pointer and do not change size: repeated
 *                 requests are matched against it. If not specified
 *                 dma_alloc_coherent is used. Called in process context.
 * @shmem_setup_ep: Endpoint-aware alternative to shmem_setup. Called with the
 *                 requesting system endpoint. Specify only one setup callback.
 * @shmem_destroy: Undo the shared memory buffer setup in shmem_setup. If not
 *                 specified dma_free_coherent is used. Called in process
 *                 context.
 * @syslog_is_debug:
 *                 Optional policy for a decoded, NUL-terminated syslog record.
 *                 Return true to log at debug instead of info. Called in
 *                 process context; strings are borrowed until return. Records
 *                 are acknowledged regardless of the chosen log level.
 * @protocol_version: Optional exact protocol version required by the client.
 *                 Zero retains normal highest-supported-version negotiation.
 */
struct apple_rtkit_ops {
	unsigned int flags;
	void (*crashed)(void *cookie, const void *crashlog, size_t crashlog_size);
	void (*recv_message)(void *cookie, u8 endpoint, u64 message);
	void (*recv_message_timed)(void *cookie, u8 endpoint, u64 message, u64 received_ns);
	bool (*recv_message_early)(void *cookie, u8 endpoint, u64 message);
	int (*shmem_setup)(void *cookie, struct apple_rtkit_shmem *bfr);
	int (*shmem_setup_ep)(void *cookie, u8 endpoint, struct apple_rtkit_shmem *bfr);
	void (*shmem_destroy)(void *cookie, struct apple_rtkit_shmem *bfr);
	bool (*syslog_is_debug)(void *cookie, const char *context, const char *message);
	u16 protocol_version;
};

struct apple_rtkit;

/*
 * Initializes the internal state required to handle RTKit. This
 * should usually be called within _probe.
 *
 * @dev:         Pointer to the device node this coprocessor is associated with
 * @cookie:      opaque cookie passed to all functions defined in rtkit_ops
 * @mbox_name:   mailbox name used to communicate with the co-processor
 * @mbox_idx:    mailbox index to be used if mbox_name is NULL
 * @ops:         pointer to rtkit_ops to be used for this co-processor
 */
struct apple_rtkit *devm_apple_rtkit_init(struct device *dev, void *cookie,
					  const char *mbox_name, int mbox_idx,
					  const struct apple_rtkit_ops *ops);
/*
 * Non-devm version of devm_apple_rtkit_init. Must be freed with
 * apple_rtkit_free.
 *
 * @dev:         Pointer to the device node this coprocessor is associated with
 * @cookie:      opaque cookie passed to all functions defined in rtkit_ops
 * @mbox_name:   mailbox name used to communicate with the co-processor
 * @mbox_idx:    mailbox index to be used if mbox_name is NULL
 * @ops:         pointer to rtkit_ops to be used for this co-processor
 */
struct apple_rtkit *apple_rtkit_init(struct device *dev, void *cookie,
					  const char *mbox_name, int mbox_idx,
					  const struct apple_rtkit_ops *ops);

/* As apple_rtkit_init(), with the mailbox named by @mbox_prop instead of mboxes. */
struct apple_rtkit *apple_rtkit_init_mbox_prop(struct device *dev, void *cookie,
					       const char *mbox_prop,
					       const struct apple_rtkit_ops *ops);

/*
 * Initialize an instance for a co-processor that the bootloader left running
 * and that cannot be reset. No HELLO/EPMAP handshake takes place: the system
 * endpoints are marked available and syslog/OSLog records are acknowledged without
 * being parsed. The caller must verify the device-specific running/ready
 * indicators before using the instance.
 */
struct apple_rtkit *apple_rtkit_init_adopted(struct device *dev, void *cookie,
					     const char *mbox_name, int mbox_idx,
					     const struct apple_rtkit_ops *ops);

/*
 * As above, with the previous owner's system buffers installed before mailbox
 * RX starts. The caller validates and maps their retained storage. Descriptors
 * are copied, but their backing storage must outlive the RTKit instance. No
 * buffer is allocated, renegotiated or freed if initialization fails.
 */
struct apple_rtkit *apple_rtkit_init_adopted_with_buffers(
	struct device *dev, void *cookie, const char *mbox_name, int mbox_idx,
	const struct apple_rtkit_ops *ops,
	const struct apple_rtkit_inherited_buffer *buffers, unsigned int count);

#define APPLE_RTKIT_ADOPTED_EPMAP_WORDS 8

/*
 * Negotiated state from the previous owner of a running session: the
 * protocol version, the endpoint map the firmware advertised (word i holds
 * endpoints 32i..32i+31) and the retained system buffers. The parent driver
 * verifies that the co-processor runs and the backing of each buffer.
 * Application endpoints in the map each need a start from the new owner.
 * Everything is copied before mailbox RX starts.
 */
struct apple_rtkit_adopted_session {
	const struct apple_rtkit_inherited_buffer *buffers;
	unsigned int num_buffers;
	u32 epmap[APPLE_RTKIT_ADOPTED_EPMAP_WORDS];
	u16 protocol_version;
};

struct apple_rtkit *apple_rtkit_init_adopted_with_session(
	struct device *dev, void *cookie, const char *mbox_name, int mbox_idx,
	const struct apple_rtkit_ops *ops,
	const struct apple_rtkit_adopted_session *session);

/*
 * Free an instance of apple_rtkit.
 */
void apple_rtkit_free(struct apple_rtkit *rtk);

/*
 * Detach a co-processor that is still running, or that could not be
 * quiesced, without releasing its shared buffers.
 *
 * Stops mailbox callbacks and drains the private RTKit workqueue before
 * freeing the transport state. Firmware-visible mappings and their allocation
 * contexts are intentionally retained until reboot; shmem_destroy is not
 * called. The caller must also retain any buffers it supplied independently
 * and must not treat this as a successful firmware shutdown or as permission
 * to reprobe. The caller must exclude concurrent users of rtk, as for
 * apple_rtkit_free().
 */
void apple_rtkit_free_retaining_buffers(struct apple_rtkit *rtk);

/*
 * Reinitialize internal structures. Must only be called with the co-processor
 * is held in reset.
 */
int apple_rtkit_reinit(struct apple_rtkit *rtk);

/*
 * As apple_rtkit_reinit(), for a co-processor that was idled, not shut down,
 * and so may keep its state across the reset: the shared buffers stay
 * allocated and, through the client's shmem_setup, admitted. A firmware that
 * asks for a buffer again is given the one it had; one that does not keeps
 * using it, and its syslog is still served. A later apple_rtkit_reinit() or
 * apple_rtkit_free() releases them.
 */
int apple_rtkit_reinit_retaining_buffers(struct apple_rtkit *rtk);

/*
 * Cold restart of a co-processor whose RTKit shared buffers must remain mapped
 * in place (e.g. cold hibernation restore while UAT tables are restored after
 * starting the CPU). Like apple_rtkit_reinit_retaining_buffers(), but also
 * expects the freshly booted firmware to re-request its host-allocated
 * crashlog buffer on the restarted crashlog endpoint once before IOP_PWR_ON.
 */
int apple_rtkit_reinit_cold_retaining_buffers(struct apple_rtkit *rtk);

/*
 * A co-processor idled with its context and buffers kept, whose power was then
 * cut: apple_rtkit_reinit() without freeing anything. Call it with the CPU
 * stopped; then start the CPU, apple_rtkit_wake_defer_ap(),
 * apple_rtkit_restart_started_eps() and apple_rtkit_ap_power_timeout(on).
 */
int apple_rtkit_reinit_retaining_context(struct apple_rtkit *rtk);

/* Stop receiving from an idled co-processor before its power goes, buffers kept. */
void apple_rtkit_detach_retaining_context(struct apple_rtkit *rtk);

/*
 * Set how long each handshake step (power state and endpoint map replies)
 * waits for the co-processor, for one that is known to answer slowly. Call
 * before apple_rtkit_boot() or apple_rtkit_wake(). Zero restores the default
 * of 1000 ms.
 *
 * @rtk:        Internal RTKit state initialized by apple_rtkit_init()
 * @timeout_ms: Timeout in milliseconds
 */
void apple_rtkit_set_handshake_timeout(struct apple_rtkit *rtk,
				       unsigned int timeout_ms);

/*
 * Handle RTKit's boot process. Should be called after the CPU of the
 * co-processor has been started.
 */
int apple_rtkit_boot(struct apple_rtkit *rtk);

/* apple_rtkit_boot(), with no handshake wait running past @deadline (jiffies). */
int apple_rtkit_boot_by(struct apple_rtkit *rtk, unsigned long deadline);

/* apple_rtkit_boot(), calling @before_ap between the IOP's report and the AP going on. */
int apple_rtkit_boot_with(struct apple_rtkit *rtk, void (*before_ap)(void *data), void *data);

/*
 * Mark an instance created with apple_rtkit_init() as running without a
 * handshake, see apple_rtkit_init_adopted().
 */
int apple_rtkit_adopt_running(struct apple_rtkit *rtk);

/*
 * Quiesce the co-processor.
 */
int apple_rtkit_quiesce(struct apple_rtkit *rtk);

/*
 * Wake the co-processor up from hibernation mode.
 */
int apple_rtkit_wake(struct apple_rtkit *rtk);

/*
 * Start a co-processor whose firmware may acknowledge IOP power on by itself
 * once it has reported in: take that acknowledgment if it comes within
 * @self_ack_ms, else ask for IOP power as apple_rtkit_wake() does. Call it
 * after the co-processor's CPU has been started.
 */
int apple_rtkit_boot_or_wake(struct apple_rtkit *rtk, unsigned int self_ack_ms);

/* Wake helpers which require AP readiness before their IOP power acknowledgment. */
int apple_rtkit_wake_early_ap(struct apple_rtkit *rtk);

/*
 * After apple_rtkit_reinit_retaining_context() and the CPU started: INIT,
 * endpoint map and IOP acknowledgment, with no AP message. Then
 * apple_rtkit_restart_started_eps() starts the app endpoints the client had
 * started, and the AP state follows.
 */
int apple_rtkit_wake_defer_ap(struct apple_rtkit *rtk);
int apple_rtkit_restart_started_eps(struct apple_rtkit *rtk);

/*
 * Wake a co-processor stopped after apple_rtkit_idle() with its firmware,
 * endpoints and buffers kept: restore the mailbox, resume RX, call @start to
 * start its CPU, then complete HELLO, the endpoint map (with the started
 * endpoints, no INIT and no new endpoint start) and IOP/AP ON.
 */
int apple_rtkit_wake_retained(struct apple_rtkit *rtk, int (*start)(void *), void *ctx);

/*
 * Shutdown the co-processor
 */
int apple_rtkit_shutdown(struct apple_rtkit *rtk);

/*
 * Put the co-processor into the lowest power state. Note that it usually
 * is not possible to recover from this state without a full SoC reset.
 */

int apple_rtkit_poweroff(struct apple_rtkit *rtk);
int apple_rtkit_mbox_restore(struct apple_rtkit *rtk);

/*
 * After poweroff and a power cycle: start a fresh session, let @start start the
 * CPU, and only then start the mailbox and boot. On failure the CPU @start
 * released may still run: the caller has to stop it.
 */
int apple_rtkit_cold_restart(struct apple_rtkit *rtk, int (*start)(void *), void *ctx);

/*
 * Returned by apple_rtkit_idle() and apple_rtkit_idle_with() when the AP side is idle
 * and the IOP acknowledged a power state other than idle: it is asleep with its memory
 * kept. No other error carries this value.
 */
#define APPLE_RTKIT_IDLE_RETAINED	(-EALREADY)

/*
 * Put the co-processor into idle mode
 */
int apple_rtkit_idle(struct apple_rtkit *rtk);
/* Request IOP power gating on supporting firmware and wait for its acknowledgment. */
int apple_rtkit_pwrgate(struct apple_rtkit *rtk);

/* The mailbox's receive-enable bit (I2A_CONTROL bit 0): off once a slept firmware has answered its idle. */
void apple_rtkit_set_recv_enabled(struct apple_rtkit *rtk, bool enabled);
int apple_rtkit_idle_strict(struct apple_rtkit *rtk);
int apple_rtkit_idle_strict_with(struct apple_rtkit *rtk, int (*after_ap)(void *data), void *data);
int apple_rtkit_warm_restart_strict(struct apple_rtkit *rtk);
int apple_rtkit_warm_restart_stopped(struct apple_rtkit *rtk);

/*
 * Turn the mailbox off for a co-processor that has acknowledged idle, before its
 * run bit and power state go. Only apple_rtkit_warm_restart() follows this.
 */
void apple_rtkit_mailbox_off(struct apple_rtkit *rtk);

/*
 * The same with interrupts off and one CPU up, for a co-processor that doesn't come
 * back from idle without losing power, so that its idle has to follow every refusal.
 * @us is about how long the two acknowledgements took. Only
 * apple_rtkit_warm_restart() follows this, once the sleep has reached the hardware.
 */
int apple_rtkit_sleep_idle_polled(struct apple_rtkit *rtk, void __iomem *cpu_control,
				  unsigned int *us);

/*
 * Only the mailbox's receive bit, for the moment before that co-processor's run bit
 * goes. Safe with interrupts off, and apple_rtkit_warm_restart() sets it again.
 */
void apple_rtkit_mailbox_recv_off(struct apple_rtkit *rtk);
u32 apple_rtkit_mailbox_status(struct apple_rtkit *rtk);

/*
 * Prepare for a firmware being restarted with its buffers kept.
 */
int apple_rtkit_warm_restart(struct apple_rtkit *rtk);

/* ANS owner only: hold buffer geometry across a prepared/committed sleep.
 * prepare/release run in process context; check is read-only, usable noirq.
 * start requires a real power-loss receipt from the caller; it does not
 * establish one. Failed start/finish retains buffers and the hold.
 */
int apple_rtkit_ans_prepare(struct apple_rtkit *rtk);
int apple_rtkit_ans_check(struct apple_rtkit *rtk);
void apple_rtkit_ans_release(struct apple_rtkit *rtk);
int apple_rtkit_ans_start(struct apple_rtkit *rtk, void __iomem *cpu_control);
int apple_rtkit_ans_finish(struct apple_rtkit *rtk);

/*
 * For a firmware whose last endpoint map is answered, on a warm restart, with
 * only the endpoints in @last_mask rather than an echo of all of them.
 */
void apple_rtkit_set_warm_epmap_mask(struct apple_rtkit *rtk, u32 last_mask);

/*
 * Tell a co-processor that keeps running across a system sleep about the AP's
 * power state, without changing its own: idle before the sleep and on after.
 */
int apple_rtkit_ap_power(struct apple_rtkit *rtk, bool on);

/* The same, for a noirq phase: device interrupts are off, so it polls. */
int apple_rtkit_ap_power_noirq(struct apple_rtkit *rtk, bool on);

/* The AP power state alone, waiting @ms (0: the handshake timeout) for its acknowledgment. */
int apple_rtkit_ap_power_timeout(struct apple_rtkit *rtk, bool on, unsigned int ms);

/* The IOP power state IDLE alone, after the AP's, for a co-processor stopped with its context. */
int apple_rtkit_iop_idle(struct apple_rtkit *rtk);

/* The M5 Pro's AP-only saved-context lane. begin/end run in process context,
 * with the consumer device locked throughout. Exclude every other RTKit user.
 * begin synchronizes RX and refuses while accepted jobs are still active;
 * it never flushes shutdown-capable notifiers under the consumer device lock. end queues lossless deferred dispatch before
 * restoring RX; the caller must first release those locks. poll/send/AP power
 * allocate nothing, never sleep, and need no worker. A timeout does not cancel
 * an AP post: its matching ACK must arrive before an opposite request can post.
 * Errors are retained; this API does not attest resumed-device recovery.
 */
int apple_rtkit_m5_saved_begin(struct apple_rtkit *rtk, u8 endpoint,
				u64 (*stamp)(void));
void apple_rtkit_m5_saved_end(struct apple_rtkit *rtk);
bool apple_rtkit_m5_saved_notification_pending(struct apple_rtkit *rtk);
bool apple_rtkit_m5_saved_unresolved(struct apple_rtkit *rtk);
int apple_rtkit_m5_saved_poll(struct apple_rtkit *rtk);
/* On any error, this send has NOT posted the packet. */
int apple_rtkit_m5_saved_send(struct apple_rtkit *rtk, u64 message);
int apple_rtkit_m5_saved_ap_power(struct apple_rtkit *rtk, bool on,
				u64 *sent, u64 *ack);

/*
 * The idle notice with interrupts off and one CPU up, where nothing can sleep and the
 * receive work doesn't run: the mailbox is polled a bounded number of times, with no
 * clock read, and the acknowledgment is taken in the poll. A message on one of the
 * client's own endpoints still goes to recv_message_early; one it leaves waits for the
 * receive work. @us is about how long the acknowledgment took. The wake's notice is
 * apple_rtkit_ap_power() or apple_rtkit_ap_power_noirq(), as after any other.
 */
int apple_rtkit_ap_idle_polled(struct apple_rtkit *rtk, unsigned int *us);

/*
 * Stop a co-processor for a system sleep that may remove its power: idle, wait
 * for the status that shows it has finished, then clear the run bit. On an error
 * the run bit is still set and the firmware still runs.
 *
 * @cpu_control: the ASC's CPU control register.
 */
int apple_rtkit_sleep_stop(struct apple_rtkit *rtk, void __iomem *cpu_control);

/*
 * Bring back a co-processor taken down for a system sleep with
 * apple_rtkit_sleep_stop() or apple_rtkit_idle(), from a process context with its
 * mailbox's supplier resumed.
 *
 * Where the sleep reached the hardware (pm_resume_via_firmware()) the firmware
 * restarts and keeps its buffers and endpoints: this restarts the receive path, sets
 * the run bit, echoes the endpoint map and takes the IOP state it reports unasked,
 * then sets the AP state. Where it didn't, one that idled gets -EAGAIN: an idled
 * firmware doesn't wake with its power kept, so it stays down, and comes back the
 * same way after the next sleep that does reach the hardware. One whose idle
 * failed still runs, and gets 0 once its AP state is on again.
 *
 * @cpu_control: the ASC's CPU control register.
 */
int apple_rtkit_sleep_return(struct apple_rtkit *rtk, void __iomem *cpu_control);
/*
 * Same as apple_rtkit_sleep_return() for a coprocessor whose RX was held
 * across the sleep (via apple_rtkit_hold_rx()): arms warm restart and I2A
 * receive without writing CPU_CONTROL_RUN, then completes the handshake.
 */
int apple_rtkit_sleep_return_held(struct apple_rtkit *rtk);

/*
 * As apple_rtkit_sleep_return(), for a firmware that boots from scratch: the whole handshake,
 * then the endpoints that were started. The caller checks pm_resume_via_firmware().
 */
int apple_rtkit_sleep_return_with_init(struct apple_rtkit *rtk, void __iomem *cpu_control);

/*
 * A start as after a real sleep, for a co-processor its driver power-cycled without one:
 * the warm restart, the run bit set, then RTKit's handshake.
 */
int apple_rtkit_power_cycled_return(struct apple_rtkit *rtk, void __iomem *cpu_control);

/*
 * The first half of apple_rtkit_power_cycled_return(): the warm restart and the run bit,
 * with no wait. apple_rtkit_boot() then waits for the firmware to report on.
 */
int apple_rtkit_power_cycled_return_start(struct apple_rtkit *rtk, void __iomem *cpu_control);

/*
 * The first half of apple_rtkit_sleep_return() after a real sleep: the restart and the run
 * bit, with no wait. apple_rtkit_boot() then waits for the firmware to report on, so other
 * firmware can be started in between. -EOPNOTSUPP after a sleep that kept the power.
 */
int apple_rtkit_sleep_return_start(struct apple_rtkit *rtk, void __iomem *cpu_control);

/*
 * Echo each OSLOG channel-0 counter the firmware sends, as macOS does, or drop them. On by
 * default (off on a node with apple,sync-syslog-ack): a firmware with one outstanding
 * takes no AP power notice.
 */
void apple_rtkit_set_oslog_echo(struct apple_rtkit *rtk, bool echo);

/*
 * Checks if RTKit is running and ready to handle messages.
 */
bool apple_rtkit_is_running(struct apple_rtkit *rtk);

/*
 * Checks if RTKit has crashed.
 */
bool apple_rtkit_is_crashed(struct apple_rtkit *rtk);

/*
 * Starts an endpoint. Must be called after boot but before any messages can be
 * sent or received from that endpoint.
 */
int apple_rtkit_start_ep(struct apple_rtkit *rtk, u8 endpoint);

/*
 * Interrupts off, one CPU: between begin and end, send @msg on @ep and poll for an answer on it
 * with (word & @mask) == @want; and the AP's IDLE alone, its CPU left running.
 * Echoes the co-processor is owed while its receive FIFO is full are queued and sent,
 * oldest first, from the wait, which only succeeds once none is owed; one that is
 * lost fails it with -ENOSPC or the send's error.
 */
void apple_rtkit_polled_begin(struct apple_rtkit *rtk);
void apple_rtkit_polled_end(struct apple_rtkit *rtk);
/* Between begin and end, drain pending echoes and send a message without waiting for a reply. */
int apple_rtkit_polled_send(struct apple_rtkit *rtk, u8 ep, u64 msg);
int apple_rtkit_polled_exchange(struct apple_rtkit *rtk, u8 ep, u64 msg, u64 mask, u64 want);
int apple_rtkit_polled_ap_idle(struct apple_rtkit *rtk, unsigned int *us);
/* Then the IOP's IDLE, acknowledged: adds the time it took to *@us, which it does not zero */
int apple_rtkit_polled_iop_idle(struct apple_rtkit *rtk, unsigned int *us);

/*
 * Send a message to the given endpoint.
 *
 * @rtk:            RTKit reference
 * @ep:             target endpoint
 * @message:        message to be sent
 * @completeion:    will be completed once the message has been submitted
 *                  to the hardware FIFO. Can be NULL.
 * @atomic:         if set to true this function can be called from atomic
 *                  context.
 */
int apple_rtkit_send_message(struct apple_rtkit *rtk, u8 ep, u64 message,
			     struct completion *completion, bool atomic);

/*
 * Process incoming messages in atomic context.
 * This only guarantees that messages arrive as far as the recv_message_early
 * callback; drivers expecting to handle incoming messages synchronously
 * by calling this function must do it that way.
 * Will return 1 if some data was processed, 0 if none was, or a
 * negative error code on failure.
 *
 * @rtk:            RTKit reference
 */
int apple_rtkit_poll(struct apple_rtkit *rtk);

/*
 * A port that only answers the co-processor, polled, with no interrupts. Map answers
 * its HELLO and endpoint map, and on brings the AP side of the port up. Handshake is
 * both. Idle takes the AP side down. Restart prepares for a co-processor that was
 * stopped.
 */
int apple_rtkit_port_map(struct apple_rtkit *rtk, unsigned int timeout_ms);
int apple_rtkit_port_on(struct apple_rtkit *rtk, unsigned int timeout_ms);
int apple_rtkit_port_handshake(struct apple_rtkit *rtk, unsigned int timeout_ms);
int apple_rtkit_port_idle(struct apple_rtkit *rtk, unsigned int timeout_ms);
int apple_rtkit_port_restart(struct apple_rtkit *rtk);

/* apple_rtkit_idle(), calling @after_ap between the AP's idle and the IOP's. */
int apple_rtkit_idle_with(struct apple_rtkit *rtk, void (*after_ap)(void *data), void *data);

/*
 * Stop taking interrupts for messages from the co-processor, which then
 * stay queued in the mailbox until apple_rtkit_resume_rx().
 */
void apple_rtkit_hold_rx(struct apple_rtkit *rtk);
void apple_rtkit_resume_rx(struct apple_rtkit *rtk);

/*
 * Set the minimum utilization (0..1024, or -1 for the scheduler's default) of
 * the coprocessor's receive thread; see apple_mbox_set_rx_util_min().
 */
int apple_rtkit_set_rx_util_min(struct apple_rtkit *rtk, int util_min);

/*
 * Wait until the messages already received have been handled, including the
 * recv_message, crashed and shmem_setup callbacks the worker thread ran for
 * them. Must not be called from one of those callbacks.
 *
 * @rtk:            RTKit reference
 */
void apple_rtkit_flush_rx(struct apple_rtkit *rtk);

/*
 * Return the Linux IRQ number of the mailbox receive interrupt backing this
 * RTKit instance, or 0 if unavailable.
 */
unsigned int apple_rtkit_rx_irq(struct apple_rtkit *rtk);

/*
 * Checks if an endpoint with a given index exists
 *
 * @rtk:            RTKit reference
 * @ep:             endpoint to check for
 */
bool apple_rtkit_has_endpoint(struct apple_rtkit *rtk, u8 ep);
/* Session inventory only, not an endpoint close or firmware-idle proof. */
bool apple_rtkit_endpoint_started(struct apple_rtkit *rtk, u8 ep);
/* The accepted-work counter, from publication through callback completion.
 * Snapshot only until the owner synchronizes RX; never an IDLE ACK substitute.
 */
bool apple_rtkit_v27_rx_drained(struct apple_rtkit *rtk);

/* The SMC's sleep constructor; tracking starts before RX admission. */
struct apple_rtkit *devm_apple_rtkit_init_m5_saved(struct device *dev, void *cookie,
						 const char *mbox_name, int mbox_idx,
						 const struct apple_rtkit_ops *ops);

/*
 * Registers an application endpoint the client started itself on a
 * co-processor whose endpoint map the bootloader consumed, so that its
 * messages are not reported as undiscovered
 *
 * @rtk:            RTKit reference
 * @ep:             endpoint to register
 */
void apple_rtkit_adopt_ep(struct apple_rtkit *rtk, u8 ep);

/*
 * A shared buffer of a running session, as the co-processor addresses it.
 * @kind is one of APPLE_RTKIT_BUF_*.
 */
#define APPLE_RTKIT_BUF_IOREPORT	0
#define APPLE_RTKIT_BUF_COREANALYTICS	1
#define APPLE_RTKIT_BUF_CRASHLOG	2
#define APPLE_RTKIT_BUF_OSLOG		3
#define APPLE_RTKIT_BUF_KDEBUG0		4
#define APPLE_RTKIT_BUF_KDEBUG1		5
#define APPLE_RTKIT_BUF_PMP_AUX		6
#define APPLE_RTKIT_BUF_SYSLOG		7
#define APPLE_RTKIT_BUF_COUNT		8

struct apple_rtkit_buffer_desc {
	u32 kind;
	u32 is_mapped;
	u64 iova;
	u64 size;
};

/*
 * Describe the shared buffers the co-processor currently holds, in a fixed
 * order. Returns the number of entries written, or -ENOSPC if @max is too
 * small.
 */
int apple_rtkit_describe_buffers(struct apple_rtkit *rtk,
				 struct apple_rtkit_buffer_desc *desc,
				 unsigned int max);

/*
 * Take over, in place, a firmware instance that another kernel started and
 * left running with its shared buffers at the IOVAs this session already
 * holds (the caller must have checked that with apple_rtkit_describe_buffers()
 * against the other kernel's description). Only host-side transient state is
 * reset; no message is sent to the co-processor.
 */
int apple_rtkit_readopt(struct apple_rtkit *rtk);

/*
 * Resume from disk. The kernel that loads a hibernation image (the boot
 * kernel) can leave a few bytes for the kernel restored from that image in
 * memory that the image does not overwrite. Only available with RTKit
 * built in; elsewhere put() fails and take() finds nothing.
 *
 * apple_rtkit_hib_restoring(): true in the boot kernel between
 * PM_RESTORE_PREPARE and the jump into the image (or PM_POST_RESTORE),
 * i.e. while its devices are quiesced for the image, not frozen for one.
 */
#define APPLE_RTKIT_HIB_HANDOFF_MAX	256

bool apple_rtkit_hib_restoring(void);
int apple_rtkit_hib_handoff_put(const char *tag, const void *data, size_t len);
int apple_rtkit_hib_handoff_take(const char *tag, void *data, size_t len);
void apple_rtkit_hib_handoff_drop(const char *tag);

/*
 * Return the size in bytes of the mapped IOReport shared buffer, or 0 if
 * none has been allocated for this session.
 */
size_t apple_rtkit_ioreport_size(struct apple_rtkit *rtk);

/*
 * Trigger an on-demand IOReport sample refresh on APPLE_RTKIT_EP_IOREPORT
 * and copy the shared buffer into @dst. Returns 0 on success with the byte
 * count stored in @out_size, -ETIMEDOUT if firmware does not reply in time,
 * or -EBUSY while an earlier timed-out request has not yet drained.
 */
int apple_rtkit_ioreport_snapshot(struct apple_rtkit *rtk, void *dst,
				  size_t max_size, size_t *out_size);

#endif /* _LINUX_APPLE_RTKIT_H_ */
