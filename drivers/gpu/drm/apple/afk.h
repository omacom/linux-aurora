// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * AFK (Apple Firmware Kit) EPIC (EndPoint Interface Client) support
 */
/* Copyright 2022 Sven Peter <sven@svenpeter.dev> */

#ifndef _DRM_APPLE_DCP_AFK_H
#define _DRM_APPLE_DCP_AFK_H

#include <linux/atomic.h>
#include <linux/bitmap.h>
#include <linux/completion.h>
#include <linux/errno.h>
#include <linux/spinlock.h>
#include <linux/kconfig.h>
#include <linux/math.h>
#include <linux/mutex.h>
#include <linux/types.h>

#include "afk-ticket.h"
#include "dcp.h"

#define AFK_MAX_CHANNEL 16
#define MAX_PENDING_CMDS 16
#define AFKV2_INTERFACES BIT(16)

struct apple_epic_service_ops;
struct apple_dcp_afkep;

void afk_service_retry(struct apple_dcp_afkep *ep);

struct epic_cmd_info {
	u16 tag;
	u8 type;
	size_t reply_length;

	void *rxbuf;
	void *txbuf;
	dma_addr_t rxbuf_dma;
	dma_addr_t txbuf_dma;
	size_t rxlen;
	size_t txlen;
	/* DMA allocation lengths above stay immutable until buffers are freed. */
	size_t reply_len;
	bool reply_len_valid;

	/* Where its TX ring entry ends, as tx_published; 0 before it is published. */
	u64 tx_end;

	u32 retcode;
	bool done;
	bool free_on_ack;
	bool keep_on_abort;
	bool *aborted;
	struct completion *completion;
	/* The ticket following this command, and its number there (afk_ticket_set()) */
	struct afk_ticket *ticket;
	u32 ticket_seq;
	/* Standard service call envelope expected on a late ticketed reply */
	bool service_call;
	bool require_full_reply;
	u16 service_group;
	u32 service_command;
};

struct apple_epic_service {
	const struct apple_epic_service_ops *ops;
	struct apple_dcp_afkep *ep;

	struct epic_cmd_info cmds[MAX_PENDING_CMDS];
	DECLARE_BITMAP(cmd_map, MAX_PENDING_CMDS);
	/* Legacy EPIC sequence; AFKV2 history belongs to the interface. */
	u8 cmd_tag;
	/*
	 * Slot of the command queued last (lock). It names none once that slot
	 * is free, so none of an earlier instance either: reuse needs all free.
	 */
	u8 last_slot;
	spinlock_t lock;
	/* Pins held by owners and synchronous callers; protected by lock. */
	unsigned int users;

	u32 channel;
	bool enabled;
	bool torndown;

	/* Provider-owned prepare/init ticket; AFK core never interprets it. */
	struct { u64 generation, epoch; } admission;
	void *cookie;

	/* Admitted reannouncement waiting for the previous channel to drain. */
	bool pending_open;
	const char *pending_name, *pending_class;
	s64 pending_unit;

	/* Compact EPIC (desktop 26.x): the announced identity and OPEN state. */
	char name[33];
	s64 unit;
	/* DCP poweron generation that announced this compact service. */
	u32 power_gen;
	bool defer_start;
	bool started;

    struct {
	struct dentry *entry;
	u8 *scratch;
    } debugfs;
};

enum epic_subtype;

/* A compact service announcement's name field, with its NUL */
#define AFK_COMPACT_NAME_LEN	32
/* The shortest cut of a long compact service name that still identifies it */
#define AFK_COMPACT_CUT_MIN	20

struct apple_epic_service_ops {
	const char name[32];
	/*
	 * A compact service whose announcement does not fit the 32-byte field:
	 * its full "<name>:<unit>". The firmware cuts the announcement to 31
	 * characters, losing the end of the name and the unit; a cut of this
	 * string, at least AFK_COMPACT_CUT_MIN characters of it, matches.
	 */
	const char *compact_full;
	/* All retained pointers must be pinned before enabling slot reuse. */
	bool reusable;
	/* EOPNOTSUPP from prepare means intentional absence only for this role. */
	bool optional;
	/*
	 * At most one instance of this service (a given name and unit) is ever
	 * live. The firmware re-announces it under a fresh interface on every
	 * DP relink, without closing the old one, so a new announcement always
	 * supersedes the enabled one it matches, even within a power
	 * generation: afk_compact_slot() replaces it in place and reclaims the
	 * slot. Without this a relink across every suspend would consume a new
	 * channel each time until the endpoint runs out (the external DCP's
	 * dcpav-audio/cec/video interfaces on AV_AUDIO_ENDPOINT_DESKTOP).
	 * Services that announce legitimate same-name siblings in one
	 * generation (DPAVCTRL) must leave this clear.
	 */
	bool singleton;
	/* AFKV2: the provider sends this service's OPEN itself, afk_service_open(). */
	bool open_later;
	/* Compact EPIC: do not send compact start (0x12) on announcement. */
	bool defer_start;

	/*
	 * A singleton instance its owner still holds open in the firmware,
	 * which keeps such an instance after announcing its successor until
	 * the owner closes it: the successor leaves it to the owner, which
	 * closes and retires it. Called from the receive path.
	 */
	bool (*held)(struct apple_epic_service *service);
	/*
	 * Optional admission, before OPEN/publication. Must not retain service
	 * on failure; teardown must accept a failed/partial preparation.
	 */
	int (*prepare)(struct apple_epic_service *service, const char *name,
		       const char *class, s64 unit);
	/* Check the original prepare ticket before a deferred OPEN. */
	int (*revalidate)(struct apple_epic_service *service, const char *name,
			  const char *class, s64 unit);
	void (*init)(struct apple_epic_service *service, const char *name,
			      const char *class, s64 unit);
	/* Consumed synchronously before init publishes service readiness. */
	void (*init_props)(struct apple_epic_service *service, s64 unit,
			   const void *props, size_t size);
	int (*call)(struct apple_epic_service *service, u32 idx,
		    const void *data, size_t data_size, void *reply,
		    size_t reply_size);
	int (*call_v2)(struct apple_epic_service *service, u16 group, u32 command,
		       const void *data, size_t size, void *reply, size_t room);
	int (*report)(struct apple_epic_service *service, enum epic_subtype type,
		      const void *data, size_t data_size);
	void (*teardown)(struct apple_epic_service *service);
};

bool afk_compact_cut_of(const struct apple_epic_service_ops *ops, const char *service_name);


static inline int afk_ring_stride(u32 total, u32 bufsz, u32 *stride)
{
	u32 header, block;

	if (bufsz >= total)
		return -EINVAL;
	header = total - bufsz;
	block = header / 3;
	if (header % 3 || block < 0x40 || block % 0x40 ||
	    bufsz < block || bufsz % block)
		return -EINVAL;

	*stride = block;
	return 0;
}

static inline u32 afk_ring_advance(u32 ptr, u32 bytes, u32 bufsz,
				   u32 stride)
{
	u32 next = roundup(ptr + bytes, stride);

	return next == bufsz ? 0 : next;
}

static inline bool afk_ring_tx_has_space(u32 rptr, u32 wptr,
					 size_t total_size, size_t bufsz,
					 u32 stride)
{
	size_t available, needed, tail;

	if (!stride || !bufsz || bufsz > U32_MAX || total_size >= bufsz ||
	    rptr >= bufsz || wptr >= bufsz ||
	    rptr % stride || wptr % stride || bufsz % stride)
		return false;

	available = rptr > wptr ? rptr - wptr : bufsz - wptr + rptr;
	needed = roundup(total_size, (size_t)stride);
	tail = bufsz - wptr;
	if (total_size > tail)
		needed += tail;

	return needed < available;
}
static inline struct apple_epic_service *afk_service_get(struct apple_epic_service *service)
{
	unsigned long flags;
	bool available;

	if (!service)
		return NULL;

	spin_lock_irqsave(&service->lock, flags);
	available = service->enabled && !service->torndown;
	if (available)
		service->users++;
	spin_unlock_irqrestore(&service->lock, flags);

	return available ? service : NULL;
}

static inline void afk_service_put(struct apple_epic_service *service)
{
	unsigned long flags;

	spin_lock_irqsave(&service->lock, flags);
	if (!WARN_ON(!service->users))
		service->users--;
	spin_unlock_irqrestore(&service->lock, flags);
	afk_service_retry(service->ep);
}

/*
 * Take another pin on a service the caller already keeps pinned, e.g. an
 * owner pointer read under the owner's lock. Unlike afk_service_get() this
 * also succeeds after teardown, so a close can still be issued.
 */
static inline struct apple_epic_service *afk_service_pin(struct apple_epic_service *service)
{
	unsigned long flags;

	if (!service)
		return NULL;

	spin_lock_irqsave(&service->lock, flags);
	service->users++;
	spin_unlock_irqrestore(&service->lock, flags);

	return service;
}

static inline void afk_service_disable(struct apple_epic_service *service)
{
	unsigned long flags;

	spin_lock_irqsave(&service->lock, flags);
	service->enabled = false;
	spin_unlock_irqrestore(&service->lock, flags);
}

/* Retire local ownership while keeping timed-out commands discoverable. */
static inline void afk_service_retire(struct apple_epic_service *service)
{
	unsigned long flags;

	spin_lock_irqsave(&service->lock, flags);
	service->enabled = false;
	service->torndown = true;
	spin_unlock_irqrestore(&service->lock, flags);
}

/*
 * Retire @service only if it still serves @channel; a singleton slot reused
 * in place for a later announcement keeps its new channel enabled.
 */
static inline void afk_service_retire_channel(struct apple_epic_service *service,
					      u32 channel)
{
	unsigned long flags;

	spin_lock_irqsave(&service->lock, flags);
	if (service->channel == channel) {
		service->enabled = false;
		service->torndown = true;
	}
	spin_unlock_irqrestore(&service->lock, flags);
}

/*
 * Wake any caller waiting on an unanswered command of @service without
 * releasing its slot or DMA buffers: the firmware may still touch them until
 * a late reply (free_on_ack) or endpoint shutdown. The caller holds
 * service->lock.
 */
static inline void afk_service_abort_waiters_locked(struct apple_epic_service *service)
{
	unsigned int idx;

	for (idx = 0; idx < MAX_PENDING_CMDS; idx++) {
		if (!test_bit(idx, service->cmd_map) || service->cmds[idx].done ||
		    !service->cmds[idx].completion)
			continue;
		if (service->cmds[idx].aborted) {
			*service->cmds[idx].aborted = true;
			service->cmds[idx].aborted = NULL;
		}
		service->cmds[idx].free_on_ack = !service->cmds[idx].keep_on_abort;
		complete(service->cmds[idx].completion);
		service->cmds[idx].completion = NULL;
	}
}

static inline void afk_service_abort_waiters(struct apple_epic_service *service)
{
	unsigned long flags;

	if (!service)
		return;
	spin_lock_irqsave(&service->lock, flags);
	afk_service_abort_waiters_locked(service);
	spin_unlock_irqrestore(&service->lock, flags);
}

/*
 * A singleton service has one live instance per endpoint. The firmware
 * announces it again on a fresh channel when the display is attached again,
 * without closing the previous channel (as for compact services, see
 * afk_compact_slot()). Once the instance announced on @channel has been
 * admitted, it supersedes @service: retire it, so that its slot is
 * reclaimed once its last user lets go. The successor's init takes over
 * the service's state. Call this only after the successor holds its own
 * slot; a rejected successor must leave @service usable.
 */
static inline bool afk_service_supersede(struct apple_epic_service *service,
					 const struct apple_epic_service_ops *ops,
					 u32 channel)
{
	unsigned long flags;
	bool superseded;

	if (!ops->singleton)
		return false;
	spin_lock_irqsave(&service->lock, flags);
	superseded = service->ops == ops && !service->torndown &&
		     service->channel != channel;
	if (superseded) {
		service->enabled = false;
		service->torndown = true;
		afk_service_abort_waiters_locked(service);
	}
	spin_unlock_irqrestore(&service->lock, flags);
	return superseded;
}

/* Whether @service, a live instance of @ops, is still held open by its owner. */
static inline bool afk_service_held(struct apple_epic_service *service,
				    const struct apple_epic_service_ops *ops)
{
	unsigned long flags;
	bool live;

	if (!ops->singleton || !ops->held)
		return false;
	spin_lock_irqsave(&service->lock, flags);
	live = service->ops == ops && service->enabled && !service->torndown;
	spin_unlock_irqrestore(&service->lock, flags);
	return live && ops->held(service);
}

static inline bool afk_service_matches(struct apple_epic_service *service,
				       u32 channel)
{
	unsigned long flags;
	bool found;

	spin_lock_irqsave(&service->lock, flags);
	/* Teardown does not cancel commands or relinquish their DMA. */
	found = service->channel == channel &&
		(service->enabled ||
		 !bitmap_empty(service->cmd_map, MAX_PENDING_CMDS));
	spin_unlock_irqrestore(&service->lock, flags);
	return found;
}

/*
 * True if this slot last served @channel and was retired or discarded on our
 * side: the co-processor may still close that channel afterwards.
 */
static inline bool afk_service_retired(struct apple_epic_service *service,
				       u32 channel)
{
	unsigned long flags;
	bool retired;

	spin_lock_irqsave(&service->lock, flags);
	retired = service->channel == channel && service->torndown;
	spin_unlock_irqrestore(&service->lock, flags);
	return retired;
}

/* The caller holds service->lock. */
static inline bool afk_service_reclaimable(struct apple_epic_service *service)
{
	return !service->ops ||
		(service->ops->reusable && service->torndown &&
		 !service->enabled && !service->users &&
		 bitmap_empty(service->cmd_map, MAX_PENDING_CMDS));
}

static inline bool
afk_service_reinit(struct apple_epic_service *service,
		   struct apple_dcp_afkep *ep,
		   const struct apple_epic_service_ops *ops, u32 channel)
{
	unsigned long flags;
	bool reusable;

	spin_lock_irqsave(&service->lock, flags);
	reusable = afk_service_reclaimable(service);
	if (reusable) {
		service->enabled = !ops->prepare;
		service->torndown = false;
		service->ops = ops;
		service->ep = ep;
		service->channel = channel;
		service->cookie = NULL;
		/* Keep legacy slot history; AFKV2 history belongs to the interface. */
	}
	spin_unlock_irqrestore(&service->lock, flags);
	return reusable;
}

/* Only used before a prepared service has been published to callers. */
static inline void afk_service_discard(struct apple_epic_service *service)
{
	unsigned long flags;

	if (service->ops && service->ops->teardown)
		service->ops->teardown(service);
	spin_lock_irqsave(&service->lock, flags);
	service->enabled = false;
	service->torndown = true;
	service->defer_start = false;
	service->started = false;
	if (!WARN_ON(service->users)) {
		service->cookie = NULL;
		service->ops = NULL;
	}
	spin_unlock_irqrestore(&service->lock, flags);
}

static inline void afk_service_publish(struct apple_epic_service *service)
{
	unsigned long flags;

	spin_lock_irqsave(&service->lock, flags);
	service->enabled = true;
	spin_unlock_irqrestore(&service->lock, flags);
}

struct afk_ringbuffer_header {
	__le32 bufsz;
	u32 unk;
	u32 _pad1[14];
	__le32 rptr;
	u32 _pad2[15];
	__le32 wptr;
	u32 _pad3[15];
};

struct afk_qe {
#define QE_MAGIC 0x20504f49 // ' POI'
	__le32 magic;
	__le32 size;
	__le32 channel;
	__le32 type;
	u8 data[];
};

static inline bool afk_ring_payload_fits(u32 ptr, u32 bytes, size_t bufsz)
{
	return ptr <= bufsz && sizeof(struct afk_qe) <= bufsz - ptr &&
	       bytes <= bufsz - ptr - sizeof(struct afk_qe);
}

/*
 * Check the receive ring pointers before reading an entry. The consumer
 * only advances rptr in whole blocks of @stride bytes and stops when it
 * meets wptr, so the producer has to keep wptr block aligned and inside
 * the ring as well; wptr == bufsz is never written, it wraps to 0.
 */
static inline bool afk_ring_ptrs_valid(u32 rptr, u32 wptr, size_t bufsz,
				       u32 stride)
{
	return stride && bufsz >= sizeof(struct afk_qe) &&
	       rptr <= bufsz - sizeof(struct afk_qe) && wptr < bufsz &&
	       !(rptr % stride) && !(wptr % stride);
}

/*
 * One RECV notification drains at most as many entries as the ring has
 * blocks, so a producer that keeps moving wptr cannot hold the ordered
 * receive worker. Entries written after this pass come with their own
 * RECV notification.
 */
static inline unsigned int afk_ring_drain_budget(size_t bufsz, u32 stride)
{
	return stride ? bufsz / stride : 1;
}

static inline unsigned int afk_ring_drain(bool (*recv)(void *ctx), void *ctx,
					  unsigned int budget)
{
	unsigned int n = 0;

	while (n < budget && recv(ctx))
		n++;
	return n;
}

struct epic_hdr {
	u8 version;
	__le16 seq;
	u8 _pad;
	__le32 unk;
	__le64 timestamp;
} __attribute__((packed));

struct epic_sub_hdr {
	__le32 length;
	u8 version;
	u8 category;
	__le16 type;
	__le64 timestamp;
	__le16 tag;
	__le16 unk;
	__le32 inline_len;
} __attribute__((packed));

/*
 * H17P compresses the EPIC sub-header from 24 bytes to 8 and drops the
 * separate length/timestamp: the announce for the "system" service puts its
 * name at data + 0x18, not data + 0x28.  An announce carries type 0x11 and a
 * standard-service report carries the usual 0xc0.
 */
struct epic_sub_hdr_h17p {
	u8 type;
	u8 category;
	__le16 flags;
	__le32 tag;
} __packed;

#define EPIC_SUBTYPE_ANNOUNCE_H17P 0x11

/*
 * Compact EPIC, as the desktop 26.x firmware (T6041) speaks it on its
 * auxiliary endpoints: an 8-byte transport header, the 8-byte timestamp,
 * an 8-byte sub-header and, for commands and replies, a status/length
 * descriptor.  Ring entries carry channel and type 0.
 */
struct epic_compact_hdr {
	u8 seq;
	u8 flags;
	__le16 intf_id;
	__le32 length;
	__le64 timestamp;
} __packed;

struct epic_compact_sub_hdr {
	u8 type;
	u8 category;
	u8 unk;
	u8 flags;
	__le32 reserved;
} __packed;

struct epic_compact_desc {
	__le32 status;
	__le32 length;
} __packed;

#include "afk-fragment.h"

struct epic_cmd {
	__le32 retcode;
	__le64 rxbuf;
	__le64 txbuf;
	__le32 rxlen;
	__le32 txlen;
	u8 rxcookie;
	u8 txcookie;
} __attribute__((packed));

struct epic_service_call {
	u8 _pad0[2];
	__le16 group;
	__le32 command;
	__le32 data_len;
#define EPIC_SERVICE_CALL_MAGIC 0x69706378
	__le32 magic;
	u8 _pad1[48];
} __attribute__((packed));
static_assert(sizeof(struct epic_service_call) == 64);

enum epic_type {
	EPIC_TYPE_NOTIFY = 0,
	EPIC_TYPE_COMMAND = 3,
	EPIC_TYPE_REPLY = 4,
	EPIC_TYPE_NOTIFY_ACK = 8,
};

enum epic_category {
	EPIC_CAT_REPORT = 0x00,
	EPIC_CAT_NOTIFY = 0x10,
	EPIC_CAT_REPLY = 0x20,
	EPIC_CAT_COMMAND = 0x30,
};

enum epic_subtype {
	EPIC_SUBTYPE_ANNOUNCE = 0x30,
	EPIC_SUBTYPE_TEARDOWN = 0x32,
	EPIC_SUBTYPE_STD_SERVICE = 0xc0,
};

struct afk_ringbuffer {
	bool ready;
	__le32 *rptr;
	__le32 *wptr;
	void *buf;
	size_t bufsz;
	u32 stride;
};


#define AFK_RX_RING_SIZE	128

struct apple_dcp_afkep {
	struct apple_dcp *dcp;

	u32 endpoint;
	/* Set before afk_start; protocol selection is per endpoint. */
	bool wire_v2;
	/* External H17P DPAV only; other endpoints retain owned-DMA commands. */
	bool inline_v2;
	/* Fixed 16-bit interface domain; survives slot and channel reuse. */
	u8 *command_tags;
	struct workqueue_struct *wq;
	struct work_struct service_work;
	struct work_struct rx_work;

	struct completion started;
	struct completion stopped;
	/* The firmware 27 sleep's control exchange. A timeout poisons it until a new boot. */
	struct completion sleep_done;
	u8 sleep_expected;
	bool sleep_waiting;
	bool sleep_poisoned;
	bool sleep_closed;

	void *bfr;
	u16 bfr_tag;
	size_t bfr_size;
	size_t ext26_command_bytes;
	unsigned int ext26_command_count;
	dma_addr_t bfr_dma;

	struct afk_ringbuffer txbfr;
	struct afk_ringbuffer rxbfr;
	/* Private receive entry, owned by the ordered endpoint worker. */
	void *rx_scratch;

	spinlock_t lock;
	/* Serializes TX ring writes and mailbox doorbells outside ep->lock. */
	struct mutex tx_lock;
	u16 qe_seq;
	/* lock: bytes the host has advanced the TX write pointer by, ever. */
	u64 tx_published;
	bool stopping; /* lock: no new receive work after shutdown. */
	bool tx_paused; /* lock: no new host commands while stopping/stopped. */
	bool rx_paused; /* lock: defer incoming RX words while stopping/stopped. */
	bool late_rx; /* lock: RX message arrived while rx_paused. */
	unsigned int tx_active; /* lock: host commands in flight. */
	u64 rx_ring[AFK_RX_RING_SIZE]; /* lock: allocation-free early RX ring. */
	u32 rx_head; /* lock */
	u32 rx_count; /* lock */
	u32 rx_admitted; /* lock: prefix of rx_ring admitted before rx_paused. */
	bool rx_work_queued; /* lock */
	bool rx_failed; /* lock: early RX ring overflowed; never reopen TX. */

	/* Compact EPIC, detected from the first compact message (desktop 26.x). */
	bool compact;
	struct list_head compact_cmds;	/* lock */
	bool compact_shutting_down;	/* lock */
	/*
	 * T8132 dcpext: a command that times out leaves an orphan in
	 * compact_cmds, which takes its late reply, so that the reply never
	 * completes a later identical command. Set once at init.
	 */
	bool compact_keep_orphans;
	unsigned int compact_orphans;	/* lock */
	wait_queue_head_t compact_orphan_wq;
	/* Queued, if set, when a timed-out V2 command's late reply comes. */
	struct work_struct *late_reply_work;
	/* A message went out in part; no further sends (lock). */
	bool compact_tx_desync;
	/* Replies to firmware calls, see afk_compact_reply_worker(). */
	struct workqueue_struct *tx_wq;
	/* Payload bytes of the replies queued there and not yet sent (lock). */
	size_t compact_reply_bytes;
	/* Accepted RX and queued replies, until each worker has returned. */
	atomic_t sleep_jobs;
	struct afk_fragment_state compact_rx;
	void *compact_rx_data;

	const struct apple_epic_service_ops *ops;
	/*
	 * Bound to an announced service no entry of @ops names, which is then
	 * opened like a matched one. NULL leaves such a service unopened.
	 */
	const struct apple_epic_service_ops *unmatched_ops;
	struct apple_epic_service services[AFK_MAX_CHANNEL];
	u32 num_channels;
	/* Woken once a service has opened and its init callback has run. */
	wait_queue_head_t service_wq;

	struct dentry *debugfs_entry;

	bool match_epic_name;
	/* Firmware 27: this endpoint's services end with the firmware's closed report. */
	bool v27_closed_teardown;
	bool j516s_panel_service;
};

/*
 * The locks, lists and wait queues of an endpoint, before anything may use
 * them. afk_init() starts from it, and so does any endpoint built without it.
 */
static inline void afk_ep_init_state(struct apple_dcp_afkep *ep)
{
	u32 i;

	spin_lock_init(&ep->lock);
	mutex_init(&ep->tx_lock);
	INIT_LIST_HEAD(&ep->compact_cmds);
	init_waitqueue_head(&ep->compact_orphan_wq);
	init_waitqueue_head(&ep->service_wq);
	init_completion(&ep->started);
	init_completion(&ep->stopped);
	init_completion(&ep->sleep_done);
	atomic_set(&ep->sleep_jobs, 0);
	for (i = 0; i < AFK_MAX_CHANNEL; i++)
		spin_lock_init(&ep->services[i].lock);
}

struct apple_dcp_afkep *afk_init(struct apple_dcp *dcp, u32 endpoint,
				 const struct apple_epic_service_ops *ops);
bool afk_compact_av_capable(struct apple_dcp *dcp);
int afk_v2_copy_owned(struct apple_epic_service *service, u64 dva,
		      void *buffer, size_t size, bool to_peer);
int afk_start(struct apple_dcp_afkep *ep);
int afk_v27_sleep_control(struct apple_dcp_afkep *ep, bool open);
int afk_v27_sleep_check(struct apple_dcp_afkep *ep);
unsigned int afk_v27_sleep_unanswered(struct apple_dcp_afkep *ep);
int afk_start_service(struct apple_epic_service *service);
int afk_service_open(struct apple_epic_service *service);
void afk_cancel_commands(struct apple_dcp_afkep *ep);
/* A sampled host boundary, never a remote-producer or DMA fence. */
bool afk_host_idle(struct apple_dcp_afkep *ep);

unsigned int afk_compact_orphans_drop(struct apple_dcp_afkep *ep);
bool afk_compact_orphans_pending(struct apple_dcp_afkep *ep);
/* dcp.c: queue a V2 command (@enqueue) as a tunnel connect's admission allows. */
int dcp_dptx_send_gated(struct apple_dcp_afkep *ep, int (*enqueue)(void *arg), void *arg);
void afk_late_replies_wake(struct apple_dcp_afkep *ep);
void afk_shutdown(struct apple_dcp_afkep *ep);
void afk_quiesce(struct apple_dcp_afkep *ep);
int afk_pause_tx(struct apple_dcp_afkep *ep);
int afk_pause_recheck(struct apple_dcp_afkep *ep);
void afk_pause_rx(struct apple_dcp_afkep *ep);
int afk_pause_rx_check(struct apple_dcp_afkep *ep);
int afk_pause_rx_quiescent(struct apple_dcp_afkep *ep);
void afk_discard_rx_ring(struct apple_dcp_afkep *ep);
void afk_compact_rx_reset(struct apple_dcp_afkep *ep);
void afk_resume_rx(struct apple_dcp_afkep *ep, bool replay);
int afk_resume_tx(struct apple_dcp_afkep *ep);
void afk_block_tx(struct apple_dcp_afkep *ep);
void afk_flush_rx(struct apple_dcp_afkep *ep);
int afk_receive_message(struct apple_dcp_afkep *ep, u64 message);
int afk_receive_message_early(struct apple_dcp_afkep *ep, u64 message);
int afk_send_epic(struct apple_dcp_afkep *ep, u32 channel, u16 tag,
		  enum epic_type etype, enum epic_category ecat, u8 stype,
		  const void *payload, size_t payload_len);
int afk_service_report(struct apple_epic_service *service, u8 stype,
		       const void *payload, size_t payload_len);
int afk_send_command(struct apple_epic_service *service, u8 type,
		     const void *payload, size_t payload_len, void *output,
		     size_t output_len, u32 *retcode);
int afk_send_command_timeout(struct apple_epic_service *service, u8 type,
			     const void *payload, size_t payload_len,
			     void *output, size_t output_len, u32 *retcode,
			     unsigned int timeout_ms);
/*
 * As afk_send_command(), and @received is set to the number of bytes of
 * @output the reply filled: an AFKv2 reply may be shorter than @output_len.
 */
int afk_send_command_len(struct apple_epic_service *service, u8 type,
			 const void *payload, size_t payload_len, void *output,
			 size_t output_len, u32 *retcode, size_t *received);
unsigned int afk_service_timeout_ms(struct apple_epic_service *service);
int afk_service_call(struct apple_epic_service *service, u16 group, u32 command,
		     const void *data, size_t data_len, size_t data_pad,
		     void *output, size_t output_len, size_t output_pad);
int afk_service_call_timeout(struct apple_epic_service *service, u16 group,
			     u32 command, const void *data, size_t data_len,
			     size_t data_pad, void *output, size_t output_len,
			     size_t output_pad, unsigned int timeout_ms);
int afk_service_call_len(struct apple_epic_service *service, u16 group,
			 u32 command, const void *data, size_t data_len,
			 size_t data_pad, void *output, size_t output_len,
			 size_t output_pad, size_t *received);
/*
 * As afk_service_call_timeout(), but the length the reply declares is checked
 * against what arrived and against @output_len + @output_pad, and @received
 * is set to the number of bytes of @output that the reply filled.
 */
int afk_service_call_timeout_len(struct apple_epic_service *service, u16 group,
				 u32 command, const void *data, size_t data_len,
				 size_t data_pad, void *output, size_t output_len,
				 size_t output_pad, unsigned int timeout_ms,
				 size_t *received);
bool afk_service_call_ring_unread(struct apple_epic_service *service, u16 group,
				  u32 command, const void *data, size_t data_len);
int afk_service_call_nowait(struct apple_epic_service *service, u16 group,
			    u32 command, const void *data, size_t data_len,
			    size_t data_pad, size_t output_pad);

/* As afk_service_call_timeout_len(), the command followed by @ticket if set. */
int afk_service_call_ticket(struct apple_epic_service *service, u16 group,
			    u32 command, const void *data, size_t data_len,
			    size_t data_pad, void *output, size_t output_len,
			    size_t output_pad, unsigned int timeout_ms,
			    size_t *received, struct afk_ticket *ticket);

/* Strict variants return only firmware-reported bytes; legacy callers unchanged. */
int afk_send_command_with_reply_len(struct apple_epic_service *service, u8 type,
		const void *payload, size_t payload_len, void *output,
		size_t output_len, u32 *retcode, size_t *reply_len);
int afk_service_call_with_reply_len(struct apple_epic_service *service,
		u16 group, u32 command, const void *data, size_t data_len,
		size_t data_pad, void *output, size_t output_len,
		size_t output_pad, size_t *reply_len);
#endif
