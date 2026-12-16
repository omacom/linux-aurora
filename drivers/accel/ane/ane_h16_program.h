/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef __ANE_H16_PROGRAM_H__
#define __ANE_H16_PROGRAM_H__

#include <linux/bitmap.h>
#include <linux/refcount.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include <linux/spinlock.h>

#include "ane_fw_transport.h"
#include "ane_h16_load.h"
#include "ane_h16_pending.h"
#include "ane_stats.h"

/*
 * Program lifecycle for one H16 firmware session: LOAD_PROGRAM, CREATE_PROCESS,
 * the 0x002d/EXECUTE/0x002d sequence and TERMINATE/UNLOAD. Wire facts are from
 * the H16 cold-boot facts (rounds 1 and 5, program load and lifecycle) and the
 * SPEC-r4 EXECUTE layout. Nothing here maps memory or touches hardware; the
 * backend supplies private mappings through ane_h16_session_ops.
 */

#define ANE_H16_LOAD_SIZE 0x1c0
#define ANE_H16_LOAD_SLOTS 9
#define ANE_H16_LOAD_SLOT_OFFSET 0x08
#define ANE_H16_LOAD_SLOT_SIZE 0x30
#define ANE_H16_LOAD_ID_OFFSET 0x1b8
#define ANE_H16_LOAD_ID_REQUEST 0xffffffffU
#define ANE_H16_CREATE_SIZE 0x258
#define ANE_H16_TERMINATE_SIZE 0x10
#define ANE_H16_UNLOAD_SIZE 0xc
#define ANE_H16_GATE_SIZE 0xc
#define ANE_H16_MCACHE_SIZE 0xc
#define ANE_H16_ENDPOINT_SIZE 0x30
#define ANE_H16_AFPP_SIZE 0x38
#define ANE_H16_DSID_SET_SIZE 0x20

/*
 * A peer coprocessor's message endpoint (IPC_ENDPOINT_SET2): the ring the
 * engine writes and the peer reads (tx), the ring the peer writes (rx), both
 * as engine DVAs, and the peer's doorbell with the value that rings it.
 */
struct ane_h16_endpoint {
	u32 index;
	u64 tx_dva;
	u32 tx_size;
	u64 rx_dva;
	u32 rx_size;
	u64 doorbell;
	u32 doorbell_value;
	/*
	 * The peer's networks (AFPP): the firmware asserts on SET2 unless
	 * they are loaded first. Zero size for none.
	 */
	u64 afpp_dva;
	u64 afpp_size;
	/*
	 * The mcache DSID the firmware spills the networks' intermediates to
	 * (it asserts on the first frame without one); 0 for none.
	 */
	u32 spill_dsid;
	/*
	 * MCACHE_SIZE_GET and MCACHE_DSID_SET were already sent at firmware
	 * startup (before any user process was created): skip them at attach.
	 */
	bool mcache_ready;
};
#define ANE_H16_REPORT_MAX 0x100
/*
 * One program's LOAD and CREATE, which stay in the command arena while the
 * program lives, in a record of their own. 160 records take 170 KiB of the
 * 256 KiB arena and leave the rest to EXECUTE batches and teardown.
 */
#define ANE_H16_RECORD_SIZE (ALIGN(ANE_H16_LOAD_SIZE, ANE_FW_SLOT_SIZE) + \
			     ALIGN(ANE_H16_CREATE_SIZE, ANE_FW_SLOT_SIZE))
#define ANE_H16_RECORDS 160
/* First value of the firmware mcache DSID pool (custom-BAR facts, 4). */
#define ANE_H16_MCACHE_DSID 36

/*
 * Host-built generic section: header, then one entry per surface in HWX
 * segment order, then one entry for the __DATA scratch when the program has
 * one.
 */
#define ANE_H16_GENERIC_MAGIC		1
#define ANE_H16_GENERIC_VERSION		0x10
#define ANE_H16_GENERIC_COUNT		0x204
#define ANE_H16_GENERIC_HEADER		0x208
#define ANE_H16_GENERIC_ENTRY		0x30
#define ANE_H16_GENERIC_ID_MAX		0x3c
/* The u32 at +0x28 of every entry, as every host builder writes it. */
#define ANE_H16_GENERIC_ENTRY_TAIL	0xffff

/* Host-built operation section: a count, then fixed-size BAR records. */
#define ANE_H16_OPERATION_RECORD	0x40c
#define ANE_H16_OPERATION_RECORDS_MAX	64
#define ANE_H16_OPERATION_REFS_MAX	64

/* Host-built sections. Userspace packs their bytes; the kernel places them. */
enum ane_h16_aux {
	ANE_H16_AUX_GENERIC,
	ANE_H16_AUX_OPERATION,
	ANE_H16_AUX_PROCEDURE,
	ANE_H16_AUX_TEXT_PROPERTIES,
	ANE_H16_AUX_COUNT,
};

#define ANE_H16_AUX_MIN 0x28
#define ANE_H16_AUX_MAX SZ_64K

/* The one form of the procedure and text-properties sections. */
#define ANE_H16_PROCEDURE_SIZE 0x38
#define ANE_H16_PROPERTIES_SIZE 0x28

/* Source of one LOAD slot. */
enum ane_h16_slot_source {
	ANE_H16_SLOT_EMPTY,
	ANE_H16_SLOT_AUX_GENERIC,
	ANE_H16_SLOT_KERNEL,
	ANE_H16_SLOT_TEXT,
	ANE_H16_SLOT_AUX_OPERATION,
	ANE_H16_SLOT_AUX_PROCEDURE,
	ANE_H16_SLOT_AUX_TEXT_PROPERTIES,
};

struct ane_h16_slot_rule {
	enum ane_h16_slot_source source;
	u32 resource;
	u32 class;
};

/* Resource indices of the six populated slots (facts 9.2, r5 7.1). The
 * kernel slot index is also the operation tag of a kernel-table program.
 */
#define ANE_H16_RESOURCE_GENERIC 1002
#define ANE_H16_RESOURCE_OPERATION 1003
#define ANE_H16_RESOURCE_PROCEDURE 1004
#define ANE_H16_RESOURCE_TEXT_PROPERTIES 1005
#define ANE_H16_RESOURCE_TEXT 1006
#define ANE_H16_RESOURCE_KERNEL 1007

const struct ane_h16_slot_rule *ane_h16_slot_rule(unsigned int slot);

struct ane_h16_load_slot {
	u32 resource;
	u32 class;
	u64 dva;
	u64 size;
	bool present;
};

/* Firmware-visible placement of every LOAD input, all kernel-owned. */
struct ane_h16_load_layout {
	struct ane_h16_load_mapping regions[ANE_H16_REGIONS];
	u32 region_count;
	u64 aux_dva[ANE_H16_AUX_COUNT];
	u64 aux_size[ANE_H16_AUX_COUNT];
};

/* Round 5, section 7: resource usage type to EXECUTE descriptor class. */
static inline u32 ane_h16_usage_class(u32 usage)
{
	static const u8 classes[] = {
		[1] = 0, [2] = 1, [3] = 0, [4] = 1, [5] = 6, [6] = 8, [7] = 2,
		[8] = 8, [9] = 8, [10] = 4, [11] = 8, [12] = 0, [13] = 0,
	};

	if (usage < 1 || usage >= ARRAY_SIZE(classes))
		return 8;
	return classes[usage];
}

int ane_h16_load_slots(const struct ane_h16_hwx *hwx,
		       const struct ane_h16_load_plan *plan,
		       const struct ane_h16_load_layout *layout,
		       struct ane_h16_load_slot slots[ANE_H16_LOAD_SLOTS]);
int ane_h16_load_encode(void *command, size_t length,
			const struct ane_h16_load_slot slots[ANE_H16_LOAD_SLOTS]);
int ane_h16_load_reply(const void *reply, size_t length, const void *request,
		       u32 *program);
int ane_h16_create_encode(void *command, size_t length, u32 program);
int ane_h16_create_reply(const void *reply, size_t length, u32 program, u32 *process);
int ane_h16_terminate_encode(void *command, size_t length, u32 program, u32 process);
int ane_h16_unload_encode(void *command, size_t length, u32 program);
int ane_h16_id_reply(const void *reply, size_t length, const void *request);
int ane_h16_gate_encode(void *command, size_t length, u32 value);
int ane_h16_mcache_encode(void *command, size_t length);
int ane_h16_afpp_encode(void *command, size_t length, bool load, u64 dva, u64 size);
int ane_h16_dsid_set_encode(void *command, size_t length, u32 prefetch, u32 spill);
int ane_h16_endpoint_encode(void *command, size_t length, bool set,
			    const struct ane_h16_endpoint *e);

int ane_h16_process_bindings(const struct ane_h16_hwx *hwx, const void *generic,
			     size_t generic_size,
			     struct ane_h16_process_binding *bindings,
			     unsigned int *count,
			     struct ane_h16_process_binding *scratch);
int ane_h16_operation_validate(const struct ane_h16_hwx_snapshot *snapshot,
			       const struct ane_h16_hwx *hwx, const void *operation,
			       size_t operation_size,
			       const struct ane_h16_process_binding *bindings,
			       unsigned int count,
			       const struct ane_h16_process_binding *scratch);
void ane_h16_fixed_sections(const struct ane_h16_hwx *hwx,
			    u8 procedure[ANE_H16_PROCEDURE_SIZE],
			    u8 properties[ANE_H16_PROPERTIES_SIZE]);
int ane_h16_fixed_sections_validate(const struct ane_h16_hwx *hwx,
				    const void *const aux[ANE_H16_AUX_COUNT],
				    const size_t aux_size[ANE_H16_AUX_COUNT]);
int ane_h16_custom_bars(const struct ane_h16_hwx_snapshot *snapshot,
			const struct ane_h16_hwx *hwx, u32 dsid,
			struct ane_h16_custom_bar *bars, unsigned int *count);

/*
 * Private, pinned mappings in the firmware domain. Without unmap they are
 * never released before reset.
 */
struct ane_h16_session_ops {
	int (*map)(void *ctx, size_t size, bool device_write,
		   struct ane_fw_surface *surface);
	/*
	 * Optional. Give back a surface map() returned: unmap it from the
	 * engine, free its memory and its DVA range. The session calls it
	 * only for memory the firmware no longer uses (UNLOAD acknowledged,
	 * the program lost to a new firmware, or never seen by the firmware),
	 * only while the engine is up (not asleep, not parked), and with the
	 * session lock held.
	 */
	void (*unmap)(void *ctx, const struct ane_fw_surface *surface);
	void (*log)(void *ctx, const char *item, u64 a, u64 b);
	/*
	 * Optional. For a surface with a handle: before the engine uses it
	 * (for_device) write back CPU writes; after the engine wrote it
	 * (!for_device) drop stale lines before the CPU reads. Without it,
	 * or for a surface without a handle, memory is coherent.
	 */
	void (*sync)(void *ctx, const struct ane_fw_surface *surface, bool for_device);
	/*
	 * Optional. Called with true before the first EXECUTE touches firmware
	 * and false after the last one ends, successful or not. A backend can
	 * hold a performance vote while any request is in flight.
	 */
	void (*busy)(void *ctx, bool busy);
	/*
	 * Optional. The engine is parked (off, no firmware) until a request needs
	 * it: bring it up, or return an error if it can't come up now. When
	 * @held is non-NULL and the backend wakes the engine under a runtime-PM
	 * reference, it keeps that reference through admission and sets *@held
	 * true; the caller drops it with wake_put() once admitted or when
	 * giving up.
	 */
	int (*wake)(void *ctx, bool *held);
	/*
	 * Optional. Release the runtime-PM reference that wake() handed over
	 * via *@held.
	 */
	void (*wake_put)(void *ctx);
	/*
	 * Optional. Called once when the session quarantines (a request hung
	 * or the firmware answered something it cannot have meant), possibly
	 * with the session lock held: the backend may cycle the engine off and
	 * boot it again (ane_h16_session_restart(), then
	 * ane_h16_session_recovered()). It must not take the session lock.
	 */
	void (*hung)(void *ctx, int error);
};

/*
 * A program surface mapped into a process (ane_h16_session_export()). The
 * pages stay with the mapping: when the program is torn down, the surface
 * goes back to the session's spares only after the last mapping is gone,
 * so a later program, maybe of another process, never shares them.
 */
struct ane_h16_export {
	refcount_t ref;
	struct ane_h16_session *session;
	struct ane_fw_surface surface;
	bool write;
	/* The program gave the surface back; the last put returns it to the spares. */
	bool released;
	struct list_head node;
};

#define ANE_H16_MAX_BANKS 8

struct ane_h16_bank {
	struct ane_fw_surface surfaces[ANE_H16_SURFACES_MAX];
	struct ane_h16_resource resources[ANE_H16_SURFACES_MAX];
	struct ane_h16_export *exports[ANE_H16_SURFACES_MAX];
	struct ane_h16_execute_buffer exec_buffers[ANE_H16_SURFACES_MAX + 1];
};

struct ane_h16_program {
	struct ane_h16_hwx_snapshot snapshot;
	/* Parsed again from the authenticated bytes, never the cached info. */
	struct ane_h16_hwx hwx;
	struct ane_h16_load_plan plan;
	struct ane_fw_surface regions[ANE_H16_REGIONS];
	struct ane_fw_surface aux[ANE_H16_AUX_COUNT];
	struct ane_h16_load_slot slots[ANE_H16_LOAD_SLOTS];
	struct ane_h16_resource resources[ANE_H16_SURFACES_MAX];
	struct ane_fw_surface *surfaces[ANE_H16_SURFACES_MAX];
	/* Mapped surfaces, by region; the program holds one reference each. */
	struct ane_h16_export *exports[ANE_H16_REGIONS];
	/* Region index in plan.regions[] for each surface 0..resource_count-1. */
	u8 surface_region[ANE_H16_SURFACES_MAX];
	/* Extra surface banks (1..bank_count-1); bank 0 lives in regions/resources. */
	struct ane_h16_bank *extra_banks;
	unsigned int bank_count;
	struct ane_h16_custom_bar bars[ANE_H16_MAX_CUSTOM_BARS];
	unsigned int bar_count;
	unsigned int resource_count;
	/* Per-surface buffer size from the generic section, sent in EXECUTE. */
	u64 declared[ANE_H16_SURFACES_MAX];
	/*
	 * The __DATA scratch: a kernel-owned EXECUTE input that carries the
	 * DRAM edges between tasks. Userspace never sees or fills it.
	 */
	struct ane_h16_execute_buffer scratch;
	bool has_scratch;
	/*
	 * The EXECUTE buffer list, built once at LOAD before the program is
	 * published: every surface in HWX order, then the scratch. Requests
	 * send it as it is; only the key, UUID and queued flag vary.
	 */
	struct ane_h16_execute_buffer exec_buffers[ANE_H16_SURFACES_MAX + 1];
	unsigned int exec_count;
	struct ane_h16_session *session;
	/* Session-local identity; firmware program IDs are reused after UNLOAD. */
	u64 generation;
	struct ane_h16_request_key key;
	/* Owns the shared surfaces from copy-in through copy-out. */
	bool executing;
	unsigned int executing_banks;
	bool created;
	bool closed;
	/* Torn down cleanly: its memory went back to the session's spares. */
	bool released;
	/* Closed while the engine slept: torn down when the session reopens. */
	struct list_head deferred;
	/* Firmware boot the program was loaded in; an older one means lost. */
	u64 epoch;
	/* Its LOAD and CREATE record in the session's arena range, or -1. */
	int record;
	/* In the session's list of programs to replay after a cold boot. */
	struct list_head node;
};

static inline unsigned int ane_h16_program_banks(const struct ane_h16_program *p)
{
	return p->bank_count ? p->bank_count : 1;
}

static inline struct ane_fw_surface *
ane_h16_program_surface(struct ane_h16_program *p, unsigned int bank,
			unsigned int index)
{
	if (index >= p->resource_count || bank >= ane_h16_program_banks(p))
		return NULL;
	if (!bank)
		return p->surfaces[index];
	if (!p->extra_banks)
		return NULL;
	return &p->extra_banks[bank - 1].surfaces[index];
}

static inline struct ane_h16_resource *
ane_h16_program_resources(struct ane_h16_program *p, unsigned int bank)
{
	if (bank >= ane_h16_program_banks(p))
		return NULL;
	if (!bank)
		return p->resources;
	if (!p->extra_banks)
		return NULL;
	return p->extra_banks[bank - 1].resources;
}

static inline const struct ane_h16_execute_buffer *
ane_h16_program_exec_buffers(const struct ane_h16_program *p, unsigned int bank)
{
	if (bank >= ane_h16_program_banks(p))
		return NULL;
	if (!bank)
		return p->exec_buffers;
	if (!p->extra_banks)
		return NULL;
	return p->extra_banks[bank - 1].exec_buffers;
}

/* The quiet time that ends serving the SHAREDMALLOC ring after UNLOAD. */
#define ANE_H16_SETTLE_QUIET_NS (10ULL * 1000 * 1000)
#define ANE_H16_SETTLE_LIMIT_NS (100ULL * 1000 * 1000)

/*
 * Where the time of one EXECUTE goes, in nanoseconds. The firmware phases
 * are measured by ane_h16_session_execute(); a reply or report is "seen"
 * when a poll finds it, so they include the poll latency. The copy and
 * ioctl phases come from the caller through ane_h16_session_account().
 */
enum ane_h16_exec_phase {
	ANE_H16_T_LOCK,		/* waiting for the session lock */
	ANE_H16_T_COPY_IN,	/* inputs copied in, outputs poisoned */
	ANE_H16_T_PREPARE,	/* checks, command buffer, until the opening gate */
	ANE_H16_T_GATE_OPEN,	/* 0x002d 0 published until its reply */
	ANE_H16_T_SUBMIT_ACK,	/* EXECUTE published until its channel-7 ack */
	ANE_H16_T_ACK_REPORT,	/* the ack until the first report of the UUID */
	ANE_H16_T_REPORT_DONE,	/* that report until the completion report */
	ANE_H16_T_GATE_CLOSE,	/* 0x002d 1 published until its reply */
	ANE_H16_T_FINISH,	/* read barrier, freeing the command and its arena */
	ANE_H16_T_COPY_OUT,	/* outputs copied out */
	ANE_H16_T_FIRMWARE,	/* opening gate published until closing gate reply */
	ANE_H16_T_IOCTL,	/* the whole request after copying its buffer table */
	ANE_H16_T_PHASES
};

struct ane_h16_exec_sample {
	u64 ns[ANE_H16_T_PHASES];
	/* Sleeps between polls over all four waits. */
	u64 polls;
};

struct ane_h16_exec_stats {
	u64 count;
	struct ane_h16_exec_sample last, sum, min, max;
};

extern const char *const ane_h16_exec_phase_names[ANE_H16_T_PHASES];
void ane_h16_exec_stats_add(struct ane_h16_exec_stats *st,
			    const struct ane_h16_exec_sample *x);

/*
 * Programs of one firmware session, with private surfaces for each program.
 */
/*
 * Program memory given back by a program that the firmware unloaded. It
 * serves a later program's mapping of the same size and permission instead
 * of a new one, so loading the same model again and again uses no new
 * memory. With ops->unmap the oldest spares beyond ANE_H16_SPARES_KEEP
 * entries or ANE_H16_SPARE_BYTES are freed, and all of them when a new
 * mapping finds no room; without it, they stay mapped until reset.
 */
#define ANE_H16_SPARES 64
#define ANE_H16_SPARES_KEEP 32
#define ANE_H16_SPARE_BYTES SZ_128M

struct ane_h16_spare {
	struct ane_fw_surface surface;
	bool write;
};

struct ane_h16_session {
	struct ane_fw_transport *transport;
	const struct ane_h16_session_ops *ops;
	void *ctx;
	u64 timeout_ns;
	struct ane_h16_pending_table pending;
	/* The last loaded program. */
	struct ane_h16_program *program;
	/* Oldest first. */
	struct ane_h16_spare spares[ANE_H16_SPARES];
	unsigned int spare_count;
	size_t spare_bytes;
	/* Quiet time that ends serving the SHAREDMALLOC ring after UNLOAD. */
	u64 settle_ns;
	/*
	 * While the firmware is suspended for system sleep, requests wait in
	 * ane_h16_session_enter() and closes are deferred to the reopen.
	 */
	bool asleep;
	/* Off until the next request, which calls ops->wake first. */
	bool parked;
	/* A system sleep is under way: a parked engine can't come up until it ends. */
	bool wake_blocked;
	struct list_head deferred;
	/*
	 * Firmware boot count: a cold restart across system sleep loses every
	 * program loaded before it (ane_h16_session_restart()) until it is
	 * replayed (ane_h16_session_replay()).
	 */
	u64 epoch;
	/* Created programs not yet closed, in load order. */
	struct list_head programs;
	/*
	 * Programs closed while quarantined: the old firmware may still read
	 * their memory, so it is kept until a verified power cycle ends that
	 * firmware (ane_h16_session_recovered()).
	 */
	struct list_head held;
	wait_queue_head_t wake;
	/*
	 * Session-owned mutex: outlives the DRM accel object so retained PM
	 * notifiers and asynchronous export cleanup keep a valid lock after
	 * device removal.
	 */
	struct mutex own_lock;
	/* Serializing lock pointer (set to &own_lock by accel registration). */
	struct mutex *lock;
	/* Active DRM accel node for early unplug from .remove() / unbind. */
	void *accel;
	/* Serializes LOAD allocations performed outside lock (load_lock -> lock). */
	struct mutex load_lock;
	/* Generation of the last loaded program, and of the last one executed. */
	u64 generation;
	u64 executed;
	unsigned int executed_bank;
	u32 dsid;
	int error;
	/* All admission, transport and completion state is under lock. */
	unsigned int depth;
	unsigned int active;
	unsigned int mapping;
	unsigned int running;
	unsigned int draining;
	bool pipelined;
	/* Reclaim a batch of command buffers only after its last caller ends. */
	size_t execute_mark;
	/*
	 * Records in use in the transport's placed range (ane_h16_program
	 * record), cleared when the firmware boots again.
	 */
	DECLARE_BITMAP(records, ANE_H16_RECORDS);
	/* Firmware log lines printed after the last failed EXECUTE. */
	unsigned int fwlog_lines;
	bool quarantined;
	/*
	 * Dynamic power gating (0x002d) held off across back-to-back requests.
	 * The first EXECUTE opens it and the last one closes it. With a nonzero
	 * gate_hold_ns, back-to-back requests find it open instead, and it
	 * closes gate_hold_ns after the last one ended (gate_work, serialized on
	 * lock), before TERMINATE, and before system sleep.
	 */
	u64 gate_hold_ns;
	bool gate_held;
	/*
	 * A peer endpoint is set (ane_h16_session_peer_set()): the peer hands
	 * the firmware work of its own, so gating stays off until it is unset.
	 */
	bool peer;
	/* Peer mcache size and spill DSID configured in this firmware epoch. */
	bool mcache_ready;
	bool mcache_dsid_set;
	u32 mcache_size;
	/* Reports served outside any request with no request waiting for them. */
	u64 peer_reports;
	/* Consecutive peer channel IRQs with no channel or mailbox work. */
	unsigned int peer_empty_irqs;
	u64 gate_last_ns;
	struct delayed_work gate_work;
	/* Firmware phases of the last successful EXECUTE. */
	struct ane_h16_exec_sample timing;
	/* Accounted EXECUTEs; the lock lets a reader snapshot them. */
	spinlock_t stats_lock;
	struct ane_h16_exec_stats stats;
	/*
	 * The sysfs ane_stats counters: every request published to the
	 * firmware, failed ones included, and the union of their busy time.
	 * Unlike stats, they never reset. One ring slot: no timeline is kept.
	 */
	struct ane_stats_counters sysfs_ctrs;
	struct ane_stats_ring sysfs_ring;
	struct ane_stats_ring_entry sysfs_slot;
	/* Exports whose last mapping is gone, returned by export_work. */
	spinlock_t export_lock;
	struct list_head exports_done;
	struct work_struct export_work;
	/*
	 * Preallocated buffers for h16_execute() / h16_wait_report() (both
	 * serialized under s->lock) so dma_fence signaling paths perform no
	 * reclaim-capable heap allocations.
	 */
	u8 report_buf[ANE_H16_REPORT_MAX];
	u8 exec_cmd_buf[ANE_H16_EXECUTE_BASE_SIZE +
			ANE_H16_MAX_CUSTOM_BARS * ANE_H16_CUSTOM_BAR_STRIDE];
};

int ane_h16_session_init(struct ane_h16_session *s, struct ane_fw_transport *transport,
			 const struct ane_h16_session_ops *ops, void *ctx,
			 u64 timeout_ns);
int ane_h16_session_init_parked(struct ane_h16_session *s,
				struct ane_fw_transport *transport,
				const struct ane_h16_session_ops *ops, void *ctx,
				u64 timeout_ns);
int ane_h16_session_load(struct ane_h16_session *s,
			 struct ane_h16_hwx_snapshot *snapshot,
			 const void *const aux[ANE_H16_AUX_COUNT],
			 const size_t aux_size[ANE_H16_AUX_COUNT],
			 struct ane_h16_program **program);
/* Caller holds s->lock; drops s->lock around reclaim-capable allocations. */
int ane_h16_session_load_unlocked(struct ane_h16_session *s,
				  struct ane_h16_hwx_snapshot *snapshot,
				  const void *const aux[ANE_H16_AUX_COUNT],
				  const size_t aux_size[ANE_H16_AUX_COUNT],
				  struct ane_h16_program **program);
int ane_h16_session_load_banks_unlocked(struct ane_h16_session *s,
					struct ane_h16_hwx_snapshot *snapshot,
					const void *const aux[ANE_H16_AUX_COUNT],
					const size_t aux_size[ANE_H16_AUX_COUNT],
					unsigned int bank_count,
					struct ane_h16_program **program);
/* Caller holds s->lock; acquire may drop it while waiting. */
int ane_h16_session_acquire(struct ane_h16_session *s, struct ane_h16_program *p,
			    bool nonblock);
int ane_h16_session_acquire_bank(struct ane_h16_session *s,
				 struct ane_h16_program *p,
				 unsigned int bank, bool nonblock);
int ane_h16_session_acquire_sync(struct ane_h16_session *s, struct ane_h16_program *p);
int ane_h16_session_acquire_sync_bank(struct ane_h16_session *s,
				      struct ane_h16_program *p,
				      unsigned int bank);
void ane_h16_session_release(struct ane_h16_session *s, struct ane_h16_program *p);
void ane_h16_session_release_bank(struct ane_h16_session *s,
				  struct ane_h16_program *p,
				  unsigned int bank);
int ane_h16_session_run(struct ane_h16_session *s, struct ane_h16_program *p);
int ane_h16_session_run_bank(struct ane_h16_session *s,
			     struct ane_h16_program *p, unsigned int bank);
int ane_h16_session_execute(struct ane_h16_session *s, struct ane_h16_program *p);
int ane_h16_session_close(struct ane_h16_session *s, struct ane_h16_program *p);
void ane_h16_session_put(struct ane_h16_session *s, struct ane_h16_program *p);
int ane_h16_session_export(struct ane_h16_session *s, struct ane_h16_program *p,
			   unsigned int index, struct ane_h16_export **out);
int ane_h16_session_export_with(struct ane_h16_session *s, struct ane_h16_program *p,
				unsigned int index, struct ane_h16_export **prealloc,
				struct ane_h16_export **out);
int ane_h16_session_export_bank_with(struct ane_h16_session *s,
				     struct ane_h16_program *p,
				     unsigned int bank, unsigned int index,
				     struct ane_h16_export **prealloc,
				     struct ane_h16_export **out);
void ane_h16_export_get(struct ane_h16_export *e);
void ane_h16_export_put(struct ane_h16_export *e);
void ane_h16_session_flush_exports(struct ane_h16_session *s);
int ane_h16_session_enter(struct ane_h16_session *s, bool nonblock);
int ane_h16_session_enter_hold(struct ane_h16_session *s, bool nonblock,
			       bool *wake_held);
static inline void ane_h16_session_wake_put(struct ane_h16_session *s,
					    bool *held)
{
	if (held && *held) {
		*held = false;
		if (s->ops && s->ops->wake_put)
			s->ops->wake_put(s->ctx);
	}
}
unsigned int ane_h16_session_dump_fwlog(struct ane_h16_session *s);
void ane_h16_session_sleep(struct ane_h16_session *s, bool asleep);
int ane_h16_session_gate_expire(struct ane_h16_session *s);
void ane_h16_session_restart(struct ane_h16_session *s);
void ane_h16_session_recovered(struct ane_h16_session *s);
int ane_h16_session_replay(struct ane_h16_session *s, unsigned int *replayed,
			   u64 *first_ns);
bool ane_h16_program_lost(const struct ane_h16_session *s, const struct ane_h16_program *p);
/*
 * Maximum consecutive peer channel IRQs with no channel status bit, ring
 * entry, or mailbox activity serviced before masking the IRQ and quarantining
 * the session to prevent a level-triggered IRQ storm.
 */
#define ANE_H16_PEER_EMPTY_IRQ_LIMIT 8

int ane_h16_session_peer_set(struct ane_h16_session *s, const struct ane_h16_endpoint *e,
			     u32 *mcache_size);
int ane_h16_session_peer_unset(struct ane_h16_session *s, const struct ane_h16_endpoint *e);
int ane_h16_session_service(struct ane_h16_session *s);
int ane_h16_session_service_peer(struct ane_h16_session *s, u32 *pending_out,
				 bool *serviced_out);
int ane_h16_session_peer_irq_account(struct ane_h16_session *s, bool serviced);

void ane_h16_session_sync(struct ane_h16_session *s, struct ane_h16_program *p,
			  bool for_device);
void ane_h16_session_sync_bank(struct ane_h16_session *s,
			       struct ane_h16_program *p,
			       unsigned int bank, bool for_device);
void ane_h16_session_account(struct ane_h16_session *s, u64 lock_ns, u64 copy_in_ns,
			     u64 copy_out_ns, u64 ioctl_ns);
void ane_h16_session_stats(struct ane_h16_session *s, struct ane_h16_exec_stats *out,
			   bool reset);

struct seq_file;
int ane_h16_session_stats_show(struct seq_file *m, struct ane_h16_session *s);

#define ANE_H16_FWLOG_RECORD 0x80
size_t ane_h16_fwlog_line(const u8 *record, char *line);

#endif /* __ANE_H16_PROGRAM_H__ */
