/* SPDX-License-Identifier: (GPL-2.0-only OR MIT) WITH Linux-syscall-note */
/*
 * Copyright (C) Aurora Silicon Contributors
 *
 * Aurora GPU UAPI 3 (DRM driver "aurora-agx" 3.3) — clean-slate Apple Silicon AGX DRM UAPI.
 *
 * Design invariants (always-on, never feature-negotiated):
 * - Async shared-memory submission rings mapped per queue (zero payload copy_from_user).
 * - Read-only per-VM status page and per-queue progress page (zero status/query ioctls).
 * - Per-stage (TA, fragment) waits on the queue's previous render or compute.
 * - Synchronous, single-lock, single-TLBI batched VM_BIND with zero/scratch sparse tiles.
 * - Per-packet commit in KICK: a retried KICK goes on where it stopped, a refused one
 *   changes nothing, and a failed one gives its out_syncs a fence carrying the failure
 *   (see struct drm_aurora_kick).
 * - Cumulative timeline syncobj outputs and kernel-side duplicate-wait coalescing.
 * - Native multi-pair render and multi-channel compute scheduling in kernel.
 */

#ifndef _AURORA_DRM_H_
#define _AURORA_DRM_H_

#include "drm.h"

#if defined(__cplusplus)
extern "C" {
#endif

/* IOCTL command numbers (relative to DRM_COMMAND_BASE) */
#define DRM_AURORA_GET_INFO		0x00
#define DRM_AURORA_GET_TIME		0x01
#define DRM_AURORA_VM_CREATE		0x02
#define DRM_AURORA_VM_DESTROY		0x03
#define DRM_AURORA_VM_BIND		0x04
#define DRM_AURORA_GEM_CREATE		0x05
#define DRM_AURORA_GEM_USERPTR		0x06
#define DRM_AURORA_GEM_MMAP_OFFSET	0x07
#define DRM_AURORA_QUEUE_CREATE		0x08
#define DRM_AURORA_QUEUE_DESTROY	0x09
#define DRM_AURORA_KICK			0x0a

/* =========================================================================
 * Device Info (GET_INFO)
 * ========================================================================= */

/**
 * Dynamic device capabilities — strictly runtime/SKU properties that cannot
 * be derived from (gpu_generation, hal_generation) or numeric limits.
 */
enum drm_aurora_cap_flags {
	DRM_AURORA_CAP_SOFT_FAULTS	= 1ULL << 0,
};

/**
 * Backward-compatible extensions reported in drm_aurora_device_info.feat_compat.
 *
 * DRM_AURORA_FEAT_COMPUTE_RESOURCES: DRM_AURORA_PKT_COMPUTE packets accept one
 * DRM_AURORA_SUB_RESOURCES sub-block listing the storage of every linked
 * dispatch in the command stream (struct drm_aurora_compute_program entries).
 * The kernel sizes the queue's
 * private-memory pool and the dispatch resource words from it. Without this
 * bit, any DRM_AURORA_SUB_RESOURCES sub-block is refused with EOPNOTSUPP.
 *
 * DRM_AURORA_FEAT_COMPUTE_VISIBLE_COMPLETION: HAL300: the kicks of a queue wait
 * in firmware for a compute command of another queue of the VM that sets
 * DRM_AURORA_COMPUTE_VISIBLE_COMPLETION, so userspace ends such a command's
 * stream with a strong, memory-scoped cache flush. Without this bit those
 * waits stay on the host, and the flag only costs the flush.
 *
 * DRM_AURORA_FEAT_RENDER_RESOURCES: DRM_AURORA_PKT_RENDER packets accept one
 * DRM_AURORA_SUB_RESOURCES sub-block listing the storage of every program the
 * render runs (struct drm_aurora_render_program entries). The kernel programs
 * each stage's resource words from it. Without this bit, the sub-block on a
 * render packet is refused with EOPNOTSUPP.
 *
 * DRM_AURORA_FEAT_COMPUTE_NO_QUERY_ACCESS: DRM_AURORA_PKT_COMPUTE packets accept
 * DRM_AURORA_COMPUTE_NO_QUERY_ACCESS.
 *
 * DRM_AURORA_FEAT_MSAA_ZLS_COMPRESSION: HAL300: render packets may load and
 * store multisample depth and stencil compressed: zls_ctrl's compression bits
 * with depth_comp_base and stencil_comp_base, in 2x and 4x passes of one layer
 * as in layered ones. Partial renders keep the compression.
 *
 * DRM_AURORA_FEAT_VM_STATUS_ERROR: drm_aurora_vm_status_page.error holds the
 * VM's first failure as a negative errno, stored before any fence of the
 * failed job signals, so after a successful fence wait a load of it replaces
 * a status check (the word stock keeps with DRM_ASAHI_FEATURE_VM_STATUS_MIRROR).
 *
 * DRM_AURORA_FEAT_RENDER_RESOURCES_V2: HAL300: DRM_AURORA_PKT_RENDER packets
 * accept one DRM_AURORA_SUB_RENDER_PROGRAMS_V2 sub-block instead of the
 * DRM_AURORA_SUB_RESOURCES one: the same list in struct
 * drm_aurora_render_program_v2 entries, which may name a mesh or an object
 * stage. The kernel plans those on the tiling engine and runs the render with
 * them. Without this bit, the sub-block is refused with EOPNOTSUPP.
 *
 * DRM_AURORA_FEAT_TASK_MESH_STORAGE: HAL300: a render whose object stage is an
 * API task stage (DRM_AURORA_RENDER_PROGRAM_TASK) runs with the TA mesh
 * rendering buffer, which backs the payload and child grid that stage writes
 * for its mesh stage. The kernel allocates it for the render graph at its first
 * such render, in the VM's own window, and keeps it with the graph.
 *
 * DRM_AURORA_FEAT_RENDER_ATTACHMENTS: DRM_AURORA_PKT_RENDER packets accept one
 * DRM_AURORA_SUB_ATTACHMENTS sub-block listing the ranges the render's tile
 * stores may write (struct drm_aurora_attachment entries). The kernel orders
 * renders of a queue that run on different render pairs by them. Without this
 * bit, the sub-block is refused with EOPNOTSUPP.
 *
 * DRM_AURORA_FEAT_COMPUTE_RAY_QUERY: DRM_AURORA_PKT_COMPUTE packets accept one
 * DRM_AURORA_SUB_RAY_QUERY sub-block holding one struct drm_aurora_ray_query:
 * the dispatch's shader-context scratch and intersection tables (stock's
 * drm_asahi_cmd_compute scs_layout and the fields after prior_cdm). Without
 * this bit, the sub-block is refused with EOPNOTSUPP.
 *
 * DRM_AURORA_FEAT_RENDER_RAY_QUERY: DRM_AURORA_PKT_RENDER packets accept one
 * DRM_AURORA_SUB_RAY_QUERY sub-block holding two struct drm_aurora_ray_query,
 * the vertex and the fragment stage (stock's drm_asahi_cmd_render ray_query),
 * and QUEUE_CREATE accepts render_scs_layout. Only reported with
 * DRM_AURORA_FEAT_COMPUTE_RAY_QUERY (stock's DRM_ASAHI_FEATURE_RENDER_RAY_QUERY).
 *
 * DRM_AURORA_FEAT_COMPUTE_TI_SPILL_LAUNCH: firmware on a HAL100 device
 * accepts the HAL200 direct compute launch layout, including the
 * thread-invariant spill reservation in word 1.
 *
 * DRM_AURORA_FEAT_COMPUTE_RENDER_PRIOR: struct drm_aurora_pkt_compute's
 * prior_render counts renders back from the packet and names the one it waits
 * for, as stock's barrier names a prefix of the queue's renders: the command
 * then waits for that render and the renders before it, not for later ones.
 * Without this bit, only 0 and 1 are taken.
 *
 * DRM_AURORA_FEAT_COMPUTE_MULTI_CHANNEL: independent compute packets on
 * one queue can run on different firmware channels. A compute dependency
 * on earlier dispatches must be explicit, including for end timestamps.
 *
 * DRM_AURORA_FEAT_EXACT_RENDER_PRIOR: a render stage can count back to an
 * earlier render on this queue, as a compute packet does. On HAL200, tiling
 * still waits for the previous fragment on its own pair. On HAL300, tiling
 * honors its own render count on the same render pair while fragment
 * dependencies and overlapping attachment writes remain ordered on the
 * fragment stage. On the other pair, overlapping attachment writes remain
 * ordered.
 *
 * DRM_AURORA_FEAT_COMPUTE_ATTACHMENTS: HAL200: DRM_AURORA_PKT_COMPUTE packets
 * accept one DRM_AURORA_SUB_ATTACHMENTS sub-block (up to 16 write ranges)
 * forwarded into the hardware MCache write table.
 *
 * DRM_AURORA_FEAT_KICK_NO_QUERY_ACCESS: DRM_IOCTL_AURORA_KICK accepts
 * DRM_AURORA_KICK_NO_QUERY_ACCESS in flags when no command of the submission
 * reads or writes query buffers, allowing cross-queue firmware waits even
 * when the producer queue has pending host-written timestamps.
 *
 * DRM_AURORA_FEAT_EXACT_COMPUTE_PRIOR: struct drm_aurora_pkt_render's
 * ta_prior_compute and frag_prior_compute accept a 32-bit count back over
 * earlier compute commands of this queue (1 for the immediately preceding
 * compute, 2 for the penultimate compute, 0 for none). A count past the
 * start of the queue waits for none. Without this bit, only 0 and 1 are taken.
 *
 * DRM_AURORA_FEAT_COMPUTE_PLACEMENT: a compute packet may specify one
 * DRM_AURORA_COMPUTE_COST_* flag. This opts into multi-channel execution
 * and exact compute prefixes for that packet. As with COMPUTE_MULTI_CHANNEL,
 * userspace must make all dependencies explicit, including timestamps.
 * Always paired with EXACT_COMPUTE_PRIOR and COMPUTE_VISIBLE_COMPLETION.
 *
 * DRM_AURORA_FEAT_QUEUE_PROGRESS_TIMELINE: drm_aurora_queue_progress.completed_timeline
 * holds the highest completed cumulative timeline point on this queue, stored
 * with release semantics after retirement timestamps and VM status updates.
 *
 * DRM_AURORA_FEAT_ZLS_DEPTH_ONLY: Classic G16G render packets accept ZLS_CTRL
 * bit 0 for single-sample depth loads and/or stores with no colour or stencil
 * attachment and zero tilebuffer bytes per sample. This mode can suppress
 * colour output; userspace must exclude logical colour attachments and shader
 * memory writes. On Classic leave bit 0 clear unless advertised.
 */
enum drm_aurora_feat_compat_flags {
	DRM_AURORA_FEAT_COMPUTE_RESOURCES		= 1ULL << 0,
	DRM_AURORA_FEAT_COMPUTE_VISIBLE_COMPLETION	= 1ULL << 1,
	DRM_AURORA_FEAT_RENDER_RESOURCES		= 1ULL << 2,
	DRM_AURORA_FEAT_COMPUTE_NO_QUERY_ACCESS		= 1ULL << 3,
	DRM_AURORA_FEAT_MSAA_ZLS_COMPRESSION		= 1ULL << 4,
	DRM_AURORA_FEAT_VM_STATUS_ERROR			= 1ULL << 5,
	DRM_AURORA_FEAT_RENDER_RESOURCES_V2		= 1ULL << 6,
	DRM_AURORA_FEAT_TASK_MESH_STORAGE		= 1ULL << 7,
	DRM_AURORA_FEAT_RENDER_ATTACHMENTS		= 1ULL << 8,
	DRM_AURORA_FEAT_COMPUTE_RAY_QUERY		= 1ULL << 9,
	DRM_AURORA_FEAT_RENDER_RAY_QUERY		= 1ULL << 10,
	DRM_AURORA_FEAT_COMPUTE_MULTI_CHANNEL		= 1ULL << 12,
	DRM_AURORA_FEAT_COMPUTE_RENDER_PRIOR		= 1ULL << 13,
	DRM_AURORA_FEAT_COMPUTE_TI_SPILL_LAUNCH		= 1ULL << 14,
	DRM_AURORA_FEAT_EXACT_RENDER_PRIOR		= 1ULL << 15,
	DRM_AURORA_FEAT_COMPUTE_ATTACHMENTS		= 1ULL << 16,
	DRM_AURORA_FEAT_KICK_NO_QUERY_ACCESS		= 1ULL << 17,
	DRM_AURORA_FEAT_EXACT_COMPUTE_PRIOR		= 1ULL << 18,
	DRM_AURORA_FEAT_QUEUE_PROGRESS_TIMELINE		= 1ULL << 19,
	DRM_AURORA_FEAT_COMPUTE_PLACEMENT		= 1ULL << 20,
	DRM_AURORA_FEAT_ZLS_DEPTH_ONLY			= 1ULL << 21,
};

enum drm_aurora_sched_tier {
	DRM_AURORA_TIER_CLASSIC		= 1, /* M3 Pro, M4 (firmware 27.2) */
	DRM_AURORA_TIER_SKSM_HAL200	= 2, /* A18 Pro */
	DRM_AURORA_TIER_SKSM_HAL300	= 3, /* M5 Pro */
};

struct drm_aurora_device_info {
	/** Input: size of caller buffer. Output: bytes written by kernel. */
	__u32 size;
	__u32 flags;

	/* Silicon & firmware identity */
	__u32 gpu_generation;		/* 13, 14, 15, 16, 17, 18 */
	__u32 gpu_variant;		/* ASCII 'G', 'P', 'S', 'C', 'D' */
	__u32 gpu_revision;		/* Silicon revision (A0, B0, B1, ...) */
	__u32 hal_generation;		/* 100 (classic), 200, 300, 400 */
	__u32 chip_id;			/* e.g. 0x6050, 0x8140, 0x6030 */
	__u32 sched_tier;		/* enum drm_aurora_sched_tier */

	__u32 fw_abi_major;		/* e.g. 26 or 27 */
	__u32 fw_abi_minor;		/* e.g. 6 or 2 */
	__u32 fw_abi_patch;		/* e.g. 2 or 0 */
	__u32 pad0;

	/* Dynamic hardware topology (from DT/ADT, never hardcoded) */
	__u32 num_dies;
	__u32 num_clusters_total;
	__u32 num_cores_per_cluster;
	__u32 num_cores_total;
	__u64 core_masks[64];

	/* Virtual address geometry & page size */
	__u32 vm_page_size;		/* 16384 */
	__u32 max_tile_buffer_bytes;	/* 32768, 49152, 65536, ... */
	__u64 vm_start;
	__u64 vm_end;
	__u64 vm_kernel_min_size;
	__u64 sparse_ro_offset;		/* Non-zero if HW uses split RO sparse shadow */

	/* Scheduling & memory limits */
	__u32 max_queues;
	__u32 max_in_flight;
	__u32 max_mesh_workgroups;
	__u32 min_submit_ring_bytes;
	__u32 max_submit_ring_bytes;
	__u32 default_submit_ring_bytes;
	__u64 memory_limit;
	__u64 client_memory_limit;
	__u64 timestamp_freq_hz;

	/* Dynamic capabilities & backward-compatible extensions */
	__u64 caps;			/* enum drm_aurora_cap_flags */
	__u64 feat_compat;		/* enum drm_aurora_feat_compat_flags */
};

struct drm_aurora_get_time {
	__u64 flags;			/* MBZ */
	__u64 gpu_timestamp;		/* Monotonic counter in timestamp_freq_hz ticks */
};

/* =========================================================================
 * Virtual Memory (VM_CREATE / VM_DESTROY / VM_BIND)
 * ========================================================================= */

enum drm_aurora_vm_status_code {
	DRM_AURORA_VM_STATUS_OK		= 0,
	DRM_AURORA_VM_STATUS_FAULT	= 1,
	DRM_AURORA_VM_STATUS_LOST	= 4,
};

/**
 * Read-only 16 KiB page mapped by userspace via status_mmap_offset from VM_CREATE.
 * Updated atomically by the kernel on fault/recovery without any ioctl.
 *
 * A status other than OK is permanent: every later KICK on the VM's queues
 * returns EIO, and userspace treats the device as lost and creates a new VM.
 */
struct drm_aurora_vm_status_page {
	__u32 status;			/* enum drm_aurora_vm_status_code */
	/* With DRM_AURORA_FEAT_VM_STATUS_ERROR: zero until the first failure,
	 * then its negative errno (e.g. -ETIMEDOUT for an SKSM timeout).
	 * A later status change does not replace it. Zero without the bit. */
	__s32 error;
	/* 1 until the first deferred KICK fails on this VM. Cleared before
	 * its output signals. Zero also means unknown on older kernels.
	 * A cancelled KICK need not fault the VM.
	 */
	__u32 deferred_ok;
};

struct drm_aurora_vm_create {
	__u64 kernel_start;		/* Reserved kernel/FW VA range start (0 = auto) */
	__u64 kernel_end;		/* Reserved kernel/FW VA range end (0 = auto) */
	__u32 flags;			/* MBZ */
	__u32 vm_id;			/* Output: created VM ID */
	__u64 status_mmap_offset;	/* Output: mmap offset for RO drm_aurora_vm_status_page */
};

struct drm_aurora_vm_destroy {
	__u32 vm_id;
	__u32 flags;			/* MBZ */
};

enum drm_aurora_vm_bind_op_type {
	DRM_AURORA_VM_BIND_OP_MAP		= 0,
	DRM_AURORA_VM_BIND_OP_UNMAP		= 1,
	DRM_AURORA_VM_BIND_OP_MAP_SINGLE_PAGE	= 2,
	DRM_AURORA_VM_BIND_OP_MAP_ZERO		= 3, /* Kernel-owned sparse zero tile (no BO) */
	DRM_AURORA_VM_BIND_OP_MAP_SCRATCH	= 4, /* Kernel-owned sparse sink tile (no BO) */
};

enum drm_aurora_vm_bind_prot {
	DRM_AURORA_VM_PROT_READ		= 1U << 0,
	DRM_AURORA_VM_PROT_WRITE	= 1U << 1,
	DRM_AURORA_VM_PROT_CACHED	= 1U << 2,
};

struct drm_aurora_vm_bind_op {
	__u32 op;			/* enum drm_aurora_vm_bind_op_type */
	__u32 prot;			/* enum drm_aurora_vm_bind_prot */
	__u32 handle;			/* GEM handle (0 for UNMAP/ZERO/SCRATCH) */
	__u32 pad;
	__u64 bo_offset;		/* Page-aligned offset in BO */
	__u64 va;			/* Page-aligned GPU virtual address */
	__u64 size;			/* Page-aligned mapping length in bytes */
};

/* =========================================================================
 * Sync Objects (Shared by VM_BIND and KICK)
 * ========================================================================= */

enum drm_aurora_sync_type {
	DRM_AURORA_SYNC_SYNCOBJ			= 0,
	DRM_AURORA_SYNC_TIMELINE_SYNCOBJ	= 1,
	DRM_AURORA_SYNC_TIMELINE_CUMULATIVE	= 2,
};

struct drm_aurora_sync {
	__u32 sync_type;		/* enum drm_aurora_sync_type */
	__u32 handle;			/* drm_syncobj handle */
	__u64 timeline_value;		/* 0 for binary syncobj */
};

struct drm_aurora_vm_bind {
	__u32 vm_id;
	__u32 flags;			/* MBZ */
	__u32 num_ops;
	__u32 op_stride;		/* sizeof(struct drm_aurora_vm_bind_op) */
	__u64 ops_ptr;			/* Pointer to drm_aurora_vm_bind_op[num_ops] */
};

/* =========================================================================
 * Buffer Objects (GEM_CREATE / GEM_USERPTR / GEM_MMAP_OFFSET / GEM_CONTROL)
 * ========================================================================= */

enum drm_aurora_gem_flags {
	DRM_AURORA_GEM_WRITEBACK	= 1U << 0,
	DRM_AURORA_GEM_VM_PRIVATE	= 1U << 1,
	DRM_AURORA_GEM_BIND_ON_CREATE	= 1U << 2, /* Atomic create + bind into vm_id */
	DRM_AURORA_GEM_USERPTR_RO	= 1U << 3,
};

struct drm_aurora_gem_create {
	__u64 size;
	__u32 flags;			/* enum drm_aurora_gem_flags */
	__u32 vm_id;			/* Required if VM_PRIVATE or BIND_ON_CREATE */
	__u64 bind_va;			/* Optional initial GPU VA if BIND_ON_CREATE */
	__u32 bind_prot;		/* enum drm_aurora_vm_bind_prot */
	__u32 handle;			/* Output: GEM handle */
};

struct drm_aurora_gem_userptr {
	__u64 userptr;			/* Page-aligned userspace VA */
	__u64 size;			/* Page-aligned size */
	__u32 flags;			/* enum drm_aurora_gem_flags */
	__u32 vm_id;			/* Owning VM */
	__u64 bind_va;			/* Optional initial GPU VA if BIND_ON_CREATE */
	__u32 bind_prot;		/* enum drm_aurora_vm_bind_prot */
	__u32 handle;			/* Output: GEM handle */
};

struct drm_aurora_gem_mmap_offset {
	__u32 handle;
	__u32 flags;			/* MBZ */
	__u64 offset;			/* Output: mmap offset */
};

/* =========================================================================
 * Queues, Shared Submission Ring & RO Progress Page (QUEUE_CREATE / KICK)
 * ========================================================================= */

/*
 * Queue priorities. On SKSM a queue's priority is its firmware priority class
 * (HIGH 1, MEDIUM 2, LOW 3). Classic firmware has one class for every queue and
 * each kick is published at once, so there it orders nothing.
 *
 * HIGH needs CAP_SYS_NICE, DRM master on this device, or DRM master on an active
 * KMS display device; otherwise QUEUE_CREATE fails with EACCES, and userspace
 * may fall back to MEDIUM. REALTIME is reserved and refused with EINVAL.
 */
enum drm_aurora_queue_priority {
	DRM_AURORA_PRIORITY_LOW		= 0,
	DRM_AURORA_PRIORITY_MEDIUM	= 1,
	DRM_AURORA_PRIORITY_HIGH	= 2,
	DRM_AURORA_PRIORITY_REALTIME	= 3,
};

/**
 * Read-only 16 KiB page mapped by userspace via progress_mmap_offset. The submit
 * ring (ring_mmap_offset, ring_bytes long) holds only command packets.
 */
struct drm_aurora_queue_progress {
	__u32 ring_cons;		/* Kernel consumer byte offset in submit ring */
	__u32 pad;
	/*
	 * With DRM_AURORA_FEAT_QUEUE_PROGRESS_TIMELINE: highest completed
	 * DRM_AURORA_SYNC_TIMELINE_CUMULATIVE out-sync point on this queue
	 * (0 before any completes), stored with release semantics after
	 * retirement timestamps and VM status updates. Tracks cumulative
	 * out-sync completions monotonically (out-of-order point arrivals are
	 * ignored) and advances even on failed or cancelled KICKs; userspace
	 * must not infer submission success from it.
	 */
	__u64 completed_timeline;
};

struct drm_aurora_queue_create {
	__u32 vm_id;
	__u32 priority;			/* enum drm_aurora_queue_priority */
	__u32 flags;			/* MBZ */
	__u32 compute_timeout_ms;	/* 0 = driver default */
	__u64 usc_exec_base;		/* Base GPU VA for USC shader programs */
	__u32 ring_bytes;		/* Requested ring data bytes (power of 2, 0 = default) */
	__u32 queue_id;			/* Output: queue ID */
	__u64 ring_mmap_offset;		/* Output: RW mmap offset for submit ring */
	__u64 progress_mmap_offset;	/* Output: RO mmap offset for progress page */
	/*
	 * With DRM_AURORA_FEAT_RENDER_RAY_QUERY: the largest shader-context scratch
	 * layouts (struct drm_aurora_ray_query scs_layout) of the vertex and fragment
	 * stages of the queue's renders, which size its render pool; 0 for a stage
	 * without ray queries. A render whose stages need more is refused with
	 * EINVAL. Zero otherwise; a shorter (older) struct reads both as zero.
	 */
	__u64 render_scs_layout[2];
};

struct drm_aurora_queue_destroy {
	__u32 queue_id;
	__u32 flags;			/* MBZ */
};

/**
 * Lightweight 32-byte doorbell ioctl.
 *
 * Drains every packet written to the shared submission ring up to
 * @prod_bytes and attaches optional cross-process/dmabuf syncobjs. Packets
 * are checked a batch at a time before any of them is committed, and the
 * kernel advances progress->ring_cons past each committed packet, so a
 * failure on a later packet never replays packets already committed.
 *
 * Errors:
 * - EAGAIN, EINTR, ERESTARTSYS: nothing is lost. Call again with the same
 *   arguments (drmIoctl does): the kernel goes on from progress->ring_cons
 *   and attaches the out_syncs when the call completes. EAGAIN also ends a
 *   call that waited the queue's timeout for earlier work (its own, or
 *   another client's on a shared engine) or for a GPU recovery; a GPU that
 *   really hangs ends in EIO.
 * - ENOMEM, ENOSPC: a refusal. No packet of the submission was committed
 *   and no out_sync was changed; userspace may report the error and submit
 *   again. Once anything was committed, these are reported as EIO.
 * - Any other error: unless the syncs themselves were refused, every
 *   out_sync gets a fence that signals once the work committed before the
 *   error has completed, with an error status, never plain success.
 *   Packets from progress->ring_cons on were not submitted: userspace
 *   resyncs its producer offset to progress->ring_cons and reports the
 *   submission as failed.
 */
enum drm_aurora_kick_flags {
	/* No command of this KICK reads or writes query buffers
	 * (DRM_AURORA_FEAT_KICK_NO_QUERY_ACCESS). */
	DRM_AURORA_KICK_NO_QUERY_ACCESS		= 1ULL << 0,
};

struct drm_aurora_kick {
	__u32 queue_id;
	__u32 prod_bytes;		/* Target monotonic ring producer offset */
	__u32 in_sync_count;
	__u32 out_sync_count;
	__u64 syncs_ptr;		/* Pointer to drm_aurora_sync[in + out] (may be 0) */
	__u64 flags;			/* enum drm_aurora_kick_flags */
};

/* =========================================================================
 * Shared-Ring Command Packets & TLV Sub-Blocks (Zero Dead Bytes)
 * ========================================================================= */

/*
 * Largest packet (header, body and every sub-block) the kernel decodes, the
 * smallest submit ring a queue can have; a larger drm_aurora_pkt_hdr.size_bytes
 * is refused with EINVAL.
 */
#define DRM_AURORA_MAX_PKT_BYTES	16384

enum drm_aurora_pkt_type {
	DRM_AURORA_PKT_NOP		= 0, /* Ring-wrap padding */
	DRM_AURORA_PKT_RENDER		= 1,
	DRM_AURORA_PKT_COMPUTE		= 2,
};

struct drm_aurora_pkt_hdr {
	__u16 type;			/* enum drm_aurora_pkt_type */
	__u16 flags;			/* Packet-specific flags or sub-block count */
	__u32 size_bytes;		/* Total packet size incl. header + TLV sub-blocks (8B aligned) */
};

enum drm_aurora_sub_type {
	DRM_AURORA_SUB_RESOURCES	= 1, /* M5 compute dispatch or render program storage */
	DRM_AURORA_SUB_TIMESTAMPS	= 2, /* Direct GPU BO VA timestamp writes */
	DRM_AURORA_SUB_RENDER_PROGRAMS_V2 = 3, /* M5 render program storage, version 2 */
	DRM_AURORA_SUB_ATTACHMENTS	= 4, /* Ranges a render's tile stores may write */
	DRM_AURORA_SUB_RAY_QUERY	= 5, /* Ray-query scratch and intersection tables */
};

struct drm_aurora_sub_hdr {
	__u16 type;			/* enum drm_aurora_sub_type */
	__u16 count;			/* Element count or subtype */
	__u32 size_bytes;		/* Total sub-block bytes incl. header (8B aligned) */
};

/* Shader program stage pair with native 64-bit resource spec (no _hi split!) */
struct drm_aurora_usc_stage {
	__u32 usc_offset;
	__u32 pad;
	__u64 rsrc_spec;
};

/*
 * Render flags each tier takes; any other is refused with EINVAL:
 * - PROCESS_EMPTY_TILES, DBIAS_IS_INT, FEW_PRIMITIVES and MESH_OUTPUT: every tier;
 * - SHADER_WRITES and WHOLE_ATTACHMENTS: HAL300;
 * - NO_VERTEX_CLUSTERING: Classic GPUs of generation 15 (M3 Pro), whose renders run
 *   vertex work on one cluster anyway.
 * VERTEX_SCRATCH is never taken (EOPNOTSUPP on Classic): the packet carries no vertex
 * helper program to set up the scratch.
 *
 * On Classic, a MESH_OUTPUT render never runs on the GPU beside a render of another VM. On
 * HAL200, MESH_OUTPUT renders run for one VM at a time, and another VM's compute waits for
 * them.
 */
enum drm_aurora_render_flags {
	DRM_AURORA_RENDER_PROCESS_EMPTY_TILES	= 1U << 0,
	DRM_AURORA_RENDER_DBIAS_IS_INT		= 1U << 1,
	DRM_AURORA_RENDER_FEW_PRIMITIVES	= 1U << 2,
	DRM_AURORA_RENDER_SHADER_WRITES		= 1U << 3,
	DRM_AURORA_RENDER_VERTEX_SCRATCH	= 1U << 4, /* A vertex-stage shader spills */
	DRM_AURORA_RENDER_NO_VERTEX_CLUSTERING	= 1U << 5,
	DRM_AURORA_RENDER_WHOLE_ATTACHMENTS	= 1U << 6, /* The render area is whole attachments */
	DRM_AURORA_RENDER_MESH_OUTPUT		= 1U << 7, /* The render contains mesh shading */
};

/**
 * Base render packet (immediately follows drm_aurora_pkt_hdr).
 * Optional TLV sub-blocks follow at offset sizeof(drm_aurora_pkt_hdr) + sizeof(drm_aurora_pkt_render).
 */
struct drm_aurora_pkt_render {
	/*
	 * 1: wait for the queue's previous render (or compute) before TA (or 3D)
	 * starts; 0: do not. With DRM_AURORA_FEAT_EXACT_RENDER_PRIOR,
	 * ta_prior_render and frag_prior_render also accept a 32-bit count
	 * back from this packet (2 names the penultimate render). A count
	 * past the start of the queue keeps the full wait. With
	 * DRM_AURORA_FEAT_EXACT_COMPUTE_PRIOR, ta_prior_compute and
	 * frag_prior_compute accept a 32-bit count back over earlier compute
	 * commands (a count past the start waits for none). Other values
	 * are refused with EINVAL.
	 */
	__u64 ta_prior_render;
	__u64 ta_prior_compute;
	__u64 frag_prior_render;
	__u64 frag_prior_compute;

	__u64 vdm_ctrl_stream_base;
	__u64 isp_scissor_base;
	__u64 isp_dbias_base;
	__u64 isp_oclqry_base;

	__u64 depth_base;
	__u64 depth_comp_base;
	__u64 stencil_base;
	__u64 stencil_comp_base;
	__u64 zls_ctrl;
	__u64 ppp_ctrl;
	__u64 ppp_multisamplectl;

	__u32 render_flags;		/* enum drm_aurora_render_flags */
	__u32 width_px;
	__u32 height_px;
	__u16 layers;
	__u16 samples;
	__u16 sample_size_bytes;
	__u8  utile_width_px;
	__u8  utile_height_px;
	__u32 isp_merge_upper_x;
	__u32 isp_merge_upper_y;
	__u32 isp_zls_pixels;
	__u32 depth_stride_bytes;
	__u32 depth_comp_stride_bytes;
	__u32 stencil_stride_bytes;
	__u32 stencil_comp_stride_bytes;
	__u32 depth_clear_value;
	/*
	 * ISP background-object value for the render. Bits 7:0 are the stencil
	 * clear value. If bits 31:8 are zero, the kernel uses 0x300 | bits 7:0;
	 * otherwise it passes the whole value to firmware unchanged.
	 */
	__u32 isp_bgobjvals;

	struct drm_aurora_usc_stage bg;
	struct drm_aurora_usc_stage eot;
	struct drm_aurora_usc_stage partial_bg;
	struct drm_aurora_usc_stage partial_eot;

	__u64 sampler_heap;		/* Optional (0 on bindless HAL300+) */
	__u32 sampler_count;
	__u32 pad_sampler;
};

/*
 * Compute flags each tier takes; any other is refused with EINVAL: USES_MATRIX and
 * VISIBLE_COMPLETION on HAL300, AS_BUILD on Classic and HAL200, NO_QUERY_ACCESS on every
 * tier. A command that builds acceleration structures (AS_BUILD) or traces rays
 * (DRM_AURORA_SUB_RAY_QUERY) gets a longer execution allowance from the GPU
 * watchdog, about ten seconds, and so do the commands submitted with it.
 */
enum drm_aurora_compute_flags {
	DRM_AURORA_COMPUTE_USES_MATRIX		= 1U << 0,
	DRM_AURORA_COMPUTE_VISIBLE_COMPLETION	= 1U << 1,
	DRM_AURORA_COMPUTE_AS_BUILD		= 1U << 2, /* Acceleration-structure build work */
	/* Reads and writes no query: the command may share its work state with the
	 * commands before it (DRM_AURORA_FEAT_COMPUTE_NO_QUERY_ACCESS). */
	DRM_AURORA_COMPUTE_NO_QUERY_ACCESS	= 1U << 3,
	/* Mutually exclusive scheduling hints with COMPUTE_PLACEMENT.
	 * AUTO leaves the estimate to the scheduler. LIGHT suggests a short
	 * dispatch, HEAVY one worth overlapping. No hint guarantees placement
	 * or changes the completion or visibility requirements.
	 */
	DRM_AURORA_COMPUTE_COST_AUTO		= 1U << 4,
	DRM_AURORA_COMPUTE_COST_LIGHT		= 1U << 5,
	DRM_AURORA_COMPUTE_COST_HEAVY		= 1U << 6,
};

/**
 * Base compute packet (immediately follows drm_aurora_pkt_hdr).
 *
 * prior_render names the render of the queue the command waits for, with every
 * render before it: n (1 to 2^32 - 1) is the n-th render before this packet in
 * the queue's ring order, 1 the render just before it; 0 waits for none. The
 * count runs over the packets the kernel took from the ring (a KICK's committed
 * packets, see struct drm_aurora_kick): packets a failed KICK left uncommitted,
 * which userspace overwrites, never count, and a KICK called again goes on
 * counting where it stopped. A count past the queue's first render waits for
 * none. Stock names the same render by its position in the ioctl
 * (drm_asahi_cmd_header.vdm_barrier, 0 for the renders of earlier ioctls): the
 * render at position k of an ioctl whose packet comes after p of its renders is
 * p - k + 1 back, and 0 is p + 1 back. Counting from the packet, the name
 * holds across a KICK that commits part of its packets.
 * With DRM_AURORA_FEAT_COMPUTE_RENDER_PRIOR; without it only 0 and 1 are taken.
 */
struct drm_aurora_pkt_compute {
	__u64 prior_render;		/* Renders back to the one waited for (0: none) */
	/* 0 waits for none, 1 for all earlier compute packets. With a
	 * COST flag, n up to 2^32 - 1 waits through the n-th earlier compute
	 * packet, counting committed packets as for prior_render above.
	 * Counting past the beginning waits for none.
	 */
	__u64 prior_compute;
	__u64 cdm_ctrl_stream_base;
	__u64 cdm_ctrl_stream_end;
	__u32 compute_flags;		/* enum drm_aurora_compute_flags */
	__u32 pad;
	__u64 sampler_heap;		/* Optional (0 on bindless HAL300+) */
	__u32 sampler_count;
	__u32 pad1;
};

/* --- TLV Sub-Block Payloads --- */

struct drm_aurora_sub_timestamps {
	__u64 ta_start_va;		/* 0 = unused */
	__u64 ta_end_va;
	__u64 frag_start_va;
	__u64 frag_end_va;
	__u64 compute_start_va;
	__u64 compute_end_va;
};

/*
 * DRM_AURORA_SUB_RESOURCES payload: an array the sub-block header's count long
 * (at least 1), of struct drm_aurora_compute_program on a DRM_AURORA_PKT_COMPUTE
 * packet of a device reporting DRM_AURORA_FEAT_COMPUTE_RESOURCES, and of struct
 * drm_aurora_render_program on a DRM_AURORA_PKT_RENDER packet of a device
 * reporting DRM_AURORA_FEAT_RENDER_RESOURCES.
 *
 * At most one per packet; the whole packet stays within DRM_AURORA_MAX_PKT_BYTES.
 * It describes that packet only: nothing carries over to the next one. Anything
 * else is refused with EINVAL; the sub-block on any other packet type or device
 * is refused with EOPNOTSUPP.
 */

/**
 * struct drm_aurora_compute_program - Storage of one linked compute dispatch.
 *
 * List each distinct dispatch profile of the compute packet's command stream.
 * The kernel evaluates every entry separately and combines their demands
 * before publishing the packet. All sizes are bytes. Mirrors
 * struct drm_asahi_compute_program, padded to 8 bytes.
 */
struct drm_aurora_compute_program {
	__u32 primary_bytes;		/* Per-thread primary storage */
	__u32 secondary_bytes;		/* Per-thread secondary storage */
	__u32 linked_bytes;		/* Additional primary storage after linking */
	__u32 minimum_primary_bytes;	/* Minimum primary storage across variants */
	__u32 threadgroup_bytes;	/* Storage shared by a workgroup */
	__u32 threads;			/* Invocations in a workgroup (> 0) */
	__u32 flags;			/* MBZ */
	__u32 pad;			/* MBZ */
};

/**
 * struct drm_aurora_render_program - Storage of one linked render program.
 *
 * List every vertex and fragment program the render runs, background and
 * end-of-tile programs included, and the render's tile storage as a fragment
 * entry. Sizes are bytes of the final linked program. The kernel evaluates each
 * entry separately and takes each stage's maximum demand. Mirrors struct
 * drm_asahi_render_program.
 */
struct drm_aurora_render_program {
	__u32 stage;			/* 0 vertex, 1 fragment */
	__u32 primary_bytes;		/* Per-thread primary storage after linking */
	__u32 secondary_bytes;		/* Per-thread secondary storage after linking */
	__u32 linked_bytes;		/* Additional primary storage from linked programs */
	__u32 minimum_primary_bytes;	/* Minimum primary storage across linked variants */
	__u32 auxiliary_count;		/* Fragment auxiliary entries; 0 for vertex */
	__u32 threadgroup_bytes;	/* Fragment threadgroup storage; 0 for vertex */
	__u32 imageblock_bytes;		/* Fragment imageblock storage; 0 for vertex */
	__u32 multisample_bytes;	/* Fragment multisample storage; 0 for vertex */
	__u32 flags;			/* MBZ */
};

/*
 * DRM_AURORA_SUB_RENDER_PROGRAMS_V2 payload: an array of struct
 * drm_aurora_render_program_v2, the sub-block header's count long (at least 1),
 * on a DRM_AURORA_PKT_RENDER packet of a device reporting
 * DRM_AURORA_FEAT_RENDER_RESOURCES_V2. At most one render program list per
 * packet, of either version; the rules of DRM_AURORA_SUB_RESOURCES apply.
 */

/* struct drm_aurora_render_program_v2 usage_flags (stock's DRM_ASAHI_RENDER_PROGRAM_*). */
enum drm_aurora_render_program_flags {
	/* The program is the render's mesh stage. */
	DRM_AURORA_RENDER_PROGRAM_MESH		= 1U << 1,
	/* The program is the render's object stage, which feeds its mesh stage. */
	DRM_AURORA_RENDER_PROGRAM_OBJECT	= 1U << 2,
	/* With OBJECT: the object stage is an API task stage, which writes a payload
	 * and child grid for the mesh stage. Requires DRM_AURORA_FEAT_TASK_MESH_STORAGE. */
	DRM_AURORA_RENDER_PROGRAM_TASK		= 1U << 3,
};

/**
 * struct drm_aurora_render_program_v2 - Storage of one linked render program,
 * version 2: version 1 and, for a mesh or object stage, its workgroup.
 *
 * A mesh or object program is a stage 0 (vertex) entry with threads set; it may
 * have threadgroup storage, and no auxiliary entries, imageblock or multisample
 * storage. Every other entry is a version 1 entry with threads and usage_flags 0.
 * MESH and OBJECT never go together.
 */
struct drm_aurora_render_program_v2 {
	struct drm_aurora_render_program legacy;
	__u32 threads;			/* Mesh or object workgroup invocations; 0 otherwise */
	__u32 usage_flags;		/* enum drm_aurora_render_program_flags */
};

/*
 * DRM_AURORA_SUB_ATTACHMENTS payload: an array the sub-block header's count long,
 * at least 1 and at most DRM_AURORA_MAX_ATTACHMENTS, of struct
 * drm_aurora_attachment, on a DRM_AURORA_PKT_RENDER packet of a device reporting
 * DRM_AURORA_FEAT_RENDER_ATTACHMENTS.
 *
 * At most one per packet. It describes that packet only: a render without it
 * is ordered against no other render by its attachments. Anything else is
 * refused with EINVAL; the sub-block on any other packet type or device is
 * refused with EOPNOTSUPP.
 */
#define DRM_AURORA_MAX_ATTACHMENTS	16

/**
 * struct drm_aurora_attachment - A range a render's tile stores may write.
 *
 * Mirrors struct drm_asahi_attachment. A range may span several mappings and
 * the gaps between them: a coarser range only orders more.
 */
struct drm_aurora_attachment {
	__u64 pointer;			/* GPU VA of the range */
	__u64 size;			/* Bytes, non-zero; pointer + size does not wrap */
	__u32 pad;			/* MBZ */
	__u32 flags;			/* MBZ */
};

/*
 * DRM_AURORA_SUB_RAY_QUERY payload: struct drm_aurora_ray_query entries, the
 * sub-block header's count long: 1 on a DRM_AURORA_PKT_COMPUTE packet of a
 * device reporting DRM_AURORA_FEAT_COMPUTE_RAY_QUERY, 2 (vertex, then
 * fragment) on a DRM_AURORA_PKT_RENDER packet of a device reporting
 * DRM_AURORA_FEAT_RENDER_RAY_QUERY. At most one per packet; it describes that
 * packet only. An all-zero entry runs no ray queries. Malformed values are
 * refused with EINVAL; the sub-block on any other packet type or device is
 * refused with EOPNOTSUPP.
 */

/**
 * struct drm_aurora_ray_query - Ray-query state of a dispatch or render stage.
 *
 * Mirrors struct drm_asahi_render_ray_query_stage. A compute dispatch's is
 * stock's drm_asahi_cmd_compute scs_layout followed by the 48 bytes after its
 * prior_cdm (auxiliary is cdm_auxiliary_allocation, pad is reserved).
 */
struct drm_aurora_ray_query {
	/* Packed shader-context scratch layout: stack depth (bits 0:15), levels
	 * (16:23), cliques (24:31), user bytes (32:47), driver bytes (48:63). */
	__u64 scs_layout;
	/* HAL300 compute: per-USC pages of the scratch's auxiliary storage, 0 or
	 * 8..32. Render stage: the intersection table's auxiliary word, 0 or 8..32.
	 * Zero otherwise. */
	__u32 auxiliary;
	__u32 pad;			/* MBZ */
	__u64 intersection_pool;	/* 16 KiB aligned GPU VA of the table pool, 0 = none */
	__u64 intersection_pool_bytes;	/* Multiple of 16 KiB */
	__u32 intersection_first;	/* First 128-byte entry */
	__u32 intersection_count;	/* Entries, less than 2^18 */
	__u64 intersection_default_program;
	__u64 intersection_default_control;
};

/* =========================================================================
 * IOCTL Definitions
 * ========================================================================= */

/* Note: declared as an enum so Rust bindgen resolves all ioctl constants. */
enum {
	DRM_IOCTL_AURORA_GET_INFO =
		DRM_IOWR(DRM_COMMAND_BASE + DRM_AURORA_GET_INFO, struct drm_aurora_device_info),
	DRM_IOCTL_AURORA_GET_TIME =
		DRM_IOWR(DRM_COMMAND_BASE + DRM_AURORA_GET_TIME, struct drm_aurora_get_time),
	DRM_IOCTL_AURORA_VM_CREATE =
		DRM_IOWR(DRM_COMMAND_BASE + DRM_AURORA_VM_CREATE, struct drm_aurora_vm_create),
	DRM_IOCTL_AURORA_VM_DESTROY =
		DRM_IOW(DRM_COMMAND_BASE + DRM_AURORA_VM_DESTROY, struct drm_aurora_vm_destroy),
	DRM_IOCTL_AURORA_VM_BIND =
		DRM_IOW(DRM_COMMAND_BASE + DRM_AURORA_VM_BIND, struct drm_aurora_vm_bind),
	DRM_IOCTL_AURORA_GEM_CREATE =
		DRM_IOWR(DRM_COMMAND_BASE + DRM_AURORA_GEM_CREATE, struct drm_aurora_gem_create),
	DRM_IOCTL_AURORA_GEM_USERPTR =
		DRM_IOWR(DRM_COMMAND_BASE + DRM_AURORA_GEM_USERPTR, struct drm_aurora_gem_userptr),
	DRM_IOCTL_AURORA_GEM_MMAP_OFFSET =
		DRM_IOWR(DRM_COMMAND_BASE + DRM_AURORA_GEM_MMAP_OFFSET, struct drm_aurora_gem_mmap_offset),
	DRM_IOCTL_AURORA_QUEUE_CREATE =
		DRM_IOWR(DRM_COMMAND_BASE + DRM_AURORA_QUEUE_CREATE, struct drm_aurora_queue_create),
	DRM_IOCTL_AURORA_QUEUE_DESTROY =
		DRM_IOW(DRM_COMMAND_BASE + DRM_AURORA_QUEUE_DESTROY, struct drm_aurora_queue_destroy),
	DRM_IOCTL_AURORA_KICK =
		DRM_IOW(DRM_COMMAND_BASE + DRM_AURORA_KICK, struct drm_aurora_kick),
};

#if defined(__cplusplus)
}
#endif

#endif /* _AURORA_DRM_H_ */
