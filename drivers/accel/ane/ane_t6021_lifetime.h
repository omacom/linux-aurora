/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * H14 firmware allocation and program lifetime rules.
 *
 * Kept free of device access so the KUnit suite (ane_t6021_lifetime_test.c)
 * runs the same code as the driver. The caller serializes every function
 * here with the firmware command lock.
 *
 * The SHAREDMALLOC request classes, the slot reuse rule for the firmware
 * allocation table and the per-file program references follow the design of
 * omarchy-ane by Joshua Warren (MIT), adapted to this driver's opaque program
 * IDs and firmware restart.
 *
 * SHAREDMALLOC (channel 5) carries one request per 64-byte slot as three
 * words: header, size, mode. A slot with header bit 0 set is host-owned.
 *  - MALLOC: header 0, size in bytes, a 32-bit mode. The host answers with
 *    the buffer IOVA | 1 in the header and a table index in word 2.
 *  - FREE: header is the IOVA the firmware gives back (16 KiB aligned, so
 *    bit 0 is clear and the header is not 0), size and mode 0. The firmware
 *    has already dropped its mapping and waits for the answer without a
 *    timeout while it holds its shared-memory lock, so the host must answer
 *    every FREE: header 1, size and mode 0. The request can arrive after the
 *    command that caused it was acknowledged.
 *  - header 0 and size 0: nothing posted yet. The slot is read again on
 *    the next poll and the cursor does not move.
 *
 * A program is shared by every file that loaded byte-identical sections and
 * outlives the firmware instance it was loaded into. It owns a kernel copy of
 * its sections, made at PROG_LOAD, and the firmware only ever reads that
 * copy. Each file holds one reference per program it loaded, by an opaque
 * kernel ID that never changes.
 * Whether the program is in the firmware right now (resident) is separate:
 *
 *  - When the last file holding a program closes, it is unloaded:
 *    TERMINATE_PROCESS (0x203) for its process, then DESTROY_PROGRAM (0x201).
 *  - The firmware's L2 spill pool holds eight 2 MiB buffers and grows on every
 *    CREATE_PROCESS. At most ANE_T6021_FW_RESIDENT_MAX programs are resident;
 *    before each LOAD the least recently used one a file still holds is
 *    unloaded to make room, and loaded again, with a new process, on its
 *    next use. Files see no change.
 *  - Only when every resident program is HELD (a load or unload whose outcome
 *    is unknown) is the firmware restarted, at an idle point. A restart drops
 *    every program from the firmware; the ones files hold load again on use.
 *  - A program whose TD stream opens or closes on the wrong task is refused at
 *    LOAD: such a program leaves the firmware unable to complete another
 *    command (see ane_t6021_td_flags_check()).
 *
 * A program whose load or unload failed is HELD: its buffers stay and its
 * slot is not reused until a verified firmware restart.
 */
#ifndef __ANE_T6021_LIFETIME_H__
#define __ANE_T6021_LIFETIME_H__

#include <asm/byteorder.h>
#include <crypto/sha2.h>
#include <linux/errno.h>
#include <linux/limits.h>
#include <linux/sizes.h>
#include <linux/string.h>
#include <linux/types.h>

/* ---- SHAREDMALLOC requests ---- */

enum ane_t6021_mring_kind {
	ANE_T6021_MRING_IDLE,		/* nothing posted in this slot */
	ANE_T6021_MRING_MALLOC,		/* allocate size bytes */
	ANE_T6021_MRING_FREE,		/* the firmware returns the IOVA in hdr */
	ANE_T6021_MRING_ANSWERED,	/* host-owned slot */
	ANE_T6021_MRING_BAD,		/* no request has this shape */
};

static inline enum ane_t6021_mring_kind
ane_t6021_mring_classify(u64 hdr, u64 size, u64 mode)
{
	if (hdr & 1)
		return ANE_T6021_MRING_ANSWERED;
	if (!hdr) {
		/* No size yet: not a request, look again later. */
		if (!size)
			return ANE_T6021_MRING_IDLE;
		return mode > U32_MAX ? ANE_T6021_MRING_BAD :
					ANE_T6021_MRING_MALLOC;
	}
	if (size || mode || hdr & (SZ_16K - 1))
		return ANE_T6021_MRING_BAD;
	return ANE_T6021_MRING_FREE;
}

/* ---- firmware allocation table ---- */

/* One buffer the firmware asked for. A slot is free when cpu is NULL. */
struct ane_legacy_buffer {
	void *cpu;
	dma_addr_t dma;
	size_t size;
};

/*
 * The slot a new buffer takes: the first free one below the high-water mark
 * @used, else @used itself while the table can grow below @cap, else -1.
 * Reusing freed slots keeps the table at the peak of live allocations
 * instead of growing with every allocation the firmware makes.
 */
static inline int ane_t6021_legtab_pick(const struct ane_legacy_buffer *t,
					u32 used, u32 cap)
{
	u32 i;

	for (i = 0; i < used; i++)
		if (!t[i].cpu)
			return i;
	return used < cap ? (int)used : -1;
}

/* The live slot holding @dma, never @keep (a buffer the driver itself uses). */
static inline int ane_t6021_legtab_find(const struct ane_legacy_buffer *t,
					u32 used, u64 dma,
					const struct ane_legacy_buffer *keep)
{
	u32 i;

	for (i = 0; i < used; i++)
		if (t[i].cpu && t[i].dma == dma && &t[i] != keep)
			return i;
	return -1;
}

/* ---- TD stream ---- */

#define ANE_T6021_SEC_TEXT	3	/* LOAD section id of the TD stream */

static inline u32 ane_t6021_le32(const u8 *p)
{
	return p[0] | p[1] << 8 | p[2] << 16 | (u32)p[3] << 24;
}

/*
 * Header word 2 of each TD block: 0x08 opens the program on its first task
 * and 0x22 closes it on its last, 0 between, 0x2a for a single task. Every
 * decoded Apple H14 program follows this. A program with 0x2a on every task
 * of several returned from its call and then left the firmware unable to
 * complete any further command until reboot (M2, 13.5 bia firmware), so such
 * a program is refused before the firmware sees it. Returns -EINVAL for a
 * stream that parses and breaks the rule, 0 otherwise (a stream that does
 * not parse is left to the firmware's own descriptor check).
 */
static inline int ane_t6021_td_flags_check(const u8 *p, size_t size)
{
	size_t cur;
	u32 w2, last = 0;
	long n = 0;

	if (size < 4)
		return 0;
	cur = (ane_t6021_le32(p) & 4) ? 0x30 : 0x10;
	while (cur < size) {
		u32 words;

		if (size - cur < 12)
			return 0;
		words = (p[cur + 2] | p[cur + 3] << 8) & 0x7ff;
		if (words < 3)
			return 0;
		w2 = ane_t6021_le32(p + cur + 8);
		if (n == 0 && w2 != 0x08 && w2 != 0x2a)
			return -EINVAL;
		if (n > 0 && last != (n == 1 ? 0x08 : 0))
			return -EINVAL;
		last = w2;
		cur += ((words << 2) + 0xf) & 0x3ff0;
		n++;
	}
	if (!n)
		return 0;
	return last == (n == 1 ? 0x2a : 0x22) ? 0 : -EINVAL;
}

/* ---- program table ---- */

/* The firmware table holds 256 programs; the 257th LOAD is refused. */
#define ANE_T6021_MAX_PROGRAMS	250
#define ANE_T6021_PROG_SECS	9
#define ANE_T6021_NO_ID		U32_MAX
/*
 * Programs resident in the firmware at once, each with at most one process.
 * The firmware's L2 spill pool holds eight 2 MiB EXPP buffers: every
 * CREATE_PROCESS grows it while it holds fewer than eight, whatever the
 * program, and a TERMINATE may shrink it again. Its program and process
 * tables are far larger (240 and 496 advertised). On the M2 a LOAD sent with
 * eight processes resident (9 baseline + 8 x 2 MiB allocations) never
 * completed, and the firmware has no static check that explains it. So no
 * LOAD or CREATE is sent while this many programs are resident, which keeps
 * one spill buffer per live process and stays below that observed state.
 */
#define ANE_T6021_FW_RESIDENT_MAX	8

#define ANE_T6021_CMD_DESTROY_PROGRAM	0x0201
#define ANE_T6021_CMD_TERMINATE_PROCESS	0x0203

enum ane_t6021_prog_state {
	ANE_T6021_PROG_FREE = 0,
	ANE_T6021_PROG_LIVE,	/* known; shared by the files that hold it */
	ANE_T6021_PROG_HELD,	/* load or unload uncertain: keep everything */
};

struct ane_t6021_prog {
	u8 digest[32];
	u32 prog_id;		/* opaque kernel ID, never reused */
	u32 proc_id;		/* opaque, ANE_T6021_NO_ID until a process is asked for */
	u32 fw_prog_id;		/* firmware wire IDs, only while resident */
	u32 fw_proc_id;
	u32 users;		/* files holding a reference */
	enum ane_t6021_prog_state state;
	bool resident;		/* LOADed into the current firmware instance */
	u64 last_use;
	/* The program's own kernel copy of each section, or NULL, and the
	 * IOVA and size its LOAD names for that section.
	 */
	void *sec[ANE_T6021_PROG_SECS];
	u64 sec_iova[ANE_T6021_PROG_SECS];
	u64 sec_size[ANE_T6021_PROG_SECS];
};

/*
 * The sections of a program while PROG_LOAD builds it, by slot (id - 1).
 * Each is a kernel copy no client can map and the engine maps read-only:
 * the cache key, the TD check and every LOAD of the program read the copy,
 * never the caller's buffer, so what was keyed and checked is what the
 * firmware reads. PROG_LOAD also keys a view of the caller's buffers (mem
 * the BOs) to find a program already loaded; that view is never loaded.
 */
struct ane_t6021_secs {
	void *mem[ANE_T6021_PROG_SECS];	/* driver allocation, NULL: no section */
	u8 *cpu[ANE_T6021_PROG_SECS];
	u64 iova[ANE_T6021_PROG_SECS];
	u64 size[ANE_T6021_PROG_SECS];
};

/* Copy @size bytes of the caller's section at @src into @cpu, the kernel
 * allocation @mem at @iova, and record it at @slot. @src is not read again.
 */
static inline void ane_t6021_secs_fill(struct ane_t6021_secs *s,
				       unsigned int slot, void *mem, u8 *cpu,
				       u64 iova, const u8 *src, u64 size)
{
	memcpy(cpu, src, size);
	s->mem[slot] = mem;
	s->cpu[slot] = cpu;
	s->iova[slot] = iova;
	s->size[slot] = size;
}

/*
 * The cache key of the copies: SHA-256 over each section's id, size and
 * bytes in slot order, so identical bytes give the same program. Returns
 * ane_t6021_td_flags_check() of the TD stream copy.
 */
static inline int ane_t6021_secs_key(const struct ane_t6021_secs *s,
				     u8 digest[SHA256_DIGEST_SIZE])
{
	struct sha256_ctx sha;
	unsigned int i;
	int td_flags = 0;

	sha256_init(&sha);
	for (i = 0; i < ANE_T6021_PROG_SECS; i++) {
		u64 hdr[2] = { i + 1, s->size[i] };

		if (!s->mem[i])
			continue;
		sha256_update(&sha, (const u8 *)hdr, sizeof(hdr));
		sha256_update(&sha, s->cpu[i], s->size[i]);
		if (i + 1 == ANE_T6021_SEC_TEXT)
			td_flags = ane_t6021_td_flags_check(s->cpu[i],
							    s->size[i]);
	}
	sha256_final(&sha, digest);
	return td_flags;
}

/* The program takes the copies; @s keeps none. */
static inline void ane_t6021_secs_give(struct ane_t6021_secs *s,
				       struct ane_t6021_prog *p)
{
	unsigned int i;

	for (i = 0; i < ANE_T6021_PROG_SECS; i++) {
		p->sec[i] = s->mem[i];
		p->sec_iova[i] = s->iova[i];
		p->sec_size[i] = s->size[i];
	}
	memset(s, 0, sizeof(*s));
}

/*
 * The section records of a LOAD_PROGRAM (0x200) into the zeroed command
 * @cmd: one 0x30-byte record per section at its identity slot from +0x08,
 * flags bit0 = 1, id at +0x04, iova at +0x18, size at +0x20. The same
 * records serve the first load and every reload.
 */
static inline void ane_t6021_load_records(u8 *cmd,
					  const struct ane_t6021_prog *p)
{
	unsigned int i;

	for (i = 0; i < ANE_T6021_PROG_SECS; i++) {
		u8 *rec = cmd + 0x8 + i * 0x30;

		if (!p->sec[i])
			continue;
		*(__le32 *)(rec + 0x00) = cpu_to_le32(1);
		*(__le32 *)(rec + 0x04) = cpu_to_le32(i + 1);
		*(__le64 *)(rec + 0x18) = cpu_to_le64(p->sec_iova[i]);
		*(__le64 *)(rec + 0x20) = cpu_to_le64(p->sec_size[i]);
	}
}

struct ane_t6021_progtab {
	struct ane_t6021_prog progs[ANE_T6021_MAX_PROGRAMS];
	unsigned int hi;	/* slots below this index may be in use */
	u32 gen;		/* bumped by every firmware restart */
	u64 clock;		/* last_use source */
	u32 restarts;		/* budget restarts, for diagnostics */
};

/* The program IDs one file holds a reference on. */
struct ane_t6021_fdprogs {
	u32 n;
	u32 ids[ANE_T6021_MAX_PROGRAMS];
};

struct ane_t6021_progtab_ops {
	/* Unload from the firmware; zero only when every command was acked. */
	int (*unload)(void *ctx, struct ane_t6021_prog *p);
	/* The firmware no longer reads the sections: free their copies. */
	void (*release)(void *ctx, struct ane_t6021_prog *p);
	/* LOAD the program again; on success set fw_prog_id. */
	int (*load)(void *ctx, struct ane_t6021_prog *p);
	/* CREATE_PROCESS; on success set fw_proc_id. */
	int (*create)(void *ctx, struct ane_t6021_prog *p);
	/* Cold-restart the firmware at an idle point. Zero only when the new
	 * instance is verified, in which case it has called
	 * ane_t6021_progtab_restarted().
	 */
	int (*restart)(void *ctx);
};

/* Only LIVE programs are ever found, so HELD and stale entries are unusable. */
static inline struct ane_t6021_prog *
ane_t6021_progtab_find(struct ane_t6021_progtab *t, const u8 *digest)
{
	unsigned int i;

	for (i = 0; i < t->hi; i++)
		if (t->progs[i].state == ANE_T6021_PROG_LIVE &&
		    !memcmp(t->progs[i].digest, digest, sizeof(t->progs[i].digest)))
			return &t->progs[i];
	return NULL;
}

static inline struct ane_t6021_prog *
ane_t6021_progtab_by_id(struct ane_t6021_progtab *t, u32 prog_id)
{
	unsigned int i;

	if (prog_id == ANE_T6021_NO_ID)
		return NULL;
	for (i = 0; i < t->hi; i++)
		if (t->progs[i].state == ANE_T6021_PROG_LIVE &&
		    t->progs[i].prog_id == prog_id)
			return &t->progs[i];
	return NULL;
}

/*
 * The LIVE or HELD program PROG_ID: what a file reference names. A file keeps
 * its reference across a HELD spell, so a restart can tell a held program
 * some file still uses from one it may free.
 */
static inline struct ane_t6021_prog *
ane_t6021_progtab_ref_by_id(struct ane_t6021_progtab *t, u32 prog_id)
{
	unsigned int i;

	if (prog_id == ANE_T6021_NO_ID)
		return NULL;
	for (i = 0; i < t->hi; i++)
		if (t->progs[i].state != ANE_T6021_PROG_FREE &&
		    t->progs[i].prog_id == prog_id)
			return &t->progs[i];
	return NULL;
}

/* Programs that hold firmware state now: resident, or HELD (uncertain). */
static inline unsigned int
ane_t6021_progtab_resident(const struct ane_t6021_progtab *t)
{
	unsigned int i, n = 0;

	for (i = 0; i < t->hi; i++)
		if (t->progs[i].state == ANE_T6021_PROG_HELD ||
		    (t->progs[i].state == ANE_T6021_PROG_LIVE &&
		     t->progs[i].resident))
			n++;
	return n;
}

/* The firmware can give a resident program back without a restart. */
static inline bool ane_t6021_prog_unloadable(const struct ane_t6021_prog *p)
{
	return p->state == ANE_T6021_PROG_LIVE && p->resident;
}

/*
 * Claim a slot for a program about to be loaded. It starts HELD so nothing
 * can find it, and it owns the section copies given to it before the LOAD is
 * sent: if the LOAD fails, the copies stay held with it. Make room in the
 * firmware before this: a restart frees unreferenced slots, this one too.
 */
static inline struct ane_t6021_prog *
ane_t6021_progtab_reserve(struct ane_t6021_progtab *t, const u8 *digest)
{
	struct ane_t6021_prog *p = NULL;
	unsigned int i;

	for (i = 0; i < t->hi; i++) {
		if (t->progs[i].state == ANE_T6021_PROG_FREE) {
			p = &t->progs[i];
			break;
		}
	}
	if (!p) {
		if (t->hi == ANE_T6021_MAX_PROGRAMS)
			return NULL;
		p = &t->progs[t->hi++];
	}
	memset(p, 0, sizeof(*p));
	memcpy(p->digest, digest, sizeof(p->digest));
	p->prog_id = ANE_T6021_NO_ID;
	p->proc_id = ANE_T6021_NO_ID;
	p->fw_prog_id = ANE_T6021_NO_ID;
	p->fw_proc_id = ANE_T6021_NO_ID;
	p->state = ANE_T6021_PROG_HELD;
	return p;
}

/* The firmware acknowledged the LOAD: publish the program. */
static inline void ane_t6021_progtab_commit(struct ane_t6021_progtab *t,
					    struct ane_t6021_prog *p,
					    u32 prog_id, u32 fw_prog_id)
{
	p->prog_id = prog_id;
	p->fw_prog_id = fw_prog_id;
	p->resident = true;
	p->last_use = ++t->clock;
	p->state = ANE_T6021_PROG_LIVE;
}

static inline bool ane_t6021_fdprogs_has(const struct ane_t6021_fdprogs *f,
					 u32 prog_id)
{
	u32 i;

	for (i = 0; i < f->n; i++)
		if (f->ids[i] == prog_id)
			return true;
	return false;
}

/* Forget IDs whose program is gone. */
static inline void ane_t6021_fdprogs_compact(struct ane_t6021_progtab *t,
					     struct ane_t6021_fdprogs *f)
{
	u32 i, n = 0;

	for (i = 0; i < f->n; i++)
		if (ane_t6021_progtab_ref_by_id(t, f->ids[i]))
			f->ids[n++] = f->ids[i];
	f->n = n;
}

/* True when the file can take one more program reference. */
static inline bool ane_t6021_fdprogs_room(struct ane_t6021_progtab *t,
					  struct ane_t6021_fdprogs *f)
{
	if (f->n < ANE_T6021_MAX_PROGRAMS)
		return true;
	ane_t6021_fdprogs_compact(t, f);
	return f->n < ANE_T6021_MAX_PROGRAMS;
}

/* The file takes one reference on a LIVE program, once per file. */
static inline int ane_t6021_fdprogs_ref(struct ane_t6021_progtab *t,
					struct ane_t6021_fdprogs *f,
					struct ane_t6021_prog *p)
{
	if (p->state != ANE_T6021_PROG_LIVE)
		return -ESTALE;
	if (ane_t6021_fdprogs_has(f, p->prog_id))
		return 0;
	if (!ane_t6021_fdprogs_room(t, f))
		return -ENOSPC;
	f->ids[f->n++] = p->prog_id;
	p->users++;
	return 0;
}

/*
 * The firmware commands of an unload: the process first, because destroying
 * a program that still has a process halts the firmware. @cmd returns zero
 * only for an acknowledged command. Nothing after a failure is sent.
 */
static inline int
ane_t6021_prog_unload_cmds(const struct ane_t6021_prog *p,
			   int (*cmd)(void *ctx, u16 opcode, u32 fw_prog,
				      u32 fw_proc),
			   void *ctx)
{
	int ret;

	if (p->fw_proc_id != ANE_T6021_NO_ID) {
		ret = cmd(ctx, ANE_T6021_CMD_TERMINATE_PROCESS, p->fw_prog_id,
			  p->fw_proc_id);
		if (ret)
			return ret;
	}
	return cmd(ctx, ANE_T6021_CMD_DESTROY_PROGRAM, p->fw_prog_id,
		   ANE_T6021_NO_ID);
}

static inline void ane_t6021_progtab_free(struct ane_t6021_prog *p,
					  const struct ane_t6021_progtab_ops *ops,
					  void *ctx)
{
	ops->release(ctx, p);
	memset(p, 0, sizeof(*p));
}

/*
 * Give a resident program back to the firmware. The program stays known
 * while a file holds it and is loaded again on its next use. A failed
 * unload marks it HELD, unless a restart during the unload already reset
 * the table. Returns zero when the program left the firmware.
 */
static inline int ane_t6021_progtab_evict(struct ane_t6021_progtab *t,
					  struct ane_t6021_prog *p,
					  const struct ane_t6021_progtab_ops *ops,
					  void *ctx)
{
	u32 gen = t->gen;
	int ret;

	if (!ane_t6021_prog_unloadable(p))
		return -EBUSY;
	ret = ops->unload(ctx, p);
	/* A restart during the unload already dropped every program. */
	if (t->gen != gen)
		return 0;
	if (ret) {
		p->state = ANE_T6021_PROG_HELD;
		return ret;
	}
	p->resident = false;
	p->fw_prog_id = ANE_T6021_NO_ID;
	p->fw_proc_id = ANE_T6021_NO_ID;
	if (!p->users)
		ane_t6021_progtab_free(p, ops, ctx);
	return 0;
}

/*
 * The file is closing: drop its references. A program whose last reference
 * this was is unloaded if resident and freed. A HELD one keeps its sections
 * until a verified restart frees it. Returns how many programs ended HELD.
 */
static inline unsigned int
ane_t6021_progtab_fd_close(struct ane_t6021_progtab *t,
			   struct ane_t6021_fdprogs *f,
			   const struct ane_t6021_progtab_ops *ops, void *ctx)
{
	unsigned int held = 0;
	u32 i;

	for (i = 0; i < f->n; i++) {
		struct ane_t6021_prog *p = ane_t6021_progtab_ref_by_id(t, f->ids[i]);

		if (!p || !p->users)
			continue;
		if (--p->users)
			continue;
		if (p->state == ANE_T6021_PROG_HELD)
			held++;
		else if (!p->resident)
			ane_t6021_progtab_free(p, ops, ctx);
		else if (ane_t6021_progtab_evict(t, p, ops, ctx) &&
			 p->state == ANE_T6021_PROG_HELD)
			held++;
	}
	f->n = 0;
	return held;
}

/* The resident program to give back for room, never @keep: an
 * unreferenced one first (none normally exist), then the least recently used.
 */
static inline struct ane_t6021_prog *
ane_t6021_progtab_victim(struct ane_t6021_progtab *t,
			 const struct ane_t6021_prog *keep)
{
	struct ane_t6021_prog *best = NULL;
	unsigned int i;

	for (i = 0; i < t->hi; i++) {
		struct ane_t6021_prog *p = &t->progs[i];

		if (p == keep || !ane_t6021_prog_unloadable(p))
			continue;
		if (!best || (!p->users && best->users) ||
		    (!p->users == !best->users && p->last_use < best->last_use))
			best = p;
	}
	return best;
}

/*
 * Make room for one more resident program by unloading the least recently
 * used one. Only when none can be unloaded (all HELD) is the firmware
 * restarted, which drops every resident program. @keep is never evicted.
 */
static inline int ane_t6021_progtab_make_room(struct ane_t6021_progtab *t,
					      const struct ane_t6021_prog *keep,
					      const struct ane_t6021_progtab_ops *ops,
					      void *ctx)
{
	unsigned int tries = ANE_T6021_FW_RESIDENT_MAX + 2;
	int ret;

	while (ane_t6021_progtab_resident(t) >= ANE_T6021_FW_RESIDENT_MAX) {
		struct ane_t6021_prog *v = ane_t6021_progtab_victim(t, keep);

		if (!tries--)
			return -EBUSY;
		if (v) {
			ret = ane_t6021_progtab_evict(t, v, ops, ctx);
		} else {
			ret = ops->restart(ctx);
			if (!ret)
				t->restarts++;
		}
		if (ret)
			return ret;
	}
	return 0;
}

/*
 * Put a LIVE program into the firmware, with a process when @proc. The
 * caller holds a file reference on it, so a restart on the way keeps it.
 */
static inline int ane_t6021_progtab_ensure(struct ane_t6021_progtab *t,
					   struct ane_t6021_prog *p, bool proc,
					   const struct ane_t6021_progtab_ops *ops,
					   void *ctx)
{
	int ret;

	if (p->state != ANE_T6021_PROG_LIVE || !p->users)
		return -ESTALE;
	if (!p->resident) {
		ret = ane_t6021_progtab_make_room(t, p, ops, ctx);
		if (ret)
			return ret;
		if (p->state != ANE_T6021_PROG_LIVE)
			return -ESTALE;
		p->fw_prog_id = ANE_T6021_NO_ID;
		p->fw_proc_id = ANE_T6021_NO_ID;
		ret = ops->load(ctx, p);
		/* Acked without an ID: the firmware may hold it after all. */
		if (ret == -EPROTO)
			p->state = ANE_T6021_PROG_HELD;
		if (ret)
			return ret;
		p->resident = true;
	}
	if (proc && p->fw_proc_id == ANE_T6021_NO_ID) {
		u32 gen = t->gen;

		ret = ops->create(ctx, p);
		if (ret == -EPROTO && t->gen == gen)
			p->state = ANE_T6021_PROG_HELD;
		if (ret)
			return ret;
		if (t->gen != gen || !p->resident)
			return -ESTALE;
	}
	p->last_use = ++t->clock;
	return 0;
}

/*
 * A verified firmware restart dropped every program and process. Programs
 * no file holds are freed; held ones become LIVE and non-resident, keep
 * their kernel IDs and section copies, and load again on next use.
 */
static inline void ane_t6021_progtab_restarted(struct ane_t6021_progtab *t,
					       const struct ane_t6021_progtab_ops *ops,
					       void *ctx)
{
	unsigned int i;

	for (i = 0; i < t->hi; i++) {
		struct ane_t6021_prog *p = &t->progs[i];

		if (p->state == ANE_T6021_PROG_FREE)
			continue;
		if (!p->users || p->prog_id == ANE_T6021_NO_ID) {
			ane_t6021_progtab_free(p, ops, ctx);
			continue;
		}
		p->state = ANE_T6021_PROG_LIVE;
		p->resident = false;
		p->fw_prog_id = ANE_T6021_NO_ID;
		p->fw_proc_id = ANE_T6021_NO_ID;
	}
	while (t->hi && t->progs[t->hi - 1].state == ANE_T6021_PROG_FREE)
		t->hi--;
	t->gen++;
}

/* Give back a reservation whose LOAD was never sent. */
static inline void ane_t6021_progtab_cancel(struct ane_t6021_prog *p,
					    const struct ane_t6021_progtab_ops *ops,
					    void *ctx)
{
	ane_t6021_progtab_free(p, ops, ctx);
}

struct ane_t6021_progtab_stats {
	unsigned int live, held, resident, cached;
};

static inline void ane_t6021_progtab_count(const struct ane_t6021_progtab *t,
					   struct ane_t6021_progtab_stats *s)
{
	unsigned int i;

	memset(s, 0, sizeof(*s));
	for (i = 0; i < t->hi; i++) {
		const struct ane_t6021_prog *p = &t->progs[i];

		if (p->state == ANE_T6021_PROG_HELD) {
			s->held++;
		} else if (p->state == ANE_T6021_PROG_LIVE) {
			s->live++;
			s->resident += p->resident;
			s->cached += p->resident && !p->users;
		}
	}
}

/* ---- firmware restart ---- */

/*
 * A cold restart of the H14 firmware. The ASC must be proven stopped
 * (CPU_STATUS STOPPED) before its power domains go off: on T8112 an idle
 * core reads 0x2c and a halted but running one 0x28, neither stopped. A
 * planned restart first asks the idle firmware to shut down (POWER_DOWN,
 * which never completes; its dispatch is seen instead) and waits for WFI.
 * After a command timeout the command worker is blocked and nothing can
 * overtake it, so only the RUN clear is tried. If STOPPED is not seen
 * nothing is powered off, and the caller keeps the instance quarantined
 * with every mapping and its power claim.
 *
 * A job that hangs the engine leaves the core busy: RUN clear never brings
 * STOPPED (halt returns ANE_T6021_ASC_BUSY). Only an unplanned stop may then
 * use the contain step, which replaces the STOPPED proof with a power-off of
 * the CPU and engine domains through the power-domain framework (children
 * first, the PMGR state machine doing each transition, address translation
 * kept on). It never asserts a reset: a power-state reset of the live CPU
 * domain resets the whole SoC. The power cycle that follows still has to
 * read every domain back off, and the cold CPU must read STOPPED again
 * before the firmware boots.
 */
#define ANE_T6021_ASC_BUSY	1	/* RUN clear, STOPPED never seen */

/*
 * Module parameters hung_stop and hung_settle_ms, shared by the T8112 and
 * H16 paths of ane_t6021.ko: whether a hung job's engine is powered off and
 * cold-booted (1) or kept quarantined until reboot (0), and the extra wait
 * before that power-off.
 */
extern unsigned int ane_t6021_hung_stop;
extern unsigned int ane_t6021_hung_settle_ms;

enum ane_t6021_restart_stage {
	ANE_T6021_RESTART_STOP,		/* failed before power removal */
	ANE_T6021_RESTART_CYCLE,	/* failed in the power cycle */
	ANE_T6021_RESTART_BOOT,		/* failed booting the new instance */
	ANE_T6021_RESTART_DONE,
};

struct ane_t6021_restart_ops {
	int (*power_down)(void *ctx);	/* POWER_DOWN taken by the firmware */
	int (*wait_idle)(void *ctx);	/* bounded wait for WFI */
	int (*halt)(void *ctx);		/* clear RUN, require STOPPED */
	int (*contain)(void *ctx);	/* optional: busy core, unplanned only */
	int (*power_cycle)(void *ctx);	/* domains verified off, then on */
	int (*boot)(void *ctx);		/* cold boot and handshake */
};

/* The stop boundary is shared by runtime recovery and system sleep.
 * The PM owner removes/restores power only after this returns success.
 */
static inline int ane_t6021_restart_stop(const struct ane_t6021_restart_ops *ops,
					 void *ctx, bool planned)
{
	int ret;

	if (planned) {
		ret = ops->power_down(ctx);
		if (!ret)
			ret = ops->wait_idle(ctx);
		if (ret)
			return ret;
	}
	ret = ops->halt(ctx);
	if (ret != ANE_T6021_ASC_BUSY)
		return ret;
	/* A planned stop of an idle instance that will not stop is not a hang. */
	if (planned || !ops->contain)
		return -ETIMEDOUT;
	ret = ops->contain(ctx);
	return ret == -EOPNOTSUPP ? -ETIMEDOUT : ret;
}

static inline int ane_t6021_restart_run(const struct ane_t6021_restart_ops *ops,
					void *ctx, bool planned,
					enum ane_t6021_restart_stage *stage)
{
	int ret;

	*stage = ANE_T6021_RESTART_STOP;
	ret = ane_t6021_restart_stop(ops, ctx, planned);
	if (ret)
		return ret;
	*stage = ANE_T6021_RESTART_CYCLE;
	ret = ops->power_cycle(ctx);
	if (ret)
		return ret;
	*stage = ANE_T6021_RESTART_BOOT;
	ret = ops->boot(ctx);
	if (ret)
		return ret;
	*stage = ANE_T6021_RESTART_DONE;
	return 0;
}

/*
 * CH_PROPERTY_WRITE body: three little-endian words after the command
 * header, on the command channel. The engine performance mode is one of
 * these properties: macOS writes it with value 1 once at every firmware
 * power-on, and with it the per-call overhead drops on the M2 (about 7 us
 * per call, 5 to 10 us per MobileNet ring). 1 is the only value written.
 */
#define ANE_T6021_PROP_CHANNEL_OFF	0x08	/* channel the property belongs to */
#define ANE_T6021_PROP_ID_OFF		0x0c	/* property id */
#define ANE_T6021_PROP_VALUE_OFF	0x10	/* new value */
#define ANE_T6021_PROP_WRITE_LEN	0x14	/* header + the three words */
#define ANE_T6021_PROP_CHANNEL_ENGINE	0	/* the engine-wide channel */
#define ANE_T6021_PROP_PERF_MODE	0x10aa	/* engine performance mode */
#define ANE_T6021_PERF_MODE_ON		1

/*
 * Fill @cmd (at least ANE_T6021_PROP_WRITE_LEN bytes, the header left to the
 * transport) with a property write and return its length.
 */
static inline size_t ane_t6021_prop_write(u8 *cmd, u32 channel, u32 prop,
					  u32 value)
{
	*(__le32 *)(cmd + ANE_T6021_PROP_CHANNEL_OFF) = cpu_to_le32(channel);
	*(__le32 *)(cmd + ANE_T6021_PROP_ID_OFF) = cpu_to_le32(prop);
	*(__le32 *)(cmd + ANE_T6021_PROP_VALUE_OFF) = cpu_to_le32(value);
	return ANE_T6021_PROP_WRITE_LEN;
}

static inline size_t ane_t6021_perf_mode_cmd(u8 *cmd)
{
	return ane_t6021_prop_write(cmd, ANE_T6021_PROP_CHANNEL_ENGINE,
				    ANE_T6021_PROP_PERF_MODE,
				    ANE_T6021_PERF_MODE_ON);
}

#endif /* __ANE_T6021_LIFETIME_H__ */
