/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _APPLE_AVE_RECOVERY_H_
#define _APPLE_AVE_RECOVERY_H_

#include <linux/bits.h>
#include <linux/errno.h>
#include <linux/iommu.h>
#include <linux/jiffies.h>
#include <linux/limits.h>
#include <linux/sizes.h>
#include <linux/types.h>

#define AVE_RECOVERY_ATTEMPTS	3
#define AVE_RECOVERY_WINDOW	(10 * 60 * HZ)

struct ave_recovery_history {
	unsigned long attempts[AVE_RECOVERY_ATTEMPTS];
	unsigned int next;
	unsigned int count;
};

/* A sliding window, including across jiffies wrap. Caller serialises access. */
static inline bool ave_recovery_allow(struct ave_recovery_history *h, unsigned long now)
{
	if (h->count == AVE_RECOVERY_ATTEMPTS &&
	    time_before(now, h->attempts[h->next] + AVE_RECOVERY_WINDOW))
		return false;
	h->attempts[h->next] = now;
	h->next = (h->next + 1) % AVE_RECOVERY_ATTEMPTS;
	if (h->count < AVE_RECOVERY_ATTEMPTS)
		h->count++;
	return true;
}

/* A session that ended cleanly proves the firmware works again. */
static inline void ave_recovery_reset(struct ave_recovery_history *h)
{
	h->next = 0;
	h->count = 0;
}

/*
 * The encoder may only run on a strict translating DMA domain: an unmap
 * invalidates the DART before the pages go back. A flush queue (DMA-FQ),
 * a bypass or no domain at all would let a late firmware write reach memory
 * the kernel has reused.
 */
static inline bool ave_domain_type_safe(unsigned int type)
{
	return type == IOMMU_DOMAIN_DMA;
}

/* A coprocessor-set BOOT_ARG: nonzero while it has power, zero after reset. */
static inline bool ave_witness_armed(u32 boot_arg)
{
	return boot_arg != 0;
}

/* T8110 DART register offsets and stream control bits, as the audit reads them */
#define AVE_DART_PARAMS4	0x0c
#define AVE_DART_PROTECT	0x200
#define AVE_DART_ENABLE		0xc00
#define AVE_DART_TCR(sid)	(0x1000 + 4 * (sid))
#define AVE_DART_TTBR(sid)	(0x1400 + 4 * (sid))

#define AVE_DART_TCR_TRANSLATE	0x001U
#define AVE_DART_TCR_BYPASS	0x002U
#define AVE_DART_TCR_BYPASS_DAPF	0x004U
#define AVE_DART_TCR_FOUR_LEVEL	0x008U
#define AVE_DART_TCR_REMAP_EN	0x080U
#define AVE_DART_TCR_REMAP	0xf00U
#define AVE_DART_TTBR_VALID	0x001U
#define AVE_DART_TTBR_ADDR_SHIFT	2
#define AVE_DART_TTBR_SHIFT		14

/* T8110 (APPLE_DART2) 16 KiB page-table entry bits. */
#define AVE_DART2_PGSHIFT		14
#define AVE_DART2_LEVEL_BITS		11
#define AVE_DART2_LEVEL_MASK		((1ULL << AVE_DART2_LEVEL_BITS) - 1)
#define AVE_DART2_PTE_VALID		BIT_ULL(0)
#define AVE_DART2_PTE_NO_CACHE		BIT_ULL(1)
#define AVE_DART2_PTE_NO_WRITE		BIT_ULL(2)
#define AVE_DART2_PTE_NO_READ		BIT_ULL(3)
#define AVE_DART2_PTE_ADDR_MASK		GENMASK_ULL(37, 10)
#define AVE_DART2_PTE_ADDR_SHIFT	4
#define AVE_DART2_PTE_SUBPAGE_END	GENMASK_ULL(51, 40)
#define AVE_DART2_PTE_SUBPAGE_START	GENMASK_ULL(63, 52)

enum ave_dart_stream {
	AVE_DART_STREAM_OFF,	/* no translation, no bypass: faults */
	AVE_DART_STREAM_OURS,	/* Linux's domain (or remapped onto it) */
	AVE_DART_STREAM_UNSAFE,	/* bypass, or tables that are not Linux's */
};

/*
 * The owning stream is a valid translating endpoint only when it translates
 * directly through a valid TTBR, with neither bypass nor remap set.
 */
static inline bool ave_dart_own_valid(u32 own_tcr, u32 own_ttbr)
{
	if (own_tcr & (AVE_DART_TCR_BYPASS | AVE_DART_TCR_BYPASS_DAPF |
		       AVE_DART_TCR_REMAP_EN))
		return false;
	return (own_tcr & AVE_DART_TCR_TRANSLATE) &&
	       (own_ttbr & AVE_DART_TTBR_VALID);
}

/*
 * Strict bank readiness: the owning stream must be SID 0 within the bank's
 * reported SID count and actively translating directly through a valid TTBR.
 */
static inline bool ave_dart_bank_ready(u32 sids, u32 own,
				       u32 own_tcr, u32 own_ttbr)
{
	return own == 0 && sids && ave_dart_own_valid(own_tcr, own_ttbr);
}

/* Attached SID mask must include SID 0 and stay strictly within @sids. */
static inline bool ave_dart_mask_in_range(u32 sids, u32 sid_mask)
{
	if (!(sid_mask & BIT(0)) || !sids)
		return false;
	if (sids >= 32)
		return true;
	return (sid_mask >> sids) == 0;
}

/* Every attached stream in @sid_mask must be enabled in hardware. */
static inline bool ave_dart_mask_enabled(u32 enabled, u32 sid_mask)
{
	return (enabled & sid_mask) == sid_mask;
}

/* Decode the physical address of a T8110 DART TTBR root table. */
static inline phys_addr_t ave_dart_ttbr_phys(u32 ttbr)
{
	return ((phys_addr_t)((ttbr & ~AVE_DART_TTBR_VALID) >>
			      AVE_DART_TTBR_ADDR_SHIFT)) <<
	       AVE_DART_TTBR_SHIFT;
}

/* Decode an APPLE_DART2 non-leaf table pointer PTE (16 KiB aligned, no stray bits). */
static inline bool ave_dart2_table_phys(u64 pte, phys_addr_t *phys)
{
	phys_addr_t addr;

	if (!(pte & AVE_DART2_PTE_VALID) ||
	    (pte & ~(AVE_DART2_PTE_ADDR_MASK | AVE_DART2_PTE_VALID)))
		return false;
	addr = (phys_addr_t)((pte & AVE_DART2_PTE_ADDR_MASK) <<
			     AVE_DART2_PTE_ADDR_SHIFT);
	if (!addr || !IS_ALIGNED(addr, SZ_16K))
		return false;
	*phys = addr;
	return true;
}

/*
 * Verify an APPLE_DART2 16 KiB leaf PTE: full-page subpage bounds, exact
 * physical backing, readable for instruction fetch or data read, and
 * write-protected (NO_WRITE set) for TEXT or writable (NO_WRITE clear) for
 * DATA.
 */
static inline bool ave_dart2_leaf_valid(u64 pte, phys_addr_t expected_phys,
					bool require_ro)
{
	phys_addr_t phys;

	if (!(pte & AVE_DART2_PTE_VALID))
		return false;
	if ((pte & AVE_DART2_PTE_SUBPAGE_START) != 0 ||
	    (pte & AVE_DART2_PTE_SUBPAGE_END) != AVE_DART2_PTE_SUBPAGE_END)
		return false;
	if (pte & AVE_DART2_PTE_NO_READ)
		return false;
	if (require_ro) {
		if (!(pte & AVE_DART2_PTE_NO_WRITE))
			return false;
	} else {
		if (pte & AVE_DART2_PTE_NO_WRITE)
			return false;
	}
	phys = (phys_addr_t)((pte & AVE_DART2_PTE_ADDR_MASK) <<
			     AVE_DART2_PTE_ADDR_SHIFT);
	return phys == expected_phys;
}

/*
 * Walk a live 3-level or 4-level APPLE_DART2 page table for every 16 KiB page
 * of [@iova, @iova + @size) and verify exact physical backing and effective
 * permissions (read-only/non-writable when @require_ro, read-write otherwise).
 */
static inline int ave_dart2_walk_segment(phys_addr_t root_phys,
					 bool four_level, u64 iova,
					 phys_addr_t phys, size_t size,
					 bool require_ro,
					 const u64 *(*map_tbl)(phys_addr_t, void *),
					 void (*unmap_tbl)(const u64 *, void *),
					 void *ctx)
{
	const u64 *root, *mid = NULL, *leaf = NULL;
	u64 cached_l1 = U64_MAX, cached_l2 = U64_MAX;
	int ret = 0;

	if (!root_phys || !IS_ALIGNED(root_phys, SZ_16K) || !size ||
	    !IS_ALIGNED(iova, SZ_16K) || !IS_ALIGNED(phys, SZ_16K) ||
	    !IS_ALIGNED(size, SZ_16K))
		return -EINVAL;
	if (iova > U64_MAX - size || phys > PHYS_ADDR_MAX - size)
		return -EINVAL;
	if (four_level) {
		if ((iova + size - 1) >>
		    (AVE_DART2_PGSHIFT + 3 * AVE_DART2_LEVEL_BITS))
			return -EPERM;
	} else {
		u64 shift = AVE_DART2_PGSHIFT + 2 * AVE_DART2_LEVEL_BITS;

		if ((iova >> shift) != ((iova + size - 1) >> shift))
			return -EPERM;
	}

	root = map_tbl(root_phys, ctx);
	if (!root)
		return -ENOMEM;

	for (size_t off = 0; off < size; off += SZ_16K) {
		u64 dva = iova + off;
		u64 idx_leaf = (dva >> AVE_DART2_PGSHIFT) &
			       AVE_DART2_LEVEL_MASK;
		u64 idx_l2 = (dva >> (AVE_DART2_PGSHIFT +
				      AVE_DART2_LEVEL_BITS)) &
			     AVE_DART2_LEVEL_MASK;
		phys_addr_t next_phys;

		if (four_level) {
			u64 idx_l1 = (dva >> (AVE_DART2_PGSHIFT +
					      2 * AVE_DART2_LEVEL_BITS)) &
				     AVE_DART2_LEVEL_MASK;

			if (idx_l1 != cached_l1) {
				if (leaf) {
					unmap_tbl(leaf, ctx);
					leaf = NULL;
					cached_l2 = U64_MAX;
				}
				if (mid) {
					unmap_tbl(mid, ctx);
					mid = NULL;
				}
				if (!ave_dart2_table_phys(READ_ONCE(root[idx_l1]),
							  &next_phys)) {
					ret = -EPERM;
					break;
				}
				mid = map_tbl(next_phys, ctx);
				if (!mid) {
					ret = -ENOMEM;
					break;
				}
				cached_l1 = idx_l1;
			}
			if (idx_l2 != cached_l2) {
				if (leaf) {
					unmap_tbl(leaf, ctx);
					leaf = NULL;
				}
				if (!ave_dart2_table_phys(READ_ONCE(mid[idx_l2]),
							  &next_phys)) {
					ret = -EPERM;
					break;
				}
				leaf = map_tbl(next_phys, ctx);
				if (!leaf) {
					ret = -ENOMEM;
					break;
				}
				cached_l2 = idx_l2;
			}
		} else {
			if (idx_l2 != cached_l2) {
				if (leaf) {
					unmap_tbl(leaf, ctx);
					leaf = NULL;
				}
				if (!ave_dart2_table_phys(READ_ONCE(root[idx_l2]),
							  &next_phys)) {
					ret = -EPERM;
					break;
				}
				leaf = map_tbl(next_phys, ctx);
				if (!leaf) {
					ret = -ENOMEM;
					break;
				}
				cached_l2 = idx_l2;
			}
		}

		if (!ave_dart2_leaf_valid(READ_ONCE(leaf[idx_leaf]),
					  phys + off, require_ro)) {
			ret = -EPERM;
			break;
		}
	}

	if (leaf)
		unmap_tbl(leaf, ctx);
	if (mid)
		unmap_tbl(mid, ctx);
	unmap_tbl(root, ctx);
	return ret;
}

/*
 * Reply freshness for slot reuse: before a previously used (client, slot) key
 * is reissued on a strict transport, a Complete drain barrier must have
 * settled all prior issues on that slot.
 */
static inline bool ave_slot_reuse_fresh(u64 issue_gen, u64 drained_gen)
{
	return !issue_gen || drained_gen >= issue_gen;
}

/* A busy slot may retire only if any earlier issue on that slot was drained. */
static inline bool ave_slot_reply_fresh(u64 issue_gen, u64 drained_gen)
{
	return issue_gen <= 1 || drained_gen >= issue_gen - 1;
}

/*
 * Bounded pending Complete reply routes: multiple sessions on one encoder may
 * have valid Complete requests in flight at once (for example via poll work or
 * drain) before replies arrive.
 */
#define AVE_IPC_COMPLETE_MAX	16

struct ave_reply_route {
	u64 client;
	u32 subtype;
};

struct ave_complete_pending {
	struct ave_reply_route routes[AVE_IPC_COMPLETE_MAX];
	u8 count;
};

static inline void ave_complete_pending_reset(struct ave_complete_pending *p)
{
	p->count = 0;
}

static inline bool
ave_complete_pending_full(const struct ave_complete_pending *p)
{
	return p->count >= AVE_IPC_COMPLETE_MAX;
}

static inline bool ave_complete_pending_push(struct ave_complete_pending *p,
					     u64 client, u32 subtype)
{
	if (ave_complete_pending_full(p))
		return false;
	p->routes[p->count].client = client;
	p->routes[p->count].subtype = subtype;
	p->count++;
	return true;
}

static inline bool ave_complete_pending_consume(struct ave_complete_pending *p,
						u64 client, u32 subtype)
{
	for (unsigned int i = 0; i < p->count; i++) {
		if (p->routes[i].client != client ||
		    p->routes[i].subtype != subtype)
			continue;
		p->count--;
		if (i < p->count)
			p->routes[i] = p->routes[p->count];
		return true;
	}
	return false;
}

/*
 * @own is the stream Linux attached, with @own_tcr/@own_ttbr read from the
 * same DART (or zeroed when @own is out of range). Any bypass is unsafe. A
 * single-hop remap is ours only from a distinct stream onto a valid @own
 * endpoint, without local translation/depth flags set. Direct translation is
 * ours only when @own is a valid endpoint and this stream matches @own's table
 * base and page-table depth (FOUR_LEVEL).
 */
static inline enum ave_dart_stream ave_dart_classify(u32 tcr, u32 ttbr,
						     bool is_own, u32 own,
						     u32 own_tcr, u32 own_ttbr)
{
	bool own_ok = ave_dart_own_valid(own_tcr, own_ttbr);

	if (tcr & (AVE_DART_TCR_BYPASS | AVE_DART_TCR_BYPASS_DAPF))
		return AVE_DART_STREAM_UNSAFE;
	if (tcr & AVE_DART_TCR_REMAP_EN) {
		u32 target = (tcr & AVE_DART_TCR_REMAP) >> 8;

		if (is_own || !own_ok ||
		    (tcr & (AVE_DART_TCR_TRANSLATE | AVE_DART_TCR_FOUR_LEVEL)))
			return AVE_DART_STREAM_UNSAFE;
		return target == own ? AVE_DART_STREAM_OURS :
				       AVE_DART_STREAM_UNSAFE;
	}
	if (!(tcr & AVE_DART_TCR_TRANSLATE))
		return AVE_DART_STREAM_OFF;
	if (!own_ok)
		return AVE_DART_STREAM_UNSAFE;
	if (ttbr != own_ttbr)
		return AVE_DART_STREAM_UNSAFE;
	if ((tcr & AVE_DART_TCR_FOUR_LEVEL) !=
	    (own_tcr & AVE_DART_TCR_FOUR_LEVEL))
		return AVE_DART_STREAM_UNSAFE;
	return AVE_DART_STREAM_OURS;
}

#endif
