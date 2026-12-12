/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef __ANE_MEM_H__
#define __ANE_MEM_H__

#include <linux/mm.h>
#include <linux/sizes.h>
#include <linux/types.h>

/*
 * System memory reserve kept free/reclaimable below ANE program, snapshot,
 * and BO allocations: 1/8 of RAM, capped at 2 GiB (e.g. ~1.89 GiB on a 16 GiB
 * laptop, 2 GiB on 32-128 GiB systems, 128 MiB in a 1 GiB VM).
 */
static inline u64 ane_mem_reserve_bytes(u64 total_bytes)
{
	return min_t(u64, total_bytes / 8, 2ULL * SZ_1G);
}

/*
 * Small allocations (< 1 MiB, e.g. 16 KiB t6021 BOs or control buffers) bypass
 * the reserve so normal desktop/browser usage below 2 GiB MemAvailable never
 * fails small ANE requests.
 */
#define ANE_MEM_HEADROOM_MIN_BYTES SZ_1M

static inline bool ane_mem_headroom_ok(u64 avail, u64 total_bytes, u64 bytes)
{
	u64 reserve;

	if (bytes < ANE_MEM_HEADROOM_MIN_BYTES)
		return true;

	reserve = ane_mem_reserve_bytes(total_bytes);
	return avail >= reserve && bytes <= avail - reserve;
}

/*
 * Check that allocating @bytes leaves at least ane_mem_reserve_bytes()
 * available in si_mem_available(), which excludes long-term DMA-pinned
 * file-LRU pages. Prevents ANE program/snapshot/BO loads from exhausting RAM
 * and pushing the desktop into zram/pagecache reclaim livelock.
 */
static inline bool ane_mem_has_headroom(u64 bytes)
{
	u64 total_bytes = (u64)totalram_pages() << PAGE_SHIFT;
	u64 avail = (u64)si_mem_available() << PAGE_SHIFT;

	return ane_mem_headroom_ok(avail, total_bytes, bytes);
}

#endif /* __ANE_MEM_H__ */
