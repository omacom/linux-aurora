// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Start-full render UMA pool backing (`2048`-page permanent base + `6 x 1024`-page
//! detachable pieces = `8192` pages / 32 MiB), 5 s idle shrink (`8192 -> 2048`) and the
//! free-list checks before it (pure functions).
//!
//! Only an idle VM holds a shrunk pool. Firmware owns the descriptor from its first
//! publication until another lease retires on the slot, which may be never, so a pool can't
//! grow once it is rendering: `Cache::prepare()` restores the full pool before it accepts a
//! render.
//!
//! Hardware layout (G16G / T8132 and shared `Placement::Base` on G15S / T6030, G15G / T8122):
//! - `state` is a 16384-entry u64 circular ring buffer (`0x20000` bytes).
//! - UMA descriptor `+0x1c` = 16384 (ring capacity), `+0x20` = consumer/head index (mod 16384),
//!   `+0x24` = producer/tail index (mod 16384), `+0x2c` = total seeded page count,
//!   `+0x48` = valid pool-table row words (`8 * rows`), `+0x54` = ASC completion count
//!   (advances by +2 per render alongside `submitted`).
//! - Hardware DUPM + PTC reserves consume `3 * 96 + 1024 = 1312` pages (5.125 MiB).
//! - A pool starts full at `8192` pages (`uma_manager::SEEDS`) so the first heavy render has full
//!   parameter-buffer headroom: smaller initial pools stalled the first render pair's `0x70` TA
//!   event. After [`IDLE_SHRINK_MS`] (5000 ms) of VM render quiescence, shrinking displaced base
//!   pools to `2048` pages returns 24 MiB per allocator.

/// Idle render quiescence delay in milliseconds before shrinking a full 32 MiB base render UMA
/// pool down to 8 MiB.
pub(crate) const IDLE_SHRINK_MS: u32 = 5000;

/// Permanent base backing for a shrinkable render UMA pool: 2048 x 4 KiB = 8 MiB (4 rows).
pub(crate) const BASE_PAGES: u32 = 2048;

/// Bytes in the permanent base backing (8 MiB).
pub(crate) const BASE_BYTES: usize = BASE_PAGES as usize * 0x1000;

/// Pages per 2 MiB `list` row (stride 64 bytes).
pub(crate) const ROW_PAGES: u32 = 512;

/// Pages per detachable UMA piece (4 MiB = 2 x 2 MiB `list` rows).
pub(crate) const PIECE_PAGES: u32 = 1024;

/// Bytes per detachable UMA piece (4 MiB).
pub(crate) const PIECE_BYTES: usize = PIECE_PAGES as usize * 0x1000;

/// Full qualified render UMA pool size: 8192 x 4 KiB = 32 MiB (`2048` base + `6 x 1024` pieces).
pub(crate) const FULL_PAGES: u32 = 8192;

/// Total 2 MiB `list` rows in a full 32 MiB render UMA pool (`0..16`).
pub(crate) const FULL_ROWS: usize = (FULL_PAGES / ROW_PAGES) as usize;

/// Number of 4 MiB detachable pieces above the 8 MiB base (`(8192 - 2048) / 1024 = 6`).
pub(crate) const DETACH_PIECES: usize = ((FULL_PAGES - BASE_PAGES) / PIECE_PAGES) as usize;

/// Ring capacity of `state` (`0x20000 / 8`), matching descriptor `+0x1c`.
pub(crate) const RING_CAPACITY: u32 = 16384;

/// Bitmask for circular ring indices modulo [`RING_CAPACITY`].
pub(crate) const RING_MASK: u32 = RING_CAPACITY - 1;

/// Minimum hardware reserves: 3 engines x 96 PTC max + 1024 DUPM self reserve = 1312 pages.
#[allow(dead_code)]
pub(crate) const HW_RESERVE_PAGES: u32 = 3 * 96 + 1024;

/// Number of free pages currently queued in the circular `state` ring: `(w24 - w20) & 0x3fff`.
pub(crate) const fn ring_free(w20: u32, w24: u32) -> u32 {
    w24.wrapping_sub(w20) & RING_MASK
}

/// Whole-descriptor quiescence check across all prepared/published renders on the VM.
pub(crate) const fn is_quiescent(submitted: u64, completed: u64, render_out: u32) -> bool {
    submitted == completed && render_out == 0
}

/// Whether the VM has been render-idle for at least `ms` milliseconds.
pub(crate) const fn idle_long(since: u64, now: u64, ms: u32) -> bool {
    ms != 0 && since != 0 && now >= since && now - since >= ms as u64 * 1_000_000
}

/// Remaining milliseconds before `idle_long(since, now, ms)` becomes true (0 if already due).
pub(crate) const fn remaining_idle_ms(since: u64, now: u64, ms: u32) -> u32 {
    if ms == 0 || since == 0 {
        return ms;
    }
    let need_ns = ms as u64 * 1_000_000;
    let elapsed = now.saturating_sub(since);
    if elapsed >= need_ns {
        0
    } else {
        let rem_ns = need_ns - elapsed;
        let rem_ms = rem_ns.div_ceil(1_000_000);
        if rem_ms > u32::MAX as u64 {
            u32::MAX
        } else {
            rem_ms as u32
        }
    }
}

/// Whether every page of a full pool is back in the circular `state` ring, so the pool may shrink
/// to [`BASE_PAGES`].
pub(crate) const fn can_shrink(w20: u32, w24: u32, w2c: u32) -> bool {
    w20 < RING_CAPACITY
        && w24 < RING_CAPACITY
        && w2c == FULL_PAGES
        && ring_free(w20, w24) == FULL_PAGES
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn geometry_constants_match_m4_hardware() {
        assert_eq!(IDLE_SHRINK_MS, 5000);
        assert_eq!(BASE_PAGES, 2048);
        assert_eq!(BASE_BYTES, 8 * 1024 * 1024);
        assert_eq!(PIECE_PAGES, 1024);
        assert_eq!(PIECE_BYTES, 4 * 1024 * 1024);
        assert_eq!(ROW_PAGES, 512);
        assert_eq!(FULL_PAGES, 8192);
        assert_eq!(FULL_ROWS, 16);
        assert_eq!(DETACH_PIECES, 6);
        assert_eq!(
            BASE_PAGES + DETACH_PIECES as u32 * PIECE_PAGES,
            FULL_PAGES
        );
        assert_eq!(RING_CAPACITY, 16384);
        assert_eq!(RING_MASK, 0x3fff);
        assert_eq!(HW_RESERVE_PAGES, 1312);
        assert!(BASE_PAGES > HW_RESERVE_PAGES);
    }

    #[test]
    fn idle_timing_and_remaining_ms() {
        assert!(!idle_long(0, 10_000_000_000, 5000));
        assert!(!idle_long(1_000_000_000, 10_000_000_000, 0));
        assert!(!idle_long(1_000_000_000, 5_999_999_999, 5000));
        assert!(idle_long(1_000_000_000, 6_000_000_000, 5000));
        assert_eq!(remaining_idle_ms(1_000_000_000, 3_500_000_000, 5000), 2500);
        assert_eq!(remaining_idle_ms(1_000_000_000, 6_000_000_000, 5000), 0);
        assert_eq!(remaining_idle_ms(0, 6_000_000_000, 5000), 5000);
    }

    #[test]
    fn can_shrink_needs_every_page_of_a_full_pool_in_the_ring() {
        assert!(can_shrink(0, 8192, 8192));
        assert!(can_shrink(12000, (12000 + 8192) & RING_MASK, 8192));
        assert!(!can_shrink(0, 2048, 2048));
        assert!(!can_shrink(0, 8191, 8192));
        assert!(!can_shrink(0, 8192, 8000));
        assert!(!can_shrink(16384, 8192, 8192));
        assert!(!can_shrink(0, 16384, 8192));
    }

    #[test]
    fn quiescence_needs_every_prepared_render_retired() {
        assert!(is_quiescent(18, 18, 0));
        assert!(!is_quiescent(18, 16, 0));
        assert!(!is_quiescent(18, 18, 1));
    }
}
