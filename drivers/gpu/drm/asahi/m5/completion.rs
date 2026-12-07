// SPDX-License-Identifier: GPL-2.0-only OR MIT
//! Completion ownership for the bounded M5 TA/fragment pair.
//!
//! 25G76 GFX 0x17544 compares scheduler.completed with *scheduler.submitted;
//! 0x1763c unlinks the completed scheduler. The submitted total is host-owned,
//! not a firmware-decremented pending count. 0x17a68/0x17ae0 then write the
//! first stamp pointer and 0x17b98 publishes the corresponding event mask.

// Hardware SKSM kick timestamps are 40-bit counters (1..=(1<<40)-1), while
// the 32-bit event-machine completion stamp stores `(generation as u32) << 8`
// and wraps naturally modulo 2^24 (0 is a valid wrapped stamp when generation
// is a positive multiple of 2^24). Ring pointer progression stays monotonic
// across that 24-bit stamp wrap.
pub(crate) const MAX_GRAPHICS_GENERATION: u64 = (1u64 << 40) - 1;
pub(crate) const GRAPHICS_POINTER_COUNT: u32 = 0x500;

pub(crate) const fn graphics_pointer_head(generation: u64) -> u32 {
    ((1 + (generation % GRAPHICS_POINTER_COUNT as u64) * 3)
        % GRAPHICS_POINTER_COUNT as u64) as u32
}

/// Diagnostic seed offset so generations 1..=6 immediately exercise the
/// 24-bit stamp wrap: 0xffff_fd00 -> 0xffff_fe00 -> 0xffff_ff00 -> 0x0000_0000
/// -> 0x0000_0100 -> 0x0000_0200 (DO NOT MERGE).
const STAMP_WRAP_TEST_OFFSET: u64 = 0x00ff_fffc;

/// Completion stamp value written by firmware into the queue's stamp word.
/// Low byte is reserved (0); upper 24 bits wrap naturally modulo 2^24.
pub(crate) const fn graphics_stamp_value(generation: u64) -> u32 {
    (generation.wrapping_add(STAMP_WRAP_TEST_OFFSET) as u32).wrapping_shl(8)
}

#[derive(Debug, Copy, Clone, Default, PartialEq, Eq)]
pub(crate) struct M5GraphicsCompletion {
    pub(crate) submitted: u32,
    pub(crate) completed: u32,
    pub(crate) linked: u32,
    pub(crate) list: [u64; 2],
    pub(crate) stamps: [u32; 2],
    pub(crate) signalled: u128,
}

/// The same native scheduler retirement contract for one compute record.
#[derive(Debug, Copy, Clone, Default, PartialEq, Eq)]
pub(crate) struct M5ComputeCompletion {
    pub(crate) submitted: u32,
    pub(crate) completed: u32,
    pub(crate) linked: u32,
    pub(crate) list: [u64; 2],
    pub(crate) stamp: u32,
    pub(crate) signalled: u128,
}

impl M5ComputeCompletion {
    pub(crate) fn complete_at(self, list_address: u64, queue_id: u8, stamp: u32) -> bool {
        list_address != 0 && queue_id < 128 && stamp & 0xff == 0
            && self.submitted == 1 && self.completed == 1 && self.linked == 0
            && self.list == [0, list_address] && self.stamp == stamp
            && self.signalled & (1u128 << queue_id) != 0
    }
}

impl M5GraphicsCompletion {

    pub(crate) fn pair_complete_at(self, list_address: u64, stamp: u32) -> bool {
        list_address != 0
            && stamp & 0xff == 0
            && self.submitted == 2
            && self.completed == self.submitted
            && self.linked == 0
            && self.list == [0, list_address]
            && self.stamps == [stamp; 2]
            && self.signalled & 0xc00 == 0xc00
    }
}

const _: () = {
    assert!(graphics_pointer_head(0) == 1);
    assert!(graphics_pointer_head(1) == 4);
    assert!(graphics_pointer_head(0x00ff_ffff) == 0x2fe);
    assert!(graphics_pointer_head(0x0100_0000) == 0x301);
    assert!(graphics_pointer_head(0x0100_0001) == 0x304);
    assert!((graphics_pointer_head(0x00ff_ffff) + 3) % GRAPHICS_POINTER_COUNT
        == graphics_pointer_head(0x0100_0000));
    assert!((graphics_pointer_head(u32::MAX as u64) + 3) % GRAPHICS_POINTER_COUNT
        == graphics_pointer_head(u32::MAX as u64 + 1));
    assert!((graphics_pointer_head(MAX_GRAPHICS_GENERATION - 1) + 3) % GRAPHICS_POINTER_COUNT
        == graphics_pointer_head(MAX_GRAPHICS_GENERATION));
    assert!(graphics_stamp_value(1) == 0xffff_fd00);
    assert!(graphics_stamp_value(3) == 0xffff_ff00);
    assert!(graphics_stamp_value(4) == 0);
    assert!(graphics_stamp_value(5) == 0x100);
};

#[kernel::macros::kunit_tests(asahi_m5_completion)]
mod tests {
    use super::*;

    #[test]
    fn wrapped_zero_stamp_retires_render_and_compute() {
        let wrapped = graphics_stamp_value(4);
        assert_eq!(wrapped, 0);

        let gfx = M5GraphicsCompletion {
            submitted: 2,
            completed: 2,
            linked: 0,
            list: [0, 0x1000],
            stamps: [wrapped; 2],
            signalled: 0xc00,
        };
        assert!(gfx.pair_complete_at(0x1000, wrapped));
        assert!(!gfx.pair_complete_at(0x1000, 1));

        let comp = M5ComputeCompletion {
            submitted: 1,
            completed: 1,
            linked: 0,
            list: [0, 0x2000],
            stamp: wrapped,
            signalled: 1u128 << 12,
        };
        assert!(comp.complete_at(0x2000, 12, wrapped));
        assert!(!comp.complete_at(0x2000, 12, 1));
    }
}

