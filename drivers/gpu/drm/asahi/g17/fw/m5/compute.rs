// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! M5 compute register programs. The operand and preemption layouts differ
//! from the other G17 profile; sharing a register count does not imply a shared
//! register program. M5 scratch has its own layout and two control writes.

use kernel::prelude::*;
use super::super::{kick::RegisterWrite, offset_va, work_key};
use super::initdata::Board;

pub(crate) const MAIN_COUNT: usize = 40;
pub(crate) const ALTERNATE_COUNT: usize = 4;
pub(crate) const PREEMPT_BYTES: usize = 0x4000;
pub(crate) const CHECKPOINTS: [u16; 4] = [37, 39, 39, 40];
/// G17P silicon compute checkpoints: 34 writes before the final `0x1a440`, then `0x0a599`.
pub(crate) const G17P_CHECKPOINTS: [u16; 4] = [34, 35, 35, 36];

/// A dispatch control word for `board`: above four clusters it carries the cluster-topology term,
/// `0x9c` in the form for the firmware feature the 27.0 profile leaves clear (`0x1c` is the
/// feature-set form). The term is an OR. Compute and render dispatch words both take it.
pub(crate) fn dispatch_control(board: &Board, base: u64) -> u64 {
    topology_dispatch_control(base, board.clusters)
}

/// [`dispatch_control`] for `clusters`.
pub(crate) const fn topology_dispatch_control(base: u64, clusters: u32) -> u64 {
    if clusters > 4 { base | 0x9c } else { base }
}

/// Dependency class of a pipelined compute dependency: the class the kick-queue encoder supplies
/// for compute work (tiling's is also 2, fragment's 3).
pub(crate) const COMPUTE_PIPELINED_DEPENDENCY: u8 = 2;

/// The completion class, which holds a kick until the kick it names has completed.
pub(crate) const COMPLETION_DEPENDENCY: u8 = 1;

/// Dependency class of an explicit dependency of a compute kick on `board`: the completion class
/// where explicit waits take it ([`Board::completion_inputs`]) and on the J813, where macOS 27.0
/// gives every dependency of every kick class 1, two bits each at kick+0x180 (0x01, 0x05, 0x15,
/// 0x55 for one to four), in its TA, 3D and compute kicks alike. Otherwise it is the pipelined
/// class.
pub(crate) fn explicit_dependency(board: &Board) -> u8 {
    if board.completion_inputs() || board.j813_forms() {
        COMPLETION_DEPENDENCY
    } else {
        COMPUTE_PIPELINED_DEPENDENCY
    }
}

/// Dependency class of a compute kick's implicit parent (the previous kick of its queue) on
/// `board`. With the counted forms ([`counted_forms`]) it is class 1, which holds the kick until
/// its parent has completed. On boards whose explicit waits take the completion class
/// ([`Board::completion_inputs`]), a parent the host has already retired (`parent_retired`) takes
/// the pipelined class instead: there is nothing left on that physical QID to hold for.
/// Otherwise it is the pipelined class, with which a kick may start while its parent still runs.
pub(crate) fn parent_dependency(board: &Board, parent_retired: bool) -> u8 {
    if !counted_forms(board) || (parent_retired && board.completion_inputs()) {
        COMPUTE_PIPELINED_DEPENDENCY
    } else {
        COMPLETION_DEPENDENCY
    }
}

/// Whether `board` spreads a logical compute queue across multiple physical compute channels
/// ([`Board::compute_channels`]) sharing one context, QoS slot, scheduler page, and work-state
/// table, each with its own dedicated compute pool. Each physical QID still holds a
/// completion-class implicit parent while its own prior kick is active, preventing two kicks
/// from overlapping on one QID's single preemption/operand/usage state; concurrency comes
/// strictly from independent kicks running across distinct sibling QIDs.
pub(crate) fn multi_channel(board: &Board) -> bool {
    board.compute_channels() > 1
}

/// Whether compute kicks on `board` count their completion ordinal and hold for their parent:
/// with the G17D forms, on boards whose explicit waits take the completion class
/// ([`Board::completion_inputs`]), as macOS encodes M5 Pro compute, and on the J813, whose
/// macOS 27.0 compute descriptors count it (+0xf70 runs 0x341c, 0x341d, ...).
pub(crate) fn counted_forms(board: &Board) -> bool {
    board.g17d_forms() || board.completion_inputs() || board.j813_forms()
}

/// The descriptor's completion identity and event metadata on `board`. macOS 27.0 on the J813
/// writes the same two values into every compute descriptor it kicks.
pub(crate) fn completion_forms(board: &Board) -> (u64, [u8; 16]) {
    if board.j813_forms() {
        (0x0400_0000_0000_0002, [0, 0, 0x55, 0x01, 0, 0, 0, 0, 0, 0, 0x85, 0, 0, 0, 0, 0])
    } else {
        (1, [0; 16])
    }
}

/// The completion ordinal of a compute command on `board`. With the counted forms
/// ([`counted_forms`]) it is the count of compute commands its hardware queue published before it
/// (zero for a new queue), wrapping as a u32; render commands count separately. Otherwise it is 0
/// on every kick.
pub(crate) fn completion_ordinal(board: &Board, published_before: u32) -> u32 {
    if counted_forms(board) { published_before } else { 0 }
}

/// Contexts per engine in the event space: a pool's event is 64 x its engine + its context.
const POOL_EVENT_CONTEXTS: u32 = 64;
/// The engine of a compute pool in the event space: the firmware's record of each compute pool
/// names engine 2 beside the pool's context.
const POOL_EVENT_ENGINE: u32 = 2;
/// The entry-signal gate: event 254, which the firmware clears in the kick a current-kick
/// notification names once it has handled that record.
const ENTRY_GATE_EVENT: u32 = 254;

/// The event mask of a compute kick of context `context_id` on `board`, published with its
/// current-kick notification. With the G17D forms ([`Board::g17d_forms`]) the kick waits on its
/// own context's pool event (64 x 2 + the context), which the firmware holds while it processes
/// that pool's dependencies, and on the entry-signal gate; a context of 64 or more is EINVAL.
/// On the J813 it is event 64 + the context, in word 1, without the gate, as macOS 27.0 kicks it
/// there (WindowServer's context 1 kicks with 0x2 in word 1 and nothing else). With the other
/// counted forms ([`counted_forms`]) it is the pool event alone. Otherwise it is the fixed
/// `[0, 0, 8, 0]` (event 131, context 3's pool event, without the gate).
pub(crate) fn kick_event_mask(board: &Board, context_id: u32) -> Result<[u64; 4]> {
    if board.j813_forms() {
        if context_id >= POOL_EVENT_CONTEXTS {
            return Err(EINVAL);
        }
        return Ok([0, 1u64 << context_id, 0, 0]);
    }
    if !counted_forms(board) {
        return Ok([0, 0, 8, 0]);
    }
    if context_id >= POOL_EVENT_CONTEXTS {
        return Err(EINVAL);
    }
    let mut mask = [0u64; 4];
    let pool = POOL_EVENT_ENGINE * POOL_EVENT_CONTEXTS + context_id;
    let events = [Some(pool), board.g17d_forms().then_some(ENTRY_GATE_EVENT)];
    for event in events.into_iter().flatten() {
        mask[(event / 64) as usize] |= 1 << (event % 64);
    }
    Ok(mask)
}

/// The descriptor words of a DRM compute kick that follow the part, not the command: the
/// preemption-state offset, the dispatch control base (before [`dispatch_control`]'s topology
/// term) and the auxiliary control's first write.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct KickTuple {
    pub(crate) preempt_state_offset: u32,
    pub(crate) dispatch_base: u64,
    pub(crate) auxiliary_control: u64,
}

/// The tuple of J714 compute.
pub(crate) const NORMAL_TUPLE: KickTuple =
    KickTuple { preempt_state_offset: 0x1b80, dispatch_base: 0x14c0_8a60, auxiliary_control: 1 };
/// The tuple the arithmetic qualification runs with on every part. The G17D runs DRM compute with
/// it: with [`NORMAL_TUPLE`] its kicks never complete.
pub(crate) const QUALIFIED_TUPLE: KickTuple =
    KickTuple { preempt_state_offset: 0x1480, dispatch_base: 0x10c0_8860, auxiliary_control: 0 };

/// The tuple macOS 27.0 kicks the J813's compute with: the qualified preemption-state offset and
/// auxiliary control with the normal dispatch base (0x1a4d0 = preempt + 0x1480, 0x1a458 =
/// 0x14c08a60, 0xa731 = 0 in every WindowServer compute descriptor).
pub(crate) const J813_TUPLE: KickTuple =
    KickTuple { preempt_state_offset: 0x1480, dispatch_base: 0x14c0_8a60, auxiliary_control: 0 };

/// The DRM compute tuple of `board` ([`Board::g17d_forms`], [`Board::g17p_regs`],
/// [`Board::j813_forms`]) for a kick whose parent takes class `parent_class`. Where explicit waits
/// take the completion class ([`Board::completion_inputs`]) it is macOS's M5 Pro form: the J714
/// preemption offset with the qualified dispatch base, and the auxiliary control set only when the
/// kick's parent is pipelined.
pub(crate) fn kick_tuple(board: &Board, parent_class: u8) -> KickTuple {
    if board.g17d_forms() || board.g17p_regs() {
        QUALIFIED_TUPLE
    } else if board.j813_forms() {
        J813_TUPLE
    } else if board.completion_inputs() {
        KickTuple {
            preempt_state_offset: NORMAL_TUPLE.preempt_state_offset,
            dispatch_base: QUALIFIED_TUPLE.dispatch_base,
            auxiliary_control: u64::from(parent_class == COMPUTE_PIPELINED_DEPENDENCY),
        }
    } else {
        NORMAL_TUPLE
    }
}

const _: () = {
    assert!(topology_dispatch_control(0x14c0_8a60, 8) == 0x14c0_8afc);
    assert!(topology_dispatch_control(0x10c0_8860, 8) == 0x10c0_88fc);
    assert!(topology_dispatch_control(0x14c0_8a60, 4) == 0x14c0_8a60);
};

/// The SCS scratch allocation. Pages are 4 KiB USC pool pages, independent
/// of the host's CPU page size. Layout sections and control registers are
/// specific to M5; the other G17 profile uses a different fixed region.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) struct ScratchRequest {
    layout: u64,
    driver_end: u32,
    pages: u16,
}

impl ScratchRequest {
    pub(crate) const NONE: Self = Self { layout: 0, driver_end: 0, pages: 0 };

    pub(crate) fn new(layout: u64) -> Result<Self> {
        let cliques = (layout >> 24) & 0xff;
        if cliques == 0 { return Ok(Self::NONE); }
        let depth = layout & 0xffff;
        let levels = (layout >> 16) & 0xff;
        let user = (layout >> 32) & 0xffff;
        let driver = layout >> 48;
        let threads = cliques * 32;
        // Four fixed sections followed by per-thread stacks, driver/user
        // payloads and per-level state. All inputs are bounded bitfields.
        let driver_end = 0x68000 + threads * (depth * 8 + driver);
        // The register naming the end of the driver section holds a 24-bit
        // byte offset. Reject truncation even if the total page count fits.
        if driver_end > 0xffffff { return Err(EINVAL); }
        let bytes = driver_end + threads * user
            + cliques * 256 * (levels + u64::from(levels > 1));
        let pages = (bytes + 0x1fff) >> 12;
        Ok(Self { layout, driver_end: driver_end as u32,
            pages: u16::try_from(pages).map_err(|_| EINVAL)? })
    }

    pub(crate) fn enabled(self) -> bool { self.pages != 0 }
    pub(crate) fn layout(self) -> u64 { self.layout }
    pub(crate) fn pages(self) -> u16 { self.pages }
    pub(crate) fn size_word(self) -> u64 {
        let pages = u64::from(self.pages);
        pages | (pages.div_ceil(256) << 16)
    }
    pub(crate) fn window_word(self) -> u64 {
        if self.enabled() { (1 << 24) | (((self.layout >> 24) & 0xff) << 16) }
        else { 0xff0000 }
    }
    pub(crate) fn stack_word(self) -> u64 {
        if self.enabled() { self.layout & 0xfff8 } else { 8 }
    }
    pub(crate) fn driver_word(self) -> u64 {
        if !self.enabled() { return 0; }
        let levels = (self.layout >> 16) & 0xff;
        u64::from(self.driver_end) | ((levels + u64::from(levels > 1)) << 24)
    }
    fn checkpoints(self) -> [u16; 4] {
        CHECKPOINTS.map(|count| count + if self.enabled() { 2 } else { 0 })
    }
    // The pool planner uses the larger Gen2 envelope. The register file
    // still needs the actual Gen1 section end and tail reservation.
    pub(crate) fn gen1(
        self,
        auxiliary: u32,
    ) -> Result<super::super::compute::ScratchRequest> {
        let native = super::super::compute::ScratchRequest::new(self.layout)?;
        // A clique count alone enables Gen2 storage but cannot enable Gen1
        // scratch without a payload. Gen1 also owns its tail reservation.
        if native.enabled() != self.enabled() || auxiliary != 0 {
            return Err(EINVAL);
        }
        Ok(native)
    }

    fn g17p_checkpoints(self) -> [u16; 4] {
        G17P_CHECKPOINTS.map(|count| count + u16::from(self.enabled()))
    }
}

/// Per-command intersection table bindings. The pool contains 128-byte
/// blocks of eight 16-byte program entries. Addresses are UAT user addresses;
/// ownership and readable ranges are checked by command validation.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) struct IntersectionTables {
    pub(crate) pool: u64,
    pub(crate) pool_bytes: u64,
    first: u32,
    count: u32,
    pub(crate) default_program: u64,
    default_control: u64,
}

impl IntersectionTables {
    pub(crate) const NONE: Self = Self {
        pool: 0, pool_bytes: 0, first: 0, count: 0,
        default_program: 0, default_control: 0,
    };

    pub(crate) fn new(pool: u64, pool_bytes: u64, first: u32, count: u32,
                      default_program: u64, default_control: u64) -> Result<Self> {
        if pool == 0 {
            if pool_bytes != 0 || first != 0 || count != 0
                || default_program != 0 || default_control != 0 {
                return Err(EINVAL);
            }
            return Ok(Self::NONE);
        }
        // Resource sizes are encoded in 16 KiB pages. Table lengths
        // have 18 block-count bits; truncating either field changes addressing.
        let end = pool.checked_add(pool_bytes).ok_or(EINVAL)?;
        let blocks_end = u64::from(first) + u64::from(count);
        let code = default_program & 0x0000_ffff_ffff_ffff;
        if pool & 0x3fff != 0 || pool_bytes == 0 || pool_bytes & 0x3fff != 0
            || end > (1u64 << 48) || (pool_bytes >> 14) >= (1u64 << 25)
            || count == 0 || count >= (1 << 18) || blocks_end * 128 > pool_bytes
            || code & 63 != 0
            || default_control & !0x0000_7fff_0000_3fff != 0
            || (code == 0 && (default_program != 0 || default_control != 0))
            || (code != 0 && default_control & (1u64 << 40) == 0) {
            return Err(EINVAL);
        }
        Ok(Self { pool, pool_bytes, first, count, default_program, default_control })
    }

    pub(crate) fn enabled(self) -> bool { self.pool != 0 }

    pub(crate) fn register_words(self, gen1: bool) -> Result<[u64; 6]> {
        if gen1 && self.enabled() {
            // Gen1 addresses the table directly and has a fixed pool window.
            return Ok(super::super::compute::IntersectionTables::new(
                self.pool, self.pool_bytes, self.first, self.count,
                self.default_program, self.default_control,
            )?.words());
        }
        Ok(self.words())
    }

    pub(crate) fn words(self) -> [u64; 6] {
        if !self.enabled() { return [0; 6]; }
        [self.pool + u64::from(self.first) * 128 | (1u64 << 51),
         0xc0000000 | (u64::from(self.count) << 7), self.pool,
         self.pool_bytes >> 14, self.default_program, self.default_control]
    }
}

/// Addresses and policy owned by a queued compute command.
pub(crate) struct RegisterArgs {
    pub(crate) matrix_ops: bool,
    pub(crate) scratch: ScratchRequest,
    pub(crate) intersection: IntersectionTables,
    /// Userspace's opaque auxiliary allocation word, independent of the SCS layout.
    pub(crate) auxiliary_allocation: u32,
    pub(crate) preempt_va: u64,
    pub(crate) cdm_va: u64,
    pub(crate) operand_va: u64,
    pub(crate) usage_va: u64,
    /// Private-memory pool slot, as named by the usage record.
    pub(crate) free_list_slot: u32,
    pub(crate) context_id: u16,
    pub(crate) work_state: u32,
    /// Packed predecessor/current object identifiers.
    pub(crate) object_ids: u64,
    /// Pool target and resource policy for the program's first resource-policy write.
    pub(crate) resource_policy: u64,
    /// Start of the four eight-byte state words in the preemption buffer.
    pub(crate) preempt_state_offset: u32,
    /// Size of one operand-state region; the program exchanges two regions.
    pub(crate) operand_region_bytes: u32,
    pub(crate) operand_aux_offset: u32,
    /// Size of the operand-state buffer at `operand_va`.
    pub(crate) operand_bytes: usize,
    pub(crate) resource_control: u64,
    pub(crate) dispatch_control: u64,
    pub(crate) auxiliary_control: u64,
    /// Emit the G17P silicon compute register program (no M5-only `0x0d4a1`, `0x1a141`, or
    /// `0x0a731`; single `0x17d9` scratch gate).
    pub(crate) g17p_regs: bool,
}

impl RegisterArgs {
    fn validate(&self) -> Result {
        if self.preempt_va & 0x3fff != 0 || self.operand_va & 0x3fff != 0
            || self.cdm_va & 7 != 0 || self.usage_va & 7 != 0 || self.context_id >= 64 {
            return Err(EINVAL);
        }
        offset_va(self.preempt_va, PREEMPT_BYTES as u64)?;
        offset_va(self.operand_va, self.operand_bytes as u64)?;
        if self.preempt_state_offset & 7 != 0
            || u64::from(self.preempt_state_offset) + 32 > PREEMPT_BYTES as u64
            || self.operand_region_bytes == 0 || self.operand_region_bytes & 0xfff != 0
            || u64::from(self.operand_region_bytes) * 2 + 0x808 > self.operand_bytes as u64
            || self.operand_aux_offset & 7 != 0
            || u64::from(self.operand_aux_offset) + 8 > self.operand_bytes as u64 {
            return Err(EINVAL);
        }
        Ok(())
    }
}

/// Construct the complete primary program before publishing its descriptor.
pub(crate) fn main(args: &RegisterArgs) -> Result<[RegisterWrite; MAIN_COUNT]> {
    args.validate()?;
    let preempt = args.preempt_va;
    let operand = args.operand_va;
    let ids = args.object_ids;
    let intersection = args.intersection.words();
    let state = u64::from(args.preempt_state_offset);
    let region = u64::from(args.operand_region_bytes);
    let key = work_key(args.context_id, args.work_state);
    Ok([
        RegisterWrite::new(0x1a510, preempt),
        RegisterWrite::new(0x1a420, args.cdm_va),
        RegisterWrite::new(0x1a4d0, offset_va(preempt, state)?),
        RegisterWrite::new(0x1a4d8, offset_va(preempt, state + 8)?),
        RegisterWrite::new(0x1a4e0, offset_va(preempt, state + 16)?),
        RegisterWrite::new(0x1a4e8, offset_va(preempt, state + 24)?),
        RegisterWrite::new(0x1a440, 0x154024201),
        RegisterWrite::new(0x0d4a1, args.resource_control),
        RegisterWrite::new(0x0d411, 0x200000001),
        RegisterWrite::new(0x0a599, args.resource_policy),
        RegisterWrite::new(0x1a458, args.dispatch_control),
        RegisterWrite::new(0x101d9, 0x1c),
        RegisterWrite::new(0x1a089, intersection[0]),
        RegisterWrite::new(0x1a091, intersection[1]),
        RegisterWrite::new(0x1a059, intersection[2]),
        RegisterWrite::new(0x1a061, intersection[3]),
        RegisterWrite::new(0x1a0b9, intersection[4]),
        RegisterWrite::new(0x1a0c1, intersection[5]),
        RegisterWrite::new(0x101d1, args.scratch.size_word()),
        RegisterWrite::new(0x0d479, u64::from(args.auxiliary_allocation)),
        RegisterWrite::new(0x1a0e9, args.scratch.stack_word()),
        RegisterWrite::new(0x1a141, args.scratch.driver_word()),
        RegisterWrite::new(0x107a1, args.scratch.window_word() | (u64::from(args.matrix_ops) << 25)),
        RegisterWrite::new(0x1a540, ids),
        RegisterWrite::new(0x014a9, ids),
        RegisterWrite::new(0x0a351, ids),
        RegisterWrite::new(0x0a731, args.auxiliary_control),
        RegisterWrite::new(0x10201, key),
        RegisterWrite::new(0x10428, key),
        RegisterWrite::new(0x14028, args.free_list_slot.into()),
        RegisterWrite::new(0x14070, args.usage_va | 1),
        RegisterWrite::new(0x10229, offset_va(operand, region * 2 + 0x800)?),
        RegisterWrite::new(0x140a8, offset_va(operand, args.operand_aux_offset.into())?),
        RegisterWrite::new(0x10099, offset_va(operand, region + 0x405)?),
        RegisterWrite::new(0x10091, offset_va(operand, region * 2 + 0x400)?),
        RegisterWrite::new(0x0a5c1, offset_va(operand, 5)?),
        RegisterWrite::new(0x0a5c9, offset_va(operand, region)?),
        RegisterWrite::new(0x0a731, 0),
        RegisterWrite::new(0x1a440, 0x154024209),
        RegisterWrite::new(0x0a599, 0x6000400020),
])
}

#[cfg(CONFIG_KUNIT)]
fn program(args: &RegisterArgs) -> Result<([RegisterWrite; MAIN_COUNT + 4], usize)> {
    let main = main(args)?;
    let mut writes = [RegisterWrite::new(0, 0); MAIN_COUNT + 4];
    let mut count = 0;
    if args.scratch.enabled() {
        writes[count] = RegisterWrite::new(0x17e1, 1);
        count += 1;
    }
    if args.matrix_ops {
        writes[count] = RegisterWrite::new(0x17f1, 1);
        count += 1;
    }
    for (index, register) in main.iter().enumerate() {
        if index == 33 {
            if args.scratch.enabled() {
                writes[count] = RegisterWrite::new(0x17d9, 1);
                count += 1;
            }
            if args.matrix_ops {
                writes[count] = RegisterWrite::new(0x17e9, 1);
                count += 1;
            }
        }
        writes[count] = *register;
        count += 1;
    }
    Ok((writes, count))
}

/// Operand-state exchange used by the alternate program.
pub(crate) fn alternate(args: &RegisterArgs) -> Result<[RegisterWrite; ALTERNATE_COUNT]> {
    args.validate()?;
    let operand = args.operand_va;
    let region = u64::from(args.operand_region_bytes);
    Ok([
        RegisterWrite::new(0x10099, offset_va(operand, 5)?),
        RegisterWrite::new(0x10091, offset_va(operand, region)?),
        RegisterWrite::new(0x0a5c1, offset_va(operand, region + 0x405)?),
        RegisterWrite::new(0x0a5c9, offset_va(operand, region * 2 + 0x400)?),
    ])
}

/// Register-array bindings in a compute kick. The first checkpoint follows
/// the initial operand-region write, before the second auxiliary-control write
/// (or before the final `0x1a440` write on G17P silicon).
pub(crate) fn bindings(
    descriptor_va: u64,
    scratch: ScratchRequest,
    matrix_ops: bool,
    g17p_regs: bool,
) -> Result<[Option<super::super::kick::RegisterArrayBinding>; 4]>
{
    use super::super::kick::RegisterArrayBinding;
    let first = if g17p_regs {
        scratch.g17p_checkpoints()[0]
    } else {
        scratch.checkpoints()[0] + if matrix_ops { 2 } else { 0 }
    };
    Ok([
        Some(RegisterArrayBinding::new(offset_va(descriptor_va, 0x40)?, first as u8)?),
        Some(RegisterArrayBinding::new(offset_va(descriptor_va, 0x760)?, ALTERNATE_COUNT as u8)?),
        None,
        None,
    ])
}

/// The fixed prefix of a compute descriptor. Storage beyond this prefix is
/// owned and initialized by the runtime allocation, not described here.
pub(crate) const DESCRIPTOR_PREFIX_BYTES: usize = 0x1000;

/// Per-command fields outside the two register programs. Fields whose bit
/// meanings are not established remain explicit opaque values.
pub(crate) struct DescriptorArgs {
    pub(crate) registers: RegisterArgs,
    pub(crate) descriptor_va: u64,
    pub(crate) submit_sequence: u64,
    pub(crate) work_state_va: u64,
    pub(crate) cdm_end_va: u64,
    pub(crate) stamp_va: [u64; 2],
    pub(crate) stamp_value: u32,
    pub(crate) qid: u32,
    /// Per-context compute channel index (0, 1, 2 for a multi-channel owner; 0 otherwise).
    pub(crate) channel_index: u32,
    pub(crate) kick_timestamp: u64,
    pub(crate) completion_ordinal: u32,
    pub(crate) status_va: [u64; 2],
    pub(crate) timestamp_va: [u64; 2],
    pub(crate) shared_control_va: u64,
    pub(crate) event_metadata: [u8; 16],
    pub(crate) usage_fw_va: u64,
    pub(crate) completion_identity: u64,
    /// The common 26A428 firmware's tail ([`Descriptor::tail`]).
    pub(crate) common26_tail: bool,
}

/// The M5 descriptor has a shorter reserved region before shared-control
/// state. Register-array offsets are shared with G17, tail offsets are not.
#[repr(C, packed)]
pub(crate) struct Descriptor {
    tag: u32,
    submit_sequence: u64,
    context_id: u32,
    work_state_va: u64,
    checkpoints: [u16; 4],
    reserved_20: [u8; 0x20],
    registers: super::super::kick::RegisterArray,
    alternate: super::super::kick::RegisterArray,
    reserved_e80: [u8; 0x58],
    preempt_va: u64,
    cdm_end_va: u64,
    reserved_ee8: [u8; 0x20],
    control: u64,
    reserved_f10: [u8; 0x10],
    predecessor_id: u32,
    reserved_f24: u32,
    unk_f28: u32,
    firmware_timestamps: [u64; 2],
    reserved_f3c: u32,
    stamp_va: [u64; 2],
    stamp_value: u32,
    qid: u32,
    channel_index: u32,
    reserved_f5c: u32,
    kick_timestamp: u64,
    current_id: u64,
    completion_ordinal: u32,
    reserved_f74: [u8; 8],
    status_va: [u64; 2],
    timestamp_va: [u64; 2],
    reserved_f9c: [u8; 0x10],
    /// From 0xfac: the shared-control pointer and its enable byte, the event metadata, the usage
    /// object and the completion identity, packed in that order. The common 26A428 firmware (the
    /// J813's) reads them [`COMMON26_TAIL_INSERT`] bytes later: it keeps a count at 0xfac of the
    /// shared-control bytes it is yet to account for, which it rounds up to eight, adds to the
    /// shared-control object's own total and clears (gfx 0x100c4..0x10110 use 0xfac, 0xfb2 and
    /// 0xfcb there, never 0xfc5 or 0xfcd).
    tail: [u8; DESCRIPTOR_PREFIX_BYTES - 0xfac],
}

/// The bytes the common 26A428 firmware inserts before a compute descriptor's tail.
const COMMON26_TAIL_INSERT: usize = 6;

static_assert!(size_of::<Descriptor>() == DESCRIPTOR_PREFIX_BYTES);
static_assert!(core::mem::offset_of!(Descriptor, registers) == 0x40);
static_assert!(core::mem::offset_of!(Descriptor, alternate) == 0x760);
static_assert!(core::mem::offset_of!(Descriptor, stamp_va) == 0xf40);
static_assert!(core::mem::offset_of!(Descriptor, completion_ordinal) == 0xf70);
static_assert!(core::mem::offset_of!(Descriptor, tail) == 0xfac);

// SAFETY: Every field consists only of integer values and their arrays.
unsafe impl Zeroable for Descriptor {}
// SAFETY: Every field consists only of integer values and their arrays, with no interior
// mutability and all bit patterns valid.
unsafe impl kernel::transmute::FromBytes for Descriptor {}

impl Descriptor {
    /// Fill the entire prefix; no address or register becomes visible before
    /// validation completes. The owner publishes only after this returns.
    pub(crate) fn write(&mut self, args: &DescriptorArgs) -> Result {
        self.populate::<true, false>(args)
    }

    /// Populate a prefix already cleared by `KernelObject::initialize`.
    /// The caller must provide all-zero storage so reserved bytes stay zero.
    pub(crate) fn write_zeroed(&mut self, args: &DescriptorArgs) -> Result {
        self.populate::<false, false>(args)
    }

    /// Populate a prefix in place in a ring slot that started zero-initialized and has only been
    /// written by earlier `Descriptor` publications or firmware execution.
    ///
    /// Overwrites every live field directly and clears only the bounded ranges that a prior
    /// publication or firmware execution may have dirtied (trailing main register slots,
    /// `firmware_timestamps`, and unused bytes of `tail`), avoiding a full 4 KiB clear and
    /// intermediate stack copies of the register programs.
    pub(crate) fn write_in_place(&mut self, args: &DescriptorArgs) -> Result {
        self.populate::<false, true>(args)
    }

    fn populate<const CLEAR_ALL: bool, const CLEAR_STALE: bool>(
        &mut self,
        args: &DescriptorArgs,
    ) -> Result {
        let r = &args.registers;
        if args.cdm_end_va < r.cdm_va || args.qid >= 128 {
            return Err(EINVAL);
        }
        r.validate()?;
        let main_va = offset_va(args.descriptor_va, 0x40)?;
        let alternate_va = offset_va(args.descriptor_va, 0x760)?;
        // Validate the kick's encodable addresses and every derived register address before
        // mutating storage.
        bindings(args.descriptor_va, r.scratch, r.matrix_ops, r.g17p_regs)?;

        let preempt = r.preempt_va;
        let state = u64::from(r.preempt_state_offset);
        let preempt_0 = offset_va(preempt, state)?;
        let preempt_8 = offset_va(preempt, state + 8)?;
        let preempt_16 = offset_va(preempt, state + 16)?;
        let preempt_24 = offset_va(preempt, state + 24)?;

        let operand = r.operand_va;
        let region = u64::from(r.operand_region_bytes);
        let operand_2r_800 = offset_va(operand, region * 2 + 0x800)?;
        let operand_aux = offset_va(operand, r.operand_aux_offset.into())?;
        let operand_r_405 = offset_va(operand, region + 0x405)?;
        let operand_2r_400 = offset_va(operand, region * 2 + 0x400)?;
        let operand_5 = offset_va(operand, 5)?;
        let operand_r = offset_va(operand, region)?;

        let intersection = r.intersection.register_words(r.g17p_regs)?;
        let native = if r.g17p_regs {
            Some(r.scratch.gen1(r.auxiliary_allocation)?)
        } else {
            None
        };
        if CLEAR_ALL {
            super::super::clear(self);
        }

        let ids = r.object_ids;
        let key = work_key(r.context_id, r.work_state);
        let scratch_enabled = r.scratch.enabled();

        self.tag = 3;
        self.submit_sequence = args.submit_sequence;
        self.context_id = r.context_id.into();
        self.work_state_va = args.work_state_va;
        self.checkpoints = if r.g17p_regs {
            r.scratch.g17p_checkpoints()
        } else {
            r.scratch
                .checkpoints()
                .map(|n| n + if r.matrix_ops { 2 } else { 0 })
        };

        let entries = &mut self.registers.entries;
        let mut count = 0usize;
        macro_rules! emit {
            ($reg:expr, $val:expr) => {{
                entries[count] = RegisterWrite::new($reg, $val);
                count += 1;
            }};
        }
        if let Some(scratch) = native {
            if scratch.enabled() {
                emit!(0x17d9, 1);
            }
            emit!(0x1a510, preempt);
            emit!(0x1a420, r.cdm_va);
            emit!(0x1a4d0, preempt_0);
            emit!(0x1a4d8, preempt_8);
            emit!(0x1a4e0, preempt_16);
            emit!(0x1a4e8, preempt_24);
            emit!(0x1a440, 0x154024201);
            emit!(0x1a458, r.dispatch_control);
            emit!(0x101d9, 0x1c);
            emit!(0x1a089, intersection[0]);
            emit!(0x1a091, intersection[1]);
            emit!(0x1a059, intersection[2]);
            emit!(0x1a061, intersection[3]);
            emit!(0x1a0b9, intersection[4]);
            emit!(0x1a0c1, intersection[5]);
            emit!(0x101d1, scratch.size_word());
            emit!(0x0d479, scratch.tail_word());
            emit!(0x1a0e9, scratch.stack_word());
            emit!(0x107a1, scratch.window_word());
            emit!(0x0a599, r.resource_policy);
            emit!(0x0d411, 0x200000001);
            emit!(0x1a540, ids);
            emit!(0x014a9, ids);
            emit!(0x0a351, ids);
            emit!(0x10201, key);
            emit!(0x10428, key);
            emit!(0x14028, r.free_list_slot.into());
            emit!(0x14070, r.usage_va | 1);
            emit!(0x10229, operand_2r_800);
            emit!(0x140a8, operand_aux);
            emit!(0x10099, operand_r_405);
            emit!(0x10091, operand_2r_400);
            emit!(0x0a5c1, operand_5);
            emit!(0x0a5c9, operand_r);
            emit!(0x1a440, 0x154024209);
            emit!(0x0a599, 0x6000400020);
        } else {
            if scratch_enabled {
                emit!(0x17e1, 1);
            }
            if r.matrix_ops {
                emit!(0x17f1, 1);
            }
            emit!(0x1a510, preempt);
            emit!(0x1a420, r.cdm_va);
            emit!(0x1a4d0, preempt_0);
            emit!(0x1a4d8, preempt_8);
            emit!(0x1a4e0, preempt_16);
            emit!(0x1a4e8, preempt_24);
            emit!(0x1a440, 0x154024201);
            emit!(0x0d4a1, r.resource_control);
            emit!(0x0d411, 0x200000001);
            emit!(0x0a599, r.resource_policy);
            emit!(0x1a458, r.dispatch_control);
            emit!(0x101d9, 0x1c);
            emit!(0x1a089, intersection[0]);
            emit!(0x1a091, intersection[1]);
            emit!(0x1a059, intersection[2]);
            emit!(0x1a061, intersection[3]);
            emit!(0x1a0b9, intersection[4]);
            emit!(0x1a0c1, intersection[5]);
            emit!(0x101d1, r.scratch.size_word());
            emit!(0x0d479, u64::from(r.auxiliary_allocation));
            emit!(0x1a0e9, r.scratch.stack_word());
            emit!(0x1a141, r.scratch.driver_word());
            emit!(0x107a1, r.scratch.window_word() | (u64::from(r.matrix_ops) << 25));
            emit!(0x1a540, ids);
            emit!(0x014a9, ids);
            emit!(0x0a351, ids);
            emit!(0x0a731, r.auxiliary_control);
            emit!(0x10201, key);
            emit!(0x10428, key);
            emit!(0x14028, r.free_list_slot.into());
            emit!(0x14070, r.usage_va | 1);
            emit!(0x10229, operand_2r_800);
            emit!(0x140a8, operand_aux);
            if scratch_enabled {
                emit!(0x17d9, 1);
            }
            if r.matrix_ops {
                emit!(0x17e9, 1);
            }
            emit!(0x10099, operand_r_405);
            emit!(0x10091, operand_2r_400);
            emit!(0x0a5c1, operand_5);
            emit!(0x0a5c9, operand_r);
            emit!(0x0a731, 0);
            emit!(0x1a440, 0x154024209);
            emit!(0x0a599, 0x6000400020);
        }
        if CLEAR_STALE {
            entries[count..MAIN_COUNT + 4].fill(RegisterWrite::new(0, 0));
        }
        self.registers.self_va = main_va;
        self.registers.size = count as u32;

        self.alternate.entries[0] = RegisterWrite::new(0x10099, operand_5);
        self.alternate.entries[1] = RegisterWrite::new(0x10091, operand_r);
        self.alternate.entries[2] = RegisterWrite::new(0x0a5c1, operand_r_405);
        self.alternate.entries[3] = RegisterWrite::new(0x0a5c9, operand_2r_400);
        self.alternate.self_va = alternate_va;
        self.alternate.size = ALTERNATE_COUNT as u32;

        self.preempt_va = preempt;
        self.cdm_end_va = args.cdm_end_va;
        self.control = 0x154024201;
        self.predecessor_id = (ids >> 32) as u32;
        self.unk_f28 = u32::MAX;
        if CLEAR_STALE {
            self.firmware_timestamps = [0; 2];
        }
        self.stamp_va = args.stamp_va;
        self.stamp_value = args.stamp_value;
        self.qid = args.qid;
        self.channel_index = args.channel_index;
        self.kick_timestamp = args.kick_timestamp;
        self.current_id = ids as u32 as u64;
        self.completion_ordinal = args.completion_ordinal;
        self.status_va = args.status_va;
        self.timestamp_va = args.timestamp_va;

        let start = if args.common26_tail { COMMON26_TAIL_INSERT } else { 0 };
        if CLEAR_STALE && start != 0 {
            self.tail[..start].fill(0);
        }
        let mut at = start;
        for field in [&args.shared_control_va.to_le_bytes()[..],
            &[u8::from(args.shared_control_va != 0)], &args.event_metadata,
            &args.usage_fw_va.to_le_bytes(), &args.completion_identity.to_le_bytes()]
        {
            self.tail[at..at + field.len()].copy_from_slice(field);
            at += field.len();
        }
        if CLEAR_STALE {
            self.tail[at..].fill(0);
        }
        Ok(())
    }
}

#[kunit_tests(asahi_g17_m5_compute_descriptor)]
mod tests {
    use super::*;

    fn zeroed_descriptor() -> KBox<Descriptor> {
        let mut desc = KBox::<Descriptor>::new_uninit(GFP_KERNEL).unwrap();
        // SAFETY: `Descriptor` implements `Zeroable` and all-zero bytes are valid.
        unsafe { core::ptr::write_bytes(desc.as_mut_ptr(), 0, 1) };
        // SAFETY: `desc` was zero-initialized above.
        unsafe { desc.assume_init() }
    }

    fn as_bytes(desc: &Descriptor) -> &[u8] {
        // SAFETY: `Descriptor` is `#[repr(C, packed)]` of integer fields with no padding.
        unsafe { core::slice::from_raw_parts((desc as *const Descriptor).cast(), size_of::<Descriptor>()) }
    }

    fn fixture(scratch_on: bool, matrix_ops: bool, common26_tail: bool, seq: u64) -> DescriptorArgs {
        let scratch = ScratchRequest::new(if scratch_on { (1 << 32) | (1 << 24) | 8 } else { 0 }).unwrap();
        let intersection = if scratch_on {
            IntersectionTables::new(0x10_0004_0000, 0x4000, 0, 4, 0, 0).unwrap()
        } else {
            IntersectionTables::NONE
        };
        DescriptorArgs {
            registers: RegisterArgs {
                matrix_ops,
                scratch,
                intersection,
                auxiliary_allocation: if scratch_on { 0x1234 } else { 0 },
                preempt_va: 0x10_0001_0000,
                cdm_va: 0x10_0002_0000,
                operand_va: 0x10_0008_0000,
                usage_va: 0x10_0006_0000,
                free_list_slot: (seq as u32) & 7,
                context_id: 3,
                work_state: seq as u32,
                object_ids: (seq << 32) | (seq + 1),
                resource_policy: 0x6000400020,
                preempt_state_offset: 0x40,
                operand_region_bytes: 0x1000,
                operand_aux_offset: 0x100,
                operand_bytes: 0x4000,
                resource_control: 0x100,
                dispatch_control: 0x14c0_8afc,
                auxiliary_control: u64::from(seq & 1),
                g17p_regs: false,
            },
            descriptor_va: 0x10_0010_0000,
            submit_sequence: seq,
            work_state_va: 0x10_0007_0000,
            cdm_end_va: 0x10_0002_0100,
            stamp_va: [0x10_0009_0000, 0x10_0009_0008],
            stamp_value: seq as u32 + 10,
            qid: 7,
            channel_index: (seq as u32) % 3,
            kick_timestamp: 0x100 + seq,
            completion_ordinal: seq as u32,
            status_va: [0x10_000a_0000, 0x10_000a_0008],
            timestamp_va: [0x10_000b_0000, 0x10_000b_0008],
            shared_control_va: if common26_tail { 0x10_000c_0000 } else { 0 },
            event_metadata: [seq as u8; 16],
            usage_fw_va: 0x10_0006_0000,
            completion_identity: 0x0400_0000_0000_0002,
            common26_tail,
        }
    }

    #[test]
    fn write_in_place_matches_write_zeroed_from_dirty_slot() {
        let mut reused = zeroed_descriptor();
        // Start with the widest possible slot (scratch + matrix_ops + common26_tail).
        reused.write_zeroed(&fixture(true, true, true, 1)).unwrap();

        let mut seq = 2u64;
        for scratch_on in [false, true] {
            for matrix_ops in [false, true] {
                for common26_tail in [false, true] {
                    // Simulate firmware writing timestamps and common26 tail counter bytes.
                    reused.firmware_timestamps = [0xdead_beef_cafe_0001, 0xdead_beef_cafe_0002];
                    reused.tail[..COMMON26_TAIL_INSERT].copy_from_slice(&[0x55; COMMON26_TAIL_INSERT]);

                    let args = fixture(scratch_on, matrix_ops, common26_tail, seq);
                    reused.write_in_place(&args).unwrap();

                    let mut fresh = zeroed_descriptor();
                    fresh.write_zeroed(&args).unwrap();
                    assert_eq!(as_bytes(&reused), as_bytes(&fresh));
                    seq += 1;
                }
            }
        }
    }

    #[test]
    fn write_in_place_matches_legacy_program_and_alternate() {
        for scratch_on in [false, true] {
            for matrix_ops in [false, true] {
                let args = fixture(scratch_on, matrix_ops, false, 7);
                let (expected_main, expected_count) = program(&args.registers).unwrap();
                let expected_alt = alternate(&args.registers).unwrap();

                let mut desc = zeroed_descriptor();
                desc.write_in_place(&args).unwrap();
                assert_eq!({ desc.registers.size }, expected_count as u32);
                for i in 0..expected_count {
                    assert_eq!({ desc.registers.entries[i].reg }, { expected_main[i].reg });
                    assert_eq!({ desc.registers.entries[i].value }, { expected_main[i].value });
                }
                assert_eq!({ desc.alternate.size }, ALTERNATE_COUNT as u32);
                for i in 0..ALTERNATE_COUNT {
                    assert_eq!({ desc.alternate.entries[i].reg }, { expected_alt[i].reg });
                    assert_eq!({ desc.alternate.entries[i].value }, { expected_alt[i].value });
                }
            }
        }
    }

    #[test]
    fn write_in_place_error_leaves_slot_untouched() {
        let mut desc = zeroed_descriptor();
        desc.write_zeroed(&fixture(true, false, false, 1)).unwrap();
        let before = {
            let mut copy = zeroed_descriptor();
            copy.write_zeroed(&fixture(true, false, false, 1)).unwrap();
            copy
        };

        let mut bad = fixture(false, false, false, 9);
        bad.qid = 128;
        assert!(desc.write_in_place(&bad).is_err());
        assert_eq!(as_bytes(&desc), as_bytes(&before));

        let mut bad2 = fixture(false, false, false, 10);
        bad2.registers.operand_va = 0x10_0008_0001; // unaligned
        assert!(desc.write_in_place(&bad2).is_err());
        assert_eq!(as_bytes(&desc), as_bytes(&before));

        let mut invalid = fixture(true, false, true, 5);
        invalid.registers.g17p_regs = true;
        invalid.registers.auxiliary_allocation = 16;
        assert!(desc.write_in_place(&invalid).is_err());
        assert_eq!(as_bytes(&desc), as_bytes(&before));
        invalid.registers.auxiliary_allocation = 0;
        invalid.registers.scratch = ScratchRequest::new((1 << 24) | 8).unwrap();
        assert!(desc.write_in_place(&invalid).is_err());
        assert_eq!(as_bytes(&desc), as_bytes(&before));
    }

    #[test]
    fn g17p_compute_program_omits_m5_only_registers_and_matches_in_place() {
        use super::super::initdata::{J700_26B123, J813_26B123};
        assert_eq!(kick_tuple(&J700_26B123, COMPLETION_DEPENDENCY), QUALIFIED_TUPLE);
        assert_eq!(kick_tuple(&J813_26B123, COMPLETION_DEPENDENCY), J813_TUPLE);

        let mut reused = zeroed_descriptor();
        reused.write_zeroed(&fixture(true, true, true, 1)).unwrap();

        for scratch_on in [false, true] {
            let mut args = fixture(scratch_on, false, true, 5);
            args.registers.g17p_regs = true;
            args.registers.dispatch_control = QUALIFIED_TUPLE.dispatch_base;
            args.registers.auxiliary_allocation = 0;

            reused.write_in_place(&args).unwrap();
            let mut fresh = zeroed_descriptor();
            fresh.write_zeroed(&args).unwrap();
            assert_eq!(as_bytes(&reused), as_bytes(&fresh));

            let count = { fresh.registers.size } as usize;
            let expected = if scratch_on { 37 } else { 36 };
            assert_eq!(count, expected);
            let checkpoints = { fresh.checkpoints };
            assert_eq!(
                checkpoints,
                if scratch_on { [35, 36, 36, 37] } else { G17P_CHECKPOINTS }
            );
            let entries = &fresh.registers.entries[..count];
            assert!(entries.iter().all(|w| {
                let r = { w.reg };
                r != 0x0d4a1 && r != 0x1a141 && r != 0x0a731
            }));
            assert!(entries.iter().any(|w| { w.reg } == 0x1a458 && { w.value } == 0x10c0_8860));
            assert!(entries.iter().any(|w| { w.reg } == 0x0d479 && { w.value } == if scratch_on { 8 } else { 0 }));
            if scratch_on {
                let expected = super::super::super::compute::IntersectionTables::new(
                    0x10_0004_0000, 0x4000, 0, 4, 0, 0,
                ).unwrap().words();
                let value = |reg| entries.iter().find(|w| w.reg == reg).unwrap().value;
                let words = [0x1a089, 0x1a091, 0x1a059, 0x1a061, 0x1a0b9, 0x1a0c1].map(value);
                assert!(words == expected);
                assert_eq!(value(0x101d1), args.registers.scratch.gen1(0).unwrap().size_word());
                assert_eq!({ entries[0].reg }, 0x17d9);
                assert_eq!({ entries[0].value }, 1);
            }
        }
    }
}
