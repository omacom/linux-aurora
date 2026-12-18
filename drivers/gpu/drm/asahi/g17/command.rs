// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Decode a submission and validate its user resources before publishing any work.

use super::fw::{
    compute::{IntersectionTables, ScratchRequest},
    kick::WriteRange,
    render::{RenderPass, UscProgram, ZlsSurface},
    render_rt::RayQueryStage,
};
use crate::util::{AnyBitPattern, Reader};
use core::mem::MaybeUninit;
use core::ops::Range;
use kernel::{prelude::*, sync::Arc, uapi};
use super::render_resources::{ComputePrograms, Programs};

const _: () = assert!(uapi::drm_asahi_compute_flags_DRM_ASAHI_COMPUTE_AS_BUILD == 1 << 2);

/// The vertex, fragment and compute attachment lists a [`Parser`] keeps.
pub(crate) const ATTACHMENT_KINDS: usize = 3;
/// What a stream sets for the work commands after it: the attachment lists, the render
/// resources (either version) and the compute resources.
const SET_KINDS: usize = ATTACHMENT_KINDS + 2;

/// The largest command stream in which every entry has an effect: as many work commands as
/// a submission may hold, each after at most one set of each kind, and every entry at its
/// largest. A set that a later one replaces before any work, or one after the last work
/// command, changes nothing, so a longer stream only repeats them. The submit ioctl refuses
/// a longer stream before copying it.
pub(crate) const MAX_STREAM: usize = crate::file::MAX_COMMANDS_PER_SUBMISSION as usize
    * (1 + SET_KINDS)
    * (size_of::<uapi::drm_asahi_cmd_header>() + u16::MAX as usize);
// kvmalloc() warns past INT_MAX. A plain kmalloc() copy warns past KMALLOC_MAX_SIZE, which depends
// on the architecture; on arm64 with 16K pages, as Apple GPUs run, it is 32 MiB.
const _: () = assert!(MAX_STREAM <= i32::MAX as usize);
#[cfg(CONFIG_ARM64)]
const _: () = assert!(MAX_STREAM <= kernel::bindings::KMALLOC_MAX_SIZE as usize);

const MAX_ATTACHMENTS: usize = crate::microseq::MAX_ATTACHMENTS;
const USC_WINDOW_SIZE: u64 = 1 << 32;
const MAX_SAMPLERS: u32 = 1024;
const RENDER_BASE_SIZE: usize = core::mem::offset_of!(uapi::drm_asahi_cmd_render, prior_cdm) + size_of::<u64>();
const COMPUTE_BASE_SIZE: usize = core::mem::offset_of!(uapi::drm_asahi_cmd_compute, prior_cdm) + size_of::<u64>();
const SAMPLER_SIZE: u64 = 8;
const PAGE_SIZE: u64 = 0x4000;
const ZLS_METADATA_STRIDE: u64 = 0x80;
const MAX_DIMENSION: u16 = 16384;
const MAX_LAYERS: u16 = 2048;
pub(crate) const MAX_TILE_BUFFER: u64 = 32768;
// 24 B/sample at 4x MSAA fits 32x16 utiles in 48 KiB, halving the tile count.
pub(crate) const TILE_BUFFER_48K: u64 = 48 * 1024;
// Eight RGBA8 render targets take 64 bytes a pixel across a 32x32 tile.
pub(crate) const M5_MAX_TILE_BUFFER: u64 = 65536;
const PROCESS_EMPTY: u32 = uapi::drm_asahi_render_flags_DRM_ASAHI_RENDER_PROCESS_EMPTY_TILES;
const RSRC_SPEC_HI: u32 = uapi::drm_asahi_render_flags_DRM_ASAHI_RENDER_RSRC_SPEC_HI;
const DBIAS_INT: u32 = uapi::drm_asahi_render_flags_DRM_ASAHI_RENDER_DBIAS_IS_INT;
const FEW_PRIMITIVES: u32 = uapi::drm_asahi_render_flags_DRM_ASAHI_RENDER_FEW_PRIMITIVES;
const FRAGMENT_BARRIERS: u32 = uapi::drm_asahi_render_flags_DRM_ASAHI_RENDER_FRAGMENT_BARRIERS;
const STAGE_PREFIXES: u32 = crate::file::DRM_ASAHI_RENDER_STAGE_PREFIXES;
const WHOLE_ATTACHMENTS: u32 = crate::file::DRM_ASAHI_RENDER_WHOLE_ATTACHMENTS;
const SHADER_WRITES: u32 = crate::file::DRM_ASAHI_RENDER_SHADER_WRITES;
const MESH_OUTPUT: u32 = crate::file::DRM_ASAHI_RENDER_MESH_OUTPUT;
/// Render flags only the M5 runtime implements.
const M5_RENDER_FLAGS: u32 = SHADER_WRITES | STAGE_PREFIXES | WHOLE_ATTACHMENTS;
const RENDER_FLAGS: u32 =
    PROCESS_EMPTY | RSRC_SPEC_HI | DBIAS_INT | FEW_PRIMITIVES | FRAGMENT_BARRIERS | SHADER_WRITES
        | STAGE_PREFIXES | WHOLE_ATTACHMENTS | MESH_OUTPUT;

/// Attachment settings persist until replaced, including by an empty list.
#[derive(Clone, Copy)]
pub(crate) struct Attachments {
    ranges: [WriteRange; MAX_ATTACHMENTS],
    count: usize,
}

impl Attachments {
    pub(crate) const EMPTY: Self = Self {
        ranges: [WriteRange { va: 0, size: 0 }; MAX_ATTACHMENTS],
        count: 0,
    };

    /// Initializes the queue's persistent attachment scratch lists in place so the
    /// array never sits on the stack during queue creation.
    pub(crate) fn init_array() -> impl Init<[Self; ATTACHMENT_KINDS]> {
        // SAFETY: Every element is initialized in place; `slot` is valid for writes per
        // `pin_init::init_from_closure`'s contract.
        unsafe {
            pin_init::init_from_closure(|slot: *mut [Self; ATTACHMENT_KINDS]| {
                let ptr = slot.cast::<Self>();
                for kind in 0..ATTACHMENT_KINDS {
                    let list = ptr.add(kind);
                    let ranges = core::ptr::addr_of_mut!((*list).ranges).cast::<WriteRange>();
                    for index in 0..MAX_ATTACHMENTS {
                        ranges.add(index).write(WriteRange { va: 0, size: 0 });
                    }
                    core::ptr::addr_of_mut!((*list).count).write(0);
                }
                Ok(())
            })
        }
    }

    pub(crate) fn clear(&mut self) {
        self.count = 0;
    }

    pub(crate) fn as_slice(&self) -> &[WriteRange] {
        &self.ranges[..self.count]
    }

    fn parse_into(&mut self, bytes: &[u8]) -> Result {
        let size = size_of::<uapi::drm_asahi_attachment>();
        if bytes.len() % size != 0 || bytes.len() / size > MAX_ATTACHMENTS {
            return Err(EINVAL);
        }
        let count = bytes.len() / size;
        let mut reader = Reader::new(bytes);
        for range in &mut self.ranges[..count] {
            let item: uapi::drm_asahi_attachment = reader.read()?;
            if item.flags != 0 || item.pad != 0 {
                return Err(EINVAL);
            }
            *range = WriteRange {
                va: item.pointer,
                size: item.size,
            };
        }
        self.count = count;
        Ok(())
    }

    fn validate(&self, space: &impl AddressSpace) -> Result {
        for range in self.as_slice() {
            require_range(space, range.va, range.size, Access::Write)?;
        }
        Ok(())
    }

    /// An M5 render's lists: the firmware never sees them (the pass's tile stores are encoded from
    /// its surfaces), so each range is only the host's ordering hint, its footprint
    /// (`Vm::render_footprint`). A range may then cover several mappings and the gaps between them:
    /// a coarser footprint only orders more. It must still be a range.
    fn validate_hint(&self) -> Result {
        for range in self.as_slice() {
            if range.size == 0 || range.va.checked_add(range.size).is_none() {
                return Err(EINVAL);
            }
        }
        Ok(())
    }

    fn validate_as(&self, space: &impl AddressSpace, rule: AttachmentRule) -> Result {
        match rule {
            AttachmentRule::Mapped => self.validate(space),
            AttachmentRule::Hint => self.validate_hint(),
        }
    }
}

/// Inline storage for the common case of a compute dispatch with at most four output
/// attachments; larger lists spill to a boxed [`Attachments`] so [`Validated`] stays compact.
const INLINE_COMPUTE_ATTACHMENTS: usize = 4;

pub(crate) enum ComputeAttachments {
    Inline {
        ranges: [WriteRange; INLINE_COMPUTE_ATTACHMENTS],
        count: u8,
    },
    Spilled(KBox<Attachments>),
}

impl ComputeAttachments {
    pub(crate) fn from_attachments(attachments: &Attachments) -> Result<Self> {
        let slice = attachments.as_slice();
        if slice.len() <= INLINE_COMPUTE_ATTACHMENTS {
            let mut ranges = [WriteRange { va: 0, size: 0 }; INLINE_COMPUTE_ATTACHMENTS];
            ranges[..slice.len()].copy_from_slice(slice);
            Ok(Self::Inline {
                ranges,
                count: slice.len() as u8,
            })
        } else {
            Ok(Self::Spilled(KBox::new(*attachments, GFP_KERNEL_ACCOUNT)?))
        }
    }

    pub(crate) fn as_slice(&self) -> &[WriteRange] {
        match self {
            Self::Inline { ranges, count } => &ranges[..usize::from(*count)],
            Self::Spilled(list) => list.as_slice(),
        }
    }
}

/// Rare ray-tracing intersection tables for a compute dispatch, boxed out of [`Validated`]
/// so non-RT dispatches do not carry them inline.
pub(crate) struct ComputeIntersections {
    pub(crate) g17p: IntersectionTables,
    pub(crate) m5: super::fw::m5::compute::IntersectionTables,
}

/// What a render's attachment lists must prove.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum AttachmentRule {
    /// Every range is mapped writable: the firmware reads the lists.
    Mapped,
    /// Every range is a non-empty range that does not wrap: the lists only order renders (M5).
    Hint,
}

/// Where a render command's stage-prefix fields start: after the complete render command.
const RENDER_STAGE_PREFIXES: usize = core::mem::offset_of!(uapi::drm_asahi_cmd_render_m5, stage_prefixes);
// The wire form M5 Mesa sends: the 448-byte command, then 32 bytes of prefixes.
const _: () = {
    assert!(RENDER_STAGE_PREFIXES == size_of::<uapi::drm_asahi_cmd_render>());
    assert!(size_of::<uapi::drm_asahi_cmd_render>() == 448);
    assert!(size_of::<uapi::drm_asahi_cmd_render_m5>() == 480);
    assert!(RENDER_STAGE_PREFIXES % align_of::<uapi::drm_asahi_render_stage_prefixes>() == 0);
    assert!(
        align_of::<uapi::drm_asahi_cmd_render>()
            >= align_of::<uapi::drm_asahi_render_stage_prefixes>()
    );
};

// SAFETY: Every field is an integer or a `repr(C)` UAPI struct of integers.
unsafe impl AnyBitPattern for uapi::drm_asahi_cmd_render_m5 {}
// SAFETY: Every field is an integer.
unsafe impl AnyBitPattern for uapi::drm_asahi_render_stage_prefixes {}

union PayloadScratch {
    render: uapi::drm_asahi_cmd_render_m5,
    compute: uapi::drm_asahi_cmd_compute,
}

union RtScratch {
    render: [RayQueryStage; 2],
    compute: IntersectionTables,
}

fn is_all_zero(bytes: &[u8]) -> bool {
    let chunks = bytes.chunks_exact(8);
    let rem = chunks.remainder();
    chunks
        .into_iter()
        .all(|chunk| u64::from_ne_bytes(chunk.try_into().unwrap()) == 0)
        && rem.iter().all(|&b| b == 0)
}

fn validate_stage_prefixes(
    cmd: &uapi::drm_asahi_cmd_render,
    prefixes: Option<&uapi::drm_asahi_render_stage_prefixes>,
    bytes: &[u8],
) -> Result<bool> {
    let staged = cmd.flags & STAGE_PREFIXES != 0;
    let valid = if staged {
        bytes.len() == size_of::<uapi::drm_asahi_cmd_render_m5>()
            && cmd.flags & FRAGMENT_BARRIERS == 0
            && prefixes.is_some_and(|p| {
                p.reserved0 == 0 && p.reserved1 == 0 && p.reserved2 == 0 && p.reserved3 == 0
            })
    } else {
        bytes.get(RENDER_STAGE_PREFIXES..).is_none_or(is_all_zero)
    };
    if !valid {
        return Err(EINVAL);
    }
    Ok(staged)
}

/// A render command, borrowed directly from the aligned command stream when complete, or
/// zero-extended into `scratch` for short or unaligned payloads. With
/// DRM_ASAHI_RENDER_STAGE_PREFIXES it is the complete `drm_asahi_cmd_render_m5`, with its
/// reserved fields zero; without it the stage prefixes are absent or zero.
fn render_payload_ref<'b>(
    bytes: &'b [u8],
    scratch: &'b mut MaybeUninit<PayloadScratch>,
) -> Result<(
    &'b uapi::drm_asahi_cmd_render,
    Option<&'b uapi::drm_asahi_render_stage_prefixes>,
)> {
    if bytes.len() >= size_of::<uapi::drm_asahi_cmd_render>()
        && (bytes.as_ptr() as usize) % align_of::<uapi::drm_asahi_cmd_render>() == 0
    {
        if bytes
            .get(size_of::<uapi::drm_asahi_cmd_render_m5>()..)
            .is_some_and(|tail| !is_all_zero(tail))
        {
            return Err(EINVAL);
        }
        // SAFETY: `bytes` is initialized, has at least `size_of::<drm_asahi_cmd_render>()`
        // bytes, is properly aligned, and `drm_asahi_cmd_render` is `AnyBitPattern`.
        let cmd = unsafe { &*bytes.as_ptr().cast::<uapi::drm_asahi_cmd_render>() };
        let prefixes = if bytes.len() >= size_of::<uapi::drm_asahi_cmd_render_m5>() {
            // SAFETY: `bytes` covers `drm_asahi_cmd_render_m5`, `RENDER_STAGE_PREFIXES` is
            // aligned to `drm_asahi_render_stage_prefixes` (asserted above), `bytes` is at least
            // that aligned, and `drm_asahi_render_stage_prefixes` is `AnyBitPattern`.
            Some(unsafe {
                &*bytes
                    .as_ptr()
                    .add(RENDER_STAGE_PREFIXES)
                    .cast::<uapi::drm_asahi_render_stage_prefixes>()
            })
        } else {
            None
        };
        let staged = validate_stage_prefixes(cmd, prefixes, bytes)?;
        return Ok((cmd, staged.then_some(prefixes).flatten()));
    }
    let slot = scratch.write(PayloadScratch {
        render: payload(bytes)?,
    });
    // SAFETY: `PayloadScratch::render` was just initialized above.
    let full = unsafe { &slot.render };
    let staged = validate_stage_prefixes(&full.legacy, Some(&full.stage_prefixes), bytes)?;
    Ok((&full.legacy, staged.then_some(&full.stage_prefixes)))
}

/// A compute command, borrowed directly from the aligned command stream when complete, or
/// zero-extended into `scratch` for short or unaligned payloads.
fn compute_payload_ref<'b>(
    bytes: &'b [u8],
    scratch: &'b mut MaybeUninit<PayloadScratch>,
) -> Result<&'b uapi::drm_asahi_cmd_compute> {
    if bytes.len() >= size_of::<uapi::drm_asahi_cmd_compute>()
        && (bytes.as_ptr() as usize) % align_of::<uapi::drm_asahi_cmd_compute>() == 0
    {
        if bytes
            .get(size_of::<uapi::drm_asahi_cmd_compute>()..)
            .is_some_and(|tail| !is_all_zero(tail))
        {
            return Err(EINVAL);
        }
        // SAFETY: `bytes` is initialized, has at least `size_of::<drm_asahi_cmd_compute>()`
        // bytes, is properly aligned, and `drm_asahi_cmd_compute` is `AnyBitPattern`.
        return Ok(unsafe { &*bytes.as_ptr().cast::<uapi::drm_asahi_cmd_compute>() });
    }
    let slot = scratch.write(PayloadScratch {
        compute: payload(bytes)?,
    });
    // SAFETY: `PayloadScratch::compute` was just initialized above.
    Ok(unsafe { &slot.compute })
}

pub(crate) enum Payload<'a> {
    Render(
        &'a uapi::drm_asahi_cmd_render,
        Option<&'a uapi::drm_asahi_render_stage_prefixes>,
        [&'a Attachments; 2],
        Option<&'a [RayQueryStage; 2]>,
        Option<&'a Arc<Programs>>,
    ),
    Compute(
        &'a uapi::drm_asahi_cmd_compute,
        &'a Attachments,
        Option<&'a IntersectionTables>,
        Option<&'a Arc<ComputePrograms>>,
    ),
}

pub(crate) struct Command<'a> {
    /// Render and compute prefix indices, before this command.
    pub(crate) barriers: [u16; 2],
    pub(crate) payload: Payload<'a>,
}

const _: () = assert!(size_of::<Command<'_>>() <= 80);

/// Parser over the single userspace snapshot taken by the submit ioctl.
/// Call `finish` after consuming it to reject submissions with no hardware work.
pub(crate) struct Parser<'a> {
    bytes: &'a [u8],
    counts: [u16; 2],
    attachments: &'a mut [Attachments; ATTACHMENT_KINDS],
    render_resources: Option<Arc<Programs>>,
    compute_resources: Option<Arc<ComputePrograms>>,
    payload_scratch: MaybeUninit<PayloadScratch>,
    rt_scratch: MaybeUninit<RtScratch>,
}

impl<'a> Parser<'a> {
    pub(crate) fn new(
        bytes: &'a [u8],
        attachments: &'a mut [Attachments; ATTACHMENT_KINDS],
    ) -> Self {
        for list in attachments.iter_mut() {
            list.clear();
        }
        Self {
            bytes,
            counts: [0; 2],
            attachments,
            render_resources: None,
            compute_resources: None,
            payload_scratch: MaybeUninit::uninit(),
            rt_scratch: MaybeUninit::uninit(),
        }
    }

    /// A refused submission reaches userspace as EINVAL alone, which names neither the command
    /// the parser stopped at nor what it holds. Name both, for the first few of a boot.
    pub(crate) fn next(&mut self) -> Result<Option<Command<'_>>> {
        let head = self.bytes;
        let result = self.next_parsed();
        if let Err(error) = &result {
            static REFUSED: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
            if REFUSED.fetch_add(1, core::sync::atomic::Ordering::Relaxed) < 8 {
                match Reader::new(head).read::<uapi::drm_asahi_cmd_header>() {
                    Ok(header) => pr_warn!(
                        "G17: refused a submission ({:?}) at its command of type {}, {} bytes, \
                         barriers [{:#x}, {:#x}], with {} of the submission's bytes left\n",
                        error, header.cmd_type, header.size, header.vdm_barrier,
                        header.cdm_barrier, head.len()
                    ),
                    Err(_) => pr_warn!(
                        "G17: refused a submission ({:?}): its remaining {} bytes are not a \
                         command header\n",
                        error,
                        head.len()
                    ),
                }
            }
        }
        result
    }

    fn next_parsed(&mut self) -> Result<Option<Command<'_>>> {
        while !self.bytes.is_empty() {
            let mut reader = Reader::new(self.bytes);
            let header: uapi::drm_asahi_cmd_header = reader.read()?;
            let start = size_of::<uapi::drm_asahi_cmd_header>();
            let end = start + header.size as usize;
            let bytes = self.bytes.get(start..end).ok_or(EINVAL)?;
            self.bytes = &self.bytes[end..];
            let barriers = [header.vdm_barrier, header.cdm_barrier];
            match u32::from(header.cmd_type) {
                uapi::drm_asahi_cmd_type_DRM_ASAHI_CMD_RENDER
                | uapi::drm_asahi_cmd_type_DRM_ASAHI_CMD_COMPUTE => {
                    if barriers.iter().zip(self.counts).any(|(&barrier, count)| {
                        barrier != uapi::DRM_ASAHI_BARRIER_NONE as u16 && barrier > count
                    }) || u32::from(self.counts[0]) + u32::from(self.counts[1])
                        >= crate::file::MAX_COMMANDS_PER_SUBMISSION
                    {
                        return Err(EINVAL);
                    }
                    let payload = if u32::from(header.cmd_type)
                        == uapi::drm_asahi_cmd_type_DRM_ASAHI_CMD_RENDER
                    {
                        self.counts[0] += 1;
                        // The ray-query stages follow prior_cdm, and the stage-prefix fields follow them.
                        let ray_query_bytes = bytes
                            .get(RENDER_BASE_SIZE..bytes.len().min(RENDER_STAGE_PREFIXES))
                            .unwrap_or(&[]);
                        let (cmd, stage_prefixes) =
                            render_payload_ref(bytes, &mut self.payload_scratch)?;
                        let ray_query = if let Some(stages) =
                            RayQueryStage::parse_pair_opt(ray_query_bytes)?
                        {
                            let slot = self.rt_scratch.write(RtScratch { render: stages });
                            // SAFETY: `RtScratch::render` was just initialized above.
                            Some(unsafe { &slot.render })
                        } else {
                            None
                        };
                        Payload::Render(
                            cmd,
                            stage_prefixes,
                            [&self.attachments[0], &self.attachments[1]],
                            ray_query,
                            self.render_resources.as_ref(),
                        )
                    } else {
                        self.counts[1] += 1;
                        let cmd = compute_payload_ref(bytes, &mut self.payload_scratch)?;
                        let intersection = if let Some(tables) = IntersectionTables::parse_opt(
                            bytes.get(COMPUTE_BASE_SIZE..).unwrap_or(&[]),
                        )? {
                            let slot = self.rt_scratch.write(RtScratch { compute: tables });
                            // SAFETY: `RtScratch::compute` was just initialized above.
                            Some(unsafe { &slot.compute })
                        } else {
                            None
                        };
                        Payload::Compute(
                            cmd,
                            &self.attachments[2],
                            intersection,
                            self.compute_resources.as_ref(),
                        )
                    };
                    return Ok(Some(Command { barriers, payload }));
                }
                uapi::drm_asahi_cmd_type_DRM_ASAHI_SET_VERTEX_ATTACHMENTS
                | uapi::drm_asahi_cmd_type_DRM_ASAHI_SET_FRAGMENT_ATTACHMENTS
                | uapi::drm_asahi_cmd_type_DRM_ASAHI_SET_COMPUTE_ATTACHMENTS => {
                    if barriers != [uapi::DRM_ASAHI_BARRIER_NONE as u16; 2] {
                        return Err(EINVAL);
                    }
                    let slot = header.cmd_type as usize
                        - uapi::drm_asahi_cmd_type_DRM_ASAHI_SET_VERTEX_ATTACHMENTS as usize;
                    self.attachments[slot].parse_into(bytes)?;
                }
                uapi::drm_asahi_cmd_type_DRM_ASAHI_SET_RENDER_RESOURCES => {
                    if barriers != [uapi::DRM_ASAHI_BARRIER_NONE as u16; 2] {
                        return Err(EINVAL);
                    }
                    self.render_resources = if bytes.is_empty() { None }
                        else { Some(Arc::new(Programs::parse(bytes)?, GFP_KERNEL_ACCOUNT)?) };
                }
                uapi::drm_asahi_cmd_type_DRM_ASAHI_SET_RENDER_RESOURCES_V2 => {
                    if barriers != [uapi::DRM_ASAHI_BARRIER_NONE as u16; 2] { return Err(EINVAL); }
                    self.render_resources = if bytes.is_empty() { None }
                        else { Some(Arc::new(Programs::parse_v2(bytes)?, GFP_KERNEL_ACCOUNT)?) };
                }
                uapi::drm_asahi_cmd_type_DRM_ASAHI_SET_COMPUTE_RESOURCES => {
                    if barriers != [uapi::DRM_ASAHI_BARRIER_NONE as u16; 2] {
                        return Err(EINVAL);
                    }
                    self.compute_resources = if bytes.is_empty() { None }
                        else {
                            Some(Arc::new(ComputePrograms::parse(bytes)?, GFP_KERNEL_ACCOUNT)?)
                        };
                }
                _ => return Err(EINVAL),
            }
        }
        Ok(None)
    }

    pub(crate) fn finish(&self) -> Result {
        if !self.bytes.is_empty() || self.counts == [0; 2] {
            pr_warn!(
                "G17: refused a submission: {} bytes past its last command, {} renders and {} \
                 dispatches\n",
                self.bytes.len(),
                self.counts[0],
                self.counts[1]
            );
            return Err(EINVAL);
        }
        Ok(())
    }
}

fn payload<T: AnyBitPattern>(bytes: &[u8]) -> Result<T> {
    if bytes.get(size_of::<T>()..).is_some_and(|tail| !is_all_zero(tail)) {
        return Err(EINVAL);
    }
    Reader::new(bytes).read_up_to(bytes.len())
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum Access {
    Read,
    Write,
    ReadWrite,
}

/// The caller retains the VM mappings while validating and executing the command.
pub(crate) trait AddressSpace {
    fn covers(&self, address: u64, size: u64, access: Access) -> bool;
}

fn require_range(space: &impl AddressSpace, address: u64, size: u64, access: Access) -> Result {
    if size == 0 || address.checked_add(size).is_none() || !space.covers(address, size, access) {
        return Err(EINVAL);
    }
    Ok(())
}

/// A validated four-GiB USC window owned by one queue.
pub(crate) struct UscWindow {
    base: u64,
}
impl UscWindow {
    pub(crate) fn new(base: u64, range: Range<u64>) -> Result<Self> {
        if base & (USC_WINDOW_SIZE - 1) != 0
            || base < range.start
            || base
                .checked_add(USC_WINDOW_SIZE)
                .is_none_or(|end| end > range.end)
        {
            return Err(EINVAL);
        }
        Ok(Self { base })
    }

    fn program(&self, space: &impl AddressSpace, tagged_offset: u32) -> Result {
        if tagged_offset == 0 {
            return Err(EINVAL);
        }
        require_range(
            space,
            self.base + u64::from(tagged_offset & !7),
            4,
            Access::Read,
        )
    }
}

/// A command's sampler heap. The M5 command set has none: its render and compute
/// programs carry no sampler-heap state, so M5 refuses a heap here, before anything is
/// queued, rather than run the command without it.
fn sampler(space: &impl AddressSpace, heap: u64, count: u32, m5: bool) -> Result {
    if m5 && (heap != 0 || count != 0) {
        return Err(EOPNOTSUPP);
    }
    if count > MAX_SAMPLERS || (heap == 0) != (count == 0) || heap & (SAMPLER_SIZE - 1) != 0 {
        return Err(EINVAL);
    }
    if count != 0 {
        require_range(space, heap, u64::from(count) * SAMPLER_SIZE, Access::Read)?;
    }
    Ok(())
}

fn helper_is_empty(helper: &uapi::drm_asahi_helper_program) -> bool {
    helper.binary == 0 && helper.cfg == 0 && helper.data == 0
}

fn surface(
    space: &impl AddressSpace,
    zls: &uapi::drm_asahi_zls_buffer,
    layers: u16,
) -> Result<ZlsSurface> {
    if (zls.base == 0 && (zls.comp_base != 0 || zls.stride != 0 || zls.comp_stride != 0))
        || (zls.comp_base == 0 && zls.comp_stride != 0)
        || (layers > 1 && zls.base != 0 && zls.stride == 0)
        || (zls.stride != 0 && u64::from(zls.stride) & (PAGE_SIZE - 1) != 1)
        || u64::from(zls.comp_stride) & (PAGE_SIZE - 1) != 0
    {
        return Err(EINVAL);
    }
    if zls.base != 0 {
        let stride = if zls.stride == 0 {
            0
        } else {
            (u64::from(zls.stride) / PAGE_SIZE + 1) * PAGE_SIZE
        };
        require_range(
            space,
            zls.base,
            stride * u64::from(layers - 1) + 1,
            Access::ReadWrite,
        )?;
    }
    if zls.comp_base != 0 {
        let stride = (u64::from(zls.comp_stride) / PAGE_SIZE + 1) * ZLS_METADATA_STRIDE;
        require_range(
            space,
            zls.comp_base,
            stride * u64::from(layers - 1) + 1,
            Access::ReadWrite,
        )?;
    }
    Ok(ZlsSurface {
        va: zls.base,
        compression_va: zls.comp_base,
        stride: zls.stride.into(),
        compression_stride: zls.comp_stride.into(),
    })
}

pub(crate) enum Validated {
    Render {
        long_job: bool,
        pass: RenderPass,
        ray_query: Option<KBox<[RayQueryStage; 2]>>,
        resources: Option<Arc<Programs>>,
        plan: Option<super::render_resources::Plan>,
        /// Bytes of the client's M5 compact window that each render pair built for this render
        /// reserves, from the layout SUBMIT derives with the plan (`None` without an M5 plan).
        pair_window: Option<usize>,
    },
    Compute {
        long_job: bool,
        intersections: Option<KBox<ComputeIntersections>>,
        matrix_ops: bool,
        /// The command may read or write a timestamp or availability word whose
        /// host publication for an earlier command is still pending, so it must
        /// follow that publication (no DRM_ASAHI_COMPUTE_NO_QUERY_ACCESS).
        query_access: bool,
        /// The command's writes are visible when it completes (M5).
        visible_completion: bool,
        resources: Option<Arc<ComputePrograms>>,
        plan: Option<super::render_resources::Plan>,
        scratch: ScratchRequest,
        cdm_auxiliary_allocation: u32,
        /// The M5 shader-context scratch request (`scratch` is G17P's).
        m5_scratch: super::fw::m5::compute::ScratchRequest,
        usc_base: u64,
        cdm_va: u64,
        cdm_end_va: u64,
        sampler_heap_va: u64,
        sampler_count: u32,
        /// The buffers the dispatch writes, from the compute attachment list.
        attachments: ComputeAttachments,
    },
}

const _: () = assert!(size_of::<Validated>() <= 448);

impl Validated {
    /// A render with mesh shading: flagged DRM_ASAHI_RENDER_MESH_OUTPUT, or an M5 render whose
    /// program table has a mesh program.
    pub(crate) fn mesh_output(&self) -> bool {
        matches!(self, Self::Render { pass, resources, .. }
            if pass.mesh_output || resources.as_ref().is_some_and(|p| p.uses_mesh()))
    }
    pub(crate) fn long_job(&self) -> bool {
        match self {
            Self::Render { long_job, .. } | Self::Compute { long_job, .. } => *long_job,
        }
    }
    /// The compact-window bytes of each render pair kept by SUBMIT (`Render::pair_window`);
    /// `None` for a compute command.
    pub(crate) fn pair_window(&self) -> Option<usize> {
        match self {
            Self::Render { pair_window, .. } => *pair_window,
            Self::Compute { .. } => None,
        }
    }
    pub(crate) fn allow_long_job(&mut self) {
        match self {
            Self::Render { long_job, .. } | Self::Compute { long_job, .. } => *long_job = true,
        }
    }
    /// The command traces rays: it carries intersection tables or traversal scratch, in
    /// either stage of a render or as a compute command.
    pub(crate) fn traces_rays(&self) -> bool {
        match self {
            Self::Render { ray_query, .. } => ray_query
                .as_deref()
                .is_some_and(|stages| stages.iter().any(RayQueryStage::enabled)),
            Self::Compute { intersections, scratch, m5_scratch, .. } => {
                intersections
                    .as_deref()
                    .is_some_and(|tables| tables.g17p.enabled() || tables.m5.enabled())
                    || scratch.enabled()
                    || m5_scratch.enabled()
            }
        }
    }
}

impl Payload<'_> {
    pub(crate) fn prior(&self) -> [u64; 2] {
        match self {
            Self::Render(cmd, ..) => [cmd.prior_vdm, cmd.prior_cdm],
            Self::Compute(cmd, ..) => [cmd.prior_vdm, cmd.prior_cdm],
        }
    }

    pub(crate) fn fragment_attachments(&self) -> Option<&Attachments> {
        match self {
            Self::Render(_, _, attachments, ..) => Some(attachments[1]),
            Self::Compute(..) => None,
        }
    }

    pub(crate) fn resolve_timestamps(
        &self,
        objects: Pin<&kernel::xarray::XArray<KBox<crate::file::Object>>>,
    ) -> Result<super::completion::Destinations> {
        match self {
            Self::Render(cmd, ..) => super::completion::Destinations::resolve(
                objects,
                &[cmd.ts_vtx, cmd.ts_frag],
                &cmd.ts_frag_end_copies,
            ),
            Self::Compute(cmd, ..) => super::completion::Destinations::resolve(
                objects,
                core::slice::from_ref(&cmd.ts),
                &cmd.ts_end_copies,
            ),
        }
    }

    /// The tiling half's own render and compute prefixes (barrier, exact prior), if the
    /// command carries them.
    pub(crate) fn tiling_prefixes(&self) -> Option<([u16; 2], [u64; 2])> {
        match self {
            Self::Render(_, Some(p), ..) => Some((
                [p.ta_vdm_barrier, p.ta_cdm_barrier],
                [p.ta_prior_vdm, p.ta_prior_cdm],
            )),
            _ => None,
        }
    }

    /// A refused submission reaches userspace as EINVAL alone, which names neither the command
    /// nor the requirement it missed. Print the fields the requirements below are written in,
    /// as userspace sent them, for the first few refusals of a boot.
    pub(crate) fn validate(
        &self,
        window: &UscWindow,
        variant: &super::fw::Variant,
        space: &impl AddressSpace,
    ) -> Result<Validated> {
        let result = self.validate_checked(window, variant, space);
        if let (Err(error), Self::Render(cmd, ..)) = (&result, self) {
            static REFUSED: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
            if REFUSED.fetch_add(1, core::sync::atomic::Ordering::Relaxed) < 4 {
                pr_warn!(
                    "G17: refused a render ({:?}): {}x{} px, {} layers, {} samples, {} B/sample, \
                     utile {}x{}, flags {:#x}, vdm {:#x}, scissor {:#x}, dbias {:#x}, oclqry {:#x}, \
                     usc bg {:#x} eot {:#x} partial bg {:#x} eot {:#x}, samplers {} at {:#x}\n",
                    error, cmd.width_px, cmd.height_px, cmd.layers, cmd.samples,
                    cmd.sample_size_B, cmd.utile_width_px, cmd.utile_height_px, cmd.flags,
                    cmd.vdm_ctrl_stream_base, cmd.isp_scissor_base, cmd.isp_dbias_base,
                    cmd.isp_oclqry_base, cmd.bg.usc, cmd.eot.usc, cmd.partial_bg.usc,
                    cmd.partial_eot.usc, cmd.sampler_count, cmd.sampler_heap
                );
            }
        }
        result
    }

    fn validate_checked(
        &self,
        window: &UscWindow,
        variant: &super::fw::Variant,
        space: &impl AddressSpace,
    ) -> Result<Validated> {
        // Everything M5 accepts beyond the G17P command set is gated on this.
        let m5 = variant.m5_commands;
        let max_tile_buffer = variant.max_tile_buffer;
        let attachment_rule = if m5 { AttachmentRule::Hint } else { AttachmentRule::Mapped };
        match self {
            Self::Render(cmd, _, attachments, ray_query, resources) => {
                let mut flags = if m5 {
                    RENDER_FLAGS
                } else {
                    RENDER_FLAGS & !M5_RENDER_FLAGS
                };
                if variant.render_stage_prefixes {
                    flags |= STAGE_PREFIXES;
                }
                if variant.whole_attachment_renders {
                    flags |= WHOLE_ATTACHMENTS;
                }
                if cmd.flags & !flags != 0
                    || (!m5 && resources.is_some())
                    || !(1..=MAX_DIMENSION).contains(&cmd.width_px)
                    || !(1..=MAX_DIMENSION).contains(&cmd.height_px)
                    || !(1..=MAX_LAYERS).contains(&cmd.layers)
                    || !matches!(
                        (cmd.utile_width_px, cmd.utile_height_px),
                        (16, 16) | (32, 16) | (32, 32)
                    )
                {
                    return Err(EINVAL);
                }
                let samples_log2 = match cmd.samples {
                    1 => 0,
                    2 => 1,
                    4 => 2,
                    8 if m5 => 3,
                    _ => return Err(EINVAL),
                };
                if u64::from(cmd.sample_size_B)
                    * u64::from(cmd.utile_width_px)
                    * u64::from(cmd.utile_height_px)
                    * u64::from(cmd.samples)
                    > max_tile_buffer
                    || cmd.vdm_ctrl_stream_base == 0
                    || cmd.vdm_ctrl_stream_base & 3 != 0
                    || cmd.isp_scissor_base == 0
                    || cmd.isp_scissor_base & 7 != 0
                {
                    return Err(EINVAL);
                }
                require_range(space, cmd.vdm_ctrl_stream_base, 4, Access::Read)?;
                require_range(space, cmd.isp_scissor_base, 8, Access::Read)?;
                for (va, access) in [
                    (cmd.isp_dbias_base, Access::Read),
                    (cmd.isp_oclqry_base, Access::Write),
                ] {
                    if va != 0 {
                        if va & 7 != 0 {
                            return Err(EINVAL);
                        }
                        require_range(space, va, 8, access)?;
                    }
                }
                let depth = surface(space, &cmd.depth, cmd.layers)?;
                let stencil = surface(space, &cmd.stencil, cmd.layers)?;
                sampler(space, cmd.sampler_heap, cmd.sampler_count.into(), m5)?;
                if !helper_is_empty(&cmd.vertex_helper) || !helper_is_empty(&cmd.fragment_helper) {
                    return Err(EINVAL);
                }
                for program in [&cmd.bg, &cmd.eot, &cmd.partial_bg, &cmd.partial_eot] {
                    window.program(space, program.usc)?;
                }
                for list in attachments {
                    list.validate_as(space, attachment_rule)?;
                }
                let pass = RenderPass {
                    width: cmd.width_px.into(),
                    height: cmd.height_px.into(),
                    layers: cmd.layers,
                    utile_width: cmd.utile_width_px,
                    utile_height: cmd.utile_height_px,
                    samples_log2,
                    sample_size: cmd.sample_size_B,
                    process_empty_tiles: cmd.flags & PROCESS_EMPTY != 0,
                    msaa_control: cmd.ppp_multisamplectl,
                    ppp_control: cmd.ppp_ctrl.into(),
                    vdm_va: cmd.vdm_ctrl_stream_base,
                    scissor_va: cmd.isp_scissor_base,
                    depth_bias_va: cmd.isp_dbias_base,
                    depth_bias_is_int: cmd.flags & DBIAS_INT != 0,
                    few_primitives: cmd.flags & FEW_PRIMITIVES != 0 && variant.few_primitives,
                    mesh_output: cmd.flags & MESH_OUTPUT != 0,
                    fragment_barriers: cmd.flags & FRAGMENT_BARRIERS != 0,
                    stage_prefixes: cmd.flags & STAGE_PREFIXES != 0,
                    whole_attachments: cmd.flags & WHOLE_ATTACHMENTS != 0,
                    shader_writes_memory: cmd.flags & SHADER_WRITES != 0,
                    occlusion_query_va: cmd.isp_oclqry_base,
                    sampler_heap_va: cmd.sampler_heap,
                    sampler_count: cmd.sampler_count.into(),
                    zls_control: cmd.zls_ctrl,
                    depth_dimensions: cmd.isp_zls_pixels.into(),
                    depth,
                    stencil,
                    depth_clear: cmd.isp_bgobjdepth,
                    stencil_clear: cmd.isp_bgobjvals,
                    merge_upper_x: cmd.isp_merge_upper_x,
                    merge_upper_y: cmd.isp_merge_upper_y,
                    usc_base: window.base,
                    bg: UscProgram {
                        offset: cmd.bg.usc,
                        rsrc_spec: u64::from(cmd.bg.rsrc_spec)
                            | (u64::from(cmd.bg_rsrc_spec_hi) << 32),
                    },
                    partial_bg: UscProgram {
                        offset: cmd.partial_bg.usc,
                        rsrc_spec: u64::from(cmd.partial_bg.rsrc_spec)
                            | (u64::from(cmd.bg_partial_rsrc_spec_hi) << 32),
                    },
                    eot_offset: cmd.eot.usc,
                    eot_rsrc_spec: u64::from(cmd.eot.rsrc_spec)
                        | (u64::from(cmd.bg_eot_rsrc_spec_hi) << 32),
                    partial_eot_offset: cmd.partial_eot.usc,
                    partial_eot_rsrc_spec: u64::from(cmd.partial_eot.rsrc_spec)
                        | (u64::from(cmd.bg_eot_partial_rsrc_spec_hi) << 32),
                    rsrc_spec_hi: cmd.flags & RSRC_SPEC_HI != 0,
                };
                let mut rt_tables = [false; 2];
                if let Some(stages) = ray_query {
                    for (index, stage) in stages.iter().enumerate() {
                        if stage.enabled() && !(variant.ray_traversal && variant.render_ray_query) {
                            return Err(refuse_ray_traversal());
                        }
                        if stage.intersection.enabled() {
                            require_range(space, stage.intersection.pool, stage.intersection.pool_bytes, Access::Read)?;
                            let code = stage.intersection.default_program & 0x0000_ffff_ffff_ffff;
                            if code != 0 { require_range(space, code, 64, Access::Read)?; }
                            rt_tables[index] = true;
                        }
                    }
                }
                // M5's per-stage intersection tables, from the render's programs.
                let mut m5_tables = [false; 2];
                if let Some(stages) = resources.and_then(|programs| programs.stage_scs_ref()) {
                    for (index, stage) in stages.iter().enumerate() {
                        let intersection = stage.intersection;
                        if intersection.enabled() {
                            require_range(space, intersection.pool, intersection.pool_bytes, Access::Read)?;
                            let code = intersection.default_program & 0x0000_ffff_ffff_ffff;
                            if code != 0 { require_range(space, code, 64, Access::Read)?; }
                            m5_tables[index] = true;
                        }
                    }
                }
                let boxed_ray_query = match ray_query {
                    Some(stages) => Some(KBox::new(**stages, GFP_KERNEL_ACCOUNT)?),
                    None => None,
                };
                Ok(Validated::Render {
                    long_job: super::timeout::select(false,
                        [0, 1].map(|i| rt_tables[i] || m5_tables[i]), false),
                    pass,
                    ray_query: boxed_ray_query,
                    resources: resources.cloned(),
                    plan: None,
                    pair_window: None,
                })
            }
            Self::Compute(cmd, attachments, intersection, resources) => {
                let as_build = if m5 {
                    false
                } else {
                    super::timeout::as_build(
                        cmd.flags & !crate::file::DRM_ASAHI_COMPUTE_NO_QUERY_ACCESS,
                    )
                    .ok_or(EINVAL)?
                };
                if (m5
                    && (cmd.flags
                        & !(crate::file::DRM_ASAHI_COMPUTE_USES_MATRIX
                            | crate::file::DRM_ASAHI_COMPUTE_NO_QUERY_ACCESS
                            | crate::file::DRM_ASAHI_COMPUTE_VISIBLE_COMPLETION)
                        != 0
                        || cmd.reserved != 0))
                    || (!m5 && resources.is_some())
                    || cmd.cdm_ctrl_stream_base & 3 != 0
                    || cmd.cdm_ctrl_stream_end & 3 != 0
                    || cmd.cdm_ctrl_stream_end <= cmd.cdm_ctrl_stream_base
                    || !helper_is_empty(&cmd.helper)
                {
                    return Err(EINVAL);
                }
                require_range(
                    space,
                    cmd.cdm_ctrl_stream_base,
                    cmd.cdm_ctrl_stream_end - cmd.cdm_ctrl_stream_base,
                    Access::Read,
                )?;
                sampler(space, cmd.sampler_heap, cmd.sampler_count, m5)?;
                attachments.validate(space)?;
                // M5 shader-context scratch has its own (Gen2) layout; G17P's stays disabled.
                let scratch = ScratchRequest::new(if m5 { 0 } else { cmd.scs_layout })?;
                let m5_scratch = if m5 {
                    super::fw::m5::compute::ScratchRequest::new(cmd.scs_layout)?
                } else {
                    super::fw::m5::compute::ScratchRequest::NONE
                };
                let g17p_intersection = intersection.copied().unwrap_or(IntersectionTables::NONE);
                if (scratch.enabled() || g17p_intersection.enabled()) && !variant.ray_traversal {
                    return Err(refuse_ray_traversal());
                }
                // The auxiliary allocation is the per-USC page count of the dispatch's SCS
                // storage, which the pool is sized for (`plan_compute_scs`). Without SCS there
                // is no such storage, as render's programs require.
                if !m5_scratch.enabled() && cmd.cdm_auxiliary_allocation != 0 {
                    return Err(EINVAL);
                }
                if g17p_intersection.enabled() {
                    require_range(space, g17p_intersection.pool, g17p_intersection.pool_bytes, Access::Read)?;
                    let code = g17p_intersection.default_program & 0x0000_ffff_ffff_ffff;
                    if code != 0 { require_range(space, code, 64, Access::Read)?; }
                }
                let m5_intersection = if m5 {
                    super::fw::m5::compute::IntersectionTables::new(
                        cmd.intersection_pool, cmd.intersection_pool_bytes,
                        cmd.intersection_first, cmd.intersection_count,
                        cmd.intersection_default_program, cmd.intersection_default_control)?
                } else {
                    super::fw::m5::compute::IntersectionTables::NONE
                };
                if m5_intersection.enabled() {
                    require_range(space, m5_intersection.pool, m5_intersection.pool_bytes, Access::Read)?;
                    let code = m5_intersection.default_program & 0x0000_ffff_ffff_ffff;
                    if code != 0 { require_range(space, code, 64, Access::Read)?; }
                }
                let intersections = if g17p_intersection.enabled() || m5_intersection.enabled() {
                    Some(KBox::new(
                        ComputeIntersections {
                            g17p: g17p_intersection,
                            m5: m5_intersection,
                        },
                        GFP_KERNEL_ACCOUNT,
                    )?)
                } else {
                    None
                };
                Ok(Validated::Compute {
                    long_job: super::timeout::select(
                        g17p_intersection.enabled() || m5_intersection.enabled(),
                        [false; 2],
                        as_build,
                    ),
                    intersections,
                    matrix_ops: cmd.flags & crate::file::DRM_ASAHI_COMPUTE_USES_MATRIX != 0,
                    query_access: cmd.flags & crate::file::DRM_ASAHI_COMPUTE_NO_QUERY_ACCESS == 0,
                    visible_completion: m5
                        && cmd.flags & crate::file::DRM_ASAHI_COMPUTE_VISIBLE_COMPLETION != 0,
                    resources: resources.cloned(), plan: None,
                    scratch,
                    m5_scratch,
                    cdm_auxiliary_allocation: cmd.cdm_auxiliary_allocation,
                    usc_base: window.base,
                    cdm_va: cmd.cdm_ctrl_stream_base,
                    cdm_end_va: cmd.cdm_ctrl_stream_end - 4,
                    sampler_heap_va: cmd.sampler_heap,
                    sampler_count: cmd.sampler_count,
                    attachments: ComputeAttachments::from_attachments(attachments)?,
                })
            }
        }
    }
}

/// Ray-traversal work on a firmware build that does not run it ([`super::fw::Variant`]).
fn refuse_ray_traversal() -> Error {
    kernel::pr_warn_once!("G17: ray-traversal work refused on this firmware\n");
    Error::from_errno(-(kernel::bindings::EOPNOTSUPP as i32))
}

#[kunit_tests(asahi_g17_attachments)]
mod attachment_tests {
    use super::*;

    /// A VM with nothing mapped.
    struct Unmapped;

    impl AddressSpace for Unmapped {
        fn covers(&self, _address: u64, _size: u64, _access: Access) -> bool {
            false
        }
    }

    fn list(ranges: &[(u64, u64)]) -> Attachments {
        let mut list = Attachments::EMPTY;
        for (slot, &(va, size)) in list.ranges.iter_mut().zip(ranges) {
            *slot = WriteRange { va, size };
            list.count += 1;
        }
        list
    }

    #[test]
    fn an_m5_hint_may_span_unmapped_gaps() {
        // One range over two attachments and the gap between them, as userspace merges more
        // attachments than a list holds.
        let merged = list(&[(0x1_0000_0000, 0x40_0000), (0x2_0000_0000, 0x1_0000_0000)]);
        assert_eq!(merged.validate_as(&Unmapped, AttachmentRule::Hint), Ok(()));
        assert_eq!(merged.validate_as(&Unmapped, AttachmentRule::Mapped), Err(EINVAL));
    }

    #[test]
    fn an_m5_hint_is_still_a_range() {
        assert_eq!(list(&[(0x1_0000_0000, 0)]).validate_hint(), Err(EINVAL));
        assert_eq!(list(&[(u64::MAX - 0xfff, 0x2000)]).validate_hint(), Err(EINVAL));
        assert_eq!(list(&[]).validate_hint(), Ok(()));
    }
}

#[kunit_tests(asahi_g17_stream)]
mod stream_tests {
    use super::*;

    const COMMANDS: usize = crate::file::MAX_COMMANDS_PER_SUBMISSION as usize;

    /// Appends a zeroed render command whose payload is `size` bytes long.
    fn push_render(stream: &mut KVVec<u8>, size: u16) {
        let render = uapi::drm_asahi_cmd_type_DRM_ASAHI_CMD_RENDER as u16;
        // cmd_type, size, vdm_barrier, cdm_barrier.
        for field in [render, size, 0, 0] {
            stream.extend_from_slice(&field.to_le_bytes(), GFP_KERNEL).unwrap();
        }
        stream.extend_with(size.into(), 0, GFP_KERNEL).unwrap();
    }

    fn parsed(stream: &[u8]) -> Result<usize> {
        let mut attachments = [Attachments::EMPTY; ATTACHMENT_KINDS];
        let mut parser = Parser::new(stream, &mut attachments);
        let mut count = 0;
        while parser.next()?.is_some() {
            count += 1;
        }
        parser.finish()?;
        Ok(count)
    }

    #[test]
    fn the_largest_work_commands_a_submission_holds_fit_the_stream_bound() {
        assert_eq!(size_of::<uapi::drm_asahi_cmd_header>(), 8);
        let mut stream = KVVec::new();
        for _ in 0..COMMANDS {
            push_render(&mut stream, u16::MAX);
        }
        assert_eq!(parsed(&stream), Ok(COMMANDS));
        assert!(stream.len() <= MAX_STREAM);
        // One more work command is refused, so the bound counts every command it may hold.
        push_render(&mut stream, size_of::<uapi::drm_asahi_cmd_render>() as u16);
        assert_eq!(parsed(&stream), Err(EINVAL));
    }

    #[test]
    fn parser_clears_reused_attachments_between_submissions() {
        let mut attachments = [Attachments::EMPTY; ATTACHMENT_KINDS];
        attachments[0].ranges[0] = WriteRange { va: 0x1_0000_0000, size: 0x4000 };
        attachments[0].count = 1;
        attachments[1].ranges[0] = WriteRange { va: 0x2_0000_0000, size: 0x4000 };
        attachments[1].count = 1;
        attachments[2].ranges[0] = WriteRange { va: 0x3_0000_0000, size: 0x4000 };
        attachments[2].count = 1;

        let mut stream = KVVec::new();
        push_render(&mut stream, size_of::<uapi::drm_asahi_cmd_render>() as u16);
        let mut parser = Parser::new(&stream, &mut attachments);
        let cmd = parser.next().unwrap().unwrap();
        match cmd.payload {
            Payload::Render(_, _, lists, ..) => {
                assert!(lists[0].as_slice().is_empty());
                assert!(lists[1].as_slice().is_empty());
            }
            Payload::Compute(..) => panic!("expected render command"),
        }
        assert!(parser.next().unwrap().is_none());
        assert!(parser.finish().is_ok());
        assert!(attachments[2].as_slice().is_empty());
    }

    #[test]
    fn compute_attachments_inline_and_spill_preserve_ranges() {
        let mut small = Attachments::EMPTY;
        for index in 0..INLINE_COMPUTE_ATTACHMENTS {
            small.ranges[index] = WriteRange {
                va: 0x1_0000_0000 + (index as u64) * 0x4000,
                size: 0x4000,
            };
        }
        small.count = INLINE_COMPUTE_ATTACHMENTS;
        let inline = ComputeAttachments::from_attachments(&small).unwrap();
        assert!(matches!(inline, ComputeAttachments::Inline { .. }));
        assert_eq!(inline.as_slice().len(), INLINE_COMPUTE_ATTACHMENTS);
        assert_eq!(inline.as_slice()[3].va, 0x1_0000_c000);

        let mut large = small;
        large.ranges[INLINE_COMPUTE_ATTACHMENTS] = WriteRange {
            va: 0x2_0000_0000,
            size: 0x8000,
        };
        large.count = INLINE_COMPUTE_ATTACHMENTS + 1;
        let spilled = ComputeAttachments::from_attachments(&large).unwrap();
        assert!(matches!(spilled, ComputeAttachments::Spilled(_)));
        assert_eq!(spilled.as_slice().len(), INLINE_COMPUTE_ATTACHMENTS + 1);
        assert_eq!(spilled.as_slice()[INLINE_COMPUTE_ATTACHMENTS].va, 0x2_0000_0000);
    }

    #[test]
    fn parser_handles_aligned_unaligned_and_short_render_streams() {
        let mut aligned = KVVec::new();
        push_render(&mut aligned, size_of::<uapi::drm_asahi_cmd_render>() as u16);
        // Set width_px = 1280 at offset 0 of the render payload (after the 8-byte header).
        let width_off = size_of::<uapi::drm_asahi_cmd_header>()
            + core::mem::offset_of!(uapi::drm_asahi_cmd_render, width_px);
        aligned[width_off..width_off + 2].copy_from_slice(&1280u16.to_le_bytes());

        let mut attachments = [Attachments::EMPTY; ATTACHMENT_KINDS];
        {
            let mut parser = Parser::new(&aligned, &mut attachments);
            let cmd = parser.next().unwrap().unwrap();
            match cmd.payload {
                Payload::Render(render, prefixes, _, ray_query, _) => {
                    assert_eq!(render.width_px, 1280);
                    assert!(prefixes.is_none());
                    assert!(ray_query.is_none());
                    assert_eq!(
                        core::ptr::from_ref(render).cast::<u8>(),
                        aligned.as_ptr().wrapping_add(size_of::<uapi::drm_asahi_cmd_header>())
                    );
                }
                Payload::Compute(..) => panic!("expected render command"),
            }
            assert!(parser.next().unwrap().is_none());
            assert!(parser.finish().is_ok());
        }

        // Shift by 1 byte to force the unaligned fallback path.
        let mut unaligned = KVVec::new();
        unaligned.push(0u8, GFP_KERNEL).unwrap();
        unaligned.extend_from_slice(&aligned, GFP_KERNEL).unwrap();
        {
            let mut parser = Parser::new(&unaligned[1..], &mut attachments);
            let cmd = parser.next().unwrap().unwrap();
            match cmd.payload {
                Payload::Render(render, prefixes, _, ray_query, _) => {
                    assert_eq!(render.width_px, 1280);
                    assert!(prefixes.is_none());
                    assert!(ray_query.is_none());
                }
                Payload::Compute(..) => panic!("expected render command"),
            }
            assert!(parser.next().unwrap().is_none());
            assert!(parser.finish().is_ok());
        }

        // Truncated (older UAPI) render payload exercises the short zero-extended fallback.
        let short_size = (core::mem::offset_of!(uapi::drm_asahi_cmd_render, width_px) + 4) as u16;
        let mut short = KVVec::new();
        push_render(&mut short, short_size);
        short[width_off..width_off + 2].copy_from_slice(&640u16.to_le_bytes());
        {
            let mut parser = Parser::new(&short, &mut attachments);
            let cmd = parser.next().unwrap().unwrap();
            match cmd.payload {
                Payload::Render(render, prefixes, _, ray_query, _) => {
                    assert_eq!(render.width_px, 640);
                    assert!(prefixes.is_none());
                    assert!(ray_query.is_none());
                }
                Payload::Compute(..) => panic!("expected render command"),
            }
            assert!(parser.next().unwrap().is_none());
            assert!(parser.finish().is_ok());
        }
    }

    #[test]
    fn variant_tile_buffer_limits() {
        use super::super::fw::variant::{V25F84, V25G83, V26A428, V26A428_M5, V26B123};

        struct Mapped;
        impl AddressSpace for Mapped {
            fn covers(&self, _address: u64, _size: u64, _access: Access) -> bool {
                true
            }
        }

        const USER_BASE: u64 = 0x10_0000_0000;
        let window = UscWindow { base: USER_BASE };
        let mut cmd: uapi::drm_asahi_cmd_render =
            // SAFETY: uapi::drm_asahi_cmd_render is a plain C struct; zero is valid.
            unsafe { core::mem::zeroed() };
        cmd.width_px = 64;
        cmd.height_px = 64;
        cmd.layers = 1;
        cmd.utile_width_px = 32;
        cmd.utile_height_px = 16;
        cmd.samples = 4;
        cmd.vdm_ctrl_stream_base = USER_BASE + 0x4000;
        cmd.isp_scissor_base = USER_BASE + 0x8000;
        cmd.bg.usc = 0x100;
        cmd.eot.usc = 0x200;
        cmd.partial_bg.usc = 0x300;
        cmd.partial_eot.usc = 0x400;

        // 24 B/sample * 32 * 16 * 4 = 49152 (48 KiB): accepted on A18 Pro (V26A428) and M5,
        // rejected on unmeasured M4 Pro/Max variants.
        cmd.sample_size_B = 24;
        let payload = Payload::Render(&cmd, None, [&Attachments::EMPTY; 2], None, None);
        assert!(payload.validate(&window, &V26A428, &Mapped).is_ok());
        assert!(payload.validate(&window, &V26A428_M5, &Mapped).is_ok());
        assert_eq!(payload.validate(&window, &V25G83, &Mapped).err(), Some(EINVAL));
        assert_eq!(payload.validate(&window, &V25F84, &Mapped).err(), Some(EINVAL));
        assert_eq!(payload.validate(&window, &V26B123, &Mapped).err(), Some(EINVAL));

        // 32 B/sample * 32 * 16 * 4 = 65536 (64 KiB): rejected on A18 Pro, accepted on M5.
        cmd.sample_size_B = 32;
        let payload = Payload::Render(&cmd, None, [&Attachments::EMPTY; 2], None, None);
        assert_eq!(payload.validate(&window, &V26A428, &Mapped).err(), Some(EINVAL));
        assert!(payload.validate(&window, &V26A428_M5, &Mapped).is_ok());

        // 16 B/sample * 32 * 16 * 4 = 32768 (32 KiB): accepted everywhere.
        cmd.sample_size_B = 16;
        let payload = Payload::Render(&cmd, None, [&Attachments::EMPTY; 2], None, None);
        assert!(payload.validate(&window, &V25G83, &Mapped).is_ok());

        // DRM_ASAHI_RENDER_WHOLE_ATTACHMENTS: accepted on M5 and 32-core T6041 26B123 only;
        // rejected on shared V26B123, T6040 (M4 Pro) 26B123, 40-core T6041 26B123, and older
        // G17P variants.
        let crate::g17::fw::variant::Firmware::Identified(t6041_builds) =
            crate::hw::t6041::CONFIG.firmware
        else {
            panic!("T6041 must identify its loaded firmware");
        };
        let t6041_40c_26b123 = t6041_builds[3].variant;
        let t6041_32c_26b123 = t6041_builds[4].variant;
        let crate::g17::fw::variant::Firmware::Identified(t6040_builds) =
            crate::hw::t6040::CONFIG.firmware
        else {
            panic!("T6040 must identify its loaded firmware");
        };
        let t6040_26b123 = t6040_builds
            .iter()
            .find(|b| b.os_version == [27, 2, 0])
            .expect("T6040 must list a 26B123 build")
            .variant;

        cmd.flags = WHOLE_ATTACHMENTS;
        let payload = Payload::Render(&cmd, None, [&Attachments::EMPTY; 2], None, None);
        assert!(payload.validate(&window, &V26A428_M5, &Mapped).is_ok());
        assert!(payload.validate(&window, t6041_32c_26b123, &Mapped).is_ok());
        assert_eq!(payload.validate(&window, t6041_40c_26b123, &Mapped).err(), Some(EINVAL));
        assert_eq!(payload.validate(&window, t6040_26b123, &Mapped).err(), Some(EINVAL));
        assert_eq!(payload.validate(&window, &V26B123, &Mapped).err(), Some(EINVAL));
        assert_eq!(payload.validate(&window, &V26A428, &Mapped).err(), Some(EINVAL));
        assert_eq!(payload.validate(&window, &V25G83, &Mapped).err(), Some(EINVAL));
        assert_eq!(payload.validate(&window, &V25F84, &Mapped).err(), Some(EINVAL));
    }

    #[test]
    fn parser_preserves_render_and_compute_timestamp_copies() {
        let mut attachments = [Attachments::EMPTY; ATTACHMENT_KINDS];
        let mut stream = KVVec::new();
        push_render(&mut stream, size_of::<uapi::drm_asahi_cmd_render>() as u16);
        let base = size_of::<uapi::drm_asahi_cmd_header>()
            + core::mem::offset_of!(uapi::drm_asahi_cmd_render, ts_frag_end_copies);
        for slot in 0..super::super::completion::MAX_TIMESTAMP_COPIES {
            let at = base + slot * size_of::<uapi::drm_asahi_timestamp>();
            let handle = (slot as u32) + 10;
            let offset = (slot as u32) * 8;
            stream[at..at + 4].copy_from_slice(&handle.to_le_bytes());
            stream[at + 4..at + 8].copy_from_slice(&offset.to_le_bytes());
        }
        {
            let mut parser = Parser::new(&stream, &mut attachments);
            let cmd = parser.next().unwrap().unwrap();
            match cmd.payload {
                Payload::Render(render, ..) => {
                    for slot in 0..super::super::completion::MAX_TIMESTAMP_COPIES {
                        assert_eq!(render.ts_frag_end_copies[slot].handle, (slot as u32) + 10);
                        assert_eq!(render.ts_frag_end_copies[slot].offset, (slot as u32) * 8);
                    }
                }
                Payload::Compute(..) => panic!("expected render command"),
            }
            assert!(parser.next().unwrap().is_none());
            assert!(parser.finish().is_ok());
        }

        let mut cstream = KVVec::new();
        let compute_type = uapi::drm_asahi_cmd_type_DRM_ASAHI_CMD_COMPUTE as u16;
        let csize = size_of::<uapi::drm_asahi_cmd_compute>() as u16;
        for field in [compute_type, csize, 0, 0] {
            cstream.extend_from_slice(&field.to_le_bytes(), GFP_KERNEL).unwrap();
        }
        cstream.extend_with(csize.into(), 0, GFP_KERNEL).unwrap();
        let cbase = size_of::<uapi::drm_asahi_cmd_header>()
            + core::mem::offset_of!(uapi::drm_asahi_cmd_compute, ts_end_copies);
        for slot in 0..super::super::completion::MAX_TIMESTAMP_COPIES {
            let at = cbase + slot * size_of::<uapi::drm_asahi_timestamp>();
            let handle = (slot as u32) + 20;
            let offset = (slot as u32) * 16;
            cstream[at..at + 4].copy_from_slice(&handle.to_le_bytes());
            cstream[at + 4..at + 8].copy_from_slice(&offset.to_le_bytes());
        }
        {
            let mut parser = Parser::new(&cstream, &mut attachments);
            let cmd = parser.next().unwrap().unwrap();
            match cmd.payload {
                Payload::Compute(compute, ..) => {
                    for slot in 0..super::super::completion::MAX_TIMESTAMP_COPIES {
                        assert_eq!(compute.ts_end_copies[slot].handle, (slot as u32) + 20);
                        assert_eq!(compute.ts_end_copies[slot].offset, (slot as u32) * 16);
                    }
                }
                Payload::Render(..) => panic!("expected compute command"),
            }
            assert!(parser.next().unwrap().is_none());
            assert!(parser.finish().is_ok());
        }
    }
}
