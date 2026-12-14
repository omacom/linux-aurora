// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! G14 firmware render command and parameter buffer encoders.
//!
//! The TA and fragment data masters consume distinct records. The render runtime owns both
//! records and the scene until both queues retire. Each logical queue owns its parameter
//! buffer, including the firmware-written page and block cursors, across submissions.

use crate::alloc::Allocator as _;
use crate::fw::types::GpuArray;
use crate::g14_v27_2_abi::{self as abi, RenderCommand, RenderLayout};
use crate::gpu::QueueInfo;
use crate::m3::agx_attachments::Attachments;
use crate::m3::agx_uapi::UapiRenderCommand;
use crate::{buffer, fw};
use core::mem::offset_of;
use core::sync::atomic::{AtomicU64, Ordering};
use kernel::{
    device, new_mutex,
    prelude::*,
    sync::{Arc, Mutex},
};

type Rv = fw::vertex::raw::RunVertexG14V13_5<'static>;
type Rv13 = fw::vertex::raw::RunVertexG13V13_5<'static>;
type Rf = fw::fragment::raw::RunFragmentG14V13_5<'static>;
type Rf13 = fw::fragment::raw::RunFragmentG13V13_5<'static>;
type Meta = fw::job::raw::JobMeta;

const TILECTL_DISABLE_CLUSTERING: u32 = 1 << 0;

/// G14G scene words the driver sets: the user buffer and the statistics.
const SCENE_USER_BUFFER: usize = 0x18;
const SCENE_STATISTICS: usize = 0x30;
/// The G14G scene word StartFragment names (+0x2c).
const SCENE_FRAGMENT_WORD: usize = 0x3c;
/// G14G TA job parameters 1 and tiling parameters, which StartVertex names at +0xc and +0x4.
const VERTEX_JOB_PARAMETERS1: usize = 0x38;
const VERTEX_TILING: usize = 0x3bc;
/// G14G 3D job parameters 1 and 2, which StartFragment names at +0xc and +0x4.
const FRAGMENT_JOB_PARAMETERS1: usize = 0x80;
const FRAGMENT_JOB_PARAMETERS2: usize = 0x3c8;

pub(crate) const INITBUF_AT: usize = 0xf00;
pub(crate) const OWN_BARRIER_AT: usize = 0xf40;
pub(crate) const OWN_BARRIER_SIZE: usize = 0x40;
/// G14 stamp dependency queued on FS immediately before RunFragment.
pub(crate) fn encode_own_barrier(
    record: &mut [u8],
    ta: &QueueInfo,
    ta_target: u32,
    fs_target: u32,
) {
    put32(record, 0, 4);
    put64(record, 0x04, ta.fw_stamp);
    put64(record, 0x0c, ta.fw_stamp);
    put32(record, 0x14, ta_target);
    put32(record, 0x20, ta.slot);
    put32(record, 0x24, fs_target);
}

struct Binding {
    info: GpuArray<u8>,
    slot: u32,
    blocks: u32,
    initialized: bool,
}

pub(crate) struct QueueRender {
    graph: Arc<crate::gpu::GpuManagerG14V13_5>,
    buffer: buffer::BufferG14V13_5,
    ualloc: Arc<Mutex<crate::alloc::DefaultAllocator>>,
    binding: Pin<KBox<Mutex<Option<Binding>>>>,
    /// Runtime publication turn when a packet of this queue was last published, for priority aging.
    last_served: AtomicU64,
}

pub(crate) struct Prep {
    scene: buffer::SceneG14V13_5,
    aux_fb: GpuArray<u8>,
    tile: buffer::TileInfo,
    scene27: GpuArray<u8>,
    /// The TA control word the scene names (G14X, [`RenderLayout::scene_control_words`]).
    control_word: Option<GpuArray<u8>>,
    info_va: u64,
    usc: u64,
    gpu_gen: crate::hw::GpuGen,
    render: &'static RenderLayout,
    tiling_control: u32,
    core_masks: [u32; 2],
    pub(crate) buffer_op: Option<BufferOp>,
}

#[derive(Clone, Copy)]
pub(crate) enum BufferOp {
    Rebuild,
    Grow,
}

impl Prep {
    pub(crate) fn slot(&self) -> u32 {
        self.scene.slot()
    }

    /// Clears the tiler's TPC storage after a firmware recovery stopped the tiler.
    /// Zeroes the scene's TPC after a firmware recovery stopped its tiler.
    ///
    /// # Safety
    ///
    /// As [`crate::buffer::Scene::clear_tpc`].
    pub(crate) unsafe fn clear_tpc(&self) -> Result {
        // SAFETY: forwarded from the caller.
        unsafe { self.scene.clear_tpc(self.tile.tpc_size) }
    }
}

fn to_cmdbuf(r: &UapiRenderCommand) -> kernel::uapi::drm_asahi_cmd_render {
    // SAFETY: the UAPI struct is plain data; all-zero is a valid value.
    let mut c: kernel::uapi::drm_asahi_cmd_render = unsafe { core::mem::zeroed() };
    // This path has one cluster. The shared tiler only needs dimensions and sample geometry.
    c.isp_zls_pixels = r.depth_dimensions;
    c.width_px = r.width;
    c.height_px = r.height;
    c.layers = r.layers;
    c.utile_width_px = r.utile_width;
    c.utile_height_px = r.utile_height;
    c.samples = r.samples;
    c.sample_size_B = r.sample_size;
    c.ppp_ctrl = r.ppp_control;
    c.ppp_multisamplectl = r.multisample_control;
    // The tiling parameters carry the vertex helper's configuration, as in the 13.5 command.
    c.vertex_helper.cfg = r.vertex_helper.config;
    c
}

impl QueueRender {
    pub(crate) fn new(
        graph: Arc<crate::gpu::GpuManagerG14V13_5>,
        ualloc: Arc<Mutex<crate::alloc::DefaultAllocator>>,
        ualloc_priv: Arc<Mutex<crate::alloc::DefaultAllocator>>,
    ) -> Result<Self> {
        let buffer = graph.new_render_buffer(ualloc.clone(), ualloc_priv)?;
        Ok(Self {
            graph,
            buffer,
            ualloc,
            binding: KBox::pin_init(new_mutex!(None), GFP_KERNEL)?,
            last_served: AtomicU64::new(0),
        })
    }

    pub(crate) fn last_served(&self) -> u64 {
        self.last_served.load(Ordering::Relaxed)
    }

    pub(crate) fn note_served(&self, turn: u64) {
        self.last_served.store(turn, Ordering::Relaxed);
    }

    /// A new parameter buffer binding or producer update waits for existing scenes to retire.
    pub(crate) fn prepare(&self, r: &UapiRenderCommand, usc: u64, buffer_busy: bool)
        -> Result<Option<Prep>>
    {
        let clusters =
            <crate::gpu::GpuManagerG14V13_5 as crate::gpu::GpuManager>::get_dyncfg(&self.graph)
                .id
                .num_clusters;
        let cfg = <crate::gpu::GpuManagerG14V13_5 as crate::gpu::GpuManager>::get_cfg(&self.graph);
        let render = &crate::g14_v27_2::family_layout(cfg)?.render;
        let tile = crate::queue::QueueInnerG14V13_5::get_tiling_params(&to_cmdbuf(r), clusters)?;
        if buffer_busy && !self.binding.lock().as_ref().is_some_and(|binding| {
            binding.initialized && binding.blocks == self.buffer.block_count()
                && binding.blocks as usize >= tile.min_tvb_blocks
        }) {
            return Ok(None);
        }
        self.buffer.ensure_parameter_blocks(tile.min_tvb_blocks)?;
        let mut alloc =
            <crate::gpu::GpuManagerG14V13_5 as crate::gpu::GpuManager>::alloc(&self.graph);
        let (_, scene) = self.buffer.new_scene(&mut alloc, &tile, None)?;
        let mut scene27 = alloc.shared.array_empty::<u8>(render.scene_bytes)?;
        let aux_fb = self.ualloc.lock().array_empty_tagged(0x8000, b"AXFB")?;
        let (user_buffer, stats) = scene.render_addresses();
        let scene_at = |offset: usize| render.scene_at(offset).ok_or(EINVAL);
        put64(scene27.as_mut_slice(), scene_at(SCENE_USER_BUFFER)?, user_buffer);
        put64(scene27.as_mut_slice(), scene_at(SCENE_STATISTICS)?, stats);
        // The G14S FinalizeVertex reads and clears the word the scene names at +0x8: a
        // firmware and GPU shared word, as the 13.5 G14X scene's control words.
        let control_word = if render.scene_control_words.is_empty() {
            None
        } else {
            let word = alloc.gpu.array_empty::<u8>(abi::CONTROL_WORD_BYTES)?;
            crate::pgtable::clean_poc(word.as_slice().as_ptr(), word.len());
            for &at in render.scene_control_words {
                let field = scene27.as_mut_slice().get_mut(at..at + 8).ok_or(EINVAL)?;
                field.copy_from_slice(&word.gpu_va().get().to_le_bytes());
            }
            Some(word)
        };
        crate::pgtable::clean_poc(scene27.as_slice().as_ptr(), scene27.len());
        crate::pgtable::poc_barrier();

        let mut guard = self.binding.lock();
        if guard
            .as_ref()
            .is_none_or(|binding| binding.slot != scene.slot())
            || scene.rebind()
        {
            // Remember a failed rebind too. The slot allocator may return the same token on retry.
            *guard = None;
            let mut info = alloc.shared.array_empty::<u8>(abi::RENDER_INFO_BYTES)?;
            let p = self.buffer.parameter_info();
            let record = info.as_mut_slice();
            // The G14G info words, at the family's places.
            let at = |offset: usize| render.info_at(offset).ok_or(EINVAL);
            put32(record, at(0x08)?, scene.slot());
            put64(record, at(0x18)?, p.page_list);
            put64(record, at(0x20)?, p.page_list);
            put32(record, at(0x28)?, p.page_list_size);
            put32(record, at(0x30)?, p.max_blocks);
            put64(record, at(0x3c)?, p.block_list);
            put64(record, at(0x44)?, p.block_control);
            put32(record, at(0x4c)?, u32::MAX);
            put32(record, at(0x50)?, p.block_size);
            put64(record, at(0x5c)?, p.counter);
            put32(record, at(0x74)?, p.max_pages);
            put32(record, at(0x78)?, p.max_linear_pages);
            crate::pgtable::clean_poc(record.as_ptr(), record.len());
            crate::pgtable::poc_barrier();
            *guard = Some(Binding {
                info,
                slot: scene.slot(),
                blocks: 0,
                initialized: false,
            });
        }
        let binding = guard.as_ref().ok_or(EIO)?;
        let buffer_op = if !binding.initialized {
            Some(BufferOp::Rebuild)
        } else if self.buffer.block_count() > binding.blocks {
            Some(BufferOp::Grow)
        } else {
            None
        };
        let dyncfg =
            <crate::gpu::GpuManagerG14V13_5 as crate::gpu::GpuManager>::get_dyncfg(&self.graph);
        let core_masks = [
            *dyncfg.id.core_masks_packed.first().unwrap_or(&0),
            *dyncfg.id.core_masks_packed.get(1).unwrap_or(&0),
        ];
        Ok(Some(Prep {
            scene,
            aux_fb,
            tile,
            scene27,
            control_word,
            info_va: binding.info.gpu_va().get(),
            usc,
            gpu_gen: cfg.gpu_gen,
            render,
            tiling_control: cfg.render.tiling_control | TILECTL_DISABLE_CLUSTERING,
            core_masks,
            buffer_op,
        }))
    }

    pub(crate) fn published(&self) {
        if let Some(binding) = Option::as_mut(&mut *self.binding.lock()) {
            binding.initialized = true;
            binding.blocks = self.buffer.block_count();
            self.buffer.increment_parameter_counter();
        }
    }

    /// For a recovery that stopped this queue's render `p`: the scene, its TA control word and
    /// the parameter-buffer info as the firmware left them (no MMIO). The G14S firmware keeps
    /// TAs started at info +0x14, TAs finalized at +0x10 and 3Ds finalized at +0x0, and rebuilds
    /// the buffer only while +0x0 == +0x10 and +0x14 == 0 (its TA check).
    pub(crate) fn log_recovery(&self, dev: &device::Device, p: &Prep) {
        let scene = nonzero_words(&p.scene27);
        let control = p.control_word.as_ref().map(nonzero_words);
        dev_err!(dev, "GPU: render recovery: scene {:#x} {:x?}, TA control word {:x?}\n",
                 p.scene27.gpu_va().get(), &scene[..], control.as_deref());
        if let Some(binding) = self.binding.lock().as_ref() {
            let info = nonzero_words(&binding.info);
            dev_err!(dev, "GPU: render recovery: parameter buffer info {:#x} (slot {}, blocks {}) \
                           {:x?}\n",
                     binding.info.gpu_va().get(), binding.slot, binding.blocks, &info[..]);
        }
    }

    /// A running TA can request more backing. The firmware computes the page list itself.
    pub(crate) fn grow(&self) -> Result<bool> {
        let mut guard = self.binding.lock();
        let binding = Option::as_mut(&mut *guard).ok_or(EIO)?;
        let count = self.buffer.block_count() as usize;
        let grown = self.buffer.ensure_parameter_blocks(count + 1)?;
        binding.blocks = self.buffer.block_count();
        Ok(grown)
    }
}

fn put32(b: &mut [u8], at: usize, v: u32) {
    b[at..at + 4].copy_from_slice(&v.to_le_bytes());
}
fn put64(b: &mut [u8], at: usize, v: u64) {
    b[at..at + 8].copy_from_slice(&v.to_le_bytes());
}

/// The non-zero 32-bit words of a firmware-shared record, invalidated first, as (offset,
/// value): at most 40 of them. Logging only.
fn nonzero_words(a: &GpuArray<u8>) -> KVec<(usize, u32)> {
    let mut words = KVec::new();
    let len = a.len() & !3;
    crate::pgtable::clean_invalidate_poc(a.as_slice().as_ptr(), len);
    crate::pgtable::poc_barrier();
    for at in (0..len).step_by(4) {
        match a.shared_index(at).map(|word| word.load(Ordering::Acquire)) {
            Ok(0) | Err(_) => {}
            Ok(value) => {
                if words.len() == 40 || words.push((at, value), GFP_KERNEL).is_err() {
                    break;
                }
            }
        }
    }
    words
}

/// Inputs both records share.
pub(crate) struct Common {
    pub(crate) cmd_va: u64,
    pub(crate) stream_va: u64,
    pub(crate) tracking: u64,
    pub(crate) timestamps: u64,
    pub(crate) context: u32,
    pub(crate) sequence: u64,
    pub(crate) stamp_value: u32,
}

/// Header shared by every 27.2 record (as compute): type, sequence, context, tracking.
fn header(b: &mut [u8], kind: u32, c: &Common) {
    put32(b, 0, kind);
    put64(b, 4, c.sequence);
    put32(b, 0xc, c.context);
    put64(b, 0x10, c.tracking);
}

/// Write the destinations used by both internal timestamp paths. `user` names the command's
/// pair of user destinations, or is 0 ([`crate::g14_v27_2_abi::user_timestamp_pointer`]).
fn timestamp_op(
    s: &mut [u8],
    at: usize,
    start: bool,
    q: &QueueInfo,
    command_time: u64,
    ts_pointers: u64,
    internal0: u64,
    internal1: u64,
    user: u64,
) {
    put32(s, at, if start { 0x8000_0003 } else { 3 });
    put64(s, at + 0x04, command_time);
    put64(s, at + 0x0c, ts_pointers);
    put64(
        s,
        at + 0x14,
        if start { ts_pointers } else { ts_pointers + 8 },
    );
    put64(s, at + 0x1c, q.queue);
    put64(s, at + 0x24, user);
    put64(s, at + 0x2c, internal0);
    put64(s, at + 0x34, internal1);
}

pub(crate) fn encode_buffer_op(rec: &mut [u8], c: &Common, p: &Prep, op: BufferOp) {
    put32(
        rec,
        0,
        match op {
            BufferOp::Rebuild => 6,
            BufferOp::Grow => 5,
        },
    );
    put32(rec, 4, c.context);
    put32(rec, 8, p.slot());
    // Rebuild is a range operation with zero count. Grow uses the published block producer.
    let info = match op {
        BufferOp::Rebuild => 0x14,
        BufferOp::Grow => 0x0c,
    };
    put64(rec, info, p.info_va);
    put32(rec, info + 8, c.stamp_value);
}

/// Encodes the tiler command and its stream. The fragment stamp is its wakeup target.
///
/// Command and Start record words are written at their G14G offsets and mapped through the
/// family's [`RenderCommand`]; a G14X command carries the register list in place of the G14G
/// job parameters 1 and tiling parameters.
#[allow(clippy::too_many_arguments)]
pub(crate) fn encode_vertex(
    cmd: &mut [u8],
    stream: &mut [u8],
    c: &Common,
    q: &QueueInfo,
    vertex_state: u64,
    r: &UapiRenderCommand,
    p: &Prep,
    frag_stamp: u32,
    frag_slot: u32,
    timestamps: [u64; 2],
    attachments: &Attachments,
) -> Result {
    let l: &RenderCommand = &p.render.vertex;
    if cmd.len() < l.bytes || stream.len() < abi::VERTEX_STREAM_BYTES {
        return Err(EINVAL);
    }
    let at = |offset: usize| l.at(offset).ok_or(EINVAL);
    let va = |offset: usize| at(offset).map(|o| c.cmd_va + o as u64);
    let jp2 = |field: usize| 0x488 + field - offset_of!(Rv, job_params2);
    header(cmd, 0, c);
    let scene = &p.scene;
    let (info_va, scene_va) = (p.info_va, p.scene27.gpu_va().get());
    // StartVertex and FinalizeVertex point past the state header word.
    let vertex_state = vertex_state + l.statistics;
    let samples_log2 = match r.samples {
        1 => 0,
        2 => 1,
        4 => 2,
        _ => return Err(EINVAL),
    };
    let utile_config =
        ((p.tile.utile_width / 16) << 12) | ((p.tile.utile_height / 16) << 14) | samples_log2;
    put32(cmd, at(0x18)?, scene.slot());
    put64(cmd, at(0x20)?, info_va);
    put64(cmd, at(0x28)?, scene_va);
    put64(cmd, at(0x30)?, scene.kernel_buffer_pointer().into());
    // JobParameters1 at 0x38, 13.5 G13 or G14 internal layout.
    macro_rules! write_vtx_jp1 {
        ($R:ty) => {{
            let jp1 = |field: usize| 0x38 + field - offset_of!($R, job_params1);
            put64(cmd, jp1(offset_of!($R, job_params1.unk_0)), 0x200);
            put32(cmd, jp1(offset_of!($R, job_params1.unk_8)), 0x1e3c_e508);
            put32(cmd, jp1(offset_of!($R, job_params1.unk_c)), 0x1e3c_e508);
            put64(
                cmd,
                jp1(offset_of!($R, job_params1.tvb_tilemap)),
                scene.tvb_tilemap_pointer().into(),
            );
            put64(
                cmd,
                jp1(offset_of!($R, job_params1.tpc)),
                scene.tpc_pointer().into(),
            );
            put64(
                cmd,
                jp1(offset_of!($R, job_params1.tvb_heapmeta)),
                scene
                    .tvb_heapmeta_pointer()
                    .or(0x8000_0000_0000_0000)
                    .into(),
            );
            put64(
                cmd,
                jp1(offset_of!($R, job_params1.iogpu_unk_54)),
                0x3a_0012_006b_0003,
            );
            put64(cmd, jp1(offset_of!($R, job_params1.iogpu_unk_56)), 1);
            put32(
                cmd,
                jp1(offset_of!($R, job_params1.utile_config)),
                utile_config,
            );
            put64(
                cmd,
                jp1(offset_of!($R, job_params1.ppp_multisamplectl)),
                r.multisample_control,
            );
            put64(
                cmd,
                jp1(offset_of!($R, job_params1.tvb_layermeta)),
                scene.tvb_layermeta_pointer().into(),
            );
            put64(
                cmd,
                jp1(offset_of!($R, job_params1.preempt_buf1)),
                scene.preempt_buf_1_pointer().into(),
            );
            put64(
                cmd,
                jp1(offset_of!($R, job_params1.preempt_buf2)),
                scene.preempt_buf_2_pointer().into(),
            );
            put64(cmd, jp1(offset_of!($R, job_params1.unk_80)), 1);
            put64(
                cmd,
                jp1(offset_of!($R, job_params1.preempt_buf3)),
                scene.preempt_buf_3_pointer().or(0x4_0000_0000_0000).into(),
            );
            put64(
                cmd,
                jp1(offset_of!($R, job_params1.vdm_ctrl_stream_base)),
                r.vdm_base,
            );
            put64(
                cmd,
                jp1(offset_of!($R, job_params1.usc_exec_base_ta)),
                p.usc,
            );
            put64(cmd, jp1(offset_of!($R, job_params1.unk_f8)), 0x8c60);
            put32(
                cmd,
                jp1(offset_of!($R, job_params1.helper_program)),
                r.vertex_helper.binary,
            );
            put64(
                cmd,
                jp1(offset_of!($R, job_params1.helper_arg)),
                r.vertex_helper.data,
            );
            put32(cmd, jp1(offset_of!($R, job_params1.unk_118)), 0x1c);
        }};
    }
    match l.registers {
        None if p.gpu_gen == crate::hw::GpuGen::G13 => {
            write_vtx_jp1!(Rv13);
            let jp1 = |field: usize| 0x38 + field - offset_of!(Rv13, job_params1);
            let mask_off = jp1(offset_of!(Rv13, job_params1.core_mask));
            put32(cmd, mask_off, p.core_masks[0]);
            put32(cmd, mask_off + 4, p.core_masks[1]);
            put32(
                cmd,
                jp1(offset_of!(Rv13, job_params1.tiling_control)),
                p.tiling_control,
            );
            put64(
                cmd,
                jp1(offset_of!(Rv13, job_params1.unk_f0)),
                0x1c + u64::from(crate::util::align(p.tile.meta1_blocks, 4)),
            );
        }
        None => write_vtx_jp1!(Rv),
        Some(list) => encode_vertex_registers(cmd, c.cmd_va, list, r, p, utile_config)?,
    }
    if l.registers.is_none() {
        // Tiling parameters at 0x3bc (13.5 block), + the new word at +0x30.
        let tiling = VERTEX_TILING;
        let n = core::mem::size_of::<fw::vertex::raw::TilingParameters>();
        // SAFETY: `TilingParameters` is a `repr(C)` plain-data struct of `n` bytes.
        let src = unsafe {
            core::slice::from_raw_parts(core::ptr::from_ref(&p.tile.params).cast::<u8>(), n)
        };
        cmd[tiling..tiling + n].copy_from_slice(src);
        put32(cmd, tiling + 0x30, scene.slot());
    }
    put64(cmd, at(0x45c)?, scene.tpc_pointer().into());
    put64(cmd, at(0x464)?, p.tile.tpc_size as u64);
    let mseq = at(0x46c)?;
    const STREAM: u32 = abi::VERTEX_STREAM_BYTES as u32;
    put64(cmd, mseq, c.stream_va);
    put32(cmd, mseq + 8, STREAM);
    put32(cmd, at(0x478)?, frag_slot);
    put32(cmd, at(0x47c)?, frag_stamp);
    put64(
        cmd,
        at(jp2(offset_of!(Rv, job_params2.preempt_buf1)))?,
        scene.preempt_buf_1_pointer().into(),
    );
    put32(cmd, at(0x544)?, u32::MAX);
    put64(cmd, at(0x558)?, r.sampler_heap);
    put32(cmd, at(0x560)?, u32::from(r.sampler_count));
    put32(
        cmd,
        at(0x564)?,
        abi::compute_sampler_max(u32::from(r.sampler_count)),
    );
    // Allow a synchronous parameter-buffer request.
    put32(cmd, at(0x570)?, 1);
    // Vertex shader scratch flag: 13.5 uses_scratch is 8 bytes past sync_grow (0x570 -> 0x578).
    const _: () = assert!(offset_of!(Rv, uses_scratch) - offset_of!(Rv, sync_grow) == 8);
    put32(cmd, at(0x578)?, u32::from(r.flags & 1 != 0));
    // Job meta at 0x580.
    put64(cmd, at(0x584)?, q.stamp);
    put64(cmd, at(0x58c)?, q.fw_stamp);
    put32(cmd, at(0x594)?, c.stamp_value);
    put32(cmd, at(0x598)?, q.slot);
    // flush_stamps: the firmware's per-queue completion walk stops at a command whose meta
    // leaves this clear, so the host stamp is never written and later commands never retire.
    put32(cmd, at(0x5a0)?, 1);
    // The event-control index is independent of the completion stamp slot.
    put64(cmd, at(0x5a4)?, 0); // uuid (compute leaves it 0)
    let command_time = va(0x5cc)?;
    let ts = va(0x5d4)?;
    put64(cmd, at(0x5d4)?, c.timestamps);
    put64(cmd, at(0x5dc)?, c.timestamps + 8);
    put64(cmd, at(0x5e4)?, timestamps[0]);
    put64(cmd, at(0x5ec)?, timestamps[1]);
    let user = abi::user_timestamp_pointer(va(0x5e4)?, timestamps);
    let internal0 = va(0x61c)?;
    let internal1 = va(0x538)?;
    let flag = va(0x568)?;
    let unk_pointee = va(0x480)?;
    let unk_buf_0 = va(0x5b4)?;

    // Stream: StartVertex (0x19c, G14X 0x1a4), Timestamp, wait for the vertex pipe, Timestamp,
    // FinalizeVertex (0x9c), end.
    let s = stream;
    let sv = |offset: usize| l.start_at(offset).ok_or(EINVAL);
    put32(s, 0, 5);
    match l.registers {
        None => {
            put64(s, 0x04, c.cmd_va + VERTEX_TILING as u64);
            put64(s, 0x0c, c.cmd_va + VERTEX_JOB_PARAMETERS1 as u64);
        }
        Some(list) => put64(s, abi::START_REGISTERS, c.cmd_va + list as u64),
    }
    put64(s, sv(0x14)?, info_va);
    put64(s, sv(0x1c)?, scene_va);
    put64(s, sv(0x24)?, vertex_state);
    put64(s, sv(0x2c)?, q.queue);
    put64(s, sv(0x34)?, flag);
    put32(s, sv(0x3c)?, c.context);
    put32(s, sv(0x40)?, 1);
    put32(s, sv(0x48)?, scene.slot());
    // Match the command metadata: the default event-control index is zero.
    put64(s, sv(0x5c)?, unk_pointee);
    put64(s, sv(0x64)?, unk_buf_0);
    let list = sv(0x80)?;
    s[list..list + 0x100].copy_from_slice(&attachments.0[..0x100]);
    put32(s, sv(0x180)?, u32::from(attachments.count()));
    put64(s, sv(0x188)?, c.sequence);
    put32(s, sv(0x190)?, q.slot);
    put32(s, sv(0x194)?, 1); // The tiler command uses the single-cluster layout.
    let [first, wait, second, fin] = l.stream();
    timestamp_op(
        s,
        first,
        true,
        q,
        command_time,
        ts,
        internal0,
        internal1,
        user,
    );
    put32(s, wait, l.wait_for_idle);
    timestamp_op(
        s,
        second,
        false,
        q,
        command_time,
        ts,
        internal0,
        internal1,
        user,
    );
    put32(s, fin, 6);
    put64(s, fin + 0x04, scene_va);
    put64(s, fin + 0x0c, info_va);
    put64(s, fin + 0x14, vertex_state);
    put64(s, fin + 0x1c, q.queue);
    put64(s, fin + 0x24, flag);
    put32(s, fin + 0x2c, c.context);
    put64(s, fin + 0x34, unk_pointee);
    put64(s, fin + 0x48, q.fw_stamp);
    put32(s, fin + 0x50, c.stamp_value);
    put32(s, fin + 0x78, (-(fin as i32)) as u32);
    put64(s, fin + 0x8d, va(0x60c)?);
    put32(s, fin + abi::FINALIZE_VERTEX_RECORD, abi::STREAM_END);
    debug_assert!(fin + abi::FINALIZE_VERTEX_RECORD + 4 <= STREAM as usize);
    Ok(())
}

/// Writes the G14X TA register list at `list`, in the order of
/// [`abi::G14X_VERTEX_REGISTERS`], with the values the 13.5 G14X driver gives these registers
/// and the G14G words they replace.
fn encode_vertex_registers(
    cmd: &mut [u8],
    cmd_va: u64,
    list: usize,
    r: &UapiRenderCommand,
    p: &Prep,
    utile_config: u32,
) -> Result {
    let scene = &p.scene;
    let t = &p.tile.params;
    let tilemap: u64 = scene.tvb_tilemap_pointer().into();
    let cluster_tilemaps: u64 = scene.cluster_tilemaps_pointer().map_or(0, |a| a.into());
    let heapmeta: u64 = scene
        .tvb_heapmeta_pointer()
        .or(0x8000_0000_0000_0000)
        .into();
    let layermeta: u64 = scene.tvb_layermeta_pointer().into();
    let cluster_layermeta: u64 = scene
        .tvb_cluster_layermeta_pointer()
        .map_or(0, |a| a.into());
    let preempt1: u64 = scene.preempt_buf_1_pointer().into();
    let preempt2: u64 = scene.preempt_buf_2_pointer().into();
    let meta4: u64 = scene.meta_4_pointer().map_or(0, |a| a.into());
    let user_buffer = abi::user_buffer_register(scene.render_addresses().0);
    let control_word = abi::control_word_register(
        p.control_word.as_ref().ok_or(EINVAL)?.gpu_va().get(),
    );
    let values: [u64; abi::G14X_VERTEX_REGISTERS.len()] = [
        0x200,                                  // 0x10141, G14G job parameters 1 +0x0
        tilemap,                                // 0x1c039
        tilemap,                                // 0x1c9c8
        cluster_tilemaps,                       // 0x1c041
        cluster_tilemaps,                       // 0x1c9d0
        scene.tpc_pointer().into(),             // 0x1c0a1, TE_TPC_ADDR
        heapmeta,                               // 0x1c031
        heapmeta,                               // 0x1c9c0
        0x3a_0012_006b_0003,                    // 0x1c051, 13.5 iogpu_unk_54
        1,                                      // 0x1c061, 13.5 iogpu_unk_56
        utile_config.into(),                    // 0x10149
        r.multisample_control,                  // 0x10139, PPP_MULTISAMPLECTL
        preempt1,                               // 0x10111
        preempt1,                               // 0x1c9b0
        preempt2,                               // 0x10119
        preempt2,                               // 0x1c9b8
        1,                                      // 0x1c958, G14G job parameters 1 +0x80
        scene.preempt_buf_3_pointer().or(0x4_0000_0000_0000).into(), // 0x1c950
        0,                                      // 0x1c930
        r.vdm_base,                             // 0x1c880, VDM_CTRL_STREAM_BASE
        0,                                      // 0x1c898
        scene.meta_2_pointer().map_or(0, |a| a.into()), // 0x1c948
        scene.meta_3_pointer().map_or(0, |a| a.into()), // 0x1c888
        p.tiling_control.into(),                // 0x1c890
        4,                                      // 0x1c918, 13.5 G14X tiling_control_2
        layermeta,                              // 0x1c079
        layermeta,                              // 0x1c9d8
        cluster_layermeta,                      // 0x1c089
        cluster_layermeta,                      // 0x1c9e0
        meta4,                                  // 0x16c41
        meta4,                                  // 0x1ca40
        0x1c,                                   // 0x1c9a8, 13.5 G14X vtx_unk_f0
        scene.meta_1_pointer().map_or(0, |a| a.into()), // 0x1c920
        0,                                      // 0x10151
        0,                                      // 0x1c199
        0,                                      // 0x1c1a1
        0,                                      // 0x1c1a9
        0,                                      // 0x1c1b1
        0,                                      // 0x1c1b9
        p.usc,                                  // 0x10061, USC_EXEC_BASE_TA
        r.vertex_helper.binary.into(),          // 0x11801
        r.vertex_helper.data,                   // 0x11809
        r.vertex_helper.config.into(),          // 0x11f71
        scene.slot().into(),                    // 0x1c830, G14G tiling parameters +0x30
        user_buffer,                            // 0x1ca30, the scene's user buffer
        user_buffer,                            // 0x16c39
        control_word,                           // 0x1c910, the scene's control word, enabled
        t.rgn_size.into(),                      // 0x1c0b1, TE_PSG
        t.rgn_size.into(),                      // 0x1c850
        t.unk_4.into(),                         // 0x10131
        t.ppp_ctrl.into(),                      // 0x10121, PPP_CTRL
        u64::from(t.x_max) | (u64::from(t.y_max) << 16), // 0x10129, PPP_SCREEN
        t.te_screen.into(),                     // 0x101b9, TE_SCREEN
        t.te_mtile1.into(),                     // 0x1c069, TE_MTILE1
        t.te_mtile2.into(),                     // 0x1c071, TE_MTILE2
        t.tiles_per_mtile.into(),               // 0x1c081, TE_MTILE
        t.tpc_stride.into(),                    // 0x1c0a9, TE_TPC
        t.unk_24.into(),                        // 0x10171
        t.unk_28.into(),                        // 0x10169
        0x1c,                                   // 0x12099, G14G job parameters 1 +0x118
        (t.unk_28 & 0x4fff).into(),             // 0x1c9e8, 0x10169's value under mask 0x4fff
        0,                                      // 0x1ca10, uuid (0) | submission word (0)
        0,                                      // 0x14a1, as 0x1ca10
    ];
    let array = cmd.get_mut(list..list + abi::REGISTER_LIST_BYTES).ok_or(EINVAL)?;
    if abi::encode_registers(array, cmd_va + list as u64, &abi::G14X_VERTEX_REGISTERS, &values) {
        Ok(())
    } else {
        Err(EINVAL)
    }
}

/// Translate the legacy common fragment fields around the wider metadata and sampler tail.
const fn frag_at(offset: usize) -> usize {
    let meta = offset_of!(Rf, meta);
    let event_seq = meta + offset_of!(Meta, event_seq);
    if offset < FRAG_SAMPLERS13 {
        offset
    } else if offset < meta {
        offset + 0x10
    } else if offset < event_seq {
        offset + 0x14
    } else {
        offset + 0x18
    }
}

/// 13.5 offset of the sampler array (encoder_params), where the 27.2 +0x10 band starts.
const FRAG_SAMPLERS13: usize = 0x8ac;
/// 27.2 fragment stream: op 7 (0x1b4, G14X 0x1bc), Timestamp, wait for idle, Timestamp,
/// op 8 (0xbc), end.
const FRAG_STREAM: u32 = abi::FRAGMENT_STREAM_BYTES as u32;
/// The 13.5 auxiliary framebuffer word (`AuxFBInfo::unk3`), G14X register 0x15049.
const AUX_FB_UNK3: u64 = 0x10_0000;

/// Encodes the fragment command and its stream.
///
/// Command words are written at their 13.5 offsets, translated to the G14G 27.2 command
/// ([`frag_at`]) and mapped through the family's [`RenderCommand`]; a G14X command carries the
/// register list in place of the G14G job parameters 1 and 2.
#[allow(clippy::too_many_arguments)]
pub(crate) fn encode_fragment(
    cmd: &mut [u8],
    stream: &mut [u8],
    c: &Common,
    q: &QueueInfo,
    fragment_state: u64,
    r: &UapiRenderCommand,
    p: &Prep,
    timestamps: [u64; 2],
    attachments: &Attachments,
) -> Result {
    let l: &RenderCommand = &p.render.fragment;
    let fragment_state = fragment_state + l.statistics;
    // Anchors of the 13.5 layout this mapping assumes.
    if offset_of!(Rf, meta) != 0x8d0
        || offset_of!(Rf, encoder_params) + offset_of!(fw::job::raw::EncoderParams, sampler_array)
            != FRAG_SAMPLERS13
        || offset_of!(Rf, job_params1) != FRAGMENT_JOB_PARAMETERS1
        || offset_of!(Rf, job_params2) != FRAGMENT_JOB_PARAMETERS2
        || offset_of!(Rf, job_params3) != 0x4b8
        || cmd.len() < l.bytes
        || stream.len() < FRAG_STREAM as usize
    {
        return Err(EINVAL);
    }
    let scene = &p.scene;
    let samples_log2 = match r.samples {
        1 => 0u32,
        2 => 1,
        4 => 2,
        _ => return Err(EINVAL),
    };
    let utile_config =
        ((p.tile.utile_width / 16) << 12) | ((p.tile.utile_height / 16) << 14) | samples_log2;
    let mut tile_config: u64 = 0x280;
    if r.layers > 1 {
        tile_config |= 1;
    }
    if r.flags & 2 != 0 {
        tile_config |= 0x10000;
    } // process empty tiles
    let pixels_per_utile = u32::from(r.utile_width) * u32::from(r.utile_height);
    let tib_blocks = (u32::from(r.sample_size) * (pixels_per_utile << samples_log2)).div_ceil(2048);
    let isp_ctl = 0xc000u32 | (r.flags & (1 << 18)); // depth bias is integer
    let rgn_size = u64::from(p.tile.params.rgn_size);
    let (info_va, scene_va) = (p.info_va, p.scene27.gpu_va().get());
    // G14G 27.2 offsets to the family's, and 13.5 offsets to the family's.
    let at = |o: usize| l.at(o).ok_or(EINVAL);
    let fat = |o13: usize| at(frag_at(o13));
    let va = |o: usize| at(o).map(|a| c.cmd_va + a as u64);
    let w32 = |b: &mut [u8], o13: usize, v: u32| -> Result {
        put32(b, fat(o13)?, v);
        Ok(())
    };
    let w64 = |b: &mut [u8], o13: usize, v: u64| -> Result {
        put64(b, fat(o13)?, v);
        Ok(())
    };
    let w16 = |b: &mut [u8], o13: usize, v: u16| -> Result {
        let a = fat(o13)?;
        b[a..a + 2].copy_from_slice(&v.to_le_bytes());
        Ok(())
    };

    // Header: 0x10 stays 0; microsequence at 0x14/0x1c; tracking slot at 0x20.
    put32(cmd, 0, 1);
    put64(cmd, 4, c.sequence);
    put32(cmd, 0xc, c.context);
    let mseq = at(0x14)?;
    put64(cmd, mseq, c.stream_va);
    put32(cmd, mseq + 8, FRAG_STREAM);
    put64(cmd, at(0x20)?, c.tracking);
    put64(cmd, at(0x28)?, info_va);
    put64(cmd, at(0x30)?, scene_va);
    w64(
        cmd,
        offset_of!(Rf, unk_buffer_buf),
        scene.kernel_buffer_pointer().into(),
    )?;
    w64(
        cmd,
        offset_of!(Rf, tvb_tilemap),
        scene.tvb_tilemap_pointer().into(),
    )?;
    w64(
        cmd,
        offset_of!(Rf, ppp_multisamplectl),
        r.multisample_control,
    )?;
    w32(cmd, offset_of!(Rf, samples), u32::from(r.samples))?;
    w16(
        cmd,
        offset_of!(Rf, tiles_per_mtile_y),
        p.tile.tiles_per_mtile_y as u16,
    )?;
    w16(
        cmd,
        offset_of!(Rf, tiles_per_mtile_x),
        p.tile.tiles_per_mtile_x as u16,
    )?;
    w32(cmd, offset_of!(Rf, isp_merge_upper_x), r.merge_upper_x)?;
    w32(cmd, offset_of!(Rf, isp_merge_upper_y), r.merge_upper_y)?;
    w64(cmd, offset_of!(Rf, tile_count), u64::from(p.tile.tiles))?;
    // Job parameters 1 (13.5 G13 or G14 internal layout).
    let g13 = p.gpu_gen == crate::hw::GpuGen::G13;
    macro_rules! write_frag_jp1 {
        ($R:ty) => {{
            w32(cmd, offset_of!($R, job_params1.utile_config), utile_config)?;
            w64(
                cmd,
                offset_of!($R, job_params1.bg.rsrc_spec),
                r.background.resource_spec,
            )?;
            w64(
                cmd,
                offset_of!($R, job_params1.bg.address),
                u64::from(r.background.usc),
            )?;
            w64(
                cmd,
                offset_of!($R, job_params1.ppp_multisamplectl),
                r.multisample_control,
            )?;
            w64(
                cmd,
                offset_of!($R, job_params1.isp_scissor_base),
                r.scissor_base,
            )?;
            w64(
                cmd,
                offset_of!($R, job_params1.isp_dbias_base),
                r.depth_bias_base,
            )?;
            w64(
                cmd,
                offset_of!($R, job_params1.isp_oclqry_base),
                r.occlusion_query_base,
            )?;
            for base in [
                offset_of!($R, job_params1.aux_fb_info),
                offset_of!($R, job_params3.aux_fb_info),
            ] {
                w32(cmd, base, isp_ctl)?;
                w32(cmd, base + 8, u32::from(r.width))?;
                w32(cmd, base + 0xc, u32::from(r.height))?;
                w64(cmd, base + 0x10, AUX_FB_UNK3)?;
            }
            w64(
                cmd,
                offset_of!($R, job_params1.isp_zls_pixels),
                u64::from(r.depth_dimensions),
            )?;
            w64(cmd, offset_of!($R, job_params1.zls_ctrl), r.zls_control)?;
            for (o, v) in [
                (offset_of!($R, job_params1.z_load), r.depth.base),
                (offset_of!($R, job_params1.z_store), r.depth.base),
                (offset_of!($R, job_params1.s_load), r.stencil.base),
                (offset_of!($R, job_params1.s_store), r.stencil.base),
                (
                    offset_of!($R, job_params1.z_load_stride),
                    u64::from(r.depth.stride),
                ),
                (
                    offset_of!($R, job_params1.z_store_stride),
                    u64::from(r.depth.stride),
                ),
                (
                    offset_of!($R, job_params1.s_load_stride),
                    u64::from(r.stencil.stride),
                ),
                (
                    offset_of!($R, job_params1.s_store_stride),
                    u64::from(r.stencil.stride),
                ),
                (
                    offset_of!($R, job_params1.z_load_comp),
                    r.depth.compression_base,
                ),
                (
                    offset_of!($R, job_params1.z_load_comp_stride),
                    u64::from(r.depth.compression_stride),
                ),
                (
                    offset_of!($R, job_params1.z_store_comp),
                    r.depth.compression_base,
                ),
                (
                    offset_of!($R, job_params1.z_store_comp_stride),
                    u64::from(r.depth.compression_stride),
                ),
                (
                    offset_of!($R, job_params1.s_load_comp),
                    r.stencil.compression_base,
                ),
                (
                    offset_of!($R, job_params1.s_load_comp_stride),
                    u64::from(r.stencil.compression_stride),
                ),
                (
                    offset_of!($R, job_params1.s_store_comp),
                    r.stencil.compression_base,
                ),
                (
                    offset_of!($R, job_params1.s_store_comp_stride),
                    u64::from(r.stencil.compression_stride),
                ),
                (
                    offset_of!($R, job_params1.tvb_tilemap),
                    scene.tvb_tilemap_pointer().into(),
                ),
                (
                    offset_of!($R, job_params1.tvb_layermeta),
                    scene.tvb_layermeta_pointer().into(),
                ),
                (
                    offset_of!($R, job_params1.mtile_stride_dwords),
                    (4 * rgn_size) << 24,
                ),
                (
                    offset_of!($R, job_params1.tvb_heapmeta),
                    scene.tvb_heapmeta_pointer().into(),
                ),
                (offset_of!($R, job_params1.tile_config), tile_config),
                (offset_of!($R, job_params1.aux_fb), p.aux_fb.gpu_va().get()),
                (offset_of!($R, job_params1.usc_exec_base_isp), p.usc),
                (offset_of!($R, job_params1.unk_140), 0x8c60),
                (
                    offset_of!($R, job_params1.helper_arg),
                    r.fragment_helper.data,
                ),
                (offset_of!($R, job_params1.unk_158), 0x1c),
            ] {
                w64(cmd, o, v)?;
            }
            w32(
                cmd,
                offset_of!($R, job_params1.helper_program),
                r.fragment_helper.binary,
            )?;
        }};
    }
    if let Some(list) = l.registers {
        let tile = FragmentTile { utile_config, tile_config, tib_blocks, isp_ctl, rgn_size };
        encode_fragment_registers(cmd, c.cmd_va, list, r, p, &tile)?;
        // Job parameters 3 keep their auxiliary framebuffer description.
        let base = offset_of!(Rf, job_params3.aux_fb_info);
        w32(cmd, base, isp_ctl)?;
        w32(cmd, base + 8, u32::from(r.width))?;
        w32(cmd, base + 0xc, u32::from(r.height))?;
        w64(cmd, base + 0x10, AUX_FB_UNK3)?;
    } else {
        if g13 {
            write_frag_jp1!(Rf13);
        } else {
            write_frag_jp1!(Rf);
            w64(cmd, offset_of!(Rf, job_params1.unk_58_g14_0), 0x404_0404)?;
        }
        // Job parameters 2, + the new JP2+0x44 = buffer slot (cmd+0x40c).
        w32(
            cmd,
            offset_of!(Rf, job_params2.eot_rsrc_spec),
            r.end_of_tile.resource_spec as u32,
        )?;
        w32(cmd, offset_of!(Rf, job_params2.eot_usc), r.end_of_tile.usc)?;
        w32(
            cmd,
            offset_of!(Rf, job_params2.isp_merge_upper_x),
            r.merge_upper_x,
        )?;
        w32(
            cmd,
            offset_of!(Rf, job_params2.isp_merge_upper_y),
            r.merge_upper_y,
        )?;
        w16(
            cmd,
            offset_of!(Rf, job_params2.utiles_per_mtile_y),
            p.tile.utiles_per_mtile_y as u16,
        )?;
        w16(
            cmd,
            offset_of!(Rf, job_params2.utiles_per_mtile_x),
            p.tile.utiles_per_mtile_x as u16,
        )?;
        w32(
            cmd,
            offset_of!(Rf, job_params2.tile_counts),
            ((p.tile.tiles_y - 1) << 12) | (p.tile.tiles_x - 1),
        )?;
        w32(cmd, offset_of!(Rf, job_params2.tib_blocks), tib_blocks)?;
        w32(
            cmd,
            offset_of!(Rf, job_params2.isp_bgobjdepth),
            r.depth_clear,
        )?;
        w32(
            cmd,
            offset_of!(Rf, job_params2.isp_bgobjvals),
            if g13 { r.stencil_clear | 0x400 } else { r.stencil_clear },
        )?;
        w32(cmd, offset_of!(Rf, job_params2.unk_3c), 1)?;
        w32(
            cmd,
            offset_of!(Rf, job_params2.helper_cfg),
            r.fragment_helper.config,
        )?;
        put32(cmd, at(0x40c)?, scene.slot());
    }
    // Job parameters 3 (13.5 fill).
    for (o, v) in [
        (
            offset_of!(Rf, job_params3.isp_dbias_base.ptr),
            r.depth_bias_base,
        ),
        (
            offset_of!(Rf, job_params3.isp_scissor_base.ptr),
            r.scissor_base,
        ),
        (
            offset_of!(Rf, job_params3.isp_oclqry_base),
            r.occlusion_query_base,
        ),
        (
            offset_of!(Rf, job_params3.unk_partial_bg.rsrc_spec),
            r.partial_background.resource_spec,
        ),
        (
            offset_of!(Rf, job_params3.unk_partial_bg.address),
            u64::from(r.partial_background.usc),
        ),
        (
            offset_of!(Rf, job_params3.partial_bg.rsrc_spec),
            r.partial_background.resource_spec,
        ),
        (
            offset_of!(Rf, job_params3.partial_bg.address),
            u64::from(r.partial_background.usc),
        ),
        (offset_of!(Rf, job_params3.zls_ctrl), r.zls_control),
        (
            offset_of!(Rf, job_params3.unk_290),
            if g13 { 0 } else { 0x404_0404 },
        ),
        (offset_of!(Rf, job_params3.z_load), r.depth.base),
        (
            offset_of!(Rf, job_params3.z_partial_stride),
            u64::from(r.depth.stride),
        ),
        (
            offset_of!(Rf, job_params3.z_partial_comp_stride),
            u64::from(r.depth.compression_stride),
        ),
        (offset_of!(Rf, job_params3.z_store), r.depth.base),
        (offset_of!(Rf, job_params3.z_partial), r.depth.base),
        (
            offset_of!(Rf, job_params3.z_partial_comp),
            r.depth.compression_base,
        ),
        (offset_of!(Rf, job_params3.s_load), r.stencil.base),
        (
            offset_of!(Rf, job_params3.s_partial_stride),
            u64::from(r.stencil.stride),
        ),
        (
            offset_of!(Rf, job_params3.s_partial_comp_stride),
            u64::from(r.stencil.compression_stride),
        ),
        (offset_of!(Rf, job_params3.s_store), r.stencil.base),
        (offset_of!(Rf, job_params3.s_partial), r.stencil.base),
        (
            offset_of!(Rf, job_params3.s_partial_comp),
            r.stencil.compression_base,
        ),
        (offset_of!(Rf, job_params3.tile_config), tile_config),
        (
            offset_of!(Rf, job_params3.isp_zls_pixels),
            u64::from(r.depth_dimensions),
        ),
    ] {
        w64(cmd, o, v)?;
    }
    w32(cmd, offset_of!(Rf, job_params3.tib_blocks), tib_blocks)?;
    for base in [
        offset_of!(Rf, job_params3.unk_partial_eot),
        offset_of!(Rf, job_params3.partial_eot),
    ] {
        w32(
            cmd,
            base + offset_of!(fw::fragment::raw::EotProgram, rsrc_spec),
            r.partial_end_of_tile.resource_spec as u32,
        )?;
        w32(
            cmd,
            base + offset_of!(fw::fragment::raw::EotProgram, address),
            r.partial_end_of_tile.usc,
        )?;
    }
    w32(
        cmd,
        offset_of!(Rf, job_params3.isp_bgobjdepth),
        r.depth_clear,
    )?;
    w32(
        cmd,
        offset_of!(Rf, job_params3.isp_bgobjvals),
        r.stencil_clear,
    )?;
    w32(
        cmd,
        offset_of!(Rf, job_params3.sample_size),
        u32::from(r.sample_size),
    )?;
    put64(cmd, at(0x8bc)?, r.sampler_heap);
    put32(cmd, at(0x8c4)?, u32::from(r.sampler_count));
    put32(
        cmd,
        at(0x8c8)?,
        abi::compute_sampler_max(u32::from(r.sampler_count)),
    );
    w32(cmd, offset_of!(Rf, encoder_params.unk_mask), u32::MAX)?;
    w32(
        cmd,
        offset_of!(Rf, process_empty_tiles),
        u32::from(r.flags & 2 != 0),
    )?;
    w32(cmd, offset_of!(Rf, no_clear_pipeline_textures), 1)?;
    // 0x8d8 unk_pointee, 0x8dc skip/done flag, 0x770, 0x888, 0x88c stay 0.
    let meta = offset_of!(Rf, meta);
    w64(cmd, meta + offset_of!(Meta, stamp), q.stamp)?;
    w64(cmd, meta + offset_of!(Meta, fw_stamp), q.fw_stamp)?;
    w32(cmd, meta + offset_of!(Meta, stamp_value), c.stamp_value)?;
    w32(cmd, meta + offset_of!(Meta, stamp_slot), q.slot)?;
    // evctl_index 0 (13.5 fixed), uuid (u64 at 0x908) 0, event_seq 0. flush_stamps (0x904) is
    // set, as for the tiler: without it the completion walk stops at this command.
    put32(cmd, at(0x904)?, 1);
    w64(cmd, offset_of!(Rf, unk_buf_10), 1)?;
    w64(
        cmd,
        offset_of!(Rf, timestamp_pointers.start_addr),
        c.timestamps,
    )?;
    w64(
        cmd,
        offset_of!(Rf, timestamp_pointers.end_addr),
        c.timestamps + 8,
    )?;
    put64(cmd, at(0x948)?, timestamps[0]);
    put64(cmd, at(0x950)?, timestamps[1]);
    // The 13.5 fields the records name, at the G14G 27.2 places this mapping assumes.
    if (
        frag_at(offset_of!(Rf, busy_flag)),
        frag_at(offset_of!(Rf, unk_pointee)),
        frag_at(offset_of!(Rf, unk_v13_3)),
        frag_at(offset_of!(Rf, unk_758_flag)),
        frag_at(offset_of!(Rf, unk_buf_0)),
        frag_at(offset_of!(Rf, command_time)),
    ) != (0x888, 0x8d8, 0x8dc, 0x770, 0x918, 0x930)
    {
        return Err(EINVAL);
    }
    let command_time = va(frag_at(offset_of!(Rf, command_time)))?;
    let ts = va(frag_at(offset_of!(Rf, timestamp_pointers)))?;
    let user = abi::user_timestamp_pointer(va(0x948)?, timestamps);
    let internal0 = va(0x980)?;
    let internal1 = va(0x89c)?;
    let busy = va(0x888)?;
    let unk_pointee = va(0x8d8)?;
    let flag = va(0x8dc)?;
    let flag758 = va(0x770)?;
    let unk_buf_0 = va(0x918)?;
    let scene_word = p.render.scene_at(SCENE_FRAGMENT_WORD).ok_or(EINVAL)? as u64;

    // op 7 StartFragment (0x1b4, G14X 0x1bc).
    let s = stream;
    let sf = |offset: usize| l.start_at(offset).ok_or(EINVAL);
    put32(s, 0, 7);
    match l.registers {
        None => {
            put64(s, 0x04, c.cmd_va + FRAGMENT_JOB_PARAMETERS2 as u64);
            put64(s, 0x0c, c.cmd_va + FRAGMENT_JOB_PARAMETERS1 as u64);
        }
        Some(list) => put64(s, abi::START_REGISTERS, c.cmd_va + list as u64),
    }
    put64(s, sf(0x14)?, scene_va);
    put64(s, sf(0x1c)?, fragment_state);
    put64(s, sf(0x24)?, busy);
    put64(s, sf(0x2c)?, scene_va + scene_word);
    put64(s, sf(0x34)?, unk_pointee);
    put64(s, sf(0x3c)?, flag);
    put64(s, sf(0x44)?, q.queue);
    put64(s, sf(0x4c)?, c.cmd_va);
    put32(s, sf(0x54)?, c.context);
    put32(s, sf(0x58)?, 1);
    put32(s, sf(0x60)?, scene.slot());
    put32(s, sf(0x64)?, 0); // sync_grow
    put32(s, sf(0x68)?, 0); // event_seq
    put32(s, sf(0x6c)?, 0); // evctl_index
    put64(s, sf(0x74)?, flag758);
    put64(s, sf(0x7c)?, unk_buf_0);
    put64(s, sf(0x98)?, 0); // uuid
    let list = sf(0xa0)?;
    s[list..list + 0x100].copy_from_slice(&attachments.0[..0x100]);
    put32(s, sf(0x1a0)?, u32::from(attachments.count()));
    put64(s, sf(0x1a8)?, c.sequence);
    put32(s, sf(0x1b0)?, q.slot);
    let [first, wait, second, fin] = l.stream();
    timestamp_op(
        s,
        first,
        true,
        q,
        command_time,
        ts,
        internal0,
        internal1,
        user,
    );
    put32(s, wait, l.wait_for_idle); // wait for the fragment pipe
    timestamp_op(
        s,
        second,
        false,
        q,
        command_time,
        ts,
        internal0,
        internal1,
        user,
    );
    // op 8 FinalizeFragment (0xbc).
    put32(s, fin, 8);
    put64(s, fin + 0x04, 0); // uuid
    put64(s, fin + 0x0c, q.fw_stamp);
    put32(s, fin + 0x14, c.stamp_value);
    put64(s, fin + 0x1c, scene_va);
    put64(s, fin + 0x24, info_va);
    put32(s, fin + 0x2c, 1);
    put64(s, fin + 0x30, fragment_state);
    put64(s, fin + 0x38, unk_pointee);
    put64(s, fin + 0x40, flag);
    put64(s, fin + 0x48, busy);
    put64(s, fin + 0x50, q.queue);
    put64(s, fin + 0x58, c.cmd_va);
    put32(s, fin + 0x60, c.context);
    put64(s, fin + 0x64, flag758);
    put32(s, fin + 0x98, (-(fin as i32)) as u32);
    s[fin + 0x9c] = 0;
    put64(s, fin + 0xad, va(0x970)?);
    put32(s, fin + 0xb5, q.slot);
    put32(s, fin + abi::FINALIZE_FRAGMENT_RECORD, abi::STREAM_END);
    debug_assert!(fin + abi::FINALIZE_FRAGMENT_RECORD + 4 <= FRAG_STREAM as usize);
    Ok(())
}

/// The fragment configuration both the G14G job parameters and the G14X registers carry.
struct FragmentTile {
    utile_config: u32,
    tile_config: u64,
    tib_blocks: u32,
    isp_ctl: u32,
    rgn_size: u64,
}

/// Writes the G14X 3D register list at `list`, in the order of
/// [`abi::G14X_FRAGMENT_REGISTERS`], with the values the 13.5 G14X driver gives these
/// registers and the G14G words they replace.
fn encode_fragment_registers(
    cmd: &mut [u8],
    cmd_va: u64,
    list: usize,
    r: &UapiRenderCommand,
    p: &Prep,
    f: &FragmentTile,
) -> Result {
    let scene = &p.scene;
    let isp_mtile_size =
        u64::from(p.tile.utiles_per_mtile_y | (p.tile.utiles_per_mtile_x << 16));
    let tile_counts = u64::from(((p.tile.tiles_y - 1) << 12) | (p.tile.tiles_x - 1));
    let aux_fb = p.aux_fb.gpu_va().get();
    let user_buffer = abi::user_buffer_register(scene.render_addresses().0);
    // 13.5 G14X `frg_tilecfg`: the fixed low bits, layered renders (bit 32), bit 37, the
    // utile size (utile_config bits 12..15 at 40) and the last tile column and row (44, 53).
    let frg_tilecfg = 0x3_6011
        | (if r.layers > 1 { 0x1_0000_0000 } else { 0 })
        | 0x20_0000_0000
        | ((u64::from(f.utile_config) & 0xf000) << 28)
        | (u64::from(p.tile.tiles_x - 1) << 44)
        | (u64::from(p.tile.tiles_y - 1) << 53);
    let depth = &r.depth;
    let stencil = &r.stencil;
    let values: [u64; abi::G14X_FRAGMENT_REGISTERS.len()] = [
        1,                                       // 0x1739
        f.utile_config.into(),                   // 0x10009
        u64::from(r.end_of_tile.resource_spec as u32), // 0x15379, as G14G job parameters 2
        r.end_of_tile.usc.into(),                // 0x15381
        r.background.resource_spec,              // 0x15369
        r.background.usc.into(),                 // 0x15371
        r.merge_upper_x.into(),                  // 0x15131
        r.merge_upper_y.into(),                  // 0x15139
        0,                                       // 0x100a1
        0,                                       // 0x15069
        0,                                       // 0x15071
        0,                                       // 0x16058
        r.multisample_control,                   // 0x10019
        isp_mtile_size,                          // 0x100b1, ISP_MTILE_SIZE
        isp_mtile_size,                          // 0x16030
        tile_counts,                             // 0x100d9
        scene.tvb_heapmeta_pointer().into(),     // 0x16098
        r.scissor_base,                          // 0x15109, ISP_SCISSOR_BASE
        r.depth_bias_base,                       // 0x15101, ISP_DBIAS_BASE
        f.isp_ctl.into(),                        // 0x15021, auxiliary framebuffer control
        (u64::from(r.height) << 32) | u64::from(r.width), // 0x15211
        AUX_FB_UNK3,                             // 0x15049
        f.tib_blocks.into(),                     // 0x10051
        r.depth_dimensions.into(),               // 0x15321, ISP_ZLS_PIXELS
        r.depth_clear.into(),                    // 0x15301, ISP_BGOBJDEPTH
        r.stencil_clear.into(),                  // 0x15309, ISP_BGOBJVALS
        r.occlusion_query_base,                  // 0x15311, ISP_OCLQRY_BASE
        r.zls_control,                           // 0x15319, ISP_ZLSCTL
        0x404_0404,                              // 0x15349, G14G job parameters 1 +0x58
        0,                                       // 0x15351
        depth.base,                              // 0x15329, ISP_ZLOAD_BASE
        depth.base,                              // 0x15331, ISP_ZSTORE_BASE
        stencil.base,                            // 0x15339
        stencil.base,                            // 0x15341
        0,                                       // 0x15231
        0,                                       // 0x15221
        0,                                       // 0x15239
        0,                                       // 0x15229
        depth.stride.into(),                     // 0x15401, load
        depth.stride.into(),                     // 0x15421, store
        stencil.stride.into(),                   // 0x15409, load
        stencil.stride.into(),                   // 0x15429, store
        depth.compression_base,                  // 0x153c1, load
        depth.compression_stride.into(),         // 0x15411
        depth.compression_base,                  // 0x153c9, store
        depth.compression_stride.into(),         // 0x15431
        stencil.compression_base,                // 0x153d1, load
        stencil.compression_stride.into(),       // 0x15419
        stencil.compression_base,                // 0x153d9, store
        stencil.compression_stride.into(),       // 0x15439
        scene.tvb_tilemap_pointer().into(),      // 0x16429
        scene.tvb_layermeta_pointer().into(),    // 0x16060
        (4 * f.rgn_size) << 24,                  // 0x16431
        f.tile_config,                           // 0x10039
        0,                                       // 0x16451, ISP_RENDER_ORIGIN
        r.fragment_helper.binary.into(),         // 0x11821
        r.fragment_helper.data,                  // 0x11829
        r.fragment_helper.config.into(),         // 0x11f79
        0,                                       // 0x15359
        p.usc,                                   // 0x10069, USC_EXEC_BASE_ISP
        0,                                       // 0x16020
        aux_fb,                                  // 0x16461
        aux_fb,                                  // 0x16090
        0x1c,                                    // 0x120a1, G14G job parameters 1 +0x158
        0,                                       // 0x160a8
        frg_tilecfg,                             // 0x16068
        0,                                       // 0x160b8
        scene.slot().into(),                     // 0x1c838, G14G job parameters 2 +0x44
        user_buffer,                             // 0x1ca28, the scene's user buffer
        0,                                       // 0x160e0, uuid (0) | submission word (0)
        0,                                       // 0x1499, as 0x160e0
    ];
    let array = cmd.get_mut(list..list + abi::REGISTER_LIST_BYTES).ok_or(EINVAL)?;
    if abi::encode_registers(array, cmd_va + list as u64, &abi::G14X_FRAGMENT_REGISTERS, &values) {
        Ok(())
    } else {
        Err(EINVAL)
    }
}
