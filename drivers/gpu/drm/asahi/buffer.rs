// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Tiled Vertex Buffer management
//!
//! This module manages the Tiled Vertex Buffer, also known as the Parameter Buffer (in imgtec
//! parlance) or the tiler heap (on other architectures). This buffer holds transformed primitive
//! data between the vertex/tiling stage and the fragment stage.
//!
//! On AGX, the buffer is a heap of 128K blocks split into 32K pages (which must be aligned to a
//! multiple of 32K in VA space). The buffer can be shared between multiple render jobs, and each
//! will allocate pages from it during vertex processing and return them during fragment processing.
//!
//! If the buffer runs out of free pages, the vertex pass stops and a partial fragment pass occurs,
//! spilling the intermediate render target state to RAM (a partial render). This is all managed
//! transparently by the firmware. Since partial renders are less efficient, the kernel must grow
//! the heap in response to feedback from the firmware to avoid partial renders in the future.
//! Currently, we only ever grow the heap, and never shrink it.
//!
//! AGX also supports memoryless render targets, which can be used for intermediate results within
//! a render pass. To support partial renders, it seems the GPU/firmware has the ability to borrow
//! pages from the TVB buffer as a temporary render target buffer. Since this happens during a
//! partial render itself, if the buffer runs out of space, it requires synchronous growth in
//! response to a firmware interrupt. This is not currently supported, but may be in the future,
//! though it is unclear whether it is worth the effort.
//!
//! This module is also in charge of managing the temporary objects associated with a single render
//! pass, which includes the top-level tile array, the tail pointer cache, preemption buffers, and
//! other miscellaneous structures collectively managed as a "scene".
//!
//! To avoid runaway memory usage, there is a maximum size for buffers (at that point it's unlikely
//! that partial renders will incur much overhead over the buffer data access itself). This is
//! different depending on whether memoryless render targets are in use, and is currently hardcoded.
//! to the most common value used by macOS.

use crate::debug::*;
use crate::fw::buffer;
use crate::fw::types::*;
use crate::queue::preempt_pool::{
    self,
    Outcome,
    Recycler,
    SceneLayout,
    Scrub, //
};
use crate::util::*;
use crate::{
    alloc,
    fw,
    gpu,
    hw,
    mmu,
    slotalloc, //
};
use core::ops::Deref;
use core::sync::atomic::{
    AtomicBool,
    Ordering, //
};
use kernel::new_mutex;
use kernel::prelude::*;
use kernel::sync::{
    Arc,
    Mutex,
    UniqueArc, //
};
use kernel::{
    c_str,
    static_lock_class, //
};

const DEBUG_CLASS: DebugFlags = DebugFlags::Buffer;

/// There are 127 GPU/firmware-side buffer manager slots (yes, 127, not 128).
const NUM_BUFFERS: u32 = 127;

/// Page size bits for buffer pages (32K). VAs must be aligned to this size.
pub(crate) const PAGE_SHIFT: usize = 15;
/// Page size for buffer pages.
pub(crate) const PAGE_SIZE: usize = 1 << PAGE_SHIFT;
/// Number of pages in a buffer block, which should be contiguous in VA space.
pub(crate) const PAGES_PER_BLOCK: usize = 4;
/// Size of a buffer block.
pub(crate) const BLOCK_SIZE: usize = PAGE_SIZE * PAGES_PER_BLOCK;

/// Metadata about the tiling configuration for a scene. This is computed in the `render` module.
/// based on dimensions, tile size, and other info.
pub(crate) struct TileInfo {
    /// Tile count in the X dimension. Tiles are always 32x32.
    pub(crate) tiles_x: u32,
    /// Tile count in the Y dimension. Tiles are always 32x32.
    pub(crate) tiles_y: u32,
    /// Total tile count.
    pub(crate) tiles: u32,
    /// Micro-tile width (16 or 32).
    pub(crate) utile_width: u32,
    /// Micro-tile height (16 or 32).
    pub(crate) utile_height: u32,
    // Macro-tiles in the X dimension. Always 4.
    //pub(crate) mtiles_x: u32,
    // Macro-tiles in the Y dimension. Always 4.
    //pub(crate) mtiles_y: u32,
    /// Tiles per macro-tile in the X dimension.
    pub(crate) tiles_per_mtile_x: u32,
    /// Tiles per macro-tile in the Y dimension.
    pub(crate) tiles_per_mtile_y: u32,
    // Total tiles per macro-tile.
    //pub(crate) tiles_per_mtile: u32,
    /// Micro-tiles per macro-tile in the X dimension.
    pub(crate) utiles_per_mtile_x: u32,
    /// Micro-tiles per macro-tile in the Y dimension.
    pub(crate) utiles_per_mtile_y: u32,
    // Total micro-tiles per macro-tile.
    //pub(crate) utiles_per_mtile: u32,
    /// Size of the top-level tilemap, in bytes (for all layers, one cluster).
    pub(crate) tilemap_size: usize,
    /// Size of the Tail Pointer Cache, in bytes (for all layers * clusters).
    pub(crate) tpc_size: usize,
    /// Number of blocks in the clustering meta buffer (for clustering) per layer.
    pub(crate) meta1_layer_stride: u32,
    /// Number of blocks in the clustering meta buffer (for clustering).
    pub(crate) meta1_blocks: u32,
    /// Layering metadata size.
    pub(crate) layermeta_size: usize,
    /// Minimum number of TVB blocks for this render.
    pub(crate) min_tvb_blocks: usize,
    /// Tiling parameter structure passed to firmware.
    pub(crate) params: fw::vertex::raw::TilingParameters,
}

/// A single scene, representing a render pass and its required buffers.
#[versions(AGX)]
#[derive(Debug)]
pub(crate) struct Scene {
    object: GpuObject<buffer::Scene::ver>,
    slot: u32,
    rebind: bool,
    preempt2_off: usize,
    preempt3_off: usize,
    // Note: these are dead code only on some version variants.
    // It's easier to do this than to propagate the version conditionals everywhere.
    #[allow(dead_code)]
    meta1_off: usize,
    #[allow(dead_code)]
    meta2_off: usize,
    #[allow(dead_code)]
    meta3_off: usize,
    #[allow(dead_code)]
    meta4_off: usize,
}

#[versions(AGX)]
impl Scene::ver {
    /// Returns true if the buffer was bound to a fresh manager slot, and therefore needs an init
    /// command before a render.
    pub(crate) fn rebind(&self) -> bool {
        self.rebind
    }

    /// Returns the buffer manager slot this scene's buffer was bound to.
    pub(crate) fn slot(&self) -> u32 {
        self.slot
    }

    /// Returns the GPU pointer to the [`buffer::Scene::ver`].
    pub(crate) fn gpu_pointer(&self) -> GpuPointer<'_, buffer::Scene::ver> {
        self.object.gpu_pointer()
    }

    /// Returns the GPU weak pointer to the [`buffer::Scene::ver`].
    pub(crate) fn weak_pointer(&self) -> GpuWeakPointer<buffer::Scene::ver> {
        self.object.weak_pointer()
    }

    /// Returns the GPU weak pointer to the kernel-side temp buffer.
    /// (purpose unknown...)
    pub(crate) fn kernel_buffer_pointer(&self) -> GpuWeakPointer<[u8]> {
        self.object.buffer.inner.lock().kernel_buffer.weak_pointer()
    }

    /// Returns the GPU pointer to the `buffer::Info::ver` object associated with this Scene.
    pub(crate) fn buffer_pointer(&self) -> GpuPointer<'_, buffer::Info::ver> {
        // SAFETY: We can't return the strong pointer directly since its lifetime crosses a lock,
        // but we know its lifetime will be valid as long as &self since we hold a reference to the
        // buffer, so just construct the strong pointer with the right lifetime here.
        unsafe { self.weak_buffer_pointer().upgrade() }
    }

    /// Returns the GPU weak pointer to the `buffer::Info::ver` object associated with this Scene.
    pub(crate) fn weak_buffer_pointer(&self) -> GpuWeakPointer<buffer::Info::ver> {
        self.object.buffer.inner.lock().info.weak_pointer()
    }

    /// Returns the GPU pointer to the TVB heap metadata buffer.
    pub(crate) fn tvb_heapmeta_pointer(&self) -> GpuPointer<'_, &'_ [u8]> {
        self.object.scratch.tvb_heapmeta.gpu_pointer()
    }

    /// Returns the GPU pointer to the layer metadata buffer.
    pub(crate) fn tvb_layermeta_pointer(&self) -> GpuPointer<'_, &'_ [u8]> {
        self.object.scratch.tvb_heapmeta.gpu_offset_pointer(0x200)
    }

    /// Returns the GPU pointer to the top-level TVB tilemap buffer.
    pub(crate) fn tvb_tilemap_pointer(&self) -> GpuPointer<'_, &'_ [u8]> {
        self.object.scratch.tvb_tilemap.gpu_pointer()
    }

    /// Returns the GPU pointer to the Tail Pointer Cache buffer.
    pub(crate) fn tpc_pointer(&self) -> GpuPointer<'_, &'_ [u8]> {
        self.object.tpc.gpu_pointer()
    }

    /// Returns the GPU pointer to the first preemption scratch buffer.
    pub(crate) fn preempt_buf_1_pointer(&self) -> GpuPointer<'_, &'_ [u8]> {
        self.object.scratch.preempt_buf.gpu_pointer()
    }

    /// Returns the GPU pointer to the second preemption scratch buffer.
    pub(crate) fn preempt_buf_2_pointer(&self) -> GpuPointer<'_, &'_ [u8]> {
        self.object
            .scratch
            .preempt_buf
            .gpu_offset_pointer(self.preempt2_off)
    }

    /// Returns the GPU pointer to the third preemption scratch buffer.
    pub(crate) fn preempt_buf_3_pointer(&self) -> GpuPointer<'_, &'_ [u8]> {
        self.object
            .scratch
            .preempt_buf
            .gpu_offset_pointer(self.preempt3_off)
    }

    /// Returns the GPU pointer to the per-cluster tilemap buffer, if clustering is enabled.
    #[allow(dead_code)]
    pub(crate) fn cluster_tilemaps_pointer(&self) -> Option<GpuPointer<'_, &'_ [u8]>> {
        self.object
            .scratch
            .clustering
            .as_ref()
            .map(|c| c.tilemaps.gpu_pointer())
    }

    /// Returns the GPU pointer to the clustering layer metadata buffer, if clustering is enabled.
    #[allow(dead_code)]
    pub(crate) fn tvb_cluster_layermeta_pointer(&self) -> Option<GpuPointer<'_, &'_ [u8]>> {
        self.object
            .scratch
            .clustering
            .as_ref()
            .map(|c| c.meta.gpu_pointer())
    }

    /// Returns the GPU pointer to the clustering metadata 1 buffer, if clustering is enabled.
    #[allow(dead_code)]
    pub(crate) fn meta_1_pointer(&self) -> Option<GpuPointer<'_, &'_ [u8]>> {
        self.object
            .scratch
            .clustering
            .as_ref()
            .map(|c| c.meta.gpu_offset_pointer(self.meta1_off))
    }

    /// Returns the GPU pointer to the clustering metadata 2 buffer, if clustering is enabled.
    #[allow(dead_code)]
    pub(crate) fn meta_2_pointer(&self) -> Option<GpuPointer<'_, &'_ [u8]>> {
        self.object
            .scratch
            .clustering
            .as_ref()
            .map(|c| c.meta.gpu_offset_pointer(self.meta2_off))
    }

    /// Returns the GPU pointer to the clustering metadata 3 buffer, if clustering is enabled.
    #[allow(dead_code)]
    pub(crate) fn meta_3_pointer(&self) -> Option<GpuPointer<'_, &'_ [u8]>> {
        self.object
            .scratch
            .clustering
            .as_ref()
            .map(|c| c.meta.gpu_offset_pointer(self.meta3_off))
    }

    /// Returns the GPU pointer to the clustering metadata 4 buffer, if clustering is enabled.
    #[allow(dead_code)]
    pub(crate) fn meta_4_pointer(&self) -> Option<GpuPointer<'_, &'_ [u8]>> {
        self.object
            .scratch
            .clustering
            .as_ref()
            .map(|c| c.meta.gpu_offset_pointer(self.meta4_off))
    }
}

#[versions(AGX)]
impl Drop for Scene::ver {
    fn drop(&mut self) {
        let mut inner = self.object.buffer.inner.lock();
        assert_ne!(inner.active_scenes, 0);
        inner.active_scenes -= 1;

        if inner.active_scenes == 0 {
            mod_pr_debug!(
                "Buffer: no scenes left, dropping slot {}",
                inner.active_slot.take().unwrap().slot()
            );
            inner.active_slot = None;
        }
    }
}

#[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
impl SceneG14V13_5 {
    pub(crate) fn render_addresses(&self) -> (u64, u64) {
        self.object.with(|raw, _| (raw.user_buffer.or(0).into(), raw.stats.into()))
    }

    /// Zeroes the first `bytes` of the Tail Pointer Cache, so that a fragment pass run after
    /// a firmware recovery stopped its tiler finds no tiles.
    ///
    /// # Safety
    ///
    /// The GPU must not access the TPC during the call (its tiler is stopped and no other
    /// render using this buffer is in flight), and no CPU reference into it may be live.
    pub(crate) unsafe fn clear_tpc(&self, bytes: usize) -> Result {
        // SAFETY: forwarded from the caller.
        unsafe { self.object.tpc.zero_prefix(bytes) }
    }
}

/// Host-owned parameter-buffer inputs that persist across firmware submissions.
#[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
pub(crate) struct ParameterBufferInfo {
    pub(crate) page_list: u64,
    pub(crate) page_list_size: u32,
    pub(crate) max_blocks: u32,
    pub(crate) block_list: u64,
    pub(crate) block_control: u64,
    pub(crate) block_size: u32,
    pub(crate) counter: u64,
    pub(crate) max_pages: u32,
    pub(crate) max_linear_pages: u32,
}

#[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
impl BufferG14V13_5 {
    pub(crate) fn parameter_info(&self) -> ParameterBufferInfo {
        self.inner.lock().info.with(|raw, inner| ParameterBufferInfo {
            page_list: inner.page_list.gpu_va().get(),
            page_list_size: raw.page_list_size,
            max_blocks: raw.max_blocks,
            block_list: inner.block_list.gpu_va().get(),
            block_control: inner.block_ctl.gpu_va().get(),
            block_size: raw.block_size,
            counter: inner.counter.gpu_va().get(),
            max_pages: raw.max_pages,
            max_linear_pages: raw.max_pages_nomemless,
        })
    }

    pub(crate) fn increment_parameter_counter(&self) {
        self.increment();
        let inner = self.inner.lock();
        inner.info.counter.with(|raw, _| {
            crate::pgtable::clean_poc(core::ptr::from_ref(raw).cast(), core::mem::size_of_val(raw));
        });
        crate::pgtable::poc_barrier();
    }

    /// The 27.2 firmware owns the page list once bound. Publish only new block descriptors
    /// and the block-control producer, using the legacy manager for backing allocation.
    pub(crate) fn ensure_parameter_blocks(&self, count: usize) -> Result<bool> {
        self.ensure_blocks_inner(count, false, true)
    }
}

/// Inner data for a single TVB buffer object.
#[versions(AGX)]
struct BufferInner {
    info: GpuObject<buffer::Info::ver>,
    ualloc: Arc<Mutex<alloc::DefaultAllocator>>,
    ualloc_priv: Arc<Mutex<alloc::DefaultAllocator>>,
    blocks: KVec<GpuOnlyArray<u8>>,
    max_blocks: usize,
    max_blocks_nomemless: usize,
    mgr: BufferManager::ver,
    active_scenes: usize,
    active_slot: Option<slotalloc::Guard<BufferSlotInner::ver>>,
    last_token: Option<slotalloc::SlotToken>,
    tpc: Option<Arc<GpuArray<u8>>>,
    kernel_buffer: GpuArray<u8>,
    stats: GpuObject<buffer::Stats>,
    cfg: &'static hw::HwConfig,
    preempt1_size: usize,
    preempt2_size: usize,
    preempt3_size: usize,
    num_clusters: usize,
}

/// Locked and reference counted TVB buffer.
#[versions(AGX)]
pub(crate) struct Buffer {
    inner: Arc<Mutex<BufferInner::ver>>,
}

/// Address space in which the parameter-buffer lists are visible to their consumers.
#[derive(Copy, Clone)]
pub(crate) enum ParameterListPlacement {
    VmPrivate,
    #[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
    KernelGpu,
}

impl ParameterListPlacement {
    /// Whether the legacy 13.5 `buffer::Info` descriptor is exposed to firmware in
    /// `alloc.private`. G14 firmware 27.2 (`KernelGpu`) builds its own 27.2 record in
    /// `alloc.shared` and never reads `buffer::Info`, so placing the unused wrapper in
    /// uncached `alloc.shared` prevents queue create/destroy cycles from accumulating
    /// unreclaimable cached `alloc.private` garbage.
    pub(crate) const fn info_in_private(self) -> bool {
        match self {
            Self::VmPrivate => true,
            #[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
            Self::KernelGpu => false,
        }
    }
}

/// Shared state for a pooled render scene scratch set, referenced by the scene itself and by the
/// vertex and fragment completion callbacks of the render submission.
pub(crate) struct SceneScratchShared {
    scratch: buffer::SceneScratch,
    vtx_completed: AtomicBool,
    frag_completed: AtomicBool,
}

impl Scrub for Pin<UniqueArc<SceneScratchShared>> {
    fn scrub(&mut self) {
        let this = &mut **self;
        this.scratch.scrub();
        *this.vtx_completed.get_mut() = false;
        *this.frag_completed.get_mut() = false;
    }
}

fn alloc_scene_scratch(
    ualloc: &Mutex<alloc::DefaultAllocator>,
    layout: SceneLayout,
) -> Result<buffer::SceneScratch> {
    let mut alloc = ualloc.lock();
    let user_buffer = alloc.array_empty_tagged(layout.user_buffer, b"UBUF")?;
    let tvb_heapmeta = alloc.array_empty_tagged(layout.tvb_heapmeta, b"HMTA")?;
    let tvb_tilemap = alloc.array_empty_tagged(layout.tvb_tilemap, b"TMAP")?;
    let preempt_buf = alloc.array_empty_tagged(layout.preempt_buf, b"PRMT")?;
    let clustering = match layout.clustering {
        Some((tm_sz, cm_sz)) => Some(buffer::ClusterBuffers {
            tilemaps: alloc.array_empty_tagged(tm_sz, b"CTMP")?,
            meta: alloc.array_empty_tagged(cm_sz, b"CMTA")?,
        }),
        None => None,
    };
    Ok(buffer::SceneScratch {
        user_buffer,
        tvb_heapmeta,
        tvb_tilemap,
        preempt_buf,
        clustering,
    })
}

fn scene_scratch_matches(scratch: &buffer::SceneScratch, layout: SceneLayout) -> bool {
    scratch.user_buffer.len() == layout.user_buffer
        && scratch.tvb_heapmeta.len() == layout.tvb_heapmeta
        && scratch.tvb_tilemap.len() == layout.tvb_tilemap
        && scratch.preempt_buf.len() == layout.preempt_buf
        && match (&scratch.clustering, layout.clustering) {
            (None, None) => true,
            (Some(c), Some((tm_sz, cm_sz))) => c.tilemaps.len() == tm_sz && c.meta.len() == cm_sz,
            _ => false,
        }
}

/// Retired render scene scratch sets a queue keeps for reuse.
#[pin_data]
pub(crate) struct SceneScratchPool {
    #[pin]
    free: Mutex<Recycler<Pin<UniqueArc<SceneScratchShared>>, { preempt_pool::DEPTH }>>,
}

impl SceneScratchPool {
    pub(crate) fn new() -> Result<Arc<Self>> {
        Arc::pin_init(
            pin_init!(Self {
                free <- new_mutex!(Recycler::new(), "SceneScratchPool::free"),
            }),
            GFP_KERNEL,
        )
    }

    /// Returns all-zero scene scratch buffers matching `layout` from `ualloc`, reusing a retired
    /// set (or its size-matching sub-buffers) when possible, and the vertex/fragment completion
    /// handles that mark the buffers safe to recycle once retired.
    fn get(
        self: &Arc<Self>,
        ualloc: &Mutex<alloc::DefaultAllocator>,
        layout: SceneLayout,
    ) -> Result<(SceneScratchVtxDone, SceneScratchFragDone, PooledSceneScratch)> {
        let reused = self.free.lock().take();
        let shared: Arc<SceneScratchShared> = match reused {
            Some(buf) if scene_scratch_matches(&buf.scratch, layout) => buf.into(),
            Some(mut buf) => {
                let old_ubuf;
                let old_hmta;
                let old_tmap;
                let old_prmt;
                let old_cl;
                {
                    let mut alloc = ualloc.lock();
                    let s = &mut buf.scratch;
                    let gpu_len = |b: &GpuArray<u8>| b.len();
                    old_ubuf = preempt_pool::replace_if_resized(
                        &mut s.user_buffer,
                        layout.user_buffer,
                        gpu_len,
                        |n| alloc.array_empty_tagged(n, b"UBUF"),
                    )?;
                    old_hmta = preempt_pool::replace_if_resized(
                        &mut s.tvb_heapmeta,
                        layout.tvb_heapmeta,
                        gpu_len,
                        |n| alloc.array_empty_tagged(n, b"HMTA"),
                    )?;
                    old_tmap = preempt_pool::replace_if_resized(
                        &mut s.tvb_tilemap,
                        layout.tvb_tilemap,
                        gpu_len,
                        |n| alloc.array_empty_tagged(n, b"TMAP"),
                    )?;
                    old_prmt = preempt_pool::replace_if_resized(
                        &mut s.preempt_buf,
                        layout.preempt_buf,
                        gpu_len,
                        |n| alloc.array_empty_tagged(n, b"PRMT"),
                    )?;
                    old_cl = match (&mut s.clustering, layout.clustering) {
                        (Some(c), Some((tm_sz, cm_sz))) => {
                            let old_tm = preempt_pool::replace_if_resized(
                                &mut c.tilemaps,
                                tm_sz,
                                gpu_len,
                                |n| alloc.array_empty_tagged(n, b"CTMP"),
                            )?;
                            let old_cm = preempt_pool::replace_if_resized(
                                &mut c.meta,
                                cm_sz,
                                gpu_len,
                                |n| alloc.array_empty_tagged(n, b"CMTA"),
                            )?;
                            (old_tm, old_cm, None)
                        }
                        (slot, Some((tm_sz, cm_sz))) => {
                            let tilemaps = alloc.array_empty_tagged(tm_sz, b"CTMP")?;
                            let meta = alloc.array_empty_tagged(cm_sz, b"CMTA")?;
                            let prev = slot.replace(buffer::ClusterBuffers { tilemaps, meta });
                            (None, None, prev)
                        }
                        (slot, None) => (None, None, slot.take()),
                    };
                }
                drop((old_ubuf, old_hmta, old_tmap, old_prmt, old_cl));
                buf.into()
            }
            None => Arc::new(
                SceneScratchShared {
                    scratch: alloc_scene_scratch(ualloc, layout)?,
                    vtx_completed: AtomicBool::new(false),
                    frag_completed: AtomicBool::new(false),
                },
                GFP_KERNEL,
            )?,
        };
        let vtx_done = SceneScratchVtxDone(shared.clone());
        let frag_done = SceneScratchFragDone(shared.clone());
        Ok((
            vtx_done,
            frag_done,
            PooledSceneScratch {
                shared: Some(shared),
                pool: self.clone(),
            },
        ))
    }

    /// Frees kept scene scratch sets and stops reuse, for queue teardown.
    pub(crate) fn close(&self) {
        let kept = self.free.lock().close();
        drop(kept);
    }
}

/// Pooled render scene scratch buffers, returned to their queue's [`SceneScratchPool`] when the
/// scene drops after both its vertex and fragment commands have retired without error.
pub(crate) struct PooledSceneScratch {
    shared: Option<Arc<SceneScratchShared>>,
    pool: Arc<SceneScratchPool>,
}

impl Deref for PooledSceneScratch {
    type Target = buffer::SceneScratch;

    fn deref(&self) -> &buffer::SceneScratch {
        &self
            .shared
            .as_ref()
            .expect("PooledSceneScratch without buffer")
            .scratch
    }
}

impl Drop for PooledSceneScratch {
    fn drop(&mut self) {
        let Some(shared) = self.shared.take() else {
            return;
        };
        let Some(buf) = Arc::into_unique_or_drop(shared) else {
            return;
        };
        let outcome = if buf.vtx_completed.load(Ordering::Acquire)
            && buf.frag_completed.load(Ordering::Acquire)
        {
            Outcome::Completed
        } else {
            Outcome::Failed
        };
        let keep = buf.scratch.byte_len() <= preempt_pool::MAX_POOLED_SCENE_BYTES;
        preempt_pool::give_back_if(|| self.pool.free.lock(), buf, outcome, keep);
    }
}

/// Reports to a [`PooledSceneScratch`] that its vertex command completed without error.
pub(crate) struct SceneScratchVtxDone(Arc<SceneScratchShared>);

impl SceneScratchVtxDone {
    pub(crate) fn completed(self) {
        self.0.vtx_completed.store(true, Ordering::Release);
    }
}

/// Reports to a [`PooledSceneScratch`] that its fragment command completed without error.
pub(crate) struct SceneScratchFragDone(Arc<SceneScratchShared>);

impl SceneScratchFragDone {
    pub(crate) fn completed(self) {
        self.0.frag_completed.store(true, Ordering::Release);
    }
}

#[versions(AGX)]
impl Buffer::ver {
    /// Create a new Buffer for a given VM, given the per-VM allocators.
    pub(crate) fn new<'drm>(
        gpu: &'drm dyn gpu::GpuManager,
        alloc: &mut gpu::KernelAllocators,
        ualloc: Arc<Mutex<alloc::DefaultAllocator>>,
        ualloc_priv: Arc<Mutex<alloc::DefaultAllocator>>,
        mgr: &BufferManager::ver,
        list_placement: ParameterListPlacement,
    ) -> Result<Buffer::ver> {
        // These are the typical max numbers on macOS.
        // 8GB machines have this halved.
        let max_size: usize = 862_322_688; // bytes
        let max_size_nomemless = max_size / 3;

        let max_blocks = max_size / BLOCK_SIZE;
        let max_blocks_nomemless = max_size_nomemless / BLOCK_SIZE;
        let max_pages = max_blocks * PAGES_PER_BLOCK;
        let max_pages_nomemless = max_blocks_nomemless * PAGES_PER_BLOCK;

        let num_clusters = gpu.get_dyncfg().id.num_clusters as usize;
        let num_clusters_adj = if num_clusters > 1 {
            num_clusters + 1
        } else {
            1
        };

        let preempt1_size = num_clusters_adj * gpu.get_cfg().preempt1_size;
        let preempt2_size = num_clusters_adj * gpu.get_cfg().preempt2_size;
        let preempt3_size = num_clusters_adj * gpu.get_cfg().preempt3_size;

        let (page_list, block_list) = {
            let mut vm_private;
            let lists = match list_placement {
                ParameterListPlacement::VmPrivate => {
                    vm_private = ualloc_priv.lock();
                    &mut *vm_private
                }
                // The lists live in the kernel half of the UAT so the firmware can rebuild them.
                // The parameter manager writes them while the render engines run, so the GPU
                // mapping must be writable: a read-only mapping leaves a stalled write fault
                // that blocks the context flush after the render and every later completion.
                #[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
                ParameterListPlacement::KernelGpu => &mut alloc.gpu,
            };
            (
                lists.array_empty_tagged(max_pages, b"PLST")?,
                lists.array_empty_tagged(max_blocks * 2, b"BLST")?,
            )
        };
        let block_ctl = alloc.shared.new_default::<buffer::BlockControl>()?;
        let counter = alloc.shared.new_default::<buffer::Counter>()?;
        let info_alloc = if list_placement.info_in_private() {
            &mut alloc.private
        } else {
            &mut alloc.shared
        };
        let info = info_alloc.new_init(
            try_init!(buffer::Info::ver {
                block_ctl,
                counter,
                page_list,
                block_list,
            }),
            |inner, _p| {
                try_init!(buffer::raw::Info::ver {
                    gpu_counter: 0x0,
                    unk_4: 0,
                    last_id: 0x0,
                    cur_id: -1,
                    unk_10: 0x0,
                    gpu_counter2: 0x0,
                    unk_18: 0x0,
                    #[ver(V < V13_0B4 || G >= G14X)]
                    unk_1c: 0x0,
                    page_list: inner.page_list.gpu_pointer(),
                    page_list_size: (4 * max_pages).try_into()?,
                    page_count: AtomicU32::new(0),
                    max_blocks: max_blocks.try_into()?,
                    block_count: AtomicU32::new(0),
                    unk_38: 0x0,
                    block_list: inner.block_list.gpu_pointer(),
                    block_ctl: inner.block_ctl.gpu_pointer(),
                    last_page: AtomicU32::new(0),
                    gpu_page_ptr1: 0x0,
                    gpu_page_ptr2: 0x0,
                    unk_58: 0x0,
                    block_size: BLOCK_SIZE as u32,
                    unk_60: U64(0x0),
                    counter: inner.counter.gpu_pointer(),
                    unk_70: 0x0,
                    unk_74: 0x0,
                    unk_78: 0x0,
                    unk_7c: 0x0,
                    unk_80: 0x1,
                    max_pages: max_pages.try_into()?,
                    max_pages_nomemless: max_pages_nomemless.try_into()?,
                    unk_8c: 0x0,
                    unk_90: Default::default(),
                })
            },
        )?;

        // Technically similar to Scene below, let's play it safe.
        let kernel_buffer = alloc.shared.array_empty_tagged(0x40, b"KBUF")?;
        let stats: GpuObject<buffer::Stats> = alloc
            .shared
            .new_object(Default::default(), |_inner| buffer::raw::Stats {
                reset: AtomicU32::from(1),
                ..Default::default()
            })?;

        #[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
        if matches!(list_placement, ParameterListPlacement::KernelGpu) {
            // The firmware/GPU mappings bypass CPU caches. Publish the initial lists,
            // controls and stats before the parameter manager or render engines use them.
            for list in [&info.page_list, &info.block_list] {
                let data = list.as_slice();
                crate::pgtable::clean_poc(data.as_ptr().cast(), core::mem::size_of_val(data));
            }
            info.block_ctl.with(|raw, _| {
                crate::pgtable::clean_poc(
                    core::ptr::from_ref(raw).cast(), core::mem::size_of_val(raw));
            });
            info.counter.with(|raw, _| {
                crate::pgtable::clean_poc(
                    core::ptr::from_ref(raw).cast(), core::mem::size_of_val(raw));
            });
            stats.with(|raw, _| {
                crate::pgtable::clean_poc(
                    core::ptr::from_ref(raw).cast(), core::mem::size_of_val(raw));
            });
            crate::pgtable::clean_poc(kernel_buffer.as_slice().as_ptr(), kernel_buffer.len());
            crate::pgtable::poc_barrier();
        }

        Ok(Buffer::ver {
            inner: Arc::pin_init(
                new_mutex!(BufferInner::ver {
                    info,
                    ualloc,
                    ualloc_priv,
                    blocks: KVec::new(),
                    max_blocks,
                    max_blocks_nomemless,
                    mgr: mgr.clone(),
                    active_scenes: 0,
                    active_slot: None,
                    last_token: None,
                    tpc: None,
                    kernel_buffer,
                    stats,
                    cfg: gpu.get_cfg(),
                    preempt1_size,
                    preempt2_size,
                    preempt3_size,
                    num_clusters,
                }),
                GFP_KERNEL,
            )?,
        })
    }

    /// Returns the total block count allocated to this Buffer.
    pub(crate) fn block_count(&self) -> u32 {
        self.inner.lock().blocks.len() as u32
    }

    /// Size the overflow statistics ask for, in blocks, or `None` if the buffer is big enough.
    ///
    /// This only reads the statistics: the firmware keeps accumulating them until
    /// [`Self::reset_stats`], so a caller that cannot grow the buffer yet sees the same request
    /// again on its next submission. If the buffer needs more than twice the pages it peaked at,
    /// this asks for three times that (same logic as macOS).
    pub(crate) fn stats_target_blocks(&self) -> Option<usize> {
        let inner = self.inner.lock();

        let used_pages =
            inner.stats.with(|raw, _inner| raw.max_pages.load(Ordering::Relaxed) as usize);

        let need_blocks = (used_pages * 2)
            .div_ceil(PAGES_PER_BLOCK)
            .min(inner.max_blocks_nomemless);
        let want_blocks = (used_pages * 3)
            .div_ceil(PAGES_PER_BLOCK)
            .min(inner.max_blocks_nomemless);

        (need_blocks > inner.blocks.len()).then_some(want_blocks)
    }

    /// Asks the firmware to restart the overflow statistics, after the buffer grew for them.
    pub(crate) fn reset_stats(&self) {
        let inner = self.inner.lock();
        inner.stats.with(|raw, _inner| raw.reset.store(1, Ordering::Release));
    }

    /// Synchronously grow the Buffer.
    pub(crate) fn sync_grow(&self) {
        let inner = self.inner.lock();

        let cur_count = inner.blocks.len();
        core::mem::drop(inner);
        if self.ensure_blocks(cur_count + 10).is_err() {
            pr_err!("BufferManager: Failed to grow buffer synchronously\n");
        }
    }

    /// Ensure that the buffer has at least a certain minimum size in blocks.
    ///
    /// The buffer manager owns the buffer while scenes on it are in flight, so the new size is only
    /// published if no scene is active.
    pub(crate) fn ensure_blocks(&self, min_blocks: usize) -> Result<bool> {
        self.ensure_blocks_inner(min_blocks, false, false)
    }

    /// [`Self::ensure_blocks`] for a caller that guarantees all work that used this buffer has
    /// completed: the new size is published although scenes of completed jobs may still be held.
    pub(crate) fn ensure_blocks_idle(&self, min_blocks: usize) -> Result<bool> {
        self.ensure_blocks_inner(min_blocks, true, false)
    }

    fn ensure_blocks_inner(
        &self, min_blocks: usize, fw_idle: bool, firmware_pages: bool,
    ) -> Result<bool> {
        let mut inner = self.inner.lock();

        let cur_count = inner.blocks.len();
        if cur_count >= min_blocks {
            return Ok(false);
        }
        if min_blocks > inner.max_blocks {
            return Err(ENOMEM);
        }

        let add_blocks = min_blocks - cur_count;
        let new_count = min_blocks;

        let mut new_blocks: KVec<GpuOnlyArray<u8>> = KVec::new();

        // Allocate the new blocks first, so if it fails they will be dropped
        let mut ualloc = inner.ualloc.lock();
        for _i in 0..add_blocks {
            new_blocks.push(ualloc.array_gpuonly(BLOCK_SIZE)?, GFP_KERNEL)?;
        }
        core::mem::drop(ualloc);

        // Then actually commit them
        inner.blocks.reserve(add_blocks, GFP_KERNEL)?;

        for (i, block) in new_blocks.into_iter().enumerate() {
            let page_num = (block.gpu_va().get() >> PAGE_SHIFT) as u32;

            inner
                .blocks
                .push(block, GFP_KERNEL)
                .expect("push() failed after reserve()");
            inner.info.block_list[2 * (cur_count + i)] = page_num;
            if !firmware_pages {
                for j in 0..PAGES_PER_BLOCK {
                    inner.info.page_list[(cur_count + i) * PAGES_PER_BLOCK + j] = page_num + j as u32;
                }
            }
        }

        if firmware_pages {
            let added = &inner.info.block_list.as_slice()[2 * cur_count..2 * new_count];
            crate::pgtable::clean_poc(added.as_ptr().cast(), core::mem::size_of_val(added));
            crate::pgtable::poc_barrier();
        }
        inner.info.block_ctl.with(|raw, _inner| {
            raw.total.store(new_count as u32, Ordering::SeqCst);
            raw.wptr.store(new_count as u32, Ordering::SeqCst);
            if firmware_pages {
                crate::pgtable::clean_poc(core::ptr::from_ref(raw).cast(), core::mem::size_of_val(raw));
                crate::pgtable::poc_barrier();
            }
        });

        /* Only do this update if the buffer manager is idle (which means we own it) */
        if !firmware_pages && (inner.active_scenes == 0 || fw_idle) {
            let page_count = (new_count * PAGES_PER_BLOCK) as u32;
            inner.info.with(|raw, _inner| {
                raw.page_count.store(page_count, Ordering::Relaxed);
                raw.block_count.store(new_count as u32, Ordering::Relaxed);
                raw.last_page.store(page_count - 1, Ordering::Relaxed);
            });
        }

        Ok(true)
    }

    /// Create a new [`Scene::ver`] (render pass) using this buffer.
    ///
    /// When `pool` is `Some`, GPU-mapped scene scratch buffers are reused from `pool` and the
    /// returned completion handles must be signalled once vertex and fragment commands succeed.
    pub(crate) fn new_scene(
        &self,
        alloc: &mut gpu::KernelAllocators,
        tile_info: &TileInfo,
        pool: Option<&Arc<SceneScratchPool>>,
    ) -> Result<(Option<(SceneScratchVtxDone, SceneScratchFragDone)>, Scene::ver)> {
        let mut inner = self.inner.lock();

        let tilemap_size = tile_info.tilemap_size;
        let tpc_size = tile_info.tpc_size;

        // TODO: what is this exactly?
        mod_pr_debug!("Buffer: Allocating TVB buffers\n");

        // This seems to be a list, with 4x2 bytes of headers and 8 bytes per entry.
        // On single-cluster devices, the used length always seems to be 1.
        // On M1 Ultra, it can grow and usually doesn't exceed 64 entries.
        // macOS allocates a whole 64K * 0x80 for this, so let's go with
        // that to be safe...
        let user_buffer_size = if inner.num_clusters > 1 {
            0x10080
        } else {
            0x80
        };
        let tvb_heapmeta_size = 0x200 + tile_info.layermeta_size;
        let preempt_size = inner.preempt1_size + inner.preempt2_size + inner.preempt3_size;

        let mut clmeta_size = 0;
        let mut meta1_size = 0;
        let mut meta2_size = 0;
        let mut meta3_size = 0;

        let clustering_sizes = if inner.num_clusters > 1 {
            let cfg = inner.cfg.clustering.as_ref().unwrap();

            clmeta_size = tile_info.layermeta_size * cfg.max_splits;
            // Maybe: (4x4 macro tiles + 1 global page)*n, 32bit each (17*4*n)
            // Unused on t602x?
            meta1_size = align(tile_info.meta1_blocks as usize * cfg.meta1_blocksize, 0x80);
            meta2_size = align(cfg.meta2_size, 0x80);
            meta3_size = align(cfg.meta3_size, 0x80);
            let meta4_size = cfg.meta4_size;

            let meta_size = clmeta_size + meta1_size + meta2_size + meta3_size + meta4_size;

            Some((cfg.max_splits * tilemap_size, meta_size))
        } else {
            None
        };

        let layout = SceneLayout {
            user_buffer: user_buffer_size,
            tvb_heapmeta: tvb_heapmeta_size,
            tvb_tilemap: tilemap_size,
            preempt_buf: preempt_size,
            clustering: clustering_sizes,
        };

        let (done, scratch) = match pool {
            Some(pool) => {
                let (vtx_done, frag_done, pooled) = pool.get(&inner.ualloc, layout)?;
                (
                    Some((vtx_done, frag_done)),
                    buffer::SceneScratchHolder::Pooled(pooled),
                )
            }
            None => (
                None,
                buffer::SceneScratchHolder::Unpooled(alloc_scene_scratch(&inner.ualloc, layout)?),
            ),
        };

        let tpc = match inner.tpc.as_ref() {
            Some(buf) if buf.len() >= tpc_size => buf.clone(),
            _ => {
                // MacOS allocates this as shared GPU+FW, but
                // priv seems to work and might be faster?
                // Needs to be FW-writable anyway, so ualloc
                // won't work.
                let buf = Arc::new(
                    inner.ualloc_priv.lock().array_empty_tagged(
                        (tpc_size + mmu::UAT_PGMSK) & !mmu::UAT_PGMSK,
                        b"TPC ",
                    )?,
                    GFP_KERNEL,
                )?;
                inner.tpc = Some(buf.clone());
                buf
            }
        };

        // Could be made strong, but we wind up with a deadlock if we try to grab the
        // pointer through the inner.buffer path inside the closure.
        let stats_pointer = inner.stats.weak_pointer();

        let _gpu = &mut alloc.gpu;

        // macOS allocates this as private. However, the firmware does not
        // DC CIVAC this before reading it (like it does most other things),
        // which causes odd cache incoherency bugs when combined with
        // speculation on the firmware side (maybe). This doesn't happen
        // on macOS because these structs are a circular pool that is mapped
        // already initialized. Just mark this shared for now.
        let scene = alloc.shared.new_init(
            try_init!(buffer::Scene::ver {
                scratch: scratch,
                buffer: self.clone(),
                tpc: tpc,
                #[ver(G >= G14X)]
                control_word: _gpu.array_empty_tagged(1, b"CWRD")?,
            }),
            |inner, _p| {
                try_init!(buffer::raw::Scene::ver {
                    #[ver(G >= G14X)]
                    control_word: inner.control_word.gpu_pointer(),
                    #[ver(G >= G14X)]
                    control_word2: inner.control_word.gpu_pointer(),
                    pass_page_count: AtomicU32::new(0),
                    unk_4: 0,
                    unk_8: U64(0),
                    unk_10: U64(0),
                    user_buffer: inner.scratch.user_buffer.gpu_pointer(),
                    unk_20: 0,
                    #[ver(V >= V13_3)]
                    unk_28: U64(0),
                    stats: stats_pointer,
                    total_page_count: AtomicU32::new(0),
                    #[ver(G < G14X)]
                    unk_30: U64(0),
                    #[ver(G < G14X)]
                    unk_38: U64(0),
                })
            },
        )?;

        let mut rebind = false;

        if inner.active_slot.is_none() {
            assert_eq!(inner.active_scenes, 0);

            let slot = inner.mgr.0.get_inner(inner.last_token, |inner, mgr| {
                inner.owners[mgr.slot() as usize] = Some(self.clone());
                Ok(())
            })?;
            rebind = slot.changed();

            mod_pr_debug!("Buffer: assigning slot {} (rebind={})", slot.slot(), rebind);

            inner.last_token = Some(slot.token());
            inner.active_slot = Some(slot);
        }

        inner.active_scenes += 1;

        Ok((
            done,
            Scene::ver {
                object: scene,
                slot: inner.active_slot.as_ref().unwrap().slot(),
                rebind,
                preempt2_off: inner.preempt1_size,
                preempt3_off: inner.preempt1_size + inner.preempt2_size,
                meta1_off: clmeta_size,
                meta2_off: clmeta_size + meta1_size,
                meta3_off: clmeta_size + meta1_size + meta2_size,
                meta4_off: clmeta_size + meta1_size + meta2_size + meta3_size,
            },
        ))
    }

    /// Increment the buffer manager usage count. Should we done once we know the Scene is ready
    /// to be committed and used in commands submitted to the GPU.
    pub(crate) fn increment(&self) {
        let inner = self.inner.lock();
        inner.info.counter.with(|raw, _inner| {
            // We could use fetch_add, but the non-LSE atomic
            // sequence Rust produces confuses the hypervisor.
            // We have inner locked anyway, so this is not racy.
            let v = raw.count.load(Ordering::Relaxed);
            raw.count.store(v + 1, Ordering::Relaxed);
        });
    }

    pub(crate) fn any_ref(&self) -> Arc<dyn core::any::Any + Send + Sync> {
        self.inner.clone()
    }
}

#[versions(AGX)]
impl Clone for Buffer::ver {
    fn clone(&self) -> Self {
        Buffer::ver {
            inner: self.inner.clone(),
        }
    }
}

#[versions(AGX)]
struct BufferSlotInner();

#[versions(AGX)]
impl slotalloc::SlotItem for BufferSlotInner::ver {
    type Data = BufferManagerInner::ver;

    fn release(&mut self, data: &mut Self::Data, slot: u32) {
        mod_pr_debug!("BufferManager: Released slot {}\n", slot);
        data.owners[slot as usize] = None;
    }
}

/// Inner data for the buffer manager, to be protected by the SlotAllocator lock.
#[versions(AGX)]
pub(crate) struct BufferManagerInner {
    owners: KVec<Option<Buffer::ver>>,
}

/// The GPU-global buffer manager, used to allocate and release buffer slots from the pool.
#[versions(AGX)]
pub(crate) struct BufferManager(slotalloc::SlotAllocator<BufferSlotInner::ver>);

#[versions(AGX)]
impl BufferManager::ver {
    pub(crate) fn new() -> Result<BufferManager::ver> {
        let mut owners = KVec::new();
        for _i in 0..(NUM_BUFFERS as usize) {
            owners.push(None, GFP_KERNEL)?;
        }
        Ok(BufferManager::ver(slotalloc::SlotAllocator::new(
            NUM_BUFFERS,
            BufferManagerInner::ver { owners },
            |_inner, _slot| Some(BufferSlotInner::ver()),
            c_str!("BufferManager::SlotAllocator"),
            static_lock_class!(),
            static_lock_class!(),
        )?))
    }

    /// Signals a Buffer to synchronously grow.
    pub(crate) fn grow(&self, slot: u32) {
        match self
            .0
            .with_inner(|inner| crate::event::slot_owner(&inner.owners, slot))
        {
            Some(owner) => {
                pr_err!(
                    "BufferManager: Unexpected grow request for slot {}. This might deadlock. Please report this bug.\n",
                    slot
                );
                owner.sync_grow();
            }
            None => {
                pr_err!(
                    "BufferManager: Received grow request for empty slot {}\n",
                    slot
                );
            }
        }
    }
}

#[versions(AGX)]
impl Clone for BufferManager::ver {
    fn clone(&self) -> Self {
        BufferManager::ver(self.0.clone())
    }
}
