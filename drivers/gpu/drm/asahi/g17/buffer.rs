// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Parameter-buffer IDs, scene ownership and sparse tiler heap growth.
//!
//! The device mutex serializes the shared ID allocator. A render graph owns
//! its buffer ID independently of the submission references using that graph;
//! a published command keeps its reference until firmware retirement is witnessed.

use super::fw::buffer as fw;
use crate::hw::t8140::resources as cfg;
pub(crate) mod target;
pub(crate) mod compact;
mod geometry;
pub(crate) use geometry::BlockGeometry;
mod layout;

use kernel::prelude::*;

const BUFFER_IDS: usize = 127;

#[derive(Copy, Clone)]
struct BufferId {
    references: u8,
    owner: bool,
    token: u64,
    /// Hardware context and PB state named by this token's M5 binding.
    bound: Option<(u32, u64)>,
}
impl BufferId {
    fn free(self) -> bool {
        self.references == 0 && !self.owner
    }
}

/// Device-wide identities for retained render parameter buffers.
pub(crate) struct BufferIds {
    entries: [BufferId; BUFFER_IDS],
    returned: [u8; BUFFER_IDS],
    returned_count: usize,
    next_token: u64,
}
impl BufferIds {
    pub(crate) fn new() -> impl Init<Self, Error> {
        kernel::try_init!(Self {
            entries <- pin_init::init_array_from_fn(|_| BufferId {
                references: 0,
                owner: false,
                token: 0,
                bound: None,
            }),
            returned <- pin_init::init_array_from_fn(|index| (BUFFER_IDS - index - 1) as u8),
            returned_count: BUFFER_IDS,
            next_token: 0,
        })
    }
    fn remove_returned(&mut self, id: u8) {
        if let Some(at) = self.returned[..self.returned_count]
            .iter()
            .position(|entry| *entry == id)
        {
            self.returned.copy_within(at + 1..self.returned_count, at);
            self.returned_count -= 1;
        }
    }
    fn return_id(&mut self, id: u8) {
        if !self.returned[..self.returned_count].contains(&id) && self.returned_count < BUFFER_IDS {
            self.returned[self.returned_count] = id;
            self.returned_count += 1;
        }
    }
    fn fresh_token(&mut self) -> u64 {
        let token = if self.next_token == u64::MAX {
            0
        } else {
            self.next_token
        };
        self.next_token = token + 1;
        token
    }
    /// All identities free and the returned stack rebuilt, as in [`Self::new`].
    /// `next_token` is left alone so a token is never reused while a late
    /// drop could still name it.
    pub(crate) fn reset_to_probe(&mut self) {
        for (index, entry) in self.entries.iter_mut().enumerate() {
            *entry = BufferId {
                references: 0,
                owner: false,
                token: 0,
                bound: None,
            };
            self.returned[index] = (BUFFER_IDS - index - 1) as u8;
        }
        self.returned_count = BUFFER_IDS;
    }

    pub(crate) fn allocate_render(&mut self) -> Result<(u8, u64)> {
        let id = if self.returned_count != 0 {
            self.returned_count -= 1;
            self.returned[self.returned_count]
        } else {
            self.entries
                .iter()
                .position(|entry| entry.free())
                .ok_or_else(|| super::capacity::refused(super::capacity::Site::ParameterBuffers))? as u8
        };
        if !self.entries[usize::from(id)].free() {
            return Err(EIO);
        }
        let token = self.fresh_token();
        self.entries[usize::from(id)] = BufferId {
            references: 1,
            owner: false,
            token,
            bound: None,
        };
        Ok((id, token))
    }

    /// Retains the existing identity for a graph independently of its jobs.
    pub(crate) fn reserve_owner(&mut self, id: u8) -> Result {
        let entry = self.entries.get(usize::from(id)).ok_or(EINVAL)?;
        if entry.owner {
            return Ok(());
        }
        if entry.free() {
            let token = self.fresh_token();
            self.entries[usize::from(id)].token = token;
            self.entries[usize::from(id)].bound = None;
        }
        self.entries[usize::from(id)].owner = true;
        self.remove_returned(id);
        Ok(())
    }
    pub(crate) fn acquire_owner(&mut self, id: u8) -> Result<(u8, u64)> {
        let entry = self.entries.get_mut(usize::from(id)).ok_or(EINVAL)?;
        if !entry.owner {
            return Err(EINVAL);
        }
        entry.references = entry.references.checked_add(1).ok_or(ENOSPC)?;
        Ok((id, entry.token))
    }
    /// A repeated token must name the same M5 PB state and hardware context.
    /// Renew it if an idle VM moved; other firmware profiles keep acquire_owner.
    pub(crate) fn acquire_owner_bound(&mut self, id: u8, context: u32, pb_va: u64)
        -> Result<(u8, u64)> {
        let entry = self.entries.get(usize::from(id)).ok_or(EINVAL)?;
        if !entry.owner {
            return Err(EINVAL);
        }
        let references = entry.references.checked_add(1).ok_or(ENOSPC)?;
        let previous = entry.bound;
        let old_token = entry.token;
        let token = if previous.is_some_and(|bound| bound != (context, pb_va)) {
            self.fresh_token()
        } else {
            old_token
        };
        let entry = &mut self.entries[usize::from(id)];
        entry.references = references;
        entry.token = token;
        entry.bound = Some((context, pb_va));
        Ok((id, token))
    }
    /// Preflight shared completion bookkeeping before any of its counters change.
    pub(crate) fn can_release(&self, id: u8) -> Result {
        let entry = self.entries.get(usize::from(id)).ok_or(EINVAL)?;
        if entry.references == 0 {
            return Err(EINVAL);
        }
        Ok(())
    }
    pub(crate) fn release(&mut self, id: u8) -> Result {
        let entry = self.entries.get_mut(usize::from(id)).ok_or(EINVAL)?;
        entry.references = entry.references.checked_sub(1).ok_or(EINVAL)?;
        if entry.free() {
            self.return_id(id);
        }
        Ok(())
    }
    pub(crate) fn unreserve_owner(&mut self, id: u8) -> Result {
        let entry = self.entries.get_mut(usize::from(id)).ok_or(EINVAL)?;
        if !entry.owner {
            return Ok(());
        }
        entry.owner = false;
        if entry.free() {
            self.return_id(id);
        }
        Ok(())
    }
}

/// Each scene and its shorter scratch slot are one lifetime. A completed
/// paired render releases both; merely publishing a later scene does not.
pub(crate) struct Scenes {
    owners: [Option<(u64, u8)>; fw::SCENES],
    scratch_slots: usize,
    next: usize,
}
impl Scenes {
    pub(crate) const fn new() -> Self {
        Self {
            owners: [None; fw::SCENES],
            scratch_slots: fw::SCRATCH_SLOTS,
            next: fw::FIRST_SCENE,
        }
    }
    fn with_slots(scratch_slots: usize) -> Result<Self> {
        if scratch_slots == 0 || scratch_slots > fw::SCENES { return Err(EINVAL); }
        Ok(Self { scratch_slots, ..Self::new() })
    }
    pub(crate) fn select(&self, ordinal: u64) -> Result<usize> {
        if let Some((_, scene)) = self
            .owners
            .iter()
            .flatten()
            .find(|(owner, _)| *owner == ordinal)
        {
            return Ok(usize::from(*scene));
        }
        (0..fw::SCENES)
            .map(|offset| (self.next + offset) % fw::SCENES)
            .find(|scene| self.owners[scene % self.scratch_slots].is_none())
            .ok_or(ENOSPC)
    }
    pub(crate) fn commit(&mut self, ordinal: u64, scene: usize) -> Result {
        if self.select(ordinal)? != scene {
            return Err(EINVAL);
        }
        let slot = &mut self.owners[scene % self.scratch_slots];
        if slot.is_none() {
            *slot = Some((ordinal, scene as u8));
            self.next = (scene + 1) % fw::SCENES;
        }
        Ok(())
    }
    pub(crate) fn release(&mut self, ordinal: u64) -> Result {
        let slot = self
            .owners
            .iter_mut()
            .find(|entry| entry.is_some_and(|(owner, _)| owner == ordinal))
            .ok_or(EINVAL)?;
        *slot = None;
        Ok(())
    }
}

unsafe extern "C" {
    fn asahi_g17_mesh_tvb_floor() -> u32;
}

/// A snapshot of the block ring; all values are modulo its fixed capacity.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) struct Cursors {
    pub(crate) total: u32,
    pub(crate) committed: u32,
    pub(crate) read: u32,
}
impl Cursors {
    fn valid(self, capacity: usize) -> bool {
        [self.total, self.committed, self.read]
            .into_iter()
            .all(|v| (v as usize) < capacity)
    }
    /// Firmware-paused growth permits consumption of the already committed
    /// prefix. Retired-host growth requires the complete snapshot unchanged.
    fn permits_capacity(self, after: Self, firmware_request: bool, capacity: usize) -> bool {
        if !self.valid(capacity)
            || !after.valid(capacity)
            || self.total != after.total
            || self.committed != after.committed
        {
            return false;
        }
        if !firmware_request {
            return self == after;
        }
        let capacity = capacity as u32;
        (after.read + capacity - self.read) % capacity
            <= (self.committed + capacity - self.read) % capacity
    }
}

/// Checked block-table indices for one bulk allocation. One ring slot stays
/// empty even when all physical backing has been retained by the owner.
pub(crate) struct Growth {
    capacity: usize,
    before: Cursors,
    added: usize,
    retained: usize,
    target: usize,
}
impl Growth {
    fn with_capacity(before: Cursors, added: usize, capacity: usize) -> Result<Self> {
        if capacity < 2 || capacity > u32::MAX as usize
            || !before.valid(capacity) || before.total != before.committed || added == 0 {
            return Err(EINVAL);
        }
        let retained = (before.total as usize + capacity - before.read as usize) % capacity;
        if retained.checked_add(added).ok_or(EOVERFLOW)? >= capacity {
            return Err(ENOSPC);
        }
        let target = (before.total as usize + added) % capacity;
        Ok(Self {
            capacity,
            before,
            added,
            retained,
            target,
        })
    }
    pub(crate) fn target(&self) -> u32 {
        self.target as u32
    }
    pub(crate) fn retained(&self) -> usize {
        self.retained
    }
    pub(crate) fn available(&self) -> usize {
        self.retained + self.added
    }
    pub(crate) fn added_slot(&self, index: usize) -> Result<usize> {
        if index >= self.added {
            return Err(EINVAL);
        }
        Ok((self.before.total as usize + index) % self.capacity)
    }
    pub(crate) fn available_slot(&self, index: usize) -> Result<usize> {
        if index >= self.available() {
            return Err(EINVAL);
        }
        Ok((self.before.read as usize + index) % self.capacity)
    }
}

/// The high-water sample estimates capacity, not current occupancy. A growth
/// reserves three times the demand only once twice that demand no longer fits.
fn automatic_target_for(used_pages: usize, current: usize, pages: usize, maximum: usize) -> Option<usize> {
    if current >= maximum {
        return None;
    }
    let need = used_pages
        .saturating_mul(2)
        .div_ceil(pages)
        .min(maximum);
    if need <= current {
        return None;
    }
    Some(
        used_pages
            .saturating_mul(3)
            .div_ceil(pages)
            .min(maximum),
    )
}

/// `target` of a host growth for a render that requires `required` blocks, of a heap with
/// `primary` blocks of primary backing in a VM whose `heaps` heaps hold `grown` blocks of growth
/// and leave `free` block slots in the growth arenas. Beyond `required` the heap grows to at most
/// its primary and an equal share of that room. A heap's growth or shrink only moves slots
/// between `free` and `grown`, so the share changes only as heaps come and go or other objects
/// take or leave arena room.
fn growth_target(target: usize, required: usize, primary: usize, free: usize, grown: usize,
    heaps: usize) -> usize {
    let share = primary.saturating_add(free.saturating_add(grown) / heaps.max(1));
    target.min(required.max(share))
}

/// Whether `bytes` more kernel memory keeps the device's GPU memory more than an
/// eighth below the device limit, and `client`'s committed memory more than an
/// eighth below the per-client limit (`memacct`). A busy pair's growth is only
/// ahead of need, so it never takes the device or a client close to a limit;
/// firmware grow requests still serve the pair.
fn busy_growth_admitted(bytes: u64, client: Option<&Arc<crate::memacct::Client>>) -> bool {
    let ledger = &crate::memacct::LEDGER;
    let within = |used: u64, limit: u64| limit == 0 || used.saturating_add(bytes) <= limit - limit / 8;
    within(
        ledger.user_committed.load(Ordering::Relaxed)
            .saturating_add(ledger.kernel_resident.load(Ordering::Relaxed)),
        ledger.limit.load(Ordering::Relaxed),
    ) && client.is_none_or(|client| {
        within(client.committed(), ledger.client_limit.load(Ordering::Relaxed))
    })
}

use super::object::{CpuMap, KernelObject};
use crate::{driver::AsahiDrmDevice, mmu};
use core::ops::Range;

pub(crate) fn compact_alias(
    object: &KernelObject,
    vm: &mmu::Vm,
    source: Range<usize>,
    align: u64,
    prot: mmu::Prot,
    guard: usize,
) -> Result<mmu::KernelMapping> {
    alias_in(&cfg::compact_ranges(), object, vm, source, align, prot, guard)
}

/// [`compact_alias`] in the first of `ranges` with room.
fn alias_in(
    ranges: &[Range<u64>],
    object: &KernelObject,
    vm: &mmu::Vm,
    source: Range<usize>,
    align: u64,
    prot: mmu::Prot,
    guard: usize,
) -> Result<mmu::KernelMapping> {
    let need = source
        .end
        .checked_sub(source.start)
        .and_then(|n| n.checked_add(guard))
        .ok_or(EOVERFLOW)? as u64;
    for range in ranges.iter().cloned() {
        if range.end.saturating_sub(range.start) < need {
            continue;
        }
        match object.map_range(vm, source.clone(), range, align, prot, guard) {
            Ok(mapping) => return Ok(mapping),
            Err(error) if error == ENOSPC => {}
            Err(error) => return Err(error),
        }
    }
    Err(ENOSPC)
}

/// Allocated aliases remain private until the owner installs them in its VM
/// cache. On rollback mappings are destroyed before backing memory.
pub(crate) struct TvbGrowth {
    mappings: KVec<mmu::KernelMapping>,
    addresses: KVec<u64>,
    extensions: KVec<KernelObject>,
    /// Why the growth stopped short of its target: ENOMEM or ENOSPC.
    stopped: Option<Error>,
}

/// Blocks of one growth extension at most. A shrink gives back whole trailing extensions of a
/// NEO heap, so this is its step: 8 MiB, 16 periods of shrink credit, and 53 extensions in a
/// full block table.
const EXTENSION_BLOCKS: usize = 64;

/// Aliases and backing of growth extensions a shrink removed from an idle
/// heap. Field order unmaps the aliases before freeing their backing.
pub(crate) struct TvbRelease {
    _mappings: KVec<mmu::KernelMapping>,
    _extensions: KVec<KernelObject>,
}

/// Packed 128-KiB data blocks mapped at guarded 160-KiB virtual strides.
/// Firmware owns their contents; CPU zeroing occurs only on fresh backing.
///
/// M5 blocks use their own geometry ([`BlockGeometry::m5`]): sparse, at the
/// geometry's backing stride, in the M5 compact window.
pub(crate) struct Tvb {
    geometry: BlockGeometry,
    addresses: KVec<u64>,
    // Retain sparse-block backing until the pool and its aliases retire.
    _primary: KernelObject,
    extensions: KVec<KernelObject>,
}
impl Tvb {
    /// Blocks are packed in the backing; only their VA placement keeps the
    /// stride and its trailing guard.
    fn bytes(blocks: usize) -> Result<usize> {
        blocks.checked_mul(cfg::TVB_BLOCK_SIZE).ok_or(EOVERFLOW)
    }
    fn backing_bytes(geometry: BlockGeometry, blocks: usize) -> Result<usize> {
        if geometry == BlockGeometry::NEO {
            return Self::bytes(blocks);
        }
        geometry.backing_bytes(blocks)
    }
    /// Backing for `blocks` blocks to be mapped into `vm`, charged to `client` if there is one
    /// ([`KernelObject::client_backing`]). M5 blocks are mapped one by one in the compact
    /// window, which is checked for room for all of them first.
    fn allocate(
        dev: &AsahiDrmDevice,
        vm: &mmu::Vm,
        geometry: BlockGeometry,
        blocks: usize,
        client: Option<&Arc<crate::memacct::Client>>,
    ) -> Result<KernelObject> {
        let bytes = Self::backing_bytes(geometry, blocks)?;
        if geometry != BlockGeometry::NEO {
            compact::PairObject::ParameterBlock.check_room(vm, geometry.block_bytes, blocks)?;
        }
        KernelObject::client_backing(dev, bytes, client)
    }
    /// Maps a NEO block in the first of `ranges` with room; other geometries have their own.
    fn map_block(
        object: &KernelObject,
        vm: &mmu::Vm,
        relative: usize,
        geometry: BlockGeometry,
        ranges: &[Range<u64>],
    ) -> Result<mmu::KernelMapping> {
        if geometry != BlockGeometry::NEO {
            let start = relative.checked_mul(geometry.backing_stride).ok_or(EOVERFLOW)?;
            let source = start..start.checked_add(geometry.block_bytes).ok_or(EOVERFLOW)?;
            let mapping = compact::PairObject::ParameterBlock.map(object, vm, source,
                mmu::PROT_GPU_SHARED_RW)?;
            geometry.compact_page(mapping.iova())?;
            return Ok(mapping);
        }
        let start = relative.checked_mul(cfg::TVB_BLOCK_SIZE).ok_or(EOVERFLOW)?;
        let source = start..start.checked_add(cfg::TVB_BLOCK_SIZE).ok_or(EOVERFLOW)?;
        let mapping = alias_in(
            ranges,
            object,
            vm,
            source,
            cfg::TVB_PAGE,
            mmu::PROT_GPU_SHARED_RW,
            cfg::TVB_BLOCK_STRIDE as usize - cfg::TVB_BLOCK_SIZE,
        )?;
        fw::compact_page(mapping.iova())?;
        Ok(mapping)
    }
    pub(crate) fn new(
        dev: &AsahiDrmDevice,
        vm: &mmu::Vm,
        blocks: usize,
    ) -> Result<(Self, KVec<mmu::KernelMapping>)> {
        Self::with_geometry(dev, vm, blocks, BlockGeometry::NEO)
    }
    pub(crate) fn with_geometry(
        dev: &AsahiDrmDevice,
        vm: &mmu::Vm,
        blocks: usize,
        geometry: BlockGeometry,
    ) -> Result<(Self, KVec<mmu::KernelMapping>)> {
        if blocks == 0 || blocks > geometry.max_blocks() {
            return Err(ERANGE);
        }
        // The client's passes and geometry size M5 blocks, so they are charged to it; a NEO
        // heap's primary blocks are kernel memory.
        let client = if geometry == BlockGeometry::NEO { None } else { vm.memory_client() };
        let backing = Self::allocate(dev, vm, geometry, blocks, client)?;
        let mut mappings = KVec::with_capacity(blocks, GFP_KERNEL)?;
        let mut addresses = KVec::with_capacity(blocks, GFP_KERNEL)?;
        for index in 0..blocks {
            let mapping = Self::map_block(&backing, vm, index, geometry, &cfg::compact_ranges())?;
            addresses.push(mapping.iova(), GFP_KERNEL)?;
            mappings.push(mapping, GFP_KERNEL)?;
        }
        Ok((
            Self {
                geometry,
                addresses,
                _primary: backing,
                extensions: KVec::new(),
            },
            mappings,
        ))
    }
    pub(crate) fn blocks(&self) -> usize {
        self.addresses.len()
    }
    pub(crate) fn addresses(&self) -> &[u64] {
        &self.addresses
    }
    /// Blocks of each growth extension; extensions are packed like the primary.
    fn extension_blocks(extension: &KernelObject) -> usize {
        extension.size() / cfg::TVB_BLOCK_SIZE
    }
    /// Blocks of the primary backing, which a heap never gives back.
    fn primary_blocks(&self) -> usize {
        self.extensions
            .iter()
            .fold(self.blocks(), |blocks, extension| {
                blocks.saturating_sub(Self::extension_blocks(extension))
            })
    }

    pub(crate) fn prepare_growth(
        &mut self,
        dev: &AsahiDrmDevice,
        vm: &mmu::Vm,
        target: usize,
    ) -> Result<Option<TvbGrowth>> {
        if target <= self.blocks() {
            return Ok(None);
        }
        if target > self.geometry.max_blocks() {
            return Err(ERANGE);
        }
        let added = target - self.blocks();
        let count = added.div_ceil(EXTENSION_BLOCKS);
        self.extensions.reserve(count, GFP_KERNEL)?;
        self.addresses.reserve(added, GFP_KERNEL)?;
        // Declared first, so an error drops the mappings before their backing.
        let mut extensions = KVec::with_capacity(count, GFP_KERNEL)?;
        let mut mappings = KVec::with_capacity(added, GFP_KERNEL)?;
        let mut addresses = KVec::with_capacity(added, GFP_KERNEL)?;
        let mut stopped = None;
        let ranges = cfg::tvb_growth_ranges();
        while addresses.len() < added {
            let (start, made) = (addresses.len(), extensions.len());
            let blocks = (added - start).min(EXTENSION_BLOCKS);
            let result = (|| {
                // The client's renders size the growth, so it is charged to the client. Each
                // extension is admitted, and on M5 checked for room, before it is allocated.
                extensions.push(Self::allocate(dev, vm, self.geometry, blocks,
                    vm.memory_client())?, GFP_KERNEL)?;
                let backing = extensions.last().ok_or(EIO)?;
                for relative in 0..blocks {
                    let mapping = Self::map_block(backing, vm, relative, self.geometry, &ranges)?;
                    addresses.push(mapping.iova(), GFP_KERNEL)?;
                    mappings.push(mapping, GFP_KERNEL)?;
                }
                Ok(())
            })();
            match result {
                Ok(()) => {}
                // Over a memory limit, or out of memory or of growth arenas: keep the whole
                // extensions made so far.
                Err(error) if error == ENOMEM || error == ENOSPC => {
                    mappings.truncate(start);
                    addresses.truncate(start);
                    extensions.truncate(made);
                    stopped = Some(error);
                    break;
                }
                Err(error) => return Err(error),
            }
        }
        Ok(Some(TvbGrowth {
            mappings,
            addresses,
            extensions,
            stopped,
        }))
    }
}

use super::object::Allocator;
use core::sync::atomic::{fence, AtomicU32, AtomicU64, Ordering};
use kernel::sync::Arc;

/// Bytes per scene of an M5 metrics entry (the M5 graph layout's metric stride).
const M5_METRIC_STRIDE: usize = 64;

/// First-free metrics entries are shared by all parameter-buffer graphs.
/// An entry returns only when the graph and its firmware references retire.
pub(crate) struct MetricsIds {
    used: [AtomicU64; 2],
    scene_stride: usize,
    /// Bytes from one entry to the next. An M5 entry starts its own pages, so a
    /// client VM maps the entries of its own renders and no others.
    entry_pitch: usize,
}
impl MetricsIds {
    pub(crate) fn new() -> Self {
        Self {
            used: [
                AtomicU64::new(0),
                AtomicU64::new(!((1u64 << (fw::METRICS_SLOTS - 64)) - 1)),
            ],
            scene_stride: size_of::<u32>(),
            entry_pitch: size_of::<u32>() * fw::SCENES,
        }
    }
    /// The allocator of the firmware's metrics entries: G17P's fixed entries,
    /// or M5's `M5_METRIC_STRIDE`-byte scene entries.
    pub(crate) fn for_firmware(m5: bool) -> Result<Self> {
        if m5 {
            Self::with_stride(M5_METRIC_STRIDE)
        } else {
            Ok(Self::new())
        }
    }
    /// The M5 metrics entries: `scene_stride` bytes per scene, bounded by the
    /// backing each lease is taken from.
    pub(crate) fn with_stride(scene_stride: usize) -> Result<Self> {
        if scene_stride < 4 || scene_stride % 4 != 0 { return Err(EINVAL); }
        Ok(Self {
            used: [AtomicU64::new(0), AtomicU64::new(0)],
            scene_stride,
            entry_pitch: Self::entry_pitch(scene_stride)?,
        })
    }
    /// The pitch of entries of `scene_stride`-byte scenes: each starts its own pages.
    pub(crate) fn entry_pitch(scene_stride: usize) -> Result<usize> {
        scene_stride.checked_mul(fw::SCENES)
            .and_then(|bytes| bytes.checked_next_multiple_of(mmu::UAT_PGSZ))
            .ok_or(EOVERFLOW)
    }
    /// Backing required for every entry owned by this allocator.
    pub(crate) fn storage_bytes(&self) -> Result<usize> {
        self.entry_pitch.checked_mul(self.used.len() * u64::BITS as usize)
            .ok_or(EOVERFLOW)
    }
}

pub(crate) struct MetricsLease {
    backing: Arc<KernelObject>,
    allocator: Arc<MetricsIds>,
    slot: usize,
    addresses: fw::MetricsAddresses,
    scene_stride: usize,
    /// M5: the client VM's view of this entry's pages alone.
    client: Option<mmu::KernelMapping>,
}
impl MetricsLease {
    /// M5: maps this entry's pages, and no other entry, into the client VM,
    /// where the GPU writes the entry while the render runs.
    pub(crate) fn map_client(&mut self, vm: &mmu::Vm) -> Result {
        if self.client.is_some() {
            return Err(EINVAL);
        }
        let pitch = self.allocator.entry_pitch;
        let offset = self.slot.checked_mul(pitch).ok_or(EOVERFLOW)?;
        // The J813's firmware touches a render's metrics in context 0, whose user root is the
        // kernel lower VM, at the client's address. That VM maps the whole backing at the compact
        // window's start (InitData::bind_m5_metrics), so place the entry where its offset puts
        // it there.
        let fixed = super::J813_FORMS.load(Ordering::Relaxed).then(|| {
            let at = compact::window().start + offset as u64;
            compact::PairObject::Metrics.map_at(&self.backing, vm, offset..offset + pitch, at,
                mmu::PROT_GPU_SHARED_RW).ok()
        }).flatten();
        let client = match fixed {
            Some(client) => client,
            None => compact::PairObject::Metrics.map(&self.backing, vm, offset..offset + pitch,
                mmu::PROT_GPU_SHARED_RW)?,
        };
        self.addresses.client = client.iova();
        self.client = Some(client);
        Ok(())
    }
    /// Clears only the selected retired metrics entry before reusing it.
    pub(crate) fn new(
        ids: &Arc<MetricsIds>,
        object: &Arc<KernelObject>,
        bases: fw::MetricsAddresses,
    ) -> Result<Self> {
        let scene_stride = ids.scene_stride;
        let bytes = ids.entry_pitch;
        // The fixed G17P entries are bounded by their reserved bits; an M5
        // allocator by the backing the lease is taken from.
        let slots = if scene_stride == size_of::<u32>() { ids.used.len() * 64 } else {
            // The M5 backing covers every entry of its allocator.
            if object.size() < ids.storage_bytes()? {
                return Err(EINVAL);
            }
            (object.size() / bytes).min(ids.used.len() * 64)
        };
        let mut selected = None;
        for (bank, used) in ids.used.iter().enumerate() {
            let mut value = used.load(Ordering::Acquire);
            loop {
                let bit = value.trailing_ones();
                if bit == 64 || bank * 64 + bit as usize >= slots {
                    break;
                }
                match used.compare_exchange_weak(
                    value,
                    value | (1u64 << bit),
                    Ordering::AcqRel,
                    Ordering::Acquire,
                ) {
                    Ok(_) => {
                        selected = Some(bank * 64 + bit as usize);
                        break;
                    }
                    Err(current) => value = current,
                }
            }
            if selected.is_some() {
                break;
            }
        }
        let slot = selected.ok_or_else(|| super::capacity::refused(super::capacity::Site::MetricsIds))?;
        // Construct the lease before any fallible address/view validation so
        // every constructor failure returns the selected bit.
        let mut lease = Self {
            backing: object.clone(),
            allocator: ids.clone(),
            slot,
            addresses: fw::MetricsAddresses::default(),
            scene_stride,
            client: None,
        };
        let offset = slot * bytes;
        lease.addresses = fw::MetricsAddresses {
            firmware: bases.firmware.checked_add(offset as u64).ok_or(EOVERFLOW)?,
            client: bases.client.checked_add(offset as u64).ok_or(EOVERFLOW)?,
        };
        let words = object.pointer(offset, bytes)?.cast::<u32>();
        object.word(offset)?;
        for index in 0..bytes / size_of::<u32>() {
            // SAFETY: The complete naturally aligned metrics entry, with the rest of
            // its pages on M5, is inside the retained object; the exclusive lease
            // excludes other owners.
            unsafe { words.add(index).write_volatile(0) };
        }
        Ok(lease)
    }
}
impl Drop for MetricsLease {
    fn drop(&mut self) {
        // The client's view is unmapped before another render can lease the entry.
        drop(self.client.take());
        self.allocator.used[self.slot / 64]
            .fetch_and(!(1u64 << (self.slot % 64)), Ordering::Release);
    }
}

pub(crate) struct ManagerArgs {
    pub(crate) scratch: u64,
    pub(crate) discard: u64,
    pub(crate) buffer_id: u8,
    pub(crate) cluster_affinity: u32,
    pub(crate) generation: u64,
    pub(crate) first_ordinal: u64,
    /// The firmware variant's normal maximum in blocks (`Variant::tvb_normal_blocks`): on NEO
    /// heaps a floor that memory may raise; unused on others.
    pub(crate) normal_blocks: usize,
}

/// A retained parameter-buffer graph and all of its sparse backing. Client
/// mappings live in the VM's owner cache; graph replacement never returns a
/// published backing early merely because an error fence was signalled.
pub(crate) struct Manager {
    _page_list: mmu::KernelMapping,
    graph: KernelObject,
    layout: layout::Layout,
    /// The firmware variant's normal maximum (`ManagerArgs::normal_blocks`), before memory raises it.
    variant_normal_blocks: usize,
    tvb: Tvb,
    metrics: MetricsLease,
    /// Boxed: the per-scene owner table would otherwise make every `Manager` value large, and
    /// one is built and moved through the frames of the submit path that creates a pair.
    scenes: KBox<Scenes>,
    page_list_client: u64,
    scratch: u64,
    buffer_id: u8,
    cluster_affinity: u32,
    generation: u64,
    shrink: Shrink,
    /// A tiling pass initialized this buffer manager (25G83 InitBM published).
    initialized: bool,
}

/// Native tiler-heap shrink policy, matching the heap behaviour seen
/// under macOS. Once per
/// period the page high-water folds into an average,
/// `max((sample + 4 * average) / 5, sample)`. Each period whose average
/// stays below a quarter of the capacity earns one 512 KiB block of shrink,
/// and a heap idle for ten seconds returns to its minimum. Only an idle heap
/// is rebuilt here, by whole growth extensions.
///
/// Unlike macOS, the minimum keeps what the recent work needs: never below
/// the size at which the automatic growth check would grow the heap again
/// for the largest high-water sample of the last ten active periods. A
/// shrink then never makes the next pass at the recent load grow back.
const SHRINK_PERIOD_NS: u64 = 1_000_000_000;
const SHRINK_IDLE_NS: u64 = 10_000_000_000;
/// Blocks in one native 512 KiB parameter-buffer block.
const SHRINK_STEP_BLOCKS: usize = 0x8_0000 / cfg::TVB_BLOCK_SIZE;
/// Active periods in the recent-load window.
const SHRINK_WINDOW: usize = (SHRINK_IDLE_NS / SHRINK_PERIOD_NS) as usize;

#[derive(Default)]
struct Shrink {
    last_busy: u64,
    period_start: u64,
    /// High-water samples since the last period and the last growth check.
    period_max: u32,
    growth_max: u32,
    average: u32,
    credit: usize,
    /// Blocks the most recent pass layout required.
    required: usize,
    /// High-water samples of the last active periods (with a sample or a
    /// pass) and their largest value. Idle periods leave both unchanged.
    window: [u32; SHRINK_WINDOW],
    window_next: usize,
    busy_peak: u32,
    /// Blocks before the first growth the host made while the pair was busy,
    /// since the last idle growth or the shrink that gave it back (0: none).
    /// An idle shrink may return to this size: that growth only serves
    /// renders overlapping in flight.
    busy_base: usize,
    /// Host ns before which the host does not grow the heap beyond the blocks a render
    /// requires, after a growth was refused, failed or stopped short.
    retry: u64,
}

pub(crate) struct Submitted<'a> {
    word: &'a AtomicU32,
    next: u32,
}
impl Submitted<'_> {
    pub(crate) fn commit(self) {
        self.word.store(self.next, Ordering::Relaxed);
        fence(Ordering::SeqCst);
    }
}

impl Manager {
    pub(crate) fn new(
        alloc: &Allocator<'_>,
        vm: &mmu::Vm,
        tvb: Tvb,
        metrics: MetricsLease,
        args: ManagerArgs,
    ) -> Result<Self> {
        let geometry = tvb.geometry;
        let neo = geometry == BlockGeometry::NEO;
        let mut layout = if neo {
            layout::Layout::neo(crate::memacct::total_ram_bytes())
        } else {
            layout::Layout::m5(geometry)?
        };
        if neo {
            if args.normal_blocks == 0 || args.normal_blocks > geometry.max_blocks() {
                return Err(EINVAL);
            }
            // The firmware variant's maximum is a floor (the full table where all four
            // clusters tile); more memory may raise it, never lower it.
            layout.normal_blocks = layout.normal_blocks.max(args.normal_blocks);
        }
        if metrics.scene_stride != layout.metric_stride {
            return Err(EINVAL);
        }
        // The parameter-buffer graph's kernel mapping, in the upper half every execution context
        // includes, is the firmware's alone. The GPU reaches its page list only through the
        // client alias below.
        let mut graph = alloc.kernel(
            layout.bytes,
            cfg::TVB_PAGE,
            mmu::PROT_FW_SHARED_RW,
            CpuMap::WriteCombined,
        )?;
        let source = layout.pages..layout.pages + layout.page_bytes;
        let page_list = if neo {
            compact_alias(
                &graph,
                vm,
                source,
                cfg::TVB_PAGE,
                mmu::PROT_GPU_FW_SHARED_RW,
                mmu::UAT_PGSZ,
            )?
        } else {
            compact::PairObject::PageList.map(&graph, vm, source, mmu::PROT_GPU_FW_SHARED_RW)?
        };
        let address = graph.gpu_va();
        let graph_args = fw::GraphArgs {
            fw_va: address,
            page_list_client: page_list.iova(),
            metrics: metrics.addresses,
            blocks: tvb.addresses(),
            scratch: args.scratch,
            discard: args.discard,
            buffer_id: args.buffer_id.into(),
            cluster_affinity: args.cluster_affinity,
            generation: args.generation,
            normal_blocks: layout.normal_blocks,
        };
        if neo {
            graph.initialize::<fw::Graph>(0, |view| view.init(&graph_args))?;
        } else {
            layout.initialize(geometry, &graph_args, graph.bytes_mut())?;
        }
        fence(Ordering::SeqCst);
        let mut scenes = KBox::new(Scenes::with_slots(layout.scratch_slots)?, GFP_KERNEL)?;
        scenes.commit(args.first_ordinal, fw::FIRST_SCENE)?;
        let page_list_client = page_list.iova();
        Ok(Self {
            _page_list: page_list,
            graph,
            layout,
            variant_normal_blocks: args.normal_blocks,
            tvb,
            metrics,
            scenes,
            page_list_client,
            scratch: args.scratch,
            buffer_id: args.buffer_id,
            cluster_affinity: args.cluster_affinity,
            generation: args.generation,
            shrink: Shrink::default(),
            initialized: false,
        })
    }

    pub(crate) fn cluster_affinity(&self) -> u32 {
        self.cluster_affinity
    }

    /// Whether a published tiling pass initialized this manager (25G83 InitBM).
    pub(crate) fn initialized(&self) -> bool {
        self.initialized
    }

    pub(crate) fn mark_initialized(&mut self) {
        self.initialized = true;
    }

    /// The firmware booted cold and holds no manager: the next tiling pass initializes it again.
    pub(crate) fn forget_firmware(&mut self) {
        self.initialized = false;
    }
    pub(crate) fn buffer_id(&self) -> u8 {
        self.buffer_id
    }
    pub(crate) fn blocks(&self) -> usize {
        self.tvb.blocks()
    }
    pub(crate) fn page_count(&self) -> Result<u32> {
        self.blocks().checked_mul(self.tvb.geometry.pages()).ok_or(EOVERFLOW)?
            .try_into().map_err(|_| EOVERFLOW)
    }
    pub(crate) fn firmware_target(&self) -> usize {
        let step = if self.variant_normal_blocks >= fw::NORMAL_MAX_BLOCKS_FOUR_CLUSTERS {
            fw::GROW_BLOCKS_FOUR_CLUSTERS
        } else {
            fw::GROW_BLOCKS
        };
        self.blocks().saturating_add(step).min(self.tvb.geometry.max_blocks())
    }
    /// The most blocks this buffer's geometry can hold.
    pub(crate) fn max_blocks(&self) -> usize {
        self.tvb.geometry.max_blocks()
    }
    /// The blocks an A18 Pro heap holds ahead of a render with mesh shading
    /// (`aurora.g17_mesh_tvb_floor`): the firmware variant's normal maximum, 1,118 blocks on the
    /// 8 GiB A18 Pro (the size its automatic growth reaches), not raised by memory. None on other
    /// heaps, or with the switch off.
    pub(crate) fn mesh_floor(&self) -> Option<usize> {
        // SAFETY: Reads a module parameter; no other effect.
        let enabled = unsafe { asahi_g17_mesh_tvb_floor() } != 0;
        (enabled && self.tvb.geometry == BlockGeometry::NEO).then_some(self.variant_normal_blocks)
    }
    /// Read-only diagnostic while firmware is halted. In particular this
    /// does not reset the high-water counter as automatic_target() does.
    pub(crate) fn report_recovery(&self) {
        let read = |offset| -> Result<u32> {
            Ok(self.graph.word(offset)?.load(Ordering::Relaxed))
        };
        pr_warn!("G17: recovery tvb id={} blocks={} cursors={:?} pages={:?} capacity={:?} producer={:?} consumer={:?} max_pages={:?} reset={:?} initialized={}\n",
            self.buffer_id, self.blocks(), self.cursors(),
            read(core::mem::offset_of!(fw::State, pages)),
            read(core::mem::offset_of!(fw::State, block_capacity)),
            read(core::mem::offset_of!(fw::State, producer)),
            read(core::mem::offset_of!(fw::State, consumer)),
            read(self.layout.control + core::mem::offset_of!(fw::Control, max_pages)),
            read(self.layout.control + core::mem::offset_of!(fw::Control, reset)),
            self.initialized);
    }
    pub(crate) fn state_va(&self) -> u64 {
        self.graph.gpu_va()
    }
    pub(crate) fn page_list_va(&self) -> u64 {
        self.page_list_client
    }
    pub(crate) fn trailer_va(&self) -> u64 {
        self.graph.gpu_va() + self.layout.scenes as u64 + (fw::SCENES * size_of::<fw::Scene>()) as u64
    }
    pub(crate) fn scene_va(&self, index: usize) -> Result<u64> {
        if index >= fw::SCENES {
            return Err(EINVAL);
        }
        Ok(self.graph.gpu_va() + self.layout.scenes as u64 + (index * size_of::<fw::Scene>()) as u64)
    }
    pub(crate) fn scene_registers(&self, index: usize) -> Result<(u64, u64)> {
        if self.tvb.geometry == BlockGeometry::NEO {
            return fw::scene_registers(index, self.scratch, self.metrics.addresses.client);
        }
        if index >= fw::SCENES { return Err(EINVAL); }
        let scratch = self.scratch.checked_sub(self.tvb.geometry.base).ok_or(EINVAL)?
            .checked_add((index % self.layout.scratch_slots * self.layout.scratch_stride) as u64)
            .ok_or(EOVERFLOW)?;
        let metric = self.metrics.addresses.client.checked_sub(self.tvb.geometry.base)
            .ok_or(EINVAL)?
            .checked_add((index * self.layout.metric_stride) as u64).ok_or(EOVERFLOW)?;
        if scratch > u32::MAX as u64 || metric > u32::MAX as u64 || metric & 3 != 0 {
            return Err(EINVAL);
        }
        Ok((scratch, metric | 1))
    }
    pub(crate) fn prepare_scene(&mut self, ordinal: u64) -> Result<usize> {
        let scene = self.scenes.select(ordinal)?;
        let offset = self.layout.scenes + scene * size_of::<fw::Scene>();
        let used = self
            .graph
            .word(offset + core::mem::offset_of!(fw::Scene, used))?;
        let generation = self
            .graph
            .pointer(offset + core::mem::offset_of!(fw::Scene, generation), 8)?;
        let id = self
            .graph
            .word(core::mem::offset_of!(fw::State, buffer_id))?;
        used.store(0, Ordering::Relaxed);
        // SAFETY: The complete packed field was checked before any write.
        // This scene is exclusively retained or still unclaimed.
        unsafe { generation.cast::<u64>().write_unaligned(self.generation) };
        id.store(u32::from(self.buffer_id), Ordering::Relaxed);
        fence(Ordering::SeqCst);
        Ok(scene)
    }
    pub(crate) fn claim_scene(&mut self, ordinal: u64, scene: usize) -> Result {
        self.scenes.commit(ordinal, scene)
    }
    pub(crate) fn retire_scene(&mut self, ordinal: u64) -> Result {
        self.scenes.release(ordinal)
    }
    pub(crate) fn prepare_submission(&mut self) -> Result<Submitted<'_>> {
        let word = self.graph.word(self.layout.counter)?;
        Ok(Submitted {
            word,
            next: word.load(Ordering::Relaxed).wrapping_add(1),
        })
    }
    /// Reads the firmware page high-water and requests its reset. Both the
    /// growth check and the shrink period see every sample.
    fn sample_max_pages(&mut self) -> Result<u32> {
        let max_pages = self
            .graph
            .word(self.layout.control + core::mem::offset_of!(fw::Control, max_pages))?;
        let reset = self
            .graph
            .word(self.layout.control + core::mem::offset_of!(fw::Control, reset))?;
        fence(Ordering::Acquire);
        let pages = max_pages.load(Ordering::Relaxed);
        fence(Ordering::Release);
        reset.store(1, Ordering::Relaxed);
        self.shrink.period_max = self.shrink.period_max.max(pages);
        self.shrink.growth_max = self.shrink.growth_max.max(pages);
        Ok(pages)
    }
    pub(crate) fn automatic_target(&mut self, now: u64) -> Result<Option<usize>> {
        if now < self.shrink.retry {
            return Ok(None);
        }
        self.sample_max_pages()?;
        let pages = core::mem::take(&mut self.shrink.growth_max);
        Ok(automatic_target_for(pages as usize, self.blocks(), self.tvb.geometry.pages(),
            self.layout.normal_blocks))
    }
    /// The growth of a pair with work in flight ahead of a render that needs
    /// `required` blocks at `now`: the layout's blocks, or the automatic target
    /// from the page high-water since the last sample, which is read without
    /// requesting its reset (the idle growth check and the shrink period own the
    /// samples). None keeps the heap: the growth is not needed, waits for a
    /// retry after a refusal, or would take the device or `client` within an
    /// eighth of a memory limit (it is then retried a shrink period later).
    pub(crate) fn busy_target(
        &mut self,
        required: usize,
        now: u64,
        client: Option<&Arc<crate::memacct::Client>>,
    ) -> Result<Option<usize>> {
        // Every heap of the block geometry the A18 Pro and the M4 Pro and Max share takes
        // appended blocks while the firmware uses it, the path its grow requests take. M5
        // heaps have their own geometry and are never shrunk (`shrinkable`), so growth made
        // for renders in flight together would never be given back.
        if self.tvb.geometry != BlockGeometry::NEO || now < self.shrink.retry {
            return Ok(None);
        }
        let max_pages = self
            .graph
            .word(self.layout.control + core::mem::offset_of!(fw::Control, max_pages))?;
        fence(Ordering::Acquire);
        let pages = max_pages.load(Ordering::Relaxed) as usize;
        let current = self.blocks();
        let feedback = automatic_target_for(pages, current, self.tvb.geometry.pages(),
            self.layout.normal_blocks).unwrap_or(0);
        let target = required.max(feedback).min(self.max_blocks());
        if target <= current {
            return Ok(None);
        }
        let bytes = Tvb::backing_bytes(self.tvb.geometry, target - current)? as u64;
        if !busy_growth_admitted(bytes, client) {
            self.defer_growth(now);
            super::trace::heap(super::trace::HEAP_HOST_BUSY, false, current, current);
            return Ok(None);
        }
        Ok(Some(target))
    }
    /// `target` of a host growth for a render that requires `required` blocks, capped at this
    /// heap's share of `vm`'s growth arenas ([`growth_target`]). The arenas hold two heaps at
    /// their normal maximum and a VM may have any number of render pairs, so without the cap the
    /// heaps that grow first take all of them. Required blocks are never capped. A growth the
    /// share cuts to nothing is retried a shrink period later, as a refused one is. Called
    /// without the device lock: it walks the arenas under the VM's.
    pub(crate) fn host_target(
        &mut self,
        vm: &mmu::Vm,
        target: usize,
        required: usize,
    ) -> Result<usize> {
        if self.tvb.geometry != BlockGeometry::NEO || target <= required.max(self.blocks()) {
            return Ok(target);
        }
        let mut free = 0;
        for range in cfg::tvb_growth_ranges() {
            let (used, _) = vm.capacity(range.clone())?;
            let room = (range.end - range.start).saturating_sub(used);
            free += (room / cfg::TVB_BLOCK_STRIDE) as usize;
        }
        // Another pair's growth mapped but not yet committed counts in neither or both: the
        // share is off by it until the next attempt, which defers or stops short.
        let (heaps, grown) = vm.render_pool_growth();
        let target = growth_target(target, required, self.tvb.primary_blocks(), free, grown, heaps);
        if target <= self.blocks() {
            self.defer_growth(super::now_ns());
        }
        Ok(target)
    }
    /// A growth was refused, failed or stopped short at `now`: grow beyond what a render
    /// requires only a shrink period later, as every attempt allocates and maps afresh.
    pub(crate) fn defer_growth(&mut self, now: u64) {
        self.shrink.retry = now.saturating_add(SHRINK_PERIOD_NS);
    }
    /// Records the blocks a pass layout requires, the floor of any shrink.
    /// A pass is being prepared at `now`; the heap counts as busy.
    pub(crate) fn note_required(&mut self, blocks: usize, now: u64) {
        self.shrink.required = blocks;
        self.shrink.last_busy = now;
    }
    /// The smallest heap a shrink may leave: the primary backing, the blocks
    /// of the last pass layout, and the size below which the automatic growth
    /// check would grow again for the recent peak.
    fn shrink_floor(&self) -> usize {
        let recent = (self.shrink.busy_peak as usize)
            .saturating_mul(2)
            .div_ceil(cfg::TVB_PAGES_PER_BLOCK);
        let minimum = self.tvb.primary_blocks().max(self.shrink.required);
        // Growth made while the pair was busy goes back down to the size it had
        // before, also below the recent peak, which counts renders in flight
        // together.
        let busy = if self.shrink.busy_base != 0 {
            minimum.max(self.shrink.busy_base)
        } else {
            usize::MAX
        };
        minimum.max(recent).min(busy)
    }
    /// The host grew this heap from `previous` blocks while the pair was busy.
    pub(crate) fn note_busy_growth(&mut self, previous: usize) {
        if self.shrink.busy_base == 0 {
            self.shrink.busy_base = previous;
        }
    }
    /// Whether the heap holds growth beyond its primary backing.
    /// M5 heaps are never shrunk.
    pub(crate) fn grown(&self) -> bool {
        self.tvb.geometry == BlockGeometry::NEO && !self.tvb.extensions.is_empty()
    }
    /// Whether the heap holds growth that a shrink could give back.
    pub(crate) fn shrinkable(&self) -> bool {
        self.tvb.geometry == BlockGeometry::NEO && self.tvb.extensions.last().is_some_and(|extension| {
            self.blocks() - Tvb::extension_blocks(extension) >= self.shrink_floor()
        })
    }
    /// Advances the shrink policy at `now` and returns the block count an idle
    /// heap should shrink to. `busy` is true while the pair has work in flight
    /// or is borrowed; a busy heap only updates its average and recent peak.
    /// Call it for every grown heap, so the recent peak can also fall.
    pub(crate) fn shrink_target(&mut self, now: u64, busy: bool) -> Result<Option<usize>> {
        if busy || self.shrink.last_busy == 0 {
            self.shrink.last_busy = now;
        }
        if self.shrink.period_start == 0 {
            self.shrink.period_start = now;
        }
        if now.saturating_sub(self.shrink.period_start) >= SHRINK_PERIOD_NS {
            self.sample_max_pages()?;
            let sample = core::mem::take(&mut self.shrink.period_max);
            let average = (u64::from(sample) + 4 * u64::from(self.shrink.average)) / 5;
            self.shrink.average = (average as u32).max(sample);
            if sample != 0 || self.shrink.last_busy >= self.shrink.period_start {
                let next = self.shrink.window_next;
                self.shrink.window[next] = sample;
                self.shrink.window_next = (next + 1) % SHRINK_WINDOW;
                self.shrink.busy_peak = self.shrink.window.iter().copied().max().unwrap_or(0);
            }
            self.shrink.period_start = now;
            let capacity = self.blocks() * cfg::TVB_PAGES_PER_BLOCK;
            if (self.shrink.average as usize).saturating_mul(4) < capacity {
                self.shrink.credit = self.shrink.credit.saturating_add(SHRINK_STEP_BLOCKS);
            } else {
                self.shrink.credit = 0;
            }
        }
        if !self.shrinkable() {
            self.shrink.credit = 0;
            return Ok(None);
        }
        if busy {
            return Ok(None);
        }
        if now.saturating_sub(self.shrink.last_busy) >= SHRINK_IDLE_NS {
            return Ok(Some(self.shrink_floor()));
        }
        let last = self.tvb.extensions.last().map_or(0, Tvb::extension_blocks);
        Ok((last != 0 && self.shrink.credit >= last).then(|| self.blocks() - last))
    }
    fn cursors(&self) -> Result<Cursors> {
        Ok(Cursors {
            total: self.graph.word(self.layout.control)?.load(Ordering::Relaxed),
            committed: self.graph.word(self.layout.control + 4)?.load(Ordering::Relaxed),
            read: self.graph.word(self.layout.control + 8)?.load(Ordering::Relaxed),
        })
    }
}

/// All allocations and inventory words prepared without publishing shared state.
/// The pair remains exclusively borrowed until commit or discard.
pub(crate) struct PreparedGrowth {
    owner: u64,
    previous: usize,
    target: usize,
    before: Cursors,
    plan: Growth,
    growth: TvbGrowth,
    added: KVec<(usize, u32)>,
    rebuilt: KVec<u32>,
    pages: u32,
    descriptor: Option<[u32; 4]>,
}
impl Manager {
    /// Validate every retained sparse block and its reserved trailing guard in
    /// one VM snapshot before constructing more aliases.
    pub(crate) fn validate_vm(&self, vm: &mmu::Vm) -> Result {
        let geometry = self.tvb.geometry;
        let minimum = if geometry == BlockGeometry::NEO { cfg::TVB_INITIAL_PAGES.len() } else { 1 };
        if self.blocks() < minimum
            || self.blocks() > geometry.max_blocks()
            || !vm.covers_sparse_blocks_with_guards(
                self.tvb.addresses(),
                geometry.block_bytes as u64,
                geometry.stride as u64,
            )
        {
            return Err(EFAULT);
        }
        Ok(())
    }

    /// Allocate growth and precompute its words while the pair is exclusively
    /// borrowed. A descriptor snapshot requests idle-host growth; None leaves
    /// the firmware-owned page list and PB state untouched.
    ///
    /// The heap grows towards `target` as far as memory and the growth arenas allow, and fails
    /// only if it would stay below `required`; a tiling pass partial-renders within the heap
    /// it has.
    pub(crate) fn prepare_growth(
        &mut self,
        dev: &AsahiDrmDevice,
        vm: &mmu::Vm,
        target: usize,
        required: usize,
        descriptor: Option<[u32; 4]>,
    ) -> Result<Option<PreparedGrowth>> {
        let previous = self.blocks();
        if target <= previous {
            return Ok(None);
        }
        self.validate_vm(vm)?;
        let Some(growth) = self.tvb.prepare_growth(dev, vm, target)? else {
            return Ok(None);
        };
        let target = previous + growth.addresses.len();
        if let Some(error) = growth.stopped {
            self.defer_growth(super::now_ns());
            if target < required {
                return Err(error);
            }
        }
        if target == previous {
            return Ok(None);
        }
        let before = self.cursors()?;
        let plan = Growth::with_capacity(before, target - previous, self.tvb.geometry.capacity)?;
        let firmware_request = descriptor.is_none();
        let pages = target
            .checked_mul(self.tvb.geometry.pages())
            .ok_or(EOVERFLOW)? as u32;
        let mut added = KVec::with_capacity(growth.addresses.len(), GFP_KERNEL)?;
        for (index, &address) in growth.addresses.iter().enumerate() {
            let first = self.tvb.geometry.compact_page(address)?;
            first
                .checked_add(self.tvb.geometry.pages() as u32 - 1)
                .ok_or(EOVERFLOW)?;
            added.push((plan.added_slot(index)?, first), GFP_KERNEL)?;
        }
        let rebuilt_count = if firmware_request {
            0
        } else {
            plan.available() * self.tvb.geometry.pages()
        };
        let mut rebuilt = KVec::with_capacity(rebuilt_count, GFP_KERNEL)?;
        if !firmware_request {
            if self.cursors()? != before {
                return Err(EAGAIN);
            }
            for ordinal in 0..plan.available() {
                let first = if ordinal < plan.retained() {
                    let slot = plan.available_slot(ordinal)?;
                    self.graph
                        .word(self.layout.blocks + slot * size_of::<fw::Block>())?
                        .load(Ordering::Relaxed)
                } else {
                    added[ordinal - plan.retained()].1
                };
                first
                    .checked_add(self.tvb.geometry.pages() as u32 - 1)
                    .ok_or(EOVERFLOW)?;
                for page in 0..self.tvb.geometry.pages() {
                    rebuilt.push(first + page as u32, GFP_KERNEL)?;
                }
            }
        }
        let descriptor =
            descriptor.map(|old| fw::reload_descriptor(old, self.page_list_client, pages));
        Ok(Some(PreparedGrowth {
            owner: self.graph.gpu_va(),
            previous,
            target,
            before,
            plan,
            growth,
            added,
            rebuilt,
            pages,
            descriptor,
        }))
    }

    /// The caller holds the device mutex after revalidating its preparation
    /// epoch. The final alias installation and all firmware writes occur under
    /// that same exclusion. The returned PB row is committed there as well.
    pub(crate) fn commit_growth(
        &mut self,
        prepared: &mut Option<PreparedGrowth>,
        install: impl FnOnce(usize, usize, &mut KVec<mmu::KernelMapping>) -> Result,
    ) -> Result<Option<[u32; 4]>> {
        let candidate = prepared.as_mut().ok_or(EINVAL)?;
        if self.graph.gpu_va() != candidate.owner || self.blocks() != candidate.previous {
            return Err(EBUSY);
        }
        let firmware_request = candidate.descriptor.is_none();
        let base = self.graph.pointer(0, self.layout.bytes)?.cast::<u32>();
        // Bounds, actual alignment and every reserved host entry are checked
        // before transferring aliases or consuming the caller-owned plan.
        self.graph.word(0)?;
        if candidate.growth.extensions.len()
                > self.tvb.extensions.capacity() - self.tvb.extensions.len()
            || candidate.growth.addresses.len()
                > self.tvb.addresses.capacity() - self.tvb.addresses.len()
        {
            return Err(EIO);
        }
        if !candidate.before.permits_capacity(self.cursors()?, firmware_request,
            self.tvb.geometry.capacity) {
            return Err(EAGAIN);
        }
        // The callback retains its input on error. The caller can therefore
        // drop every rejected mapping/backing after releasing the device lock.
        install(
            candidate.previous,
            candidate.target,
            &mut candidate.growth.mappings,
        )?;
        if !candidate.growth.mappings.is_empty() {
            return Err(EIO);
        }
        let PreparedGrowth {
            before,
            plan,
            growth,
            added,
            rebuilt,
            pages,
            descriptor,
            ..
        } = prepared.take().ok_or(EIO)?;
        let TvbGrowth {
            addresses,
            extensions,
            ..
        } = growth;

        // From here all vector capacity, indices, addresses and CPU views have
        // been checked. Retain backing before publishing its block entries.
        for address in addresses.into_iter() {
            append_reserved(&mut self.tvb.addresses, address);
        }
        let write = |offset: usize, value: u32| {
            // SAFETY: The full graph and base alignment were checked above.
            // Every offset is an aligned field or a checked array index of
            // Graph. No mutable reference aliases firmware-owned fields.
            unsafe { AtomicU32::from_ptr(base.add(offset / 4)).store(value, Ordering::Relaxed) };
        };
        for (slot, first) in added.into_iter() {
            let at = self.layout.blocks + slot * size_of::<fw::Block>();
            write(at, first);
            write(at + 4, 0);
        }
        if descriptor.is_some() {
            // An idle growth sizes the heap for the recent load, busy growth included.
            self.shrink.busy_base = 0;
            for (entry, value) in rebuilt.into_iter().enumerate() {
                write(self.layout.pages + entry * 4, value);
            }
            write(core::mem::offset_of!(fw::State, pages), pages);
            write(core::mem::offset_of!(fw::State, producer), plan.target());
            write(core::mem::offset_of!(fw::State, consumer), before.read);
            write(core::mem::offset_of!(fw::State, last_page), pages - 1);
        }
        for extension in extensions.into_iter() {
            append_reserved(&mut self.tvb.extensions, extension);
        }
        write(self.layout.control, plan.target());
        fence(Ordering::SeqCst);
        write(self.layout.control + 4, plan.target());
        fence(Ordering::SeqCst);
        Ok(descriptor)
    }
}

impl Manager {
    /// Rebuilds an idle heap with whole trailing growth extensions removed,
    /// keeping at least `target` blocks. The kept blocks are laid out as
    /// `Graph::init` lays out a fresh heap, starting at the firmware read
    /// cursor. This runs only while every block is back in the inventory, as
    /// an idle-host growth requires the complete snapshot unchanged.
    ///
    /// `truncate(blocks, kept, out)` moves the removed blocks' client aliases
    /// out of the VM cache. Returns the reloaded PB row and the released
    /// aliases and backing, which the caller frees after the device mutex.
    /// None leaves the heap, the firmware records and the VM unchanged.
    pub(crate) fn shrink(
        &mut self,
        target: usize,
        descriptor: [u32; 4],
        truncate: impl FnOnce(usize, usize, &mut KVec<mmu::KernelMapping>) -> Result,
    ) -> Result<Option<([u32; 4], TvbRelease)>> {
        let blocks = self.blocks();
        let mut kept = blocks;
        let mut dropped = 0;
        for extension in self.tvb.extensions.iter().rev() {
            let size = Tvb::extension_blocks(extension);
            if kept - size < target.max(self.tvb.primary_blocks()) {
                break;
            }
            kept -= size;
            dropped += 1;
        }
        if dropped == 0 {
            return Ok(None);
        }
        let before = self.cursors()?;
        let retained = (before.total as usize + cfg::TVB_BLOCK_SLOTS - before.read as usize)
            % cfg::TVB_BLOCK_SLOTS;
        if !before.valid(cfg::TVB_BLOCK_SLOTS) || before.total != before.committed || retained != blocks {
            return Ok(None);
        }
        // Allocation failure only postpones the shrink to a later pass.
        let (Ok(mappings), Ok(extensions)) = (
            KVec::with_capacity(blocks - kept, GFP_NOWAIT),
            KVec::with_capacity(dropped, GFP_NOWAIT),
        ) else {
            return Ok(None);
        };
        let mut release = TvbRelease {
            _mappings: mappings,
            _extensions: extensions,
        };
        for &address in &self.tvb.addresses[..kept] {
            fw::compact_page(address)?
                .checked_add(cfg::TVB_PAGES_PER_BLOCK as u32 - 1)
                .ok_or(EOVERFLOW)?;
        }
        let base = self.graph.pointer(0, fw::SIZE)?.cast::<u32>();
        self.graph.word(0)?;
        // The callback moves aliases only after checking the cached owner,
        // its block count and the spare capacity.
        truncate(blocks, kept, &mut release._mappings)?;

        // From here every index, address and CPU view has been checked.
        let write = |offset: usize, value: u32| {
            // SAFETY: The full graph and base alignment were checked above.
            // Every offset is an aligned field or a checked array index of
            // Graph. No mutable reference aliases firmware-owned fields.
            unsafe { AtomicU32::from_ptr(base.add(offset / 4)).store(value, Ordering::Relaxed) };
        };
        for (index, &address) in self.tvb.addresses[..kept].iter().enumerate() {
            // The same pure conversion succeeded for every kept block above.
            let Ok(first) = fw::compact_page(address) else {
                continue;
            };
            let slot = (before.read as usize + index) % cfg::TVB_BLOCK_SLOTS;
            let at = fw::BLOCK_TABLE + slot * size_of::<fw::Block>();
            write(at, first);
            write(at + 4, 0);
            for page in 0..cfg::TVB_PAGES_PER_BLOCK {
                let entry = index * cfg::TVB_PAGES_PER_BLOCK + page;
                write(fw::PAGE_LIST + entry * 4, first + page as u32);
            }
        }
        let total = ((before.read as usize + kept) % cfg::TVB_BLOCK_SLOTS) as u32;
        let pages = (kept * cfg::TVB_PAGES_PER_BLOCK) as u32;
        write(core::mem::offset_of!(fw::State, pages), pages);
        write(core::mem::offset_of!(fw::State, producer), total);
        write(core::mem::offset_of!(fw::State, consumer), before.read);
        write(core::mem::offset_of!(fw::State, last_page), pages - 1);
        write(fw::CONTROL, total);
        fence(Ordering::SeqCst);
        write(fw::CONTROL + 4, total);
        fence(Ordering::SeqCst);

        self.tvb.addresses.truncate(kept);
        for _ in 0..dropped {
            if let Some(extension) = self.tvb.extensions.pop() {
                append_reserved(&mut release._extensions, extension);
            }
        }
        self.shrink.credit = self.shrink.credit.saturating_sub(blocks - kept);
        if kept <= self.shrink.busy_base {
            self.shrink.busy_base = 0;
        }
        super::trace::heap(super::trace::HEAP_SHRINK, true, blocks, kept);
        Ok(Some((
            fw::reload_descriptor(descriptor, self.page_list_client, pages),
            release,
        )))
    }
}

/// Caller reserves all needed entries before any firmware-visible mutation.
fn append_reserved<T>(values: &mut KVec<T>, value: T) {
    let length = values.len();
    values.spare_capacity_mut()[0].write(value);
    // SAFETY: All callers preflighted this spare entry and initialized it once.
    unsafe { values.set_len(length + 1) };
}

impl BufferIds {
    pub(crate) fn write_capacity(&self, f: &mut kernel::fmt::Formatter<'_>) -> kernel::fmt::Result {
        writeln!(f, "parameter_buffers used={} total={} owned={} referenced={}",
                 self.entries.iter().filter(|entry| !entry.free()).count(), BUFFER_IDS,
                 self.entries.iter().filter(|entry| entry.owner).count(),
                 self.entries.iter().filter(|entry| entry.references != 0).count())
    }
}
impl MetricsIds {
    pub(crate) fn used(&self) -> u32 {
        let reserved = if self.scene_stride == size_of::<u32>() { 128 - fw::METRICS_SLOTS as u32 }
            else { 0 };
        self.used.iter().map(|bits| bits.load(Ordering::Acquire).count_ones()).sum::<u32>()
            - reserved
    }
}

#[kunit_tests(asahi_g17_buffer_capacity)]
mod capacity_tests {
    use super::*;

    #[test]
    fn failed_build_and_fault_retirement_return_parameter_buffers() {
        let mut ids = KBox::init(BufferIds::new(), GFP_KERNEL).unwrap();
        for _ in 0..8 {
            let mut clients = KVec::with_capacity(BUFFER_IDS, GFP_KERNEL).unwrap();
            for _ in 0..BUFFER_IDS {
                clients.push(ids.allocate_render().unwrap().0, GFP_KERNEL).unwrap();
            }
            assert_eq!(ids.allocate_render(), Err(ENOSPC));
            for (index, id) in clients.into_iter().enumerate() {
                if index % 2 == 0 {
                    // Failed constructor never installed the graph owner.
                    ids.release(id).unwrap();
                } else {
                    ids.reserve_owner(id).unwrap();
                    ids.release(id).unwrap();
                    ids.acquire_owner(id).unwrap();
                    // Close cannot return a still-owned failed command.
                    ids.unreserve_owner(id).unwrap();
                    assert!(!ids.entries[id as usize].free());
                    ids.release(id).unwrap();
                }
            }
            assert!(ids.entries.iter().all(|entry| entry.free()));
            assert_eq!(ids.returned_count, BUFFER_IDS);
        }
    }
}

#[kunit_tests(asahi_g17_tvb_share)]
mod share_tests {
    use super::*;

    /// Primary blocks of a heap for a 3456x2234 target.
    const PRIMARY: usize = 64;

    fn arena_slots() -> usize {
        cfg::tvb_growth_ranges()
            .iter()
            .map(|range| ((range.end - range.start) / cfg::TVB_BLOCK_STRIDE) as usize)
            .sum()
    }

    /// The sizes heaps of one VM settle at, each growing in turn towards its `(target,
    /// required)` and capped at its share, as `Manager::host_target` does. A growth with no
    /// room for all of it keeps the whole extensions that fit, as `Tvb::prepare_growth` does.
    fn settle<const N: usize>(wants: [(usize, usize); N]) -> [usize; N] {
        let slots = arena_slots();
        let mut blocks = [PRIMARY; N];
        loop {
            let mut changed = false;
            for (heap, &(target, required)) in wants.iter().enumerate() {
                let grown = blocks.iter().map(|blocks| blocks - PRIMARY).sum::<usize>();
                let free = slots - grown;
                let target = growth_target(target, required, PRIMARY, free, grown, N);
                let added = target.saturating_sub(blocks[heap]);
                let added =
                    if added <= free { added } else { free / EXTENSION_BLOCKS * EXTENSION_BLOCKS };
                blocks[heap] += added;
                changed |= added != 0;
            }
            if !changed {
                return blocks;
            }
        }
    }

    #[test]
    fn one_heap_reaches_the_normal_maximum() {
        assert_eq!(settle([(cfg::TVB_MAX_BLOCKS, PRIMARY)]), [cfg::TVB_MAX_BLOCKS]);
    }

    #[test]
    fn two_heavy_heaps_both_reach_the_normal_maximum() {
        let heavy = (cfg::TVB_MAX_BLOCKS, PRIMARY);
        assert_eq!(settle([heavy; 2]), [cfg::TVB_MAX_BLOCKS; 2]);
    }

    #[test]
    fn three_heavy_heaps_split_the_arenas() {
        let heavy = (cfg::TVB_MAX_BLOCKS, PRIMARY);
        let share = PRIMARY + arena_slots() / 3;
        assert!(share < cfg::TVB_MAX_BLOCKS);
        assert_eq!(settle([heavy; 3]), [share; 3]);
    }

    #[test]
    fn required_blocks_beyond_the_share_are_not_capped() {
        let share = PRIMARY + arena_slots() / 3;
        let required = share + 700;
        let [first, second, third] = settle([
            (cfg::TVB_MAX_BLOCKS, required),
            (cfg::TVB_MAX_BLOCKS, PRIMARY),
            (cfg::TVB_MAX_BLOCKS, PRIMARY),
        ]);
        assert_eq!(first, required);
        assert_eq!(second, share);
        assert!(third <= share);
    }

    #[test]
    fn a_heap_growing_or_shrinking_leaves_the_share_unchanged() {
        let share = |free, grown, heaps| growth_target(usize::MAX, 0, PRIMARY, free, grown, heaps);
        assert_eq!(share(4000, 2000, 3), PRIMARY + 2000);
        assert_eq!(share(3000, 3000, 3), PRIMARY + 2000);
        assert_eq!(share(6000, 0, 3), PRIMARY + 2000);
        assert_eq!(share(6000, 0, 0), share(6000, 0, 1));
    }
}
