// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Prepared userspace mapping transactions. Host callback resources are reserved for the
//! complete ioctl before its first visible mapping changes; leaf commits retain their
//! individual interruptible GPUVM reservation acquisition and quarantine admission check.

use super::*;

pub(crate) struct PreparedUserMap {
    gem: ARef<gem::Object>,
    vm_bo: ARef<gpuvm::GpuVmBo<VmInner>>,
    resources: VmOpResources,
    prot: Prot,
    addr: u64,
    size: u64,
    offset: u64,
    single_page: bool,
    sparse_tile: bool,
    _residency: Option<residency::Lease>,
    _sg_lease: kernel::drm::gem::shmem::SGLease<gem::AsahiObject>,
}

pub(crate) struct PreparedUserUnmap {
    _residency: Option<residency::Lease>,
    pub(super) iova: u64,
    pub(super) size: u64,
    pub(super) resources: VmOpResources,
}

// SAFETY: This owns a thread-safe residency lease, a numeric range and unused,
// unlinked split-node allocations; step_remap moves each node out of ctx before
// linking it, so a retained ctx never owns a linked GPUVA.
unsafe impl Send for PreparedUserUnmap {}

pub(super) enum PreparedUserBindOp {
    Map(PreparedUserMap),
    Unmap(PreparedUserUnmap),
}

/// The prepared operations of one VM_BIND ioctl. They retain object references whose release
/// GPUVM defers. The client's VM handle can close while they are prepared, and its teardown runs
/// its last deferred cleanup without waiting for them, so dropping the batch releases them and
/// then reclaims them itself, on every path.
pub(crate) struct PreparedUserBindBatch<'a> {
    vm: &'a Vm,
    pub(super) ops: KVVec<PreparedUserBindOp>,
}

impl<'a> PreparedUserBindBatch<'a> {
    pub(crate) fn new(vm: &'a Vm, capacity: usize) -> Result<Self> {
        Ok(Self {
            vm,
            ops: KVVec::with_capacity(capacity, GFP_KERNEL)?,
        })
    }
    pub(crate) fn push_map(&mut self, map: PreparedUserMap) -> Result {
        Ok(self.ops.push(PreparedUserBindOp::Map(map), GFP_KERNEL)?)
    }
    pub(crate) fn push_unmap(&mut self, unmap: PreparedUserUnmap) -> Result {
        Ok(self
            .ops
            .push(PreparedUserBindOp::Unmap(unmap), GFP_KERNEL)?)
    }
}

impl Drop for PreparedUserBindBatch<'_> {
    fn drop(&mut self) {
        self.ops.clear();
        self.vm.bo_deferred_cleanup();
    }
}

impl Vm {
    /// Prepares host state before taking the GPUVM exec lock or changing any leaf.
    /// With `sparse_tile` (DRM_ASAHI_BIND_SPARSE_TILE) the range is filled from a kernel
    /// sparse tile and `gem` only anchors it; it requires `single_page`.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn prepare_bind_object(
        &self,
        gem: &gem::Object,
        addr: u64,
        size: u64,
        offset: u64,
        prot: Prot,
        single_page: bool,
        sparse_tile: bool,
    ) -> Result<PreparedUserMap> {
        if sparse_tile && !single_page {
            return Err(EINVAL);
        }
        gem::validate_vm_binding(gem, self)?;
        let residency = self.enter_residency_metadata()?;
        let resources = VmOpResources::with_gpuvas(self.memory_client())?;
        // SAFETY: As in `Vm::bind_object()`, the device is bound while its file can issue binds.
        let dev = unsafe { self.dev.as_bound() };
        // Populate the scatter-gather table before any GPUVM lock is taken.
        let sg_lease = crate::gem::held_user_sg_table(gem, dev, prot)?.into_lease();
        let vm_bo = self
            .gpuvm
            .obtain(gem, pin_init!(VmBoData {
                newest_bind: AtomicU64::new(0),
                segments <- new_mutex!(None),
            }))?;
        prepare_sgt_segments(dev, gem, &vm_bo, &sg_lease)?;
        if (addr | size | offset) & UAT_PGMSK as u64 != 0 {
            return Err(EINVAL);
        }
        Ok(PreparedUserMap {
            _residency: residency,
            _sg_lease: sg_lease,
            gem: gem.into(),
            vm_bo,
            resources,
            prot,
            addr,
            size,
            offset,
            single_page,
            sparse_tile,
        })
    }

    pub(crate) fn prepare_user_unmap(&self, iova: u64, size: u64) -> Result<PreparedUserUnmap> {
        if (iova | size) & UAT_PGMSK as u64 != 0 || !self.gpuvm.range_valid(iova, size) {
            return Err(EINVAL);
        }
        let residency = self.enter_residency_metadata()?;
        Ok(PreparedUserUnmap {
            _residency: residency,
            iova,
            size,
            resources: VmOpResources::for_unmap()?,
        })
    }

    /// Commits in ioctl order under a single exec lock, deferring TLB invalidations
    /// across the batch only when it consists entirely of unmaps. Quarantine may defer
    /// an all-unmap batch, but can never allow a map to replace a mapping still owned
    /// by failed work.
    pub(crate) fn commit_prepared_user_bind_batch(
        &self,
        batch: &mut PreparedUserBindBatch<'_>,
    ) -> Result {
        if self.defer_bind_batch(batch, 0)? {
            return Ok(());
        }
        // SAFETY: See `lock_vm()`. The object itself is not locked: map steps may
        // still populate pages. Holding the lock across the batch avoids N-1
        // redundant lock round-trips.
        let mut inner = unsafe { self.gpuvm.exec_lock_vm(None, true)? };
        let commit = match self.mapping_commit() {
            Ok(commit) => commit,
            Err(error) if error == EIO => {
                drop(inner);
                return if self.defer_bind_batch(batch, 0)? {
                    Ok(())
                } else {
                    Err(EIO)
                };
            }
            Err(error) => return Err(error),
        };

        // Hold an outer mapping guard across the batch so `epoch.visible` stays
        // `u64::MAX` (`writers >= 1`) until `flush_deferred_tlbi()` completes,
        // without changing epoch-bump semantics for pure map additions.
        let batch_mutation = inner.unique_gpuvm.data().mapping_addition();
        // A MAP can replace a whole VA or punch a hole in it. Complete the
        // invalidation of the old leaves before its map callback installs new ones.
        if batch
            .ops
            .iter()
            .all(|op| matches!(op, PreparedUserBindOp::Unmap(_)))
        {
            inner.unique_gpuvm.data().deferred_tlbi = Some(KVec::new());
        }

        let batch_result = (|| {
            // Allocate the sparse tiles and page tables of every map before the first
            // operation commits: failure here preserves user mappings, though empty tables
            // and tiles may remain. Later callbacks can still fail after earlier mappings
            // changed, including ENOMEM when a replacement splits a charged GPUVA.
            for op in batch.ops.iter() {
                if let PreparedUserBindOp::Map(map) = op {
                    let vm = inner.unique_gpuvm.data();
                    if map.sparse_tile {
                        vm.sparse_tile(map.prot)?;
                    }
                    vm.page_table.alloc_pages(map.addr..map.addr + map.size)?;
                }
            }
            for op in batch.ops.iter_mut() {
                match op {
                    PreparedUserBindOp::Map(map) => {
                        let (flags, repeat) = if map.sparse_tile {
                            (
                                GpuVaFlags::from(GpuVaFlag::REPEAT) | GpuVaFlags::from(super::GPUVA_SPARSE_TILE),
                                UAT_PGSZ as u32,
                            )
                        } else if map.single_page {
                            (GpuVaFlag::REPEAT.into(), UAT_PGSZ as u32)
                        } else if map.prot.is_gpu_cached() {
                            (GpuVaFlags::from(super::GPUVA_CACHED), 0)
                        } else {
                            (GpuVaFlags::empty(), 0)
                        };
                        // SAFETY: As in `Vm::bind_object()`.
                        let dev = unsafe { self.dev.as_bound() };
                        let mut ctx = StepContext::new(Some(dev), map.prot, &mut map.resources)?;
                        let result = inner.unique_gpuvm.sm_map(OpMapRequest {
                            addr: map.addr,
                            range: map.size,
                            gem_offset: map.offset,
                            gem_range: repeat,
                            vm_bo: &map.vm_bo,
                            context: &mut ctx,
                            flags,
                        });
                        if result.is_ok() {
                            self.track_shared_binding(
                                &map.gem,
                                map.addr,
                                map.size,
                                map.offset,
                                map.single_page,
                                ctx.bind_sequence,
                            );
                        }
                        result
                    }
                    PreparedUserBindOp::Unmap(unmap) => {
                        let mut ctx =
                            StepContext::new(None, Prot::default(), &mut unmap.resources)?;
                        let result =
                            inner
                                .unique_gpuvm
                                .sm_unmap(unmap.iova, unmap.size, &mut ctx);
                        if result.is_ok() {
                            self.untrack_shared_range(unmap.iova, unmap.size);
                        }
                        result
                    }
                }?;
            }
            Ok(())
        })();

        inner.unique_gpuvm.data().flush_deferred_tlbi();
        drop(batch_mutation);
        drop(inner);
        drop(commit);
        batch_result
    }
}
