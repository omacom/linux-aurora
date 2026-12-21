// SPDX-License-Identifier: GPL-2.0-only OR MIT
#![allow(clippy::unusual_byte_groupings)]

//! Compute work queue.
//!
//! A compute queue consists of one underlying WorkQueue.
//! This module is in charge of creating all of the firmware structures required to submit compute
//! work to the GPU, based on the userspace command buffer.

use super::common;
use super::preempt_pool::{
    self,
    Outcome,
    Recycler,
    Scrub, //
};
use crate::alloc::{
    self as gpu_alloc,
    Allocator, //
};
use crate::debug::*;
use crate::fw::types::*;
use crate::gpu::GpuManager;
use crate::{
    file,
    fw,
    gpu,
    microseq, //
};
use crate::{
    inner_ptr,
    inner_weak_ptr, //
};
use core::ops::Deref;
use core::sync::atomic::{
    AtomicBool,
    Ordering, //
};
use kernel::dma_fence::RawDmaFence;
use kernel::drm::sched::Job;
use kernel::prelude::*;
use kernel::sync::{
    Arc,
    Mutex,
    UniqueArc, //
};
use kernel::uapi;
use kernel::{
    new_mutex,
    xarray, //
};

const DEBUG_CLASS: DebugFlags = DebugFlags::Compute;

/// A compute preemption buffer, shared between the command that uses it and that command's
/// completion callback.
pub(crate) struct PreemptShared {
    buf: GpuArray<u8>,
    /// Set by the completion callback when the command completed without error.
    completed: AtomicBool,
}

impl Scrub for Pin<UniqueArc<PreemptShared>> {
    fn scrub(&mut self) {
        let this = &mut **self;
        this.buf.as_mut_slice().fill(0);
        *this.completed.get_mut() = false;
    }
}

/// The retired compute preemption buffers a queue keeps for reuse.
#[pin_data]
pub(crate) struct PreemptPool {
    #[pin]
    free: Mutex<Recycler<Pin<UniqueArc<PreemptShared>>, { preempt_pool::DEPTH }>>,
}

impl PreemptPool {
    pub(crate) fn new() -> Result<Arc<Self>> {
        Arc::pin_init(
            pin_init!(Self {
                free <- new_mutex!(Recycler::new(), "PreemptPool::free"),
            }),
            GFP_KERNEL,
        )
    }

    /// Returns an all-zero buffer of `size` bytes from `ualloc`, reusing a retired one when
    /// possible, and the handle the command's completion callback reports success through.
    pub(crate) fn get(
        self: &Arc<Self>,
        ualloc: &Mutex<gpu_alloc::DefaultAllocator>,
        size: usize,
        tag: &[u8; 4],
    ) -> Result<(PreemptBuf, PreemptDone)> {
        let reused = self.free.lock().take();
        let shared: Arc<PreemptShared> = match reused.filter(|b| b.buf.len() == size) {
            Some(buf) => buf.into(),
            None => Arc::new(
                PreemptShared {
                    buf: ualloc.lock().array_empty_tagged(size, tag)?,
                    completed: AtomicBool::new(false),
                },
                GFP_KERNEL,
            )?,
        };
        let done = PreemptDone(shared.clone());
        Ok((
            PreemptBuf {
                shared: Some(shared),
                pool: self.clone(),
            },
            done,
        ))
    }

    /// Frees the kept buffers and stops reuse, for queue teardown. Buffers of commands still in
    /// flight are freed when they retire.
    pub(crate) fn close(&self) {
        let kept = self.free.lock().close();
        drop(kept);
    }
}

/// The preemption buffer of a compute command, kept in its firmware object until the command
/// is dropped.
///
/// That happens once the command retired: after its completion callback ran (and completed the
/// command on the job fence), from the workqueue that frees retired commands, and not before a
/// later command of the queue completed or the queue went idle (see `WorkQueue::signal()`). Only
/// then does the buffer go back to the pool, zeroed in that worker, and only if the command
/// completed without error.
pub(crate) struct PreemptBuf {
    /// Always `Some` until dropped.
    shared: Option<Arc<PreemptShared>>,
    pool: Arc<PreemptPool>,
}

impl Deref for PreemptBuf {
    type Target = GpuArray<u8>;

    fn deref(&self) -> &GpuArray<u8> {
        &self.shared.as_ref().expect("PreemptBuf without buffer").buf
    }
}

impl core::fmt::Debug for PreemptBuf {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        (**self).fmt(f)
    }
}

impl Drop for PreemptBuf {
    fn drop(&mut self) {
        let Some(shared) = self.shared.take() else {
            return;
        };
        // The completion callback holds the other reference until it has run. A command dropped
        // before that never completed (it was aborted before reaching the firmware), so its
        // buffer is freed when the callback is.
        let Some(buf) = Arc::into_unique_or_drop(shared) else {
            return;
        };
        let outcome = if buf.completed.load(Ordering::Acquire) {
            Outcome::Completed
        } else {
            Outcome::Failed
        };
        preempt_pool::give_back(|| self.pool.free.lock(), buf, outcome);
    }
}

/// Reports to a [`PreemptBuf`] that its command completed without error.
pub(crate) struct PreemptDone(Arc<PreemptShared>);

impl PreemptDone {
    pub(crate) fn completed(self) {
        self.0.completed.store(true, Ordering::Release);
    }
}

/// Computes the firmware `sampler_max` field (`sampler_count + 1`) for a legacy compute command,
/// rejecting `u32::MAX` which would overflow `u32`.
fn compute_sampler_max(sampler_count: u32) -> Result<u32> {
    sampler_count.checked_add(1).ok_or(EINVAL)
}

/// Validates a legacy compute command buffer and returns its firmware `sampler_max`.
fn validate_compute_cmd(cmdbuf: &uapi::drm_asahi_cmd_compute) -> Result<u32> {
    if cmdbuf.flags != 0 {
        return Err(EINVAL);
    }

    compute_sampler_max(cmdbuf.sampler_count)
}

#[versions(AGX)]
impl super::QueueInner::ver {
    /// Submit work to a compute queue.
    #[expect(
        clippy::too_many_arguments,
        reason = "Submission inputs are retained separately by the existing queue interface."
    )]
    pub(super) fn submit_compute(
        &self,
        gpu: &gpu::GpuManager::ver,
        job: &mut Job<super::QueueJob::ver>,
        cmdbuf: &uapi::drm_asahi_cmd_compute,
        attachments: &microseq::Attachments,
        objects: Pin<&xarray::XArray<KBox<file::Object>>>,
        id: u64,
        flush_stamps: bool,
    ) -> Result {
        mod_dev_dbg!(self.dev, "[Submission {}] Compute!\n", id);

        let sampler_max = validate_compute_cmd(cmdbuf)?;

        let mut alloc = gpu.alloc();
        let kalloc = &mut *alloc;

        let user_timestamps = common::get_timestamp_pair(objects, cmdbuf.ts.start, cmdbuf.ts.end)?;

        // This sequence number increases per new client/VM? assigned to some slot,
        // but it's unclear *which* slot...
        let slot_client_seq: u8 = (self.id & 0xff) as u8;

        let vm_bind = job.vm_bind.as_ref().clone();

        mod_dev_dbg!(
            self.dev,
            "[Submission {}] VM slot = {}\n",
            id,
            vm_bind.slot()
        );

        let notifier = self.notifier.clone();

        let fence = job.fence.clone();
        let comp_job = job.get_comp()?;
        let ev_comp = comp_job.event_info();

        let preempt2_off = gpu.get_cfg().compute_preempt1_size;
        let preempt3_off = preempt2_off + 8;
        let preempt4_off = preempt3_off + 8;
        let preempt5_off = preempt4_off + 8;
        let preempt_size = preempt5_off + 8;

        let (preempt_buf, preempt_done) =
            self.preempt_pool
                .get(&self.ualloc, preempt_size, b"CPMT")?;

        mod_dev_dbg!(
            self.dev,
            "[Submission {}] Event #{} {:#x?} -> {:#x?}\n",
            id,
            ev_comp.slot,
            ev_comp.value,
            ev_comp.value.next(),
        );

        let timestamps = Arc::new(
            kalloc.shared.new_default::<fw::job::JobTimestamps>()?,
            GFP_KERNEL,
        )?;

        let usage_timestamps = timestamps.clone();
        let usage = self.usage.clone();
        let timestamp_hz = gpu.get_cfg().base_clock_hz;

        let uuid = 0;
        mod_dev_dbg!(self.dev, "[Submission {}] UUID = {:#x?}\n", id, uuid);

        // TODO: check
        #[ver(V >= V13_0B4)]
        let count = self.counter.fetch_add(1, Ordering::Relaxed);

        let comp = GpuObject::new_init_prealloc(
            kalloc.gpu_ro.alloc_object()?,
            |ptr: GpuWeakPointer<fw::compute::RunCompute::ver>| {
                let notifier = notifier.clone();
                let vm_bind = vm_bind.clone();
                try_init!(fw::compute::RunCompute::ver {
                    preempt_buf: preempt_buf,
                    micro_seq: {
                        let mut builder = microseq::Builder::with_capacity(512)?;

                        let stats = gpu.initdata.runtime_pointers.stats.comp.weak_pointer();

                        let start_comp = builder.add(microseq::StartCompute::ver {
                            header: microseq::op::StartCompute::HEADER,
                            unk_pointer: inner_weak_ptr!(ptr, unk_pointee),
                            #[ver(G < G14X)]
                            job_params1: Some(inner_weak_ptr!(ptr, job_params1)),
                            #[ver(G >= G14X)]
                            job_params1: None,
                            #[ver(G >= G14X)]
                            registers: inner_weak_ptr!(ptr, registers),
                            stats,
                            work_queue: ev_comp.info_ptr,
                            vm_slot: vm_bind.slot(),
                            unk_28: 0x1,
                            event_generation: self.id as u32,
                            event_seq: U64(ev_comp.event_seq),
                            unk_38: 0x0,
                            job_params2: inner_weak_ptr!(ptr, job_params2),
                            unk_44: 0x0,
                            uuid,
                            attachments: *attachments,
                            padding: Default::default(),
                            #[ver(V >= V13_0B4)]
                            unk_flag: inner_weak_ptr!(ptr, unk_flag),
                            #[ver(V >= V13_0B4)]
                            counter: U64(count),
                            #[ver(V >= V13_0B4)]
                            notifier_buf: inner_weak_ptr!(notifier.weak_pointer(), state.unk_buf),
                        })?;

                        builder.add(microseq::Timestamp::ver {
                            header: microseq::op::Timestamp::new(true),
                            command_time: inner_weak_ptr!(ptr, command_time),
                            ts_pointers: inner_weak_ptr!(ptr, timestamp_pointers),
                            update_ts: inner_weak_ptr!(ptr, timestamp_pointers.start_addr),
                            work_queue: ev_comp.info_ptr,
                            user_ts_pointers: inner_weak_ptr!(ptr, user_timestamp_pointers),
                            #[ver(V >= V13_0B4)]
                            unk_ts: inner_weak_ptr!(ptr, context_store_req),
                            uuid,
                            unk_30_padding: 0,
                        })?;

                        #[ver(G < G14X)]
                        builder.add(microseq::WaitForIdle {
                            header: microseq::op::WaitForIdle::new(microseq::Pipe::Compute),
                        })?;
                        #[ver(G >= G14X)]
                        builder.add(microseq::WaitForIdle2 {
                            header: microseq::op::WaitForIdle2::HEADER,
                        })?;

                        builder.add(microseq::Timestamp::ver {
                            header: microseq::op::Timestamp::new(false),
                            command_time: inner_weak_ptr!(ptr, command_time),
                            ts_pointers: inner_weak_ptr!(ptr, timestamp_pointers),
                            update_ts: inner_weak_ptr!(ptr, timestamp_pointers.end_addr),
                            work_queue: ev_comp.info_ptr,
                            user_ts_pointers: inner_weak_ptr!(ptr, user_timestamp_pointers),
                            #[ver(V >= V13_0B4)]
                            unk_ts: inner_weak_ptr!(ptr, context_store_req),
                            uuid,
                            unk_30_padding: 0,
                        })?;

                        let off = builder.offset_to(start_comp);
                        builder.add(microseq::FinalizeCompute::ver {
                            header: microseq::op::FinalizeCompute::HEADER,
                            stats,
                            work_queue: ev_comp.info_ptr,
                            vm_slot: vm_bind.slot(),
                            #[ver(V < V13_0B4)]
                            unk_18: 0,
                            job_params2: inner_weak_ptr!(ptr, job_params2),
                            unk_24: 0,
                            uuid,
                            fw_stamp: ev_comp.fw_stamp_pointer,
                            stamp_value: ev_comp.value.next(),
                            unk_38: 0,
                            unk_3c: 0,
                            unk_40: 0,
                            unk_44: 0,
                            unk_48: 0,
                            unk_4c: 0,
                            unk_50: 0,
                            unk_54: 0,
                            unk_58: 0,
                            #[ver(G == G14 && V < V13_0B4)]
                            unk_5c_g14: U64(0),
                            restart_branch_offset: off,
                            has_attachments: u32::from(attachments.count > 0),
                            #[ver(V >= V13_0B4)]
                            unk_64: Default::default(),
                            #[ver(V >= V13_0B4)]
                            unk_flag: inner_weak_ptr!(ptr, unk_flag),
                            #[ver(V >= V13_0B4)]
                            unk_79: Default::default(),
                        })?;

                        builder.add(microseq::RetireStamp {
                            header: microseq::op::RetireStamp::HEADER,
                        })?;
                        builder.build(&mut kalloc.private)?
                    },
                    notifier,
                    vm_bind,
                    timestamps,
                    user_timestamps,
                })
            },
            |inner, _ptr| {
                let vm_slot = vm_bind.slot();
                try_init!(fw::compute::raw::RunCompute::ver {
                    tag: fw::workqueue::CommandType::RunCompute,
                    #[ver(V >= V13_0B4)]
                    counter: U64(count),
                    unk_4: 0,
                    vm_slot,
                    notifier: inner.notifier.gpu_pointer(),
                    unk_pointee: Default::default(),
                    #[ver(G < G14X)]
                    __pad0: Default::default(),
                    #[ver(G < G14X)]
                    job_params1 <- try_init!(fw::compute::raw::JobParameters1 {
                        preempt_buf1: inner.preempt_buf.gpu_pointer(),
                        cdm_ctrl_stream_base: U64(cmdbuf.cdm_ctrl_stream_base),
                        // buf2-5 Only if internal program is used
                        preempt_buf2: inner.preempt_buf.gpu_offset_pointer(preempt2_off),
                        preempt_buf3: inner.preempt_buf.gpu_offset_pointer(preempt3_off),
                        preempt_buf4: inner.preempt_buf.gpu_offset_pointer(preempt4_off),
                        preempt_buf5: inner.preempt_buf.gpu_offset_pointer(preempt5_off),
                        usc_exec_base_cp: U64(self.usc_exec_base),
                        unk_38: U64(0x8c60),
                        helper_program: cmdbuf.helper.binary, // Internal program addr | 1
                        unk_44: 0,
                        helper_arg: U64(cmdbuf.helper.data), // Only if internal program used
                        helper_cfg: cmdbuf.helper.cfg, // 0x40 if internal program used
                        unk_54: 0,
                        unk_58: 1,
                        unk_5c: 0,
                        iogpu_unk_40: 0, // 0x1c if internal program used
                        __pad: Default::default(),
                    }),
                    #[ver(G >= G14X)]
                    registers: fw::job::raw::RegisterArray::new(
                        inner_weak_ptr!(_ptr, registers.registers),
                        |r| {
                            r.add(0x1a510, inner.preempt_buf.gpu_pointer().into());
                            r.add(0x1a420, cmdbuf.cdm_ctrl_stream_base);
                            // buf2-5 Only if internal program is used
                            r.add(0x1a4d0, inner.preempt_buf.gpu_offset_pointer(preempt2_off).into());
                            r.add(0x1a4d8, inner.preempt_buf.gpu_offset_pointer(preempt3_off).into());
                            r.add(0x1a4e0, inner.preempt_buf.gpu_offset_pointer(preempt4_off).into());
                            r.add(0x1a4e8, inner.preempt_buf.gpu_offset_pointer(preempt5_off).into());
                            r.add(0x10071, self.usc_exec_base); // USC_EXEC_BASE_CP
                            r.add(0x11841, cmdbuf.helper.binary.into());
                            r.add(0x11849, cmdbuf.helper.data);
                            r.add(0x11f81, cmdbuf.helper.cfg.into());
                            r.add(0x1a440, 0x24201);
                            r.add(0x12091, 0 /* iogpu_unk_40 */);
                            /*
                            r.add(0x10201, 0x100); // Some kind of counter?? Does this matter?
                            r.add(0x10428, 0x100); // Some kind of counter?? Does this matter?
                            */
                        }
                    ),
                    __pad1: Default::default(),
                    microsequence: inner.micro_seq.gpu_pointer(),
                    microsequence_size: inner.micro_seq.len() as u32,
                    job_params2 <- try_init!(fw::compute::raw::JobParameters2::ver {
                        #[ver(V >= V13_0B4)]
                        unk_0_0: 0,
                        unk_0: Default::default(),
                        preempt_buf1: inner.preempt_buf.gpu_pointer(),
                        cdm_ctrl_stream_end: U64(cmdbuf.cdm_ctrl_stream_end),
                        unk_34: Default::default(),
                        #[ver(G < G14X)]
                        unk_g14x: 0,
                        #[ver(G >= G14X)]
                        unk_g14x: 0x24201,
                        unk_58: 0,
                        #[ver(V < V13_0B4)]
                        unk_5c: 0,
                    }),
                    encoder_params <- try_init!(fw::job::raw::EncoderParams {
                        unk_8: 0x0,     // fixed
                        sync_grow: 0x0, // check!
                        unk_10: 0x0,    // fixed
                        encoder_id: 0,
                        unk_18: 0x0, // fixed
                        unk_mask: 0xffffffff,
                        sampler_array: U64(cmdbuf.sampler_heap),
                        sampler_count: cmdbuf.sampler_count,
                        sampler_max,
                    }),
                    meta <- try_init!(fw::job::raw::JobMeta {
                        unk_0: 0,
                        unk_2: 0,
                        no_preemption: 0,
                        stamp: ev_comp.stamp_pointer,
                        fw_stamp: ev_comp.fw_stamp_pointer,
                        stamp_value: ev_comp.value.next(),
                        stamp_slot: ev_comp.slot,
                        evctl_index: 0, // fixed
                        flush_stamps: u32::from(flush_stamps),
                        uuid,
                        event_seq: ev_comp.event_seq as u32,
                    }),
                    command_time: U64(0),
                    timestamp_pointers <- try_init!(fw::job::raw::TimestampPointers {
                        start_addr: Some(inner_ptr!(inner.timestamps.gpu_pointer(), start)),
                        end_addr: Some(inner_ptr!(inner.timestamps.gpu_pointer(), end)),
                    }),
                    user_timestamp_pointers: inner.user_timestamps.pointers()?,
                    client_sequence: slot_client_seq,
                    pad_2d1: Default::default(),
                    unk_2d4: 0,
                    unk_2d8: 0,
                    #[ver(V >= V13_0B4)]
                    context_store_req: U64(0),
                    #[ver(V >= V13_0B4)]
                    context_store_compl: U64(0),
                    #[ver(V >= V13_0B4)]
                    unk_2e9: Default::default(),
                    #[ver(V >= V13_0B4)]
                    unk_flag: U32(0),
                    #[ver(V >= V13_0B4)]
                    unk_pad: Default::default(),
                })
            },
        )?;

        core::mem::drop(alloc);

        fence.add_command();
        comp_job.add_cb(comp, vm_bind.slot(), move |error| {
            if let Some(err) = error {
                fence.set_error(err.into())
            } else {
                preempt_done.completed();
                usage_timestamps.with(|raw, _| {
                    usage.add(
                        crate::usage::Engine::Compute,
                        raw.start.load(Ordering::Relaxed),
                        raw.end.load(Ordering::Relaxed),
                        timestamp_hz,
                    );
                });
            }

            fence.command_complete();
        })?;

        comp_job.next_seq();

        Ok(())
    }
}

#[kunit_tests(asahi_compute_params)]
mod tests {
    use super::{
        compute_sampler_max,
        validate_compute_cmd, //
    };
    use kernel::prelude::*;
    use kernel::uapi;

    fn compute(flags: u32, sampler_count: u32) -> uapi::drm_asahi_cmd_compute {
        uapi::drm_asahi_cmd_compute {
            flags,
            sampler_count,
            ..Default::default()
        }
    }

    #[test]
    fn sampler_count_max_is_einval() {
        assert_eq!(compute_sampler_max(u32::MAX).err(), Some(EINVAL));
        assert_eq!(
            validate_compute_cmd(&compute(0, u32::MAX)).err(),
            Some(EINVAL)
        );
    }

    #[test]
    fn valid_sampler_counts_increment_by_one() {
        for count in [0, 1, 16, u32::MAX - 1] {
            assert_eq!(compute_sampler_max(count).ok(), Some(count + 1));
            assert_eq!(
                validate_compute_cmd(&compute(0, count)).ok(),
                Some(count + 1)
            );
        }
    }

    #[test]
    fn nonzero_flags_are_einval() {
        for flags in [1, 1 << 16, u32::MAX] {
            assert_eq!(
                validate_compute_cmd(&compute(flags, 0)).err(),
                Some(EINVAL)
            );
        }
    }
}
