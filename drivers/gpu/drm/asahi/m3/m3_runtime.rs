// SPDX-License-Identifier: GPL-2.0-only OR MIT
use core::{mem::ManuallyDrop, sync::atomic::Ordering};
use kernel::{device::Core, platform, prelude::*, soc::apple::rtkit, sync::Arc,
    time::{Instant, Monotonic, Delta, delay::fsleep}};
use crate::{driver, mmu, m3::m3_device::Device, m3::m3_config::Config, m3::m3_rtkit};

#[path = "m3_batch_policy.rs"]
pub(crate) mod policy;
const _: () = assert!(policy::SLOTS == crate::m3::m3_pass_layout::SLOTS);

enum NativeJob {Compute(crate::m3::m3_compute::Compute),Render(crate::m3::m3_render::Render)}
/// Completion-worker outcome.
pub(crate) enum Service {Idle,Progress,Waiting(u64)}
/// The published batch: its commands in order, as (packet, command index).
struct Batch {
    entries: KVec<(Arc<crate::m3::m3_submit::Packet>,usize)>,
    index: usize, kind: usize, first: crate::m3::m3_submit::Command,
    preparation_ns: i64, previous_events: u64, expected_events: u64,
    start: Instant<Monotonic>, measure: bool, doorbell_counter_ns: i64,
    /// Render: first pass slot and the batch's last draw number.
    base: usize, last_draw: u64, publication_tick:u64,
    polling_ns: i64, polls: u64, stamp_ns: i64, first_event_ns: i64, events_ns: i64,
    completion_ns: [i64;4],
    /// First successful stamp observations and the preceding incomplete reads, in 24 MHz ticks.
    fragment_host_tick:u64, fragment_fw_tick:u64,
    fragment_host_pending_tick:u64, fragment_fw_pending_tick:u64,
    pipes_idle_tick:u64,
    coalesced_stamps: u64,
    mixed: Option<MixedBatch>,
}
struct MixedBatch {compute_index:usize, renders:usize, computes:usize, dependencies:usize}
#[derive(Clone, Copy, Default)]
struct GeometryTiming {
    width: u16, height: u16, samples: u8, count: u64,
    prepare_ns: i64, active_ns: i64, gpu_ns: u64,
    tiling_ns: u64, fragment_ns: u64, max_fragment_ns: u64,
    polling_ns: i64, retirement_ns: i64, sleeping_ns: i64, polls: u64,
    stamp_ns:i64, first_event_ns:i64, events_ns:i64, pickup_ns:i64, tail_ns:i64,
    completion_ns: [i64;4],
}
impl NativeJob {
    fn complete(&mut self)->Result<bool> {match self {Self::Compute(j)=>j.complete(),Self::Render(j)=>j.complete()}}
    fn queues_drained(&mut self)->Result<bool> {match self {Self::Compute(j)=>j.queues_drained(),Self::Render(j)=>j.queues_drained()}}
    fn finish_recovery(&mut self,dev:&driver::AsahiDrmDevice)->Result {match self {Self::Compute(j)=>j.finish_recovery(dev),Self::Render(j)=>j.finish_recovery(dev)}}
    fn log(&mut self,dev:&driver::AsahiDrmDevice)->Result {match self {Self::Compute(j)=>j.log(dev),Self::Render(j)=>j.log(dev)}}
    fn batch_gpu_span(&mut self)->Result<[u64;2]> {match self {Self::Compute(j)=>j.batch_gpu_span(),Self::Render(j)=>j.batch_gpu_span()}}
}

fn vm_failed(packet: &crate::m3::m3_submit::Packet) -> bool {
    packet.vm.status().is_some_and(|status| status.get() != 0)
}

fn latch_guilty(packet: &crate::m3::m3_submit::Packet, error: Error) {
    if let Some(status) = packet.vm.status() {
        status.note_recovery_guilty();
        status.record(error);
    }
}

fn now_ns() -> u64 {
    <Monotonic as kernel::time::ClockSource>::ktime_get() as u64
}
struct Inner {
    transport: rtkit::RtKit<m3_rtkit::Operations>,
    state: Arc<m3_rtkit::State>,
    jobs: KVec<NativeJob>,
    packets: KVec<Arc<crate::m3::m3_submit::Packet>>,
    /// Packets not yet (fully) published: (packet, next command index), most urgent first.
    pending: KVec<(Arc<crate::m3::m3_submit::Packet>,usize)>,
    /// Published batches, oldest first. More than one only with aurora.m3_pipeline_depth > 1.
    active: KVec<Batch>,
    /// Packets from firmware-aborted batches retained until teardown so their
    /// quarantined VM job guards remain pinned; bounded by `quarantine_budget`.
    quarantined_packets: KVec<Arc<crate::m3::m3_submit::Packet>>,
    quarantine_budget: crate::m3::m3_recovery::QuarantineBudget,
    recovery_window_ns: u64,
    recovery_window_count: u32,
    recoveries: u64,
    gpu_pending: bool,
    active_power_last: Option<Instant<Monotonic>>,
    active_power_samples: u32,
    fault_captured: bool,
    timing: [[i64;7];2],
    render_batches: [u64;crate::m3::m3_pass_layout::SLOTS],
    geometry: [GeometryTiming; 32],
    geometry_overflow: u64,
    /// Whether a T8122 job verdict line was already emitted for the current job, so the
    /// execute-path fallback does not add a second one. T8122 only.
    t8122_verdict: bool,
    /// Publish the front packet alone once: a batch that joined later packets failed before
    /// anything reached the firmware, and the front packet must not take the blame for them.
    solo_next: bool,
    /// The step the firmware boot sequence has reached, for the T8122 boot verdict. T8122 only.
    boot_step: crate::m3::t8122_start::BootStep,
    /// Packets that joined a batch started by an earlier packet (debug summary).
    coalesced_packets: u64,
    coalesced_render_stamps: u64,
    mixed_batches:u64,
    /// Recent measured render GPU time per pass by VM. Smoothed over batches;
    /// replacing the least recently measured VM does not retain its mappings.
    pass_cost: policy::PassCosts,
    /// Measured GPU time per compute command, per VM (the compute twin of `pass_cost`).
    compute_cost: policy::PassCosts,
    /// Latched only after the isolated InitBM draw fully retired.
    render_initialized: bool,
    /// Blocks new publication while a system sleep is preparing or active.
    asleep: bool,
    /// Keeps submission closed after an aborted deep sleep stopped the firmware; cleared once
    /// the next real deep sleep restarts the firmware.
    sleep_held: bool,
    config: Config,
    uat: mmu::Uat,
    /// The firmware's view of the host window (the shared L2 the firmware walks), kept in step
    /// with the kernel VM's shadow window before the firmware is given new kernel addresses.
    window: crate::g15::uat::Window,
    drm: driver::AsahiDevRef,
    device: Device,
}
impl Inner {
    /// Latch before allocating diagnostics, once per runtime. Called under
    /// its mutex even for errors outside the active-job polling loop.
    fn capture_fault(&mut self, primary: Error) {
        self.state.health.mark_failed();
        if self.fault_captured { return; }
        self.fault_captured = true;
        // 7.1.12 also published a devcoredump of the firmware objects here; 7.2's kernel crate
        // has no devcoredump binding, so the first error is only logged.
        dev_err!(self.drm.as_ref(), "M3: first GPU failure: {:?} (GPU work pending: {})\n",
            primary, self.gpu_pending);
    }

    /// Record a batch that failed or never retired. Mark the GPU failed first,
    /// so that a failing diagnostic read cannot leave a job that never retired
    /// behind a device that still reports itself healthy.
    fn fail(&mut self, index: usize, vm: &mmu::Vm, primary: Error) {
        self.capture_fault(primary);
        if crate::m3::t8122_start::is_t8122(self.device.soc()) {
            let pstate=self.device.pstate_register().ok();
            // The job's first GPU start timestamp: nonzero means the firmware dispatched it,
            // whatever the power state reads at the timeout.
            let start_stamp=self.jobs[index].batch_gpu_span().ok().map(|span| span[0]);
            crate::m3::t8122_start::job_failed_verdict(self.drm.as_ref().as_ref(),primary,start_stamp,pstate,self.state.health.crashed());
            self.t8122_verdict=true;
        }
        let events=self.state.event_messages.load(Ordering::Acquire);
        if let Err(e) = self.jobs[index].log(&self.drm) {
            dev_err!(self.drm.as_ref(), "M3 job diagnostics failed: {:?}\n", e);
        }
        if let Err(e) = self.device.log_engine_state(vm) {
            dev_err!(self.drm.as_ref(), "M3 engine diagnostics failed: {:?}\n", e);
        }
        let _=self.config.log_recovery_state(&self.drm,events);
        if crate::m3::m3_params::g15_debug(crate::m3::m3_params::G15Debug::M3ResumeAfterFault) {
            if let Err(e)=self.resume_experiment(index, vm) {
                dev_err!(self.drm.as_ref(),"M3: resume-after-fault: stopped by {:?}\n",e);
            }
        }
    }
    /// aurora.g15_debug bit 56. Wait up to 100 ms for the firmware to report
    /// that it halted, resume it, and log every change of the halt words,
    /// the engine state, the failed job's retirement, whether every queue
    /// message was consumed and the event count for about half a second,
    /// then the event ring entries the host has not consumed. The GPU stays
    /// marked failed; the event ring's read index is not advanced.
    fn resume_experiment(&mut self, index: usize, vm: &mmu::Vm) -> Result {
        let start=Instant::<Monotonic>::now();
        let mut halt=self.config.halt_state()?;
        while halt.1==0 && start.elapsed()<Delta::from_millis(100) {
            fsleep(Delta::from_millis(1));
            halt=self.config.halt_state()?;
        }
        if halt.1==0 {
            dev_info!(self.drm.as_ref(),"M3: resume-after-fault: the firmware did not halt within 100 ms (halt_count={} resume={}); not resuming\n",halt.0,halt.2);
            return Ok(());
        }
        dev_info!(self.drm.as_ref(),"M3: resume-after-fault: the firmware halted (halt_count={} halted={}); clearing halted and setting resume\n",halt.0,halt.1);
        self.config.resume_halted()?;
        let resumed=Instant::<Monotonic>::now();
        let mut last=None;
        for _ in 0..500 {
            let halt=self.config.halt_state()?;
            // 0: idle and no fault bits, 1: an engine is busy, 2: fault bits set.
            let engines=match self.device.check_idle() {Ok(())=>0u8,Err(e) if e==EBUSY=>1,Err(_)=>2};
            let complete=self.jobs[index].complete().unwrap_or(false);
            // 0: queues not drained, 1: every submitted queue message consumed, 2: read failed.
            let pipes=match self.config.pipes_idle() {Ok(false)=>0u8,Ok(true)=>1,Err(_)=>2};
            let events=self.state.event_messages.load(Ordering::Acquire);
            let crashed=self.state.health.crashed();
            let now=(halt,engines,complete,pipes,events,crashed);
            if last!=Some(now) {
                dev_info!(self.drm.as_ref(),"M3: resume-after-fault: +{}us: halt_count={} halted={} resume={} engines={} job_complete={} pipes_idle={} event_messages={} crashed={}\n",
                    resumed.elapsed().as_nanos()/1000,halt.0,halt.1,halt.2,engines,complete,pipes,events,crashed);
                last=Some(now);
            }
            if crashed {break;}
            fsleep(Delta::from_millis(1));
        }
        self.jobs[index].log(&self.drm)?;
        self.device.log_engine_state(vm)?;
        self.config.log_event_ring(&self.drm)?;
        let events=self.state.event_messages.load(Ordering::Acquire);
        self.config.log_recovery_state(&self.drm,events)
    }
}
impl Inner {
    /// Fail every packet not yet fully published. Their fences signal with the error. One that no
    /// batch ever included releases its VM job guard first, so its VM isn't quarantined for work
    /// the firmware never saw. One that may have been published keeps it: a partly published
    /// packet, or one whose batch `fail_active` has already drained from `active`.
    fn fail_pending(&mut self, error: Error) {
        for (packet,_) in self.pending.drain_all() {
            if policy::release_unpublished(packet.may_be_published()) {packet.release_guard();}
            packet.finish(Err(error));
        }
    }
    /// A published batch failed or never retired: latch the fault, log it, and fail its
    /// packets. The packets stay retained (with their VM job guards) until teardown, because
    /// the firmware has not provably stopped using their memory.
    fn fail_active(&mut self, error: Error) {
        let _=self.config.performance_request(self.device.soc().chip_id,false);
        if let Some((index,vm))=self.active.first().map(|b|(b.index,b.entries[0].0.vm.clone())) {
            self.log_owners(error);
            self.fail(index,&vm,error);
        } else {self.capture_fault(error);}
        for batch in self.active.drain_all() {Self::finish_all(&batch.entries,Err(error));}
        self.fail_pending(error);
    }
    /// Answer the Extended (26.x / 27.2) firmware recovery phase handshake using
    /// the shared `g16/recovery/logic.rs` state machine so only the guilty VM
    /// loses its device while innocent bystanders and fresh clients continue.
    fn recover_extended(&mut self, trigger: Error) -> Result {
        use crate::m3::m3_recovery::{self as rec, logic, RecoveryAction, SnapshotEntry};
        let offsets = self.config.recovery_offsets().ok_or(EOPNOTSUPP)?;
        if self.active.is_empty() || self.state.health.crashed() {
            return Err(EIO);
        }
        let flights = self.active.len();
        if !self.quarantine_budget.can_admit(flights) {
            dev_err!(
                self.drm.as_ref(),
                "M3 GPU quarantine limit reached ({}/{}); fail-stop\n",
                self.quarantine_budget.count(),
                rec::QUARANTINE_LIMIT
            );
            return Err(EIO);
        }
        let start_ns = now_ns();
        if !logic::admit(
            start_ns,
            &mut self.recovery_window_ns,
            &mut self.recovery_window_count,
        ) {
            dev_err!(self.drm.as_ref(), "M3 GPU recovery storm; fail-stop\n");
            return Err(EIO);
        }
        self.log_owners(trigger);
        let vm = self.active[0].entries[0].0.vm.clone();
        let mut blame_err = trigger;
        let overall = Instant::<Monotonic>::now();
        let mut rounds = 0u32;
        let mut prev_gen: Option<u64> = None;
        let mut blamed = false;
        loop {
            if overall.elapsed() > Delta::from_millis(rec::RECOVERY_BUDGET_MS) {
                dev_err!(self.drm.as_ref(), "M3 GPU recovery exceeded overall budget\n");
                return Err(ETIMEDOUT);
            }
            let wait_p1 = Instant::<Monotonic>::now();
            loop {
                if self.state.health.crashed() {
                    return Err(EIO);
                }
                let phase = self.config.recovery_phase()?;
                match logic::action(phase, false, true) {
                    RecoveryAction::MarkAndAcknowledge => break,
                    RecoveryAction::Wait => {
                        if wait_p1.elapsed() > Delta::from_nanos(logic::EVENT_WAIT_NS as i64) {
                            dev_err!(self.drm.as_ref(), "M3 GPU recovery phase 1 did not arrive\n");
                            return Err(ETIMEDOUT);
                        }
                        self.config.drain(&self.drm)?;
                        fsleep(Delta::from_millis(1));
                    }
                    _ => {
                        dev_err!(self.drm.as_ref(), "M3 GPU recovery unexpected phase {}\n", phase);
                        return Err(EPROTO);
                    }
                }
            }
            let generation = self.config.recovery_generation()?;
            if prev_gen == Some(generation) {
                dev_err!(self.drm.as_ref(), "M3 GPU recovery repeated generation {}\n", generation);
                return Err(EPROTO);
            }
            prev_gen = Some(generation);
            // Read MMU fault banks only once firmware has reached phase 1 (engines stopped
            // and firmware waiting for host phase 2) so SGX+0xd800 cannot race with firmware.
            if !blamed {
                let mmu_fault = self.device.log_extended_fault_banks(&vm).unwrap_or(false);
                if mmu_fault {
                    blame_err = EIO;
                }
            }
            let mut entries = 0usize;
            let mut clear_tpc = false;
            let mut non_tiler_stop = false;
            for idx in 0..offsets.snapshot_entries {
                let (flags, target) = self.config.read_recovery_snapshot(idx)?;
                let Some(entry) = SnapshotEntry::decode(flags, target) else {
                    break;
                };
                if rec::stopped_tiler(entry.flags) {
                    clear_tpc = true;
                } else {
                    non_tiler_stop = true;
                }
                if entries < 4 {
                    dev_info!(
                        self.drm.as_ref(),
                        "M3 recovery gen={} snapshot[{}]: flags={:#x} event={:#x} target={:#x}\n",
                        generation,
                        entries,
                        entry.flags,
                        entry.event,
                        entry.target
                    );
                }
                entries += 1;
            }
            let tiler_only = rec::tiler_only_stop(clear_tpc, non_tiler_stop);
            if clear_tpc {
                for batch in self.active.iter() {
                    if let NativeJob::Render(j) = &mut self.jobs[batch.index] {
                        let renders = batch.mixed.as_ref().map_or(batch.entries.len(), |m| m.renders);
                        j.clear_active_tpc(batch.base, renders)?;
                    }
                }
            }
            if !blamed {
                for (packet, _) in self.active.iter().flat_map(|b| b.entries.iter()) {
                    latch_guilty(packet, blame_err);
                }
                blamed = true;
            }
            let ack_start = Instant::<Monotonic>::now();
            self.config.write_recovery_phase(2)?;
            let mut kicked = false;
            loop {
                if self.state.health.crashed() {
                    return Err(EIO);
                }
                let phase = self.config.recovery_phase()?;
                let cur_gen = if phase == 3 {
                    self.config.recovery_generation()?
                } else {
                    generation
                };
                match logic::action(phase, true, cur_gen == generation) {
                    RecoveryAction::Resume => break,
                    RecoveryAction::Wait => {
                        let elapsed = ack_start.elapsed();
                        if !kicked && elapsed > Delta::from_nanos((logic::RECOVERY_BUDGET_NS / 2) as i64) {
                            kicked = true;
                            dev_warn!(self.drm.as_ref(), "M3 GPU recovery: no phase 3 in 500 ms; ringing control doorbell\n");
                            let _ = Pin::new(&mut self.transport).send_message(0x21, 0x0084_0000_0000_0011);
                        }
                        if elapsed > Delta::from_nanos(logic::RECOVERY_BUDGET_NS as i64) {
                            dev_err!(self.drm.as_ref(), "M3 GPU recovery phase 3 timed out (gen {})\n", generation);
                            return Err(ETIMEDOUT);
                        }
                        self.config.drain(&self.drm)?;
                        fsleep(Delta::from_millis(1));
                    }
                    _ => {
                        dev_err!(self.drm.as_ref(), "M3 GPU recovery protocol error (phase={} gen={}/{})\n", phase, cur_gen, generation);
                        return Err(EPROTO);
                    }
                }
            }
            self.config.write_recovery_phase(0)?;
            self.config.note_recovered(generation);
            dev_err!(
                self.drm.as_ref(),
                "M3 GPU recovery {} answered in {} ms ({} snapshot entries, clear_tpc={})\n",
                generation,
                ack_start.elapsed().as_millis(),
                entries,
                clear_tpc
            );
            let check_busy = crate::m3::m3_params::retire_mmio(self.device.soc())
                & crate::m3::m3_params::RETIRE_MMIO_BUSY
                != 0;
            let drain_start = Instant::<Monotonic>::now();
            let mut another_round = false;
            loop {
                self.config.drain(&self.drm)?;
                let pipes_idle = self.config.pipes_idle()?;
                let phase = self.config.recovery_phase()?;
                let mut all_drained = pipes_idle;
                if all_drained {
                    // Honor the SoC's retire_mmio mask: do not probe core-clock-gated busy
                    // registers (0xc020/0xc120) when RETIRE_MMIO_BUSY is omitted (e.g. G15G).
                    // Only allow the discarded-FS fallback on a snapshot-proven tiler-only stop
                    // once recovery is back in phase 0 (and fragment_read_only_pending verifies
                    // that TA aborted without advancing TA_STAMP and FS_FW_STAMP never advanced).
                    let engines_idle = tiler_only
                        && phase == 0
                        && (!check_busy
                            || (self.device.pstate_register().unwrap_or(1) & 0xf) == 0
                            || self.device.check_idle_parts(true, false).is_ok());
                    for batch in self.active.iter() {
                        let batch_drained = match &mut self.jobs[batch.index] {
                            NativeJob::Render(j) => {
                                j.queues_drained()?
                                    || (engines_idle && j.fragment_read_only_pending()?)
                            }
                            job => job.queues_drained()?,
                        };
                        if !batch_drained {
                            all_drained = false;
                            break;
                        }
                        if let Some(mixed) = &batch.mixed {
                            if !self.jobs[mixed.compute_index].queues_drained()? {
                                all_drained = false;
                                break;
                            }
                        }
                    }
                }
                if all_drained {
                    self.config.note_recovered(generation);
                    break;
                }
                if self.state.health.crashed() {
                    return Err(EIO);
                }
                match logic::action(phase, false, true) {
                    RecoveryAction::Wait => {}
                    RecoveryAction::MarkAndAcknowledge => {
                        another_round = true;
                        break;
                    }
                    _ => {
                        dev_err!(self.drm.as_ref(), "M3 GPU recovery invalid phase {} during drain\n", phase);
                        return Err(EPROTO);
                    }
                }
                if drain_start.elapsed() > Delta::from_millis(rec::RECOVERY_DRAIN_MS) {
                    dev_err!(self.drm.as_ref(), "M3 GPU recovery stopped work did not drain\n");
                    return Err(ETIMEDOUT);
                }
                fsleep(Delta::from_millis(1));
            }
            if !another_round {
                break;
            }
            rounds += 1;
            if rounds > rec::FURTHER_RECOVERIES {
                dev_err!(self.drm.as_ref(), "M3 GPU recovery exceeded further rounds ({})\n", rounds);
                return Err(EIO);
            }
        }
        // Re-sync stamps/pool counters and mark faulting VM views for quarantine.
        for batch in self.active.iter() {
            self.jobs[batch.index].finish_recovery(&self.drm)?;
            if let Some(mixed) = &batch.mixed {
                self.jobs[mixed.compute_index].finish_recovery(&self.drm)?;
            }
        }
        // Reserve capacity before draining active batches; fail and pin every stopped packet.
        let active_packets: usize = self.active.iter().map(|b| b.entries.len()).sum();
        let _ = self.quarantined_packets.reserve(active_packets, GFP_KERNEL);
        self.quarantine_budget.charge(flights);
        for batch in self.active.drain_all() {
            for (packet, _) in batch.entries {
                packet.finish(Err(blame_err));
                if !self.quarantined_packets.iter().any(|q| Arc::ptr_eq(q, &packet)) {
                    if self.quarantined_packets.push(packet.clone(), GFP_KERNEL).is_err() {
                        core::mem::forget(packet);
                    }
                }
            }
        }
        self.packets.clear();
        self.gpu_pending = false;
        self.state.health.set_gpu_pending(false);
        self.recoveries = self.recoveries.saturating_add(1);
        dev_err!(
            self.drm.as_ref(),
            "M3 GPU recovered ({} so far, gen {}, blame {:?}); guilty VM isolated\n",
            self.recoveries,
            prev_gen.unwrap_or(0),
            blame_err
        );
        Ok(())
    }
    /// Name the processes whose published commands were in flight when the GPU failed. Batches
    /// in flight share one VM, so this is normally one process; a VM shared between processes
    /// names each submitter once (the first four).
    fn log_owners(&self, error: Error) {
        let commands:usize=self.active.iter().map(|b|b.entries.len()).sum();
        let mut logged=[0i32;4];
        let mut count=0;
        for (packet,_) in self.active.iter().flat_map(|b|b.entries.iter()) {
            let owner=&packet.owner;
            if logged[..count].contains(&owner.pid) {continue;}
            if count==logged.len() {break;}
            dev_err!(self.drm.as_ref(),"M3 failed work owner: VM={} process {} pid {} thread {} (error {:?}, {} commands in flight)\n",
                packet.vm.id(),owner.process(),owner.pid,owner.thread(),error,commands);
            logged[count]=owner.pid;count+=1;
        }
    }
    /// Hardware completion is separate from fence signaling: cancellation can win the
    /// signal race while the DMA guard must survive until its final published batch retires.
    fn packet_active(&self, packet:&Arc<crate::m3::m3_submit::Packet>)->bool {
        self.active.iter().any(|b|b.entries.iter().any(|(p,_)|Arc::ptr_eq(p,packet)))
    }
    fn retire_packets(&mut self,entries:&[(Arc<crate::m3::m3_submit::Packet>,usize)]) {
        for (packet,_) in entries {
            let pending=self.pending.iter().any(|(p,_)|Arc::ptr_eq(p,packet));
            if policy::packet_retired(pending,self.packet_active(packet)) {packet.retired();}
        }
        // Keep exactly active DMA owners. Successful retirement may precede a VM switch.
        self.packets.retain(|p| self.active.iter().any(|b|b.entries.iter().any(|(q,_)|Arc::ptr_eq(p,q))));
    }
    fn fail_front(&mut self,error:Error) {
        self.solo_next=false;
        if let Ok((packet,_))=self.pending.remove(0) {
            if !self.packet_active(&packet) && !self.fault_captured {packet.release_guard();}
            packet.fail_packet(error);
        }
    }
    /// Signal every packet of `entries` (packets that continue past the batch included).
    fn finish_all(entries:&[(Arc<crate::m3::m3_submit::Packet>,usize)],result:Result) {
        for (packet,_) in entries {packet.finish(result);}
    }
    /// Choose the next batch from the front of `pending`: the front packet's next commands of
    /// one engine, and the leading commands of that engine of following packets of the same VM,
    /// up to the ordered-batch limit and the batch's GPU-time budget.
    fn next_batch(&self,max:usize)->Result<KVec<(Arc<crate::m3::m3_submit::Packet>,usize)>> {
        let mut entries=KVec::new();
        let Some((packet,next))=self.pending.first() else {return Ok(entries);};
        let mixed=policy::mixed_prefix(crate::m3::m3_params::mixed_batch(),
            self.device.soc().chip_id,self.render_initialized,self.active.is_empty(),
            packet.commands[*next..].iter().map(|c|matches!(c,crate::m3::m3_submit::Command::Render{..})));
        if mixed>0 {
            for index in *next..*next+mixed {entries.push((packet.clone(),index),GFP_KERNEL)?;}
            return Ok(entries);
        }
        let render=matches!(packet.commands[*next],crate::m3::m3_submit::Command::Render{..});
        let limit=if render {
            // The first render draw initializes the shared buffer manager (InitBM) and opens
            // both queues. Publish it alone: appending later draws first advances the shared
            // manager and event counters it starts from, and on J613 the second pass's
            // fragment then fails with firmware error event 4 (draw=2 batch=2).
            let started=self.jobs.iter().any(|job| matches!(job,NativeJob::Render(j) if j.started()));
            if started {crate::m3::m3_params::render_batch_size().min(max).max(1)} else {1}
        } else {
            crate::m3::m3_params::compute_batch_size(self.device.firmware().profile())
        };
        let same_engine=|c:&crate::m3::m3_submit::Command| render==matches!(c,crate::m3::m3_submit::Command::Render{..});
        let per_pass=if render {self.pass_cost.get(packet.vm.id())} else {self.compute_cost.get(packet.vm.id())};
        let budget=crate::m3::m3_params::render_batch_budget_ns(self.device.soc());
        let explicit=crate::m3::m3_params::compute_batch_overridden();
        let in_flight:usize=self.active.iter().map(|b|b.entries.len()).sum();
        for (position,(candidate,start)) in self.pending.iter().enumerate() {
            // Later packets join only from their first command, only for the VM the batch is
            // bound to and at its urgency, while the batch's expected GPU time is within the
            // budget. Each queued submission otherwise pays a full firmware round trip. An empty
            // fence-only packet acts as an ordering barrier.
            if position>0 && (self.solo_next || candidate.commands.is_empty()
                || !policy::may_join(*start,candidate.vm.same(&packet.vm),
                    candidate.urgency==packet.urgency)) {break;}
            let mut index=*start;
            while index<candidate.commands.len() && entries.len()<limit && same_engine(&candidate.commands[index]) {
                if !policy::admits(render,position>0,explicit,per_pass,budget,in_flight+entries.len()) {return Ok(entries);}
                entries.push((candidate.clone(),index),GFP_KERNEL)?;
                index+=1;
            }
            // Stop at the batch limit or where a packet continues with other commands.
            if entries.len()>=limit || index<candidate.commands.len() {break;}
        }
        Ok(entries)
    }
    /// Whether the front pending work may be published behind the in-flight batches, and if so
    /// in which pass slot it starts and how many passes it may use.
    fn pipeline_slot(&mut self)->Result<Option<(usize,usize)>> {
        let Some(last)=self.active.last() else {return Ok(Some((0,crate::m3::m3_pass_layout::SLOTS)));};
        if !self.render_initialized {return Ok(None);}
        let Some((packet,next))=self.pending.first() else {return Ok(None);};
        if !matches!(packet.commands[*next],crate::m3::m3_submit::Command::Render{..})
            || self.active.iter().any(|b| b.kind!=0) || !packet.vm.same(&last.entries[0].0.vm) {return Ok(None);}
        let in_flight:usize=self.active.iter().map(|b|b.entries.len()).sum();
        let Some(room)=policy::pipeline_room(crate::m3::m3_params::pipeline_depth(self.device.soc()),
            self.active.len(),in_flight,last.base,last.entries.len()) else {return Ok(None);};
        // Yield at the next retirement when more urgent work is already waiting.
        if policy::urgent_waiting(self.pending.iter().map(|(p,_)|p.urgency),
            last.entries[0].0.urgency) {return Ok(None);}
        if !policy::within_budget(self.pass_cost.get(packet.vm.id()),
            crate::m3::m3_params::render_batch_budget_ns(self.device.soc()),in_flight) {return Ok(None);}
        if !policy::overlap_ready(self.render_initialized,true,true,true,
            self.config.pipe_free(0)? && self.config.pipe_free(1)?) {return Ok(None);}
        Ok(Some(room))
    }
    /// Stop extending the pipeline before any stamp reaches zero. The final
    /// active batch must pass poll_active's stamp/queue/event/pipe checks and
    /// configured SoC MMIO checks before either epoch can change.
    fn reseed_stamp_epochs(&mut self)->Result<bool> {
        let reseed=self.jobs.iter().any(|job|match job {
            NativeJob::Render(j)=>j.stamps_need_reseed(),
            NativeJob::Compute(j)=>j.stamps_need_reseed(),
        });
        if !reseed {return Ok(true);}
        if !self.active.is_empty() {return Ok(false);}
        for job in &mut self.jobs {
            match job {
                NativeJob::Render(j) if j.stamps_need_reseed()=>j.reseed_stamps()?,
                NativeJob::Compute(j) if j.stamps_need_reseed()=>j.reseed_stamps()?,
                _=>{},
            }
        }
        crate::m3::agx_memory::publish();
        crate::mem::sync();
        Ok(true)
    }
    /// Publish pending batches while allowed: one when none is active, more behind it with
    /// aurora.m3_pipeline_depth > 1. Returns whether anything was published or failed.
    fn publish_next(&mut self)->bool {
        if self.asleep { return false; }
        let mut progress=false;
        while !self.pending.is_empty() && self.state.healthy() {
            while let Some((packet,_))=self.pending.first() {
                if vm_failed(packet) {
                    self.fail_front(EIO);
                    progress=true;
                } else if packet.commands.is_empty() {
                    if !self.active.is_empty() {break;}
                    if let Ok((packet,_))=self.pending.remove(0) {
                        packet.retired();
                        progress=true;
                    }
                } else {
                    break;
                }
            }
            if self.pending.is_empty()
                || self.pending.first().is_some_and(|(p,_)|p.commands.is_empty()) {break;}
            match self.reseed_stamp_epochs() {
                Ok(true)=>{},
                Ok(false)=>break,
                Err(error)=>{self.fail_active(error);return true;},
            }
            let overlap=!self.active.is_empty();
            let (base,max)=match self.pipeline_slot() {
                Ok(Some(slot))=>slot,
                Ok(None)=>break,
                Err(error)=>{self.fail_active(error);return true;}
            };
            let entries=match self.next_batch(max) {
                Ok(entries) if !entries.is_empty()=>entries,
                _=>{self.fail_front(ENOMEM);progress=true;continue;},
            };
            match self.publish(&entries,base,overlap) {
                Ok(batch)=>{
                    self.solo_next=false;
                    // Consume the published commands from `pending`.
                    let Some((last,last_index))=entries.last().map(|(p,i)|(p.clone(),*i)) else {break;};
                    while let Some((packet,_))=self.pending.first() {
                        if Arc::ptr_eq(packet,&last) {
                            if last_index+1==last.commands.len() {let _=self.pending.remove(0);}
                            else {self.pending[0].1=last_index+1;}
                            break;
                        }
                        let _=self.pending.remove(0);
                    }
                    if self.active.push(batch,GFP_KERNEL).is_err() {
                        // Published but untracked: it can never be retired.
                        self.capture_fault(ENOMEM);Self::finish_all(&entries,Err(ENOMEM));
                        self.fail_active(ENOMEM);return true;
                    }
                    progress=true;
                }
                Err((error,published))=>{
                    if published {
                        if crate::m3::t8122_start::is_t8122(self.device.soc()) && !self.t8122_verdict {
                            crate::m3::t8122_start::job_setup_failed_verdict(self.drm.as_ref().as_ref(),error);
                            self.t8122_verdict=true;
                        }
                        // A live ring WRITE or doorbell may have been published: keep packets
                        // retained (self.packets) and fail them and everything in flight. The
                        // error may come from before the batch's packets were marked.
                        for (p,_) in entries.iter() {p.mark_published();}
                        self.capture_fault(error);
                        Self::finish_all(&entries,Err(error));
                        self.fail_active(error);
                        self.fail_pending(error);
                        return true;
                    } else {
                        // Nothing reached the firmware. A packet whose first command is in this
                        // batch was never published before, so it is unpublished again if the
                        // batch marked it: a later failure then releases its VM job guard.
                        for (p,i) in entries.iter() {if policy::first_publication(*i) {p.clear_published();}}
                        if overlap && error==EBUSY {
                            // Not publishable behind the running batch (new VM binding or
                            // storage growth): wait for it to retire.
                            break;
                        } else if !self.solo_next && entries.iter().any(|(p,_)|!Arc::ptr_eq(p,&entries[0].0)) {
                            // Later packets joined, and the error may be theirs: retry the front
                            // packet alone. If it publishes, the next packet is tried as the
                            // front in turn, so only a packet that fails alone is failed.
                            self.solo_next=true;
                            progress=true;
                        } else {
                            // Fail only the front packet, as a failed execute() did before
                            // publication.
                            self.fail_front(error);
                            progress=true;
                        }
                    }
                }
            }
        }
        progress
    }
    /// Prepare and publish one batch. On error, reports whether firmware may see its writes.
    fn publish(&mut self,entries:&[(Arc<crate::m3::m3_submit::Packet>,usize)],base:usize,overlap:bool)->core::result::Result<Batch,(Error,bool)> {
        let render=entries.iter().any(|(p,i)|matches!(p.commands[*i],crate::m3::m3_submit::Command::Render{..}));
        let compute=entries.iter().any(|(p,i)|matches!(p.commands[*i],crate::m3::m3_submit::Command::Compute(_)));
        if render && compute {return self.publish_mixed(entries,base,overlap);}
        let early=|e:Error|(e,false);
        let (packet,first_index)=(&entries[0].0,entries[0].1);
        let control=packet.commands[first_index];
        let batch_count=entries.len();
        let prepare=Instant::<Monotonic>::now();
        // All host bookkeeping is reserved before mutating shared producer state.
        // No allocation may fail after publication and lose a DMA owner.
        self.active.reserve(1,GFP_KERNEL).map_err(|_|early(ENOMEM))?;
        self.packets.reserve(entries.len(),GFP_KERNEL).map_err(|_|early(ENOMEM))?;
        let mut owned=KVec::with_capacity(batch_count,GFP_KERNEL).map_err(|_|early(ENOMEM))?;
        for (p,i) in entries {owned.push((p.clone(),*i),GFP_KERNEL).map_err(|_|early(ENOMEM))?;}

        // Retain the batch's packets (and their VM job guards) until it retires; with batches
        // in flight, also those of the earlier ones.
        if !overlap {self.packets.clear();}
        for (p,_) in entries {
            if !self.packets.iter().any(|q| Arc::ptr_eq(q,p)) {self.packets.push(p.clone(),GFP_KERNEL).map_err(|_|early(ENOMEM))?;}
        }
        // Behind a running batch the firmware can consume an append without a new doorbell, so
        // the packets count as published before any producer state changes. With nothing in
        // flight they are marked only once every command is encoded (below): an encoding
        // failure then leaves them unpublished.
        if overlap {for (p,_) in entries {p.mark_published();}}
        let found=self.jobs.iter().position(|job| matches!((job,control),
            (NativeJob::Compute(_),crate::m3::m3_submit::Command::Compute(_)) |
            (NativeJob::Render(_),crate::m3::m3_submit::Command::Render{..})));
        let index=found.unwrap_or(self.jobs.len());
        if found.is_none() {
            let job=match control {
                crate::m3::m3_submit::Command::Compute(c)=>NativeJob::Compute(crate::m3::m3_compute::Compute::new(&self.drm,&self.uat,&packet.vm,self.config.stats_region().map_err(early)?,c,self.device.soc().registers,self.device.firmware().profile()).map_err(early)?),
                crate::m3::m3_submit::Command::Render{..}=>NativeJob::Render(crate::m3::m3_render::Render::new(&self.drm,&self.uat,&packet.vm,self.config.render_stats().map_err(early)?,self.device.soc().clusters,self.device.soc().registers,self.device.firmware().profile()).map_err(early)?),
            };
            self.jobs.push(job,GFP_KERNEL).map_err(|_|early(ENOMEM))?;
        } else {
            match (&mut self.jobs[index],control) {
                (NativeJob::Render(_),crate::m3::m3_submit::Command::Render{..})=>{},
                (NativeJob::Compute(j),crate::m3::m3_submit::Command::Compute(c))=>j.replay(&self.uat,&packet.vm,c).map_err(early)?,
                _=>return Err(early(ENOTSUPP)),
            }
        }
        if let NativeJob::Compute(j)=&mut self.jobs[index] {
            let prepared=(||->Result {
                for (slot,(p,next)) in entries.iter().enumerate() {
                    if slot!=0 {
                        let crate::m3::m3_submit::Command::Compute(c)=p.commands[*next] else {return Err(EINVAL);};
                        j.append(c)?;
                    }
                    let timestamps=p.timestamp_addresses(*next);
                    let coalesce=crate::m3::m3_compute_storage::coalesce_stamp_flush(
                        p.wide_visibility(*next),timestamps,slot+1==batch_count);
                    j.prepare_completion(coalesce)?;
                    j.set_user_timestamps(timestamps)?;
                    j.set_attachments(p.compute_attachments(*next))?;
                }
                Ok(())
            })();
            if let Err(error)=prepared {
                j.abort_batch().map_err(|e|(e,true))?;
                if found.is_none() {drop(self.jobs.remove(index).map_err(|_|early(EIO))?);}
                return Err(early(error));
            }
        }
        let mut coalesced_stamps=0;
        let coalesce_render=crate::m3::m3_params::render_stamp_coalesce();
        let internal_timestamps=crate::m3::m3_params::render_internal_timestamps();
        let chip=self.device.soc().chip_id;
        if let NativeJob::Render(j)=&mut self.jobs[index] {
            let mut commands=KVec::with_capacity(batch_count,GFP_KERNEL).map_err(|_|early(ENOMEM))?;
            for (p,next) in entries {commands.push(p.commands[*next],GFP_KERNEL).map_err(|_|early(ENOMEM))?;}
            j.begin_batch(&self.drm,&self.uat,&packet.vm,&commands,base,overlap).map_err(early)?;
            let prepared=(||->Result {
                for (slot,(p,next)) in entries.iter().enumerate() {
                    let crate::m3::m3_submit::Command::Render{command,usc}=p.commands[*next] else {return Err(EINVAL);};
                    let timestamps=p.render_timestamp_addresses(*next);
                    let coalesce=policy::coalesce_render_stamps(coalesce_render,chip,
                        overlap,slot,batch_count,timestamps);
                    let timed=timestamps.map(|pair|policy::stage_timestamps(internal_timestamps,chip,pair));
                    j.append(command,usc,coalesce,timed)?;
                    j.set_user_timestamps(timestamps)?;
                    j.set_attachments(p.render_attachments(*next))?;
                    coalesced_stamps+=u64::from(coalesce);
                }
                Ok(())
            })();
            if let Err(error)=prepared {
                // Running firmware can consume append's WRITE updates without a new doorbell.
                // Even an append that returns an error may have changed shared counters or one
                // pipe. Do not rewind live producer state or let the caller release owners and
                // reuse these slots. Its published-error path stops scheduling and retains them.
                if overlap {return Err((error,true));}
                j.abort_batch().map_err(|e|(e,true))?;
                return Err(early(error));
            }
        }
        let preparation_ns=prepare.elapsed().as_nanos();
        // The batch's kernel objects may have created leaf tables in the host window: link
        // them into the firmware's shared L2 before it is told about the batch. A failure
        // means the window no longer matches what the firmware may walk: stop scheduling and
        // retain the batch, as for a published error.
        if let Err(error)=self.window.sync_all(&self.uat) {
            return Err((error,true));
        }
        // The command aliases live in the context-0 lower tree, which has no bind slot on the
        // adopted UAT (7.1.12 gave it the fixed slot 0), so remapping one invalidates nothing:
        // drop context 0's non-global entries before the firmware fetches the new ones.
        crate::mem::sync();
        crate::mem::tlbi_asid(0);
        crate::mem::sync();
        self.t8122_verdict=false;
        let previous_events=self.config.completed_events;
        if self.device.firmware().profile() == super::m3_profile::Profile::Extended {
            packet.vm.mark_binding_published().map_err(early)?;
        }
        let publication_tick=if crate::debug::debug_enabled(crate::debug::DebugFlags::M3PassTiming) {physical_counter()} else {0};
        // Every command is encoded and the next step tells the firmware about the batch.
        for (p,_) in entries {p.mark_published();}
        self.state.health.set_gpu_pending(true);
        self.gpu_pending = true;
        let late=|e:Error|(e,true);
        let expected_events=match &self.jobs[index] {
            NativeJob::Compute(j)=>{
                self.config.submit_queue(2,j.queue(),j.head(),2,j.first()).map_err(late)?;
                Pin::new(&mut self.transport).send_message(0x21,0x0083000000000002).map_err(late)?;1
            },
            NativeJob::Render(j)=>{
                if j.first() {self.config.render_pb().map_err(late)?;}
                let queues=j.queues();
                self.config.submit_queue(1,queues[1],j.heads()[1],1,j.first()).map_err(late)?;
                Pin::new(&mut self.transport).send_message(0x21,0x0083000000000001).map_err(late)?;
                self.config.submit_queue(0,queues[0],j.heads()[0],0,j.first()).map_err(late)?;
                Pin::new(&mut self.transport).send_message(0x21,0x0083000000000000).map_err(late)?;2
            },
        };
        let measure=crate::debug::debug_enabled(crate::debug::DebugFlags::M3SubmitSummary);
        let (base,last_draw)=match &self.jobs[index] {NativeJob::Render(j)=>{let (b,_,d)=j.batch();(b,d)},_=>(0,0)};
        Ok(Batch { entries:owned, index, kind:usize::from(matches!(control,crate::m3::m3_submit::Command::Compute(_))),
            first:control, preparation_ns, previous_events, expected_events,
            start:Instant::<Monotonic>::now(), measure, doorbell_counter_ns:if measure {physical_counter() as i64 * 1000 / 24} else {0},
            polling_ns:0, polls:0, stamp_ns:-1, first_event_ns:-1, events_ns:-1, completion_ns:[-1;4],fragment_host_tick:0,fragment_fw_tick:0,fragment_host_pending_tick:0,fragment_fw_pending_tick:0,pipes_idle_tick:0, coalesced_stamps, base, last_draw, publication_tick, mixed:None })
    }
    /// Prepare both idle queues from one packet. Cross-engine changes wait on
    /// the preceding command's firmware stamp; all commands remain GPU ordered.
    /// Producer storage and DMA guards survive every partial publication error.
    fn publish_mixed(&mut self,entries:&[(Arc<crate::m3::m3_submit::Packet>,usize)],
        base:usize,overlap:bool)->core::result::Result<Batch,(Error,bool)> {
        let early=|e:Error|(e,false);
        // next_batch() builds a two-engine batch only where policy::mixed_prefix() allows one.
        if overlap || base!=0 || !self.render_initialized || entries.len()>policy::SLOTS {return Err(early(EINVAL));}
        let packet=&entries[0].0;
        if entries.iter().any(|(p,_)|!Arc::ptr_eq(packet,p)) {return Err(early(EINVAL));}
        let prepare=Instant::<Monotonic>::now();
        let internal_timestamps=crate::m3::m3_params::render_internal_timestamps();
        self.active.reserve(1,GFP_KERNEL).map_err(|_|early(ENOMEM))?;
        self.jobs.reserve(1,GFP_KERNEL).map_err(|_|early(ENOMEM))?;
        self.packets.reserve(1,GFP_KERNEL).map_err(|_|early(ENOMEM))?;
        let mut owned=KVec::with_capacity(entries.len(),GFP_KERNEL).map_err(|_|early(ENOMEM))?;
        let mut render_commands=KVec::with_capacity(entries.len(),GFP_KERNEL).map_err(|_|early(ENOMEM))?;
        let mut first_compute=None;
        let mut computes=0;
        for (p,i) in entries {
            owned.push((p.clone(),*i),GFP_KERNEL).map_err(|_|early(ENOMEM))?;
            match p.commands[*i] {
                c@crate::m3::m3_submit::Command::Render{..}=>render_commands.push(c,GFP_KERNEL).map_err(|_|early(ENOMEM))?,
                crate::m3::m3_submit::Command::Compute(c)=>{computes+=1;first_compute.get_or_insert(c);},
            }
        }
        let renders=render_commands.len();
        if renders==0 || computes==0 {return Err(early(EINVAL));}
        let index=self.jobs.iter().position(|j|matches!(j,NativeJob::Render(r) if r.started())).ok_or(early(EINVAL))?;
        let existing=self.jobs.iter().position(|j|matches!(j,NativeJob::Compute(_)));
        let compute_index=existing.unwrap_or(self.jobs.len());
        // Keep the packet before any producer mutation. No other batch is live.
        self.packets.clear();
        self.packets.push(packet.clone(),GFP_KERNEL).map_err(|_|early(ENOMEM))?;
        packet.mark_published();
        let mut render_prepared=false;
        let mut compute_prepared=false;
        let prepared=(||->Result<usize> {
            let control=first_compute.ok_or(EINVAL)?;
            if existing.is_none() {
                let job=crate::m3::m3_compute::Compute::new(&self.drm,&self.uat,&packet.vm,
                    self.config.stats_region()?,control,self.device.soc().registers,self.device.firmware().profile())?;
                self.jobs.push(NativeJob::Compute(job),GFP_KERNEL)?;
            } else {
                let NativeJob::Compute(j)=&mut self.jobs[compute_index] else {return Err(EINVAL);};
                j.replay(&self.uat,&packet.vm,control)?;
            }
            compute_prepared=true;
            if let NativeJob::Compute(j)=&mut self.jobs[compute_index] {
                j.reserve_barriers(&self.drm,&self.uat)?;
            }
            let NativeJob::Render(j)=&mut self.jobs[index] else {return Err(EINVAL);};
            j.begin_batch(&self.drm,&self.uat,&packet.vm,&render_commands,0,false)?;
            render_prepared=true;
            let mut previous:Option<(bool,crate::m3::m3_sync_layout::CompletionDependency)>=None;
            let mut compute_slot=0;
            let mut dependencies=0;
            for (p,i) in entries {
                match p.commands[*i] {
                    crate::m3::m3_submit::Command::Render{command,usc}=>{
                        let predecessor=previous.filter(|(render,_)|!*render).map(|(_,d)|d);
                        let NativeJob::Render(j)=&mut self.jobs[index] else {return Err(EINVAL);};
                        let timestamps=p.render_timestamp_addresses(*i);
                        let timed=timestamps.map(|pair|policy::stage_timestamps(internal_timestamps,self.device.soc().chip_id,pair));
                        j.append_after(command,usc,false,predecessor,timed)?;
                        j.set_user_timestamps(timestamps)?;
                        j.set_attachments(p.render_attachments(*i))?;
                        dependencies+=usize::from(predecessor.is_some());
                        previous=Some((true,j.completion_dependency()?));
                    },
                    crate::m3::m3_submit::Command::Compute(c)=>{
                        let NativeJob::Compute(j)=&mut self.jobs[compute_index] else {return Err(EINVAL);};
                        if compute_slot!=0 {j.append(c)?;}
                        if let Some((true,dependency))=previous {
                            j.insert_dependency(dependency)?;
                            dependencies+=1;
                        }
                        // Every cross-engine predecessor flushes its stamp.
                        // Final queue, timestamp and cache visibility are unchanged.
                        j.prepare_completion(false)?;
                        j.set_user_timestamps(p.timestamp_addresses(*i))?;
                        j.set_attachments(p.compute_attachments(*i))?;
                        previous=Some((false,j.completion_dependency()?));
                        compute_slot+=1;
                    },
                }
            }
            Ok(dependencies)
        })();
        let dependencies=match prepared {
            Ok(n)=>n,
            Err(error)=>{
                if render_prepared {
                    let NativeJob::Render(j)=&mut self.jobs[index] else {return Err((EIO,true));};
                    j.abort_batch().map_err(|e|(e,true))?;
                }
                if compute_prepared {
                    if existing.is_none() {drop(self.jobs.remove(compute_index).map_err(|_|(EIO,true))?);}
                    else if let NativeJob::Compute(j)=&mut self.jobs[compute_index] {
                        j.abort_batch().map_err(|e|(e,true))?;
                    }
                }
                return Err(early(error));
            },
        };
        let preparation_ns=prepare.elapsed().as_nanos();
        let previous_events=self.config.completed_events;
        let publication_tick=if crate::debug::debug_enabled(crate::debug::DebugFlags::M3PassTiming) {physical_counter()} else {0};
        self.state.health.set_gpu_pending(true);self.gpu_pending=true;
        let late=|e:Error|(e,true);
        let NativeJob::Render(j)=&self.jobs[index] else {return Err(late(EIO));};
        let queues=j.queues();let heads=j.heads();let (_,_,last_draw)=j.batch();
        self.config.submit_queue(1,queues[1],heads[1],1,false).map_err(late)?;
        Pin::new(&mut self.transport).send_message(0x21,0x0083000000000001).map_err(late)?;
        self.config.submit_queue(0,queues[0],heads[0],0,false).map_err(late)?;
        Pin::new(&mut self.transport).send_message(0x21,0x0083000000000000).map_err(late)?;
        let NativeJob::Compute(j)=&self.jobs[compute_index] else {return Err(late(EIO));};
        self.config.submit_queue(2,j.queue(),j.head(),2,j.first()).map_err(late)?;
        Pin::new(&mut self.transport).send_message(0x21,0x0083000000000002).map_err(late)?;
        Ok(Batch {entries:owned,index,kind:2,first:packet.commands[entries[0].1],
            preparation_ns,previous_events,expected_events:3,start:Instant::<Monotonic>::now(),
            measure:crate::debug::debug_enabled(crate::debug::DebugFlags::M3SubmitSummary),
            doorbell_counter_ns:0,polling_ns:0,polls:0,stamp_ns:-1,first_event_ns:-1,
            events_ns:-1,completion_ns:[-1;4],fragment_host_tick:0,fragment_fw_tick:0,fragment_host_pending_tick:0,fragment_fw_pending_tick:0,pipes_idle_tick:0,coalesced_stamps:0,base:0,last_draw,publication_tick,
            mixed:Some(MixedBatch {compute_index,renders,computes,dependencies})})
    }
    /// A mixed publication retires only after both jobs, all three queue
    /// messages, firmware health and engine idle passed the ordinary checks.
    /// Its wall time is reported once rather than charged to both engines.
    fn retire_mixed(&mut self,batch:&Batch,mixed:&MixedBatch)->Result {
        let NativeJob::Render(j)=&mut self.jobs[batch.index] else {return Err(EINVAL);};
        let render_ns=j.gpu_ns(0,mixed.renders)?;
        let stages=j.stage_ns(0,mixed.renders)?;
        j.progress(&self.drm)?;
        let NativeJob::Compute(j)=&mut self.jobs[mixed.compute_index] else {return Err(EINVAL);};
        let compute_ns=j.gpu_ns()?;
        j.progress(&self.drm)?;
        if crate::debug::debug_enabled(crate::debug::DebugFlags::M3PassTiming) {
            let vm=batch.entries[0].0.vm.id();
            let observed_tick=physical_counter();
            let NativeJob::Render(j)=&mut self.jobs[batch.index] else {return Err(EINVAL);};
            let render_span=j.gpu_ticks(0,mixed.renders)?;
            let NativeJob::Compute(j)=&mut self.jobs[mixed.compute_index] else {return Err(EINVAL);};
            let compute_span=j.batch_gpu_span()?;
            let start=render_span.0.min(compute_span[0]);
            let end=render_span.1.max(compute_span[1]);
            let valid=batch.publication_tick!=0 && start>=batch.publication_tick && end>=start && observed_tick>=end;
            dev_info!(self.drm.as_ref(),"M3_BATCH_BOUNDARY vm={} mixed=1 batch={} publication_tick={} gpu_start_tick={} gpu_end_tick={} observed_tick={} counter_hz=24000000 valid={}\n",
                vm,batch.entries.len(),batch.publication_tick,start,end,observed_tick,u32::from(valid));
            self.log_batch_milestones(batch,render_span.0,render_span.1,render_ns,stages[1]);
            // Render and compute have separate slot sequences in one mixed batch.
            let mut render_slot=0;
            let mut compute_slot=0;
            for (packet,next) in batch.entries.iter() {
                match packet.commands[*next] {
                    crate::m3::m3_submit::Command::Render{command:r,..}=>{
                        let NativeJob::Render(j)=&mut self.jobs[batch.index] else {return Err(EINVAL);};
                        let s=j.slot_stage_ns(0,mixed.renders,render_slot)?;
                        dev_info!(self.drm.as_ref(),"M3_PASS_SLOT vm={} mixed=1 slot={} batch={} vdm={:#x} width={} height={} samples={} ta_ns={} fragment_ns={} gap_ns={}\n",
                            vm,render_slot,mixed.renders,r.vdm_base,r.width,r.height,r.samples,s[0],s[1],s[2]);
                        render_slot+=1;
                    },
                    crate::m3::m3_submit::Command::Compute(c)=>{
                        let NativeJob::Compute(j)=&mut self.jobs[mixed.compute_index] else {return Err(EINVAL);};
                        let ns=j.slot_gpu_ns(compute_slot)?;
                        dev_info!(self.drm.as_ref(),"M3_COMPUTE_SLOT vm={} mixed=1 slot={} batch={} cdm={:#x} end={:#x} usc={:#x} gpu_ns={}\n",
                            vm,compute_slot,mixed.computes,c.base,c.end,c.usc_base,ns);
                        compute_slot+=1;
                    },
                }
            }
        }
        self.state.health.record_completion();
        self.render_batches[mixed.renders-1]+=1;
        self.pass_cost.record(batch.entries[0].0.vm.id(),render_ns/mixed.renders as u64);
        self.mixed_batches+=1;
        if (self.mixed_batches==1 || self.mixed_batches%128==0) && batch.measure {
            dev_info!(self.drm.as_ref(),"M3_MIXED_BATCH_RETIRED count={} commands={} render={} compute={} barriers={} prepare_ns={} active_ns={} render_gpu_ns={} compute_gpu_ns={} ta_ns={} fragment_ns={} gap_ns={} stamps=1 queues=1 events=3 idle=1\n",
                self.mixed_batches,batch.entries.len(),mixed.renders,mixed.computes,mixed.dependencies,
                batch.preparation_ns,batch.start.elapsed().as_nanos(),render_ns,compute_ns,stages[0],stages[1],stages[2]);
        }
        if self.active.is_empty() {
            self.gpu_pending=false;self.state.health.set_gpu_pending(false);
        }
        Ok(())
    }
    /// Check the active batch once. Ok(true): retired (its packets are signalled).
    fn poll_active(&mut self)->Result<bool> {
        let Some((index,measure,last_draw))=self.active.first().map(|b|(b.index,b.measure,b.last_draw)) else {return Ok(false);};
        let poll_start=measure.then(Instant::<Monotonic>::now);
        if !self.state.healthy() || self.config.drain(&self.drm).is_err() {
            self.fail_active(EIO);return Err(EIO);
        }
        if let Some(trigger) = self.config.take_recovery_trigger().unwrap_or(Some(EIO)) {
            if let Err(e) = self.recover_extended(trigger) {
                self.fail_active(e);return Err(e);
            }
            return Ok(true);
        }
        // With later batches in flight, the oldest retires once its own last draw's stamps
        // have arrived; the last one is also checked for exact queue, event and engine idle.
        if self.active.len()>1 {
            let done=match &mut self.jobs[index] {NativeJob::Render(j)=>j.complete_through(last_draw),_=>Err(EINVAL)};
            match done {
                Ok(true)=>{
                    let batch=self.active.remove(0).map_err(|_|EIO)?;
                    if let Err(e)=self.retire(&batch) {
                        self.capture_fault(e);Self::finish_all(&batch.entries,Err(e));
                        self.fail_active(e);return Err(e);
                    }
                    self.retire_packets(&batch.entries);
                    return Ok(true);
                }
                Ok(false)=>{
                    let (expired,previous)=self.active.first().map(|b|(b.start.elapsed()>=Delta::from_secs(policy::batch_deadline_secs(b.entries.len())),b.previous_events)).ok_or(EIO)?;
                    if expired {
                        dev_err!(self.drm.as_ref(),"M3 pipelined completion events={} previous={}\n",self.config.completed_events,previous);
                        if self.config.recovery_phase() == Ok(1) {
                            if let Err(e) = self.recover_extended(ETIMEDOUT) {
                                self.fail_active(e);return Err(e);
                            }
                            return Ok(true);
                        }
                        self.fail_active(ETIMEDOUT);return Err(ETIMEDOUT);
                    }
                    return Ok(false);
                }
                Err(e)=>{self.fail_active(e);return Err(e);}
            }
        }
        let secondary=self.active.first().and_then(|b|b.mixed.as_ref().map(|m|m.compute_index));
        let completion=(||->Result<bool> {
            let primary=self.jobs[index].complete()?;
            let other=match secondary {Some(i)=>self.jobs[i].complete()?,None=>true};
            Ok(primary && other)
        })();
        let stamped=match completion {Ok(v)=>v,Err(e)=>{self.fail_active(e);return Err(e);}};
        if crate::debug::debug_enabled(crate::debug::DebugFlags::M3PassTiming) {
            let before=physical_counter();
            let parts=match &mut self.jobs[index] {
                NativeJob::Render(j)=>j.fragment_stamp_parts().ok(),
                _=>None,
            };
            let after=physical_counter();
            if let Some(parts)=parts {
                if let Some(batch)=self.active.first_mut() {
                    if batch.fragment_host_tick==0 {
                        if parts[0] {batch.fragment_host_tick=after;}
                        else {batch.fragment_host_pending_tick=before;}
                    }
                    if batch.fragment_fw_tick==0 {
                        if parts[1] {batch.fragment_fw_tick=after;}
                        else {batch.fragment_fw_pending_tick=before;}
                    }
                }
            }
        }
        let power_enabled=crate::m3::m3_params::active_power();
        if power_enabled {
            let since_last=self.active_power_last.map(|last|last.elapsed().as_nanos());
            if crate::m3::m3_active_power::due(power_enabled,self.device.soc().chip_id,
                                          stamped,self.active_power_samples,since_last) {
                self.active_power_last=Some(Instant::<Monotonic>::now());
                self.active_power_samples+=1;
                // Diagnostic read errors do not change job completion or recovery.
                if let Err(e)=self.config.log_active_power(&self.drm,&self.device,
                                                          self.active_power_samples) {
                    dev_info!(self.drm.as_ref(),"M3_ACTIVE_POWER sample={} unavailable={:?}\n",
                              self.active_power_samples,e);
                }
            }
        }
        let completion_parts=if measure && secondary.is_none() {
            match &mut self.jobs[index] {
                NativeJob::Render(j)=>Some(if stamped {[true;4]} else {
                    match j.completion_parts() {Ok(v)=>v,Err(e)=>{self.fail_active(e);return Err(e);}}
                }),
                _=>None,
            }
        } else {None};
        let completed=self.config.completed_events;
        let (evented,expired,previous)={
            let batch=self.active.first_mut().ok_or(EIO)?;
            let evented=completed>=batch.previous_events+batch.expected_events;
            if batch.measure {
                let at=batch.start.elapsed().as_nanos();
                if stamped && batch.stamp_ns<0 {batch.stamp_ns=at;}
                if let Some(parts)=completion_parts {
                    for (part,done) in parts.iter().enumerate() {
                        if *done && batch.completion_ns[part]<0 {batch.completion_ns[part]=at;}
                    }
                }
                if completed>batch.previous_events && batch.first_event_ns<0 {batch.first_event_ns=at;}
                if evented && batch.events_ns<0 {batch.events_ns=at;}
            }
            if let Some(t)=poll_start {batch.polling_ns+=t.elapsed().as_nanos();batch.polls+=1;}
            (evented,batch.start.elapsed()>=Delta::from_secs(policy::batch_deadline_secs(batch.entries.len())),batch.previous_events)
        };
        if stamped && evented {
            let retire_mmio=crate::m3::m3_params::retire_mmio(self.device.soc());
            match self.device.check_idle_parts(
                retire_mmio&crate::m3::m3_params::RETIRE_MMIO_BUSY!=0,
                retire_mmio&crate::m3::m3_params::RETIRE_MMIO_FAULTS!=0) {
                Ok(())=>match self.config.pipes_idle() {
                    Ok(true)=>{
                        if crate::debug::debug_enabled(crate::debug::DebugFlags::M3PassTiming) {
                            let tick=physical_counter();
                            if let Some(batch)=self.active.first_mut() {batch.pipes_idle_tick=tick;}
                        }
                        if retire_mmio&crate::m3::m3_params::RETIRE_MMIO_PSTATE!=0 {
                            if let Err(e)=self.config.check_pstate(&self.drm,&self.device,"after a job") {
                                if crate::m3::t8122_start::is_t8122(self.device.soc()) {
                                    crate::m3::t8122_start::cap_violated_verdict(self.drm.as_ref().as_ref(),e);
                                    self.t8122_verdict=true;
                                }
                                self.fail_active(e);return Err(e);
                            }
                        }
                        // Stamps, both queue indices, required events,
                        // firmware health, engines and pipes are verified.
                        let batch=self.active.remove(0).map_err(|_|EIO)?;
                        if let Err(e)=self.retire(&batch) {
                            self.capture_fault(e);
                            Self::finish_all(&batch.entries,Err(e));
                            self.fail_pending(e);
                            return Err(e);
                        }
                        // Signal every packet whose last command was in this batch. A packet
                        // that continues with other commands is still at the front of `pending`.
                        self.retire_packets(&batch.entries);
                        return Ok(true);
                    },
                    Ok(false)=>{}, // Firmware must consume every submitted queue message.
                    Err(e)=>{self.fail_active(e);return Err(e);}
                },
                Err(e) if e==EBUSY=>{}, // Retirement can trail the event.
                Err(e)=>{self.fail_active(e);return Err(e);}
            }
        }
        if expired {
            dev_err!(self.drm.as_ref(),"M3 completion events={} previous={}\n",completed,previous);
            if self.config.recovery_phase() == Ok(1) {
                if let Err(e) = self.recover_extended(ETIMEDOUT) {
                    self.fail_active(e);return Err(e);
                }
                return Ok(true);
            }
            self.fail_active(ETIMEDOUT);return Err(ETIMEDOUT);
        }
        Ok(false)
    }
    fn log_batch_milestones(&self,batch:&Batch,render_start:u64,render_end:u64,
        render_gpu_ns:u64,fragment_sum_ns:u64) {
        dev_info!(self.drm.as_ref(),"M3_BATCH_MILESTONE vm={} publication_tick={} draw={} mixed={} render_start_tick={} render_end_tick={} render_gpu_ns={} fragment_sum_ns={} fragment_host_tick={} fragment_fw_tick={} fragment_host_pending_tick={} fragment_fw_pending_tick={} pipes_idle_tick={} counter_hz=24000000\n",
            batch.entries[0].0.vm.id(),batch.publication_tick,batch.last_draw,u32::from(batch.mixed.is_some()),
            render_start,render_end,render_gpu_ns,fragment_sum_ns,batch.fragment_host_tick,batch.fragment_fw_tick,
            batch.fragment_host_pending_tick,batch.fragment_fw_pending_tick,batch.pipes_idle_tick);
        for (packet,command) in batch.entries.iter() {
            dev_info!(self.drm.as_ref(),"M3_BATCH_PACKET vm={} publication_tick={} packet={:#x} command={}\n",
                packet.vm.id(),batch.publication_tick,packet.profile_id(),command);
        }
    }
    /// Bookkeeping for a retired batch, then signal its completed packets.
    fn retire(&mut self,batch:&Batch)->Result {
        if let Some(mixed)=&batch.mixed {return self.retire_mixed(batch,mixed);}
        let retire_start=batch.measure.then(Instant::<Monotonic>::now);
        let index=batch.index;let batch_count=batch.entries.len();let control=batch.first;
        self.state.health.record_completion();
        if self.active.is_empty() {
            match &mut self.jobs[index] {
                NativeJob::Compute(j)=>j.progress(&self.drm)?,
                NativeJob::Render(j)=>j.progress(&self.drm)?,
            }
        }
        let retired_counter_ns=if batch.measure {physical_counter() as i64 * 1000 / 24} else {0};
        let ticks=match &mut self.jobs[index] {
            NativeJob::Render(j) if batch.measure=>Some(j.gpu_ticks(batch.base,batch_count)?),
            _=>None,
        };
        let stages=match &mut self.jobs[index] {
            NativeJob::Render(j)=>j.stage_ns(batch.base,batch_count)?,
            _=>[0;3],
        };
        let (kind,gpu_ns)=match &mut self.jobs[index] {
            NativeJob::Compute(j)=>(1,j.gpu_ns()?),
            NativeJob::Render(j)=>(0,j.gpu_ns(batch.base,batch_count)?),
        };
        if kind==0 {
            self.render_batches[batch_count-1]+=1;
            if batch.measure && batch.coalesced_stamps>0 && self.coalesced_render_stamps==0 {
                if let NativeJob::Render(j)=&mut self.jobs[index] {
                    let masks=j.stamp_flush_masks(batch.base,batch_count)?;
                    dev_info!(self.drm.as_ref(),"M3_RENDER_STAMP_FLUSH vm={} batch={} ta_mask={:#x} fs_mask={:#x} coalesced={}\n",
                        batch.entries[0].0.vm.id(),batch_count,masks[0],masks[1],batch.coalesced_stamps);
                }
            }
            self.coalesced_render_stamps+=batch.coalesced_stamps;
            let vm=batch.entries[0].0.vm.id();
            self.pass_cost.record(vm,gpu_ns/batch_count as u64);
            self.render_initialized=true;
        } else {
            self.compute_cost.record(batch.entries[0].0.vm.id(),gpu_ns/batch_count as u64);
        }
        if crate::debug::debug_enabled(crate::debug::DebugFlags::M3PassTiming) {
            let observed_tick=physical_counter();
            let (cs,span)=match (&mut self.jobs[index],control) {
                (NativeJob::Compute(j),crate::m3::m3_submit::Command::Compute(c))=>(c.base,j.batch_gpu_span()?),
                (NativeJob::Render(j),crate::m3::m3_submit::Command::Render{command:r,..})=>{let (a,b)=j.gpu_ticks(batch.base,batch_count)?;(r.vdm_base,[a,b])},
                _=>return Err(EINVAL),
            };
            let valid=batch.publication_tick!=0 && span[0]>=batch.publication_tick && span[1]>=span[0] && observed_tick>=span[1];
            dev_info!(self.drm.as_ref(),"M3_BATCH_BOUNDARY vm={} cs={:#x} batch={} publication_tick={} gpu_start_tick={} gpu_end_tick={} observed_tick={} counter_hz=24000000 valid={}\n",
                batch.entries[0].0.vm.id(),cs,batch_count,batch.publication_tick,span[0],span[1],observed_tick,u32::from(valid));
            self.log_batch_milestones(batch,
                if kind==0 {span[0]} else {0},if kind==0 {span[1]} else {0},
                if kind==0 {gpu_ns} else {0},stages[1]);
            if let NativeJob::Compute(j)=&mut self.jobs[index] {
                for (slot,(p,next)) in batch.entries.iter().enumerate() {
                    let crate::m3::m3_submit::Command::Compute(c)=p.commands[*next] else {return Err(EINVAL);};
                    let ns=j.slot_gpu_ns(slot)?;
                    dev_info!(self.drm.as_ref(),"M3_COMPUTE_SLOT vm={} slot={} batch={} cdm={:#x} end={:#x} usc={:#x} gpu_ns={}\n",p.vm.id(),slot,batch_count,c.base,c.end,c.usc_base,ns);
                }
            }
            if let NativeJob::Render(j)=&mut self.jobs[index] {
                for (slot,(p,next)) in batch.entries.iter().enumerate() {
                    let crate::m3::m3_submit::Command::Render{command:r,..}=p.commands[*next] else {return Err(EINVAL);};
                    let s=j.slot_stage_ns(batch.base,batch_count,slot)?;
                    dev_info!(self.drm.as_ref(),"M3_PASS_SLOT vm={} slot={} batch={} vdm={:#x} width={} height={} samples={} ta_ns={} fragment_ns={} gap_ns={}\n",p.vm.id(),slot,batch_count,r.vdm_base,r.width,r.height,r.samples,s[0],s[1],s[2]);
                }
            }
        }
        let preparation_ns=batch.preparation_ns;
        let active_ns=batch.start.elapsed().as_nanos();
        self.state.health.timing.record(kind==0, batch_count as u64,
            preparation_ns, active_ns, gpu_ns, stages);
        let retirement_ns=retire_start.map_or(0,|t|t.elapsed().as_nanos());
        if batch.measure {
            if let crate::m3::m3_submit::Command::Render {command:r,..}=control {
                if batch_count>1 {self.geometry_overflow+=1;} else {
                if let Some(g)=self.geometry.iter_mut().find(|g|
                    g.count==0 || (g.width==r.width && g.height==r.height && g.samples==r.samples)) {
                    g.width=r.width;g.height=r.height;g.samples=r.samples;
                    g.count+=1;g.prepare_ns+=preparation_ns;g.active_ns+=active_ns;
                    g.gpu_ns+=gpu_ns;g.tiling_ns+=stages[0];g.fragment_ns+=stages[1];
                    g.max_fragment_ns=g.max_fragment_ns.max(stages[1]);
                    g.polling_ns+=batch.polling_ns;g.retirement_ns+=retirement_ns;
                    g.polls+=batch.polls;
                    g.stamp_ns+=batch.stamp_ns;g.first_event_ns+=batch.first_event_ns;g.events_ns+=batch.events_ns;
                    for (total,observed) in g.completion_ns.iter_mut().zip(batch.completion_ns) {*total+=observed;}
                    if let Some((ta,fe))=ticks {
                        g.pickup_ns+=(ta as i64)*1000/24-batch.doorbell_counter_ns;
                        g.tail_ns+=retired_counter_ns-(fe as i64)*1000/24;
                    }
                } else {
                    self.geometry_overflow+=1;
                }
                }
            }
        }
        if crate::debug::debug_enabled(crate::debug::DebugFlags::SubmitTiming) {
            match control {
                crate::m3::m3_submit::Command::Render {command:r,..}=>
                    dev_info!(self.drm.as_ref(),"M3_PASS kind=render batch={} vdm={:#x} width={} height={} samples={} prepare_ns={} active_ns={} gpu_ns={} ta_ns={} fragment_ns={} gap_ns={}\n",batch_count,r.vdm_base,r.width,r.height,r.samples,preparation_ns,active_ns,gpu_ns,stages[0],stages[1],stages[2]),
                crate::m3::m3_submit::Command::Compute(_)=>
                    dev_info!(self.drm.as_ref(),"M3_PASS kind=compute prepare_ns={} active_ns={} gpu_ns={}\n",preparation_ns,active_ns,gpu_ns),
            }
        }
        let t=&mut self.timing[kind];
        t[0]+=1;t[1]+=preparation_ns;t[2]+=active_ns;t[3]+=gpu_ns as i64;
        for i in 0..3 {t[4+i]+=stages[i] as i64;}
        // Running totals are in debugfs `timing`; the periodic line is a SubmitTiming diagnostic.
        if t[0]==1 && crate::m3::t8122_start::is_t8122(self.device.soc()) {
            let span=match &mut self.jobs[index] {
                NativeJob::Compute(j)=>j.batch_gpu_span().ok(),
                NativeJob::Render(j)=>j.gpu_ticks(batch.base,batch_count).ok().map(|(a,b)|[a,b]),
            };
            crate::m3::t8122_start::job_completed_verdict(self.drm.as_ref().as_ref(),kind,gpu_ns,span);
        }
        if t[0]%128==0 && crate::debug::debug_enabled(crate::debug::DebugFlags::SubmitTiming) {
            dev_info!(self.drm.as_ref(),"M3_TIMING kind={} count={} prepare_ns={} active_ns={} gpu_ns={} ta_ns={} fragment_ns={} gap_ns={} ordinal={}\n",kind,t[0],t[1],t[2],t[3],t[4],t[5],t[6],
                match &self.jobs[index] {NativeJob::Render(j)=>j.ordinal(),NativeJob::Compute(j)=>j.ordinal()});
        }
        if kind==0 && t[0]%512==0 &&
            crate::debug::debug_enabled(crate::debug::DebugFlags::M3SubmitSummary) {
            let early=match &self.jobs[index] {NativeJob::Render(j)=>j.early_count(),_=>0};
            dev_info!(self.drm.as_ref(),"M3_ORDERED_BATCHES depths={:?} early={} packets={} coalesced_stamps={}\n", self.render_batches,early,self.coalesced_packets,self.coalesced_render_stamps);
            let now=<Monotonic as kernel::time::ClockSource>::ktime_get();
            dev_info!(self.drm.as_ref(),"M3_GEOMETRY_BATCH ns={} render_count={} overflow={}\n",
                now,t[0],self.geometry_overflow);
            self.geometry_overflow=0;
            for g in &mut self.geometry {
                if g.count==0 {continue;}
                dev_info!(self.drm.as_ref(),"M3_GEOMETRY ns={} width={} height={} samples={} count={} prepare_ns={} active_ns={} gpu_ns={} tiling_ns={} fragment_ns={} max_fragment_ns={} polling_ns={} retirement_ns={} sleeping_ns={} polls={} stamp_ns={} first_event_ns={} events_ns={} pickup_ns={} tail_ns={} gpu_stamp_ns={} fw_stamp_ns={} queue_done_ns={} queue_read_ns={}\n",
                    now,g.width,g.height,g.samples,g.count,g.prepare_ns,g.active_ns,g.gpu_ns,g.tiling_ns,g.fragment_ns,g.max_fragment_ns,g.polling_ns,g.retirement_ns,g.sleeping_ns,g.polls,g.stamp_ns,g.first_event_ns,g.events_ns,g.pickup_ns,g.tail_ns,g.completion_ns[0],g.completion_ns[1],g.completion_ns[2],g.completion_ns[3]);
                *g=GeometryTiming::default();
            }
        }
        if self.active.is_empty() {
            self.gpu_pending = false;
            self.state.health.set_gpu_pending(false);
        }
        for pair in batch.entries.windows(2) {
            if !Arc::ptr_eq(&pair[0].0,&pair[1].0) {self.coalesced_packets+=1;}
        }
        Ok(())
    }
}
// Keep the large graph on the heap: returning and moving it through probe,
// Registration and Mutex initialization otherwise duplicates it on the bounded
// kernel stack. ManuallyDrop retains the whole allocation on failed ASC stop.
pub(crate) struct Runtime { inner: ManuallyDrop<KBox<Inner>> }
/// Claimed before this boot's first ASC start.
static FIRMWARE_START: policy::StartLatch = policy::StartLatch::new();
/// Takes a module reference, unless the module is already being removed.
#[cfg(CONFIG_MODULE_UNLOAD)]
fn pin_module() -> bool {
    // SAFETY: THIS_MODULE is this module, whose code is running; try_module_get fails once
    // removal has begun instead of reviving the reference count.
    unsafe { kernel::bindings::try_module_get(kernel::module::this_module::<crate::LocalModule>().as_ptr()) }
}
/// Without module unloading there is no removal to race.
#[cfg(not(CONFIG_MODULE_UNLOAD))]
fn pin_module() -> bool { true }
/// Drops a reference [`pin_module`] took.
#[cfg(CONFIG_MODULE_UNLOAD)]
fn unpin_module() {
    // SAFETY: called only to drop a reference pin_module took.
    unsafe { kernel::bindings::module_put(kernel::module::this_module::<crate::LocalModule>().as_ptr()) };
}
#[cfg(not(CONFIG_MODULE_UNLOAD))]
fn unpin_module() {}
impl Runtime {
    #[inline(never)]
    pub(crate) fn new(pdev: &platform::Device<Core<'_>>, drm: &driver::AsahiDrmDevice, device: Device, contents: crate::m3::m3_adt_config::Contents) -> Result<Self> {
        // On an armed T8122, name a setup failure before the GPU coprocessor is started (RTKit
        // state, mailbox transport, the DRM device). Captured as a Copy bool so the closure does
        // not borrow `device`, which is moved into Inner below.
        let t8122 = crate::m3::t8122_start::is_t8122(device.soc());
        let coproc_refused = |e: &Error| {
            if t8122 { crate::m3::t8122_start::coproc_setup_refused(pdev.as_ref(), *e); }
        };
        device.require_stopped(pdev).inspect_err(coproc_refused)?;
        // Reserve before starting ASC. ENOMEM must not drop firmware owners
        // while the coprocessor may still access them. Writing the completed
        // graph into this allocation is infallible.
        let owner = KBox::<Inner>::new_uninit(GFP_KERNEL)?;
        let drm: driver::AsahiDevRef = drm.into();
        let state = m3_rtkit::State::new(pdev, drm.clone(), device.firmware().resources.regions[5]).inspect_err(coproc_refused)?;
        let mut transport = rtkit::RtKit::new(pdev.as_ref(), None, 0, state.clone()).inspect_err(coproc_refused)?;
        if crate::m3::m3_adt_config::stop_before_asc(pdev.as_ref()) {
            return Err(ENODEV);
        }
        // A second start (unbind and rebind, a module reload, a retry after a failed start)
        // would set RUN while TTBAT context 0 still names the freed root of this one. An ordinary
        // (not forced) unload is blocked once the latch is claimed, so a reload can't forget it.
        // The pin comes first: a later probe can race an ordinary rmmod, and once removal has
        // begun nothing starts.
        match policy::claim_start(&FIRMWARE_START, pin_module, unpin_module) {
            Ok(()) => {}
            Err(policy::StartRefusal::Removing) => {
                dev_err!(pdev.as_ref(), "M3: the module is being removed; GPU not started\n");
                return Err(ENODEV);
            }
            Err(policy::StartRefusal::AlreadyStarted) => {
                dev_err!(pdev.as_ref(), "M3: the GPU firmware already started once this boot and can't start again; reboot to start the GPU\n");
                return Err(EBUSY);
            }
        }
        // Whether the coprocessor runs and offers its endpoints, for the T8122 verdict.
        let mut started=false;
        // The adopted UAT and its window live outside the closure: once TTBAT context 0 names
        // the kernel-owned lower root, a failure must not free those tables before ASC stops.
        let mut adopted=None;
        let prepared=(|| -> Result<_> {
            device.start_asc(pdev)?;
            Pin::new(&mut transport).wake()?;
            if !state.healthy() || !Pin::new(&transport).is_running() {return Err(EIO);}
            for ep in [0x20,0x21] {
                if !Pin::new(&mut transport).has_endpoint(ep) {return Err(ENODEV);}
                Pin::new(&mut transport).start_endpoint(ep)?;
            }
            started=true;
            // The firmware's UAT, adopted as the G15 backend adopts it on 7.2: the handoff and
            // TTBAT of the admitted reservations, the firmware kernel root (`pagetables`) as
            // every context's upper half, and the host window (root entry 2) through the
            // shared L2. The RTKit is awake and no initdata or GPU job has been published.
            let (uat,window)=adopted.insert(adopt_uat(&drm,device.soc(),&device.firmware().resources,device.firmware().profile())?);
            let config=Config::new(&drm,uat,device.firmware(),&contents)?;
            // Link every kernel table the configuration created before the firmware sees an
            // address in it, then drop any translation cached before they existed.
            window.sync_all(uat)?;
            crate::mem::sync();crate::mem::tlbi_all();crate::mem::sync();
            Ok(config)
        })();
        let (uat,window,config)=match (prepared,adopted.take()) {
            (Ok(config),Some((uat,window)))=>(uat,window,config),
            (prepared,adopted)=>{
                let e=prepared.err().unwrap_or(EINVAL);
                crate::m3::t8122_start::prepare_verdict(pdev.as_ref(),device.soc(),started,e);
                state.health.mark_failed();
                if device.stop_asc().is_err() {
                    // Without module unloading, the C helper is an unbound no-op.
                    #[cfg(CONFIG_MODULE_UNLOAD)]
                    unsafe {kernel::bindings::__module_get(kernel::module::this_module::<crate::LocalModule>().as_ptr())};
                    core::mem::forget(transport);core::mem::forget(state);
                    core::mem::forget(adopted);
                    core::mem::forget(drm);core::mem::forget(device);
                } else {
                    // ASC has stopped: the firmware no longer walks the adopted tables.
                    drop(adopted);
                }
                return Err(e);
            }
        };
        Ok(Self { inner: ManuallyDrop::new(owner.write(Inner { transport, state, config, uat, window, drm, device,
            jobs:KVec::new(),packets:KVec::new(),pending:KVec::new(),active:KVec::new(),
            quarantined_packets:KVec::new(),quarantine_budget:crate::m3::m3_recovery::QuarantineBudget::new(crate::m3::m3_recovery::QUARANTINE_LIMIT),
            recovery_window_ns:0,recovery_window_count:0,recoveries:0,
            gpu_pending:false,active_power_last:None,active_power_samples:0,fault_captured:false,timing:[[0;7];2],render_batches:[0;crate::m3::m3_pass_layout::SLOTS],
            geometry:[GeometryTiming::default();32],geometry_overflow:0,coalesced_packets:0,coalesced_render_stamps:0,mixed_batches:0,pass_cost:policy::PassCosts::default(),compute_cost:policy::PassCosts::default(),render_initialized:false,asleep:false,sleep_held:false,t8122_verdict:false,solo_next:false,
            boot_step:crate::m3::t8122_start::BootStep::Publish })) })
    }
    pub(crate) fn drm(&self) -> driver::AsahiDevRef { self.inner.drm.clone() }
    pub(crate) fn health(&self) -> Arc<m3_rtkit::Health> { self.inner.state.health.clone() }
    /// The RTKit callbacks' state, which owns the completion worker.
    pub(crate) fn rtkit_state(&self) -> Arc<m3_rtkit::State> { self.inner.state.clone() }
    pub(crate) fn freq_table(&self) -> crate::stats_m3::FreqTable { self.inner.config.freq_table() }
    pub(crate) fn read_qualified_stats(&mut self) -> crate::g17::telemetry::Readout {
        let inner: &mut Inner = &mut *self.inner;
        let now_ns = <Monotonic as kernel::time::ClockSource>::ktime_get() as u64;
        if inner.asleep {
            return inner.config.read_asleep_stats(now_ns);
        }
        let healthy = !inner.fault_captured && inner.state.healthy();
        inner.config.read_qualified_stats(&inner.device, healthy, now_ns)
    }
    pub(crate) fn suspend_stats(&mut self, suspended: bool) {
        let inner: &mut Inner = &mut *self.inner;
        // After an aborted deep sleep (`CompleteAction::Hold`), firmware stays
        // stopped until the next real deep-sleep wake even after `PM_POST_SUSPEND`.
        let suspended = suspended || inner.sleep_held;
        let live = !inner.fault_captured && inner.state.healthy() && !inner.asleep;
        if live {
            let now_ns = <Monotonic as kernel::time::ClockSource>::ktime_get() as u64;
            inner.config.stats_boundary(suspended, now_ns);
        } else {
            inner.config.suspend_stats(suspended);
        }
    }
    pub(crate) fn new_vm(&mut self, id: u64, range: core::ops::Range<u64>) -> Result<mmu::Vm> {
        use crate::util::RangeExt;
        let reserved_range=0x70_0000_0000..0x80_0000_0000;
        if range.overlaps(reserved_range.clone()) {return Err(EINVAL);}
        if self.inner.gpu_pending { self.inner.state.events.record_cpu_preparation(); }
        // Status and job lifetime tracking: deferred unmaps while accepted work runs
        // (7.1.12's M3 VM job lifetime, the shared `mmu::lifetime` on 7.2).
        let vm=self.inner.uat.new_vm(id, range)?.with_tracked_status()?;
        let mut reserved=KVec::new();reserved.push(reserved_range,GFP_KERNEL)?;reserved.push(0x100_8000_0000..0x101_0000_0000,GFP_KERNEL)?;reserved.push(0x10_0000_0000..0x10_0800_0000,GFP_KERNEL)?;reserved.push(0x10_7400_0000..0x10_7402_8000,GFP_KERNEL)?;
        let mappings = self.inner.config.global_table_views(&vm)?;
        vm.install_driver_mappings(mappings,reserved)?;
        Ok(vm)
    }
    pub(crate) fn map_timestamp(&mut self,mut bo:crate::gem::ObjectRef,range:core::ops::Range<usize>)->Result<mmu::KernelMapping> {
        if self.inner.gpu_pending { self.inner.state.events.record_cpu_preparation(); }
        let mapping=bo.map_range_into_range(self.inner.uat.kernel_vm(),range,crate::m3::agx_memory::TIMESTAMP_RANGE,
            mmu::UAT_PGSZ as u64,mmu::PROT_FW_SHARED_RW,false)?;
        // A job of an overlapping batch can reach the firmware without a new publication:
        // link a new leaf table now, not only at the next batch.
        let inner: &mut Inner=&mut self.inner;
        inner.window.sync_all(&inner.uat)?;
        Ok(mapping)
    }
    /// Queue a packet and return its fence at once. The scheduler can hand over further
    /// ready jobs up to its credit limit while the GPU runs. Only the completion worker
    /// publishes: it coalesces render commands of one VM and urgency, and may keep bounded
    /// same-VM batches in flight after InitBM retirement. VM/engine changes wait for full
    /// retirement. A burst can therefore share a firmware round trip across packets.
    pub(crate) fn submit(shared:&crate::m3::m3_drm::Shared,packet:Arc<crate::m3::m3_submit::Packet>)->Result {
        crate::debug::update_debug_flags();
        let mut guard=shared.lock();
        let inner=&mut *Option::as_mut(&mut *guard).ok_or(ENODEV)?.inner;
        if !inner.state.healthy() {return Err(EIO);}
        if inner.sleep_held {return Err(EAGAIN);}
        if vm_failed(&packet) {return Err(EIO);}
        if packet.commands.len()>256 {
            pr_err!("M3 submit limit: commands={} maximum=256\n",packet.commands.len());
            return Err(E2BIG);
        }
        // Higher urgency first, FIFO within one urgency, including unfinished packets.
        // More urgent work can overtake a continuation between retired batches.
        // Packets of one queue share an urgency, so their order is kept.
        let urgency=packet.urgency;
        let at=policy::pending_position(inner.pending.iter().map(|(p,_)|p.urgency),urgency);
        if inner.pending.len()>=policy::MAX_PACKETS {return Err(EBUSY);}
        inner.pending.reserve(1,GFP_KERNEL)?;
        inner.pending.insert_within_capacity(at,(packet,0)).map_err(|_|ENOMEM)?;
        let state=inner.state.clone();
        drop(guard);
        crate::m3::m3_completion::queue(&state);
        Ok(())
    }
    /// Withdraw a packet's unpublished remainder on cancellation or timeout. Its active
    /// commands remain owned until retirement; error signaling cannot release a DMA guard.
    pub(crate) fn withdraw(shared:&crate::m3::m3_drm::Shared,packet:&Arc<crate::m3::m3_submit::Packet>)->bool {
        let mut guard=shared.lock();
        let Some(runtime)=Option::as_mut(&mut *guard) else {return false;};
        let inner: &mut Inner=&mut runtime.inner;
        let removed=inner.pending.iter().position(|(p,_)|Arc::ptr_eq(p,packet))
            .is_some_and(|i|inner.pending.remove(i).is_ok());
        if !inner.packet_active(packet) && !inner.fault_captured {packet.release_guard();}
        removed
    }
    pub(crate) fn completion_wait(&self) -> Arc<m3_rtkit::EventWait> { self.inner.state.events.clone() }
    pub(crate) fn events(&self)->Arc<m3_rtkit::EventWait> {self.inner.state.events.clone()}
    /// One completion-worker step: retire the active batch if it has completed, then publish
    /// the next one. The worker drops the runtime lock between steps.
    pub(crate) fn service_job(&mut self)->Service {
        let chip=self.inner.device.soc().chip_id;
        if self.inner.asleep && self.inner.active.is_empty() {
            let _=self.inner.config.performance_request(chip,false);
            return Service::Idle;
        }
        let busy=self.inner.state.healthy() &&
            (!self.inner.active.is_empty() || !self.inner.pending.is_empty());
        if let Err(error)=self.inner.config.performance_request(chip,busy) {
            self.inner.fail_active(error);
            return Service::Idle;
        }
        let result=self.service_job_inner();
        if matches!(result,Service::Idle) || !self.inner.state.healthy() ||
            (self.inner.active.is_empty() && self.inner.pending.is_empty()) {
            let _=self.inner.config.performance_request(chip,false);
        }
        result
    }

    pub(crate) fn completion(&self) -> Option<Arc<crate::m3::m3_completion::Completion>> {
        self.inner.state.completion.as_ref().cloned()
    }

    pub(crate) fn completion_paused(&self) -> bool {
        self.inner.state.completion_paused()
    }

    pub(crate) fn set_completion_paused(&self, paused: bool) {
        self.inner.state.set_completion_paused(paused);
    }

    pub(crate) fn sleep_hold(&mut self) -> Result {
        if self.inner.fault_captured || !self.inner.state.healthy() {
            return Err(EIO);
        }
        self.inner.asleep = true;
        Ok(())
    }

    pub(crate) fn sleep_unhold(&mut self) {
        self.inner.asleep = false;
        self.inner.sleep_held = false;
        self.inner.state.set_completion_paused(false);
        crate::m3::m3_completion::queue(&self.inner.state);
    }

    /// Holds submission closed after an aborted deep sleep stopped the firmware. Fails any
    /// queued unpublished packets with `EAGAIN` (non-fatal to client VMs) without marking the
    /// GPU unhealthy, so the next real deep sleep can finish stopping and restart the firmware.
    pub(crate) fn sleep_hold_until_deep_sleep(&mut self) {
        self.inner.asleep = true;
        self.inner.sleep_held = true;
        self.inner.config.suspend_stats(true);
        for (packet, _) in self.inner.pending.drain_all() {
            if policy::release_unpublished(packet.may_be_published()) {
                packet.release_guard();
            }
            packet.fail_packet(EAGAIN);
        }
    }

    pub(crate) fn sleep_is_quiet(&mut self) -> Result<bool> {
        let inner: &mut Inner = &mut *self.inner;
        if inner.fault_captured || !inner.state.healthy() {
            return Err(EIO);
        }
        if !inner.active.is_empty() {
            return Ok(false);
        }
        inner.config.drain(&inner.drm)?;
        if let Some(error) = inner.config.take_recovery_trigger()? {
            inner.capture_fault(error);
            inner.fail_pending(EIO);
            return Err(EIO);
        }
        if inner.device.firmware().profile() == super::m3_profile::Profile::Extended {
            if inner.config.recovery_phase()? != 0 {
                return Ok(false);
            }
        }
        if !inner.device.asc_running()? {
            return Err(EIO);
        }
        Ok(true)
    }

    pub(crate) fn sleep_rtkit_raw(&self) -> *mut kernel::bindings::apple_rtkit {
        self.inner.transport.as_raw()
    }

    pub(crate) fn sleep_drop_perf(&mut self) {
        let chip = self.inner.device.soc().chip_id;
        let _ = self.inner.config.performance_request(chip, false);
    }

    /// Brings firmware back after a commit-time deep-sleep stop.
    pub(crate) fn sleep_warm_restart(&mut self) -> Result {
        let inner: &mut Inner = &mut *self.inner;
        inner.device.restore_sgx_setup().inspect_err(|e| {
            dev_err!(inner.drm.as_ref(), "M3 GPU: restore_sgx_setup failed: {:?}\n", e);
        })?;
        Pin::new(&mut inner.transport).warm_restart().inspect_err(|e| {
            dev_err!(inner.drm.as_ref(), "M3 GPU: warm_restart failed: {:?}\n", e);
        })?;
        if let Ok((ctrl, status)) = inner.device.asc_regs() {
            dev_info!(
                inner.drm.as_ref(),
                "M3 GPU: ASC before restart: ctrl={:#x} status={:#x}\n",
                ctrl,
                status
            );
        }
        inner.device.restart_asc().inspect_err(|e| {
            dev_err!(inner.drm.as_ref(), "M3 GPU: restart_asc failed: {:?}\n", e);
        })?;
        Pin::new(&mut inner.transport).boot().inspect_err(|e| {
            dev_err!(inner.drm.as_ref(), "M3 GPU: RTKit boot after warm restart failed: {:?}\n", e);
        })?;
        inner.config.reset_recovery_gen();
        let healthy = inner.state.healthy();
        let running = Pin::new(&inner.transport).is_running();
        if !healthy || !running {
            dev_err!(
                inner.drm.as_ref(),
                "M3 GPU: post-restart state unhealthy (healthy={} running={})\n",
                healthy,
                running
            );
            return Err(EIO);
        }
        Ok(())
    }

    pub(crate) fn sleep_fail(&mut self, error: Error) {
        self.inner.asleep = false;
        self.inner.sleep_held = false;
        self.inner.state.set_completion_paused(false);
        self.inner.state.health.mark_failed();
        self.inner.fail_active(error);
        self.inner.fail_pending(error);
    }
    fn service_job_inner(&mut self)->Service {
        let inner: &mut Inner=&mut *self.inner;
        if inner.active.is_empty() {
            if inner.fault_captured || !inner.state.healthy() {inner.fail_pending(EIO);return Service::Idle;}
            if let Err(error)=inner.config.drain(&inner.drm) {
                inner.capture_fault(error);inner.fail_pending(EIO);return Service::Idle;
            }
            if let Some(error) = inner.config.take_recovery_trigger().unwrap_or(Some(EIO)) {
                inner.capture_fault(error);inner.fail_pending(EIO);return Service::Idle;
            }
            return if inner.publish_next() {Service::Progress} else {Service::Idle};
        }
        let messages=inner.state.event_messages.load(Ordering::Acquire);
        match inner.poll_active() {
            Ok(true)=>{inner.publish_next();Service::Progress},
            Ok(false)=>if inner.publish_next() {Service::Progress} else {Service::Waiting(messages)},
            Err(_)=>{inner.fail_pending(EIO);Service::Idle},
        }
    }
    pub(crate) fn boot(&mut self, pdev: &platform::Device<Core<'_>>) -> Result {
        let is_t8122 = crate::m3::t8122_start::is_t8122(self.inner.device.soc());
        self.inner.boot_step = crate::m3::t8122_start::BootStep::Publish;
        let result = self.boot_inner(pdev);
        if let Err(error) = result {
            // On T8122, log the firmware readiness words on every boot failure, so the verdict's
            // "see M3 firmware readiness" always has a line to point at. The ready-wait timeout in
            // boot_inner already logs them (on every SoC, as in 12.0), so skip that case here.
            let logged = self.inner.boot_step == crate::m3::t8122_start::BootStep::AwaitReady
                && error == ETIMEDOUT;
            if is_t8122 && !logged {
                let inner: &mut Inner = &mut *self.inner;
                let _ = inner.config.log_ready(&inner.drm);
            }
            self.inner.capture_fault(error);
        }
        if is_t8122 {
            let accepted = result.is_ok() || self.inner.config.ready().unwrap_or(false);
            crate::m3::t8122_start::boot_verdict(pdev.as_ref(), self.inner.device.firmware().initdata_magic,
                self.inner.boot_step, accepted, self.inner.state.health.crashed(), result);
        }
        result
    }
    fn boot_inner(&mut self, pdev: &platform::Device<Core<'_>>) -> Result {
        use crate::m3::t8122_start::BootStep;
        if self.inner.device.firmware().profile() == super::m3_profile::Profile::Extended {
            return self.boot_extended(pdev);
        }
        let root = self.inner.config.root();
        dev_info!(pdev.as_ref(), "M3: publishing owned initdata {:#x}\n", root);
        self.inner.boot_step = BootStep::Publish;
        Pin::new(&mut self.inner.transport).send_message(0x20, 0x0081000000000000 | (root & ((1u64<<44)-1)))?;
        self.inner.boot_step = BootStep::DeviceControl;
        self.send_control(0x13)?;
        self.send_control(9)?;
        self.inner.boot_step = BootStep::AwaitReady;
        let start = Instant::<Monotonic>::now();
        while !self.inner.config.ready()? {
            if start.elapsed() >= Delta::from_secs(2) || !self.inner.state.healthy() {
                let inner: &mut Inner=&mut *self.inner;let _=inner.config.log_ready(&inner.drm);
                return Err(ETIMEDOUT);
            }
            fsleep(Delta::from_millis(1));
        }
        self.inner.boot_step = BootStep::PostReady;
        // Import the configured idle policy again after initial power-up.
        self.send_control(0x13)?;
        let inner: &mut Inner = &mut *self.inner;
        inner.config.drain(&inner.drm)?;
        inner.config.log_ready(&inner.drm)?;
        inner.config.check_pstate(&inner.drm, &inner.device, "after boot")?;
        inner.state.health.set_gpu_pending(false);
        dev_info!(pdev.as_ref(), "M3: firmware accepted owned initdata and device controls\n");
        Ok(())
    }
    fn boot_extended(&mut self, pdev: &platform::Device<Core<'_>>) -> Result {
        use super::m3_channel_format::Action;
        use crate::m3::t8122_start::BootStep;
        // The first control is pending when the root becomes visible. Its
        // retirement comes from InitData consumption, without a work kick.
        let first = self.inner.config.control_extended(Action::Initialize)?;
        self.inner.config.publish_io_table(pdev, self.inner.device.firmware())?;
        let root = self.inner.config.root();
        Pin::new(&mut self.inner.transport).send_message(0x20,
            0x0081_0000_0000_0000 | (root & ((1u64 << 44) - 1)))?;
        self.inner.boot_step = BootStep::AwaitReady;
        let deadline = Instant::<Monotonic>::now();
        while !self.inner.config.ready()? {
            let inner: &mut Inner = &mut *self.inner;
            inner.config.drain(&inner.drm)?;
            if let Some(error) = inner.config.take_recovery_trigger()? { return Err(error); }
            if !inner.state.healthy() { return Err(EIO); }
            if deadline.elapsed() >= Delta::from_secs(2) { return Err(ETIMEDOUT); }
            fsleep(Delta::from_millis(1));
        }
        self.retire_extended_control(first)?;
        self.inner.boot_step = BootStep::DeviceControl;
        // Each data master registers its two firmware engine classes.
        for ordinal in 0..super::m3_channel_format::ENGINE_CLASSES {
            let action = Action::Register { pipe: ordinal / 2, engine: ordinal % 2 + 1 };
            self.send_extended_control(action)?;
        }
        self.inner.boot_step = BootStep::PostReady;
        self.send_extended_control(Action::Idle { enabled: true })?;
        let inner: &mut Inner = &mut *self.inner;
        inner.config.check_pstate(&inner.drm, &inner.device, "after native boot")?;
        inner.config.log_ready(&inner.drm)?;
        inner.state.health.set_gpu_pending(false);
        dev_info!(pdev.as_ref(), "M3: extended firmware ready; native controllers and idle policy admitted\n");
        Ok(())
    }

    fn send_extended_control(&mut self, action: super::m3_channel_format::Action) -> Result {
        let cursor = self.inner.config.control_extended(action)?;
        Pin::new(&mut self.inner.transport).send_message(0x21, 0x0084_0000_0000_0011)?;
        self.retire_extended_control(cursor)
    }

    fn retire_extended_control(&mut self, expected: u32) -> Result {
        let deadline = Instant::<Monotonic>::now();
        loop {
            let inner: &mut Inner = &mut *self.inner;
            inner.config.drain(&inner.drm)?;
            if let Some(error) = inner.config.take_recovery_trigger()? { return Err(error); }
            if !inner.state.healthy() { return Err(EIO); }
            if inner.config.control_done(expected)? { return Ok(()); }
            if deadline.elapsed() >= Delta::from_secs(2) { return Err(ETIMEDOUT); }
            fsleep(Delta::from_millis(1));
        }
    }

    fn send_control(&mut self, opcode: u32) -> Result {
        let next = match self.inner.config.control(opcode) {
            Ok(next) => next,
            Err(error) => {
                dev_err!(self.inner.drm.as_ref(), "M3: device control {:#x} queue failed ({:?})\n", opcode, error);
                return Err(error);
            }
        };
        let send_start = Instant::<Monotonic>::now();
        if let Err(error) = Pin::new(&mut self.inner.transport).send_message(0x21, 0x0083000000000011) {
            dev_err!(self.inner.drm.as_ref(), "M3: device control {:#x} mailbox send failed ({:?}), elapsed_ns={}\n",
                opcode, error, send_start.elapsed().as_nanos());
            return Err(error);
        }
        let start = Instant::<Monotonic>::now();
        loop {
            let inner: &mut Inner = &mut *self.inner;
            inner.config.drain(&inner.drm)?;
            if !inner.state.healthy() { return Err(EIO); }
            if inner.config.control_done(next)? { return Ok(()); }
            if start.elapsed() >= Delta::from_secs(2) {
                dev_err!(self.inner.drm.as_ref(), "M3: device control {:#x} acknowledgement timed out, elapsed_ns={}\n",
                    opcode, start.elapsed().as_nanos());
                return Err(ETIMEDOUT);
            }
            fsleep(Delta::from_millis(1));
        }
    }
}
impl Drop for Runtime {
    fn drop(&mut self) {
        let chip=self.inner.device.soc().chip_id;
        let _=self.inner.config.performance_request(chip,false);
        self.inner.state.health.mark_failed();
        // Unpublished packets never reach the firmware; a published batch's packets stay
        // retained below if the GPU may still use them, but their fences must not hang.
        self.inner.fail_pending(ENODEV);
        for batch in self.inner.active.iter() {Inner::finish_all(&batch.entries,Err(ENODEV));}
        if policy::retain_runtime(self.inner.device.stop_asc().is_err(),self.inner.gpu_pending) {
            // SAFETY: a live module reference pins callbacks with retained DMA.
            #[cfg(CONFIG_MODULE_UNLOAD)]
            unsafe { kernel::bindings::__module_get(kernel::module::this_module::<crate::LocalModule>().as_ptr()) };
            return;
        }
        // SAFETY: no GPU command is pending and ASC is stopped. Field order
        // drains callbacks before dropping retained commands, UAT and power.
        unsafe { ManuallyDrop::drop(&mut self.inner) };
    }
}

/// Same scaling contract as G16's qualified publication profiler. AP counter
/// rates may differ between SoCs; firmware command timestamps use 24 MHz.
pub(crate) fn physical_counter() -> u64 {
    let tick: u64;
    let frequency: u64;
    // SAFETY: Read architectural counters only; no device state is modified.
    unsafe { core::arch::asm!("mrs {f}, cntfrq_el0", "mrs {t}, cntpct_el0",
        f = out(reg) frequency, t = out(reg) tick,
        options(nomem, nostack, preserves_flags)) };
    let frequency = frequency & 0xffff_ffff;
    if frequency == 0 { return 0; }
    (tick / frequency) * 24_000_000 + (tick % frequency) * 24_000_000 / frequency
}

/// Adopts the running firmware's UAT on `soc`: the `mmu::Uat` of the admitted reserved regions
/// (ttbs, pagetables, handoff, shared-l2) and the PPL exchange with its startup epoch, as the
/// G15 backend does it on 7.2 (`g15::uat`).
fn adopt_uat(drm: &driver::AsahiDrmDevice, soc: &'static crate::m3::m3_soc::Soc,
    resources: &crate::m3::agx_resources::Resources, profile: super::m3_profile::Profile)
    -> Result<(mmu::Uat, crate::g15::uat::Window)> {
    let cfg = soc.hwcfg.ok_or(ENODEV)?;
    let [ttbs, tables, handoff, shared_l2, ..] = resources.regions;
    let range = |r: crate::m3::agx_resources::Region| r.base..r.base + r.size;
    let geometry = mmu::UatGeometry { ias: cfg.uat_ias.into(), oas: cfg.uat_oas };
    let regions = mmu::AdoptedRegions { handoff: range(handoff), ttbs: range(ttbs), kernel_root: tables.base };
    let uat = mmu::Uat::new_adopted_ram_with_user_upper(drm, geometry, &regions,
        profile == super::m3_profile::Profile::Legacy)?;
    let mut window = crate::g15::uat::Window::from_regions(handoff.base, ttbs.base, tables.base, shared_l2.base)?;
    window.bootstrap(drm.as_ref().as_ref(), &uat)?;
    // 7.1.12 cleaned every reserved-table write to the point of coherency; these regions may be
    // reserved System RAM mapped cacheable.
    window.clean_tables();
    Ok((uat, window))
}
