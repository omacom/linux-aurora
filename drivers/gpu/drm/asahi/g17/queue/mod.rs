// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Userspace submission queues: validate whole ioctls, retain mappings, and enqueue
//! independent engines behind user fences and explicit logical prefixes.

pub(crate) mod compute;
pub(crate) mod render;

use super::{
    command::{Attachments, Parser, UscWindow, Validated, ATTACHMENT_KINDS},
    completion::{Completion, Destinations, PreparedPublication, Publication},
    context::{Context, WorkStateLease},
    dependency::{FailureLog, FailureRecord},
    fence::{ChunkWork, InlineFences, Outputs},
    job::{self, Backend, Engine, Fences, Order, Packet, Scheduler},
    sync_input::{CollectedInputs, Inputs},
    validation::Proof,
};
use crate::{
    driver::{AsahiDevRef, AsahiDrmDevice},
    file, mmu,
};
use core::ops::Range;
use kernel::{
    c_str,
    dma_fence::{Fence, FenceContexts, RawDmaFence},
    prelude::*,
    sync::{Arc, LockClassKey},
    xarray,
};

/// Maximum commands sharing one work-state node inside a multi-command submit ioctl.
/// Keeps eight independent retirement waves inside a full `RENDER_DEPTH` ring so the
/// firmware flushes completion stamps before the ring can fill and stall publication.
const WORK_STATE_BATCH_LIMIT: usize = (crate::hw::t8140::queues::RENDER_DEPTH as usize) / 8;

fn work_state_batch_limit(render_depth: u32) -> usize {
    ((render_depth as usize) / 8).max(WORK_STATE_BATCH_LIMIT)
}

/// Maximum renders published synchronously via `try_render_early()` inside a
/// single `submit()` ioctl when the render scheduler uses the asynchronous
/// `RtScheduler` worker.
///
/// One- and two-render submits stay completely synchronous with zero cold-start
/// penalty; larger multi-render submits publish only the head synchronously
/// (ringing the GPU doorbell before returning) and hand the tail to the
/// `RtScheduler` worker so the calling thread leaves the ioctl promptly and
/// avoids mid-submit lock contention with retirement.
const MAX_INLINE_RENDERS_PER_SUBMIT: usize = 2;

/// Per-submit synchronous render publication budget.
///
/// Active only when the queue's render scheduler uses `RtScheduler`. Without
/// `RtScheduler`, every dependency-free render retains its unbounded inline
/// publication behavior.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct RenderEarlyBudget {
    remaining: Option<usize>,
    stopped: bool,
}

impl RenderEarlyBudget {
    const fn new(uses_rt_scheduler: bool) -> Self {
        Self {
            remaining: if uses_rt_scheduler {
                Some(MAX_INLINE_RENDERS_PER_SUBMIT)
            } else {
                None
            },
            stopped: false,
        }
    }

    const fn allow_early(&self, engine: Option<Engine>) -> bool {
        match engine {
            Some(Engine::Render) => match self.remaining {
                Some(left) => !self.stopped && left > 0,
                None => true,
            },
            _ => true,
        }
    }

    /// Whether another command of `engine` later in this submit can still
    /// publish inline, allowing the current command to defer its doorbell.
    const fn has_later_inline(&self, engine: Option<Engine>, remaining_engine: usize) -> bool {
        if remaining_engine == 0 {
            return false;
        }
        match engine {
            Some(Engine::Render) => match self.remaining {
                Some(left) => !self.stopped && left > 1,
                None => true,
            },
            _ => true,
        }
    }

    fn note_result(&mut self, engine: Option<Engine>, inline_published: bool) {
        if engine != Some(Engine::Render) {
            return;
        }
        let Some(left) = self.remaining.as_mut() else {
            return;
        };
        if inline_published {
            *left = left.saturating_sub(1);
        } else {
            self.stopped = true;
        }
    }
}

fn work_state_split_before(
    chunk_len: usize,
    batch_limit: usize,
    prev_has_outputs: bool,
    query_access: bool,
) -> bool {
    chunk_len > 0 && (chunk_len >= batch_limit || prev_has_outputs || query_access)
}

static FENCE_KEY: Pin<&LockClassKey> = kernel::static_lock_class!();

pub(crate) mod admission;
pub(crate) mod budget;
mod outstanding;

use outstanding::Outstanding;

impl outstanding::Status for Fences {
    fn status(&self) -> i32 {
        Fences::status(self)
    }
}

/// Host identities for retained physical channels, separate from firmware object generations.
/// The device mutex protects allocation; cancelled preparations never reuse IDs.
pub(crate) struct Identities(u64);

impl Identities {
    pub(crate) const fn new() -> Self {
        Self(3)
    }

    /// The first two identities remain reserved with QIDs 0 and 1.
    pub(crate) fn reserve(&mut self, count: u64) -> Result<Range<u64>> {
        let first = self.0;
        let end = first.checked_add(count).ok_or(EOVERFLOW)?;
        self.0 = end;
        Ok(first..end)
    }
}

/// Validated frontend state prepared before allocating a logical execution context.
pub(crate) struct Frontend {
    fences: FenceContexts,
    allocation_failure: Fence,
    range: Range<u64>,
    window: UscWindow,
    variant: &'static crate::g17::fw::Variant,
}

impl Frontend {
    pub(crate) fn new(
        priority: u32,
        usc_base: u64,
        range: Range<u64>,
        variant: &'static crate::g17::fw::Variant,
    ) -> Result<Self> {
        if priority > 3 {
            return Err(EINVAL);
        }
        let window = UscWindow::new(usc_base, range.clone())?;
        let fences = FenceContexts::new(1, c_str!("aurora_g17_queue"), FENCE_KEY)?;
        let allocation_failure = super::fence::allocation_failure(&fences)?;
        Ok(Self {
            fences,
            allocation_failure,
            range,
            window,
            variant,
        })
    }
}

pub(crate) struct Queue<B: Backend> {
    dev: AsahiDevRef,
    context: Arc<Context>,
    /// This queue's engine time: the union of its overlapping stages, charged to its file.
    usage: Arc<crate::usage::Lane<Arc<crate::usage::Client>>>,
    backend: Arc<B>,
    submit_wq: Arc<kernel::workqueue::OwnedQueue>,
    render: Option<Scheduler<B>>,
    compute: Option<Scheduler<B>>,
    /// The watchdog allowance of each compute command, set before the first one
    /// ([`crate::queue::Queue::set_compute_timeout`]).
    compute_allowance_ms: u32,
    fences: FenceContexts,
    allocation_failure: Fence,
    range: Range<u64>,
    window: UscWindow,
    variant: &'static crate::g17::fw::Variant,
    proof: Proof,
    sequence: [u64; 2],
    /// Each engine's unfinished commands, as many as userspace keeps queued (thousands
    /// under vkd3d-proton).
    frontiers: [Outstanding<Fences>; 2],
    /// The frontiers' entries that publish on the host ([`Fences::publishes`]), again: the only
    /// same-engine entries [`EnqueueOrdering`] and the compute source check look for. Few
    /// commands publish, so those readers walk this instead of every unfinished command.
    publishers: [Outstanding<Fences>; 2],
    /// Finished frontier entries pruned during this ioctl. Their last references
    /// can tear a whole completion down; that waits until the ioctl has published.
    /// Like the frontiers it needs no contiguous pages, and its growth must not fail
    /// a submit on fragmentation.
    finished: KVVec<Fences>,
    failures: [FailureRecord<Fences>; 2],
    /// Each engine's failures that a consumer of the other engine may still check
    /// ([`job::Producers`]).
    failure_logs: [Arc<FailureLog>; 2],
    /// The commands and VM pins of the ioctl being submitted, kept empty between
    /// ioctls so their room is allocated once ([`Self::prepare_submission`]).
    scratch: Scratch,
    /// What this queue's pending commands may keep allocated.
    budget: Arc<budget::Budget>,
    /// Persistent parser attachment lists, cleared by count on every submit ioctl
    /// rather than zeroed on the stack.
    attachments: [Attachments; ATTACHMENT_KINDS],
    // Closing the userspace queue releases admission even if firmware still
    // retains one of its execution contexts or installed physical graphs.
    _slot: admission::QueueSlot,
}

struct Pending {
    command: Option<Validated>,
    order: Order,
    destinations: Option<Destinations>,
    footprint: Option<Arc<super::hazard::Footprint>>,
    /// A compute command's claim, taken before its SUBMIT provisions its backing.
    claim: Option<super::context::ComputeClaim>,
    /// True if this render belongs to an independent multi-render burst in this submit ioctl.
    independent_burst: bool,
}

/// Up to [`MAX_COMMANDS_PER_SUBMISSION`] commands. Keeping each entry behind
/// `Pending` lets `submit` and `enqueue` borrow it in place until `Packet::new`
/// moves the command directly into the packet allocation.
///
/// [`MAX_COMMANDS_PER_SUBMISSION`]: crate::file::MAX_COMMANDS_PER_SUBMISSION
#[derive(Default)]
struct Scratch {
    pending: KVVec<Pending>,
    guards: KVVec<mmu::VmJobGuard>,
}

impl<B: Backend> Queue<B> {
    pub(crate) fn new(
        dev: &AsahiDrmDevice,
        context: Arc<Context>,
        backend: Arc<B>,
        frontend: Frontend,
        slot: admission::QueueSlot,
        usage: Arc<crate::usage::Client>,
    ) -> Result<KBox<Self>> {
        let Frontend {
            fences,
            allocation_failure,
            range,
            window,
            variant,
        } = frontend;
        let submit_wq = Scheduler::<B>::new_submit_queue(&*backend)?;
        let render = Some(Scheduler::new(
            dev,
            backend.clone(),
            Engine::Render,
            super::timeout::DEFAULT_ALLOWANCE_MS,
            submit_wq.clone(),
        )?);
        let failures = context.status().failures().finished;
        let usage = Arc::new(crate::usage::Lane::new(usage), GFP_KERNEL)?;
        let budget = budget::Budget::for_vm(context.status(), budget::UNITS)?;
        KBox::try_init(
            kernel::try_init!(Self {
                dev: dev.into(),
                context,
                usage,
                backend,
                submit_wq,
                render,
                compute: None,
                compute_allowance_ms: super::timeout::DEFAULT_ALLOWANCE_MS,
                fences,
                allocation_failure,
                range,
                window,
                variant,
                proof <- Proof::init(),
                sequence: [0; 2],
                frontiers: [Outstanding::new(failures), Outstanding::new(failures)],
                publishers: [Outstanding::new(failures), Outstanding::new(failures)],
                finished: KVVec::new(),
                failures: [FailureRecord::new(), FailureRecord::new()],
                failure_logs: [FailureLog::new()?, FailureLog::new()?],
                scratch: Scratch::default(),
                budget,
                attachments <- Attachments::init_array(),
                _slot: slot,
            }),
            GFP_KERNEL,
        )
    }

    fn ensure_compute(&mut self, command: &Validated) -> Result {
        // Validate every request, including an existing scheduler. Physical
        // admission happens after its DRM dependencies, in backend publication.
        self.backend.ensure_compute(command)?;
        if self.compute.is_none() {
            self.compute = Some(Scheduler::new(
                &self.dev,
                self.backend.clone(),
                Engine::Compute,
                self.compute_allowance_ms,
                self.submit_wq.clone(),
            )?);
        }
        Ok(())
    }

    fn flush_rt_batch(&mut self, engine: Engine) {
        let scheduler = match engine {
            Engine::Render => self.render.as_mut(),
            Engine::Compute => self.compute.as_mut(),
        };
        if let Some(sched) = scheduler {
            sched.flush_rt_batch();
        }
    }

    fn end_rt_batches(&mut self) {
        if let Some(sched) = self.render.as_mut() {
            sched.end_rt_batch();
        }
        if let Some(sched) = self.compute.as_mut() {
            sched.end_rt_batch();
        }
    }

    fn prune_frontier(&mut self, index: usize) {
        outstanding::prune_engine(
            &mut self.frontiers[index],
            &mut self.publishers[index],
            self.context.status().failures(),
            &mut self.failures[index],
            &mut self.finished,
        );
    }

    fn has_pending_publication(&self, order: &Order) -> bool {
        self.publishers.iter().enumerate().any(|(index, publishers)| {
            publishers
                .prefix(order.wait_through[index])
                .any(|(_, fences)| fences.publication.as_ref().is_some_and(|p| p.is_pending()) && fences.status() <= 0)
        })
    }

    #[expect(
        clippy::too_many_arguments,
        reason = "Enqueue keeps validated command, ordering, and destination owners explicit."
    )]
    fn enqueue(
        &mut self,
        id: u64,
        entry: &mut Pending,
        guard: mmu::VmJobGuard,
        aggregate: &super::fence::Aggregate,
        work: Option<Arc<ChunkWork>>,
        inputs: &CollectedInputs,
        shared_inputs: Option<&Arc<Inputs>>,
        batch_renders: u16,
        allow_early: bool,
        doorbells: &mut job::InlineDoorbellGuard<'_, B>,
        defer_doorbell: bool,
    ) -> Result<bool> {
        let command = entry.command.as_ref().ok_or(EIO)?;
        let order = entry.order;
        let engine = Engine::of(command);
        let index = engine.index();
        let other = 1 - index;
        let render_claim = if let Validated::Render { ray_query, .. } = command {
            let pages = ray_query
                .as_deref()
                .map_or([0, 0], |stages| stages.map(|stage| stage.scratch.pages()));
            let blocks = self.backend.render_scs_blocks(pages)?;
            if blocks > self.context.render_blocks() {
                return Err(EINVAL);
            }
            // The submission already re-armed the pool before queueing any command;
            // each packet holds its own claim until dropped.
            self.backend.claim_render()
        } else {
            None
        };
        let query_access = match command {
            Validated::Compute { query_access, .. } => *query_access,
            Validated::Render { .. } => true,
        };
        self.prune_frontier(index);
        self.prune_frontier(other);
        // Taken, and the backing provisioned, before the first command was queued (`submit`).
        let claim = entry.claim.take();
        if (engine == Engine::Compute) != claim.is_some() {
            return Err(EIO);
        }
        // Only convert inputs when no independent host-prefix wait could keep
        // the retained source bookkeeping queued behind an external signal.
        if engine == Engine::Compute {
            super::trace::inputs(self.context.id(), order.sequence, 0, inputs.raw_count(), None);
        }
        // Ring order completes a converted input only if a kick waits for its
        // ring predecessor; without that, keep the input's completion wait.
        let host_waits = self.backend.host_producer_waits();
        let destinations = entry.destinations.take().ok_or(EIO)?;
        let has_outputs = destinations.has_outputs();
        // Capture failures that appeared while preparing the command before choosing its waits.
        self.prune_frontier(index);
        let mut failures: [Option<Fence>; 2] = [None, None];
        for (i, failure) in self.failures.iter_mut().enumerate() {
            failures[i] = failure.earliest().and_then(|(sequence, fences)| {
                Order::contains(order.wait_through[i], sequence).then(|| fences.completed.clone())
            });
        }
        let failure_count = failures.iter().flatten().count();
        // Read before `build()` reads the producers' statuses: a producer whose failure is not
        // past `since` has signalled it by then, so `build()` finds it failed.
        let since = self.failure_logs[other].since();
        // Failures no unfinished consumer of the other engine can still check go, before this
        // command adds itself as one.
        for engine_index in [index, other] {
            self.failure_logs[1 - engine_index].trim(
                self.frontiers[engine_index].iter().filter_map(|(_, fences)| fences.producers),
            );
        }
        let (
            sources,
            completion,
            publication,
            ordering_host_waits,
            ordering_has_firmware_waits,
            ordering_firmware_sched_wait,
            inherited_timestamp_waits,
        ) = {
            let mut ordering = EnqueueOrdering::build(
                &self.publishers[index],
                &self.frontiers[other],
                order,
                engine,
                host_waits,
                query_access,
            )?;
            let render_consumer = self.backend.firmware_render_consumers();
            let engine_allows = match engine {
                Engine::Compute => true,
                Engine::Render => render_consumer,
            };
            // Timestamp-writing consumers (`has_outputs`) convert eligible cross-queue inputs too:
            // their own completion is an ordered `Publication` chained behind any cross-queue
            // `links`, `Completion::new` disables the render firmware timestamp window whenever
            // `!ordering.predecessors.is_empty() || !links.is_empty()`, and `chained_host_waits`
            // keeps host waits for query-accessing compute commands behind pending writers.
            let sources = if !host_waits
                && engine_allows
                && !inputs.is_empty()
                && super::sync_input::consumer_prefix_allows_sources(
                    !ordering.host_waits.is_empty(),
                    failure_count != 0,
                )
            {
                match engine {
                    Engine::Compute => self.backend.input_sources(inputs),
                    Engine::Render => self.backend.render_input_sources(inputs),
                }
            } else {
                // Name why a pending input stays a host wait (the capacity view's fw_inputs_refused).
                if !host_waits && !inputs.is_empty() && super::sync_input::has_pending_input(inputs)
                {
                    super::sync_input::note_refusal(match engine {
                        Engine::Render if !render_consumer => {
                            super::sync_input::Refusal::ConsumerRender
                        }
                        _ => super::sync_input::Refusal::ConsumerPrefix,
                    });
                }
                None
            };
            if engine == Engine::Compute {
                super::trace::inputs(
                    self.context.id(),
                    order.sequence,
                    1,
                    inputs.raw_count(),
                    sources.as_deref(),
                );
            }
            // Converted sources still behind a pending host timestamp publication of their own
            // queue (Hop C Stage C2, `sync_input::Chain`): this command's publication is chained
            // behind theirs, exactly like a same-queue predecessor's, and it inherits their
            // timestamp writers for its own queue's query readers. The links are cross-queue, so
            // they never count towards this queue's `reach`.
            let links = sources
                .as_ref()
                .map_or_else(KVec::new, |sources| sources.take_links());
            if let Some(sources) = &sources {
                for fence in sources.chained_timestamp_waits() {
                    if job::fence_status(fence) <= 0 {
                        push_unique_fence(&mut ordering.inherited_timestamp_waits, fence)?;
                    }
                }
            }
            let member = match work {
                Some(work) => aggregate.member_with_work(work),
                None => aggregate.member(),
            };
            let completion = Completion::new(
                &self.dev,
                &self.fences,
                &self.context,
                member,
                guard,
                destinations,
                engine == Engine::Compute,
                !ordering.predecessors.is_empty() || !links.is_empty(),
                self.backend.feed(),
                sources.clone(),
                self.usage.clone(),
                (self.failure_logs[index].clone(), order.sequence),
            )?;
            let inherited_timestamp_waits =
                if has_outputs || ordering.inherited_timestamp_waits.is_empty() {
                    None
                } else {
                    Some(Arc::new(ordering.inherited_timestamp_waits, GFP_KERNEL)?)
                };
            let publication = completion
                .publication()
                .map(|target| {
                    // Before activation, under this queue's lock: later commands read it there.
                    // A consumer on another queue that converts this command while its
                    // publication is pending waits for these timestamp writers only.
                    aggregate.add_pending_publication(
                        target.clone(),
                        inherited_timestamp_waits.as_deref().map_or(&[], |waits| waits.as_slice()),
                    )?;
                    target.set_reach(ordering.reach);
                    PreparedPublication::new(
                        target,
                        Iterator::chain(ordering.predecessors.iter().copied(), links.iter()),
                    )
                })
                .transpose()?;
            let firmware_sched_wait = ordering
                .firmware_sched_wait
                .filter(|scheduled| job::fence_status(scheduled) <= 0)
                .cloned();
            (
                sources,
                completion,
                publication,
                ordering.host_waits,
                ordering.has_firmware_waits,
                firmware_sched_wait,
                inherited_timestamp_waits,
            )
        };
        // Each command waits on every input its firmware sources do not take over.
        let command_inputs = super::sync_input::command_inputs_collected(
            shared_inputs,
            inputs,
            sources.as_ref().map(|sources| move |fence: &Fence| sources.contains_input(fence)),
            Some(&self.budget),
        )?;
        let input_dependencies =
            command_inputs.as_ref().map_or(&[][..], |inputs| inputs.dependencies());
        // A consumer that reads or resets queries on the GPU must not run before the host
        // timestamp writes its chained sources wait for, as for a same-queue predecessor
        // (`same_engine_wait_completed`); firmware still orders it behind the sources' kicks.
        let chained_waits = sources.as_ref().map_or(&[][..], |sources| {
            chained_host_waits(engine, query_access, sources.chained_timestamp_waits())
        });
        let source_waits = sources
            .as_ref()
            .map_or(0, |sources| sources.publication_waits().len())
            + chained_waits.len();
        // These grow with the producers this command waits for, which userspace decides: the
        // other engine's unfinished commands alone can number thousands. Small fence lists stay
        // inline without heap allocation and spill to `KVVec` charged to the caller.
        let mut dependencies = InlineFences::with_capacity(
            // The firmware-ordered producers add one scheduled fence between them.
            input_dependencies.len()
                + source_waits
                + ordering_host_waits.len()
                + usize::from(ordering_firmware_sched_wait.is_some())
                + failure_count,
            GFP_KERNEL_ACCOUNT,
        )?;
        // Host-waited producers are checked on the host instead of in firmware.
        let mut checked_inputs = InlineFences::with_capacity(
            ordering_host_waits.len() + failure_count + source_waits,
            GFP_KERNEL_ACCOUNT,
        )?;
        for fence in failures.into_iter().flatten() {
            checked_inputs.push(fence.clone(), GFP_KERNEL_ACCOUNT)?;
            dependencies.push(fence.clone(), GFP_KERNEL_ACCOUNT)?;
        }
        let has_ordering_host_waits = !ordering_host_waits.is_empty();
        for fence in ordering_host_waits {
            dependencies.push(fence.clone(), GFP_KERNEL_ACCOUNT)?;
            checked_inputs.push(fence, GFP_KERNEL_ACCOUNT)?;
        }
        // Firmware orders execution after each producer; the scheduler needs only the latest
        // unpublished scheduled fence of the other engine's single drm_sched entity.
        if let Some(scheduled) = ordering_firmware_sched_wait {
            dependencies.push(scheduled, GFP_KERNEL_ACCOUNT)?;
        }
        // Their failures are checked through the other engine's failure log: one reference
        // instead of a completed fence per producer.
        let producer_check = ordering_has_firmware_waits
            .then_some((since, order.wait_through[other]));
        let producers = producer_check.map(|(since, prefix)| job::Producers {
            log: self.failure_logs[other].clone(),
            since,
            prefix,
        });
        // Independent engines may publish in either order and must each consume an input's error
        // status before running, so every command keeps the inputs.
        for fence in input_dependencies {
            dependencies.push(fence.clone(), GFP_KERNEL_ACCOUNT)?;
        }
        if let Some(sources) = &sources {
            for ready in sources.publication_waits() {
                dependencies.push(ready.clone(), GFP_KERNEL_ACCOUNT)?;
                checked_inputs.push(ready.clone(), GFP_KERNEL_ACCOUNT)?;
            }
        }
        for writer in chained_waits {
            // A writer that already published cleanly orders nothing.
            if job::fence_status(writer) > 0 {
                continue;
            }
            dependencies.push(writer.clone(), GFP_KERNEL)?;
            checked_inputs.push(writer.clone(), GFP_KERNEL)?;
        }
        // Charged until the memory goes: the packet's own state and vectors, its scheduler job's
        // dependencies (held until the job runs, so no later than the packet), and the
        // timestamp waits its frontier entries keep. Each link carries a unit of its own.
        let charge = self.budget.charge(
            budget::COMMAND_UNITS
                + checked_inputs.len()
                + dependencies.len()
                + inherited_timestamp_waits.as_ref().map_or(0, |waits| waits.len()),
        );
        let publication = publication.map(|publication| publication.with_charges(&self.budget));
        // Publish from the ioctl when nothing has to wait and the per-submit
        // inline budget (`allow_early`) permits it. The backend still falls
        // back to the scheduler behind any backlog or on any capacity miss,
        // so submission order is preserved.
        let early = dependencies.is_empty();
        let source_waits = sources
            .as_ref()
            .map_or(0, |sources| sources.publication_waits().len());
        let no_external_waits = input_dependencies.is_empty() && source_waits == 0;
        let packet = Packet::new(
            id,
            self.context.clone(),
            &mut entry.command,
            order,
            completion,
            entry.footprint.take(),
            batch_renders,
            entry.independent_burst,
            checked_inputs,
            command_inputs,
            producers,
            claim,
            render_claim,
            charge,
        )?;
        if !early && has_ordering_host_waits && no_external_waits {
            if let Ok(work) = packet.completion.work_state() {
                work.try_preacquire(engine);
            }
        }
        let scheduler = match engine {
            Engine::Render => &mut self.render,
            Engine::Compute => &mut self.compute,
        };
        let mut fences = scheduler
            .as_mut()
            .ok_or(ENODEV)?
            .enqueue(packet, dependencies, early && allow_early, publication, doorbells, defer_doorbell)?;
        let inline_published = fences.inline_published;
        fences.timestamp_waits = inherited_timestamp_waits;
        fences.producers = producer_check;
        self.sequence[index] = order.sequence;
        // The command is queued: from here on no failure may read as a refusal (the room was
        // reserved before the first command, so these cannot fail).
        if fences.publishes() {
            self.publishers[index]
                .push_within_capacity(order.sequence, fences.clone())
                .map_err(|_| EIO)?;
        }
        self.frontiers[index].push_within_capacity(order.sequence, fences).map_err(|_| EIO)?;
        Ok(inline_published)
    }
    /// Finish parsing, validation and VM pinning before entering publication, into the
    /// empty `scratch`. Keeping this frame separate bounds the scheduler/ioctl stack depth.
    #[inline(never)]
    fn prepare_submission(
        &mut self,
        bytes: &[u8],
        objects: Pin<&xarray::XArray<KBox<file::Object>>>,
        scratch: &mut Scratch,
    ) -> Result {
        let Scratch { pending, guards } = scratch;
        // A refused submission reaches userspace as EINVAL alone, so name the step that
        // refused it: the command's own requirements are only one of several.
        let refused = |step: &str, error: kernel::error::Error| {
            static REFUSED: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
            if REFUSED.fetch_add(1, core::sync::atomic::Ordering::Relaxed) < 8 {
                pr_warn!("G17: refused a submission at {}: {:?}\n", step, error);
            }
            error
        };
        let parse_guard = self
            .context
            .vm()
            .retain_first_job()
            .map_err(|error| refused("pinning the VM", error))?;
        let mut parser = Parser::new(bytes, &mut self.attachments);
        // All historical ordinals use the same entry counters; publication
        // starts only after the entire ioctl has been validated and pinned.
        let base = self.sequence;
        let mut preceding = [0; 2];
        pending.reserve(1, GFP_KERNEL_ACCOUNT)?;
        while let Some(command) = parser.next()? {
            let mut payload = self
                .proof
                .validate(
                    self.context.vm(),
                    self.range.clone(),
                    &self.window,
                    self.variant,
                    &command.payload,
                )
                .map_err(|error| refused("the command's requirements", error))?;
            let engine = Engine::of(&payload);
            if !self.backend.supports_engine(engine) { return Err(ENOTSUPP); }
            self.backend
                .prepare_command(&mut payload)
                .map_err(|error| refused("preparing the command", error))?;
            let mut order = Order::new(
                base,
                preceding,
                command.barriers,
                command.payload.prior(),
                engine,
            )
            .map_err(|error| refused("its barriers and priors", error))?;
            if let Some((barriers, prior)) = command.payload.tiling_prefixes() {
                let tiling = Order::new(base, preceding, barriers, prior, engine)
                    .map_err(|error| refused("its tiling prefixes", error))?;
                order
                    .narrow_tiling(&tiling)
                    .map_err(|error| refused("narrowing to its tiling prefixes", error))?;
            }
            preceding[engine.index()] += 1;
            let destinations = command
                .payload
                .resolve_timestamps(objects)
                .map_err(|error| refused("its timestamp destinations", error))?;
            let footprint = match (&payload, command.payload.fragment_attachments()) {
                (Validated::Render { pass, .. }, Some(attachments)) => self
                    .context
                    .vm()
                    .render_footprint(attachments, pass.whole_attachments)
                    .map_err(|error| refused("its render footprint", error))?,
                _ => None,
            };
            pending.push(
                Pending {
                    command: Some(payload),
                    order,
                    destinations: Some(destinations),
                    footprint,
                    claim: None,
                    independent_burst: false,
                },
                GFP_KERNEL_ACCOUNT,
            )?;
        }
        parser.finish()?;
        // Every accepted command pins the VM before any command is enqueued.
        guards.reserve(pending.len(), GFP_KERNEL_ACCOUNT)?;
        guards
            .push_within_capacity(parse_guard)
            .map_err(|_| ENOMEM)?;
        if pending.len() > 1 {
            self.context
                .vm()
                .retain_jobs(pending.len() - 1, guards)?;
        }
        Ok(())
    }
}

impl<B: Backend> crate::queue::Queue for Queue<B> {
    fn admission(&self) -> Option<Arc<dyn crate::queue::Room>> {
        Some(self.budget.clone())
    }

    fn fail_admission(&mut self, syncs: KVVec<file::SyncItem>, input_count: usize, error: Error) {
        super::fence::fail_unsubmitted(&self.fences, syncs, input_count, &self.allocation_failure, error);
    }

    fn needs_rebuild(&self) -> bool {
        self.context.needs_rebuild()
    }

    fn set_compute_timeout(&mut self, requested_ms: u32) -> Result<u32> {
        // The compute scheduler takes the allowance when the first compute command creates it.
        if self.compute.is_some() {
            return Err(EBUSY);
        }
        let maximum = crate::module_parameters::compute_timeout_max_ms.value();
        self.compute_allowance_ms = super::timeout::allowance_ms(requested_ms, maximum);
        Ok(self.compute_allowance_ms)
    }

    fn reserve_render_scs(&mut self, layouts: [u64; 2]) -> Result {
        let pages = [
            super::fw::compute::ScratchRequest::new(layouts[0])?.pages(),
            super::fw::compute::ScratchRequest::new(layouts[1])?.pages(),
        ];
        let blocks = self.backend.render_scs_blocks(pages)?;
        self.context.reserve_render_blocks(blocks)
    }

    fn submit(
        &mut self,
        _reg_data: &crate::driver::AsahiRegData<'_>,
        id: u64,
        syncs: KVVec<file::SyncItem>,
        input_count: usize,
        bytes: &[u8],
        objects: Pin<&xarray::XArray<KBox<file::Object>>>,
    ) -> Result {
        let output_count = syncs.len().saturating_sub(input_count);
        super::trace::submit(0, id, self.context.id(), input_count, output_count, 0, None);
        let mut outputs = match Outputs::new(
            &self.fences,
            syncs,
            input_count,
            &self.allocation_failure,
        ) {
            Ok(outputs) => outputs,
            Err(error) => {
                // A refusal (ENOMEM, ENOSPC) leaves the outputs untouched, and so does a
                // malformed input/output split, for which no output set is well-defined.
                // Any other failure installs the queue's immutable error fence.
                let fence = (error != EINVAL && !super::fence::untouched_refusal(false, &Err(error)))
                    .then_some(&self.allocation_failure);
                super::trace::submit(
                    2,
                    id,
                    self.context.id(),
                    input_count,
                    output_count,
                    error.to_errno(),
                    fence,
                );
                return Err(error);
            }
        };
        let mut scratch = core::mem::take(&mut self.scratch);
        // Commands queued so far; until the first is, nothing of the submission is visible.
        let mut enqueued = 0usize;
        let result = (|| {
            if !self.backend.supports_submission() {
                return Err(ENOTSUPP);
            }
            if self.context.outlived_firmware() || self.context.status().get() != 0 {
                return Err(EIO);
            }
            self.prepare_submission(bytes, objects, &mut scratch)?;
            let Scratch { pending, guards } = &mut scratch;
            let batch_renders = u16::try_from(
                pending
                    .iter()
                    .filter(|entry| matches!(entry.command, Some(Validated::Render { .. })))
                    .count(),
            )
            .unwrap_or(u16::MAX);
            let has_render = batch_renders != 0;
            if batch_renders >= 2 {
                let burst_mask = admission::independent_render_burst_mask(pending.len(), |idx| {
                    let entry = &pending[idx];
                    admission::BurstCmd {
                        render: matches!(entry.command, Some(Validated::Render { .. })),
                        order: entry.order,
                        footprint: entry.footprint.as_deref(),
                    }
                });
                for (idx, entry) in pending.iter_mut().enumerate() {
                    entry.independent_burst =
                        idx < u64::BITS as usize && (burst_mask & (1u64 << idx)) != 0;
                }
            }
            let compute_only = !has_render && !pending.is_empty();
            if super::timeout::select_submission(
                pending
                    .iter()
                    .filter_map(|entry| entry.command.as_ref().map(Validated::long_job)),
            ) {
                for entry in pending.iter_mut() {
                    if let Some(command) = &mut entry.command {
                        command.allow_long_job();
                    }
                }
            }
            // Room for every command's frontier entry, so that running out of memory fails
            // the submission before any of it is queued. Userspace sets the frontier's
            // length, so its memory is charged to the caller.
            let mut room = [0; 2];
            for entry in pending.iter() {
                if let Some(command) = &entry.command {
                    room[Engine::of(command).index()] += 1;
                }
            }
            for (frontier, room) in self.frontiers.iter_mut().zip(room) {
                frontier.reserve(room)?;
            }
            for (publishers, room) in self.publishers.iter_mut().zip(room) {
                publishers.reserve(room)?;
            }
            // Re-arm a vacated render pool before any command of the submission is queued:
            // a cgroup limit or exhausted lower VA refuses SUBMIT, not publication. The claim
            // stays held until every render command is queued with its own.
            let _armed = if room[Engine::Render.index()] != 0 {
                self.backend.provision_render()?
            } else {
                None
            };
            // Every compute command's backing is provisioned before any command is queued, each
            // under its claim, so nothing given back for it is freed before the command is
            // dropped. Provisioning can wait interruptibly and be refused (ENOMEM, ENOSPC): with
            // nothing queued yet, the outputs stay untouched and the ioctl can be called again.
            for entry in pending.iter_mut() {
                if let Some(command @ Validated::Compute { .. }) = &entry.command {
                    entry.claim = Some(super::context::ComputeClaim::new(&self.context));
                    self.ensure_compute(command)?;
                }
            }
            let mut guards = guards.drain_all();
            let mut work_states = KVec::new();
            // Another queue's compute command may wait for this submission's output fence in
            // firmware (sync_input::submission_source_eligibility) when every command in the
            // ioctl is eligible: single-command sources publish a lock-free snapshot, and
            // multi-command sources resolve all unretired members under the device mutex.
            let visible_required = self.backend.firmware_sources_need_visible_completion();
            let render_sources = self.backend.firmware_render_sources();
            // Do not freeze `Refusal::ProducerPending` at submit time: a producer whose
            // commands write no timestamps only sits behind an earlier timestamp writer until
            // that predecessor releases (`Publication::is_pending()`). Track attached member
            // publications on `Submission` and re-check dynamically when consumers enqueue.
            let initial_pending_pub = pending
                .iter()
                .any(|entry| self.has_pending_publication(&entry.order));
            let eligibility = super::sync_input::submission_source_eligibility(
                pending.iter().map(|entry| {
                    let (compute, visible_completion) = match &entry.command {
                        Some(Validated::Compute { visible_completion, .. }) => {
                            (true, *visible_completion)
                        }
                        _ => (false, false),
                    };
                    (
                        compute,
                        visible_completion,
                        entry.destinations.as_ref().is_some_and(Destinations::has_outputs),
                        false,
                    )
                }),
                visible_required,
                render_sources,
            );
            let source_members = eligibility.unwrap_or(0);
            let aggregate = if pending.len() > 1 {
                work_states.reserve(pending.len(), GFP_KERNEL)?;
                let mut chunks = KVec::with_capacity(pending.len(), GFP_KERNEL)?;
                let mut current: Option<Arc<ChunkWork>> = None;
                let batch_limit = work_state_batch_limit(self.backend.render_depth());
                let mut chunk_len = 0usize;
                let mut prev_has_outputs = false;
                for entry in pending.iter() {
                    let query_access = matches!(
                        entry.command,
                        Some(Validated::Compute { query_access: true, .. })
                    );
                    if current.is_none() {
                        let lease = WorkStateLease::deferred(self.context.clone())?;
                        let chunk = ChunkWork::new(lease)?;
                        chunks.push(chunk.clone(), GFP_KERNEL)?;
                        current = Some(chunk);
                        chunk_len = 0;
                    } else if work_state_split_before(chunk_len, batch_limit, prev_has_outputs, query_access) {
                        if let Some(lease) = WorkStateLease::deferred_split(self.context.clone()) {
                            let chunk = ChunkWork::new(lease)?;
                            chunks.push(chunk.clone(), GFP_KERNEL)?;
                            current = Some(chunk);
                            chunk_len = 0;
                        }
                    }
                    work_states.push(current.as_ref().ok_or(EIO)?.clone(), GFP_KERNEL)?;
                    chunk_len += 1;
                    prev_has_outputs = entry
                        .destinations
                        .as_ref()
                        .is_some_and(Destinations::has_outputs);
                }
                if has_render {
                    self.context.note_render();
                }
                let aggregate = outputs.publish_with_status(
                    self.context.status().clone(),
                    chunks,
                    source_members,
                    compute_only,
                    self.context.execution_share_id(),
                    initial_pending_pub,
                )?;
                if let Err(refusal) = eligibility {
                    aggregate.note_source_refusal(refusal);
                }
                aggregate
            } else {
                let work = Arc::new(
                    WorkStateLease::deferred(self.context.clone())?,
                    GFP_KERNEL,
                )?;
                if has_render {
                    self.context.note_render();
                }
                let aggregate = outputs.publish(
                    work,
                    source_members != 0,
                    compute_only,
                    self.context.execution_share_id(),
                    initial_pending_pub,
                )?;
                if let Err(refusal) = eligibility {
                    aggregate.note_source_refusal(refusal);
                }
                aggregate
            };
            let collected_inputs = CollectedInputs::collect(outputs.inputs())?;
            let shared_inputs = Inputs::from_collected(&collected_inputs, Some(&self.budget))?;
            let mut work_states = work_states.into_iter();
            let backend = self.backend.clone();
            let mut doorbells = job::InlineDoorbellGuard::new(&*backend);
            let mut remaining = [0usize; 2];
            for entry in pending.iter() {
                if let Some(engine) = entry.command.as_ref().map(Engine::of) {
                    remaining[engine.index()] += 1;
                }
            }
            let mut started = [false; 2];
            let mut render_early = RenderEarlyBudget::new(
                self.render
                    .as_ref()
                    .is_some_and(Scheduler::uses_rt_scheduler),
            );
            if room[Engine::Render.index()] > 1 {
                if let Some(sched) = self.render.as_mut() {
                    sched.begin_rt_batch(room[Engine::Render.index()])?;
                }
            }
            if room[Engine::Compute.index()] > 1 {
                if let Some(sched) = self.compute.as_mut() {
                    sched.begin_rt_batch(room[Engine::Compute.index()])?;
                }
            }
            let total = pending.len();
            let mut prev_engine: Option<Engine> = None;
            for i in 0..total {
                let engine = pending[i].command.as_ref().map(Engine::of);
                if let Some(prev) = prev_engine {
                    if Some(prev) != engine {
                        self.flush_rt_batch(prev);
                    }
                }
                prev_engine = engine;
                let has_later_same_engine = if let Some(engine) = engine {
                    remaining[engine.index()] -= 1;
                    render_early.has_later_inline(Some(engine), remaining[engine.index()])
                } else {
                    false
                };
                let allow_early = render_early.allow_early(engine);
                let defer_doorbell = job::InlineDoorbellGuard::<B>::should_defer(
                    started,
                    engine,
                    has_later_same_engine,
                );
                let guard = guards.next().ok_or(EIO)?;
                let inline_published = self.enqueue(
                    id,
                    &mut pending[i],
                    guard,
                    &aggregate,
                    work_states.next(),
                    &collected_inputs,
                    shared_inputs.as_ref(),
                    batch_renders,
                    allow_early,
                    &mut doorbells,
                    defer_doorbell,
                )?;
                enqueued += 1;
                render_early.note_result(engine, inline_published);
                if !inline_published {
                    doorbells.flush()?;
                    started = [false; 2];
                } else if let Some(engine) = engine {
                    started[engine.index()] = has_later_same_engine;
                }
            }
            self.end_rt_batches();
            doorbells.flush()?;
            aggregate.mark_source_enqueued();
            Ok(())
        })();
        self.end_rt_batches();
        // Queued commands need their outputs to carry the submission's fence. A refusal, or a
        // restart (a compute command's provisioning waits interruptibly), before the first one was
        // queued leaves them untouched.
        if !super::fence::untouched(enqueued != 0, &result) {
            outputs.install();
            if outputs.published() {
                let output_fence = outputs.output_fence();
                super::trace::submit(
                    1,
                    id,
                    self.context.id(),
                    input_count,
                    output_count,
                    0,
                    output_fence.as_ref(),
                );
            }
        }
        // What an error left unsubmitted is released here, as before the scratch was kept.
        scratch.pending.clear();
        scratch.guards.clear();
        self.scratch = scratch;
        // Everything this ioctl publishes is visible; release what it pruned.
        self.finished.clear();
        if let Err(error) = result {
            self.context.status().record_if_device_loss(error);
            if [EIO, ETIMEDOUT, ENODEV].contains(&error) || self.context.status().get() != 0 {
                self.backend.fail_vm(error);
            }
        }
        let result = super::fence::submit_result(outputs.published(), result);
        outputs.set_result(result);
        let output_fence = if super::fence::untouched(outputs.published(), &result) {
            None
        } else {
            outputs.output_fence()
        };
        super::trace::submit(
            2,
            id,
            self.context.id(),
            input_count,
            output_count,
            result.as_ref().err().map_or(0, |error| error.to_errno()),
            output_fence.as_ref(),
        );
        result
    }
}

impl<B: Backend> Drop for Queue<B> {
    fn drop(&mut self) {
        drop(self.render.take());
        drop(self.compute.take());
        self.backend.release_owner();
    }
}

/// Whether a cross-engine consumer must wait on the host for a covered
/// producer's completion fence before scheduling.
///
/// Only query-accessing compute commands can read or reset timestamp words on
/// the GPU. Timestamp-writing renders (whose firmware timestamp window is
/// disabled whenever chained behind predecessors) and `NO_QUERY_ACCESS` compute
/// commands write all timestamps on the host inside ordered
/// [`Publication::publish`], so they overlap in firmware and chain publication
/// instead of draining the GPU.
const fn cross_engine_wait_completed(
    host_waits: bool,
    engine: Engine,
    query_access: bool,
    has_pending_publication: bool,
) -> bool {
    if host_waits {
        return true;
    }
    has_pending_publication && matches!(engine, Engine::Compute) && query_access
}

/// Whether a cross-engine consumer overlaps execution with a producer that has
/// pending ordered host publication and therefore chains its completion behind it.
const fn cross_engine_chain_publication(
    host_waits: bool,
    engine: Engine,
    query_access: bool,
) -> bool {
    !host_waits && !(matches!(engine, Engine::Compute) && query_access)
}

/// Whether a same-engine consumer must wait on the host for covered same-engine
/// predecessors with pending ordered host publication: query-accessing compute
/// may read or reset query words on the GPU whose host publication is still
/// pending. Timestamp-writing renders disable their firmware timestamp window
/// when chained behind predecessors and write on the host in publication order.
const fn same_engine_wait_completed(engine: Engine, query_access: bool) -> bool {
    matches!(engine, Engine::Compute) && query_access
}

/// The timestamp writers of a consumer's chained cross-queue sources (`sync_input::Chain`) it
/// waits for on the host: all of them for a command that may read or reset queries on the GPU,
/// as for same-queue predecessors ([`same_engine_wait_completed`]), none otherwise (its
/// publication link orders its completion behind them).
fn chained_host_waits<T>(engine: Engine, query_access: bool, writers: &[T]) -> &[T] {
    if same_engine_wait_completed(engine, query_access) {
        writers
    } else {
        &[]
    }
}

trait FrontierEntry: outstanding::Status {
    fn ready_is_completed(&self) -> bool;
    fn publication(&self) -> Option<&Arc<Publication>>;
    fn pending_publication(&self) -> Option<&Arc<Publication>> {
        self.publication().filter(|publication| publication.is_pending())
    }
    fn timestamp_waits(&self) -> &[Fence] {
        &[]
    }
    fn completed(&self) -> &Fence;
    fn scheduled(&self) -> &Fence;
    fn inline_published(&self) -> bool {
        false
    }
}

impl FrontierEntry for Fences {
    fn ready_is_completed(&self) -> bool {
        self.ready.raw() == self.completed.raw()
    }

    fn publication(&self) -> Option<&Arc<Publication>> {
        self.publication.as_ref()
    }

    fn timestamp_waits(&self) -> &[Fence] {
        self.timestamp_waits.as_deref().map_or(&[], |v| v.as_slice())
    }

    fn completed(&self) -> &Fence {
        &self.completed
    }

    fn scheduled(&self) -> &Fence {
        &self.scheduled
    }

    fn inline_published(&self) -> bool {
        self.inline_published
            || (crate::g17::job::fence_status(&self.scheduled) > 0 && self.status() >= 0)
    }
}

fn push_unique_fence(out: &mut KVVec<Fence>, fence: &Fence) -> Result {
    if !out.iter().any(|existing| existing.raw() == fence.raw()) {
        out.push(fence.clone(), GFP_KERNEL_ACCOUNT)?;
    }
    Ok(())
}

/// Collect the actual pending host-timestamp writer fences represented by `entry`:
/// its own `completed` fence when it writes host timestamps, otherwise its still-pending
/// inherited timestamp-writer fences.
fn collect_timestamp_waits<E: FrontierEntry>(
    entry: &E,
    publication: &Arc<Publication>,
    out: &mut KVVec<Fence>,
) -> Result {
    if publication.has_outputs() {
        push_unique_fence(out, entry.completed())?;
    } else {
        for fence in entry.timestamp_waits() {
            if !out.iter().any(|existing| existing.raw() == fence.raw())
                && job::completion_fence_status(fence) <= 0
            {
                out.push(fence.clone(), GFP_KERNEL_ACCOUNT)?;
            }
        }
    }
    Ok(())
}

/// Each of these grows with the covered prefixes, which userspace sizes: the other engine's
/// unfinished commands alone can number thousands. So they need no contiguous pages and are
/// charged to the caller.
struct EnqueueOrdering<'a> {
    predecessors: KVVec<&'a Arc<Publication>>,
    /// How far the command's ancestors reach on each engine, for its publication
    /// ([`Publication::set_reach`]).
    reach: [u64; 2],
    host_waits: KVVec<Fence>,
    has_firmware_waits: bool,
    firmware_sched_wait: Option<&'a Fence>,
    inherited_timestamp_waits: KVVec<Fence>,
}

impl<'a> EnqueueOrdering<'a> {
    /// `same_publishers`: the publishers of this command's engine. Only those can be same-engine
    /// predecessors or host waits, and the rest of that engine's frontier can be deep.
    fn build<E: FrontierEntry>(
        same_publishers: &'a Outstanding<E>,
        other_frontier: &'a Outstanding<E>,
        order: Order,
        engine: Engine,
        host_waits: bool,
        query_access: bool,
    ) -> Result<Self> {
        let index = engine.index();
        let other = 1 - index;
        let same_covered = same_publishers.prefix(order.wait_through[index]);
        let other_covered = other_frontier.prefix(order.wait_through[other]);

        let same_wait = same_engine_wait_completed(engine, query_access);
        let same_chain = !same_wait;
        let cross_chain = cross_engine_chain_publication(host_waits, engine, query_access);

        // Retain covered pending or failed publications (`status() <= 0`, not
        // only `== 0`) that survived `prune_frontier()`: if a predecessor's
        // deferred error published between pruning and link selection,
        // `add_successor()` still delivers that failure immediately instead of
        // letting the successor signal success.
        let mut predecessors = KVVec::new();
        let mut host = KVVec::new();
        let mut has_firmware_waits = false;
        let mut firmware_sched_wait: Option<&'a Fence> = None;
        let mut inherited_timestamp_waits = KVVec::new();
        // A covered publication some kept predecessor already has as an ancestor needs no link of
        // its own: it fires before that predecessor, which fires before this command, and its
        // error reaches this command through it. Newest first, so the kept ones reach furthest.
        let mut covered = [0u64; 2];
        fn keep<'a>(
            predecessors: &mut KVVec<&'a Arc<Publication>>,
            covered: &mut [u64; 2],
            sequence: u64,
            engine_index: usize,
            publication: &'a Arc<Publication>,
        ) -> Result<bool> {
            if sequence > covered[engine_index] {
                predecessors.push(publication, GFP_KERNEL_ACCOUNT)?;
                for (reach, slot) in covered.iter_mut().enumerate() {
                    *slot = (*slot).max(publication.reach(reach));
                }
                Ok(true)
            } else {
                Ok(false)
            }
        }
        if same_chain {
            for (sequence, entry) in same_covered.clone().rev() {
                let status = entry.status();
                if status < 0 {
                    if sequence > covered[index] {
                        if let Some(publication) = entry.pending_publication() {
                            if keep(&mut predecessors, &mut covered, sequence, index, publication)?
                            {
                                collect_timestamp_waits(
                                    entry,
                                    publication,
                                    &mut inherited_timestamp_waits,
                                )?;
                            }
                            continue;
                        }
                    }
                    // Failed after `prune_frontier()` without an active kept
                    // publication: keep its already-signalled error fence.
                    if entry.pending_publication().is_none() {
                        push_unique_fence(&mut host, entry.completed())?;
                    }
                } else if status == 0 && sequence > covered[index] {
                    if let Some(publication) = entry.pending_publication() {
                        if keep(&mut predecessors, &mut covered, sequence, index, publication)? {
                            collect_timestamp_waits(
                                entry,
                                publication,
                                &mut inherited_timestamp_waits,
                            )?;
                        }
                    } else if entry.status() < 0 {
                        // Failed after `prune_frontier()` without an active
                        // publication: keep its already-signalled error fence.
                        push_unique_fence(&mut host, entry.completed())?;
                    }
                }
            }
        }
        if cross_chain {
            for (sequence, entry) in other_covered.clone().rev() {
                if sequence <= covered[other] {
                    break;
                }
                if entry.status() <= 0 {
                    if let Some(publication) = entry.pending_publication() {
                        if keep(&mut predecessors, &mut covered, sequence, other, publication)? {
                            collect_timestamp_waits(
                                entry,
                                publication,
                                &mut inherited_timestamp_waits,
                            )?;
                        }
                    }
                }
            }
        }
        // Every covered candidate of an engine whose rule applies is now linked or an ancestor
        // of a linked one, so the whole covered prefix of that engine is reached.
        let mut reach = covered;
        for (engine_index, rule) in [(index, same_chain), (other, cross_chain)] {
            if rule {
                reach[engine_index] =
                    reach[engine_index].max(order.wait_through[engine_index].unwrap_or(0));
            }
        }

        if same_wait {
            let mut wait_covered = [0u64; 2];
            for (sequence, entry) in same_covered.rev() {
                let status = entry.status();
                if status < 0 || (status == 0 && entry.ready_is_completed()) {
                    push_unique_fence(&mut host, entry.completed())?;
                    if status == 0 {
                        if let Some(publication) = entry.publication() {
                            for (reach, slot) in wait_covered.iter_mut().enumerate() {
                                *slot = (*slot).max(publication.reach(reach));
                            }
                        }
                    }
                } else if status == 0 && sequence > wait_covered[index] {
                    if let Some(publication) = entry.pending_publication() {
                        // Only wait on the host for actual pending timestamp writers, not
                        // intermediate timestamp-free commands that merely inherited a
                        // publication chain.
                        collect_timestamp_waits(entry, publication, &mut host)?;
                        for (reach, slot) in wait_covered.iter_mut().enumerate() {
                            *slot = (*slot).max(publication.reach(reach));
                        }
                    }
                }
            }
        }

        let mut other_wait_covered = [0u64; 2];
        for (sequence, entry) in other_covered.rev() {
            // Successful completion includes host timestamp publication. Its
            // ready fence adds no ordering and would prevent shallow inline
            // publication. Failed and pending producers still need checking.
            let status = entry.status();
            if status > 0 {
                continue;
            }
            if status < 0 {
                push_unique_fence(&mut host, entry.completed())?;
                continue;
            }
            let publication = if !host_waits && same_wait {
                entry.pending_publication()
            } else {
                None
            };
            if cross_engine_wait_completed(
                host_waits,
                engine,
                query_access,
                publication.is_some(),
            ) {
                if host_waits
                    || publication.is_some_and(|publication| publication.has_outputs())
                {
                    push_unique_fence(&mut host, entry.completed())?;
                    if let Some(publication) = publication {
                        for (reach, slot) in other_wait_covered.iter_mut().enumerate() {
                            *slot = (*slot).max(publication.reach(reach));
                        }
                    }
                } else if let Some(publication) = publication {
                    if sequence > other_wait_covered[other] {
                        // A timestamp-free producer chained behind an earlier timestamp
                        // writer does not write host timestamps itself: wait on the host
                        // only for the actual pending timestamp writer(s) and order behind
                        // this producer in firmware so the GPU pipeline does not drain.
                        collect_timestamp_waits(entry, publication, &mut host)?;
                        for (reach, slot) in other_wait_covered.iter_mut().enumerate() {
                            *slot = (*slot).max(publication.reach(reach));
                        }
                    }
                    has_firmware_waits = true;
                    if firmware_sched_wait.is_none() {
                        if !entry.inline_published() {
                            firmware_sched_wait = Some(entry.scheduled());
                        }
                    }
                }
            } else {
                has_firmware_waits = true;
                if firmware_sched_wait.is_none() {
                    if !entry.inline_published() {
                        firmware_sched_wait = Some(entry.scheduled());
                    }
                }
            }
        }

        Ok(Self {
            predecessors,
            reach,
            host_waits: host,
            has_firmware_waits,
            firmware_sched_wait,
            inherited_timestamp_waits,
        })
    }
}

#[kunit_tests(asahi_g17_cross_engine_timestamps)]
mod tests {
    use super::*;
    use crate::g17::{
        fence::{independent, test_contexts},
        job::fence_status,
        status::VmStatus,
    };
    use outstanding::Status as _;

    struct TestEntry {
        ready: Fence,
        scheduled: Fence,
        completed: Fence,
        publication: Option<Arc<Publication>>,
        timestamp_waits: KVec<Fence>,
    }

    impl outstanding::Status for TestEntry {
        fn status(&self) -> i32 {
            fence_status(&self.completed)
        }
    }

    impl FrontierEntry for TestEntry {
        fn ready_is_completed(&self) -> bool {
            self.ready.raw() == self.completed.raw()
        }

        fn publication(&self) -> Option<&Arc<Publication>> {
            self.publication.as_ref()
        }

        fn timestamp_waits(&self) -> &[Fence] {
            self.timestamp_waits.as_slice()
        }

        fn completed(&self) -> &Fence {
            &self.completed
        }

        fn scheduled(&self) -> &Fence {
            &self.scheduled
        }
    }

    fn frontier<const N: usize>(entries: [(u64, TestEntry); N]) -> Outstanding<TestEntry> {
        let mut frontier = Outstanding::new(0);
        frontier.reserve(N).unwrap();
        for (sequence, entry) in entries {
            frontier.push_within_capacity(sequence, entry).unwrap();
        }
        frontier
    }

    fn test_entry(
        contexts: &FenceContexts,
        status: &Arc<VmStatus>,
        pub_outputs: Option<bool>,
    ) -> (TestEntry, Option<Arc<Publication>>) {
        let ready = Fence::from_fence(&independent(contexts).unwrap());
        let scheduled = Fence::from_fence(&independent(contexts).unwrap());
        if let Some(has_outputs) = pub_outputs {
            let (publication, completed) =
                Publication::test_pair(contexts, status, has_outputs).unwrap();
            (
                TestEntry {
                    ready,
                    scheduled,
                    completed,
                    publication: Some(publication.clone()),
                    timestamp_waits: KVec::new(),
                },
                Some(publication),
            )
        } else {
            let completed = Fence::from_fence(&independent(contexts).unwrap());
            (
                TestEntry {
                    ready,
                    scheduled,
                    completed,
                    publication: None,
                    timestamp_waits: KVec::new(),
                },
                None,
            )
        }
    }

    /// Plays one command's enqueue as `Queue::enqueue` orders it: its links are chosen against the
    /// engines' publishers, its reach recorded, its publication activated, and it joins its
    /// engine's list. Returns how many links it took, its publication and its output fence.
    fn submit(
        lists: &mut [Outstanding<TestEntry>; 2],
        contexts: &FenceContexts,
        status: &Arc<VmStatus>,
        sequence: u64,
        engine: Engine,
        wait_through: [Option<u64>; 2],
        query_access: bool,
        outputs: bool,
    ) -> (usize, Arc<Publication>, Fence) {
        let index = engine.index();
        let order = Order { sequence, wait_through, tiling_wait_through: wait_through };
        let (entry, publication) = test_entry(contexts, status, Some(outputs));
        let publication = publication.unwrap();
        let fence = entry.completed.clone();
        let links = {
            let plan = EnqueueOrdering::build(
                &lists[index], &lists[1 - index], order, engine, false, query_access,
            )
            .unwrap();
            publication.set_reach(plan.reach);
            PreparedPublication::new(publication.clone(), plan.predecessors.iter().copied())
                .unwrap()
                .activate();
            plan.predecessors.len()
        };
        lists[index].reserve(1).unwrap();
        lists[index].push_within_capacity(sequence, entry).unwrap();
        (links, publication, fence)
    }

    fn lists() -> [Outstanding<TestEntry>; 2] {
        [Outstanding::new(0), Outstanding::new(0)]
    }

    /// Renders that each wait for every earlier command, behind a compute timestamp writer
    /// that stalls: one link each to the newest earlier render (and the first also to the
    /// writer), instead of one to every pending publication.
    fn chain_behind_a_stalled_writer(
        contexts: &FenceContexts,
        status: &Arc<VmStatus>,
        renders: u64,
    ) -> (KVec<usize>, Arc<Publication>, KVec<(Arc<Publication>, Fence)>) {
        let mut lists = lists();
        let (_, writer, _) =
            submit(&mut lists, contexts, status, 1, Engine::Compute, [None, None], false, true);
        let mut links = KVec::new();
        let mut chain = KVec::new();
        for sequence in 1..=renders {
            let prior = (sequence > 1).then(|| sequence - 1);
            let (count, publication, fence) = submit(
                &mut lists, contexts, status, sequence, Engine::Render, [prior, Some(1)], true, false,
            );
            links.push(count, GFP_KERNEL).unwrap();
            chain.push((publication, fence), GFP_KERNEL).unwrap();
        }
        (links, writer, chain)
    }

    #[test]
    fn a_chain_behind_a_stalled_head_takes_one_link_per_command() {
        let contexts = test_contexts!("asahi_q_reach_count");
        let status = Arc::pin_init(VmStatus::new(), GFP_KERNEL).unwrap();
        let (links, _writer, _chain) = chain_behind_a_stalled_writer(&contexts, &status, 32);
        // The first render links the writer; every later one only its predecessor, whose
        // ancestors reach the writer and every earlier render. Linking all of them took
        // 1 + 2 + ... + 32 links.
        assert_eq!(links.iter().sum::<usize>(), 32);
        assert!(links.iter().all(|&count| count == 1));
    }

    #[test]
    fn a_reduced_chain_still_publishes_after_its_stalled_head() {
        let contexts = test_contexts!("asahi_q_reach_order");
        let status = Arc::pin_init(VmStatus::new(), GFP_KERNEL).unwrap();
        let (_, writer, chain) = chain_behind_a_stalled_writer(&contexts, &status, 8);
        // Every render finishes first. None may publish, or release its successors early, while
        // the writer is pending (the renders write no timestamps: upstream release).
        for (publication, _) in chain.iter() {
            publication.finish(Ok([1, 2, 3, 4]));
        }
        for (_, fence) in chain.iter() {
            assert_eq!(fence_status(fence), 0);
        }
        writer.finish(Ok([5, 6, 0, 0]));
        for (_, fence) in chain.iter() {
            assert_eq!(fence_status(fence), 1);
        }
    }

    #[test]
    fn a_reduced_chain_still_fails_when_its_head_fails() {
        let contexts = test_contexts!("asahi_q_reach_error");
        let status = Arc::pin_init(VmStatus::new(), GFP_KERNEL).unwrap();
        let (_, writer, chain) = chain_behind_a_stalled_writer(&contexts, &status, 8);
        for (publication, _) in chain.iter() {
            publication.finish(Ok([1, 2, 3, 4]));
        }
        writer.finish(Err(EIO));
        // The newest render links only its predecessor, and still inherits the writer's error.
        for (_, fence) in chain.iter() {
            assert_eq!(fence_status(fence), crate::g17::dependency::PRODUCER_FAILED.to_errno());
        }
    }

    #[test]
    fn a_newest_predecessor_that_does_not_reach_keeps_the_older_link() {
        let contexts = test_contexts!("asahi_q_reach_newest");
        let status = Arc::pin_init(VmStatus::new(), GFP_KERNEL).unwrap();
        let mut lists = lists();
        // A writes timestamps; B, newer, waits for nothing on the render queue (barrier NONE)
        // and so has A as no ancestor. C covers both: linking only the newest, B, would let it
        // publish before A.
        let (_, a, _) = submit(&mut lists, &contexts, &status, 1, Engine::Render, [None, None], true, true);
        let (b_links, _, _) =
            submit(&mut lists, &contexts, &status, 2, Engine::Render, [None, None], true, true);
        assert_eq!(b_links, 0);
        let (c_links, c, c_fence) =
            submit(&mut lists, &contexts, &status, 3, Engine::Render, [Some(2), None], true, false);
        assert_eq!(c_links, 2);
        c.finish(Ok([1, 2, 3, 4]));
        assert_eq!(fence_status(&c_fence), 0);
        drop(a);
    }

    #[test]
    fn independent_producers_keep_one_link_each() {
        let contexts = test_contexts!("asahi_q_reach_mn");
        let status = Arc::pin_init(VmStatus::new(), GFP_KERNEL).unwrap();
        let mut lists = lists();
        // Compute timestamp writers independent of each other, and renders covering all of them
        // but not each other: none is an ancestor of another, so nothing is cut.
        for sequence in 1..=6 {
            submit(&mut lists, &contexts, &status, sequence, Engine::Compute, [None, None], false, true);
        }
        for sequence in 1..=4 {
            let (links, _, _) = submit(
                &mut lists, &contexts, &status, sequence, Engine::Render, [None, Some(6)], true, false,
            );
            assert_eq!(links, 6);
        }
    }

    #[test]
    fn a_rule_that_links_nothing_reaches_nothing() {
        let contexts = test_contexts!("asahi_q_reach_rules");
        let status = Arc::pin_init(VmStatus::new(), GFP_KERNEL).unwrap();
        let mut lists = lists();
        // R1 writes timestamps. Query-accessing compute Q covers R1 but takes no cross-engine
        // link (it waits for R1 on the host), so its reach stops short of R1. R2 covers R1 and
        // Q: Q's reach must not let it drop R1.
        let (_, r1, _) = submit(&mut lists, &contexts, &status, 1, Engine::Render, [None, None], true, true);
        let (q_links, q, _) =
            submit(&mut lists, &contexts, &status, 1, Engine::Compute, [Some(1), None], true, true);
        assert_eq!(q_links, 0);
        assert_eq!(q.reach(Engine::Render.index()), 0);
        let (r2_links, _, _) =
            submit(&mut lists, &contexts, &status, 2, Engine::Render, [Some(1), Some(1)], true, false);
        assert_eq!(r2_links, 2);
        drop(r1);
    }

    #[test]
    fn a_queue_has_room_until_its_pending_commands_hold_the_budget() {
        let budget = budget::Budget::with_limit(4).unwrap();
        assert!(!crate::queue::Room::must_wait(&*budget));
        let pending = budget.charge(3);
        assert!(!crate::queue::Room::must_wait(&*budget));
        let more = budget.charge(1);
        // Full: the next submission sleeps on the budget without the queue's lock.
        assert!(crate::queue::Room::must_wait(&*budget));
        drop(pending);
        assert!(!crate::queue::Room::must_wait(&*budget));
        drop(more);
    }

    #[test]
    fn transitive_render_chains_publication_without_host_wait() {
        let none = frontier([]);
        let contexts = test_contexts!("asahi_q_ts_test");
        let status = Arc::pin_init(VmStatus::new(), GFP_KERNEL).unwrap();

        // Compute A writes a timestamp (has pending ordered host publication).
        let (comp_a, pub_a) = test_entry(&contexts, &status, Some(true));
        let pub_a = pub_a.unwrap();
        PreparedPublication::new(pub_a.clone(), core::iter::empty())
            .unwrap()
            .activate();
        let compute_frontier = frontier([(1, comp_a)]);

        // Render B has no timestamps and covers Compute A: overlaps A via
        // firmware wait and chains its publication behind A.
        let order_b = Order {
            sequence: 1,
            wait_through: [None, Some(1)],
            tiling_wait_through: [None, None],
        };
        let plan_b = EnqueueOrdering::build(
            &none,
            &compute_frontier,
            order_b,
            Engine::Render,
            false,
            true,
        )
        .unwrap();
        assert!(plan_b.host_waits.is_empty());
        assert!(plan_b.has_firmware_waits);
        assert_eq!(plan_b.predecessors.len(), 1);

        let (rend_b, pub_b) = test_entry(&contexts, &status, Some(false));
        let pub_b = pub_b.unwrap();
        PreparedPublication::new(pub_b.clone(), plan_b.predecessors.iter().copied())
            .unwrap()
            .activate();
        let render_frontier = frontier([(1, rend_b)]);

        // Render C writes a timestamp and covers only Render B: chains its
        // publication behind B (disabling its firmware window in Completion::new)
        // instead of stalling on the host, so C still cannot publish or write
        // timestamps before A publishes through B.
        let order_c = Order {
            sequence: 2,
            wait_through: [Some(1), None],
            tiling_wait_through: [None, None],
        };
        let plan_c = EnqueueOrdering::build(
            &render_frontier,
            &compute_frontier,
            order_c,
            Engine::Render,
            false,
            true,
        )
        .unwrap();
        assert!(plan_c.host_waits.is_empty());
        assert!(!plan_c.has_firmware_waits && plan_c.firmware_sched_wait.is_none());
        assert_eq!(plan_c.predecessors.len(), 1);

        let (pub_c, fence_c) = Publication::test_pair(&contexts, &status, true).unwrap();
        PreparedPublication::new(pub_c.clone(), plan_c.predecessors.iter().copied())
            .unwrap()
            .activate();

        pub_b.finish(Ok([3, 4, 0, 0]));
        pub_c.finish(Ok([5, 6, 0, 0]));
        assert_eq!(fence_status(&fence_c), 0);

        pub_a.finish(Err(EIO));
        assert!(fence_status(&fence_c) < 0);
    }

    #[test]
    fn predecessor_failing_after_prune_propagates_to_same_engine_successor() {
        let contexts = test_contexts!("asahi_q_fail_test");
        let status = Arc::pin_init(VmStatus::new(), GFP_KERNEL).unwrap();

        let (comp_a, pub_a) = test_entry(&contexts, &status, Some(true));
        let pub_a = pub_a.unwrap();
        PreparedPublication::new(pub_a.clone(), core::iter::empty())
            .unwrap()
            .activate();

        let (rend_b, pub_b) = test_entry(&contexts, &status, Some(false));
        let pub_b = pub_b.unwrap();
        PreparedPublication::new(pub_b.clone(), core::iter::once(&pub_a))
            .unwrap()
            .activate();

        // Render B retires cleanly in hardware while waiting on Compute A, so
        // prune_frontier() sees B pending (`status() == 0`).
        pub_b.finish(Ok([1, 2, 0, 0]));
        assert_eq!(rend_b.status(), 0);

        // Compute A's deferred error publishes B's PRODUCER_FAILED after
        // prune_frontier() and before Render C selects its predecessors.
        pub_a.finish(Err(EIO));
        assert!(rend_b.status() < 0);

        let render_frontier = frontier([(1, rend_b)]);
        let compute_frontier = frontier([(1, comp_a)]);
        let order_c = Order {
            sequence: 2,
            wait_through: [Some(1), None],
            tiling_wait_through: [None, None],
        };
        let plan_c = EnqueueOrdering::build(
            &render_frontier,
            &compute_frontier,
            order_c,
            Engine::Render,
            false,
            true,
        )
        .unwrap();
        assert_eq!(plan_c.predecessors.len(), 1);

        let (pub_c, fence_c) = Publication::test_pair(&contexts, &status, false).unwrap();
        PreparedPublication::new(pub_c.clone(), plan_c.predecessors.iter().copied())
            .unwrap()
            .activate();
        pub_c.finish(Ok([3, 4, 0, 0]));
        assert!(fence_status(&fence_c) < 0);
    }

    #[test]
    fn query_access_waits_while_timestamped_overlap_chains_in_both_directions() {
        let none = frontier([]);
        let contexts = test_contexts!("asahi_q_dir_test");
        let status = Arc::pin_init(VmStatus::new(), GFP_KERNEL).unwrap();

        let (rend_a, pub_ra) = test_entry(&contexts, &status, Some(true));
        let pub_ra = pub_ra.unwrap();
        PreparedPublication::new(pub_ra.clone(), core::iter::empty())
            .unwrap()
            .activate();
        let rend_a_scheduled = rend_a.scheduled.raw();
        let rend_a_completed = rend_a.completed.raw();
        let render_frontier = frontier([(1, rend_a)]);

        // Render(ts) -> NO_QUERY_ACCESS Compute: overlaps in firmware and chains
        // ordered host publication instead of stalling on the host.
        let plan_rc = EnqueueOrdering::build(
            &none,
            &render_frontier,
            Order {
                sequence: 1,
                wait_through: [Some(1), None],
                tiling_wait_through: [None, None],
            },
            Engine::Compute,
            false,
            false,
        )
        .unwrap();
        assert!(plan_rc.host_waits.is_empty());
        assert!(plan_rc.has_firmware_waits);
        assert_eq!(plan_rc.firmware_sched_wait.unwrap().raw(), rend_a_scheduled);
        assert_eq!(plan_rc.predecessors.len(), 1);

        // Render(ts) -> query-accessing Compute: must host-wait until A publishes.
        let plan_rc_query = EnqueueOrdering::build(
            &none,
            &render_frontier,
            Order {
                sequence: 1,
                wait_through: [Some(1), None],
                tiling_wait_through: [None, None],
            },
            Engine::Compute,
            false,
            true,
        )
        .unwrap();
        assert_eq!(plan_rc_query.host_waits.len(), 1);
        assert_eq!(plan_rc_query.host_waits[0].raw(), rend_a_completed);
        assert!(!plan_rc_query.has_firmware_waits && plan_rc_query.firmware_sched_wait.is_none());

        let (comp_a, pub_ca) = test_entry(&contexts, &status, Some(true));
        let pub_ca = pub_ca.unwrap();
        PreparedPublication::new(pub_ca.clone(), core::iter::empty())
            .unwrap()
            .activate();
        let comp_a_scheduled = comp_a.scheduled.raw();
        let comp_a_completed = comp_a.completed.raw();
        let compute_frontier = frontier([(1, comp_a)]);

        // Compute(ts) -> Render: overlaps in firmware and chains publication.
        let plan_cr = EnqueueOrdering::build(
            &none,
            &compute_frontier,
            Order {
                sequence: 1,
                wait_through: [None, Some(1)],
                tiling_wait_through: [None, None],
            },
            Engine::Render,
            false,
            true,
        )
        .unwrap();
        assert!(plan_cr.host_waits.is_empty());
        assert!(plan_cr.has_firmware_waits);
        assert_eq!(plan_cr.firmware_sched_wait.unwrap().raw(), comp_a_scheduled);
        assert_eq!(plan_cr.predecessors.len(), 1);

        pub_ra.finish(Ok([1, 2, 0, 0]));
        pub_ca.finish(Ok([3, 4, 0, 0]));
    }

    #[test]
    fn settled_timestamp_free_publication_drops_contagion_and_host_waits() {
        let none = frontier([]);
        let contexts = test_contexts!("asahi_q_settle");
        let status = Arc::pin_init(VmStatus::new(), GFP_KERNEL).unwrap();

        let (rend_a, pub_a) = test_entry(&contexts, &status, Some(true));
        let pub_a = pub_a.unwrap();
        let rend_a_completed = rend_a.completed.raw();
        PreparedPublication::new(pub_a.clone(), core::iter::empty())
            .unwrap()
            .activate();

        let (mut comp_b, pub_b) = test_entry(&contexts, &status, Some(false));
        let pub_b = pub_b.unwrap();
        comp_b.timestamp_waits.push(rend_a.completed.clone(), GFP_KERNEL).unwrap();
        PreparedPublication::new(pub_b.clone(), core::iter::once(&pub_a))
            .unwrap()
            .activate();

        // While Render A is still pending, query-accessing Compute C host-waits
        // only on Render A's timestamp completion, not timestamp-free Compute B.
        let compute_frontier = frontier([(1, comp_b)]);
        let plan_before = EnqueueOrdering::build(
            &compute_frontier,
            &none,
            Order {
                sequence: 2,
                wait_through: [None, Some(1)],
                tiling_wait_through: [None, None],
            },
            Engine::Compute,
            false,
            true,
        )
        .unwrap();
        assert_eq!(plan_before.host_waits.len(), 1);
        assert_eq!(plan_before.host_waits[0].raw(), rend_a_completed);

        // Once Render A finishes cleanly, Compute B settles while still in flight:
        // neither a query-accessing Compute nor a cross-engine Render waits or
        // chains behind B.
        pub_a.finish(Ok([1, 2, 0, 0]));
        assert_eq!(rend_a.status(), 1);
        assert_eq!(compute_frontier.iter().next().unwrap().1.status(), 0);
        assert!(!pub_b.is_pending());

        let plan_query = EnqueueOrdering::build(
            &compute_frontier,
            &none,
            Order {
                sequence: 2,
                wait_through: [None, Some(1)],
                tiling_wait_through: [None, None],
            },
            Engine::Compute,
            false,
            true,
        )
        .unwrap();
        assert!(plan_query.host_waits.is_empty());
        assert!(plan_query.predecessors.is_empty());

        let plan_render = EnqueueOrdering::build(
            &none,
            &compute_frontier,
            Order {
                sequence: 2,
                wait_through: [None, Some(1)],
                tiling_wait_through: [None, None],
            },
            Engine::Render,
            false,
            true,
        )
        .unwrap();
        assert!(plan_render.host_waits.is_empty());
        assert!(plan_render.has_firmware_waits);
        assert!(plan_render.predecessors.is_empty());

        pub_b.finish(Ok([3, 4, 0, 0]));
    }

    #[test]
    fn failed_settled_same_engine_entry_adds_host_wait() {
        let none = frontier([]);
        let contexts = test_contexts!("asahi_q_settled_err");
        let status = Arc::pin_init(VmStatus::new(), GFP_KERNEL).unwrap();

        let (rend_a, pub_a) = test_entry(&contexts, &status, Some(true));
        let pub_a = pub_a.unwrap();
        PreparedPublication::new(pub_a.clone(), core::iter::empty())
            .unwrap()
            .activate();

        let (rend_b, pub_b) = test_entry(&contexts, &status, Some(false));
        let pub_b = pub_b.unwrap();
        let rend_b_completed = rend_b.completed.raw();
        PreparedPublication::new(pub_b.clone(), core::iter::once(&pub_a))
            .unwrap()
            .activate();

        // Render A completes cleanly, settling Render B; then Render B fails in
        // hardware after frontier pruning.
        pub_a.finish(Ok([1, 2, 0, 0]));
        assert!(!pub_b.is_pending());
        pub_b.finish(Err(EIO));
        assert!(rend_b.status() < 0);
        assert_eq!(rend_a.status(), 1);

        let render_frontier = frontier([(1, rend_b)]);
        let plan_c = EnqueueOrdering::build(
            &render_frontier,
            &none,
            Order {
                sequence: 2,
                wait_through: [Some(1), None],
                tiling_wait_through: [None, None],
            },
            Engine::Render,
            false,
            true,
        )
        .unwrap();
        assert!(plan_c.predecessors.is_empty());
        assert_eq!(plan_c.host_waits.len(), 1);
        assert_eq!(plan_c.host_waits[0].raw(), rend_b_completed);

        // Same sequence with ECANCELED and without an intervening `is_pending()`
        // probe between Render A succeeding and Render B failing.
        let (rend_a2, pub_a2) = test_entry(&contexts, &status, Some(true));
        let pub_a2 = pub_a2.unwrap();
        PreparedPublication::new(pub_a2.clone(), core::iter::empty())
            .unwrap()
            .activate();
        let (rend_b2, pub_b2) = test_entry(&contexts, &status, Some(false));
        let pub_b2 = pub_b2.unwrap();
        let rend_b2_completed = rend_b2.completed.raw();
        PreparedPublication::new(pub_b2.clone(), core::iter::once(&pub_a2))
            .unwrap()
            .activate();

        pub_a2.finish(Ok([1, 2, 0, 0]));
        pub_b2.finish(Err(ECANCELED));
        assert!(rend_b2.status() < 0);
        assert_eq!(rend_a2.status(), 1);

        let render_frontier2 = frontier([(1, rend_b2)]);
        let plan_c2 = EnqueueOrdering::build(
            &render_frontier2,
            &none,
            Order {
                sequence: 2,
                wait_through: [Some(1), None],
                tiling_wait_through: [None, None],
            },
            Engine::Render,
            false,
            true,
        )
        .unwrap();
        assert!(plan_c2.predecessors.is_empty());
        assert_eq!(plan_c2.host_waits.len(), 1);
        assert_eq!(plan_c2.host_waits[0].raw(), rend_b2_completed);
    }

    #[test]
    fn compute_with_outputs_and_no_predecessors_publishes_on_finish() {
        let contexts = test_contexts!("asahi_q_comp_pub");
        let status = Arc::pin_init(VmStatus::new(), GFP_KERNEL).unwrap();

        let empty = frontier([]);
        let plan = EnqueueOrdering::build(
            &empty,
            &empty,
            Order {
                sequence: 1,
                wait_through: [None, None],
                tiling_wait_through: [None, None],
            },
            Engine::Compute,
            false,
            false,
        )
        .unwrap();
        assert!(plan.predecessors.is_empty());
        assert!(plan.host_waits.is_empty());
        assert!(!plan.has_firmware_waits && plan.firmware_sched_wait.is_none());

        let (host_output, completed) = crate::g17::completion::HostOutput::test_pair(
            &contexts,
            &status,
            !plan.predecessors.is_empty(),
            true,
        )
        .unwrap();
        let publication = host_output
            .publication()
            .expect("compute with outputs uses ordered publication");
        PreparedPublication::new(publication, plan.predecessors.iter().copied())
            .unwrap()
            .activate();

        // Activation clears the sentinel with no predecessors, but does not
        // signal until the command finishes.
        assert_eq!(fence_status(&completed), 0);

        // Finishing publishes synchronously with no extra delay.
        host_output.finish(Ok([1, 2, 0, 0]), &status);
        assert!(fence_status(&completed) > 0);
    }

    #[test]
    fn no_query_access_compute_behind_render_chains_ordered_publication() {
        let none = frontier([]);
        let contexts = test_contexts!("asahi_q_comp_chain");
        let status = Arc::pin_init(VmStatus::new(), GFP_KERNEL).unwrap();

        let (rend_a, pub_a) = test_entry(&contexts, &status, Some(true));
        let pub_a = pub_a.unwrap();
        PreparedPublication::new(pub_a.clone(), core::iter::empty())
            .unwrap()
            .activate();
        let rend_a_scheduled = rend_a.scheduled.raw();
        let rend_a_completed = rend_a.completed.raw();
        let render_frontier = frontier([(1, rend_a)]);

        // NO_QUERY_ACCESS compute with no timestamp outputs behind Render A:
        // waits in firmware on A's scheduled fence and chains ordered publication.
        let plan_b = EnqueueOrdering::build(
            &none,
            &render_frontier,
            Order {
                sequence: 1,
                wait_through: [Some(1), None],
                tiling_wait_through: [None, None],
            },
            Engine::Compute,
            false,
            false,
        )
        .unwrap();
        assert!(plan_b.host_waits.is_empty());
        assert!(plan_b.has_firmware_waits);
        assert_eq!(plan_b.firmware_sched_wait.unwrap().raw(), rend_a_scheduled);
        assert_eq!(plan_b.predecessors.len(), 1);

        let (host_output_b, comp_b_completed) = crate::g17::completion::HostOutput::test_pair(
            &contexts,
            &status,
            !plan_b.predecessors.is_empty(),
            false,
        )
        .unwrap();
        let pub_b = host_output_b
            .publication()
            .expect("compute consumer behind publication uses ordered publication");
        PreparedPublication::new(pub_b, plan_b.predecessors.iter().copied())
            .unwrap()
            .activate();

        // Compute B finishes first, but its completion stays pending until Render A publishes.
        host_output_b.finish(Ok([3, 4, 0, 0]), &status);
        assert_eq!(fence_status(&comp_b_completed), 0);

        pub_a.finish(Ok([1, 2, 0, 0]));
        assert!(fence_status(&comp_b_completed) > 0);
    }

    #[test]
    fn multi_command_work_state_splits_on_limit_timestamps_and_query_access() {
        assert!(!work_state_split_before(0, WORK_STATE_BATCH_LIMIT, true, true));
        assert!(!work_state_split_before(WORK_STATE_BATCH_LIMIT - 1, WORK_STATE_BATCH_LIMIT, false, false));
        assert!(work_state_split_before(WORK_STATE_BATCH_LIMIT, WORK_STATE_BATCH_LIMIT, false, false));
        assert!(work_state_split_before(1, WORK_STATE_BATCH_LIMIT, true, false));
        assert!(work_state_split_before(1, WORK_STATE_BATCH_LIMIT, false, true));
        assert_eq!(work_state_batch_limit(32), 4);
        assert_eq!(work_state_batch_limit(64), 8);
    }

    #[test]
    fn query_access_waits_only_on_timestamp_writer_not_timestamp_free_chain() {
        let none = frontier([]);
        let contexts = test_contexts!("asahi_q_nots_chain");
        let status = Arc::pin_init(VmStatus::new(), GFP_KERNEL).unwrap();

        // Render A writes a timestamp; Render B has no timestamps and chains behind A.
        let (rend_a, pub_a) = test_entry(&contexts, &status, Some(true));
        let pub_a = pub_a.unwrap();
        let rend_a_completed = rend_a.completed.raw();
        PreparedPublication::new(pub_a.clone(), core::iter::empty())
            .unwrap()
            .activate();

        let (mut rend_b, pub_b) = test_entry(&contexts, &status, Some(false));
        let pub_b = pub_b.unwrap();
        let rend_b_scheduled = rend_b.scheduled.raw();
        let rend_b_completed = rend_b.completed.raw();
        rend_b.timestamp_waits.push(rend_a.completed.clone(), GFP_KERNEL).unwrap();
        PreparedPublication::new(pub_b.clone(), core::iter::once(&pub_a))
            .unwrap()
            .activate();

        let render_frontier = frontier([(1, rend_a), (2, rend_b)]);

        // Query-accessing Compute C covers both A and B while both are pending:
        // C must host-wait ONLY on A (the timestamp writer), and order behind B
        // in firmware so the GPU pipeline does not drain at B.
        let plan_c = EnqueueOrdering::build(
            &none,
            &render_frontier,
            Order {
                sequence: 1,
                wait_through: [Some(2), None],
                tiling_wait_through: [None, None],
            },
            Engine::Compute,
            false,
            true,
        )
        .unwrap();
        assert_eq!(plan_c.host_waits.len(), 1);
        assert_eq!(plan_c.host_waits[0].raw(), rend_a_completed);
        assert!(plan_c.has_firmware_waits);
        assert_eq!(plan_c.firmware_sched_wait.unwrap().raw(), rend_b_scheduled);

        pub_a.finish(Ok([1, 2, 0, 0]));
        pub_b.finish(Ok([3, 4, 0, 0]));
    }

    #[test]
    fn pruned_timestamp_waits_preserve_writers_across_outputs_and_rules() {
        let contexts = test_contexts!("asahi_q_ts_prune");
        let status = Arc::pin_init(VmStatus::new(), GFP_KERNEL).unwrap();
        let mut lists = lists();

        // A (Render 1, has_outputs) -> B (Render 2, has_outputs) -> C (Render 3, !has_outputs).
        // C covers B and A; B reaches A and writes outputs, so C inherits only B.completed
        // (whose publication is strictly ordered behind A).
        let (a_entry, pub_a) = test_entry(&contexts, &status, Some(true));
        let pub_a = pub_a.unwrap();
        let a_completed = a_entry.completed.raw();
        PreparedPublication::new(pub_a.clone(), core::iter::empty()).unwrap().activate();
        lists[0].reserve(1).unwrap();
        lists[0].push_within_capacity(1, a_entry).unwrap();

        let (b_entry, pub_b) = test_entry(&contexts, &status, Some(true));
        let pub_b = pub_b.unwrap();
        let b_completed = b_entry.completed.raw();
        {
            let plan_b = EnqueueOrdering::build(
                &lists[0],
                &lists[1],
                Order { sequence: 2, wait_through: [Some(1), None], tiling_wait_through: [None, None] },
                Engine::Render,
                false,
                true,
            )
            .unwrap();
            pub_b.set_reach(plan_b.reach);
            PreparedPublication::new(pub_b.clone(), plan_b.predecessors.iter().copied())
                .unwrap()
                .activate();
        }
        lists[0].reserve(1).unwrap();
        lists[0].push_within_capacity(2, b_entry).unwrap();

        {
            let plan_c = EnqueueOrdering::build(
                &lists[0],
                &lists[1],
                Order { sequence: 3, wait_through: [Some(2), None], tiling_wait_through: [None, None] },
                Engine::Render,
                false,
                true,
            )
            .unwrap();
            assert_eq!(plan_c.predecessors.len(), 1);
            assert_eq!(plan_c.inherited_timestamp_waits.len(), 1);
            assert_eq!(plan_c.inherited_timestamp_waits[0].raw(), b_completed);
        }

        // With host_waits == true (!cross_chain), Compute Q1 covering Render A does NOT
        // claim reach over Render, so a later Render D covering both Q1 and A still keeps A.
        let (q1_entry, pub_q1) = test_entry(&contexts, &status, Some(true));
        let pub_q1 = pub_q1.unwrap();
        let q1_completed = q1_entry.completed.raw();
        {
            let plan_q1 = EnqueueOrdering::build(
                &lists[1],
                &lists[0],
                Order { sequence: 1, wait_through: [Some(1), None], tiling_wait_through: [None, None] },
                Engine::Compute,
                true,
                false,
            )
            .unwrap();
            assert_eq!(plan_q1.reach[0], 0);
            assert_eq!(plan_q1.host_waits.len(), 1);
            assert_eq!(plan_q1.host_waits[0].raw(), a_completed);
            pub_q1.set_reach(plan_q1.reach);
            PreparedPublication::new(pub_q1.clone(), plan_q1.predecessors.iter().copied())
                .unwrap()
                .activate();
        }
        lists[1].reserve(1).unwrap();
        lists[1].push_within_capacity(1, q1_entry).unwrap();

        {
            let plan_d = EnqueueOrdering::build(
                &lists[0],
                &lists[1],
                Order { sequence: 4, wait_through: [Some(1), Some(1)], tiling_wait_through: [None, None] },
                Engine::Render,
                false,
                true,
            )
            .unwrap();
            assert_eq!(plan_d.predecessors.len(), 2);
            assert_eq!(plan_d.inherited_timestamp_waits.len(), 2);
            assert!(plan_d.inherited_timestamp_waits.iter().any(|f| f.raw() == a_completed));
            assert!(plan_d.inherited_timestamp_waits.iter().any(|f| f.raw() == q1_completed));
        }

        pub_a.finish(Ok([1, 2, 0, 0]));
        pub_b.finish(Ok([3, 4, 0, 0]));
        pub_q1.finish(Ok([5, 6, 0, 0]));
    }
}

#[kunit_tests(asahi_g17_render_early_budget)]
mod render_early_budget_tests {
    use super::{Engine, RenderEarlyBudget, MAX_INLINE_RENDERS_PER_SUBMIT};
    use crate::g17::job::{InlineDoorbellBackend, InlineDoorbellGuard};
    use kernel::prelude::*;

    struct DummyDoorbell;
    impl InlineDoorbellBackend for DummyDoorbell {
        type InlineDoorbell = ();
        fn begin_inline_doorbells(&self) {}
        fn flush_inline_doorbell(&self, _: &mut ()) -> Result {
            Ok(())
        }
    }

    #[test]
    fn small_render_submits_stay_synchronous() {
        for count in 1..=MAX_INLINE_RENDERS_PER_SUBMIT {
            let mut budget = RenderEarlyBudget::new(true);
            let mut started = [false; 2];
            let mut early = 0usize;
            for i in 0..count {
                let rem = count - 1 - i;
                assert!(budget.allow_early(Some(Engine::Render)));
                let has_later = budget.has_later_inline(Some(Engine::Render), rem);
                let defer = InlineDoorbellGuard::<DummyDoorbell>::should_defer(
                    started,
                    Some(Engine::Render),
                    has_later,
                );
                assert!(!defer);
                budget.note_result(Some(Engine::Render), true);
                started[Engine::Render.index()] = has_later;
                early += 1;
            }
            assert_eq!(early, count);
        }
    }

    #[test]
    fn multi_render_submit_bounds_head_and_flushes_before_tail() {
        let total = 11usize;
        let mut budget = RenderEarlyBudget::new(true);
        let mut started = [false; 2];
        let mut early = 0usize;
        let mut queued = 0usize;
        let mut head_deferred = 0usize;
        for i in 0..total {
            let rem = total - 1 - i;
            let allow = budget.allow_early(Some(Engine::Render));
            let has_later = budget.has_later_inline(Some(Engine::Render), rem);
            let defer = InlineDoorbellGuard::<DummyDoorbell>::should_defer(
                started,
                Some(Engine::Render),
                has_later,
            );
            if allow {
                if defer {
                    head_deferred += 1;
                }
                early += 1;
                budget.note_result(Some(Engine::Render), true);
                started[Engine::Render.index()] = has_later;
            } else {
                assert!(!has_later);
                assert!(!defer);
                queued += 1;
                budget.note_result(Some(Engine::Render), false);
                started = [false; 2];
            }
        }
        assert_eq!(early, MAX_INLINE_RENDERS_PER_SUBMIT);
        assert_eq!(queued, total - MAX_INLINE_RENDERS_PER_SUBMIT);
        assert_eq!(head_deferred, 0);
    }

    #[test]
    fn fallback_on_first_render_stops_remaining_probes() {
        let mut budget = RenderEarlyBudget::new(true);
        assert!(budget.allow_early(Some(Engine::Render)));
        budget.note_result(Some(Engine::Render), false);
        for rem in (0..4).rev() {
            assert!(!budget.allow_early(Some(Engine::Render)));
            assert!(!budget.has_later_inline(Some(Engine::Render), rem));
        }
        // Compute remains unaffected by a render fallback.
        assert!(budget.allow_early(Some(Engine::Compute)));
        assert!(budget.has_later_inline(Some(Engine::Compute), 1));
    }

    #[test]
    fn without_rt_scheduler_keeps_unbounded_behavior() {
        let mut budget = RenderEarlyBudget::new(false);
        for i in 0..11usize {
            let rem = 10 - i;
            assert!(budget.allow_early(Some(Engine::Render)));
            assert_eq!(budget.has_later_inline(Some(Engine::Render), rem), rem > 0);
            budget.note_result(Some(Engine::Render), i != 0);
        }
    }
}
