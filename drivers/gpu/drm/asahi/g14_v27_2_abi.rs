// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! G14 firmware queue and event records with no kernel or MMIO dependencies.

#[cfg(not(test))]
use kernel::prelude::kunit_tests;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum QueueError {
    Geometry,
    Full,
}

/// Compute the next producer after validating the shared cursor range and available space.
pub(crate) fn queue_head(
    capacity: u32,
    write: u32,
    retired: u32,
    count: u32,
) -> Result<u32, QueueError> {
    if capacity < 2
        || capacity > u16::MAX.into()
        || write >= capacity
        || retired >= capacity
        || count == 0
        || count >= capacity
    {
        return Err(QueueError::Geometry);
    }
    let free = (retired + capacity - write - 1) % capacity;
    if count > free {
        return Err(QueueError::Full);
    }
    Ok((write + count) % capacity)
}

/// Whether the retired cursor has passed a tracked target before the head.
/// Calls must track targets over fewer than `capacity` new entries.
pub(crate) fn render_cursor_reached(capacity: u32, head: u32, retired: u32, target: u32)
    -> Result<bool, QueueError>
{
    if !(2..=u32::from(u16::MAX)).contains(&capacity)
        || head >= capacity || retired >= capacity || target >= capacity
    {
        return Err(QueueError::Geometry);
    }
    let to_head = |index| (head + capacity - index) % capacity;
    Ok(to_head(retired) <= to_head(target))
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) struct GrowRequest {
    pub(crate) vm: u32,
    pub(crate) buffer: u32,
    pub(crate) counter: u32,
    pub(crate) subpipe: u32,
    pub(crate) halt_count: u64,
}

impl GrowRequest {
    pub(crate) fn decode([vm, buffer, counter, subpipe, halt_low, halt_high]: [u32; 6]) -> Self {
        Self {
            vm,
            buffer,
            counter,
            subpipe,
            halt_count: u64::from(halt_low) | (u64::from(halt_high) << 32),
        }
    }

    pub(crate) fn reply(self, granted: bool) -> [u32; 16] {
        const GROW_REPLY: u32 = 8;
        let mut record = [0; 16];
        record[..8].copy_from_slice(&[
            GROW_REPLY,
            u32::from(granted),
            self.buffer,
            self.vm,
            self.counter,
            self.subpipe,
            self.halt_count as u32,
            (self.halt_count >> 32) as u32,
        ]);
        record
    }
}

/// Control-object recovery words (the recovery block G16 and M3 answer in their FirmwareData):
/// the u64 recovery generation, which growth requests also carry; 0x10 on, the recovery phase
/// (firmware 1 -> host 2 -> firmware 3 -> host 0); the snapshot of the work the firmware
/// stopped, {flags u32, target u32} pairs, at the same offset as in the M3 object, up to the
/// next recovery field. Seen on the J473: a stopped tiler {0x1f, its next stamp}, a stopped
/// compute {0x7, its next stamp}.
pub(crate) const RECOVERY_GENERATION: usize = 0x4bf0;
pub(crate) const RECOVERY_PHASE: usize = 0x4c00;
pub(crate) const RECOVERY_SNAPSHOT: usize = 0x4298;
const RECOVERY_SNAPSHOT_END: usize = 0x4b20;
pub(crate) const RECOVERY_SNAPSHOT_ENTRIES: usize = (RECOVERY_SNAPSHOT_END - RECOVERY_SNAPSHOT) / 8;

/// A snapshot entry of a stopped tiler (valid + tiler bits): its TPC storage must be cleared
/// before the host answers phase 2, as G16 does.
pub(crate) const fn stopped_tiler(flags: u32) -> bool {
    flags & 9 == 9
}

/// What else a 27.2 G14 snapshot entry says (the G14S firmware's recovery handler fills one
/// entry per busy TA, 3D and compute kick slot): bit 1, the firmware attributed
/// the stop to this kick slot (a progress-check stop or a page fault whose VM matched it);
/// bit 2, the command's queue owner (queue +0x4c) is the owner of the attributed command; bit 3,
/// a TA command; bits 10:4, the command's completion stamp slot. The target word is the
/// command's stamp value. A stop the firmware could not attribute reports stamp slot -1 in its
/// event record and leaves bit 1 clear in every entry.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) struct SnapshotDetail {
    pub(crate) attributed: bool,
    pub(crate) same_owner: bool,
    pub(crate) tiler: bool,
    pub(crate) stamp_slot: u32,
}

pub(crate) const fn snapshot_detail(flags: u32) -> SnapshotDetail {
    SnapshotDetail {
        attributed: flags & 2 != 0,
        same_owner: flags & 4 != 0,
        tiler: flags & 8 != 0,
        stamp_slot: (flags >> 4) & 0x7f,
    }
}

/// The tracked work a recovery snapshot names. A snapshot entry's target is the completion
/// stamp the stopped command would have written (J473: compute stamp 0x7900 written, entry
/// {0x7, 0x7a00}; tiler stamp 0x2156500 written, entry {0x1f, 0x2156600}).
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum Stopped {
    /// The published render pair (either of its completion stamps).
    Render,
    /// The published compute command with this completion stamp.
    Compute(u32),
}

/// Attribution of one recovery round: every valid snapshot entry must name the same tracked,
/// unretired work, else the round is ambiguous and the caller fails all work (fail-stop).
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub(crate) struct Attribution {
    work: Option<Stopped>,
    ambiguous: bool,
}

impl Attribution {
    /// Adds a valid entry. `render` holds the published render pair's completion stamps;
    /// `compute(stamp)` says whether an unretired compute command carries that stamp.
    pub(crate) fn add(&mut self, flags: u32, target: u32, render: Option<[u32; 2]>,
                      compute: impl Fn(u32) -> bool) {
        let as_render = render.is_some_and(|stamps| stamps.contains(&target));
        // A stopped tiler can only be the render pair.
        let as_compute = !stopped_tiler(flags) && compute(target);
        let work = match (as_render, as_compute) {
            (true, false) => Stopped::Render,
            (false, true) => Stopped::Compute(target),
            _ => {
                self.ambiguous = true;
                return;
            }
        };
        match self.work {
            None => self.work = Some(work),
            Some(seen) if seen == work => {}
            Some(_) => self.ambiguous = true,
        }
    }

    /// The stopped work, if the round named exactly one tracked command.
    pub(crate) fn result(self) -> Option<Stopped> {
        if self.ambiguous { None } else { self.work }
    }
}

/// The published compute command a snapshot target names: the one, among commands the queue
/// has not retired (`ordinal > retired`), whose completion stamp is `stamp`. `flights` yields
/// each published command's (completion stamp, ordinal) in publication order. A command that
/// already retired is never blamed, even before the host has taken it off its list.
pub(crate) fn stopped_compute(
    flights: impl IntoIterator<Item = (u32, u64)>,
    retired: u64,
    stamp: u32,
) -> Option<usize> {
    flights.into_iter().position(|(s, ordinal)| s == stamp && ordinal > retired)
}

/// What the host does when a command ran past the driver's command timeout.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum TimeoutAction {
    /// The firmware has a recovery round open (phase 1): answer it, which blames the work it
    /// stopped by stamp and fails only that client.
    Recover,
    /// No round open: the firmware reported nothing and stopped nothing that the host can
    /// answer (a silent hang), or the handshake is in a state the host does not own. Failing
    /// all work is the last resort.
    FailAll,
}

/// The driver's command timeout is only a backstop for the firmware's own recovery: it fails
/// every client only when the firmware has no round open.
pub(crate) const fn command_timeout_action(phase: u32) -> TimeoutAction {
    match phase {
        1 => TimeoutAction::Recover,
        _ => TimeoutAction::FailAll,
    }
}

/// A further recovery round while stopped work drains must carry a new generation; the same
/// generation again means the host misread the handshake.
pub(crate) const fn new_round(previous: Option<u64>, generation: u64) -> bool {
    match previous {
        None => true,
        Some(p) => generation != p,
    }
}

/// Tells a fault or timeout report on the event ring that needs a recovery from one whose round
/// the host already answered.
///
/// The firmware posts the report, then opens the round (phase 1). The host can answer a round
/// before it reads its report: a further round opened while stopped work drains, or a round
/// found at a command timeout. That report is then still in the ring, and the next service pass
/// reads it after the firmware is back at phase 0. It must be consumed, not answered with a
/// wait for a phase 1 that never comes, which would fail all work.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub(crate) struct RecoveryLedger {
    /// Service passes that read fault or timeout records. One pass counts once, so a fault and
    /// a timeout posted for the same stop are one report.
    reports: u64,
    /// Rounds the host answered.
    answered: u64,
    /// Generation of the last round answered.
    last: Option<u64>,
}

impl RecoveryLedger {
    /// A service pass read fault or timeout records.
    pub(crate) fn report(&mut self) {
        self.reports = self.reports.saturating_add(1);
    }

    /// The host answered round `generation` (wrote phase 0).
    pub(crate) fn answered(&mut self, generation: u64) {
        self.answered = self.answered.saturating_add(1);
        self.last = Some(generation);
    }

    /// Generation of the last round answered: a round at phase 1 must carry another one
    /// (`new_round`).
    pub(crate) const fn last(&self) -> Option<u64> {
        self.last
    }

    /// With no new round open after a report: whether every report read so far has a round the
    /// host already answered. Then the report is stale and is consumed. Otherwise the firmware
    /// reported a stop without entering recovery.
    pub(crate) const fn report_answered(&self) -> bool {
        self.reports <= self.answered
    }

    /// Reports read and rounds answered so far, for a log line.
    pub(crate) const fn counts(&self) -> (u64, u64) {
        (self.reports, self.answered)
    }
}

/// Packets with stopped work one boot may keep (`Runtime::keep`). A kept packet pins its VM,
/// and with it one user UAT context, and a render one also pins its scene. The limit is half
/// the user contexts, so innocent clients keep the rest.
pub(crate) const QUARANTINE_LIMIT: usize = 31;

/// Whether one more packet with stopped work fits next to the `kept` ones. When it does not,
/// the caller fails all work, and everything published stays owned.
pub(crate) const fn quarantine_fits(kept: usize) -> bool {
    kept < QUARANTINE_LIMIT
}

/// Whether a packet's VM job guard may be released, so its mappings may change. That needs
/// none of its commands in a queue (`live`) and no stopped command of it kept (`kept`). The
/// firmware may still reach a stopped command's memory, so a kept packet stays owned for the
/// rest of the boot, whoever asks: retirement, `withdraw` or `fail_all`.
pub(crate) const fn guard_releasable(live: bool, kept: bool) -> bool {
    !live && !kept
}

/// Publications a pending packet may wait before its queue ranks one priority level higher
/// ([`pending_rank`]). Under sustained load a lower-priority queue still runs at least once per
/// `PENDING_AGE_TURNS` publications for each level it is behind, matching G16's queue aging.
pub(crate) const PENDING_AGE_TURNS: u64 = 64;

/// Pick rank of a pending packet, smaller wins: effective priority (`3 - urgency`, raised one
/// level for every [`PENDING_AGE_TURNS`] publications since the packet entered `pending` or its
/// queue was last served, whichever is later), then the turn its queue was last served.
pub(crate) const fn pending_rank(
    urgency: u8,
    entered: u64,
    queue_served: u64,
    turn: u64,
) -> (u8, u64) {
    let base = 3u8.saturating_sub(urgency);
    let since = if queue_served > entered { queue_served } else { entered };
    let waited = turn.saturating_sub(since);
    let boost = waited / PENDING_AGE_TURNS;
    let effective = if boost >= base as u64 { 0 } else { base - boost as u8 };
    (effective, queue_served)
}

/// Event ring record kinds.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum EventKind {
    /// 0: the firmware stopped on a GPU fault and entered recovery.
    Fault,
    /// 4: the firmware stopped work and entered recovery (slot at `TIMEOUT_SLOT_OFFSET`). On G14
    /// firmware 27.2 this is the only recovery report: the G14S and G14G recovery handlers
    /// post it for a command their progress check stopped and for a GPU page fault
    /// (interrupt status bit 35, fault status SGX +0xd8c0) alike; neither firmware posts kind 0.
    Timeout,
    /// 6: a buffer growth request.
    Grow,
    /// 7: the firmware rejected a channel record.
    ChannelError,
    /// Anything else (stage flags, statistics): nothing for the host to answer.
    Notification,
}

/// Byte offset of the slot a timeout record names: the completion stamp slot of the command the
/// firmware attributed the stop to (its JobMeta slot word: TA +0x89c, 3D +0xbe4, compute +0x824
/// on G14X), or -1 when it attributed the stop to no kick slot.
pub(crate) const TIMEOUT_SLOT_OFFSET: usize = 0x0c;

pub(crate) const fn event_kind(kind: u32) -> EventKind {
    match kind {
        0 => EventKind::Fault,
        4 => EventKind::Timeout,
        6 => EventKind::Grow,
        7 => EventKind::ChannelError,
        _ => EventKind::Notification,
    }
}

/// Globals words of the firmware's per-pipe progress checks and compute watchdog, which the
/// shared 0xe48-byte 27.2 Globals hold at the same offsets as the M3 and M4 27.2 runtimes write
/// them (`m3_power_26`, `g16/fw/initdata`), with the 13.5 names: 0x24 relaxed compute kill
/// timeout (ms), 0x78 command submission enabled, 0x998/0x99c/0x9a0 progress-check intervals
/// of 3D/TA/compute (firmware polls), 0x9c8 compute context-switch / soft-preempt watchdog
/// (~4 ms/tick, raised from 40 to 750 / ~3.0 s matching `g16/fw/initdata`), 0x9cc compute kill
/// / primary recovery watchdog (~4 ms/tick, raised from 50 to 800 / ~3.2 s so legitimate long
/// compute dispatches complete while real hangs still trigger firmware recovery well before
/// the 5 s host fail-stop), 0x9b8/0x9bc/0x9c0 the compute back-off words (0x9bc is the G15
/// layout's `cdm_backoff_timeout`), 0xe28. Left zero, the firmware's progress recovery (armed in
/// HwDataB) times out TA and compute work that runs past a poll within a second or two. The TA
/// interval is the 100 polls the M3 runtime uses for long vertex loops (`m3_config`), not 10.
pub(crate) const GLOBALS_PROGRESS: [(usize, u32); 11] = [
    (0x24, 3000),
    (0x78, 1),
    (0x998, 40),
    (0x99c, 100),
    (0x9a0, 250),
    (0x9b8, 2),
    (0x9bc, 40),
    (0x9c0, 5),
    (0x9c8, 750),
    (0x9cc, 800),
    (0xe28, 3),
];

/// Size of the 27.2 Globals object.
pub(crate) const GLOBALS_BYTES: usize = 0xe48;

/// Where the 27.2 compute command (type 3, 0x358 bytes) keeps the user timestamp pair: right
/// after the command time (+0x2c4) and the internal start/end pointers (+0x2cc), the order of
/// the 13.5 compute command and of the 27.2 render commands (vertex +0x5e4, fragment +0x948).
pub(crate) const COMPUTE_USER_TIMESTAMPS: usize = 0x2dc;

/// The 27.2 compute command's JobMeta flush_stamps word, after the completion stamp, firmware
/// stamp, stamp value and slot (+0x298..+0x2b4); the render commands keep it at the same place
/// of their JobMeta (vertex +0x5a0, fragment +0x904), and the M3 27.2 compute command sets it
/// when it does not coalesce. Set, the firmware flushes the command's stamps when it completes.
pub(crate) const COMPUTE_FLUSH_STAMPS: usize = 0x2b4;
/// The 13.5 compute JobParameters1 inside the 27.2 compute command.
pub(crate) const COMPUTE_JOB_PARAMETERS1: usize = 0x68;

/// The value of a 27.2 Timestamp operation's user word: like the 13.5 and the M3 27.2
/// operations it names the command's start/end pair of user destinations, not a destination.
/// Zero when the command has no user timestamps.
pub(crate) fn user_timestamp_pointer(pair_va: u64, pair: [u64; 2]) -> u64 {
    if pair == [0; 2] {
        0
    } else {
        pair_va
    }
}

/// Bytes of one command pool slot's pair in the kernel's render stamp page: a start and an end
/// stamp, written by the firmware in place of the render stage's user destinations.
pub(crate) const RENDER_STAMP_PAIR: usize = 16;

/// The firmware addresses of pool slot `slot`'s render stamp pair in a page of `slots` pairs
/// mapped at `base`, or `None` past the last pair.
pub(crate) fn render_stamp_pair(base: u64, slot: usize, slots: usize) -> Option<[u64; 2]> {
    if slot >= slots {
        return None;
    }
    let start = base.checked_add((slot * RENDER_STAMP_PAIR) as u64)?;
    Some([start, start.checked_add(8)?])
}

/// The pair a render stage's Timestamp operations write: the kernel's own pair whenever the
/// command asked for any stamp of that stage, so that no user stamp becomes visible before the
/// render retires; nothing otherwise. The host copies the pair at retirement
/// ([`retired_render_stamps`]).
pub(crate) fn redirect_render_stamps(user: [u64; 2], kernel: [u64; 2]) -> [u64; 2] {
    if user == [0; 2] { [0; 2] } else { kernel }
}

/// The stamps the host publishes at a render stage's retirement: those of the stage's user
/// destinations (`requested`), as the firmware wrote them into the kernel's pair (`written`). A
/// stamp the firmware left at zero is not published: the destination keeps its value, as when
/// the firmware wrote user destinations itself and skipped one.
pub(crate) fn retired_render_stamps(requested: [bool; 2], written: [u64; 2]) -> [Option<u64>; 2] {
    core::array::from_fn(|i| (requested[i] && written[i] != 0).then_some(written[i]))
}

fn put64(b: &mut [u8], at: usize, v: u64) {
    b[at..at + 8].copy_from_slice(&v.to_le_bytes());
}

fn put32(b: &mut [u8], at: usize, v: u32) {
    b[at..at + 4].copy_from_slice(&v.to_le_bytes());
}

/// Writes a compute helper program (binary: USC offset | 1, data, configuration) into the
/// 13.5 JobParameters1 at `parameters` of a 27.2 compute command, at the places the 13.5 G14
/// compute path fills: program +0x40, argument +0x48, configuration +0x50.
pub(crate) fn encode_compute_helper(cmd: &mut [u8], parameters: usize, binary: u32, data: u64,
                                    config: u32) {
    put32(cmd, parameters + 0x40, binary);
    put64(cmd, parameters + 0x48, data);
    put32(cmd, parameters + 0x50, config);
}

/// Where the 27.2 compute command keeps its sampler heap (u64), sampler count and sampler bound:
/// the 13.5 EncoderParams sampler words, 0x10 bytes further on as in the 27.2 fragment command
/// (13.5 0x8ac, 27.2 0x8bc). The firmware loads the same three words of every command type
/// into the data master's sampler state (TA 0x558/0x560/0x564, 3D 0x8bc/0x8c4/0x8c8, compute
/// here), the count and the bound as 11-bit fields. G14G offsets; `ComputeLayout::samplers`
/// has the family's heap.
pub(crate) const COMPUTE_SAMPLER_HEAP: usize = 0x284;
pub(crate) const COMPUTE_SAMPLER_COUNT: usize = 0x28c;
pub(crate) const COMPUTE_SAMPLER_MAX: usize = 0x290;

/// The sampler bound the 13.5 compute command stores next to the count: the count plus one,
/// or zero without samplers.
pub(crate) fn compute_sampler_max(count: u32) -> u32 {
    if count == 0 {
        0
    } else {
        count + 1
    }
}

/// Writes the sampler heap of a zeroed 27.2 compute command whose heap word is at `heap_at`
/// (`ComputeLayout::samplers`). A command without samplers (heap and count zero) keeps the
/// words zero. The caller has validated the heap: at most 1024 samplers, both fields set or
/// both zero.
pub(crate) fn encode_compute_samplers(cmd: &mut [u8], heap_at: usize, heap: u64, count: u32) {
    put64(cmd, heap_at, heap);
    put32(cmd, heap_at + (COMPUTE_SAMPLER_COUNT - COMPUTE_SAMPLER_HEAP), count);
    put32(cmd, heap_at + (COMPUTE_SAMPLER_MAX - COMPUTE_SAMPLER_HEAP), compute_sampler_max(count));
}

/// Writes the user timestamp pair of a zeroed 27.2 compute command at `cmd_va`, whose pair is
/// at `pair_at` (`ComputeLayout::user_timestamps`), and returns the Timestamp operations' user
/// word ([`user_timestamp_pointer`]).
pub(crate) fn encode_compute_timestamps(cmd: &mut [u8], pair_at: usize, cmd_va: u64,
                                        timestamps: [u64; 2]) -> u64 {
    put64(cmd, pair_at, timestamps[0]);
    put64(cmd, pair_at + 8, timestamps[1]);
    user_timestamp_pointer(cmd_va + pair_at as u64, timestamps)
}

/// How a family's 27.2 compute command hands the firmware the CDM setup of its dispatch.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum ComputeSetup {
    /// G14G: the 13.5 G14 JobParameters1 at `parameters`, which StartCompute names at record
    /// +0xc, and the word StartCompute names at +0x4 (13.5 RunCompute.unk_pointee) at
    /// `pointee`. The firmware programs the CDM from JobParameters1.
    Parameters { pointee: usize, parameters: usize },
    /// G14X: a CDM register list at `registers` (the 13.5 G14X RunCompute.registers), which
    /// StartCompute names at record +0x14 and whose words the firmware hands to the CDM; the
    /// helper configuration again at `helper_config`, where the G14S post-processing callback
    /// tests its bit 6 (the G14G one reads JobParameters1 +0x50); and JobParameters2's CDM
    /// configuration word (13.5 unk_g14x) at `cdm_config`, which the firmware adds to the list
    /// when it resumes the dispatch. StartCompute names neither JobParameters1 nor
    /// unk_pointee: record +0x4 and +0xc stay zero.
    Registers { registers: usize, helper_config: usize, cdm_config: usize },
}

/// Where a family's compute command and its StartCompute record name the completion event's
/// slot and the work queue's index in the command's tracking record.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum ComputeSlots {
    /// G14G, as its encoder has always written them: the event slot in JobMeta +0x18 and in
    /// StartCompute +0x34; JobMeta +0x14 stays zero.
    Combined,
    /// G14X. JobMeta +0x10 holds the event's (stamp value, slot) pair, so the slot lands in
    /// JobMeta +0x14, and JobMeta +0x18 holds the work queue's index ([`COMPUTE_QUEUE_INDEX`]).
    /// StartCompute carries the index at +0x3c and the slot at `start_slot` (+0x170). The G14S
    /// firmware indexes its per-slot table with that StartCompute byte and the tracking record
    /// with the index (its post-processing sets a bit of tracking +0x70 and a pointer at
    /// tracking +0x74 + 8 * index).
    Split { start_slot: usize },
}

/// The index of a compute work queue among its command queue's compute work queues, which the
/// firmware uses to index the command's tracking record: a command queue's first compute work
/// queue is 0. Each of our compute commands has a tracking record of its own, as the first
/// queue of a command queue.
pub(crate) const COMPUTE_QUEUE_INDEX: u32 = 0;
/// The G14S firmware's event slot table: its queue scan indexes the table's 128 entries
/// with the low byte of the command's event slot, so a G14X slot must be below this.
pub(crate) const EVENT_SLOTS: u32 = 128;

/// Where a family's 27.2 compute command (type 3) and its stream keep the words the compute
/// encoder writes or names, and what the firmware cache-maintains.
///
/// G14G (T8112) keeps the 13.5 G14 JobParameters1 at +0x68. The G14X (T6020) command carries
/// a register list at +0x20 instead and has everything from the G14G +0x1c8 on (the stream
/// pointer, JobParameters2, EncoderParams, JobMeta, the timestamp words and the dependency
/// latch) 0x578 bytes later (`COMPUTE_G14X_TAIL`); the G14S firmware reads each of them there
/// (its command parser, its microsequence handlers, its per-command sampler setup and its
/// post-processing callback).
/// The command header (+0x0..+0x18) is the same in both.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) struct ComputeLayout {
    /// Bytes of the command: what the firmware cache-maintains before it parses the command
    /// and after it retires it.
    pub(crate) command_bytes: usize,
    pub(crate) setup: ComputeSetup,
    /// The stream's VA (u64), its size (u32) at +8.
    pub(crate) stream: usize,
    /// The 13.5 JobParameters2, which StartCompute and FinishCompute name.
    pub(crate) job_parameters2: usize,
    /// JobParameters2's preemption buffer (u64), the CDM control stream end (u64) at +8.
    pub(crate) preempt: usize,
    /// The EncoderParams mask word (all ones), which the firmware clamps to 14 bits and hands
    /// the CDM with the word before it.
    pub(crate) encoder_mask: usize,
    /// The sampler heap ([`encode_compute_samplers`]).
    pub(crate) samplers: usize,
    /// JobMeta: completion stamp (u64), firmware stamp (u64) at +8, stamp value at +0x10, then
    /// the words `slots` places; flush_stamps at `flush_stamps`.
    pub(crate) job_meta: usize,
    pub(crate) slots: ComputeSlots,
    pub(crate) flush_stamps: usize,
    /// The command time the Timestamp operations name at +0x4.
    pub(crate) command_time: usize,
    /// The kernel start/end timestamp pointers the Timestamp operations name at +0xc/+0x14.
    pub(crate) timestamps: usize,
    /// The user timestamp pair ([`encode_compute_timestamps`]).
    pub(crate) user_timestamps: usize,
    /// The two words the Timestamp operations name at +0x2c and +0x34.
    pub(crate) timestamp_words: [usize; 2],
    /// The word FinishCompute names at +0x79.
    pub(crate) finish_word: usize,
    /// The command-local dependency latch: its pointer (u64), the enable word at +8; the
    /// firmware stores the word after it (`start_flag`) through the pointer.
    pub(crate) latch: usize,
    /// The flag word StartCompute (+0x158 on G14G) and FinishCompute (+0x71) name (13.5
    /// RunCompute.unk_flag); zero has StartCompute run the dispatch.
    pub(crate) start_flag: usize,
    /// Bytes the family's StartCompute record inserts at +0x14 (the register list pointer):
    /// every G14G StartCompute word from +0x14 on is this much later.
    pub(crate) start_shift: usize,
    /// The stream's wait-for-idle operation between the two Timestamp operations.
    pub(crate) wait_for_idle: u32,
}

/// Command type of a 27.2 compute command.
const COMPUTE_COMMAND: u32 = 3;
/// Stream operations: StartCompute (11), Timestamp (3, bit 31 set on the start operation),
/// FinishCompute (12) and the stream's end.
const START_COMPUTE: u32 = 11;
const TIMESTAMP: u32 = 3;
const TIMESTAMP_START: u32 = 1 << 31;
const FINISH_COMPUTE: u32 = 12;
pub(crate) const STREAM_END: u32 = 0x4000_0002;
/// Sizes of the stream operations the firmware steps over: the G14G StartCompute, a Timestamp
/// operation, a one-word operation (wait-for-idle, end) and FinishCompute.
const START_COMPUTE_BYTES: usize = 0x16c;
const TIMESTAMP_BYTES: usize = 0x4c;
const WORD_OP_BYTES: usize = 4;
const FINISH_COMPUTE_BYTES: usize = 0x84;
/// The stream size the command names is rounded up to 64 bytes.
const STREAM_ALIGN: usize = 0x40;
/// Command buffers are allocated in multiples of the G14G boot command's 0x400 bytes.
const COMMAND_BUFFER_GRANULE: usize = 0x400;

/// G14G StartCompute words (record offsets; `ComputeLayout::start_shift` moves those from +0x14
/// on): the 13.5 unk_pointer and job_params1 (+0x4, +0xc), stats, queue, VM slot, unk_28, the
/// tracking slot, JobParameters2, the flag word and the sequence.
const START_POINTEE: usize = 0x04;
const START_PARAMETERS: usize = 0x0c;
pub(crate) const START_REGISTERS: usize = 0x14;
const START_STATE: usize = 0x14;
const START_QUEUE: usize = 0x1c;
const START_CONTEXT: usize = 0x24;
const START_UNK_28: usize = 0x28;
const START_SLOT: usize = 0x34;
const START_JOB_PARAMETERS2: usize = 0x3c;
const START_FLAG: usize = 0x158;
const START_SEQUENCE: usize = 0x160;
/// The G14X StartCompute's last word, the event slot (the command's slot word at +0x824; the
/// G14S firmware reads it as a byte).
const START_EVENT_SLOT_G14X: usize = 0x170;

/// The G14G 27.2 compute command (0x358 bytes): JobParameters1 at +0x68 (13.5 G14 values for
/// its unk_38 and unk_58 below), then the 13.5 RunCompute words that follow it.
pub(crate) const COMPUTE_G14G: ComputeLayout = ComputeLayout {
    command_bytes: 0x358,
    setup: ComputeSetup::Parameters { pointee: 0x18, parameters: COMPUTE_JOB_PARAMETERS1 },
    stream: 0x1e8,
    job_parameters2: 0x1f4,
    preempt: 0x220,
    encoder_mask: 0x270,
    samplers: COMPUTE_SAMPLER_HEAP,
    job_meta: 0x298,
    slots: ComputeSlots::Combined,
    flush_stamps: COMPUTE_FLUSH_STAMPS,
    command_time: 0x2c4,
    timestamps: 0x2cc,
    user_timestamps: COMPUTE_USER_TIMESTAMPS,
    timestamp_words: [0x314, 0x264],
    finish_word: 0x304,
    latch: 0x334,
    start_flag: 0x340,
    start_shift: 0,
    // The 13.5 WaitForIdle on the compute pipe (op 0, pipe bit 15 in bits 23:8).
    wait_for_idle: 0x0080_0000,
};

/// The G14G offset from which the G14X compute command is `COMPUTE_G14X_TAIL` bytes later
/// (the end of the G14G JobParameters1, +0x68 + 0x160).
const COMPUTE_TAIL_START: usize = 0x1c8;
const COMPUTE_G14X_TAIL: usize = 0x578;

const fn g14x(g14g: usize) -> usize {
    assert!(g14g >= COMPUTE_TAIL_START);
    g14g + COMPUTE_G14X_TAIL
}

/// The 13.5 JobParameters2 unk_g14x word: the CDM configuration on G14X.
const JOB_PARAMETERS2_CDM_CONFIG: usize = 0x5c;

/// The G14X 27.2 compute command (0x8e0 bytes, the size the G14S firmware cache-maintains).
pub(crate) const COMPUTE_G14X: ComputeLayout = ComputeLayout {
    command_bytes: 0x8e0,
    // The register list right after the header, the helper configuration (register
    // 0x11f81's value) at +0x758; the CDM configuration (register 0x1a440's value) at
    // JobParameters2 +0x5c, the 13.5 unk_g14x.
    setup: ComputeSetup::Registers {
        registers: 0x20,
        helper_config: 0x758,
        cdm_config: g14x(COMPUTE_G14G.job_parameters2) + JOB_PARAMETERS2_CDM_CONFIG,
    },
    stream: g14x(COMPUTE_G14G.stream),
    job_parameters2: g14x(COMPUTE_G14G.job_parameters2),
    preempt: g14x(COMPUTE_G14G.preempt),
    encoder_mask: g14x(COMPUTE_G14G.encoder_mask),
    samplers: g14x(COMPUTE_G14G.samplers),
    job_meta: g14x(COMPUTE_G14G.job_meta),
    slots: ComputeSlots::Split { start_slot: START_EVENT_SLOT_G14X },
    flush_stamps: g14x(COMPUTE_G14G.flush_stamps),
    command_time: g14x(COMPUTE_G14G.command_time),
    timestamps: g14x(COMPUTE_G14G.timestamps),
    user_timestamps: g14x(COMPUTE_G14G.user_timestamps),
    timestamp_words: [g14x(COMPUTE_G14G.timestamp_words[0]), g14x(COMPUTE_G14G.timestamp_words[1])],
    finish_word: g14x(COMPUTE_G14G.finish_word),
    latch: g14x(COMPUTE_G14G.latch),
    start_flag: g14x(COMPUTE_G14G.start_flag),
    // StartCompute carries the register list pointer at +0x14 and the stats at +0x1c; the
    // G14S firmware steps 0x174 bytes over the record.
    start_shift: 8,
    // The wait for idle is one word, operation 1. The G14S microsequence has no operation 0.
    wait_for_idle: 1,
};

impl ComputeLayout {
    /// The StartCompute record's size.
    pub(crate) const fn start_bytes(&self) -> usize {
        START_COMPUTE_BYTES + self.start_shift
    }
    /// Stream offsets of the start Timestamp, the wait-for-idle, the end Timestamp,
    /// FinishCompute and the end operation.
    pub(crate) const fn stream_ops(&self) -> [usize; 5] {
        let wait = self.start_bytes() + TIMESTAMP_BYTES;
        let finish = wait + WORD_OP_BYTES + TIMESTAMP_BYTES;
        [self.start_bytes(), wait, wait + WORD_OP_BYTES, finish, finish + FINISH_COMPUTE_BYTES]
    }
    /// The stream size the command names: its operations, rounded to `STREAM_ALIGN`.
    pub(crate) const fn stream_bytes(&self) -> usize {
        (self.stream_ops()[4] + WORD_OP_BYTES).next_multiple_of(STREAM_ALIGN)
    }
    /// The bytes to allocate for one command buffer.
    pub(crate) const fn command_buffer_bytes(&self) -> usize {
        self.command_bytes.next_multiple_of(COMMAND_BUFFER_GRANULE)
    }
}

/// G14X register list (13.5 G14X RunCompute.registers): up to 128 writes of 12 bytes
/// (register number, value), then 0x100 bytes where StartCompute puts the
/// MCache ranges of the command's attachments, the list's own VA at +0x700 and the write count
/// (u16) at +0x708. The firmware hands the CDM the VA and the count (SGX +0xc048) after it
/// has appended its own writes (0x10201, 0x10428, and on a resume 0x1a440) after ours.
const REGISTER_LIST_ENTRIES: usize = 128;
const REGISTER_WRITE_BYTES: usize = 12;
const REGISTER_LIST_SELF: usize = 0x700;
const REGISTER_LIST_COUNT: usize = 0x708;

/// The G14X CDM registers a compute command sets (with the 13.5 G14X compute list's names).
/// Bit 0 of a number is a flag bit the list stores with it.
const CDM_PREEMPT_BUFFER: u32 = 0x1a510;
const CDM_CONTROL_STREAM_BASE: u32 = 0x1a420;
const CDM_PREEMPT_BUFFERS: [u32; 4] = [0x1a4d0, 0x1a4d8, 0x1a4e0, 0x1a4e8];
const USC_EXEC_BASE_CP: u32 = 0x10071;
const CDM_HELPER_PROGRAM: u32 = 0x11841;
const CDM_HELPER_ARGUMENT: u32 = 0x11849;
const CDM_HELPER_CONFIG: u32 = 0x11f81;
const CDM_CONFIG: u32 = 0x1a440;
/// The 13.5 JobParameters1 iogpu_unk_40 (the descriptor's 5-bit field; zero as the G14G
/// command leaves it).
const CDM_HELPER_UNK: u32 = 0x12091;
/// Two registers that carry the command's identifier (+0x830, low half) and the
/// descriptor's encoder index (high half); both are zero here, as the G14G command leaves its
/// identifier (+0x2b8) zero.
const CDM_IDENTIFIERS: [u32; 2] = [0x1a540, 0x014a9];
/// The CDM configuration (register 0x1a440 and JobParameters2 +0x5c): the 13.5 G14X compute
/// value.
pub(crate) const CDM_CONFIG_G14X: u64 = 0x24201;
/// The writes `compute_registers` produces; the firmware appends up to four of its own.
pub(crate) const COMPUTE_REGISTERS: usize = 14;
const _: () = assert!(COMPUTE_REGISTERS + 4 <= REGISTER_LIST_ENTRIES);
const _: () = assert!(REGISTER_WRITE_BYTES * REGISTER_LIST_ENTRIES <= REGISTER_LIST_SELF);

/// The register writes of a G14X compute command, in list order.
pub(crate) fn compute_registers(c: &ComputeCommand) -> [(u32, u64); COMPUTE_REGISTERS] {
    let p2 = c.preempt + c.preempt1;
    [
        (CDM_PREEMPT_BUFFER, c.preempt),
        (CDM_CONTROL_STREAM_BASE, c.cdm_base),
        (CDM_PREEMPT_BUFFERS[0], p2),
        (CDM_PREEMPT_BUFFERS[1], p2 + 8),
        (CDM_PREEMPT_BUFFERS[2], p2 + 16),
        (CDM_PREEMPT_BUFFERS[3], p2 + 24),
        (USC_EXEC_BASE_CP, c.usc_base),
        (CDM_HELPER_PROGRAM, u64::from(c.helper_binary)),
        (CDM_HELPER_ARGUMENT, c.helper_data),
        (CDM_HELPER_CONFIG, u64::from(c.helper_config)),
        (CDM_CONFIG, CDM_CONFIG_G14X),
        (CDM_HELPER_UNK, 0),
        (CDM_IDENTIFIERS[0], 0),
        (CDM_IDENTIFIERS[1], 0),
    ]
}

/// Writes `writes` and the trailer of the register list at `at` of a zeroed command at
/// `cmd_va`.
fn put_register_list(cmd: &mut [u8], at: usize, cmd_va: u64, writes: &[(u32, u64)]) {
    for (i, &(number, value)) in writes.iter().enumerate() {
        put32(cmd, at + REGISTER_WRITE_BYTES * i, number);
        put64(cmd, at + REGISTER_WRITE_BYTES * i + 4, value);
    }
    put64(cmd, at + REGISTER_LIST_SELF, cmd_va + at as u64);
    cmd[at + REGISTER_LIST_COUNT..at + REGISTER_LIST_COUNT + 2]
        .copy_from_slice(&(writes.len() as u16).to_le_bytes());
}

/// Everything one 27.2 compute command names: where it and its stream live, the queue it runs
/// on and the dispatch.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct ComputeCommand {
    pub(crate) cmd_va: u64,
    pub(crate) stream_va: u64,
    /// The command-buffer tracking slot.
    pub(crate) tracking: u64,
    /// The kernel timestamp pair (start, end) and, at +0x20, the dependency latch.
    pub(crate) timestamps: u64,
    /// The firmware queue, its event slot, stamp pointers and the data master state.
    pub(crate) queue: u64,
    pub(crate) slot: u32,
    pub(crate) stamp: u64,
    pub(crate) fw_stamp: u64,
    pub(crate) compute_state: u64,
    pub(crate) stamp_value: u32,
    pub(crate) context: u32,
    pub(crate) sequence: u64,
    pub(crate) cdm_base: u64,
    pub(crate) cdm_end: u64,
    pub(crate) usc_base: u64,
    /// The preemption buffer, and the offset of its buffers 2 to 5 (13.5 layout).
    pub(crate) preempt: u64,
    pub(crate) preempt1: u64,
    pub(crate) user_timestamps: [u64; 2],
    pub(crate) helper_binary: u32,
    pub(crate) helper_data: u64,
    pub(crate) helper_config: u32,
    pub(crate) sampler_heap: u64,
    pub(crate) sampler_count: u32,
}

/// Where the dependency latch lies in the kernel timestamp block.
const LATCH_IN_TIMESTAMPS: u64 = 0x20;
/// The 13.5 G14 JobParameters1 unk_38 and unk_58 values.
const PARAMETERS_UNK_38: u64 = 0x8c60;
const PARAMETERS_UNK_58: u64 = 1;

/// Encodes a type-3 compute command and its start/finish stream in the family's layout. Both
/// buffers must be zeroed. Returns `false`, writing nothing, if either is too small or if a
/// G14X event slot is not below [`EVENT_SLOTS`].
pub(crate) fn encode_compute(l: &ComputeLayout, cmd: &mut [u8], stream: &mut [u8],
                             c: &ComputeCommand) -> bool {
    if cmd.len() < l.command_bytes || stream.len() < l.stream_bytes() {
        return false;
    }
    let (meta_slot, start_slot) = match l.slots {
        ComputeSlots::Combined => (None, None),
        ComputeSlots::Split { start_slot } => (Some(c.slot), Some(start_slot)),
    };
    if meta_slot.is_some() && c.slot >= EVENT_SLOTS {
        return false;
    }
    put32(cmd, 0, COMPUTE_COMMAND);
    put64(cmd, 4, c.sequence);
    put32(cmd, 0xc, c.context);
    put64(cmd, 0x10, c.tracking);
    let p2 = c.preempt + c.preempt1;
    match l.setup {
        ComputeSetup::Parameters { parameters, .. } => {
            for (at, v) in [(0x00, c.preempt), (0x08, c.cdm_base), (0x10, p2), (0x18, p2 + 8),
                            (0x20, p2 + 16), (0x28, p2 + 24), (0x30, c.usc_base),
                            (0x38, PARAMETERS_UNK_38), (0x58, PARAMETERS_UNK_58)] {
                put64(cmd, parameters + at, v);
            }
        }
        ComputeSetup::Registers { registers, helper_config, cdm_config } => {
            put_register_list(cmd, registers, c.cmd_va, &compute_registers(c));
            put64(cmd, helper_config, u64::from(c.helper_config));
            put64(cmd, cdm_config, CDM_CONFIG_G14X);
        }
    }
    put64(cmd, l.stream, c.stream_va);
    put32(cmd, l.stream + 8, l.stream_bytes() as u32);
    // 13.5 JobParameters2: preemption buffer and CDM end; EncoderParams mask.
    put64(cmd, l.preempt, c.preempt);
    put64(cmd, l.preempt + 8, c.cdm_end);
    put32(cmd, l.encoder_mask, u32::MAX);
    put64(cmd, l.job_meta, c.stamp);
    put64(cmd, l.job_meta + 8, c.fw_stamp);
    put32(cmd, l.job_meta + 0x10, c.stamp_value);
    if let Some(slot) = meta_slot {
        put32(cmd, l.job_meta + 0x14, slot);
    }
    put32(cmd, l.job_meta + 0x18, meta_slot.map_or(c.slot, |_| COMPUTE_QUEUE_INDEX));
    // flush_stamps, as the render commands and the M3 27.2 compute command set it.
    put32(cmd, l.flush_stamps, 1);
    put64(cmd, l.timestamps, c.timestamps);
    put64(cmd, l.timestamps + 8, c.timestamps + 8);
    // Command-local dependency latch, enabled with seed 0; the firmware clears 0x10 bytes
    // through the pointer.
    put32(cmd, l.latch + 8, 1);
    put64(cmd, l.latch, c.timestamps + LATCH_IN_TIMESTAMPS);
    let user = encode_compute_timestamps(cmd, l.user_timestamps, c.cmd_va, c.user_timestamps);
    if let ComputeSetup::Parameters { parameters, .. } = l.setup {
        encode_compute_helper(cmd, parameters, c.helper_binary, c.helper_data, c.helper_config);
    }
    encode_compute_samplers(cmd, l.samplers, c.sampler_heap, c.sampler_count);

    let s = l.start_shift;
    put32(stream, 0, START_COMPUTE);
    // 13.5 StartCompute.unk_28, at the same place in this layout (the 13.5 G14 path writes 1).
    put32(stream, START_UNK_28 + s, 1);
    put64(stream, START_SEQUENCE + s, c.sequence);
    match l.setup {
        ComputeSetup::Parameters { pointee, parameters } => {
            put64(stream, START_POINTEE, c.cmd_va + pointee as u64);
            put64(stream, START_PARAMETERS, c.cmd_va + parameters as u64);
        }
        ComputeSetup::Registers { registers, .. } => {
            put64(stream, START_REGISTERS, c.cmd_va + registers as u64);
        }
    }
    put64(stream, START_STATE + s, c.compute_state);
    put64(stream, START_QUEUE + s, c.queue);
    put32(stream, START_CONTEXT + s, c.context);
    put32(stream, START_SLOT + s, start_slot.map_or(c.slot, |_| COMPUTE_QUEUE_INDEX));
    if let Some(at) = start_slot {
        put32(stream, at, c.slot);
    }
    put64(stream, START_JOB_PARAMETERS2 + s, c.cmd_va + l.job_parameters2 as u64);
    put64(stream, START_FLAG + s, c.cmd_va + l.start_flag as u64);
    let [first, wait, second, finish, end] = l.stream_ops();
    for (at, op, selected) in [(first, TIMESTAMP | TIMESTAMP_START, l.timestamps),
                               (second, TIMESTAMP, l.timestamps + 8)] {
        put32(stream, at, op);
        put64(stream, at + 0x04, c.cmd_va + l.command_time as u64);
        put64(stream, at + 0x0c, c.cmd_va + l.timestamps as u64);
        put64(stream, at + 0x14, c.cmd_va + selected as u64);
        put64(stream, at + 0x1c, c.queue);
        put64(stream, at + 0x24, user);
        put64(stream, at + 0x2c, c.cmd_va + l.timestamp_words[0] as u64);
        put64(stream, at + 0x34, c.cmd_va + l.timestamp_words[1] as u64);
    }
    put32(stream, wait, l.wait_for_idle);
    put32(stream, finish, FINISH_COMPUTE);
    put64(stream, finish + 4, c.compute_state);
    put64(stream, finish + 0x0c, c.queue);
    put32(stream, finish + 0x14, c.context);
    put64(stream, finish + 0x18, c.cmd_va + l.job_parameters2 as u64);
    put64(stream, finish + 0x2c, c.fw_stamp);
    put32(stream, finish + 0x34, c.stamp_value);
    // Branch back to StartCompute when the firmware restarts the command.
    put32(stream, finish + 0x5c, (-(finish as i32)) as u32);
    put64(stream, finish + 0x71, c.cmd_va + l.start_flag as u64);
    put64(stream, finish + 0x79, c.cmd_va + l.finish_word as u64);
    put32(stream, end, STREAM_END);
    true
}

/// The command buffer a pool slot uses: each slot owns two, `2 * slot` and `2 * slot + 1`,
/// and alternates between them. The firmware may still read a retired command's JobMeta for
/// stamp stores it queued after it unlinked the slot, so a slot's next command must not
/// overwrite it.
pub(crate) fn pool_command(slot: usize, second: bool) -> usize {
    2 * slot + usize::from(second)
}

/// Whether slot `slot`'s next command goes to its second buffer: the one it did not last
/// publish, given one bit per slot set when the last published command used the second.
/// Encoding does not change the bits, so a command that is encoded but never published is
/// replaced in the same spare buffer.
pub(crate) fn spare_buffer(published: u64, slot: usize) -> bool {
    published & (1 << slot) == 0
}

/// Whether slot `slot`'s last published command used its second buffer: the complement of
/// [`spare_buffer`], used by retirement and registration queries to inspect the published
/// tracking record and cursor while leaving the spare untouched.
pub(crate) fn published_buffer(published: u64, slot: usize) -> bool {
    published & (1 << slot) != 0
}

/// Outcome of attempting to enable optional runtime idle power-off after `keep-powered` and
/// the boot job already succeeded.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum StartupIdlePolicy {
    /// Runtime idle power-off is active (`idle_off_allowed = true`).
    AllowOff,
    /// Keep-powered remains active: either DT power-controller calibration is absent or
    /// `publish_idle_policy` failed before writing an allow-off record to shared memory.
    KeepPowered,
    /// An allow-off record was already published (`published = true`) before the failure,
    /// leaving the active firmware policy uncertain; fail startup cleanly.
    FailUncertain,
}

/// Decides the startup idle policy from whether DT power-controller calibration is present and
/// the outcome of publishing and confirming `allow_off = true` (`Ok(())`, or `Err(published)`
/// where `published` reports whether the control record was written to shared memory).
pub(crate) const fn startup_idle_policy(
    has_pwr_controller: bool,
    enable_result: Result<(), bool>,
) -> StartupIdlePolicy {
    if !has_pwr_controller {
        return StartupIdlePolicy::KeepPowered;
    }
    match enable_result {
        Ok(()) => StartupIdlePolicy::AllowOff,
        Err(false) => StartupIdlePolicy::KeepPowered,
        Err(true) => StartupIdlePolicy::FailUncertain,
    }
}

/// Hardware PMGR `ps_gfx` auto-PM state tracked independently from firmware `idle_off_allowed`.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub(crate) enum AutoPmMode {
    #[default]
    Disabled,
    Enabled,
    /// Consumer is not attached through a supported PMGR auto-PM domain (`-EOPNOTSUPP`).
    Unsupported,
    /// Clear failed or timed out after register mutation; hardware state is unconfirmed.
    Uncertain,
}

/// Deep-sleep abort action after `AutoPmState` tracking.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum DeepAbortAction {
    /// PMGR state is known (`Disabled`, `Enabled`, or `Unsupported`): restore and reopen.
    Reopen,
    /// PMGR state is unconfirmed (`Uncertain`): fail-stop without reopening submissions.
    FailStop,
}

/// Tracks PMGR `ps_gfx` hardware automatic PM state independently from firmware `idle_off_allowed`,
/// so startup, deep-sleep prepare, rollback/wake, and teardown stay exact on partial failures.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub(crate) struct AutoPmState {
    mode: AutoPmMode,
}

impl AutoPmState {
    /// Probes initial PMGR auto-PM support by clearing auto-PM before MMIO/firmware bring-up.
    /// An `unsupported_err` (`-EOPNOTSUPP`) records `Unsupported` and allows probe to proceed;
    /// any other error refuses bring-up.
    pub(crate) fn probe_clear<E: Copy + PartialEq>(
        probe_res: Result<(), E>,
        unsupported_err: E,
    ) -> Result<Self, E> {
        match probe_res {
            Ok(()) => Ok(Self { mode: AutoPmMode::Disabled }),
            Err(err) if err == unsupported_err => Ok(Self { mode: AutoPmMode::Unsupported }),
            Err(err) => Err(err),
        }
    }

    pub(crate) const fn is_enabled(self) -> bool {
        matches!(self.mode, AutoPmMode::Enabled)
    }

    pub(crate) const fn is_unsupported(self) -> bool {
        matches!(self.mode, AutoPmMode::Unsupported)
    }

    pub(crate) const fn is_uncertain(self) -> bool {
        matches!(self.mode, AutoPmMode::Uncertain)
    }

    pub(crate) const fn abort_action(self) -> DeepAbortAction {
        match self.mode {
            AutoPmMode::Disabled | AutoPmMode::Enabled | AutoPmMode::Unsupported => {
                DeepAbortAction::Reopen
            }
            AutoPmMode::Uncertain => DeepAbortAction::FailStop,
        }
    }

    /// Enables PMGR auto-PM only when `idle_off_allowed` is set and state is `Disabled`,
    /// updating state only if `set_auto_pm(true)` succeeds. Refuses while `Unsupported` or
    /// `Uncertain`.
    pub(crate) fn ensure_enabled<E>(
        &mut self,
        idle_off_allowed: bool,
        set_auto_pm: impl FnOnce() -> Result<(), E>,
    ) {
        if idle_off_allowed && self.mode == AutoPmMode::Disabled && set_auto_pm().is_ok() {
            self.mode = AutoPmMode::Enabled;
        }
    }

    /// Clears PMGR auto-PM before deep-sleep commit or hardware teardown. Marks state `Uncertain`
    /// and propagates `Err(e)` if `set_auto_pm(false)` fails so callers refuse commit/teardown and
    /// fail-stop rather than reopening submissions without confirmed `ACTIVE` hardware state.
    pub(crate) fn clear_for_transition<E>(
        &mut self,
        set_auto_pm: impl FnOnce() -> Result<(), E>,
    ) -> Result<(), E> {
        if matches!(self.mode, AutoPmMode::Disabled | AutoPmMode::Unsupported) {
            return Ok(());
        }
        match set_auto_pm() {
            Ok(()) => {
                self.mode = AutoPmMode::Disabled;
                Ok(())
            }
            Err(err) => {
                self.mode = AutoPmMode::Uncertain;
                Err(err)
            }
        }
    }
}

/// One run of a piecewise offset map: the G14G 27.2 offsets `start..end` of a record are
/// `delta` bytes later in another G14 family's 27.2 record.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Shift {
    pub(crate) start: usize,
    pub(crate) end: usize,
    pub(crate) delta: usize,
}

const fn shift(start: usize, end: usize, delta: usize) -> Shift {
    Shift { start, end, delta }
}

/// Where a G14G 27.2 offset lies in a family's record, if the family has that word.
pub(crate) const fn relocate(map: &[Shift], offset: usize) -> Option<usize> {
    let mut index = 0;
    while index < map.len() {
        let run = map[index];
        if run.start <= offset && offset < run.end {
            return Some(offset + run.delta);
        }
        index += 1;
    }
    None
}

/// The 27.2 records whose layout differs between the G14 families. The root builder writes
/// every record at its G14G offsets and maps them through this layout. G13G (T8103) shares
/// the G14G layout.
pub(crate) struct Layout {
    /// The firmware build word the root carries in its version field.
    pub(crate) firmware_word: u64,
    /// The hardware data block (directory +0x0).
    pub(crate) hardware_bytes: usize,
    pub(crate) hardware: &'static [Shift],
    /// Whether the core mask at hardware +0x267c is 128 bits wide (G14X: the raw
    /// CORE_MASKS_G14X registers) instead of the single 64-bit cluster mask.
    pub(crate) wide_core_mask: bool,
    /// The Fender SRAM window (SGX offset and size) whose firmware VA the hardware block
    /// names at +0xfa0 (sgx_sram_ptr), if the family has one.
    pub(crate) sram: Option<(u64, usize)>,
    /// The directory's 0x10, 0x254, 0x25c, 0x264 and 0x26c records.
    pub(crate) records: [(usize, usize); 5],
    /// The identifier record the directory names at +0x2c8/+0x2d0/+0x2d8.
    pub(crate) ids_bytes: usize,
    /// Whether the directory's +0x2d0/+0x2d8 name the GPU's parameter-buffer descriptor page
    /// instead of parts of the identifier record. The G14S firmware writes the 40-bit address
    /// at +0x2d0 to SGX +0x10218, and the parameter manager (gPM_SP) reads the page through
    /// it, so it must be GPU-accessible: a GPU page the GPU reads and writes, whose GPU
    /// address the directory names at +0x2d0 and whose firmware address at +0x2d8. The G14G
    /// firmware programs SGX +0x10218 from its own state, not from the directory.
    pub(crate) pb_descriptor: bool,
    /// The directory byte set to 0xff (the 0x90 bytes after it stay zero).
    pub(crate) directory_marker: usize,
    /// The power and thermal controller, and where the directory names it.
    pub(crate) controller_pointer: usize,
    pub(crate) controller_bytes: usize,
    pub(crate) controller: &'static [Shift],
    /// The controller's per-sensor coefficient tables (two copies of each of the 13.5
    /// unk_coef_a and unk_coef_b), indexed by fast-die sensor id, and their entry count.
    pub(crate) coefficients: [usize; 4],
    pub(crate) sensor_entries: usize,
    /// Second-die words (G14X): fast-die mask, alarm mask and sensor inventory.
    pub(crate) die1_words: Option<[usize; 3]>,
    /// The shared Globals.
    pub(crate) globals_bytes: usize,
    pub(crate) globals: &'static [Shift],
    /// Whether the 13.5 shared power tables (HwDataShared1/2) have a known place in Globals.
    pub(crate) globals_shared_tables: bool,
    /// The DPE peak-power configuration ([`DPE_PPT_BYTES`]), if the family's controller holds
    /// it: its offset in the controller and the Globals offset its first byte maps to (Globals
    /// carries a copy of bytes 4 on).
    pub(crate) dpe_ppt: Option<(usize, usize)>,
    /// Globals offset of the FwUtil performance-monitor tunables ([`FWUTIL_TUNABLES_BYTES`]),
    /// if the family's Globals has them.
    pub(crate) fwutil_tunables: Option<usize>,
    /// The control object and the words the host uses in it.
    pub(crate) control_bytes: usize,
    pub(crate) flush_ring: usize,
    pub(crate) recovery_generation: usize,
    pub(crate) recovery_phase: usize,
    pub(crate) recovery_snapshot: usize,
    pub(crate) install_request: usize,
    pub(crate) idle_acknowledgement: usize,
    /// The host idle-policy generation in Globals.
    pub(crate) idle_generation: usize,
    /// SGX offset of the Fender GPC performance-state word (index in bits 3:0, request
    /// pending in bit 4).
    pub(crate) fender_state: usize,
    /// Whether the family sets hardware +0x1054 (event-assisted operating-point completion).
    pub(crate) assisted_completion: bool,
    /// Offset of the scheduler context pointer in a firmware queue's header.
    pub(crate) queue_scheduler: usize,
    /// Words of a kernel-owned firmware queue's header that hold the all-ones sentinel (no owning
    /// process; on G14G also the lane, which the firmware assigns).
    pub(crate) queue_sentinels: &'static [usize],
    /// Byte of a queue's scheduler context that holds 0xff when the context is set up.
    pub(crate) scheduler_marker: usize,
    /// Hardware words, at the family's own offsets, that the family sets and the 13.5-derived
    /// block leaves clear.
    pub(crate) hardware_words: &'static [(usize, u32)],
    /// The render commands, their microsequence records and the parameter-buffer objects they
    /// name.
    pub(crate) render: RenderLayout,
    /// The compute command (type 3) and its stream ([`COMPUTE_G14G`], [`COMPUTE_G14X`]).
    pub(crate) compute: ComputeLayout,
    /// Whether the family's firmware waits for the PMP to grant the GPU clusters when it powers
    /// the GPU up, so the driver makes the PMP AGX vote before it starts the firmware.
    pub(crate) pmp_agx_vote: bool,
    /// Whether the root sets runtime directory +0x250, without which the firmware drops its
    /// log records before they reach the log rings (the M3 and M4 27.2 runtimes set it). A
    /// failed startup logs the newest records.
    pub(crate) firmware_log: bool,
}

impl Layout {
    pub(crate) const fn hardware_at(&self, offset: usize) -> Option<usize> {
        relocate(self.hardware, offset)
    }
    pub(crate) const fn controller_at(&self, offset: usize) -> Option<usize> {
        relocate(self.controller, offset)
    }
    pub(crate) const fn globals_at(&self, offset: usize) -> Option<usize> {
        relocate(self.globals, offset)
    }
    /// Whether the GPU itself reads the family's commands, which then need a GPU-readable
    /// mapping (firmware read-write, GPU read-only) instead of firmware-only memory.
    ///
    /// The G14X commands carry the CDM, TA and 3D register lists. The G14S firmware hands the
    /// hardware a list by the VA the list names at +0x700 (through SGX +0xc048), and the GPU
    /// fetches it. The 13.5 G14X driver allocates its compute, vertex and fragment commands
    /// from its GPU read-only allocator for the same lists. The G14G commands carry job
    /// parameters the firmware reads itself.
    pub(crate) const fn commands_read_by_gpu(&self) -> bool {
        matches!(self.compute.setup, ComputeSetup::Registers { .. })
            || self.render.vertex.registers.is_some()
            || self.render.fragment.registers.is_some()
    }
}

/// One 27.2 render command (TA or 3D) of a family and the Start record of its microsequence.
/// The encoders write every word at its G14G offset and map it through `map` and `start`.
#[derive(Clone, Copy, Debug)]
pub(crate) struct RenderCommand {
    /// Bytes the firmware cache-maintains before it parses the command.
    pub(crate) bytes: usize,
    /// Where each G14G word of the command lies. The G14X commands carry a register list in
    /// place of the G14G job parameters, so those words have no place there.
    pub(crate) map: &'static [Shift],
    /// Offset of the register list ([`REGISTER_LIST_BYTES`]) the family's command carries in
    /// place of the G14G job parameters, if it has one.
    pub(crate) registers: Option<usize>,
    /// Where each G14G word of the Start record (StartVertex, op 5; StartFragment, op 7) lies.
    pub(crate) start: &'static [Shift],
    /// Bytes of the Start record; the two Timestamp records, the wait for idle between them
    /// and the Finalize record follow it.
    pub(crate) start_bytes: usize,
    /// Offset into the data master's statistics record (directory +0x254 for the TA, +0x25c
    /// for the 3D) that the Start and Finalize records name.
    pub(crate) statistics: u64,
    /// The wait-for-idle record between the two Timestamp records.
    pub(crate) wait_for_idle: u32,
}

impl RenderCommand {
    /// Where a G14G command word lies in this family's command, if the family has it.
    pub(crate) const fn at(&self, offset: usize) -> Option<usize> {
        relocate(self.map, offset)
    }
    /// Where a G14G Start record word lies in this family's Start record.
    pub(crate) const fn start_at(&self, offset: usize) -> Option<usize> {
        relocate(self.start, offset)
    }
    /// Offsets of the first Timestamp record, the wait for idle, the second Timestamp record
    /// and the Finalize record in the microsequence.
    pub(crate) const fn stream(&self) -> [usize; 4] {
        let first = self.start_bytes;
        let wait = first + TIMESTAMP_BYTES;
        let second = wait + WORD_OP_BYTES;
        [first, wait, second, second + TIMESTAMP_BYTES]
    }
}

/// The 27.2 render records of a family.
#[derive(Clone, Copy, Debug)]
pub(crate) struct RenderLayout {
    pub(crate) vertex: RenderCommand,
    pub(crate) fragment: RenderCommand,
    /// The scene object both commands name (command +0x28 TA, +0x30 3D) and where each G14G
    /// word of it lies.
    pub(crate) scene_bytes: usize,
    pub(crate) scene: &'static [Shift],
    /// Scene offsets (in the family's scene, not G14G ones) of the pointers to the TA control
    /// word ([`CONTROL_WORD_BYTES`]). The G14S FinalizeVertex (op 6, on both of its completion
    /// paths) loads the pointer at scene +0x8, reads the 32-bit word there into scene +0x10 and
    /// clears it, where the G14G FinalizeVertex stores the TA page count it reads from SGX
    /// +0x16920 into scene +0x0. A null pointer there is a firmware data abort the first time a
    /// TA completes. The 13.5 G14X scene names one GPU-visible word at both +0x0 and +0x8
    /// (`control_word`, `control_word2`); G14G has none. The tiler writes the word once TA
    /// register 0x1c910 enables it ([`control_word_register`]).
    pub(crate) scene_control_words: &'static [usize],
    /// Where each G14G word of the parameter-buffer info object (command +0x20 TA, +0x28 3D,
    /// 0x90 bytes in both families) lies.
    pub(crate) info: &'static [Shift],
}

impl RenderLayout {
    pub(crate) const fn scene_at(&self, offset: usize) -> Option<usize> {
        relocate(self.scene, offset)
    }
    pub(crate) const fn info_at(&self, offset: usize) -> Option<usize> {
        relocate(self.info, offset)
    }
}

/// Bytes of the TA control word buffer a G14X scene names
/// ([`RenderLayout::scene_control_words`]); the firmware accesses its first 32-bit word.
pub(crate) const CONTROL_WORD_BYTES: usize = 0x40;

/// The address bits the G14X parameter-manager registers carry.
const REGISTER_ADDRESS_BITS: u64 = 0xff_ffff_ffff;

/// TA registers 0x1ca30 and 0x16c39 and 3D register 0x1ca28: the scene's user buffer
/// (scene +0x28), 16-byte aligned and cut to the register's address bits:
/// `[scene +0x28] & 0xfffffffff0`.
pub(crate) const fn user_buffer_register(va: u64) -> u64 {
    va & REGISTER_ADDRESS_BITS & !0xf
}

/// TA register 0x1c910: the GPU address of the word the scene names at +0
/// ([`RenderLayout::scene_control_words`]) with bit 0 set, `([scene] & 0xfffffffffe) | 1`.
/// The GPU writes the word and the firmware reads it, so both need a mapping of it.
pub(crate) const fn control_word_register(va: u64) -> u64 {
    (va & REGISTER_ADDRESS_BITS & !1) | 1
}

/// Bytes of the parameter-buffer info object in both families (both firmwares cache-maintain
/// 0x90 bytes of it before a TA command).
pub(crate) const RENDER_INFO_BYTES: usize = 0x90;
/// Bytes of FinalizeVertex (op 6) and FinalizeFragment (op 8), the same in both families.
pub(crate) const FINALIZE_VERTEX_RECORD: usize = 0x9c;
pub(crate) const FINALIZE_FRAGMENT_RECORD: usize = 0xbc;
/// Bytes of the TA and 3D microsequences the render commands name (inside the command pool's
/// 0x400-byte stream slot).
pub(crate) const VERTEX_STREAM_BYTES: usize = 0x300;
pub(crate) const FRAGMENT_STREAM_BYTES: usize = 0x340;

/// Bytes of the G14X register list ([`REGISTER_LIST_ENTRIES`] writes, the firmware's 0x100
/// bytes, the list's VA and count) in a 27.2 render command, which aligns it to 32 bytes.
/// The list carries its VA and count at +0x700/+0x708; the firmware's StartVertex and
/// StartFragment append behind the last entry. A G14X Start record
/// names the list at [`START_REGISTERS`]; the G14G record's later words follow 8 bytes on.
pub(crate) const REGISTER_LIST_BYTES: usize = 0x720;

/// Writes the G14X register list `numbers`/`values` into the zeroed `list`, whose firmware
/// address is `list_va`. Writes nothing and returns false when the entries do not fit.
pub(crate) fn encode_registers(
    list: &mut [u8],
    list_va: u64,
    numbers: &[u32],
    values: &[u64],
) -> bool {
    if numbers.len() != values.len()
        || numbers.len() > REGISTER_LIST_ENTRIES
        || list.len() < REGISTER_LIST_BYTES
    {
        return false;
    }
    for (index, (&number, &value)) in numbers.iter().zip(values).enumerate() {
        put32(list, index * REGISTER_WRITE_BYTES, number);
        put64(list, index * REGISTER_WRITE_BYTES + 4, value);
    }
    put64(list, REGISTER_LIST_SELF, list_va);
    list[REGISTER_LIST_COUNT..REGISTER_LIST_COUNT + 2]
        .copy_from_slice(&(numbers.len() as u16).to_le_bytes());
    true
}

/// The TA register list of a G14X render command; the values are the 13.5 G14X ones
/// (`g14_v27_2_render`). Over the 13.5 list it adds 0x1c830 (the parameter-buffer slot, the
/// word G14G keeps 0x30 into its tiling parameters), the scene's parameter-manager addresses
/// 0x1ca30/0x16c39 ([`user_buffer_register`]) and 0x1c910 ([`control_word_register`]), and
/// 0x1ca10/0x14a1 (the command's uuid and the descriptor's submission word).
///
/// The 13.5 driver's G14X TA list leaves 0x1c830, 0x1ca30, 0x16c39 and 0x1c910 out (its
/// commented-out tail puts them between the firmware's own 0x10209/0x1c9f0 and
/// 0x1c8e0/0x1c8e8): the 13.5 firmware appended them from the scene. The G14S 27.2
/// StartVertex appends only 0x10209/0x1c9f0, the attachment ranges and 0x1c8e0/0x1c8e8, so the
/// tiler learns these addresses from the command's list alone.
pub(crate) const G14X_VERTEX_REGISTERS: [u32; 63] = [
    0x10141, 0x1c039, 0x1c9c8, 0x1c041, 0x1c9d0, 0x1c0a1, 0x1c031, 0x1c9c0, 0x1c051, 0x1c061,
    0x10149, 0x10139, 0x10111, 0x1c9b0, 0x10119, 0x1c9b8, 0x1c958, 0x1c950, 0x1c930, 0x1c880,
    0x1c898, 0x1c948, 0x1c888, 0x1c890, 0x1c918, 0x1c079, 0x1c9d8, 0x1c089, 0x1c9e0, 0x16c41,
    0x1ca40, 0x1c9a8, 0x1c920, 0x10151, 0x1c199, 0x1c1a1, 0x1c1a9, 0x1c1b1, 0x1c1b9, 0x10061,
    0x11801, 0x11809, 0x11f71, 0x1c830, 0x1ca30, 0x16c39, 0x1c910, 0x1c0b1, 0x1c850, 0x10131,
    0x10121, 0x10129, 0x101b9, 0x1c069, 0x1c071, 0x1c081, 0x1c0a9, 0x10171, 0x10169, 0x12099,
    0x1c9e8, 0x1ca10, 0x14a1,
];

/// The 3D register list of a G14X render command, with the 13.5 G14X values.
/// Over the 13.5 list it adds 0x1c838 (the parameter-buffer slot, G14G job parameters 2
/// +0x44), 0x1ca28 (the scene's user buffer, as the TA list's 0x1ca30; the 13.5 firmware
/// appended both) and 0x160e0/0x1499 (uuid and submission word).
pub(crate) const G14X_FRAGMENT_REGISTERS: [u32; 71] = [
    0x1739, 0x10009, 0x15379, 0x15381, 0x15369, 0x15371, 0x15131, 0x15139, 0x100a1, 0x15069,
    0x15071, 0x16058, 0x10019, 0x100b1, 0x16030, 0x100d9, 0x16098, 0x15109, 0x15101, 0x15021,
    0x15211, 0x15049, 0x10051, 0x15321, 0x15301, 0x15309, 0x15311, 0x15319, 0x15349, 0x15351,
    0x15329, 0x15331, 0x15339, 0x15341, 0x15231, 0x15221, 0x15239, 0x15229, 0x15401, 0x15421,
    0x15409, 0x15429, 0x153c1, 0x15411, 0x153c9, 0x15431, 0x153d1, 0x15419, 0x153d9, 0x15439,
    0x16429, 0x16060, 0x16431, 0x10039, 0x16451, 0x11821, 0x11829, 0x11f79, 0x15359, 0x10069,
    0x16020, 0x16461, 0x16090, 0x120a1, 0x160a8, 0x16068, 0x160b8, 0x1c838, 0x1ca28, 0x160e0,
    0x1499,
];

/// G14G (and G13G): the layout the render encoders write in.
pub(crate) const RENDER_G14G: RenderLayout = RenderLayout {
    vertex: RenderCommand {
        bytes: 0x648,
        map: &[shift(0, 0x648, 0)],
        registers: None,
        start: &[shift(0, 0x19c, 0)],
        start_bytes: 0x19c,
        statistics: 4,
        wait_for_idle: 0x100,
    },
    fragment: RenderCommand {
        bytes: 0x9b0,
        map: &[shift(0, 0x9b0, 0)],
        registers: None,
        start: &[shift(0, 0x1b4, 0)],
        start_bytes: 0x1b4,
        statistics: 8,
        wait_for_idle: 0x1_0000,
    },
    scene_bytes: 0x48,
    scene: &[shift(0, 0x48, 0)],
    scene_control_words: &[],
    info: &[shift(0, RENDER_INFO_BYTES, 0)],
};

/// G14X (T6020, firmware build g14s), with the sizes the G14S firmware cache-maintains before
/// it parses a command:
///
/// - TA command 0x960 bytes (G14G 0x648). The register list sits at +0x40 (its address at
///   +0x740, the count at +0x748) where G14G has job parameters 1 (+0x38) and the tiling
///   parameters (+0x3bc), and every G14G word from the TPC pointer (+0x45c) on is 0x304 bytes
///   later: TPC +0x760/+0x768, microsequence +0x770/+0x778, fragment stamp +0x77c/+0x780,
///   JobMeta +0x884, uuid +0x8a8, timestamps +0x8d0..+0x8f0, and the Timestamp records'
///   internal pointers +0x920/+0x83c (G14G +0x61c/+0x538).
///   The G14S TA pre-processing reads the microsequence, the uuid, +0x784, +0x8b8, the
///   timestamp words and +0x908 there.
/// - 3D command 0xca0 bytes (G14G 0x9b0). The register list sits at +0x80 (address +0x780,
///   count +0x788) where G14G has job parameters 1 and 2, and every G14G word from job
///   parameters 3 (+0x4b8) on is 0x2e8 bytes later: job parameters 3 +0x7a0, busy flag
///   +0xb70, JobMeta +0xbcc, uuid +0xbf0, timestamps +0xc18..+0xc38, internal pointers
///   +0xc68/+0xb84. The G14S 3D pre-processing reads the uuid, +0xc00, the timestamp words
///   and +0xc50 where the G14G one reads +0x908, +0x918, +0x930.. and +0x968.
/// - StartVertex 0x1a4 and StartFragment 0x1bc bytes: the register list address at +0x14, the
///   G14G words from there on 8 bytes later, the G14G job-parameter pointers (+0x4, +0xc)
///   zero. StartFragment and FinalizeFragment name the 3D statistics record +8 (as on G14G). The
///   wait for idle is the one word 1 in both; G14G waits on the pipe (0x100, 0x10000).
/// - Scene 0x10 bytes longer at the front, as the 13.5 G14X scene: StartFragment names
///   scene +0x4c (G14G +0x3c); the G14S firmware reads scene +0x38 where G14G reads +0x28 and
///   cache-maintains 0x50 bytes of it (G14G 0x40). The two front words name the TA control
///   word, which the G14S FinalizeVertex dereferences ([`RenderLayout::scene_control_words`]).
/// - Info: one more word, at +0xc. The page list sits at +0x1c/+0x24, the block count bound
///   +0x34, block list and control +0x40/+0x48, -1 +0x50, block size +0x54, counter +0x60
///   and the page bounds +0x78/+0x7c (G14G 4 bytes earlier), and the G14S firmware reads the
///   slot at +0x8 and the words G14G reads at +0x14..+0x44 4 bytes later. The new +0xc is the
///   parameter manager's hardware index: the G14S firmware loads it with the slot and writes
///   it to SGX +0x1c800 before it programs the slot (the G14G firmware does neither). It holds
///   the same value as TA command +0x1c and 3D register 0x160b8. The driver's single render
///   queue uses index 0, which the zeroed words already hold.
pub(crate) const RENDER_G14X: RenderLayout = RenderLayout {
    vertex: RenderCommand {
        bytes: 0x960,
        map: &[shift(0, 0x38, 0), shift(0x45c, 0x648, 0x304)],
        registers: Some(0x40),
        start: &[shift(0, START_REGISTERS, 0), shift(START_REGISTERS, 0x19c, 8)],
        start_bytes: 0x1a4,
        statistics: 4,
        wait_for_idle: 1,
    },
    fragment: RenderCommand {
        bytes: 0xca0,
        map: &[shift(0, 0x80, 0), shift(0x4b8, 0x9b0, 0x2e8)],
        registers: Some(0x80),
        start: &[shift(0, START_REGISTERS, 0), shift(START_REGISTERS, 0x1b4, 8)],
        start_bytes: 0x1bc,
        statistics: 8,
        wait_for_idle: 1,
    },
    scene_bytes: 0x58,
    scene: &[shift(0, 0x48, 0x10)],
    scene_control_words: &[0x0, 0x8],
    info: &[shift(0, 0xc, 0), shift(0xc, RENDER_INFO_BYTES - 4, 4)],
};

/// HwDataB offset of the CS (shader core clock) auxiliary operating-point table, for GPUs with
/// CS and AFR clock domains (T602x). Each auxiliary table holds the highest operating-point
/// index, the cap the firmware may request (the highest index too), then `AUX_PSTATE_ROWS`
/// frequencies in MHz, the voltage lanes and their SRAM voltages. The firmware caps its first
/// operating-point request at the CS table's cap.
pub(crate) const AUX_PSTATES_CS: usize = 0x1b64;
/// HwDataB offset of the AFR (fabric clock) auxiliary operating-point table.
pub(crate) const AUX_PSTATES_AFR: usize = 0x1cac;
/// Rows of an auxiliary operating-point table.
pub(crate) const AUX_PSTATE_ROWS: usize = 16;
/// Voltage lanes of an auxiliary operating-point row.
pub(crate) const AUX_PSTATE_LANES: usize = 2;
/// Offsets inside an auxiliary table: highest index, cap, frequencies, voltages, SRAM voltages.
pub(crate) const AUX_PSTATE_TOP: usize = 0;
pub(crate) const AUX_PSTATE_CAP: usize = 4;
pub(crate) const AUX_PSTATE_FREQUENCY: usize = 8;
pub(crate) const AUX_PSTATE_VOLTAGE: usize = AUX_PSTATE_FREQUENCY + 4 * AUX_PSTATE_ROWS;
pub(crate) const AUX_PSTATE_SRAM_VOLTAGE: usize =
    AUX_PSTATE_VOLTAGE + 4 * AUX_PSTATE_LANES * AUX_PSTATE_ROWS;
/// Bytes of an auxiliary operating-point table.
pub(crate) const AUX_PSTATE_BYTES: usize =
    AUX_PSTATE_SRAM_VOLTAGE + 4 * AUX_PSTATE_LANES * AUX_PSTATE_ROWS;

/// The G14X DPE peak-power (PPT) configuration, the 13.5 HwDataA run from HwDataShared1 to
/// the end of HwDataShared2, behind one leading word:
///
/// - The controller holds it at +0x8be8: the per-state budgets 0xffff at +0x4, the shared2
///   table 0x800, 0x1555, -1 x 6, 0xaaaaa, 0 at +0xcc, the two curves (+0x13c: 0 / 0x20000000,
///   +0x384: 7 / 0x80000000) with the per-state Imax budgets, windows and trigger thresholds,
///   half of each Imax budget at +0xac, and 0xc00007 at +0x5d4; the word at +0x0 is zero.
///   These are the 13.5 T602x hws1, hws2 and unk_hws2 values, which the 13.5 integer formulas
///   give for every T6020 operating point.
/// - Globals carries a copy of bytes 0x4..0x6dc at +0xf0..+0x7c8.
/// - With controller +0x9ae8 set (feature bit 17, which T6020 has), the G14S firmware programs
///   the GPU's DPE registers from bytes 0xac..0x5dc on every power-up (167 indirect register
///   writes); left zero, every budget and threshold it writes is zero.
pub(crate) const DPE_PPT_BYTES: usize = 0x6dc;
/// The 13.5 HwDataShared1 in the configuration (the per-state DPE budgets first).
pub(crate) const DPE_PPT_SHARED1: usize = 0x4;
/// The DC-condition budget per operating point (u16, the 13.5 G14X unk_hws2).
pub(crate) const DPE_PPT_DC_BUDGETS: usize = 0xac;
/// The 13.5 HwDataShared2 in the configuration.
pub(crate) const DPE_PPT_SHARED2: usize = 0xcc;

/// The DC-condition budgets from the curve-2 Imax budgets (13.5 hws2.g14.curve2.t1): half of
/// each budget, and zero where the budget is the 0xffff "no limit" (the 13.5 G14X InitData
/// fills unk_hws2 the same way).
pub(crate) fn dpe_dc_cond_budgets(imax_budgets: &[u16]) -> [u16; 16] {
    let mut out = [0; 16];
    for (budget, &imax) in out.iter_mut().zip(imax_budgets) {
        *budget = if imax == 0xffff { 0 } else { imax / 2 };
    }
    out
}

/// Bytes of the FwUtil performance-monitor tunables: an enable word, then the chip's table
/// (default fabric performance states, timer period in ms, and for each of four levels the
/// up/down debounce periods, the up/down utilization thresholds in percent and the up/down
/// step sizes).
pub(crate) const FWUTIL_TUNABLES_BYTES: usize = 0x20;

/// The FwUtil tunables for a chip table (the 13.5 `global_tab`), as Globals +0x9e4 holds them:
/// 1, then the table from byte 4. The G14S firmware copies them into its fabric
/// performance-state monitor, which votes the fabric state through the push-telemetry
/// dashboard from the GPU's utilization; with the enable word zero the monitor never runs.
pub(crate) fn fwutil_tunables(table: &[u8]) -> Option<[u8; FWUTIL_TUNABLES_BYTES]> {
    let mut out = [0; FWUTIL_TUNABLES_BYTES];
    out.get_mut(4..4 + table.len())?.copy_from_slice(table);
    out[..4].copy_from_slice(&1u32.to_le_bytes());
    Some(out)
}

/// G14G (T8112) and G13G (T8103): the layout the root is written in.
pub(crate) const LAYOUT_G14G: Layout = Layout {
    firmware_word: 0x0c8a_8342_8392_04c8,
    hardware_bytes: 0x2788,
    hardware: &[shift(0, 0x2788, 0)],
    wide_core_mask: false,
    sram: None,
    records: [(0x10, 0x88), (0x254, 0x678), (0x25c, 0x760), (0x264, 0x6d0), (0x26c, 0x60)],
    ids_bytes: 0x134c,
    pb_descriptor: false,
    directory_marker: 0x3e4,
    controller_pointer: 0x485,
    controller_bytes: 0x6c48,
    controller: &[shift(0, 0x6c48, 0)],
    coefficients: [0x2320, 0x2420, 0x2f38, 0x3038],
    sensor_entries: 64,
    die1_words: None,
    globals_bytes: GLOBALS_BYTES,
    globals: &[shift(0, GLOBALS_BYTES, 0)],
    globals_shared_tables: true,
    dpe_ppt: None,
    fwutil_tunables: None,
    control_bytes: 0xe850,
    flush_ring: 0x4be0,
    recovery_generation: RECOVERY_GENERATION,
    recovery_phase: RECOVERY_PHASE,
    recovery_snapshot: RECOVERY_SNAPSHOT,
    install_request: 0x4c24,
    idle_acknowledgement: 0xe838,
    idle_generation: 0xe40,
    fender_state: 0xd01000,
    assisted_completion: true,
    queue_scheduler: 0x7c,
    queue_sentinels: &[0x2c, 0x48, 0x4c, 0x50],
    scheduler_marker: 0x27,
    hardware_words: &[],
    render: RENDER_G14G,
    compute: COMPUTE_G14G,
    pmp_agx_vote: false,
    firmware_log: false,
};

/// G14X (T6020) firmware 27.2:
///
/// - The root's version word is 0x0c8a836f049404b8; its low half is the runtime directory's
///   size, 0x4b8 (G14G 0x4c8).
/// - Hardware block 0x2790 bytes: the core mask at +0x267c is the 128-bit CORE_MASKS_G14X
///   value (16 bytes), so every word from the G14G +0x2684 on is 8 bytes later (active core
///   count +0x268c; the G13G/G14G words +0x268c, +0x26d0..+0x2700, +0x2724, +0x2754 and
///   +0x277c/+0x2780 at +0x2694, +0x26d8..+0x2708,
///   +0x272c, +0x275c and +0x2784/+0x2788; the firmware reads the G14G +0x2690/+0x2698/+0x2720/
///   +0x277e words at +0x2698/+0x26a0/+0x2728/+0x2786, and the shader-core progress-monitor
///   enable at +0x2786 is set to 1 as on G14G (+0x277e) and G16 26B123). +0xfa0 (sgx_sram_ptr) is the firmware VA of a separate mapping of the
///   Fender scratch SRAM, SGX +0xd60000 (0x20000 bytes), the SRAM the 13.5 T602x data names.
///   Left zero, the firmware's first SRAM access after InitData faults at VA 0x800.
/// - Runtime directory: the controller pointer is at +0x475 and the 0xff marker at +0x3d4
///   (G14G +0x485 and +0x3e4); the 0x254/0x25c/0x264 statistics records are 0xc18/0x1248/0xe10
///   bytes, as on G15 and G16. The G14X BRN table the directory names at +0x8 is empty. The
///   identifier record is 0x1800 bytes.
/// - Controller 0x9c68 bytes (G14G 0x6c48), with the 13.5 G14X HwDataA insertions: a second
///   fast-die mask at +0x2280 (+8 from there), 128-entry per-sensor coefficient tables at
///   +0x2328/+0x2528 and +0x3348/+0x3548 (0x200 bytes each), a second alarm mask at
///   +0x3338 (alarm words +0x3340/+0x3344), the sensor inventory pair at +0x4bb8/+0x4bc0 after
///   the temperature generation pointer (+0x4bb0), and +0x3020 for the tail (HwDataShared3
///   table at +0x92d8, the 1 at +0x9ae8). The max-state word at +0x2c88 (G14G +0x2880) and
///   the gpu_se block at +0x2f88.. fix the +0x408 run.
/// - Globals 0x1250 bytes. The firmware's accesses through its cached Globals pointer,
///   aligned with the G14G firmware's, place one u32 before the G14G +0x78 (command
///   submission enabled at +0x7c, max power +0x88, ceiling +0x9c, the compute back-off triplet
///   +0x9bc..+0x9c4) and the G14G +0xe0c..+0xe44 tail at +0x1218: the firmware copies
///   +0x1228..+0x1248 into its state at init as G14G copies +0xe1c..+0xe3c, stores its own words
///   at +0x123c/+0x1240, and compares the idle acknowledgement with the host idle-policy
///   generation at +0x124c (G14G +0xe40). Two 128-entry power tables at +0xa14/+0xe14 (copied
///   only when +0xa04 is nonzero) stay zero.
/// - DPE peak-power configuration ([`DPE_PPT_BYTES`]) at controller +0x8be8, mirrored from byte
///   4 on at Globals +0xf0 ([`Layout::dpe_ppt`]); FwUtil tunables at Globals +0x9e4
///   ([`Layout::fwutil_tunables`]).
/// - Control 0xede0 bytes (G14G 0xe850): flush ring +0x5168, recovery generation/phase
///   +0x5180/+0x5190 and the handler-installation request +0x51b4, the same as the G16 27.2
///   control object. The firmware's device-control handler compares the idle
///   acknowledgement at +0xedc8 (G14G +0xe838) with the Globals generation.
/// - Fender GPC performance state at SGX +0xe01000; G14G has it at +0xd01000.
/// - Hardware +0x1054 stays zero. Set, it makes the G14S firmware register interrupt 0x10001
///   at initialization and, at every power and performance state change of its power thread,
///   write 7 to SGX +0x5958 and +0x5968 and spin without a timeout until +0x5960 and +0x5970
///   read zero; the G14G firmware has neither handshake.
/// - Leaving the inactive state, the power thread waits without a timeout until the low 16
///   bits of SGX +0xd44070 (slot 38) read the cluster mask: one bit per cluster, clusters per
///   die (ID +0xd04010 bits 15:8) times dies (bits 19:16). The GPU firmware does not set that
///   register; the PMP grants the clusters ([`Layout::pmp_agx_vote`]). The driver makes the
///   RTKit AGX vote (soc-device ID 11 on T602x, record "AGX") and the GPU's power domain, its
///   pmp-gfx report entry, sets the PTD request (bit 10), as T6030 needs both. The G14G
///   firmware has no such wait.
pub(crate) const LAYOUT_G14X: Layout = Layout {
    firmware_word: 0x0c8a_836f_0494_04b8,
    hardware_bytes: 0x2790,
    hardware: &[shift(0, 0x2684, 0), shift(0x2684, 0x2788, 8)],
    wide_core_mask: true,
    sram: Some((0xd60000, 0x20000)),
    records: [(0x10, 0x88), (0x254, 0xc18), (0x25c, 0x1248), (0x264, 0xe10), (0x26c, 0x60)],
    ids_bytes: 0x1800,
    pb_descriptor: true,
    directory_marker: 0x3d4,
    controller_pointer: 0x475,
    controller_bytes: 0x9c68,
    controller: &[
        shift(0, 0x2280, 0),
        shift(0x2280, 0x2320, 8),
        shift(0x2880, 0x2f30, 0x408),
        shift(0x2f30, 0x2f38, 0x410),
        shift(0x3b98, 0x3ba8, 0x1018),
        shift(0x3ba8, 0x3bac, 0x1020),
        shift(0x62ac, 0x6c48, 0x3020),
    ],
    coefficients: [0x2328, 0x2528, 0x3348, 0x3548],
    sensor_entries: 128,
    die1_words: Some([0x2280, 0x3338, 0x4bc0]),
    globals_bytes: 0x1250,
    globals: &[shift(0, 0x78, 0), shift(0x78, 0xa14, 4), shift(0xe0c, 0xe44, 0x40c)],
    globals_shared_tables: false,
    dpe_ppt: Some((0x8be8, 0xec)),
    fwutil_tunables: Some(0x9e4),
    control_bytes: 0xede0,
    flush_ring: 0x5168,
    recovery_generation: 0x5180,
    recovery_phase: 0x5190,
    recovery_snapshot: RECOVERY_SNAPSHOT,
    install_request: 0x51b4,
    idle_acknowledgement: 0xedc8,
    idle_generation: 0x124c,
    fender_state: 0xe01000,
    assisted_completion: false,
    // The scheduler context at +0x78 (0x38 bytes, the header 0x88), all ones at +0x2c and
    // +0x48 and the owner at +0x4c (G14G's +0x4c and +0x50; the G14G lane word is gone). The
    // context's set-up marker is at +0x33.
    queue_scheduler: 0x78,
    queue_sentinels: &[0x2c, 0x48, 0x4c],
    scheduler_marker: 0x33,
    // +0xfe4 is set; +0xfc4, set on T8112, stays clear on T6020.
    hardware_words: &[(0xfe4, 1), (0xfc4, 0)],
    render: RENDER_G14X,
    compute: COMPUTE_G14X,
    pmp_agx_vote: true,
    firmware_log: true,
};

/// The kick-slot mask for an engine count: one bit per engine.
pub(crate) const fn engine_mask(count: u32) -> u32 {
    if count >= 32 { u32::MAX } else { (1 << count) - 1 }
}

/// The G14X tiler, fragment and compute kick masks (hardware +0x2668/+0x266c/+0x2670), from
/// the engine counts in ID register +0xd04018: the products of its nibbles 4/0, 5/1 and 6/2.
pub(crate) fn g14x_kick_masks(id_unk18: u32) -> [u32; 3] {
    let nibble = |shift: u32| (id_unk18 >> shift) & 0xf;
    [
        engine_mask(nibble(16) * nibble(0)),
        engine_mask(nibble(20) * nibble(4)),
        engine_mask(nibble(24) * nibble(8)),
    ]
}

/// The G13 tiler, fragment and compute kick masks (hardware +0x2668/+0x266c/+0x2670), from
/// ID registers +0xd04018 (nibbles 4/5/6) and +0xd0401c (nibbles 0/1/2).
pub(crate) fn g13_kick_masks(id_unk18: u32, id_clusters: u32) -> [u32; 3] {
    let n18 = |shift: u32| (id_unk18 >> shift) & 0xf;
    let n1c = |shift: u32| (id_clusters >> shift) & 0xf;
    [
        engine_mask(n18(16) * n1c(0)),
        engine_mask(n18(20) * n1c(4)),
        engine_mask(n18(24) * n1c(8)),
    ]
}

/// Validates a chip's fast-die sensor selection and inventory masks against the layout's
/// sensor-entry capacity and die-1 support. Every selected sensor must lie in the chip's
/// inventory, and any bit outside `[0, sensor_entries)` (or on die 1 when `!has_die1`) is refused.
pub(crate) fn sensor_masks_valid(
    sensors: [u64; 2],
    inventory: [u64; 2],
    sensor_entries: usize,
    has_die1: bool,
) -> bool {
    if sensors[0] == 0 || sensor_entries == 0 || sensor_entries > 128 {
        return false;
    }
    if (0..2).any(|die| (sensors[die] & !inventory[die]) != 0) {
        return false;
    }
    if !has_die1 && (sensors[1] | inventory[1]) != 0 {
        return false;
    }
    let die0_limit = sensor_entries.min(64);
    let die0_allowed = if die0_limit == 64 { u64::MAX } else { (1u64 << die0_limit) - 1 };
    if ((sensors[0] | inventory[0]) & !die0_allowed) != 0 {
        return false;
    }
    let die1_limit = sensor_entries.saturating_sub(64).min(64);
    let die1_allowed = if die1_limit == 64 { u64::MAX } else { (1u64 << die1_limit) - 1 };
    if ((sensors[1] | inventory[1]) & !die1_allowed) != 0 {
        return false;
    }
    true
}

/// Physical/virtual layout of one 27.2 firmware register-table slot.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) struct RegisterWindowLayout {
    pub(crate) subpage: usize,
    pub(crate) range_span: usize,
    pub(crate) total_span: usize,
    pub(crate) total_size: u32,
    pub(crate) range_size: u32,
    pub(crate) second_physical: Option<u64>,
}

/// Computes the mapping span and 40-byte record sizes for a register-table slot.
///
/// Single-range slots (`die_stride == 0`) allow sub-page physical offsets and map one rounded
/// page span (`total_size == range_size == size`). Dual-die slots (`die_stride != 0`) require
/// page-aligned `physical`, `size`, and `die_stride`, map `[physical, physical + size)` followed
/// contiguously in firmware VA by `[physical + die_stride, physical + die_stride + size)`, and
/// record `total_size = 2 * size`, `range_size = size`.
pub(crate) fn register_window_layout(
    physical: u64,
    size: u32,
    die_stride: u64,
    page_mask: usize,
) -> Option<RegisterWindowLayout> {
    if size == 0 {
        return None;
    }
    let subpage = (physical as usize) & page_mask;
    if die_stride == 0 {
        let range_span = subpage.checked_add(size as usize)?.checked_add(page_mask)? & !page_mask;
        return Some(RegisterWindowLayout {
            subpage,
            range_span,
            total_span: range_span,
            total_size: size,
            range_size: size,
            second_physical: None,
        });
    }
    if subpage != 0 || ((size as usize) & page_mask) != 0 || ((die_stride as usize) & page_mask) != 0 {
        return None;
    }
    let second_physical = physical.checked_add(die_stride)?;
    let total_size = size.checked_mul(2)?;
    let range_span = size as usize;
    let total_span = range_span.checked_mul(2)?;
    Some(RegisterWindowLayout {
        subpage: 0,
        range_span,
        total_span,
        total_size,
        range_size: size,
        second_physical: Some(second_physical),
    })
}

/// The 13.5 per-cluster coefficient of fast-die sensor `sid`: the 27.2 tables are indexed by
/// sensor id, `per_cluster` per cluster (8 on G13, 16 on G14), with each cluster's first
/// sensor id at 7 (T600x sensor 7/15/... takes row 0/1/... index 0; T6020 sensors 8, 10, 11,
/// 26 and 27 take the 13.5 T602x unk_coef_a rows {0, 8.2, 0, 6.9, 6.9} and {0, 0, 0, 6.9, 6.9}).
pub(crate) fn sensor_coefficient<T: Copy>(
    rows: &[&[T]],
    sid: usize,
    per_cluster: usize,
) -> Option<T> {
    if per_cluster <= 7 {
        return None;
    }
    let row = rows.get(sid / per_cluster)?;
    row.get((sid % per_cluster).checked_sub(7)?).copied()
}

/// One word of the 27.2 power controller's operating-point decision (directory +0x485 on G14G,
/// +0x475 on G14X): its name in the log, and its G14G controller offset, which
/// [`Layout::controller_at`] maps to the family's.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) struct PerfWord {
    pub(crate) name: &'static str,
    pub(crate) offset: usize,
}

const fn perf_word(name: &'static str, offset: usize) -> PerfWord {
    PerfWord { name, offset }
}

/// The words in which the firmware's power thread leaves its last operating-point decision.
/// Operating points are scaled by 100 (800 is state 8).
///
/// Each power tick runs the power estimate, the limiters, the utilization governor, the
/// arbiter and the operating-point switch (the GPU state, then the CS state through the PRC),
/// and then cleans the whole controller to memory (0x9c68 bytes on G14S). The host reads the
/// decision from memory, without MMIO. The G14G and G14S
/// arbiters differ only in the family's layout shifts (and the G14S power sub-state check).
pub(crate) const PERF_WORDS: [PerfWord; 18] = [
    // The operating-point switch's mode: 0 runs `floor`, 1 alternates `floor` and `ceiling` by
    // the fraction of `target`, 2 duty-cycles state 1 for a `target` below 100.
    perf_word("mode", 0x0c),
    perf_word("floor", 0x2c),
    perf_word("ceiling", 0x30),
    // The GPU (VCM) operating point the firmware last set.
    perf_word("state", 0x38),
    // The arbiter's utilization side (reason, value), its cap side (the lowest cap) and the
    // result: `target` = min(utilization side, cap side, Globals +0x98 (G14G)).
    perf_word("util_reason", 0x3c),
    perf_word("util_value", 0x40),
    perf_word("cap_reason", 0x44),
    perf_word("cap_value", 0x48),
    perf_word("reason", 0x4c),
    perf_word("target", 0x50),
    // The CS (PRC) operating point (G14X only).
    perf_word("cs_state", 0x78),
    // The GPU power of the last period in mW, from the GCPMS energy counters or the state
    // residency model.
    perf_word("power_mw", 0x218),
    // Limiter outputs: the power controller, the average-power (PPM) controller, the PTD
    // limit (G14X +0x30b8).
    perf_word("power_cap", 0xa48),
    perf_word("ppm_cap", 0xb00),
    perf_word("ptd_cap", 0x2cb0),
    // The utilization governor: its PI output (f32 percent of its range) and the operating
    // point it asks for.
    perf_word("governor_pi", 0xbc8),
    perf_word("governor", 0xbd0),
    // The GPU-busy percentage of the last period (G14X +0x9ae0).
    perf_word("busy_pct", 0x6ac0),
];

/// The index of `name` in [`PERF_WORDS`].
pub(crate) const fn perf_index(name: &str) -> usize {
    let mut index = 0;
    while index < PERF_WORDS.len() {
        let (a, b) = (PERF_WORDS[index].name.as_bytes(), name.as_bytes());
        if a.len() == b.len() {
            let mut i = 0;
            while i < a.len() && a[i] == b[i] {
                i += 1;
            }
            if i == a.len() {
                return index;
            }
        }
        index += 1;
    }
    panic!("no such operating-point word");
}

/// The Globals performance ceilings (G14G offsets), in hundredths of a performance state: the
/// arbiter caps its choice at each (`perf_reason` 7, 6 and 0). The root sets all three to the
/// top state; the host lowers them together for the low-power GPU cap ([`clpc_ceiling`]).
pub(crate) const GLOBALS_PERF_CEILINGS: [usize; 3] = [0x88, 0x8c, 0x98];

/// The performance-state ceiling for the CLPC low-power GPU cap's reduction `level` of
/// `max_level` (`apple_clpc_gpu_power_cap_level()`): `top` at level 0 (no cap), state 1 (the
/// lowest powered state; state 0 is off) at `max_level`, evenly in between, rounded to the
/// nearest state. The same steps as the G16 backend's ceiling for that cap.
pub(crate) const fn clpc_ceiling(top: u32, level: u32, max_level: u32) -> u32 {
    let top = if top == 0 { 1 } else { top };
    if level == 0 || max_level == 0 {
        return top;
    }
    if level >= max_level {
        return 1;
    }
    let drop = (level * (top - 1) + max_level / 2) / max_level;
    if top - drop < 1 { 1 } else { top - drop }
}

/// What limited the arbiter's choice (`reason`, `util_reason`, `cap_reason`): the codes the
/// arbiter stores with each candidate, named by the word they come from in G14G offsets. 0 is
/// the governor on the utilization side and the Globals +0x98 cap in `reason`.
pub(crate) const fn perf_reason(code: u32) -> &'static str {
    match code {
        0 => "governor/globals+0x98",
        1 => "power",
        2 => "power+0x2a64",
        3 => "host+0x2308",
        4 => "top",
        6 => "globals+0x8c",
        7 => "globals+0x88",
        8 => "ppm",
        9 => "util-floor",
        11 => "governor-boost",
        12 => "ptd",
        13 => "power-substate",
        14 => "util-cap",
        _ => "?",
    }
}

/// The 27.2 power record (InitData +0xb8, 0x6a0 bytes, the same on G14G and G14S), and the
/// words the firmware keeps there for the host:
/// - +0x5c4: a sequence count the power tick sets odd while it updates the controller and
///   makes even when done;
/// - +0x558: the share of the governor's request the limiters took away, percent of the top
///   state;
/// - +0x5e4: the average-power controller's filtered GPU power, mW.
pub(crate) const POWER_RECORD_BYTES: usize = 0x6a0;
pub(crate) const POWER_SEQUENCE: usize = 0x5c4;
pub(crate) const POWER_LIMIT_LOSS: usize = 0x558;
pub(crate) const POWER_AVERAGE_MW: usize = 0x5e4;

#[cfg_attr(not(test), kunit_tests(asahi_g14_fw_queues))]
#[cfg_attr(test, allow(dead_code))]
mod tests {
    use super::*;

    #[test]
    fn clpc_ceiling_steps_from_the_top_to_state_one() {
        // No cap, or a provider without levels: the top state, as the root sets it.
        assert_eq!(clpc_ceiling(8, 0, 6), 8);
        assert_eq!(clpc_ceiling(8, 3, 0), 8);
        // The nine-row T8112 table (top state 8): 7 states of headroom over 6 levels.
        let steps: [u32; 7] = core::array::from_fn(|level| clpc_ceiling(8, level as u32, 6));
        assert_eq!(steps, [8, 7, 6, 4, 3, 2, 1]);
        // Monotonic, never 0 (off) and never above the top, on every table size.
        for top in 1..=10 {
            let mut last = top;
            for level in 0..=8 {
                let ceiling = clpc_ceiling(top, level, 6);
                assert!(ceiling >= 1 && ceiling <= last);
                last = ceiling;
            }
            assert_eq!(clpc_ceiling(top, 6, 6), 1);
        }
        assert_eq!(clpc_ceiling(0, 0, 6), 1);
    }

    #[test]
    fn clpc_ceilings_are_the_words_the_root_sets() {
        // The root writes the max power at +0x84 and the three ceilings after it; the runtime
        // cap rewrites only the ceilings, which stay outside the G14X DPE mirror.
        assert_eq!(GLOBALS_PERF_CEILINGS, [0x88, 0x8c, 0x98]);
        for offset in GLOBALS_PERF_CEILINGS {
            assert_eq!(LAYOUT_G14G.globals_at(offset), Some(offset));
            assert!(LAYOUT_G14X.globals_at(offset).is_some());
        }
        assert_eq!(LAYOUT_G14X.globals_at(0x98), Some(0x9c));
    }

    #[test]
    fn queue_headers_follow_each_family() {
        for layout in [&LAYOUT_G14G, &LAYOUT_G14X] {
            assert!(layout.queue_scheduler + 8 <= 0x88);
            assert!(layout.scheduler_marker < 0x40);
            for &offset in layout.queue_sentinels {
                assert_eq!(offset % 4, 0);
                assert!(offset + 4 <= layout.queue_scheduler);
                assert!(!(0x30..0x48).contains(&offset));
            }
        }
        assert_eq!(LAYOUT_G14G.queue_scheduler, 0x7c);
        assert_eq!(LAYOUT_G14X.queue_scheduler, 0x78);
        assert_eq!(LAYOUT_G14X.queue_scheduler % 8, 0);
        assert_eq!(LAYOUT_G14X.queue_sentinels, &[0x2c, 0x48, 0x4c]);
        assert_eq!((LAYOUT_G14G.scheduler_marker, LAYOUT_G14X.scheduler_marker), (0x27, 0x33));
    }

    #[test]
    fn aux_pstate_tables_sit_at_the_g14x_offsets() {
        // CS frequencies at +0x1b6c, voltages at +0x1bac, SRAM voltages at +0x1c2c; AFR at
        // +0x1cb4, +0x1cf4, +0x1d74; the firmware copies 0x148 bytes from each table.
        assert_eq!(AUX_PSTATE_BYTES, 0x148);
        assert_eq!(AUX_PSTATES_CS + AUX_PSTATE_FREQUENCY, 0x1b6c);
        assert_eq!(AUX_PSTATES_CS + AUX_PSTATE_VOLTAGE, 0x1bac);
        assert_eq!(AUX_PSTATES_CS + AUX_PSTATE_SRAM_VOLTAGE, 0x1c2c);
        assert_eq!(AUX_PSTATES_CS + AUX_PSTATE_BYTES, AUX_PSTATES_AFR);
        assert_eq!(AUX_PSTATES_AFR + AUX_PSTATE_FREQUENCY, 0x1cb4);
        assert_eq!(AUX_PSTATES_AFR + AUX_PSTATE_VOLTAGE, 0x1cf4);
        assert_eq!(AUX_PSTATES_AFR + AUX_PSTATE_SRAM_VOLTAGE, 0x1d74);
        assert!(AUX_PSTATES_AFR + AUX_PSTATE_BYTES <= LAYOUT_G14X.hardware_bytes);
        assert_eq!(LAYOUT_G14X.hardware_at(AUX_PSTATES_CS), Some(AUX_PSTATES_CS));
        assert_eq!(LAYOUT_G14X.hardware_at(AUX_PSTATES_AFR), Some(AUX_PSTATES_AFR));
    }

    #[test]
    fn hardware_words_are_aligned_words_inside_the_block() {
        for layout in [&LAYOUT_G14G, &LAYOUT_G14X] {
            for &(offset, _) in layout.hardware_words {
                assert_eq!(offset % 4, 0);
                assert!(offset + 4 <= layout.hardware_bytes);
                assert_ne!(offset, 0x1054);
            }
        }
        assert_eq!(LAYOUT_G14X.hardware_words, &[(0xfe4, 1), (0xfc4, 0)]);
        assert!(LAYOUT_G14G.hardware_words.is_empty());
    }

    #[test]
    fn g14g_layout_is_the_identity() {
        for offset in [0, 0x267c, 0x2684, 0x2754, 0x277e, 0x2787] {
            assert_eq!(LAYOUT_G14G.hardware_at(offset), Some(offset));
        }
        for offset in [0x2278, 0x2880, 0x2f28, 0x3b98, 0x62ac, 0x6ac8] {
            assert_eq!(LAYOUT_G14G.controller_at(offset), Some(offset));
        }
        assert_eq!(LAYOUT_G14G.globals_at(0xe40), Some(LAYOUT_G14G.idle_generation));
    }

    #[test]
    fn g14x_layout_maps_the_g14g_words() {
        let l = &LAYOUT_G14X;
        // Hardware: count after the 128-bit mask; the G13G/G14G tail words 8 bytes later.
        assert_eq!(l.hardware_at(0x2668), Some(0x2668));
        assert_eq!(l.hardware_at(0x2684), Some(0x268c));
        assert_eq!(l.hardware_at(0x2724), Some(0x272c));
        assert_eq!(l.hardware_at(0x2754), Some(0x275c));
        assert_eq!(l.hardware_at(0x277e), Some(0x2786));
        assert_eq!(l.hardware_at(0x2787).map(|o| o + 1), Some(l.hardware_bytes));
        // Controller anchors.
        assert_eq!(l.controller_at(0x2278), Some(0x2278));
        assert_eq!(l.controller_at(0x2280), Some(0x2288));
        assert_eq!(l.controller_at(0x22d4), Some(0x22dc));
        assert_eq!(l.controller_at(0x2308), Some(0x2310));
        assert_eq!(l.controller_at(0x2880), Some(0x2c88));
        assert_eq!(l.controller_at(0x2b80), Some(0x2f88));
        assert_eq!(l.controller_at(0x2f28), Some(0x3330));
        assert_eq!(l.controller_at(0x2f34), Some(0x3344));
        assert_eq!(l.controller_at(0x3b98), Some(0x4bb0));
        assert_eq!(l.controller_at(0x3ba0), Some(0x4bb8));
        assert_eq!(l.controller_at(0x3ba8), Some(0x4bc8));
        assert_eq!(l.controller_at(0x62b8), Some(0x92d8));
        assert_eq!(l.controller_at(0x6ac8), Some(0x9ae8));
        assert_eq!(l.controller_at(0x6c47).map(|o| o + 1), Some(l.controller_bytes));
        // Words with no verified place are refused rather than guessed.
        assert_eq!(l.controller_at(0x2320), None);
        assert_eq!(l.controller_at(0x3000), None);
        assert_eq!(l.globals_at(0xa14), None);
        assert_eq!(l.globals_at(0xe44), None);
        // Coefficient tables fit between their neighbours.
        assert_eq!(l.coefficients[0] + 4 * l.sensor_entries, l.coefficients[1]);
        assert!(l.coefficients[1] + 4 * l.sensor_entries <= 0x2c88);
        assert_eq!(l.coefficients[2] + 4 * l.sensor_entries, l.coefficients[3]);
        assert!(l.coefficients[3] + 4 * l.sensor_entries <= 0x4bb0);
        // Globals.
        assert_eq!(l.globals_at(0x58), Some(0x58));
        assert_eq!(l.globals_at(0x6e), Some(0x6e));
        assert_eq!(l.globals_at(0x78), Some(0x7c));
        assert_eq!(l.globals_at(0x84), Some(0x88));
        assert_eq!(l.globals_at(0x98), Some(0x9c));
        assert_eq!(l.globals_at(0x9bc), Some(0x9c0));
        assert_eq!(l.globals_at(0xe0c), Some(0x1218));
        assert_eq!(l.globals_at(0xe28), Some(0x1234));
        assert_eq!(l.globals_at(0xe40), Some(l.idle_generation));
        assert_eq!(l.idle_generation, 0x124c);
        assert!(l.idle_generation + 4 <= l.globals_bytes);
        assert!(l.globals.iter().all(|run| run.end + run.delta <= l.globals_bytes));
        assert!(GLOBALS_PROGRESS.iter().all(|&(at, _)| l.globals_at(at).is_some()));
        // G14X leaves event-assisted completion off; G14G sets it.
        assert!(!l.assisted_completion && LAYOUT_G14G.assisted_completion);
        // The Fender SRAM behind sgx_sram_ptr is the 13.5 T602x SRAM (0x404d60000, 0x20000).
        assert_eq!(l.sram, Some((0xd60000, 0x20000)));
        assert_eq!(LAYOUT_G14G.sram, None);
        // Runtime directory: the root's version word names its size, and the controller
        // pointer and marker keep their G14G distance to each other.
        assert_eq!(l.firmware_word & 0xffff, 0x4b8);
        assert_eq!(LAYOUT_G14G.firmware_word & 0xffff, 0x4c8);
        assert!(l.controller_pointer + 8 <= 0x4b8);
        assert_eq!(LAYOUT_G14G.controller_pointer - l.controller_pointer,
                   LAYOUT_G14G.directory_marker - l.directory_marker);
        // Control: the G16 27.2 recovery block order, inside the object.
        assert_eq!(l.recovery_phase - l.recovery_generation, 0x10);
        assert!(l.recovery_snapshot + 8 * RECOVERY_SNAPSHOT_ENTRIES <= l.flush_ring);
        assert!(l.flush_ring + 0x10 <= l.recovery_generation);
        assert!(l.install_request + 4 <= l.idle_acknowledgement);
        assert!(l.idle_acknowledgement + 4 <= l.control_bytes);
    }

    #[test]
    fn g14x_kick_masks_follow_the_id_nibbles() {
        // Two clusters of one tiler and eight fragment/compute cores each.
        assert_eq!(g14x_kick_masks(0x0222_0881), [0x3, 0xffff, 0xffff]);
        assert_eq!(g14x_kick_masks(0x0228_0121), [0xff, 0xf, 0x3]);
        assert_eq!(g14x_kick_masks(0), [0, 0, 0]);
        assert_eq!(engine_mask(32), u32::MAX);
        assert_eq!(engine_mask(80), u32::MAX);
    }

    #[test]
    fn dpe_ppt_configuration_fits_the_g14x_records() {
        assert!(LAYOUT_G14G.dpe_ppt.is_none());
        let (at, mirror) = LAYOUT_G14X.dpe_ppt.unwrap();
        assert_eq!((at, mirror), (0x8be8, 0xec));
        // The Globals mirror (+0xf0..+0x7c8) overwrites no other Globals word the root writes
        // before it: the 13.5 GlobalsSub words, +0x6e, the performance ceilings and the
        // progress checks.
        let mirrored = mirror + DPE_PPT_SHARED1..mirror + DPE_PPT_BYTES;
        assert_eq!((mirrored.start, mirrored.end), (0xf0, 0x7c8));
        let written = [(0x58, 2), (0x5a, 2), (0x5c, 2), (0x6e, 4), (0x84, 4), (0x88, 4),
                       (0x8c, 4), (0x98, 4)];
        for (offset, bytes) in written.into_iter().chain(GLOBALS_PROGRESS.map(|(o, _)| (o, 4))) {
            if let Some(word) = LAYOUT_G14X.globals_at(offset) {
                assert!(word + bytes <= mirrored.start || word >= mirrored.end);
            }
        }
        let span = at..at + DPE_PPT_BYTES;
        assert!(span.end <= LAYOUT_G14X.controller_bytes);
        // No controller word the G14G writer maps, no coefficient table and no second-die
        // word lies inside it; the shared3 copy (G14G +0x62ac) and the DPE enable word
        // (G14G +0x6ac8, controller +0x9ae8) follow it.
        for run in LAYOUT_G14X.controller {
            assert!(run.end + run.delta <= span.start || run.start + run.delta >= span.end);
        }
        for table in LAYOUT_G14X.coefficients {
            assert!(table + 0x200 <= span.start || table >= span.end);
        }
        for word in LAYOUT_G14X.die1_words.unwrap() {
            assert!(word + 8 <= span.start || word >= span.end);
        }
        assert!(span.end <= LAYOUT_G14X.controller_at(0x62ac).unwrap());
        assert_eq!(LAYOUT_G14X.controller_at(0x6ac8), Some(0x9ae8));
        // The 13.5 HwDataA run: HwDataShared1 (0xa8), unk_hws2 (16 u16), HwDataShared2 (0x510,
        // its unk_508 = 0xc00007 at +0x5d4).
        assert_eq!(DPE_PPT_SHARED1 + 0xa8, DPE_PPT_DC_BUDGETS);
        assert_eq!(DPE_PPT_DC_BUDGETS + 0x20, DPE_PPT_SHARED2);
        assert_eq!(DPE_PPT_SHARED2 + 0x508, 0x5d4);
        assert!(DPE_PPT_SHARED2 + 0x510 <= DPE_PPT_BYTES);
        // The Globals mirror (bytes 4 on) is where the G14G Globals carries the shared tables
        // (+0xec, +0x1b4), moved by the G14X +4 run, and ends where the smart idle-off
        // configuration starts (+0x7c8).
        assert_eq!(LAYOUT_G14X.globals_at(0xec), Some(mirror + DPE_PPT_SHARED1));
        assert_eq!(LAYOUT_G14X.globals_at(0x1b4), Some(mirror + DPE_PPT_SHARED2));
        assert_eq!(mirror + DPE_PPT_BYTES, 0x7c8);
        let globals = mirror + DPE_PPT_SHARED1..mirror + DPE_PPT_BYTES;
        for (offset, _) in GLOBALS_PROGRESS {
            assert!(!globals.contains(&LAYOUT_G14X.globals_at(offset).unwrap()));
        }
        for offset in [0x58, 0x5a, 0x5c, 0x6e, 0x84, 0x88, 0x8c, 0x98] {
            assert!(!globals.contains(&LAYOUT_G14X.globals_at(offset).unwrap()));
        }
    }

    #[test]
    fn dpe_dc_budgets_halve_the_imax_budgets() {
        // The T6020 curve-2 Imax budgets (13.5 hws2.g14.curve2.t1) for every operating point.
        let mut imax = [0xffffu16; 16];
        imax[1..9].copy_from_slice(&[39639, 27525, 19730, 15545, 12449, 10470, 9134, 8506]);
        let mut want = [0u16; 16];
        want[1..9].copy_from_slice(&[19819, 13762, 9865, 7772, 6224, 5235, 4567, 4253]);
        assert_eq!(dpe_dc_cond_budgets(&imax), want);
        assert_eq!(dpe_dc_cond_budgets(&[]), [0; 16]);
    }

    #[test]
    fn fwutil_tunables_follow_the_chip_table() {
        // The 13.5 T602x global_tab.
        let table = [
            0, 2, 2, 1, 1, 90, 75, 1, 1, 1, 2, 90, 75, 1, 1, 1, 2, 90, 75, 1, 1, 1, 1, 90, 75, 1, 1,
        ];
        // Word 1; byte 4 0, 5 2, 6 2; four levels of (debounce up, debounce down, threshold
        // up, threshold down, step up, step down) from byte 7, with
        // 2 as the second debounce of the middle two; byte 31 zero.
        let want: [u8; FWUTIL_TUNABLES_BYTES] = [
            1, 0, 0, 0, 0, 2, 2, 1, 1, 90, 75, 1, 1, 1, 2, 90, 75, 1, 1, 1, 2, 90, 75, 1, 1, 1, 1,
            90, 75, 1, 1, 0,
        ];
        assert_eq!(fwutil_tunables(&table), Some(want));
        assert_eq!(fwutil_tunables(&[0; FWUTIL_TUNABLES_BYTES - 3]), None);
        assert!(LAYOUT_G14G.fwutil_tunables.is_none());
        let at = LAYOUT_G14X.fwutil_tunables.unwrap();
        assert_eq!(at, 0x9e4);
        // Between the compute kill timeout (+0x9d0) and the MTR sensor overrides (+0xa04).
        assert_eq!(at + FWUTIL_TUNABLES_BYTES, 0xa04);
        for (offset, _) in GLOBALS_PROGRESS {
            let offset = LAYOUT_G14X.globals_at(offset).unwrap();
            assert!(offset + 4 <= at || offset >= at + FWUTIL_TUNABLES_BYTES);
        }
        let (_, mirror) = LAYOUT_G14X.dpe_ppt.unwrap();
        assert!(mirror + DPE_PPT_BYTES <= at);
    }

    #[test]
    fn sensor_coefficients_are_indexed_per_cluster() {
        let a0: &[u32] = &[0, 82, 0, 69, 69];
        let a1: &[u32] = &[0, 0, 0, 69, 69];
        let rows = [a0, a1];
        // T6020 fast-die sensors 0x0c000d00 (16 sensors per cluster).
        assert_eq!(sensor_coefficient(&rows, 8, 16), Some(82));
        assert_eq!(sensor_coefficient(&rows, 10, 16), Some(69));
        assert_eq!(sensor_coefficient(&rows, 11, 16), Some(69));
        assert_eq!(sensor_coefficient(&rows, 26, 16), Some(69));
        assert_eq!(sensor_coefficient(&rows, 27, 16), Some(69));
        assert_eq!(sensor_coefficient(&rows, 6, 16), None);
        assert_eq!(sensor_coefficient(&rows, 40, 16), None);
        // T8112: one cluster, the old sensor id - 7 index.
        let t8112: &[u32] = &[0, 0, 0, 0, 53, 0, 53, 53];
        assert_eq!(sensor_coefficient(&[t8112], 11, 16), Some(53));
        assert_eq!(sensor_coefficient(&[t8112], 14, 16), Some(53));
        // T6000/T6001: 8 sensors per cluster, one sensor at index 7 per cluster.
        let g13x_a0: &[u32] = &[9838];
        let g13x_a1: &[u32] = &[9819];
        assert_eq!(sensor_coefficient(&[g13x_a0, g13x_a1], 7, 8), Some(9838));
        assert_eq!(sensor_coefficient(&[g13x_a0, g13x_a1], 15, 8), Some(9819));
        assert_eq!(sensor_coefficient(&[g13x_a0, g13x_a1], 6, 8), None);
        assert_eq!(sensor_coefficient(&[g13x_a0, g13x_a1], 23, 8), None);
        assert_eq!(sensor_coefficient(&[g13x_a0], 7, 7), None);
    }

    #[test]
    fn a_slot_never_rewrites_the_command_it_published_last() {
        const SLOTS: usize = 48;
        let mut owner = [usize::MAX; 2 * SLOTS];
        let mut published = 0u64;
        let mut last = [usize::MAX; SLOTS];
        for round in 0..6 {
            for slot in 0..SLOTS {
                let c = pool_command(slot, spare_buffer(published, slot));
                assert!(c < 2 * SLOTS);
                // Two buffers per slot, never shared with another slot.
                assert!(owner[c] == usize::MAX || owner[c] == slot);
                owner[c] = slot;
                // Never the buffer the slot last published.
                assert_ne!(c, last[slot]);
                assert_ne!(spare_buffer(published, slot), published_buffer(published, slot));
                if last[slot] != usize::MAX {
                    assert_eq!(pool_command(slot, published_buffer(published, slot)), last[slot]);
                }
                // Every third slot's publication fails once: the retry takes the same spare.
                if (slot + round) % 3 == 0 {
                    assert_eq!(pool_command(slot, spare_buffer(published, slot)), c);
                }
                published ^= 1 << slot;
                assert_eq!(pool_command(slot, published_buffer(published, slot)), c);
                last[slot] = c;
            }
        }
    }

    #[test]
    fn head_wraps_and_keeps_one_entry_free() {
        assert_eq!(queue_head(8, 7, 7, 2), Ok(1));
        assert_eq!(queue_head(8, 7, 2, 2), Ok(1));
        assert_eq!(queue_head(8, 7, 2, 3), Err(QueueError::Full));
        assert_eq!(queue_head(8, 7, 0, 1), Err(QueueError::Full));
    }

    #[test]
    fn render_retirement_can_pass_an_earlier_target_across_wrap() {
        for (retired, reached) in [(5, false), (6, true), (7, true), (0, true), (1, true)] {
            assert_eq!(render_cursor_reached(8, 1, retired, 6), Ok(reached));
        }
        assert_eq!(render_cursor_reached(8, 1, 7, 1), Ok(false));
        assert_eq!(render_cursor_reached(8, 1, 8, 1), Err(QueueError::Geometry));
    }

    #[test]
    fn corrupted_cursors_and_invalid_depth_fail_before_publication() {
        for (capacity, write, read, count) in [
            (0, 0, 0, 1),
            (8, 8, 0, 1),
            (8, 0, 8, 1),
            (8, 0, 0, 0),
            (8, 0, 0, 8),
            (1 << 16, 0, 0, 1),
        ] {
            assert_eq!(
                queue_head(capacity, write, read, count),
                Err(QueueError::Geometry)
            );
        }
    }

    #[test]
    fn growth_replies_echo_request_identity_and_clear_unused_words() {
        let request = GrowRequest::decode([2, 9, 31, 1, 0x789a_bcde, 0x1234_5678]);
        assert_eq!(request.halt_count, 0x1234_5678_789a_bcde);
        assert_eq!(
            request.reply(true),
            [
                8,
                1,
                9,
                2,
                31,
                1,
                0x789a_bcde,
                0x1234_5678,
                0,
                0,
                0,
                0,
                0,
                0,
                0,
                0
            ]
        );
        assert_eq!(
            request.reply(false),
            [
                8,
                0,
                9,
                2,
                31,
                1,
                0x789a_bcde,
                0x1234_5678,
                0,
                0,
                0,
                0,
                0,
                0,
                0,
                0
            ]
        );
    }

    #[test]
    fn recovery_events_are_decoded_and_others_stay_notifications() {
        assert_eq!(event_kind(0), EventKind::Fault);
        assert_eq!(event_kind(4), EventKind::Timeout);
        assert_eq!(event_kind(6), EventKind::Grow);
        assert_eq!(event_kind(7), EventKind::ChannelError);
        for kind in [1, 2, 3, 5, 8, u32::MAX] {
            assert_eq!(event_kind(kind), EventKind::Notification);
        }
        // The H1 record [4, 0, 0, 1, ...]: slot in the fourth word.
        assert_eq!(TIMEOUT_SLOT_OFFSET / 4, 3);
    }

    #[test]
    fn recovery_block_geometry_matches_the_g16_order() {
        // Phase 0x10 above the u64 generation, as in the G16/M3 FirmwareData.
        assert_eq!(RECOVERY_PHASE - RECOVERY_GENERATION, 0x10);
        assert_eq!(RECOVERY_SNAPSHOT_ENTRIES, 273);
        assert!(RECOVERY_SNAPSHOT + 8 * RECOVERY_SNAPSHOT_ENTRIES <= RECOVERY_SNAPSHOT_END);
        assert!(RECOVERY_SNAPSHOT_END <= RECOVERY_GENERATION);
    }

    #[test]
    fn only_a_valid_tiler_entry_clears_tiler_storage() {
        // J473 snapshots: stopped tiler {0x1f, ..}, stopped compute {0x7, ..}.
        assert!(stopped_tiler(0x1f));
        assert!(!stopped_tiler(0x7));
        assert!(!stopped_tiler(0x8));
        assert!(stopped_tiler(0x9 | (0x70 << 4)));
    }

    #[test]
    fn a_completed_front_entry_is_not_blamed_for_a_later_stop() {
        // Host list: 0x7900 completed but not yet retired by the host, 0x7a00 stopped.
        let unretired = [0x7900u32, 0x7a00, 0x7b00];
        let mut a = Attribution::default();
        a.add(0x7, 0x7a00, None, |s| unretired.contains(&s));
        assert_eq!(a.result(), Some(Stopped::Compute(0x7a00)));
    }

    #[test]
    fn render_entries_name_the_published_pair() {
        let pair = Some([0x2156600, 0x3156600]);
        let mut a = Attribution::default();
        a.add(0x1f, 0x2156600, pair, |_| false);
        a.add(0x7, 0x3156600, pair, |_| false);
        assert_eq!(a.result(), Some(Stopped::Render));
        // A stopped tiler that matches no published pair is not pinned on compute.
        let mut a = Attribution::default();
        a.add(0x1f, 0x7a00, None, |s| s == 0x7a00);
        assert_eq!(a.result(), None);
    }

    #[test]
    fn untracked_mixed_or_colliding_entries_fail_stop() {
        let mut a = Attribution::default();
        assert_eq!(a.result(), None);
        a.add(0x7, 0x7c00, None, |s| s == 0x7a00);
        assert_eq!(a.result(), None);
        let mut a = Attribution::default();
        a.add(0x7, 0x7a00, None, |s| s == 0x7a00 || s == 0x7b00);
        a.add(0x7, 0x7b00, None, |s| s == 0x7a00 || s == 0x7b00);
        assert_eq!(a.result(), None);
        let mut a = Attribution::default();
        a.add(0x7, 0x3156600, Some([0x2156600, 0x3156600]), |s| s == 0x3156600);
        assert_eq!(a.result(), None);
    }

    #[test]
    fn recovery_rounds_while_draining_need_a_new_generation() {
        assert!(new_round(None, 1));
        assert!(new_round(Some(1), 2));
        assert!(!new_round(Some(2), 2));
        assert!(new_round(Some(u64::MAX), 0));
    }

    #[test]
    fn a_report_read_before_its_round_is_answered_once() {
        // Report, then its round: balanced, nothing left over.
        let mut ledger = RecoveryLedger::default();
        ledger.report();
        ledger.answered(7);
        assert!(ledger.report_answered());
        assert_eq!(ledger.last(), Some(7));
        // A later report with no round open is a stop without recovery: not consumed.
        ledger.report();
        assert!(!ledger.report_answered());
    }

    #[test]
    fn a_stale_report_after_a_drain_round_is_consumed() {
        // Round 7 from its report; round 8 opened while 7's work drained, answered before its
        // report was read. Round 8's report then comes on the next pass, at phase 0.
        let mut ledger = RecoveryLedger::default();
        ledger.report();
        ledger.answered(7);
        ledger.answered(8);
        ledger.report();
        assert!(ledger.report_answered());
        // Round 8 is answered: phase 1 with generation 8 again is not a new round.
        assert!(!new_round(ledger.last(), 8));
        assert!(new_round(ledger.last(), 9));
        // Its credit is spent: a further report without a round is not stale.
        ledger.report();
        assert!(!ledger.report_answered());
    }

    #[test]
    fn a_stale_report_after_a_timeout_round_is_consumed() {
        // The command timeout found phase 1 and answered round 3 before the event was read.
        let mut ledger = RecoveryLedger::default();
        ledger.answered(3);
        ledger.report();
        assert!(ledger.report_answered());
    }

    #[test]
    fn a_timed_out_compute_is_blamed_by_stamp_and_spares_its_neighbours() {
        // Compute list in publication order: (owner, completion stamp, ordinal). Client A's
        // command completed and retired, but the host has not taken it off its list yet; B's
        // command is the one the firmware timed out (event 4); C's command was published after
        // it and waits behind it.
        let flights = [('A', 0x7900u32, 1u64), ('B', 0x7a00, 2), ('C', 0x7b00, 3)];
        let retired = 1;
        let unretired = |stamp| stopped_compute(flights.iter().map(|f| (f.1, f.2)), retired, stamp)
            .is_some();
        // The J473 compute snapshot: one entry {0x7, next stamp of the stopped command}.
        let mut a = Attribution::default();
        a.add(0x7, 0x7a00, None, unretired);
        assert_eq!(a.result(), Some(Stopped::Compute(0x7a00)));
        let stopped = stopped_compute(flights.iter().map(|f| (f.1, f.2)), retired, 0x7a00);
        assert_eq!(stopped, Some(1));
        // blame() dooms every listed command of the stopped command's packet, and only those.
        let guilty = flights[stopped.unwrap()].0;
        let doomed: [bool; 3] = core::array::from_fn(|i| flights[i].0 == guilty);
        assert_eq!(doomed, [false, true, false]);
        // A target naming the retired front is not blamed on it.
        assert_eq!(stopped_compute(flights.iter().map(|f| (f.1, f.2)), retired, 0x7900), None);
        let mut a = Attribution::default();
        a.add(0x7, 0x7900, None, unretired);
        assert_eq!(a.result(), None);
    }

    #[test]
    fn the_command_timeout_fails_all_only_without_a_recovery_round() {
        assert_eq!(command_timeout_action(1), TimeoutAction::Recover);
        // Silent hang: no round open.
        assert_eq!(command_timeout_action(0), TimeoutAction::FailAll);
        // The host's own phases or anything else: the handshake is not the firmware's to
        // continue, so the host does not answer it from a timeout.
        for phase in [2, 3, 4, u32::MAX] {
            assert_eq!(command_timeout_action(phase), TimeoutAction::FailAll);
        }
    }

    #[test]
    fn a_withdrawn_stopped_packet_keeps_its_guard() {
        // The scheduler withdraws a packet whose stopped command left the queue: it is no
        // longer live, but it is kept, so its guard stays.
        assert!(!guard_releasable(false, true));
        // Still in a queue, kept or not.
        assert!(!guard_releasable(true, false));
        assert!(!guard_releasable(true, true));
        // Retired innocent work.
        assert!(guard_releasable(false, false));
    }

    #[test]
    fn kept_packets_are_bounded_per_boot() {
        assert!(quarantine_fits(0));
        assert!(quarantine_fits(QUARANTINE_LIMIT - 1));
        assert!(!quarantine_fits(QUARANTINE_LIMIT));
        assert!(!quarantine_fits(usize::MAX));
        // Innocent clients keep at least half of the 63 user UAT contexts.
        assert!(2 * QUARANTINE_LIMIT <= 63);
    }

    #[test]
    fn progress_words_fit_the_globals_and_leave_power_words_alone() {
        let power = [0x58usize, 0x5a, 0x5c, 0x6e, 0x84, 0x88, 0x8c, 0x98];
        for (i, &(at, value)) in GLOBALS_PROGRESS.iter().enumerate() {
            assert_eq!(at % 4, 0);
            assert!(at + 4 <= GLOBALS_BYTES);
            assert_ne!(value, 0);
            assert!(power.iter().all(|&p| p + 4 <= at || at + 4 <= p));
            assert!(GLOBALS_PROGRESS[i + 1..].iter().all(|&(other, _)| other != at));
        }
        // Every progress interval is set: a zero interval is what stopped work in a poll.
        for at in [0x998, 0x99c, 0x9a0] {
            assert!(GLOBALS_PROGRESS.iter().any(|&(o, v)| o == at && v != 0));
        }
        // DM2 compute progress watchdogs (~4 ms/tick) must allow 1.5 s dispatches while
        // still recovering before the 5 s host command timeout, matching g16/fw/initdata.
        let soft = GLOBALS_PROGRESS.iter().find(|&&(o, _)| o == 0x9c8).unwrap().1;
        let kill = GLOBALS_PROGRESS.iter().find(|&&(o, _)| o == 0x9cc).unwrap().1;
        assert_eq!(soft, 750);
        assert_eq!(kill, 800);
        assert!(soft < kill);
    }

    #[test]
    fn pending_rank_ages_waiting_lower_priority_without_reordering_one_queue() {
        // One level behind (LOW=0 vs NORMAL=1): busy NORMAL wins for PENDING_AGE_TURNS - 1 turns.
        let before = PENDING_AGE_TURNS - 1;
        assert!(pending_rank(1, 0, before, before) < pending_rank(0, 0, 0, before));
        // At PENDING_AGE_TURNS, LOW ages one level to NORMAL and wins on older last_served.
        let at = PENDING_AGE_TURNS;
        assert!(pending_rank(0, 0, 0, at) < pending_rank(1, 0, at, at));
        // Once LOW is served, a second waiting LOW packet resets its wait and NORMAL resumes.
        assert!(pending_rank(1, 0, at, at + 1) < pending_rank(0, 0, at + 1, at + 1));

        // Sustained 3-priority load (HIGH=2, NORMAL=1, LOW=0): every queue makes bounded progress.
        let mut served = [0u64; 3];
        let mut counts = [0u64; 3];
        let mut turn = 0u64;
        for _ in 0..500 {
            let best = (0..3usize)
                .min_by_key(|&u| pending_rank(u as u8, 0, served[u], turn))
                .unwrap();
            turn += 1;
            served[best] = turn;
            counts[best] += 1;
        }
        assert!(counts[2] > counts[1] && counts[1] > 0 && counts[0] > 0);

        // Two packets from the same queue keep submission order (earlier entered <= later entered).
        assert!(pending_rank(0, 10, 0, 100) <= pending_rank(0, 20, 0, 100));
        assert!(pending_rank(0, 10, 50, 100) <= pending_rank(0, 20, 50, 100));
    }

    /// Size of the 27.2 compute command.
    const COMPUTE_COMMAND_BYTES: usize = 0x358;

    /// Byte ranges `encode_compute` (gpu/v27_2.rs) writes in the 27.2 compute command, and
    /// the words its stream hands the firmware to write (+0x264, +0x2c4, +0x304, +0x314,
    /// +0x340).
    const COMPUTE_WRITES: &[(usize, usize)] = &[
        (0, 4), (4, 8), (0xc, 4), (0x10, 8),
        (0x68, 8), (0x70, 8), (0x78, 8), (0x80, 8), (0x88, 8), (0x90, 8), (0x98, 8), (0xa0, 8),
        (0xc0, 8),
        (0x1e8, 8), (0x1f0, 4), (0x220, 8), (0x228, 8), (0x264, 8), (0x270, 4),
        (0x298, 0x20), (0x2c4, 0x18), (0x304, 8), (0x314, 8), (0x334, 0x14),
    ];

    /// Whether `len` bytes at `at` fit the command and are none the compute encoder uses.
    fn free(at: usize, len: usize) -> bool {
        at + len <= COMPUTE_COMMAND_BYTES
            && COMPUTE_WRITES.iter().all(|&(o, l)| o + l <= at || at + len <= o)
    }

    #[test]
    fn the_compute_helper_lands_in_free_job_parameters() {
        let mut cmd = [0u8; COMPUTE_COMMAND_BYTES];
        encode_compute_helper(&mut cmd, COMPUTE_JOB_PARAMETERS1, 0x1235, 0x11_2233_4400, 0x7_0000);
        let read64 = |at: usize| u64::from_le_bytes(cmd[at..at + 8].try_into().unwrap());
        let read32 = |at: usize| u32::from_le_bytes(cmd[at..at + 4].try_into().unwrap());
        assert_eq!((read32(0xa8), read64(0xb0), read32(0xb8)), (0x1235, 0x11_2233_4400, 0x7_0000));
        for (at, len) in [(0xa8, 4), (0xb0, 8), (0xb8, 4)] {
            assert!(free(at, len));
        }
    }

    #[test]
    fn the_compute_samplers_sit_between_the_encoder_mask_and_the_job_meta() {
        let mut cmd = [0u8; COMPUTE_COMMAND_BYTES];
        encode_compute_samplers(&mut cmd, COMPUTE_SAMPLER_HEAP, 0x2d_fff4_4000, 1024);
        let read64 = |at: usize| u64::from_le_bytes(cmd[at..at + 8].try_into().unwrap());
        let read32 = |at: usize| u32::from_le_bytes(cmd[at..at + 4].try_into().unwrap());
        assert_eq!(
            (read64(0x284), read32(0x28c), read32(0x290)),
            (0x2d_fff4_4000, 1024, 1025)
        );
        // After the encoder mask (+0x270) and before the JobMeta stamps (+0x298), in no other
        // word the compute encoder writes.
        for (at, len) in [(0x284, 8), (0x28c, 4), (0x290, 4)] {
            assert!(free(at, len));
            assert!(0x270 + 4 <= at && at + len <= 0x298);
        }
        // The firmware takes the count and the bound as 11-bit fields.
        assert!(compute_sampler_max(1024) < 1 << 11);

        let mut none = [0u8; COMPUTE_COMMAND_BYTES];
        encode_compute_samplers(&mut none, COMPUTE_SAMPLER_HEAP, 0, 0);
        assert!(none.iter().all(|&b| b == 0));
    }

    #[test]
    fn flush_stamps_follows_the_compute_job_meta_and_misses_the_user_pair() {
        // The JobMeta words the encoder writes end right before it: slot at +0x2b0.
        assert_eq!(COMPUTE_FLUSH_STAMPS, 0x2b0 + 4);
        assert!(COMPUTE_FLUSH_STAMPS + 4 <= COMPUTE_USER_TIMESTAMPS);
        assert_eq!(COMPUTE_FLUSH_STAMPS % 4, 0);
    }

    #[test]
    fn a_timestamp_operation_names_the_pair_only_when_there_is_one() {
        assert_eq!(user_timestamp_pointer(0x1000, [0, 0]), 0);
        assert_eq!(user_timestamp_pointer(0x1000, [0x40, 0]), 0x1000);
        assert_eq!(user_timestamp_pointer(0x1000, [0, 0x48]), 0x1000);
    }

    #[test]
    fn each_pool_slot_has_its_own_render_stamp_pair() {
        let base = 0xffff_ffa1_8140_4000;
        assert_eq!(render_stamp_pair(base, 0, 48), Some([base, base + 8]));
        assert_eq!(render_stamp_pair(base, 47, 48), Some([base + 47 * 16, base + 47 * 16 + 8]));
        assert_eq!(render_stamp_pair(base, 48, 48), None);
        assert_eq!(render_stamp_pair(u64::MAX - 4, 0, 48), None);
        // Neighbouring pairs never overlap.
        let [_, end0] = render_stamp_pair(base, 0, 48).unwrap();
        let [start1, _] = render_stamp_pair(base, 1, 48).unwrap();
        assert!(end0 + 8 <= start1);
    }

    #[test]
    fn a_stage_with_any_user_stamp_writes_the_kernel_pair() {
        let kernel = [0xffff_ffa1_8140_4010, 0xffff_ffa1_8140_4018];
        assert_eq!(redirect_render_stamps([0, 0], kernel), [0, 0]);
        assert_eq!(redirect_render_stamps([0x40, 0], kernel), kernel);
        assert_eq!(redirect_render_stamps([0, 0x48], kernel), kernel);
        assert_eq!(redirect_render_stamps([0x40, 0x48], kernel), kernel);
        // The redirected pair names the kernel's page, so the operation's user word does too.
        assert_eq!(user_timestamp_pointer(0x9000, redirect_render_stamps([0x40, 0], kernel)),
                   0x9000);
        assert_eq!(user_timestamp_pointer(0x9000, redirect_render_stamps([0, 0], kernel)), 0);
    }

    #[test]
    fn retirement_publishes_only_requested_written_stamps() {
        assert_eq!(retired_render_stamps([true, true], [5, 9]), [Some(5), Some(9)]);
        assert_eq!(retired_render_stamps([true, false], [5, 9]), [Some(5), None]);
        assert_eq!(retired_render_stamps([false, true], [5, 9]), [None, Some(9)]);
        assert_eq!(retired_render_stamps([true, true], [0, 9]), [None, Some(9)]);
        assert_eq!(retired_render_stamps([false, false], [5, 9]), [None, None]);
    }

    #[test]
    fn the_compute_user_pair_lands_in_a_free_place() {
        let mut cmd = [0u8; COMPUTE_COMMAND_BYTES];
        let pair = [0xffff_ffa1_8140_0010, 0xffff_ffa1_8140_0018];
        assert_eq!(encode_compute_timestamps(&mut cmd, COMPUTE_USER_TIMESTAMPS, 0x8000, pair),
                   0x8000 + 0x2dc);
        let read64 = |at: usize| u64::from_le_bytes(cmd[at..at + 8].try_into().unwrap());
        assert_eq!([read64(0x2dc), read64(0x2e4)], pair);
        assert!(free(0x2dc, 16));
        // No timestamps leave the command as it was.
        let mut empty = [0u8; COMPUTE_COMMAND_BYTES];
        assert_eq!(encode_compute_timestamps(&mut empty, COMPUTE_USER_TIMESTAMPS, 0x8000, [0; 2]),
                   0);
        assert!(empty.iter().all(|&b| b == 0));
    }

    #[test]
    fn startup_idle_policy_handles_calibration_and_publish_errors() {
        // Without DT power-controller calibration, keep-powered always stays active.
        assert_eq!(
            startup_idle_policy(false, Ok(())),
            StartupIdlePolicy::KeepPowered
        );
        assert_eq!(
            startup_idle_policy(false, Err(false)),
            StartupIdlePolicy::KeepPowered
        );
        assert_eq!(
            startup_idle_policy(false, Err(true)),
            StartupIdlePolicy::KeepPowered
        );

        // With calibration, confirmed publication enables runtime idle power-off.
        assert_eq!(
            startup_idle_policy(true, Ok(())),
            StartupIdlePolicy::AllowOff
        );

        // Pre-publication failure leaves the previously confirmed keep-powered mode intact.
        assert_eq!(
            startup_idle_policy(true, Err(false)),
            StartupIdlePolicy::KeepPowered
        );

        // Post-publication failure leaves the active policy uncertain and must fail cleanly.
        assert_eq!(
            startup_idle_policy(true, Err(true)),
            StartupIdlePolicy::FailUncertain
        );
    }

    #[test]
    fn auto_pm_state_tracks_failures_and_transitions_independently() {
        const EOPNOTSUPP_ERR: i32 = -95;

        // Unsupported provider topology (-EOPNOTSUPP) proceeds with probe, never enables PMGR
        // auto-PM later, and leaves deep-sleep prepare/abort/stop as clean no-ops.
        let mut unsupported = AutoPmState::probe_clear(Err(EOPNOTSUPP_ERR), EOPNOTSUPP_ERR)
            .expect("unsupported provider topology must not fail probe");
        assert!(unsupported.is_unsupported());
        assert!(!unsupported.is_enabled());
        assert_eq!(unsupported.abort_action(), DeepAbortAction::Reopen);
        let mut unsupported_calls = 0usize;
        unsupported.ensure_enabled(true, || {
            unsupported_calls += 1;
            Ok::<(), i32>(())
        });
        assert_eq!(
            unsupported.clear_for_transition(|| {
                unsupported_calls += 1;
                Err(-5)
            }),
            Ok(())
        );
        assert_eq!(unsupported_calls, 0);

        // Managed-domain transition failures on probe (-EIO, -EBUSY, -ETIMEDOUT) refuse probe.
        assert_eq!(AutoPmState::probe_clear(Err(-5), EOPNOTSUPP_ERR), Err(-5));
        assert_eq!(AutoPmState::probe_clear(Err(-16), EOPNOTSUPP_ERR), Err(-16));
        assert_eq!(AutoPmState::probe_clear(Err(-110), EOPNOTSUPP_ERR), Err(-110));

        let mut auto_pm = AutoPmState::probe_clear(Ok(()), EOPNOTSUPP_ERR).unwrap();
        assert!(!auto_pm.is_enabled());
        assert!(!auto_pm.is_unsupported());
        assert!(!auto_pm.is_uncertain());
        assert_eq!(auto_pm.abort_action(), DeepAbortAction::Reopen);

        // Startup failure keeps PMGR auto-PM Disabled even when firmware allow-off is active.
        auto_pm.ensure_enabled(true, || Err(-5));
        assert!(!auto_pm.is_enabled());

        // Clearing when already Disabled does not invoke hardware PMGR transition.
        let mut called = false;
        assert_eq!(
            auto_pm.clear_for_transition(|| {
                called = true;
                Err(-5)
            }),
            Ok(())
        );
        assert!(!called);

        // Successful startup enablement sets Enabled.
        auto_pm.ensure_enabled(true, || Ok::<(), i32>(()));
        assert!(auto_pm.is_enabled());

        // Partial PMGR clear (write cleared AUTO_ENABLE, ACTIVE timed out with -ETIMEDOUT)
        // must transition to Uncertain, never falsely claim Enabled, refuse reopening submissions,
        // and refuse re-enabling without reprobe/recovery.
        assert_eq!(auto_pm.clear_for_transition(|| Err(-110)), Err(-110));
        assert!(!auto_pm.is_enabled());
        assert!(auto_pm.is_uncertain());
        assert_eq!(auto_pm.abort_action(), DeepAbortAction::FailStop);
        let mut reenable_called = false;
        auto_pm.ensure_enabled(true, || {
            reenable_called = true;
            Ok::<(), i32>(())
        });
        assert!(!reenable_called);
        assert!(auto_pm.is_uncertain());

        // Clearing from Uncertain still invokes hardware clear: a register write failure (-EIO)
        // stays Uncertain and refuses teardown; a subsequent clean clear reaches Disabled.
        assert_eq!(auto_pm.clear_for_transition(|| Err(-5)), Err(-5));
        assert!(auto_pm.is_uncertain());
        assert_eq!(auto_pm.clear_for_transition(|| Ok::<(), i32>(())), Ok(()));
        assert!(!auto_pm.is_enabled());
        assert!(!auto_pm.is_uncertain());
        assert_eq!(auto_pm.abort_action(), DeepAbortAction::Reopen);

        auto_pm.ensure_enabled(false, || Ok::<(), i32>(()));
        assert!(!auto_pm.is_enabled());

        auto_pm.ensure_enabled(true, || Ok::<(), i32>(()));
        assert!(auto_pm.is_enabled());
    }

    /// A compute command with every word set, and variants without the optional parts.
    fn sample_commands() -> [ComputeCommand; 3] {
        let full = ComputeCommand {
            cmd_va: 0xffff_ffa0_0012_3000,
            stream_va: 0xffff_ffa0_0045_6400,
            tracking: 0xffff_ffa0_0078_9100,
            timestamps: 0xffff_ffa1_8100_0080,
            queue: 0xffff_ffa0_0abc_d000,
            slot: 0x2a,
            stamp: 0xffff_ffa1_8000_0150,
            fw_stamp: 0xffff_ffa1_8000_0950,
            compute_state: 0xffff_ffa0_0101_0000,
            stamp_value: 0x1234_5600,
            context: 7,
            sequence: 0x1_0000_0042,
            cdm_base: 0x15_0000_2000,
            cdm_end: 0x15_0000_2040,
            usc_base: 0x11_0000_0000,
            preempt: 0x15_0010_0000,
            preempt1: 0x7_5e00,
            user_timestamps: [0x16_0000_0010, 0x16_0000_0018],
            helper_binary: 0x4_5671,
            helper_data: 0x17_0000_0400,
            helper_config: 0x40_0040,
            sampler_heap: 0x2d_fff4_4000,
            sampler_count: 17,
        };
        let plain = ComputeCommand {
            user_timestamps: [0; 2], helper_binary: 0, helper_data: 0, helper_config: 0,
            sampler_heap: 0, sampler_count: 0, ..full
        };
        let boot = ComputeCommand { context: 0, sequence: 0, slot: 1, ..plain };
        [full, plain, boot]
    }

    fn word32(b: &[u8], at: usize) -> u32 {
        u32::from_le_bytes(b[at..at + 4].try_into().unwrap())
    }

    fn word64(b: &[u8], at: usize) -> u64 {
        u64::from_le_bytes(b[at..at + 8].try_into().unwrap())
    }

    /// The G14G compute encoder as `gpu/v27_2.rs` had it before the family layouts, word for
    /// word: the reference the G14G output must keep matching.
    fn g14g_reference(cmd: &mut [u8], stream: &mut [u8], c: &ComputeCommand) {
        let cmd_va = c.cmd_va;
        put32(cmd, 0, 3);
        put64(cmd, 4, c.sequence);
        put32(cmd, 0xc, c.context);
        put64(cmd, 0x10, c.tracking);
        let p2 = c.preempt + c.preempt1;
        for (at, v) in [(0x00, c.preempt), (0x08, c.cdm_base), (0x10, p2), (0x18, p2 + 8),
                        (0x20, p2 + 16), (0x28, p2 + 24), (0x30, c.usc_base), (0x38, 0x8c60),
                        (0x58, 1)] {
            put64(cmd, 0x68 + at, v);
        }
        put64(cmd, 0x1e8, c.stream_va);
        put32(cmd, 0x1f0, 0x2c0);
        put64(cmd, 0x220, c.preempt);
        put64(cmd, 0x228, c.cdm_end);
        put32(cmd, 0x270, u32::MAX);
        put64(cmd, 0x298, c.stamp);
        put64(cmd, 0x2a0, c.fw_stamp);
        put32(cmd, 0x2a8, c.stamp_value);
        put32(cmd, 0x2b0, c.slot);
        put32(cmd, 0x2b4, 1);
        put64(cmd, 0x2cc, c.timestamps);
        put64(cmd, 0x2d4, c.timestamps + 8);
        put32(cmd, 0x33c, 1);
        put64(cmd, 0x334, c.timestamps + 0x20);
        put64(cmd, 0x2dc, c.user_timestamps[0]);
        put64(cmd, 0x2e4, c.user_timestamps[1]);
        let user = if c.user_timestamps == [0; 2] { 0 } else { cmd_va + 0x2dc };
        put32(cmd, 0x68 + 0x40, c.helper_binary);
        put64(cmd, 0x68 + 0x48, c.helper_data);
        put32(cmd, 0x68 + 0x50, c.helper_config);
        put64(cmd, 0x284, c.sampler_heap);
        put32(cmd, 0x28c, c.sampler_count);
        put32(cmd, 0x290, if c.sampler_count == 0 { 0 } else { c.sampler_count + 1 });

        put32(stream, 0, 11);
        put32(stream, 0x28, 1);
        put64(stream, 0x160, c.sequence);
        put64(stream, 0x04, cmd_va + 0x18);
        put64(stream, 0x0c, cmd_va + 0x68);
        put64(stream, 0x14, c.compute_state);
        put64(stream, 0x1c, c.queue);
        put32(stream, 0x24, c.context);
        put32(stream, 0x34, c.slot);
        put64(stream, 0x3c, cmd_va + 0x1f4);
        put64(stream, 0x158, cmd_va + 0x340);
        for (at, op, selected) in [(0x16c, 0x8000_0003u32, 0x2ccu64), (0x1bc, 3, 0x2d4)] {
            put32(stream, at, op);
            put64(stream, at + 0x04, cmd_va + 0x2c4);
            put64(stream, at + 0x0c, cmd_va + 0x2cc);
            put64(stream, at + 0x14, cmd_va + selected);
            put64(stream, at + 0x1c, c.queue);
            put64(stream, at + 0x24, user);
            put64(stream, at + 0x2c, cmd_va + 0x314);
            put64(stream, at + 0x34, cmd_va + 0x264);
        }
        put32(stream, 0x1b8, 0x0080_0000);
        let finish = 0x208;
        put32(stream, finish, 12);
        put64(stream, finish + 4, c.compute_state);
        put64(stream, finish + 0x0c, c.queue);
        put32(stream, finish + 0x14, c.context);
        put64(stream, finish + 0x18, cmd_va + 0x1f4);
        put64(stream, finish + 0x2c, c.fw_stamp);
        put32(stream, finish + 0x34, c.stamp_value);
        put32(stream, finish + 0x5c, (-(finish as i32)) as u32);
        put64(stream, finish + 0x71, cmd_va + 0x340);
        put64(stream, finish + 0x79, cmd_va + 0x304);
        put32(stream, finish + 0x84, 0x4000_0002);
    }

    /// Test buffers a little larger than each command and stream, so a stray write shows (and
    /// small enough for a KUnit stack).
    const SLACK: usize = 0x20;
    const G14G_COMMAND: usize = COMPUTE_G14G.command_bytes + SLACK;
    const G14X_COMMAND: usize = COMPUTE_G14X.command_bytes + SLACK;
    const STREAM: usize = COMPUTE_G14X.stream_bytes() + SLACK;
    /// gpu/v27_2.rs: the pool's command and stream strides, and the boot job's stream.
    const POOL_COMMAND_STRIDE: usize = 0x1000;
    const POOL_STREAM_STRIDE: usize = 0x400;

    #[test]
    fn the_g14g_compute_encoding_is_unchanged() {
        let (mut cmd, mut stream) = ([0u8; G14G_COMMAND], [0u8; STREAM]);
        let (mut old_cmd, mut old_stream) = ([0u8; G14G_COMMAND], [0u8; STREAM]);
        for c in sample_commands() {
            cmd.fill(0);
            stream.fill(0);
            old_cmd.fill(0);
            old_stream.fill(0);
            assert!(encode_compute(&LAYOUT_G14G.compute, &mut cmd, &mut stream, &c));
            g14g_reference(&mut old_cmd, &mut old_stream, &c);
            assert!(cmd == old_cmd);
            assert!(stream == old_stream);
            assert!(cmd[COMPUTE_G14G.command_bytes..].iter().all(|&b| b == 0));
        }
        // The G14G encoder writes only the words the free-place tests above reserve and the
        // helper program, samplers and user pair those tests place.
        let c = sample_commands()[0];
        cmd.fill(0);
        stream.fill(0);
        assert!(encode_compute(&COMPUTE_G14G, &mut cmd, &mut stream, &c));
        let optional = [(0xa8, 4), (0xb0, 8), (0xb8, 4), (0x284, 0x10), (0x2dc, 0x10)];
        let placed = |at: usize| !free(at, 1) || optional.iter().any(|&(o, l)| o <= at && at < o + l);
        assert!(cmd[..COMPUTE_G14G.command_bytes].iter().enumerate().all(|(at, &b)| b == 0 || placed(at)));
    }

    #[test]
    fn g14g_compute_layout_is_the_old_encoders() {
        let l = &COMPUTE_G14G;
        assert_eq!(l.command_bytes, COMPUTE_COMMAND_BYTES);
        assert_eq!(l.setup, ComputeSetup::Parameters { pointee: 0x18, parameters: 0x68 });
        assert_eq!((l.stream, l.job_parameters2, l.preempt, l.encoder_mask), (0x1e8, 0x1f4, 0x220, 0x270));
        assert_eq!((l.samplers, l.job_meta, l.flush_stamps), (0x284, 0x298, 0x2b4));
        assert_eq!(l.slots, ComputeSlots::Combined);
        assert_eq!((l.command_time, l.timestamps, l.user_timestamps), (0x2c4, 0x2cc, 0x2dc));
        assert_eq!((l.timestamp_words, l.finish_word), ([0x314, 0x264], 0x304));
        assert_eq!((l.latch, l.start_flag, l.start_shift, l.wait_for_idle), (0x334, 0x340, 0, 0x0080_0000));
        assert_eq!(l.stream_ops(), [0x16c, 0x1b8, 0x1bc, 0x208, 0x28c]);
        assert_eq!(l.stream_bytes(), 0x2c0);
        assert_eq!(l.command_buffer_bytes(), 0x400);
        assert_eq!(LAYOUT_G14G.compute, COMPUTE_G14G);
    }

    /// G14X command words, where the G14S firmware reads them.
    #[test]
    fn g14x_compute_command_words_are_in_place() {
        let (g, x) = (&COMPUTE_G14G, &COMPUTE_G14X);
        assert_eq!(LAYOUT_G14X.compute, COMPUTE_G14X);
        // The size the G14S firmware cache-maintains: the G14G command with its tail 0x578
        // later and 0x10 more bytes after it.
        assert_eq!(x.command_bytes, 0x8e0);
        assert_eq!(x.command_bytes, g.command_bytes + COMPUTE_G14X_TAIL + 0x10);
        // The register list at +0x20, its VA at +0x720, its count at +0x728, the
        // helper configuration at +0x758; JobParameters2 +0x5c (13.5 unk_g14x) at +0x7c8.
        assert_eq!(x.setup, ComputeSetup::Registers { registers: 0x20, helper_config: 0x758,
                                                      cdm_config: 0x7c8 });
        assert_eq!(0x20 + REGISTER_LIST_SELF, 0x720);
        assert_eq!(0x20 + REGISTER_LIST_COUNT, 0x728);
        // The stream pointer and size (G14S command parser +0x760/+0x768), JobParameters2
        // (StartCompute +0x44, FinishCompute +0x18), its preemption buffer and CDM end
        // (+0x798/+0x7a0).
        assert_eq!((x.stream, x.job_parameters2, x.preempt), (0x760, 0x76c, 0x798));
        // EncoderParams mask (the firmware's 14-bit pair +0x7e4/+0x7e8), samplers (its sampler
        // setup +0x7fc/+0x804/+0x808).
        assert_eq!((x.encoder_mask, x.samplers), (0x7e8, 0x7fc));
        // JobMeta (+0x810..+0x82c; post-processing reads +0x820/+0x828/+0x82c).
        assert_eq!((x.job_meta, x.flush_stamps), (0x810, 0x82c));
        // The event slot at JobMeta +0x14 and StartCompute +0x170, the queue's index at JobMeta
        // +0x18 and StartCompute +0x3c.
        assert_eq!(x.slots, ComputeSlots::Split { start_slot: 0x170 });
        assert_eq!(START_EVENT_SLOT_G14X + 4, x.start_bytes());
        // Timestamp operations: +0x83c, +0x844/+0x84c, user pair +0x854; the compute pair
        // (0x88c, 0x7dc).
        assert_eq!((x.command_time, x.timestamps, x.user_timestamps), (0x83c, 0x844, 0x854));
        assert_eq!(x.timestamp_words, [0x88c, 0x7dc]);
        // FinishCompute +0x79 and +0x71; the latch (command parser +0x8ac/+0x8b4/+0x8b8).
        assert_eq!((x.finish_word, x.start_flag, x.latch), (0x87c, 0x8b8, 0x8ac));
        // Every tail word is its G14G word moved by the same distance.
        for (gw, xw) in [(g.stream, x.stream), (g.job_parameters2, x.job_parameters2),
                         (g.preempt, x.preempt), (g.encoder_mask, x.encoder_mask),
                         (g.samplers, x.samplers), (g.job_meta, x.job_meta),
                         (g.flush_stamps, x.flush_stamps), (g.command_time, x.command_time),
                         (g.timestamps, x.timestamps), (g.user_timestamps, x.user_timestamps),
                         (g.timestamp_words[0], x.timestamp_words[0]),
                         (g.timestamp_words[1], x.timestamp_words[1]),
                         (g.finish_word, x.finish_word), (g.latch, x.latch),
                         (g.start_flag, x.start_flag)] {
            assert!(gw >= COMPUTE_TAIL_START);
            assert_eq!(xw, gw + COMPUTE_G14X_TAIL);
        }
        assert!(x.start_flag + 4 <= x.command_bytes);
        // The list, its trailer and the helper copy end before the stream pointer.
        assert!(0x20 + REGISTER_LIST_COUNT + 2 <= 0x758 && 0x758 + 8 <= x.stream);
        assert_eq!(x.command_buffer_bytes(), 0xc00);
    }

    #[test]
    fn g14x_compute_stream_words_are_in_place() {
        let x = &COMPUTE_G14X;
        // StartCompute 0x174 bytes (the G14S handler steps 0x170 past +0x4), two 0x4c-byte
        // Timestamp operations around the wait-for-idle word, FinishCompute 0x84 bytes, the end.
        assert_eq!(x.start_bytes(), 0x174);
        assert_eq!(x.stream_ops(), [0x174, 0x1c0, 0x1c4, 0x210, 0x294]);
        assert_eq!(x.stream_bytes(), 0x2c0);
        let c = sample_commands()[0];
        let va = c.cmd_va;
        let (mut cmd, mut stream) = ([0u8; G14X_COMMAND], [0u8; STREAM]);
        assert!(encode_compute(x, &mut cmd, &mut stream, &c));
        // The G14S command parser: stream pointer and size, first operation StartCompute.
        assert_eq!((word64(&cmd, 0x760), word32(&cmd, 0x768)), (c.stream_va, 0x2c0));
        assert_eq!(word32(&stream, 0) & 0x3f, 11);
        // StartCompute: no unk_pointer or JobParameters1; the list at +0x14; the G14G words
        // from +0x14 on 8 bytes later.
        assert_eq!((word64(&stream, 0x04), word64(&stream, 0x0c)), (0, 0));
        assert_eq!(word64(&stream, 0x14), va + 0x20);
        assert_eq!(word64(&stream, 0x1c), c.compute_state);
        assert_eq!(word64(&stream, 0x24), c.queue);
        assert_eq!((word32(&stream, 0x2c), word32(&stream, 0x30)), (c.context, 1));
        // The queue's index at +0x3c and the event slot in the record's last word.
        assert_eq!((word32(&stream, 0x3c), word32(&stream, 0x170)), (COMPUTE_QUEUE_INDEX, c.slot));
        assert_eq!(word64(&stream, 0x44), va + 0x76c);
        assert_eq!(word64(&stream, 0x160), va + 0x8b8);
        assert_eq!(word64(&stream, 0x168), c.sequence);
        // Timestamp operations name the moved command words.
        for (at, op, selected) in [(0x174, 0x8000_0003, 0x844), (0x1c4, 3, 0x84c)] {
            assert_eq!(word32(&stream, at), op);
            assert_eq!(word64(&stream, at + 0x04), va + 0x83c);
            assert_eq!(word64(&stream, at + 0x0c), va + 0x844);
            assert_eq!(word64(&stream, at + 0x14), va + selected);
            assert_eq!(word64(&stream, at + 0x1c), c.queue);
            assert_eq!(word64(&stream, at + 0x24), va + 0x854);
            assert_eq!(word64(&stream, at + 0x2c), va + 0x88c);
            assert_eq!(word64(&stream, at + 0x34), va + 0x7dc);
        }
        assert_eq!(word32(&stream, 0x1c0), 1);
        // FinishCompute, as on G14G, naming the moved words; it branches back 0x210 bytes.
        assert_eq!(word32(&stream, 0x210), 12);
        assert_eq!(word64(&stream, 0x214), c.compute_state);
        assert_eq!(word64(&stream, 0x21c), c.queue);
        assert_eq!(word32(&stream, 0x224), c.context);
        assert_eq!(word64(&stream, 0x228), va + 0x76c);
        assert_eq!((word64(&stream, 0x23c), word32(&stream, 0x244)), (c.fw_stamp, c.stamp_value));
        assert_eq!(word32(&stream, 0x26c) as i32, -0x210);
        assert_eq!(word64(&stream, 0x281), va + 0x8b8);
        assert_eq!(word64(&stream, 0x289), va + 0x87c);
        assert_eq!(word32(&stream, 0x294), 0x4000_0002);
        assert!(stream[0x298..].iter().all(|&b| b == 0));
    }

    #[test]
    fn g14x_compute_register_list_holds_the_cdm_writes() {
        let c = sample_commands()[0];
        let (mut cmd, mut stream) = ([0u8; G14X_COMMAND], [0u8; STREAM]);
        assert!(encode_compute(&COMPUTE_G14X, &mut cmd, &mut stream, &c));
        let p2 = c.preempt + c.preempt1;
        let expected: [(u32, u64); COMPUTE_REGISTERS] = [
            (0x1a510, c.preempt), (0x1a420, c.cdm_base), (0x1a4d0, p2), (0x1a4d8, p2 + 8),
            (0x1a4e0, p2 + 16), (0x1a4e8, p2 + 24), (0x10071, c.usc_base),
            (0x11841, c.helper_binary.into()), (0x11849, c.helper_data),
            (0x11f81, c.helper_config.into()), (0x1a440, 0x24201), (0x12091, 0),
            (0x1a540, 0), (0x014a9, 0),
        ];
        for (i, &(number, value)) in expected.iter().enumerate() {
            assert_eq!((word32(&cmd, 0x20 + 12 * i), word64(&cmd, 0x24 + 12 * i)), (number, value));
        }
        assert!(cmd[0x20 + 12 * COMPUTE_REGISTERS..0x720].iter().all(|&b| b == 0));
        assert_eq!(word64(&cmd, 0x720), c.cmd_va + 0x20);
        assert_eq!(u16::from_le_bytes([cmd[0x728], cmd[0x729]]), COMPUTE_REGISTERS as u16);
        assert!(cmd[0x72a..0x758].iter().all(|&b| b == 0));
        assert_eq!(word64(&cmd, 0x758), c.helper_config.into());
        assert_eq!(word64(&cmd, 0x7c8), CDM_CONFIG_G14X);
        // The rest of the command: the G14G words at their G14X places.
        assert_eq!(word32(&cmd, 0), 3);
        assert_eq!((word64(&cmd, 4), word32(&cmd, 0xc), word64(&cmd, 0x10)),
                   (c.sequence, c.context, c.tracking));
        assert_eq!((word64(&cmd, 0x798), word64(&cmd, 0x7a0)), (c.preempt, c.cdm_end));
        assert_eq!(word32(&cmd, 0x7e8), u32::MAX);
        assert_eq!((word64(&cmd, 0x7fc), word32(&cmd, 0x804), word32(&cmd, 0x808)),
                   (c.sampler_heap, c.sampler_count, c.sampler_count + 1));
        assert_eq!((word64(&cmd, 0x810), word64(&cmd, 0x818)), (c.stamp, c.fw_stamp));
        assert_eq!((word32(&cmd, 0x820), word32(&cmd, 0x824)), (c.stamp_value, c.slot));
        assert_eq!((word32(&cmd, 0x828), word32(&cmd, 0x82c)), (COMPUTE_QUEUE_INDEX, 1));
        assert_eq!((word64(&cmd, 0x844), word64(&cmd, 0x84c)), (c.timestamps, c.timestamps + 8));
        assert_eq!([word64(&cmd, 0x854), word64(&cmd, 0x85c)], c.user_timestamps);
        assert_eq!((word64(&cmd, 0x8ac), word32(&cmd, 0x8b4), word32(&cmd, 0x8b8)),
                   (c.timestamps + 0x20, 1, 0));
        assert!(cmd[COMPUTE_G14X.command_bytes..].iter().all(|&b| b == 0));
        // No JobParameters1 words: nothing between the header and the list.
        assert!(cmd[0x18..0x20].iter().all(|&b| b == 0));
    }

    #[test]
    fn the_g14x_boot_command_fills_what_the_g14s_parser_reads() {
        // The boot job: no helper, samplers or user timestamps.
        let c = sample_commands()[2];
        let (mut cmd, mut stream) = ([0u8; G14X_COMMAND], [0u8; STREAM]);
        assert!(encode_compute(&COMPUTE_G14X, &mut cmd, &mut stream, &c));
        // The G14S command parser: tracking +0x10, latch gate +0x8b4 over the pointer +0x8ac,
        // stream +0x760 with its size +0x768 and StartCompute first; JobParameters2 named at
        // record +0x44.
        assert_eq!(word64(&cmd, 0x10), c.tracking);
        assert_eq!((word32(&cmd, 0x8b4), word64(&cmd, 0x8ac)), (1, c.timestamps + 0x20));
        assert_eq!((word64(&cmd, 0x760), word32(&cmd, 0x768)), (c.stream_va, 0x2c0));
        assert_eq!(word32(&stream, 0), 11);
        assert_eq!(word64(&stream, 0x44), c.cmd_va + 0x76c);
        // The list the StartCompute handler hands the CDM: its VA and a nonzero count.
        assert_eq!(word64(&cmd, 0x720), c.cmd_va + 0x20);
        assert_eq!(cmd[0x728], COMPUTE_REGISTERS as u8);
        // No user pair: the Timestamp operations name none.
        assert_eq!(word64(&stream, 0x174 + 0x24), 0);
        assert!(cmd[0x854..0x864].iter().all(|&b| b == 0));
        // The event slot where StartCompute (+0x170) and the retirement read it, the queue's
        // index where the post-processing indexes the tracking record (+0x828) with it.
        assert_eq!((word32(&cmd, 0x824), word32(&stream, 0x170)), (c.slot, c.slot));
        assert_eq!((word32(&cmd, 0x828), word32(&stream, 0x3c)), (0, 0));
    }

    /// The post-processing callback marks the queue's index in the command's 0xc8-byte
    /// tracking record (bit `index` of +0x70, a pointer at +0x74 + 8 * index): every G14X
    /// command names index 0, whatever its event slot, so no slot reaches past the record.
    #[test]
    fn the_g14x_tracking_index_stays_in_the_record() {
        for c in sample_commands() {
            let (mut cmd, mut stream) = ([0u8; G14X_COMMAND], [0u8; STREAM]);
            assert!(encode_compute(&COMPUTE_G14X, &mut cmd, &mut stream, &c));
            let index = word32(&cmd, COMPUTE_G14X.job_meta + 0x18) as usize;
            assert!(0x74 + 8 * index + 8 <= 0xc8);
            assert_eq!(word32(&cmd, COMPUTE_G14X.job_meta + 0x14), c.slot);
            assert_eq!(word32(&stream, START_EVENT_SLOT_G14X), c.slot);
        }
        // The sample with the high slot keeps it out of the index.
        assert!(sample_commands()[0].slot as usize * 8 + 0x74 > 0xc8);
    }

    /// A G14X event slot outside the firmware's 128-entry table is refused before anything is
    /// written.
    #[test]
    fn g14x_event_slots_stay_in_the_firmware_table() {
        let (mut cmd, mut stream) = ([0u8; G14X_COMMAND], [0u8; STREAM]);
        for slot in [0, 1, 4, EVENT_SLOTS - 1] {
            let c = ComputeCommand { slot, ..sample_commands()[0] };
            cmd.fill(0);
            stream.fill(0);
            assert!(encode_compute(&COMPUTE_G14X, &mut cmd, &mut stream, &c));
            assert_eq!((word32(&cmd, 0x824), word32(&stream, 0x170)), (slot, slot));
        }
        let c = ComputeCommand { slot: EVENT_SLOTS, ..sample_commands()[0] };
        cmd.fill(0);
        stream.fill(0);
        assert!(!encode_compute(&COMPUTE_G14X, &mut cmd, &mut stream, &c));
        assert!(cmd.iter().all(|&b| b == 0) && stream.iter().all(|&b| b == 0));
    }

    /// The G14S firmware hands the GPU the page at directory +0x2d0 (SGX +0x10218); G14G
    /// keeps both pointers in its identifier record.
    #[test]
    fn only_g14x_names_a_parameter_buffer_descriptor_page() {
        assert!(LAYOUT_G14X.pb_descriptor);
        assert!(!LAYOUT_G14G.pb_descriptor);
        assert!(LAYOUT_G14G.ids_bytes > 0x1300);
    }

    /// Only G14X makes the PMP AGX vote and turns the firmware log on: the G14G root keeps
    /// directory +0x250 clear.
    #[test]
    fn only_g14x_votes_agx_and_logs_firmware_records() {
        assert!(LAYOUT_G14X.pmp_agx_vote && LAYOUT_G14X.firmware_log);
        assert!(!LAYOUT_G14G.pmp_agx_vote && !LAYOUT_G14G.firmware_log);
    }

    /// The G14X commands carry register lists the GPU fetches, so they need a GPU-readable
    /// mapping; the G14G commands do not.
    #[test]
    fn only_the_g14x_commands_are_read_by_the_gpu() {
        assert!(LAYOUT_G14X.commands_read_by_gpu());
        assert!(!LAYOUT_G14G.commands_read_by_gpu());
        assert!(LAYOUT_G14X.render.vertex.registers.is_some());
        assert!(LAYOUT_G14X.render.fragment.registers.is_some());
    }

    #[test]
    fn compute_buffers_fit_the_pool_and_the_boot_job() {
        for l in [&COMPUTE_G14G, &COMPUTE_G14X] {
            assert!(l.command_bytes <= l.command_buffer_bytes());
            assert!(l.command_buffer_bytes() <= POOL_COMMAND_STRIDE);
            assert!(l.stream_bytes() <= POOL_STREAM_STRIDE);
            assert!(l.stream_ops()[4] + 4 <= l.stream_bytes());
            assert_eq!(l.stream_bytes() % STREAM_ALIGN, 0);
        }
        // Too small a buffer is refused before anything is written.
        let c = sample_commands()[0];
        let (mut cmd, mut stream) = ([0u8; COMPUTE_G14X.command_bytes - 1], [0u8; STREAM]);
        assert!(!encode_compute(&COMPUTE_G14X, &mut cmd, &mut stream, &c));
        assert!(cmd.iter().all(|&b| b == 0) && stream.iter().all(|&b| b == 0));
        let (mut cmd, mut stream) = ([0u8; G14G_COMMAND], [0u8; COMPUTE_G14G.stream_bytes() - 1]);
        assert!(!encode_compute(&COMPUTE_G14G, &mut cmd, &mut stream, &c));
        assert!(cmd.iter().all(|&b| b == 0));
    }

    #[test]
    fn g14g_render_layout_is_the_identity() {
        let r = &LAYOUT_G14G.render;
        let (v, f) = (&r.vertex, &r.fragment);
        assert_eq!((v.bytes, f.bytes), (0x648, 0x9b0));
        for offset in [0, 0x18, 0x38, 0x3bc, 0x3ec, 0x45c, 0x46c, 0x5a0, 0x5e4, 0x647] {
            assert_eq!(v.at(offset), Some(offset));
        }
        for offset in [0, 0x14, 0x80, 0x3c8, 0x40c, 0x4b8, 0x888, 0x904, 0x948, 0x9af] {
            assert_eq!(f.at(offset), Some(offset));
        }
        assert_eq!((v.registers, f.registers), (None, None));
        for offset in [0x4, 0xc, 0x14, 0x5c, 0x194] {
            assert_eq!(v.start_at(offset), Some(offset));
        }
        for offset in [0x4, 0xc, 0x14, 0x2c, 0x7c, 0x1b0] {
            assert_eq!(f.start_at(offset), Some(offset));
        }
        // The microsequences the G14G encoders have always written.
        assert_eq!(v.stream(), [0x19c, 0x1e8, 0x1ec, 0x238]);
        assert_eq!(f.stream(), [0x1b4, 0x200, 0x204, 0x250]);
        assert_eq!((v.wait_for_idle, f.wait_for_idle), (0x100, 0x1_0000));
        assert_eq!((v.statistics, f.statistics), (4, 8));
        assert_eq!(r.scene_bytes, 0x48);
        for offset in [0x18, 0x30, 0x3c] {
            assert_eq!(r.scene_at(offset), Some(offset));
        }
        // The G14G FinalizeVertex reads the TA page count from a register: no control word.
        assert!(r.scene_control_words.is_empty());
        for offset in [0x8, 0xc, 0x18, 0x3c, 0x78, 0x8f] {
            assert_eq!(r.info_at(offset), Some(offset));
        }
    }

    #[test]
    fn g14x_ta_command_maps_the_g14g_words() {
        let v = &LAYOUT_G14X.render.vertex;
        assert_eq!(v.bytes, 0x960);
        // The header words before job parameters 1 stay.
        for offset in [0, 0x4, 0xc, 0x10, 0x18, 0x1c, 0x20, 0x28, 0x30] {
            assert_eq!(v.at(offset), Some(offset));
        }
        // Job parameters 1 and the tiling parameters (with the G14G slot word +0x3ec) are
        // registers.
        for offset in [0x38, 0x40, 0x130, 0x3bc, 0x3ec, 0x458] {
            assert_eq!(v.at(offset), None);
        }
        for (g14g, g14x) in [
            (0x45c, 0x760), // TPC
            (0x464, 0x768), // TPC size
            (0x46c, 0x770), // microsequence
            (0x474, 0x778), // microsequence size
            (0x478, 0x77c), // fragment stamp slot
            (0x47c, 0x780), // fragment stamp value
            (0x480, 0x784), // StartVertex +0x64, FinalizeVertex +0x34
            (0x4a4, 0x7a8), // job parameters 2 preemption buffer 1
            (0x538, 0x83c), // Timestamp internal pointer 1
            (0x558, 0x85c), // sampler heap
            (0x560, 0x864), // sampler count
            (0x568, 0x86c), // StartVertex +0x3c, FinalizeVertex +0x24
            (0x570, 0x874), // synchronous growth
            (0x578, 0x87c), // vertex shader scratch
            (0x584, 0x888), // JobMeta stamp
            (0x58c, 0x890), // JobMeta firmware stamp
            (0x594, 0x898), // stamp value
            (0x598, 0x89c), // stamp slot
            (0x5a0, 0x8a4), // flush stamps
            (0x5a4, 0x8a8), // uuid
            (0x5b4, 0x8b8), // StartVertex +0x6c
            (0x5cc, 0x8d0), // command time
            (0x5d4, 0x8d8), // timestamp pointers
            (0x5e4, 0x8e8), // user timestamp pair
            (0x604, 0x908), // read by the G14S pre-processing
            (0x60c, 0x910), // FinalizeVertex +0x8d
            (0x61c, 0x920), // Timestamp internal pointer 0
        ] {
            assert_eq!(v.at(g14g), Some(g14x));
        }
        // The register list fills the job-parameter hole, 32-byte aligned after the header.
        let list = v.registers.unwrap();
        assert_eq!(list, 0x40);
        assert_eq!(list % 32, 0);
        assert_eq!(Some(list + REGISTER_LIST_BYTES), v.at(0x45c));
        assert_eq!(list + REGISTER_LIST_SELF, 0x740);
        assert_eq!(list + REGISTER_LIST_COUNT, 0x748);
        // The command is the G14G tail moved on, rounded to 32 bytes, and leaves the buffer
        // operation (g14_v27_2_render::INITBUF_AT, 0xf00) alone.
        let end = v.at(0x647).unwrap() + 1;
        assert_eq!((end + 31) & !31, v.bytes);
        assert!(v.bytes <= 0xf00);
    }

    #[test]
    fn g14x_3d_command_maps_the_g14g_words() {
        let f = &LAYOUT_G14X.render.fragment;
        assert_eq!(f.bytes, 0xca0);
        for offset in [0, 0x14, 0x1c, 0x20, 0x28, 0x30, 0x38, 0x40, 0x48, 0x50, 0x54, 0x68, 0x78] {
            assert_eq!(f.at(offset), Some(offset));
        }
        // Job parameters 1 and 2 (with the G14G slot word +0x40c) are registers.
        for offset in [0x80, 0x1a0, 0x3c8, 0x40c, 0x4b4] {
            assert_eq!(f.at(offset), None);
        }
        for (g14g, g14x) in [
            (0x4b8, 0x7a0), // job parameters 3
            (0x4c8, 0x7b0), // job parameters 3 scissor base
            (0x4d8, 0x7c0), // job parameters 3 occlusion query base
            (0x770, 0xa58), // StartFragment +0x7c, FinalizeFragment +0x64
            (0x888, 0xb70), // busy flag, StartFragment +0x2c
            (0x89c, 0xb84), // Timestamp internal pointer 1
            (0x8bc, 0xba4), // sampler heap
            (0x8c4, 0xbac), // sampler count
            (0x8cc, 0xbb4), // process empty tiles
            (0x8d8, 0xbc0), // StartFragment +0x3c
            (0x8dc, 0xbc4), // StartFragment +0x44
            (0x8e8, 0xbd0), // JobMeta stamp
            (0x8f0, 0xbd8), // JobMeta firmware stamp
            (0x8f8, 0xbe0), // stamp value
            (0x904, 0xbec), // flush stamps
            (0x908, 0xbf0), // uuid (G14S pre-processing)
            (0x918, 0xc00), // StartFragment +0x84
            (0x930, 0xc18), // command time
            (0x938, 0xc20), // timestamp pointers
            (0x948, 0xc30), // user timestamp pair
            (0x968, 0xc50), // read by the G14S pre-processing
            (0x970, 0xc58), // FinalizeFragment +0xad
            (0x980, 0xc68), // Timestamp internal pointer 0
        ] {
            assert_eq!(f.at(g14g), Some(g14x));
        }
        let list = f.registers.unwrap();
        assert_eq!(list, 0x80);
        assert_eq!(Some(list + REGISTER_LIST_BYTES), f.at(0x4b8));
        assert_eq!(list + REGISTER_LIST_SELF, 0x780);
        assert_eq!(list + REGISTER_LIST_COUNT, 0x788);
        let end = f.at(0x9af).unwrap() + 1;
        assert_eq!((end + 31) & !31, f.bytes);
        assert!(f.bytes <= 0xf00);
    }

    #[test]
    fn g14x_start_records_name_the_register_list() {
        let (v, f) = (&LAYOUT_G14X.render.vertex, &LAYOUT_G14X.render.fragment);
        // StartVertex: 4 + 0x1a0 bytes, G14G words from +0x14 on 8 bytes later.
        assert_eq!(v.start_bytes, 4 + 0x1a0);
        for (g14g, g14x) in [
            (0x4, 0x4), (0xc, 0xc), (0x14, 0x1c), (0x1c, 0x24), (0x24, 0x2c), (0x2c, 0x34),
            (0x34, 0x3c), (0x3c, 0x44), (0x48, 0x50), (0x5c, 0x64), (0x64, 0x6c), (0x80, 0x88),
            (0x180, 0x188), (0x188, 0x190), (0x190, 0x198), (0x194, 0x19c),
        ] {
            assert_eq!(v.start_at(g14g), Some(g14x));
        }
        assert_eq!(v.start_at(0x198).map(|at| at + 4), Some(v.start_bytes));
        // StartFragment: 4 + 0x1b8 bytes.
        assert_eq!(f.start_bytes, 4 + 0x1b8);
        for (g14g, g14x) in [
            (0x14, 0x1c), (0x1c, 0x24), (0x24, 0x2c), (0x2c, 0x34), (0x34, 0x3c), (0x3c, 0x44),
            (0x44, 0x4c), (0x4c, 0x54), (0x54, 0x5c), (0x58, 0x60), (0x60, 0x68), (0x74, 0x7c),
            (0x7c, 0x84), (0x98, 0xa0), (0xa0, 0xa8), (0x1a0, 0x1a8), (0x1a8, 0x1b0),
            (0x1b0, 0x1b8),
        ] {
            assert_eq!(f.start_at(g14g), Some(g14x));
        }
        assert_eq!(f.start_at(0x1b0).map(|at| at + 4), Some(f.start_bytes));
        assert!(START_REGISTERS + 8 <= v.start_at(0x14).unwrap());
        assert_eq!((v.wait_for_idle, f.wait_for_idle), (1, 1));
        assert_eq!((v.statistics, f.statistics), (4, 8));
        assert_eq!(v.stream(), [0x1a4, 0x1f0, 0x1f4, 0x240]);
        assert_eq!(f.stream(), [0x1bc, 0x208, 0x20c, 0x258]);
    }

    #[test]
    fn every_microsequence_fits_its_stream_slot() {
        for layout in [&LAYOUT_G14G, &LAYOUT_G14X] {
            let (v, f) = (&layout.render.vertex, &layout.render.fragment);
            assert!(v.stream()[3] + FINALIZE_VERTEX_RECORD + 4 <= VERTEX_STREAM_BYTES);
            assert!(f.stream()[3] + FINALIZE_FRAGMENT_RECORD + 4 <= FRAGMENT_STREAM_BYTES);
        }
        // The command pool's stream stride (gpu::v27_2 STREAM_STRIDE).
        assert!(VERTEX_STREAM_BYTES <= 0x400 && FRAGMENT_STREAM_BYTES <= 0x400);
        assert_eq!(LAYOUT_G14X.render.vertex.stream()[3] + FINALIZE_VERTEX_RECORD + 4, 0x2e0);
        assert_eq!(LAYOUT_G14X.render.fragment.stream()[3] + FINALIZE_FRAGMENT_RECORD + 4, 0x318);
    }

    #[test]
    fn g14x_scene_and_info_follow_the_firmware() {
        let r = &LAYOUT_G14X.render;
        // Scene: user buffer and statistics 0x10 later; StartFragment's +0x3c word at +0x4c;
        // the G14S firmware cache-maintains 0x50 bytes (G14G 0x40).
        assert_eq!(r.scene_at(0x18), Some(0x28));
        assert_eq!(r.scene_at(0x30), Some(0x40));
        assert_eq!(r.scene_at(0x3c), Some(0x4c));
        assert_eq!(r.scene_at(0x28), Some(0x38));
        assert!(r.scene_bytes >= 0x50 && LAYOUT_G14G.render.scene_bytes >= 0x40);
        assert!(r.scene.iter().all(|run| run.end + run.delta <= r.scene_bytes));
        // Info: the slot stays at +0x8; the G14S-only parameter-manager index is +0xc, so
        // everything G14G keeps from +0xc on is 4 bytes later.
        for (g14g, g14x) in [
            (0x8, 0x8), (0xc, 0x10), (0x14, 0x18), (0x18, 0x1c), (0x20, 0x24), (0x28, 0x2c),
            (0x30, 0x34), (0x3c, 0x40), (0x44, 0x48), (0x4c, 0x50), (0x50, 0x54), (0x5c, 0x60),
            (0x74, 0x78), (0x78, 0x7c),
        ] {
            assert_eq!(r.info_at(g14g), Some(g14x));
        }
        assert!((0..RENDER_INFO_BYTES).all(|g14g| !matches!(r.info_at(g14g), Some(0xc..=0xf))));
        assert!(r.info.iter().all(|run| run.end + run.delta <= RENDER_INFO_BYTES));
    }

    #[test]
    fn g14x_parameter_manager_registers_carry_the_scene_addresses() {
        // The values the commented-out tail of the 13.5 driver's G14X TA list records
        // (queue/render.rs): 0x1ca30/0x16c39 = 0x1502960e60 and 0x1c910 = 0xa0000b011d, a
        // firmware-window address cut to 40 bits with bit 0 set.
        assert_eq!(user_buffer_register(0x15_0296_0e60), 0x15_0296_0e60);
        assert_eq!(control_word_register(0xffff_ffa0_000b_011c), 0xa0_000b_011d);
        // 16-byte aligned, 40 bits.
        assert_eq!(user_buffer_register(0xffff_ff7f_ffff_fffc), 0x7f_ffff_fff0);
        assert_eq!(control_word_register(0x1_0000_0000_0003), 0x3);
    }

    #[test]
    fn g14x_scene_names_the_ta_control_word_in_its_front() {
        let r = &LAYOUT_G14X.render;
        // FinalizeVertex loads the pointer at +0x8 and writes the word's value to +0x10; the
        // 13.5 G14X scene names the same word at +0x0.
        assert_eq!(r.scene_control_words, &[0x0, 0x8]);
        for &at in r.scene_control_words {
            assert_eq!(at % 8, 0);
            assert!(at + 8 <= 0x10);
            // No G14G word the encoders write lands on a control-word pointer.
            for g14g in [0x18, 0x30, 0x3c] {
                let mapped = r.scene_at(g14g).unwrap();
                assert!(mapped >= at + 8 || mapped + 8 <= at);
            }
        }
        // FinalizeVertex's copy at +0x10 is the G14G +0x0 word (the pass page count).
        assert_eq!(r.scene_at(0x0), Some(0x10));
        assert!(CONTROL_WORD_BYTES >= 4 && CONTROL_WORD_BYTES % 4 == 0);
    }

    #[test]
    fn snapshot_entries_name_their_kick_slot() {
        // A busy TA kick slot on stamp slot 1 that the stop was not attributed to.
        let entry = snapshot_detail(0x19);
        assert_eq!(entry, SnapshotDetail { attributed: false, same_owner: false, tiler: true,
                                           stamp_slot: 1 });
        assert!(stopped_tiler(0x19));
        // An attributed 3D entry on stamp slot 0x7f with the same owner.
        let entry = snapshot_detail(0x7f7);
        assert_eq!(entry, SnapshotDetail { attributed: true, same_owner: true, tiler: false,
                                           stamp_slot: 0x7f });
        assert!(!stopped_tiler(0x7f7));
    }

    #[test]
    fn g14x_render_register_lists_are_well_formed() {
        for list in [&G14X_VERTEX_REGISTERS[..], &G14X_FRAGMENT_REGISTERS[..]] {
            // Room for the firmware's own entries behind the list.
            assert!(list.len() < REGISTER_LIST_ENTRIES);
            for (index, number) in list.iter().enumerate() {
                assert!(number & !0x1ffff == 0 && number & 6 == 0);
                assert!(!list[..index].contains(number));
            }
            // The firmware appends these itself (G14S StartVertex/StartFragment).
            for appended in [0x10209, 0x1c9f0, 0x1c8e0, 0x1c8e8, 0x10201, 0x10428] {
                assert!(!list.contains(&appended));
            }
        }
        // Each list starts with these entries.
        assert_eq!(G14X_VERTEX_REGISTERS[..2], [0x10141, 0x1c039]);
        assert_eq!(G14X_FRAGMENT_REGISTERS[..2], [0x1739, 0x10009]);
        // The parameter-buffer slot and the scene's parameter-manager addresses follow the
        // helper configuration, and the uuid words end both lists.
        assert_eq!(G14X_VERTEX_REGISTERS[42..47], [0x11f71, 0x1c830, 0x1ca30, 0x16c39, 0x1c910]);
        assert_eq!(G14X_VERTEX_REGISTERS[47], 0x1c0b1);
        assert_eq!(G14X_VERTEX_REGISTERS[61..], [0x1ca10, 0x14a1]);
        assert_eq!(G14X_FRAGMENT_REGISTERS[66..], [0x160b8, 0x1c838, 0x1ca28, 0x160e0, 0x1499]);
    }

    #[test]
    fn register_lists_are_entries_then_address_and_count() {
        let mut list = [0u8; REGISTER_LIST_BYTES];
        assert!(encode_registers(&mut list, 0xffff_ffa0_0001_0040, &[0x10141, 0x1c9c8],
                                 &[0x200, 0x15_0000_4000]));
        let read64 = |at: usize| u64::from_le_bytes(list[at..at + 8].try_into().unwrap());
        let read32 = |at: usize| u32::from_le_bytes(list[at..at + 4].try_into().unwrap());
        assert_eq!((read32(0), read64(4)), (0x10141, 0x200));
        assert_eq!((read32(12), read64(16)), (0x1c9c8, 0x15_0000_4000));
        assert_eq!(read64(REGISTER_LIST_SELF), 0xffff_ffa0_0001_0040);
        assert_eq!(read32(REGISTER_LIST_COUNT), 2);
        assert!(list[24..REGISTER_LIST_SELF].iter().all(|&b| b == 0));
        // A list that does not fit, or mismatched values, write nothing.
        let mut untouched = [0u8; REGISTER_LIST_BYTES];
        let many = [0x1739u32; REGISTER_LIST_ENTRIES + 1];
        assert!(!encode_registers(&mut untouched, 1, &many, &[0; REGISTER_LIST_ENTRIES + 1]));
        assert!(!encode_registers(&mut untouched, 1, &[0x1739], &[]));
        assert!(untouched.iter().all(|&b| b == 0));
    }

    #[test]
    fn perf_words_map_onto_the_firmware_offsets() {
        for layout in [&LAYOUT_G14G, &LAYOUT_G14X] {
            for word in PERF_WORDS {
                let at = layout.controller_at(word.offset);
                assert!(at.is_some_and(|at| at % 4 == 0 && at + 4 <= layout.controller_bytes));
            }
            assert_eq!(PERF_WORDS.iter().filter(|w| w.name == "state").count(), 1);
        }
        // G14G: the controller is the identity; G14X: the G14S firmware's own offsets (the
        // governor's busy percentage at ctrl+0x9000+0xae0, the PTD cap at +0x30b8); the
        // decision block before +0x2280 does not move.
        let at = |name: &str| LAYOUT_G14X.controller_at(PERF_WORDS[perf_index(name)].offset);
        assert_eq!(at("busy_pct"), Some(0x9ae0));
        assert_eq!(at("ptd_cap"), Some(0x30b8));
        for (name, offset) in [("mode", 0x0c), ("state", 0x38), ("target", 0x50),
                               ("cs_state", 0x78), ("power_mw", 0x218), ("power_cap", 0xa48),
                               ("ppm_cap", 0xb00), ("governor_pi", 0xbc8), ("governor", 0xbd0)] {
            assert_eq!(at(name), Some(offset));
            assert_eq!(LAYOUT_G14G.controller_at(offset), Some(offset));
        }
        assert_eq!(LAYOUT_G14G.controller_at(0x6ac0), Some(0x6ac0));
        assert_eq!(perf_index("mode"), 0);
        assert_eq!(perf_index("busy_pct"), PERF_WORDS.len() - 1);
    }

    #[test]
    fn perf_reasons_name_the_arbiter_codes() {
        for code in [0, 1, 2, 3, 4, 6, 7, 8, 9, 11, 12, 13, 14] {
            assert_ne!(perf_reason(code), "?");
        }
        for code in [5, 10, 15, u32::MAX] {
            assert_eq!(perf_reason(code), "?");
        }
    }

    #[test]
    fn power_record_words_are_inside_the_record() {
        for at in [POWER_SEQUENCE, POWER_LIMIT_LOSS, POWER_AVERAGE_MW] {
            assert_eq!(at % 4, 0);
            assert!(at + 4 <= POWER_RECORD_BYTES);
        }
    }

    #[test]
    fn g13_kick_masks_decode_id_registers() {
        // Real J316s (T6000) hardware ID registers +0x18 / +0x1c -> 2 TA, 3 3D, 3 CL.
        assert_eq!(g13_kick_masks(0x0132_0200, 0x0020_2311), [0x3, 0x7, 0x7]);
        // Dual-die doubling (4 TA, 6 3D, 6 CL).
        assert_eq!(g13_kick_masks(0x0264_0200, 0x0020_2311), [0xf, 0x3f, 0x3f]);
        assert_eq!(g13_kick_masks(0, 0), [0, 0, 0]);
    }

    #[test]
    fn sensor_masks_accept_t6002_and_t6022_and_reject_invalid() {
        // T6002 (M1 Ultra, G13D): 64-bit die0 mask fits LAYOUT_G14G's 64 sensor entries.
        assert!(sensor_masks_valid(
            [0x8080_8080_8080_8080, 0],
            [0x9090_9090_9090_9090, 0],
            LAYOUT_G14G.sensor_entries,
            LAYOUT_G14G.die1_words.is_some(),
        ));
        // T6022 (M2 Ultra, G14D): 128-bit die0+die1 masks fit LAYOUT_G14X's 128 sensor entries.
        assert!(sensor_masks_valid(
            [0x0400_0500_0c00_0d00, 0x0d00_0c00_0500_0400],
            [0x1400_1500_1d00_1d00, 0x1d00_1c00_1500_1400],
            LAYOUT_G14X.sensor_entries,
            LAYOUT_G14X.die1_words.is_some(),
        ));
        // Die-1 bits are rejected when the layout has no die-1 fields.
        assert!(!sensor_masks_valid([0x8080, 0x8080], [0x9090, 0x9090], 64, false));
        // Any selected sensor outside the chip's inventory is rejected.
        assert!(!sensor_masks_valid([0x8081, 0], [0x9090, 0], 64, false));
        assert!(!sensor_masks_valid([0x0400, 0x0d01], [0x1400, 0x1d00], 128, true));
        // Sensor bit past the layout's coefficient capacity is rejected.
        assert!(!sensor_masks_valid([1 << 32, 0], [1 << 32, 0], 32, false));
    }

    #[test]
    fn dual_die_sensor_coefficients_cover_all_eight_clusters() {
        // T6002: 8 clusters, 8 sensors/cluster, sensor index 7 in each cluster.
        let t6002_a: [&[u32]; 8] = [
            &[9838], &[9819], &[9826], &[9799], &[9799], &[9826], &[9819], &[9838],
        ];
        let mut count = 0;
        for sid in 0..64 {
            if (0x8080_8080_8080_8080u64 & (1u64 << sid)) != 0 {
                assert_eq!(sensor_coefficient(&t6002_a, sid, 8), Some(t6002_a[sid / 8][0]));
                count += 1;
            }
        }
        assert_eq!(count, 8);

        // T6022: 8 clusters (4 per die), 16 sensors/cluster, die 1 starts at sid 64.
        let t6022_a: [&[u32]; 8] = [
            &[0, 82, 0, 69, 69],
            &[0, 0, 0, 69, 69],
            &[0, 82, 0, 69, 0],
            &[0, 0, 0, 69, 0],
            &[0, 0, 0, 69, 0],
            &[0, 82, 0, 69, 0],
            &[0, 0, 0, 69, 69],
            &[0, 82, 0, 69, 69],
        ];
        let masks = [0x0400_0500_0c00_0d00u64, 0x0d00_0c00_0500_0400u64];
        let mut hits = 0;
        for sid in 0..128 {
            if (masks[sid / 64] & (1u64 << (sid % 64))) != 0 {
                let v = sensor_coefficient(&t6022_a, sid, 16);
                assert!(matches!(v, Some(69 | 82)));
                hits += 1;
            }
        }
        assert_eq!(hits, 16);
    }

    #[test]
    fn register_window_layout_handles_single_and_dual_die_ranges() {
        const PAGE_MASK: usize = 0x3fff;
        // Single-range subpage offset (e.g. NIA idle at 0x2643c4000, 0x1000).
        let single = register_window_layout(0x2_643c_4000, 0x1000, 0, PAGE_MASK).unwrap();
        assert_eq!(single.subpage, 0);
        assert_eq!(single.range_span, 0x4000);
        assert_eq!(single.total_span, 0x4000);
        assert_eq!(single.total_size, 0x1000);
        assert_eq!(single.range_size, 0x1000);
        assert_eq!(single.second_physical, None);

        // Dual-die page-aligned (e.g. T6002/T6022 temp sensor or T6022 AFR clock gen).
        let dual = register_window_layout(0x2_8e47_8000, 0x4000, 0x20_0000_0000, PAGE_MASK).unwrap();
        assert_eq!(dual.subpage, 0);
        assert_eq!(dual.range_span, 0x4000);
        assert_eq!(dual.total_span, 0x8000);
        assert_eq!(dual.total_size, 0x8000);
        assert_eq!(dual.range_size, 0x4000);
        assert_eq!(dual.second_physical, Some(0x22_8e47_8000));

        // Dual-die requires page-aligned physical, size, and stride, and rejects overflow/zero.
        assert_eq!(register_window_layout(0x2_8e47_9000, 0x4000, 0x20_0000_0000, PAGE_MASK), None);
        assert_eq!(register_window_layout(0x2_8e47_8000, 0x1000, 0x20_0000_0000, PAGE_MASK), None);
        assert_eq!(register_window_layout(0x2_8e47_8000, 0x4000, 0x1000, PAGE_MASK), None);
        assert_eq!(register_window_layout(u64::MAX - 0x3fff, 0x4000, 0x20_0000_0000, PAGE_MASK), None);
        assert_eq!(register_window_layout(0x2_8e47_8000, 0, 0, PAGE_MASK), None);
    }
}
