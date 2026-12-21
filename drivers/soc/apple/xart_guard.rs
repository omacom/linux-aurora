// SPDX-License-Identifier: GPL-2.0-only OR MIT
// Copyright 2026 Ryan Murray

//! Keeps the enclave's xART writes to the records this Linux install created.
//!
//! The gigalocker is shared by every OS installed on the Mac. Each OS keeps
//! its anti-replay state in session records keyed by a random session id.
//! Nothing in a record says which OS wrote it, so the driver cannot tell
//! another OS's record from its own by looking at it.
//!
//! With `xart_guard` set, the driver keeps a list of the session records the
//! enclave created while Linux was running, in a host file. It then refuses
//! to rewrite or delete any session record that was in the gigalocker when the
//! driver opened it and is not on that list. With `xart_guard=2` it also
//! refuses writes to the two shared root records. A refused write fails the
//! enclave's request, the same way a read-only gigalocker does: Touch ID may
//! then be unavailable, but no other OS's record changes.
//!
//! The parameter's default, -1, takes the platform profile's level: 1 on the
//! M2 and M3 Macs, whose enclave Linux shares with a macOS install, and 0 on
//! the M1 Macs, where setting up Touch ID has to rewrite a record from before
//! Linux, and on the MacBook Neo, which already holds Linux records from
//! before the list existed and would otherwise lose write access to them.
//!
//! The effective level, whether the list could be loaded and every refused
//! write are reported in the driver's `diag` attributes, with what they make
//! of a fingerprint match ([`Matching`]), so that a readiness check can tell
//! a guard that blocks matching from one that has refused nothing yet.
//!
//! The list entry is made durable before the enclave's write reaches the
//! gigalocker, and the list's own directory entry is flushed before anything
//! is adopted; the key is listed in memory only once its entry is written and
//! flushed. A crash between the two durable points leaves an entry for a
//! record that was never written, which is harmless, and a failed adoption is
//! retried in the same slot rather than skipped. It can never leave a Linux
//! record that the next boot treats as another OS's.
//!
//! A boot policy change (a new Stage 1, a different boot object) makes the
//! enclave rewrite one existing session record the first time Linux's
//! identity keybag is used under the new policy: its first unlock, or
//! Touch ID's `DESIGNATE_KEYBAG` when that comes first. Linux did not create
//! that record. On a boot under an unchanged policy neither rewrites an
//! existing session record, so a rewrite inside them is the sign of a policy
//! change. The guard lets exactly one kind-4 rewrite through in that window
//! ([`policy_window`]): the first unlock or designate of an identity keybag
//! that already existed, at most once per boot, never a delete, and only
//! once the record's previous value is saved in a host file
//! ([`PREVIOUS_PATH`]). The record is not added to Linux's list.
//!
//! For a policy change the window did not cover, `aurora-sep-policy-change`
//! backs up the gigalocker and leaves a one-time allowance in a host file
//! ([`ALLOW_PATH`]): one record, named or the first of its kind, that the
//! enclave may rewrite during the next boot only, on the same terms. The
//! driver empties the file before it uses the allowance.
//!
//! Creating Linux's identity keybag also rewrites one existing kind-4
//! record, so the create runs in the same window ([`keybag_create_window`]).
//!
//! Root's boot-policy requests through `/dev/sep-pnon` (an owner proof, a
//! nonce transaction, creating or re-signing a volume group's policy) make
//! the enclave rewrite its existing kind-4 records too, once per request.
//! Each runs in its own window ([`BootPolicyWindow`]): kind-4 rewrites
//! only, never a delete, each after its previous value is saved, at most
//! [`MAX_BOOT_POLICY_REWRITES`] per boot, and only while that request is in
//! flight. The window has a deadline, so it closes even if its owner never
//! does. It does not use up the boot's one window above. The window is not
//! tied to the request that opened it: a kind-4 rewrite from anything else
//! the enclave does meanwhile passes too. The keystore's exchange lock is
//! held across each window, so no keystore request (an unlock, a Touch ID
//! designate) can run in it; one the keystore abandoned earlier and that is
//! still writing could.
//! An unfinished create is sent again only if Linux's list shows it left no
//! record behind ([`may_retry_create`]).

use crate::shim::StoreFile;
use crate::xart_store::{crc32_ieee, Key};
use kernel::prelude::*;
use kernel::sync::atomic::{Atomic, Relaxed};

/// Host file listing the session records Linux created.
pub(crate) const OWNED_PATH: &CStr = c"/var/lib/aurora-sep-xart-owned.bin";
/// Host file holding the one-time allowance for a boot policy change.
pub(crate) const ALLOW_PATH: &CStr = c"/var/lib/aurora-sep-xart-allow-once.bin";
/// Host file keeping the previous value of every existing record a window
/// or allowance let the enclave rewrite.
pub(crate) const PREVIOUS_PATH: &CStr = c"/var/lib/aurora-sep-xart-policy-previous.bin";
const PREVIOUS_MAGIC: &[u8; 4] = b"AXGP";
/// The kind of session record a window or allowance may rewrite.
const POLICY_KIND: u8 = 4;

/// Why the guard let the enclave rewrite an existing record Linux did not
/// create.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Rewrite {
    /// The first unlock of an existing keybag, or a one-time allowance.
    PolicyChange = 1,
    /// The creation of Linux's identity keybag.
    KeybagCreate = 2,
    /// A boot-policy request from root through `/dev/sep-pnon`.
    BootPolicy = 3,
    /// First-time identity keybag setup (COPY_KEYBAG and initial activation).
    KeybagSetup = 4,
}

impl Rewrite {
    fn from_raw(raw: u32) -> Option<Rewrite> {
        match raw {
            1 => Some(Rewrite::PolicyChange),
            2 => Some(Rewrite::KeybagCreate),
            3 => Some(Rewrite::BootPolicy),
            4 => Some(Rewrite::KeybagSetup),
            _ => None,
        }
    }

    /// The reason as the kernel log gives it.
    pub(crate) fn describe(self) -> &'static str {
        match self {
            Rewrite::PolicyChange => "for a boot policy change",
            Rewrite::KeybagCreate => "while Linux's identity keybag was created",
            Rewrite::BootPolicy => "for a boot-policy request from root",
            Rewrite::KeybagSetup => "during first-time Touch ID identity keybag setup",
        }
    }
}

/// Whether this boot's one window has started, and the [`Rewrite`] it is
/// open for now (0 when closed).
static WINDOW_STARTED: Atomic<bool> = Atomic::new(false);
static WINDOW_OPEN: Atomic<u32> = Atomic::new(0);
/// Whether a newly provisioned identity keybag from this boot is awaiting its
/// first Touch ID activation to finish.
static SETUP_AWAITING_ACTIVATION: Atomic<bool> = Atomic::new(false);

/// The most pre-Linux kind-4 rewrites first-time identity keybag setup
/// (`CREATE_KEYBAG`, `COPY_KEYBAG`, and the first Touch ID activation) lets
/// through in one boot.
pub(crate) const MAX_KEYBAG_SETUP_REWRITES: u32 = 3;

/// The window open now.
fn open_window() -> Option<Rewrite> {
    Rewrite::from_raw(WINDOW_OPEN.load(Relaxed))
}

/// Runs `f` with the window open for `why`, unless this boot had one already.
fn with_window<T>(why: Rewrite, f: impl FnOnce() -> T) -> T {
    if WINDOW_STARTED.xchg(true, Relaxed) {
        return f();
    }
    WINDOW_OPEN.store(why as u32, Relaxed);
    let result = f();
    WINDOW_OPEN.store(0, Relaxed);
    result
}

/// Runs `unlock`, the unlock or Touch ID designate of an identity keybag
/// that already existed, with the boot policy window open if it is this
/// boot's first. Later ones run with it closed.
pub(crate) fn policy_window<T>(unlock: impl FnOnce() -> T) -> T {
    with_window(Rewrite::PolicyChange, unlock)
}

/// Runs `create`, the identity keybag's CREATE_KEYBAG exchange, with the
/// window open: the enclave rewrites one existing kind-4 record to create it.
pub(crate) fn keybag_create_window<T>(create: impl FnOnce() -> T) -> T {
    with_window(Rewrite::KeybagCreate, create)
}

/// Guarded window covering first-time identity keybag provisioning
/// (`CREATE_KEYBAG` followed by `COPY_KEYBAG` and unload). Closes on drop,
/// and arms [`FirstActivationWindow`] only if provisioning succeeded.
pub(crate) struct KeybagSetupWindow(());

impl KeybagSetupWindow {
    /// Opens this boot's setup window starting in the `CREATE_KEYBAG` phase,
    /// unless this boot already used its window.
    pub(crate) fn open() -> Option<KeybagSetupWindow> {
        if WINDOW_STARTED.xchg(true, Relaxed) {
            return None;
        }
        WINDOW_OPEN.store(Rewrite::KeybagCreate as u32, Relaxed);
        Some(KeybagSetupWindow(()))
    }

    /// Advances the setup window past `CREATE_KEYBAG` to `COPY_KEYBAG` and
    /// unload, where only pre-Linux kind-4 lockers read since probe may be
    /// rewritten.
    pub(crate) fn enter_copy_phase(&mut self) {
        WINDOW_OPEN.store(Rewrite::KeybagSetup as u32, Relaxed);
    }

    /// Arms the one-shot first-activation continuation after the new identity
    /// keybag has been persisted.
    pub(crate) fn arm_first_activation(&mut self) {
        SETUP_AWAITING_ACTIVATION.store(true, Relaxed);
    }
}

impl Drop for KeybagSetupWindow {
    fn drop(&mut self) {
        WINDOW_OPEN.store(0, Relaxed);
    }
}

/// Continuation of [`KeybagSetupWindow`] for the first Touch ID activation
/// after a newly provisioned identity keybag is persisted in this boot.
/// On normal boots this is a no-op.
pub(crate) struct FirstActivationWindow {
    active: bool,
}

impl FirstActivationWindow {
    /// Enters the first-activation setup window if provisioning armed it.
    pub(crate) fn enter() -> FirstActivationWindow {
        let active = SETUP_AWAITING_ACTIVATION.xchg(false, Relaxed);
        if active {
            WINDOW_OPEN.store(Rewrite::KeybagSetup as u32, Relaxed);
        }
        FirstActivationWindow { active }
    }
}

impl Drop for FirstActivationWindow {
    fn drop(&mut self) {
        if self.active {
            WINDOW_OPEN.store(0, Relaxed);
        }
    }
}

/// Until when (boot time, ns) a boot-policy request's window is open; 0
/// when closed.
static BOOT_POLICY_UNTIL: Atomic<u64> = Atomic::new(0);

/// The most rewrites boot-policy windows let through in one boot: each saves
/// a previous value in [`PREVIOUS_PATH`]. Creating one stub's policy takes
/// about two per existing volume group plus a few.
pub(crate) const MAX_BOOT_POLICY_REWRITES: u32 = 64;

fn boot_policy_open() -> bool {
    crate::shim::boottime_ns() < BOOT_POLICY_UNTIL.load(Relaxed)
}

/// The window of one boot-policy request from root: while it is open, every
/// kind-4 rewrite is let through after its previous value is saved. It
/// closes when dropped, or at its deadline, whichever comes first.
pub(crate) struct BootPolicyWindow(());

impl BootPolicyWindow {
    /// Opens the window for at most `ms`. The caller opens one at a time.
    pub(crate) fn open(ms: u32) -> BootPolicyWindow {
        let until = crate::shim::boottime_ns().saturating_add(u64::from(ms) * 1_000_000);
        BOOT_POLICY_UNTIL.store(until, Relaxed);
        BootPolicyWindow(())
    }

}

impl Drop for BootPolicyWindow {
    fn drop(&mut self) {
        BOOT_POLICY_UNTIL.store(0, Relaxed);
    }
}

/// Linux's list as an unfinished create's intent recorded it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Unfinished {
    /// Written by a driver that did not record it.
    Unmarked,
    /// No guard ran with a list.
    Unguarded,
    /// The list had this many entries.
    Guarded(u64),
}

/// Whether an unfinished create may be sent again, given the entries in
/// Linux's list at load (`None` without a list). Every new session record is
/// listed before it is written, so an unchanged list means the create left
/// nothing; an unmarked intent needs an empty list.
pub(crate) fn may_retry_create(unfinished: Unfinished, listed: Option<u64>) -> bool {
    match (unfinished, listed) {
        (_, None) => false,
        (Unfinished::Guarded(then), Some(now)) => now == then,
        (Unfinished::Unmarked, Some(now)) => now == 0,
        (Unfinished::Unguarded, Some(_)) => false,
    }
}

/// Keeps the window shut for the rest of the boot: a keybag or ref-key
/// created this boot is not unlocked under an older policy.
pub(crate) fn close_policy_window() {
    WINDOW_STARTED.store(true, Relaxed);
}

/// Saves `value`, the current value of `key`, before the enclave rewrites
/// it. The rewrite goes ahead only once this is durable.
pub(crate) fn save_previous(key: &Key, value: &[u8]) -> Result<()> {
    let (file, _created) = StoreFile::open_host(PREVIOUS_PATH)?;
    file.sync_parent()?;
    let end = file.size()?;
    let mut head = [0u8; 32];
    head[..4].copy_from_slice(PREVIOUS_MAGIC);
    head[4] = key.kind;
    head[8..24].copy_from_slice(&key.uuid);
    let len = u32::try_from(value.len()).map_err(|_| EINVAL)?;
    head[24..28].copy_from_slice(&len.to_le_bytes());
    head[28..32].copy_from_slice(&crc32_ieee(value).to_le_bytes());
    file.write_all(end, &head)?;
    file.write_all(end + head.len() as u64, value)?;
    file.sync()
}

const ENTRY_SIZE: usize = 32;
const ENTRY_MAGIC: &[u8; 4] = b"AXGO";
const ALLOW_MAGIC: &[u8; 4] = b"AXGA";
/// Bounds the file the driver reads at probe, counted in entries the file
/// holds, torn and repeated ones included. The gigalocker has at most a few
/// hundred slots, so a longer list is damaged. Appending stops at the same
/// bound, so the driver never writes a list it would refuse to read.
const MAX_ENTRIES: usize = 4096;
/// Refusals are logged individually up to this count, then only counted.
const LOGGED_REFUSALS: usize = 8;

/// What the guard does with one enclave write or delete.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Verdict {
    /// The record is Linux's own, or a shared root at level 1.
    Allow,
    /// A session record that did not exist when the gigalocker was opened:
    /// list it as Linux's before writing it.
    Adopt,
    /// A record that predates this boot and that Linux did not create.
    Refuse,
}

/// Decides one request. `level` is the `xart_guard` parameter, `existed`
/// whether the record was in the gigalocker when the driver opened it, and
/// `owned` whether it is on Linux's list.
pub(crate) fn decide(level: u8, key: &Key, existed: bool, owned: bool) -> Verdict {
    if key.kind <= 2 {
        return if level >= 2 { Verdict::Refuse } else { Verdict::Allow };
    }
    if owned {
        Verdict::Allow
    } else if existed {
        Verdict::Refuse
    } else {
        Verdict::Adopt
    }
}

/// The guard level for `xart_guard=param` on a platform whose profile
/// defaults to `platform`, or `None` for no guard. A negative value takes the
/// platform's level; a level above 2 is treated as 2, the strictest.
pub(crate) fn level(param: i8, platform: u8) -> Option<u8> {
    let level = u8::try_from(param).unwrap_or(platform);
    match level {
        0 => None,
        level => Some(level.min(2)),
    }
}

/// Whether a fingerprint match can save the state it writes to xART, as far
/// as the driver can tell. The values are `SEP_DIAG_MATCHING_*` in `shim.h`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Matching {
    /// xART writes are enabled and no guard runs.
    Usable = 1,
    /// A guard runs and nothing says it refuses a match, but nothing says it
    /// allows one either.
    Unverified = 2,
    /// A match's write is refused, or known to be.
    Blocked = 3,
}

/// What [`Matching`] is derived from.
#[derive(Clone, Copy, Debug)]
pub(crate) struct MatchFacts {
    /// The store opened with writes enabled.
    pub(crate) xart_writable: bool,
    /// The guard's effective level and whether its list loaded, or `None`
    /// when no guard runs.
    pub(crate) guard: Option<(u8, bool)>,
    /// The guard's refusals since probe.
    pub(crate) refusals: u32,
}

impl MatchFacts {
    /// A match rewrites existing session records, so it is blocked when
    /// xART is read-only, after a refusal, or without a list. Otherwise a
    /// guard leaves it unverified: not even an empty list proves the setup
    /// ran unguarded.
    pub(crate) fn matching(&self) -> Matching {
        match self.guard {
            _ if !self.xart_writable || self.refusals != 0 => Matching::Blocked,
            None => Matching::Usable,
            Some((_, false)) => Matching::Blocked,
            Some(_) => Matching::Unverified,
        }
    }
}

/// Encodes one list entry.
pub(crate) fn encode(key: &Key) -> [u8; ENTRY_SIZE] {
    encode_with(ENTRY_MAGIC, key)
}

fn encode_with(magic: &[u8; 4], key: &Key) -> [u8; ENTRY_SIZE] {
    let mut entry = [0u8; ENTRY_SIZE];
    entry[..4].copy_from_slice(magic);
    entry[4] = key.kind;
    entry[8..24].copy_from_slice(&key.uuid);
    let crc = crc32_ieee(&entry[..24]);
    entry[24..28].copy_from_slice(&crc.to_le_bytes());
    entry
}

/// Decodes one list entry; `None` for a torn or foreign one.
pub(crate) fn decode(entry: &[u8]) -> Option<Key> {
    decode_with(ENTRY_MAGIC, entry)
}

fn decode_with(magic: &[u8; 4], entry: &[u8]) -> Option<Key> {
    if entry.len() != ENTRY_SIZE || &entry[..4] != magic || entry[5..8] != [0; 3] {
        return None;
    }
    let crc = u32::from_le_bytes([entry[24], entry[25], entry[26], entry[27]]);
    if crc != crc32_ieee(&entry[..24]) || !(3..=4).contains(&entry[4]) {
        return None;
    }
    let mut uuid = [0u8; 16];
    uuid.copy_from_slice(&entry[8..24]);
    Some(Key::new(entry[4], uuid))
}

/// A session id, printed the way `aurora-sep-policy-change` takes it.
pub(crate) struct Id<'a>(pub(crate) &'a [u8; 16]);

impl kernel::fmt::Display for Id<'_> {
    fn fmt(&self, f: &mut kernel::fmt::Formatter<'_>) -> kernel::fmt::Result {
        for byte in self.0 {
            write!(f, "{:02x}", byte)?;
        }
        Ok(())
    }
}

/// The one existing session record the enclave may rewrite once this boot,
/// after a boot policy change.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Allowance {
    /// This record, named by an earlier boot's refusal.
    Record(Key),
    /// The first existing record of this kind the enclave asks to rewrite.
    /// An installer that changes the boot policy cannot know the record's
    /// session id beforehand; the keybag's first use under the new policy
    /// (an unlock or Touch ID's designate) comes before anything else can
    /// rewrite a session record.
    FirstOfKind(u8),
}

impl Allowance {
    /// Decodes the allowance file; `None` for anything but one valid entry.
    /// An all-zero session id stands for [`Allowance::FirstOfKind`].
    pub(crate) fn decode(file: &[u8]) -> Option<Allowance> {
        let key = decode_with(ALLOW_MAGIC, file)?;
        Some(if key.uuid == [0; 16] {
            Allowance::FirstOfKind(key.kind)
        } else {
            Allowance::Record(key)
        })
    }

    fn covers(&self, key: &Key) -> bool {
        match self {
            Allowance::Record(allowed) => allowed == key,
            Allowance::FirstOfKind(kind) => *kind == key.kind,
        }
    }
}

/// Reads and empties the allowance file. The allowance is for this boot
/// only: when the file cannot be emptied, it is not used at all.
fn take_allowance() -> Option<Allowance> {
    let file = StoreFile::open_readonly(ALLOW_PATH).ok()?;
    let size = file.size().ok()?;
    if size == 0 {
        return None;
    }
    let mut entry = [0u8; ENTRY_SIZE];
    let read = if size == ENTRY_SIZE as u64 {
        file.read_exact(0, &mut entry).is_ok()
    } else {
        false
    };
    drop(file);
    if let Err(e) = StoreFile::open_trunc(ALLOW_PATH).and_then(|file| file.sync()) {
        pr_warn_ratelimited!(
            "xART guard: could not empty the one-time allowance ({:?}); not using it\n",
            e
        );
        return None;
    }
    let allowance = if read { Allowance::decode(&entry) } else { None };
    match allowance {
        Some(Allowance::Record(key)) => pr_info_ratelimited!(
            "xART guard: this boot may rewrite kind-{} record {} once, for a boot policy change\n",
            key.kind,
            Id(&key.uuid)
        ),
        Some(Allowance::FirstOfKind(kind)) => pr_info_ratelimited!(
            "xART guard: this boot may rewrite the first existing kind-{} record the enclave asks for, once, for a boot policy change\n",
            kind
        ),
        // Fail-closed: a damaged file grants nothing, and it is emptied
        // above, so it cannot grant anything at a later boot either.
        None => pr_warn_ratelimited!("xART guard: ignored a damaged one-time allowance\n"),
    }
    allowance
}

/// The file that holds Linux's list: the host file, or memory in the tests.
pub(crate) trait ListFile {
    fn size(&self) -> Result<u64>;
    fn read_exact(&self, off: u64, buf: &mut [u8]) -> Result<()>;
    fn write_all(&self, off: u64, buf: &[u8]) -> Result<()>;
    fn sync(&self) -> Result<()>;
    /// Makes the file's directory entry durable.
    fn sync_parent(&self) -> Result<()>;
}

/// Linux's list at [`OWNED_PATH`], opened for each access and closed again.
///
/// The guard lives as long as the xART store, which the driver keeps until it
/// is unbound, and nothing unbinds it before a reboot. Holding the list open
/// for writing that long keeps a writer on the root file system, so the
/// read-only remount of `/` at shutdown fails with EBUSY. Writes never create
/// the file: only [`Guard::open`] does that.
pub(crate) struct HostListFile;

impl ListFile for HostListFile {
    fn size(&self) -> Result<u64> {
        StoreFile::open_readonly(OWNED_PATH)?.size()
    }

    fn read_exact(&self, off: u64, buf: &mut [u8]) -> Result<()> {
        StoreFile::open_readonly(OWNED_PATH)?.read_exact(off, buf)
    }

    fn write_all(&self, off: u64, buf: &[u8]) -> Result<()> {
        StoreFile::open_writable_existing(OWNED_PATH)?.write_all(off, buf)
    }

    // fsync on a new descriptor still flushes the writes made through earlier
    // ones, and reports a writeback error that no descriptor has seen yet.
    fn sync(&self) -> Result<()> {
        StoreFile::open_readonly(OWNED_PATH)?.sync()
    }

    fn sync_parent(&self) -> Result<()> {
        StoreFile::open_readonly(OWNED_PATH)?.sync_parent()
    }
}

/// Pre-Linux xART keys whose reads were delivered to the enclave.
///
/// Kept on `xart_store::Store` so reads delivered during the read-only initrd
/// phase (before `Guard` is attached at `finish_attach()`) survive the
/// writable reopen and remain visible to [`Rewrite::KeybagSetup`].
pub(crate) struct DeliveredReads {
    keys: KVec<Key>,
}

impl DeliveredReads {
    pub(crate) fn new() -> DeliveredReads {
        DeliveredReads { keys: KVec::new() }
    }

    /// Records `key` once if `is_live` holds, bounding the list by the store's
    /// live keys.
    pub(crate) fn record(&mut self, key: &Key, is_live: bool) {
        if is_live && !self.keys.contains(key) {
            let _ = self.keys.push(*key, GFP_KERNEL);
        }
    }

    pub(crate) fn as_slice(&self) -> &[Key] {
        &self.keys
    }

    pub(crate) fn take(&mut self) -> DeliveredReads {
        core::mem::replace(self, DeliveredReads::new())
    }
}

pub(crate) struct Guard<F: ListFile = HostListFile> {
    level: u8,
    /// `None` when the list could not be opened: nothing can be adopted, so
    /// every session write that is not already listed is refused.
    file: Option<F>,
    /// Byte offset of the next entry.
    end: u64,
    /// Entries in the list at load, torn ones included.
    loaded_entries: u64,
    owned: KVec<Key>,
    existed: KVec<Key>,
    /// Pre-Linux keys the enclave has read since probe (bounded by `existed`).
    read_keys: KVec<Key>,
    refused: usize,
    /// Whether refusals reach the device's diagnostics. Only the guard of the
    /// live store reports; the tests' guards must not move its counters.
    report: bool,
    /// The one-time allowance for a boot policy change, until it is used.
    allowance: Option<Allowance>,
    /// This boot's window rewrite is used.
    window_used: bool,
    /// Pre-Linux kind-4 rewrites used during this boot's window/setup.
    setup_rewrites: u32,
    /// Why the write just allowed rewrites an existing record; its previous
    /// value is saved first.
    save_previous: Option<Rewrite>,
    /// The window open now; the tests set their own.
    window: fn() -> Option<Rewrite>,
    /// Whether a boot-policy request's window is open now; likewise.
    boot_policy: fn() -> bool,
    /// Rewrites boot-policy windows let through so far.
    boot_policy_rewrites: u32,
}

impl Guard {
    /// Opens Linux's list in the host file and records which keys `existing`
    /// holds now, and takes this boot's one-time allowance if there is one.
    /// Never fails: a list that cannot be read protects every existing record.
    pub(crate) fn open(level: u8, existing: KVec<Key>) -> Guard {
        let mut guard = Guard::with_file(
            level,
            existing,
            // Only to create the list if absent; the handle closes here.
            StoreFile::open_host(OWNED_PATH).map(|_| HostListFile),
        );
        guard.allowance = take_allowance();
        guard.report = true;
        guard
    }
}

impl<F: ListFile> Guard<F> {
    /// As [`Guard::open`], with the list in `file`.
    pub(crate) fn with_file(level: u8, existing: KVec<Key>, file: Result<F>) -> Guard<F> {
        let mut guard = Guard {
            level,
            file: None,
            end: 0,
            loaded_entries: 0,
            owned: KVec::new(),
            existed: existing,
            read_keys: KVec::new(),
            refused: 0,
            report: false,
            allowance: None,
            window_used: false,
            setup_rewrites: 0,
            save_previous: None,
            window: open_window,
            boot_policy: boot_policy_open,
            boot_policy_rewrites: 0,
        };
        // A list created this boot (or by a crashed one) is only safe to adopt
        // into once its name is durable: fsync() of the file alone does not
        // guarantee that. If the directory cannot be flushed, the file is
        // dropped and nothing is adopted, as without a list.
        let file = file.and_then(|file| file.sync_parent().map(|()| file));
        match file {
            Ok(file) => {
                if let Err(e) = guard.load(&file) {
                    pr_warn_ratelimited!(
                        "xART guard: the list of Linux's records is unreadable ({:?}); every existing session record is protected and none can be adopted\n",
                        e
                    );
                } else {
                    guard.file = Some(file);
                }
            }
            Err(e) => pr_warn_ratelimited!(
                "xART guard: the list of Linux's records could not be opened ({:?}); every existing session record is protected and none can be adopted\n",
                e
            ),
        }
        let sessions = guard.existed.iter().filter(|k| k.kind > 2).count();
        let own = guard
            .existed
            .iter()
            .filter(|k| k.kind > 2 && guard.owned.contains(k))
            .count();
        let roots = if level >= 2 {
            ", and so are the shared roots"
        } else {
            ""
        };
        pr_info_ratelimited!(
            "xART guard level {}: {} session records exist, {} created by Linux; the other {} are protected{}\n",
            level,
            sessions,
            own,
            sessions - own,
            roots
        );
        guard
    }

    fn load(&mut self, file: &F) -> Result<()> {
        let size = file.size()?;
        let whole = (size as usize / ENTRY_SIZE).min(MAX_ENTRIES + 1);
        if whole > MAX_ENTRIES {
            return Err(EFBIG);
        }
        let mut torn = 0usize;
        let mut entry = [0u8; ENTRY_SIZE];
        for i in 0..whole {
            file.read_exact((i * ENTRY_SIZE) as u64, &mut entry)?;
            match decode(&entry) {
                Some(key) if !self.owned.contains(&key) => self.owned.push(key, GFP_KERNEL)?,
                Some(_) => {}
                None => torn += 1,
            }
        }
        // Fail-closed: an entry that does not decode lists nothing as
        // Linux's, so a record it may have named stays protected if it
        // existed at open. It still counts towards MAX_ENTRIES and
        // `loaded_entries`, so may_retry_create sees the list as it is.
        if torn != 0 {
            pr_warn_ratelimited!("xART guard: ignored {} unreadable list entries\n", torn);
        }
        // A torn tail entry is overwritten by the next adoption.
        self.end = (whole * ENTRY_SIZE) as u64;
        self.loaded_entries = whole as u64;
        Ok(())
    }

    /// The level this guard applies.
    pub(crate) fn effective_level(&self) -> u8 {
        self.level
    }

    /// Whether Linux's list was loaded. Without it nothing can be adopted.
    pub(crate) fn list_loaded(&self) -> bool {
        self.file.is_some()
    }

    /// Entries in Linux's list now, or `None` without a list.
    pub(crate) fn listed_now(&self) -> Option<u64> {
        self.file.as_ref().map(|_| self.end / ENTRY_SIZE as u64)
    }

    /// Entries in Linux's list at load, or `None` without a list.
    pub(crate) fn listed_at_load(&self) -> Option<u64> {
        self.file.as_ref().map(|_| self.loaded_entries)
    }

    fn adopt(&mut self, key: &Key) -> Result<()> {
        let file = self.file.as_ref().ok_or(ENOENT)?;
        // The file's length, not the number of distinct keys: a torn or
        // repeated entry still counts against what load() accepts.
        if usize::try_from(self.end).map_or(true, |end| end / ENTRY_SIZE >= MAX_ENTRIES) {
            return Err(ENOSPC);
        }
        // Reserve room for the in-memory key before writing, so an entry made
        // durable is always listed in memory as well: no allocation can fail
        // after a record is written.
        self.owned.reserve(1, GFP_KERNEL)?;
        file.write_all(self.end, &encode(key))?;
        file.sync()?;
        // Only now that the entry is written and flushed: list it (into the
        // reserved slot, which cannot fail) and then advance the end. A failed
        // write or flush above leaves the end unchanged, so the next adoption
        // overwrites this slot, which holds no record the enclave kept.
        self.owned.push_within_capacity(*key).map_err(|_| ENOMEM)?;
        self.end += ENTRY_SIZE as u64;
        Ok(())
    }

    /// Records that the enclave read `key` after probe. Only pre-Linux keys
    /// are remembered, so the list is bounded by `self.existed.len()`.
    pub(crate) fn note_read(&mut self, key: &Key) {
        if self.existed.contains(key) && !self.read_keys.contains(key) {
            let _ = self.read_keys.push(*key, GFP_KERNEL);
        }
    }

    /// Replays keys whose reads were delivered before the guard was attached
    /// (for example during the read-only initrd phase before `finish_attach()`).
    pub(crate) fn note_reads(&mut self, keys: &[Key]) {
        for key in keys {
            self.note_read(key);
        }
    }

    fn was_read(&self, key: &Key) -> bool {
        self.read_keys.contains(key)
    }

    /// Checks one enclave write (`write`) or delete before it reaches the
    /// gigalocker. An error refuses the request.
    pub(crate) fn check(&mut self, key: &Key, write: bool) -> Result<()> {
        let existed = self.existed.contains(key);
        let owned = self.owned.contains(key);
        match decide(self.level, key, existed, owned) {
            Verdict::Allow => Ok(()),
            Verdict::Adopt if !write => Ok(()),
            Verdict::Adopt => self.adopt(key).inspect_err(|e| {
                self.report_refusal();
                pr_warn_ratelimited!(
                    "xART guard: could not list a new kind-{} record as Linux's ({:?}); refusing to write it\n",
                    key.kind,
                    e
                )
            }),
            Verdict::Refuse if write => match self.take_allowance_for(key) {
                Some(why) => {
                    self.save_previous = Some(why);
                    Ok(())
                }
                None => Err(self.refuse(key, write)),
            },
            Verdict::Refuse => Err(self.refuse(key, write)),
        }
    }

    fn report_refusal(&self) {
        if self.report {
            crate::diag::xart_guard_refused();
        }
    }

    fn refuse(&mut self, key: &Key, write: bool) -> Error {
        self.report_refusal();
        self.refused += 1;
        if self.refused <= LOGGED_REFUSALS {
            let action = if write { "rewrite" } else { "delete" };
            pr_warn_ratelimited!(
                "xART guard: refused to {} kind-{} record {}, which this Linux install did not create\n",
                action,
                key.kind,
                Id(&key.uuid)
            );
        }
        EPERM
    }

    /// Uses up the allowance if it covers `key`, else this boot's window
    /// rewrite.
    fn take_allowance_for(&mut self, key: &Key) -> Option<Rewrite> {
        if self.allowance.is_some_and(|allowance| allowance.covers(key)) {
            self.allowance = None;
            return Some(Rewrite::PolicyChange);
        }
        if key.kind != POLICY_KIND {
            return None;
        }
        if (self.boot_policy)() {
            // Never the boot's one window: past the cap it is refused.
            if self.boot_policy_rewrites >= MAX_BOOT_POLICY_REWRITES {
                return None;
            }
            self.boot_policy_rewrites += 1;
            return Some(Rewrite::BootPolicy);
        }
        let why = (self.window)()?;
        match why {
            Rewrite::PolicyChange | Rewrite::KeybagCreate => {
                if self.window_used || self.setup_rewrites >= MAX_KEYBAG_SETUP_REWRITES {
                    return None;
                }
                self.window_used = true;
                self.setup_rewrites += 1;
                Some(why)
            }
            Rewrite::KeybagSetup => {
                if self.setup_rewrites >= MAX_KEYBAG_SETUP_REWRITES || !self.was_read(key) {
                    return None;
                }
                self.window_used = true;
                self.setup_rewrites += 1;
                Some(Rewrite::KeybagSetup)
            }
            Rewrite::BootPolicy => None,
        }
    }

    /// Why the write just allowed rewrites an existing record, if it does.
    pub(crate) fn take_save_previous(&mut self) -> Option<Rewrite> {
        self.save_previous.take()
    }

    /// The previous value could not be saved: the rewrite is refused after
    /// all.
    pub(crate) fn refuse_unsaved(&mut self, key: &Key, why: Rewrite, e: Error) {
        self.report_refusal();
        self.refused += 1;
        pr_warn_ratelimited!(
            "xART guard: could not save kind-{} record {} before rewriting it {} ({:?}); refusing it\n",
            key.kind,
            Id(&key.uuid),
            why.describe(),
            e
        );
    }
}

#[cfg(CONFIG_APPLE_SEP_KUNIT_TEST)]
#[kernel::macros::kunit_tests(apple_sep_xart_guard)]
mod tests {
    use super::*;
    use core::cell::{Cell, RefCell};

    fn session(byte: u8) -> Key {
        Key::new(4, [byte; 16])
    }

    fn facts(xart_writable: bool, guard: Option<(u8, bool)>, refusals: u32) -> Matching {
        MatchFacts {
            xart_writable,
            guard,
            refusals,
        }
        .matching()
    }

    #[test]
    fn matching_without_a_guard_is_usable() {
        assert_eq!(facts(true, None, 0), Matching::Usable);
    }

    #[test]
    fn matching_under_a_listed_guard_is_unverified() {
        // An empty list is still "loaded", and does not make the setup
        // unguarded.
        assert_eq!(facts(true, Some((1, true)), 0), Matching::Unverified);
        assert_eq!(facts(true, Some((2, true)), 0), Matching::Unverified);
    }

    #[test]
    fn matching_is_blocked_where_it_is_known_to_be() {
        // No list: nothing that existed at probe is Linux's.
        assert_eq!(facts(true, Some((1, false)), 0), Matching::Blocked);
        // A refusal seen.
        assert_eq!(facts(true, Some((1, true)), 1), Matching::Blocked);
        // xART read-only: no guard runs, and no write can land.
        assert_eq!(facts(false, None, 0), Matching::Blocked);
    }

    #[test]
    fn another_os_record_is_refused() {
        assert_eq!(decide(1, &session(1), true, false), Verdict::Refuse);
        assert_eq!(
            decide(2, &Key::new(3, [1; 16]), true, false),
            Verdict::Refuse
        );
    }

    #[test]
    fn linux_records_stay_writable() {
        assert_eq!(decide(1, &session(2), true, true), Verdict::Allow);
        assert_eq!(decide(1, &session(2), false, true), Verdict::Allow);
    }

    #[test]
    fn a_new_record_is_adopted() {
        assert_eq!(decide(1, &session(3), false, false), Verdict::Adopt);
    }

    #[test]
    fn roots_follow_the_level() {
        assert_eq!(decide(1, &Key::root(1), true, false), Verdict::Allow);
        assert_eq!(decide(1, &Key::root(2), true, false), Verdict::Allow);
        assert_eq!(decide(2, &Key::root(1), true, false), Verdict::Refuse);
        assert_eq!(decide(2, &Key::root(2), false, false), Verdict::Refuse);
    }

    #[test]
    fn entries_round_trip() {
        let key = Key::new(3, [0x5a; 16]);
        assert_eq!(decode(&encode(&key)), Some(key));
    }

    #[test]
    fn damaged_entries_are_ignored() {
        let key = session(7);
        let mut entry = encode(&key);
        entry[9] ^= 1;
        assert_eq!(decode(&entry), None);
        let mut root = encode(&Key::root(1));
        let crc = crc32_ieee(&root[..24]);
        root[24..28].copy_from_slice(&crc.to_le_bytes());
        assert_eq!(decode(&root), None);
        assert_eq!(decode(&encode(&key)[..31]), None);
    }

    /// Failures a [`MemFile`] reports, switchable while a guard holds it.
    #[derive(Default)]
    struct Faults {
        /// The write fails and changes nothing.
        write: Cell<bool>,
        /// The write lands, but the flush after it fails.
        sync: Cell<bool>,
        /// The directory entry cannot be flushed.
        parent: Cell<bool>,
    }

    /// A list file in memory, kept across the guards of successive boots, with
    /// optional injected faults.
    struct MemFile<'a>(&'a RefCell<KVec<u8>>, Option<&'a Faults>);

    fn mem(bytes: &RefCell<KVec<u8>>) -> MemFile<'_> {
        MemFile(bytes, None)
    }

    fn faulty<'a>(bytes: &'a RefCell<KVec<u8>>, faults: &'a Faults) -> MemFile<'a> {
        MemFile(bytes, Some(faults))
    }

    impl MemFile<'_> {
        fn fails(&self, fault: impl Fn(&Faults) -> &Cell<bool>) -> bool {
            self.1.is_some_and(|faults| fault(faults).get())
        }
    }

    impl ListFile for MemFile<'_> {
        fn size(&self) -> Result<u64> {
            Ok(self.0.borrow().len() as u64)
        }

        fn read_exact(&self, off: u64, buf: &mut [u8]) -> Result<()> {
            let bytes = self.0.borrow();
            let off = usize::try_from(off).map_err(|_| EINVAL)?;
            let end = off.checked_add(buf.len()).ok_or(EINVAL)?;
            buf.copy_from_slice(bytes.get(off..end).ok_or(EIO)?);
            Ok(())
        }

        fn write_all(&self, off: u64, buf: &[u8]) -> Result<()> {
            if self.fails(|f| &f.write) {
                return Err(EIO);
            }
            let mut bytes = self.0.borrow_mut();
            let off = usize::try_from(off).map_err(|_| EINVAL)?;
            let end = off.checked_add(buf.len()).ok_or(EINVAL)?;
            while bytes.len() < end {
                bytes.push(0, GFP_KERNEL)?;
            }
            bytes[off..end].copy_from_slice(buf);
            Ok(())
        }

        fn sync(&self) -> Result<()> {
            if self.fails(|f| &f.sync) {
                return Err(EIO);
            }
            Ok(())
        }

        fn sync_parent(&self) -> Result<()> {
            if self.fails(|f| &f.parent) {
                return Err(EIO);
            }
            Ok(())
        }
    }

    fn keys(list: &[Key]) -> Result<KVec<Key>> {
        let mut keys = KVec::new();
        for key in list {
            keys.push(*key, GFP_KERNEL)?;
        }
        Ok(keys)
    }

    fn listed(bytes: &RefCell<KVec<u8>>) -> KVec<Option<Key>> {
        let mut entries = KVec::new();
        for entry in bytes.borrow().chunks(ENTRY_SIZE) {
            if entries.push(decode(entry), GFP_KERNEL).is_err() {
                break;
            }
        }
        entries
    }

    #[test]
    fn a_guard_refuses_another_os_record() -> Result<()> {
        let bytes = RefCell::new(KVec::new());
        let foreign = session(1);
        let mut guard = Guard::with_file(1, keys(&[foreign])?, Ok(mem(&bytes)));
        assert_eq!(guard.effective_level(), 1);
        assert!(guard.list_loaded());
        assert_eq!(guard.check(&foreign, true), Err(EPERM));
        assert_eq!(guard.check(&foreign, false), Err(EPERM));
        // A refusal lists nothing.
        assert_eq!(bytes.borrow().len(), 0);
        Ok(())
    }

    #[test]
    fn a_guard_allows_a_listed_record() -> Result<()> {
        let own = session(2);
        let mut list = KVec::new();
        list.extend_from_slice(&encode(&own), GFP_KERNEL)?;
        let bytes = RefCell::new(list);
        let mut guard = Guard::with_file(1, keys(&[own])?, Ok(mem(&bytes)));
        assert_eq!(guard.check(&own, true), Ok(()));
        assert_eq!(guard.check(&own, false), Ok(()));
        // An entry that is already listed is not written again.
        assert_eq!(bytes.borrow().len(), ENTRY_SIZE);
        Ok(())
    }

    #[test]
    fn the_owned_list_survives_a_reboot() -> Result<()> {
        let bytes = RefCell::new(KVec::new());
        let foreign = session(1);
        let created = session(3);

        // First boot: the enclave creates a record, which is listed first.
        let mut guard = Guard::with_file(1, keys(&[foreign])?, Ok(mem(&bytes)));
        assert_eq!(guard.check(&created, true), Ok(()));
        assert_eq!(listed(&bytes).as_slice(), &[Some(created)]);
        drop(guard);

        // Next boot: both records predate the guard; only Linux's is writable.
        let mut guard = Guard::with_file(1, keys(&[foreign, created])?, Ok(mem(&bytes)));
        assert_eq!(guard.check(&created, true), Ok(()));
        assert_eq!(guard.check(&created, false), Ok(()));
        assert_eq!(guard.check(&foreign, true), Err(EPERM));
        assert_eq!(listed(&bytes).as_slice(), &[Some(created)]);
        Ok(())
    }

    #[test]
    fn a_torn_tail_entry_is_overwritten() -> Result<()> {
        let first = session(4);
        let second = session(5);
        let mut list = KVec::new();
        list.extend_from_slice(&encode(&first), GFP_KERNEL)?;
        // A crash during the next append left part of an entry behind.
        list.extend_from_slice(&encode(&second)[..10], GFP_KERNEL)?;
        let bytes = RefCell::new(list);

        let mut guard = Guard::with_file(1, keys(&[first])?, Ok(mem(&bytes)));
        assert_eq!(guard.check(&first, true), Ok(()));
        assert_eq!(guard.check(&second, true), Ok(()));
        assert_eq!(listed(&bytes).as_slice(), &[Some(first), Some(second)]);
        Ok(())
    }

    /// A list file of `entries`, each written as given.
    fn list_of(entries: &[Key]) -> Result<KVec<u8>> {
        let mut bytes = KVec::with_capacity(entries.len() * ENTRY_SIZE, GFP_KERNEL)?;
        for key in entries {
            bytes.extend_from_slice(&encode(key), GFP_KERNEL)?;
        }
        Ok(bytes)
    }

    fn numbered(i: usize) -> Key {
        let mut uuid = [0u8; 16];
        uuid[..8].copy_from_slice(&(i as u64 + 1).to_le_bytes());
        Key::new(4, uuid)
    }

    #[test]
    fn a_full_list_stops_adopting_and_still_opens() -> Result<()> {
        let mut all = KVec::with_capacity(MAX_ENTRIES, GFP_KERNEL)?;
        for i in 0..MAX_ENTRIES {
            all.push(numbered(i), GFP_KERNEL)?;
        }
        let bytes = RefCell::new(list_of(&all)?);
        let mut guard = Guard::with_file(1, KVec::new(), Ok(mem(&bytes)));
        assert!(guard.file.is_some());
        assert_eq!(guard.check(&numbered(MAX_ENTRIES), true), Err(ENOSPC));
        assert_eq!(bytes.borrow().len(), MAX_ENTRIES * ENTRY_SIZE);
        drop(guard);
        // Reopened: still within what load() accepts, and Linux's records
        // are still Linux's.
        let mut guard = Guard::with_file(1, keys(&[numbered(7)])?, Ok(mem(&bytes)));
        assert!(guard.file.is_some());
        assert_eq!(guard.check(&numbered(7), true), Ok(()));
        Ok(())
    }

    #[test]
    fn repeated_entries_count_against_the_bound() -> Result<()> {
        // Fewer distinct keys than the bound, but as many entries: a list
        // that reached its length through repeats.
        let distinct = MAX_ENTRIES - 96;
        let mut all = KVec::with_capacity(MAX_ENTRIES, GFP_KERNEL)?;
        for i in 0..MAX_ENTRIES {
            all.push(numbered(i % distinct), GFP_KERNEL)?;
        }
        let bytes = RefCell::new(list_of(&all)?);
        let mut guard = Guard::with_file(1, KVec::new(), Ok(mem(&bytes)));
        assert_eq!(guard.owned.len(), distinct);
        // Appending would make a list the next boot refuses.
        assert_eq!(guard.check(&numbered(MAX_ENTRIES), true), Err(ENOSPC));
        assert_eq!(bytes.borrow().len(), MAX_ENTRIES * ENTRY_SIZE);
        drop(guard);
        let guard = Guard::with_file(1, KVec::new(), Ok(mem(&bytes)));
        assert!(guard.file.is_some());
        Ok(())
    }

    #[test]
    fn a_torn_tail_at_the_bound_takes_the_last_entry() -> Result<()> {
        let mut all = KVec::with_capacity(MAX_ENTRIES - 1, GFP_KERNEL)?;
        for i in 0..MAX_ENTRIES - 1 {
            all.push(numbered(i), GFP_KERNEL)?;
        }
        let mut list = list_of(&all)?;
        list.extend_from_slice(&encode(&numbered(MAX_ENTRIES))[..10], GFP_KERNEL)?;
        let bytes = RefCell::new(list);

        let mut guard = Guard::with_file(1, KVec::new(), Ok(mem(&bytes)));
        // The torn tail is overwritten by the one entry that still fits.
        assert_eq!(guard.check(&numbered(MAX_ENTRIES), true), Ok(()));
        assert_eq!(bytes.borrow().len(), MAX_ENTRIES * ENTRY_SIZE);
        assert_eq!(guard.check(&numbered(MAX_ENTRIES + 1), true), Err(ENOSPC));
        drop(guard);
        let mut guard = Guard::with_file(1, KVec::new(), Ok(mem(&bytes)));
        assert!(guard.file.is_some());
        assert_eq!(guard.check(&numbered(MAX_ENTRIES), true), Ok(()));
        Ok(())
    }

    #[test]
    fn without_the_list_nothing_is_adopted() -> Result<()> {
        let foreign = session(1);
        let mut guard = Guard::<MemFile<'_>>::with_file(1, keys(&[foreign])?, Err(ENOENT));
        assert!(!guard.list_loaded());
        assert_eq!(guard.check(&foreign, true), Err(EPERM));
        assert!(guard.check(&session(6), true).is_err());
        // Deleting a record that does not exist changes nothing.
        assert_eq!(guard.check(&session(6), false), Ok(()));
        assert_eq!(guard.check(&Key::root(1), true), Ok(()));
        Ok(())
    }

    #[test]
    fn a_failed_write_lists_nothing() -> Result<()> {
        let bytes = RefCell::new(KVec::new());
        let faults = Faults::default();
        let created = session(3);
        let mut guard = Guard::with_file(1, KVec::new(), Ok(faulty(&bytes, &faults)));
        faults.write.set(true);
        // The write fails: nothing is listed and the end did not advance.
        assert_eq!(guard.check(&created, true), Err(EIO));
        assert_eq!(bytes.borrow().len(), 0);
        faults.write.set(false);
        // The same slot takes the record once the write lands.
        assert_eq!(guard.check(&created, true), Ok(()));
        assert_eq!(listed(&bytes).as_slice(), &[Some(created)]);
        Ok(())
    }

    #[test]
    fn a_test_guard_leaves_the_device_refusal_count_alone() -> Result<()> {
        let bytes = RefCell::new(KVec::new());
        let faults = Faults::default();
        let foreign = session(1);
        let created = session(3);
        let before = crate::diag::xart_guard_refusals_for_test();
        let mut guard = Guard::with_file(1, keys(&[foreign])?, Ok(faulty(&bytes, &faults)));
        // A refused record and a record that could not be listed.
        assert_eq!(guard.check(&foreign, true), Err(EPERM));
        faults.write.set(true);
        assert_eq!(guard.check(&created, true), Err(EIO));
        // Only the live store's guard reports to the device's diagnostics;
        // otherwise userspace would see these as real refusals.
        assert_eq!(crate::diag::xart_guard_refusals_for_test(), before);
        Ok(())
    }

    #[test]
    fn a_failed_flush_is_retried_in_the_same_slot() -> Result<()> {
        let bytes = RefCell::new(KVec::new());
        let faults = Faults::default();
        let refused = session(3);
        let created = session(4);
        let mut guard = Guard::with_file(1, KVec::new(), Ok(faulty(&bytes, &faults)));
        faults.sync.set(true);
        // The write lands but the flush fails: the record is not listed, so it
        // is not writable on a retry either.
        assert_eq!(guard.check(&refused, true), Err(EIO));
        assert_eq!(guard.check(&refused, true), Err(EIO));
        faults.sync.set(false);
        // The next adoption reuses the same slot the unflushed write took, so
        // the list holds no duplicate.
        assert_eq!(guard.check(&created, true), Ok(()));
        assert_eq!(guard.check(&refused, true), Ok(()));
        assert_eq!(listed(&bytes).as_slice(), &[Some(created), Some(refused)]);
        drop(guard);

        // The next boot reads exactly those two, in order.
        let mut guard = Guard::with_file(1, keys(&[created, refused])?, Ok(mem(&bytes)));
        assert_eq!(guard.check(&created, true), Ok(()));
        assert_eq!(guard.check(&refused, true), Ok(()));
        Ok(())
    }

    #[test]
    fn without_a_durable_directory_entry_nothing_is_adopted() -> Result<()> {
        let own = session(2);
        let bytes = RefCell::new(list_of(&[own])?);
        let faults = Faults::default();
        faults.parent.set(true);
        let mut guard = Guard::with_file(1, keys(&[own])?, Ok(faulty(&bytes, &faults)));
        // The directory flush fails, so the file is dropped: as without a
        // list, every existing record is protected and nothing is listed.
        assert!(!guard.list_loaded());
        assert_eq!(guard.check(&own, true), Err(EPERM));
        assert!(guard.check(&session(3), true).is_err());
        assert_eq!(bytes.borrow().len(), ENTRY_SIZE);
        Ok(())
    }

    #[test]
    fn the_default_follows_the_platform() {
        use crate::profile;

        // Off on M1, whose Touch ID setup rewrites a pre-Linux record.
        assert_eq!(level(-1, profile::T8103.xart_guard), None);
        assert_eq!(level(-1, profile::T6000.xart_guard), None);
        // On where Linux shares the enclave with macOS.
        assert_eq!(level(-1, profile::T6020.xart_guard), Some(1));
        assert_eq!(level(-1, profile::T6020_SEPOS13.xart_guard), Some(1));
        assert_eq!(level(-1, profile::T8112.xart_guard), Some(1));
        assert_eq!(level(-1, profile::T8122.xart_guard), Some(1));
        assert_eq!(level(-1, profile::T6030.xart_guard), Some(1));
        // Off on the Neo, whose Linux records predate the list.
        assert_eq!(level(-1, profile::T8140.xart_guard), None);
        assert_eq!(level(i8::MIN, 1), Some(1));
    }

    #[test]
    fn an_explicit_level_overrides_the_platform() {
        assert_eq!(level(0, 1), None);
        assert_eq!(level(1, 0), Some(1));
        assert_eq!(level(2, 1), Some(2));
        assert_eq!(level(i8::MAX, 0), Some(2));
    }

    /// What `aurora-sep-policy-change` writes.
    fn allowance_entry(allowance: &Allowance) -> [u8; ENTRY_SIZE] {
        match allowance {
            Allowance::Record(key) => encode_with(ALLOW_MAGIC, key),
            Allowance::FirstOfKind(kind) => encode_with(ALLOW_MAGIC, &Key::new(*kind, [0; 16])),
        }
    }

    #[test]
    fn allowances_round_trip() {
        let named = Allowance::Record(session(9));
        assert_eq!(Allowance::decode(&allowance_entry(&named)), Some(named));
        let first = Allowance::FirstOfKind(4);
        assert_eq!(Allowance::decode(&allowance_entry(&first)), Some(first));
        // A list entry is not an allowance, and roots cannot be allowed.
        assert_eq!(Allowance::decode(&encode(&session(9))), None);
        assert_eq!(Allowance::decode(&encode_with(ALLOW_MAGIC, &Key::root(1))), None);
        let mut torn = allowance_entry(&named);
        torn[12] ^= 1;
        assert_eq!(Allowance::decode(&torn), None);
    }

    #[test]
    fn a_named_allowance_rewrites_that_record_once() -> Result<()> {
        let bytes = RefCell::new(KVec::new());
        let (policy, other) = (session(1), session(2));
        let mut guard = Guard::with_file(1, keys(&[policy, other])?, Ok(mem(&bytes)));
        guard.allowance = Some(Allowance::Record(policy));
        // Never a delete, and never another record.
        assert_eq!(guard.check(&policy, false), Err(EPERM));
        assert_eq!(guard.check(&other, true), Err(EPERM));
        assert_eq!(guard.check(&policy, true), Ok(()));
        assert_eq!(guard.take_save_previous(), Some(Rewrite::PolicyChange));
        assert_eq!(guard.check(&policy, true), Err(EPERM));
        // The record is not adopted.
        assert!(bytes.borrow().is_empty());
        Ok(())
    }

    #[test]
    fn a_first_of_kind_allowance_covers_one_record() -> Result<()> {
        let bytes = RefCell::new(KVec::new());
        let (a, b) = (session(1), session(2));
        let mut guard = Guard::with_file(1, keys(&[a, b, Key::new(3, [3; 16])])?, Ok(mem(&bytes)));
        guard.allowance = Some(Allowance::FirstOfKind(4));
        assert_eq!(guard.check(&Key::new(3, [3; 16]), true), Err(EPERM));
        assert_eq!(guard.check(&b, true), Ok(()));
        assert_eq!(guard.check(&a, true), Err(EPERM));
        assert_eq!(guard.check(&b, true), Err(EPERM));
        Ok(())
    }

    #[test]
    fn an_allowance_leaves_new_and_listed_records_alone() -> Result<()> {
        let bytes = RefCell::new(KVec::new());
        let (old, new) = (session(1), session(2));
        let mut guard = Guard::with_file(1, keys(&[old])?, Ok(mem(&bytes)));
        guard.allowance = Some(Allowance::FirstOfKind(4));
        // A new record is adopted as usual and does not use the allowance.
        assert_eq!(guard.check(&new, true), Ok(()));
        assert_eq!(guard.check(&old, true), Ok(()));
        assert_eq!(guard.allowance, None);
        Ok(())
    }

    #[test]
    fn the_policy_window_lets_one_kind_4_rewrite_through() -> Result<()> {
        let bytes = RefCell::new(KVec::new());
        let (a, b, c) = (session(1), session(2), Key::new(3, [3; 16]));
        let mut guard = Guard::with_file(1, keys(&[a, b, c])?, Ok(mem(&bytes)));
        // Outside the window nothing changes.
        guard.window = || None;
        assert_eq!(guard.check(&a, true), Err(EPERM));
        guard.window = || Some(Rewrite::PolicyChange);
        assert_eq!(guard.check(&c, true), Err(EPERM));
        assert_eq!(guard.check(&a, false), Err(EPERM));
        assert_eq!(guard.check(&a, true), Ok(()));
        assert_eq!(guard.take_save_previous(), Some(Rewrite::PolicyChange));
        assert_eq!(guard.take_save_previous(), None);
        assert_eq!(guard.check(&b, true), Err(EPERM));
        assert_eq!(guard.check(&a, true), Err(EPERM));
        // Not adopted.
        assert!(bytes.borrow().is_empty());
        Ok(())
    }

    #[test]
    fn the_create_window_lets_one_kind_4_rewrite_through() -> Result<()> {
        // A create: one existing kind-4 record rewritten, a new record and a
        // root written.
        let bytes = RefCell::new(KVec::new());
        let attach = session(1);
        let other = session(2);
        let kind3 = Key::new(3, [3; 16]);
        let new = session(9);
        let mut guard = Guard::with_file(1, keys(&[attach, other, kind3])?, Ok(mem(&bytes)));
        guard.window = || Some(Rewrite::KeybagCreate);
        // Never another kind, never a delete.
        assert_eq!(guard.check(&kind3, true), Err(EPERM));
        assert_eq!(guard.check(&attach, false), Err(EPERM));
        // A new record is adopted as before and does not use the window.
        assert_eq!(guard.check(&new, true), Ok(()));
        assert_eq!(guard.take_save_previous(), None);
        assert_eq!(guard.check(&Key::root(2), true), Ok(()));
        assert_eq!(guard.take_save_previous(), None);
        // The one rewrite, which saves the previous value first.
        assert_eq!(guard.check(&attach, true), Ok(()));
        assert_eq!(guard.take_save_previous(), Some(Rewrite::KeybagCreate));
        // Only one: neither the same record again nor another one.
        assert_eq!(guard.check(&attach, true), Err(EPERM));
        assert_eq!(guard.check(&other, true), Err(EPERM));
        // Only the new record is Linux's.
        assert_eq!(listed(&bytes).as_slice(), &[Some(new)]);
        Ok(())
    }

    #[test]
    fn a_boot_policy_request_rewrites_kind_4_records_only() -> Result<()> {
        let bytes = RefCell::new(KVec::new());
        let (a, b) = (session(1), session(2));
        let kind3 = Key::new(3, [3; 16]);
        let mut guard = Guard::with_file(1, keys(&[a, b, kind3])?, Ok(mem(&bytes)));
        // Closed: refused as before.
        assert_eq!(guard.check(&a, true), Err(EPERM));
        guard.boot_policy = || true;
        // Open: every kind-4 rewrite, each saving its previous value first.
        assert_eq!(guard.check(&a, true), Ok(()));
        assert_eq!(guard.take_save_previous(), Some(Rewrite::BootPolicy));
        assert_eq!(guard.check(&a, true), Ok(()));
        assert_eq!(guard.take_save_previous(), Some(Rewrite::BootPolicy));
        assert_eq!(guard.check(&b, true), Ok(()));
        assert_eq!(guard.take_save_previous(), Some(Rewrite::BootPolicy));
        // Never another kind, never a delete, nothing listed as Linux's.
        assert_eq!(guard.check(&kind3, true), Err(EPERM));
        assert_eq!(guard.check(&a, false), Err(EPERM));
        assert!(listed(&bytes).is_empty());
        // It does not use up the boot's one window.
        guard.boot_policy = || false;
        let used = guard.boot_policy_rewrites;
        assert_eq!(used, 3);
        guard.window = || Some(Rewrite::KeybagCreate);
        assert_eq!(guard.check(&b, true), Ok(()));
        assert_eq!(guard.take_save_previous(), Some(Rewrite::KeybagCreate));
        Ok(())
    }

    #[test]
    fn boot_policy_rewrites_are_capped_per_boot() -> Result<()> {
        let bytes = RefCell::new(KVec::new());
        let a = session(1);
        let mut guard = Guard::with_file(1, keys(&[a])?, Ok(mem(&bytes)));
        guard.boot_policy = || true;
        for _ in 0..MAX_BOOT_POLICY_REWRITES {
            assert_eq!(guard.check(&a, true), Ok(()));
            assert_eq!(guard.take_save_previous(), Some(Rewrite::BootPolicy));
        }
        assert_eq!(guard.check(&a, true), Err(EPERM));
        // Past the cap, a rewrite in a boot-policy window does not fall
        // through to the boot's one window either.
        guard.window = || Some(Rewrite::PolicyChange);
        assert_eq!(guard.check(&a, true), Err(EPERM));
        guard.boot_policy = || false;
        assert_eq!(guard.check(&a, true), Ok(()));
        assert_eq!(guard.take_save_previous(), Some(Rewrite::PolicyChange));
        Ok(())
    }

    #[test]
    fn level_2_keeps_the_roots_in_the_create_window() -> Result<()> {
        let bytes = RefCell::new(KVec::new());
        let mut guard = Guard::with_file(2, keys(&[session(1)])?, Ok(mem(&bytes)));
        guard.window = || Some(Rewrite::KeybagCreate);
        assert_eq!(guard.check(&Key::root(1), true), Err(EPERM));
        assert_eq!(guard.check(&Key::root(2), true), Err(EPERM));
        assert_eq!(guard.take_save_previous(), None);
        Ok(())
    }

    #[test]
    fn an_allowance_is_used_before_the_create_window() -> Result<()> {
        let bytes = RefCell::new(KVec::new());
        let (named, other) = (session(1), session(2));
        let mut guard = Guard::with_file(1, keys(&[named, other])?, Ok(mem(&bytes)));
        guard.allowance = Some(Allowance::Record(named));
        guard.window = || Some(Rewrite::KeybagCreate);
        assert_eq!(guard.check(&named, true), Ok(()));
        assert_eq!(guard.take_save_previous(), Some(Rewrite::PolicyChange));
        // The window still has its one rewrite.
        assert_eq!(guard.check(&other, true), Ok(()));
        assert_eq!(guard.take_save_previous(), Some(Rewrite::KeybagCreate));
        Ok(())
    }

    #[test]
    fn the_list_length_is_kept_from_load() -> Result<()> {
        let first = session(4);
        let mut list = list_of(&[first])?;
        // A torn tail is not an entry yet.
        list.extend_from_slice(&encode(&session(5))[..10], GFP_KERNEL)?;
        let bytes = RefCell::new(list);
        let mut guard = Guard::with_file(1, keys(&[first])?, Ok(mem(&bytes)));
        assert_eq!(guard.listed_at_load(), Some(1));
        assert_eq!(guard.listed_now(), Some(1));
        assert_eq!(guard.check(&session(6), true), Ok(()));
        assert_eq!(guard.listed_at_load(), Some(1));
        assert_eq!(guard.listed_now(), Some(2));
        let unlisted = Guard::<MemFile<'_>>::with_file(1, KVec::new(), Err(ENOENT));
        assert_eq!(unlisted.listed_at_load(), None);
        assert_eq!(unlisted.listed_now(), None);
        Ok(())
    }

    #[test]
    fn a_create_that_listed_nothing_may_be_sent_again() {
        // The list did not grow since the intent: the enclave kept nothing.
        assert!(may_retry_create(Unfinished::Guarded(0), Some(0)));
        assert!(may_retry_create(Unfinished::Guarded(3), Some(3)));
        // It did: a record of that create may exist.
        assert!(!may_retry_create(Unfinished::Guarded(3), Some(4)));
        // A list shorter than at the intent was rolled back or replaced.
        assert!(!may_retry_create(Unfinished::Guarded(3), Some(2)));
        // No guard, or no list, now: nothing proves it.
        assert!(!may_retry_create(Unfinished::Guarded(3), None));
        assert!(!may_retry_create(Unfinished::Unmarked, None));
        // Sent without a guard: the enclave's records were never listed.
        assert!(!may_retry_create(Unfinished::Unguarded, Some(0)));
        assert!(!may_retry_create(Unfinished::Unguarded, None));
    }

    #[test]
    fn an_older_intent_may_be_sent_again_only_with_an_empty_list() {
        // A create the guard refused before intents recorded the list.
        assert!(may_retry_create(Unfinished::Unmarked, Some(0)));
        assert!(!may_retry_create(Unfinished::Unmarked, Some(1)));
    }

    #[test]
    fn first_setup_allows_three_read_kind_4_rewrites_only() -> Result<()> {
        // Models J313 (M1, 13.5 sepOS) first Touch ID setup: three pre-Linux
        // kind-4 lockers read after probe (two rewritten during COPY_KEYBAG,
        // one during first activation), plus an unread locker and a 4th read
        // locker that must both be refused.
        let bytes = RefCell::new(KVec::new());
        let (a, b, c, d, unread) = (session(1), session(2), session(3), session(4), session(5));
        let kind3 = Key::new(3, [6; 16]);
        let new = session(9);
        let mut guard = Guard::with_file(
            1,
            keys(&[a, b, c, d, unread, kind3])?,
            Ok(mem(&bytes)),
        );
        guard.note_read(&a);
        guard.note_read(&b);
        guard.note_read(&c);
        guard.note_read(&d);
        guard.note_read(&kind3);
        guard.window = || Some(Rewrite::KeybagSetup);

        // Never unread, never non-kind-4, never delete.
        assert_eq!(guard.check(&unread, true), Err(EPERM));
        assert_eq!(guard.check(&kind3, true), Err(EPERM));
        assert_eq!(guard.check(&a, false), Err(EPERM));

        // New records adopt normally and do not consume the setup budget.
        assert_eq!(guard.check(&new, true), Ok(()));
        assert_eq!(guard.take_save_previous(), None);

        // Up to three read pre-Linux kind-4 lockers are allowed, saving
        // previous values and adopting none of them.
        for locker in [a, b, c] {
            assert_eq!(guard.check(&locker, true), Ok(()));
            assert_eq!(guard.take_save_previous(), Some(Rewrite::KeybagSetup));
        }

        // A 4th rewrite (even of a read locker) and any later PolicyChange are refused.
        assert_eq!(guard.check(&d, true), Err(EPERM));
        guard.window = || Some(Rewrite::PolicyChange);
        assert_eq!(guard.check(&d, true), Err(EPERM));
        assert_eq!(listed(&bytes).as_slice(), &[Some(new)]);
        Ok(())
    }

    #[test]
    fn create_rewrite_counts_against_setup_budget() -> Result<()> {
        let bytes = RefCell::new(KVec::new());
        let (k1, k2, k3, k4) = (session(1), session(2), session(3), session(4));
        let mut guard = Guard::with_file(1, keys(&[k1, k2, k3, k4])?, Ok(mem(&bytes)));
        guard.note_read(&k2);
        guard.note_read(&k3);
        guard.note_read(&k4);

        // CREATE_KEYBAG rewrite uses 1 of the 3 total setup rewrites.
        guard.window = || Some(Rewrite::KeybagCreate);
        assert_eq!(guard.check(&k1, true), Ok(()));
        assert_eq!(guard.take_save_previous(), Some(Rewrite::KeybagCreate));

        // COPY_KEYBAG / first activation gets only the remaining 2.
        guard.window = || Some(Rewrite::KeybagSetup);
        assert_eq!(guard.check(&k2, true), Ok(()));
        assert_eq!(guard.take_save_previous(), Some(Rewrite::KeybagSetup));
        assert_eq!(guard.check(&k3, true), Ok(()));
        assert_eq!(guard.take_save_previous(), Some(Rewrite::KeybagSetup));
        assert_eq!(guard.check(&k4, true), Err(EPERM));
        Ok(())
    }

    #[test]
    fn setup_window_arms_first_activation_once_and_closes() {
        WINDOW_STARTED.store(false, Relaxed);
        WINDOW_OPEN.store(0, Relaxed);
        SETUP_AWAITING_ACTIVATION.store(false, Relaxed);

        // Failed provisioning without arm_first_activation() leaves activation closed.
        {
            let mut w = KeybagSetupWindow::open().unwrap();
            assert_eq!(open_window(), Some(Rewrite::KeybagCreate));
            w.enter_copy_phase();
            assert_eq!(open_window(), Some(Rewrite::KeybagSetup));
        }
        assert_eq!(open_window(), None);
        {
            let _act = FirstActivationWindow::enter();
            assert_eq!(open_window(), None);
        }

        // Successful provisioning arms first activation once, closed in between
        // and permanently closed once first activation finishes.
        WINDOW_STARTED.store(false, Relaxed);
        {
            let mut w = KeybagSetupWindow::open().unwrap();
            w.enter_copy_phase();
            w.arm_first_activation();
        }
        assert_eq!(open_window(), None);
        {
            let _act = FirstActivationWindow::enter();
            assert_eq!(open_window(), Some(Rewrite::KeybagSetup));
            // Nested policy_window() during first activation is a pass-through.
            policy_window(|| assert_eq!(open_window(), Some(Rewrite::KeybagSetup)));
            assert_eq!(open_window(), Some(Rewrite::KeybagSetup));
        }
        assert_eq!(open_window(), None);
        // Second activation does not re-open the window.
        {
            let _act = FirstActivationWindow::enter();
            assert_eq!(open_window(), None);
        }

        WINDOW_STARTED.store(false, Relaxed);
        WINDOW_OPEN.store(0, Relaxed);
        SETUP_AWAITING_ACTIVATION.store(false, Relaxed);
    }

    #[test]
    fn initrd_reads_survive_reopen_into_setup_window() -> Result<()> {
        let bytes = RefCell::new(KVec::new());
        let (a, b, c, d, unread, gone) = (
            session(1),
            session(2),
            session(3),
            session(4),
            session(5),
            session(6),
        );
        let missing = session(7);

        // Initrd read-only store has no Guard yet, so delivered reads accumulate
        // in DeliveredReads (deduplicated and filtered to live keys).
        let mut initrd_reads = DeliveredReads::new();
        initrd_reads.record(&a, true);
        initrd_reads.record(&a, true);
        initrd_reads.record(&b, true);
        initrd_reads.record(&c, true);
        initrd_reads.record(&d, true);
        initrd_reads.record(&gone, true);
        initrd_reads.record(&missing, false);
        assert_eq!(initrd_reads.as_slice(), &[a, b, c, d, gone]);

        // finish_attach() transfers prior reads across the writable reopen and
        // replays them into the newly attached Guard.
        let prior = initrd_reads.take();
        assert!(initrd_reads.as_slice().is_empty());

        let reopened_live = [a, b, c, d, unread];
        let mut reopened_reads = DeliveredReads::new();
        for key in prior.as_slice() {
            reopened_reads.record(key, reopened_live.contains(key));
        }
        assert_eq!(reopened_reads.as_slice(), &[a, b, c, d]);

        let mut guard = Guard::with_file(
            1,
            keys(&reopened_live)?,
            Ok(mem(&bytes)),
        );
        guard.note_reads(reopened_reads.as_slice());
        guard.window = || Some(Rewrite::KeybagSetup);

        // Unread key and delete are still refused; the three initrd-read
        // lockers pass and the 4th hits the budget cap.
        assert_eq!(guard.check(&unread, true), Err(EPERM));
        assert_eq!(guard.check(&a, false), Err(EPERM));
        for locker in [a, b, c] {
            assert_eq!(guard.check(&locker, true), Ok(()));
            assert_eq!(guard.take_save_previous(), Some(Rewrite::KeybagSetup));
        }
        assert_eq!(guard.check(&d, true), Err(EPERM));
        assert!(listed(&bytes).is_empty());
        Ok(())
    }
}
