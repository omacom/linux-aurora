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
//!
//! A Mac that cold-boots its enclave (the M1 family) cannot stay inside the
//! one-boot windows alone: subsequent boots rewrite the same pre-Linux
//! SEP-xART lockers (kind 4) that the enclave reads at every attach. On a
//! MacBook Air M1 (J313), the first Touch ID setup rewrites three (two at
//! `COPY_KEYBAG` after the create and one during the first activation, after
//! its `LOAD_KEYBAG`); on a 14" or 16" M1 Pro/Max (J314s/J316s/J314c/J316c),
//! provisioning rewrites one. Without persistent pins those lockers would be
//! refused on later boots, which is why the M1 profiles default to no guard.
//! With `xart_guard=1 xart_guard_pins=1` the owner accepts only the measured
//! board-bounded allowance instead ([`Setup::PinOne`], [`Setup::PinJ313`], or
//! [`Setup::ExistingPins`] for J293; unqualified cold-boot boards stay
//! [`Setup::Refuse`]). A board with a nonzero provisioning allowance gets one
//! first-setup window, recorded in the list as spent (`cold setup spent`)
//! before it opens, closed as soon as `COPY_KEYBAG` returns (or on any failed
//! step / absent sensor), and followed on J313 only by a single-pin activation
//! window for that committed keybag UUID. Each existing locker the enclave
//! rewrites in it, provided the enclave read it since the store opened
//! (including reads replayed across `finish_attach`), is pinned in the list,
//! up to the board's limit (and never above [`MAX_PINS`]), once its previous
//! value is saved ([`PREVIOUS_PATH`]). On a later boot with the parameter set,
//! the enclave may rewrite a pinned locker once it has read it. A pinned
//! locker is never deleted and never listed as Linux's. On cold-boot boards
//! (`Setup != Windows`), upstream's per-boot `KeybagCreate` and `KeybagSetup`
//! windows never bypass the board-bounded pin rules, while `PolicyChange`,
//! `BootPolicy`, and explicit one-time allowances continue to apply. Without
//! `xart_guard_pins=1` (or on an unqualified board), a cold-boot Mac gets
//! [`Setup::Refuse`] and saved pins are not honoured.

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
    /// A cold-boot Mac's first Touch ID setup under `xart_guard_pins`, which
    /// pins the record.
    FirstSetupPin = 5,
}

impl Rewrite {
    fn from_raw(raw: u32) -> Option<Rewrite> {
        match raw {
            1 => Some(Rewrite::PolicyChange),
            2 => Some(Rewrite::KeybagCreate),
            3 => Some(Rewrite::BootPolicy),
            4 => Some(Rewrite::KeybagSetup),
            5 => Some(Rewrite::FirstSetupPin),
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
            Rewrite::FirstSetupPin => "for this install's first Touch ID setup",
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
/// Marks a list entry as a pinned locker's. It sits in the first of the three
/// bytes an owned entry keeps zero, so a kernel without pinning reads the
/// entry as unreadable and lists nothing by it.
const ENTRY_PINNED: u8 = 1;
/// A completion entry identifying the committed guarded keybag by UUID.
const ENTRY_SETUP_UUID: u8 = 2;
/// Maximum pins supported by the list format. Admission is board- and
/// operation-specific, and can be lower or zero.
const MAX_PINS: usize = 3;

/// What a platform's first Touch ID setup may do to SEP-xART lockers from
/// before Linux, beyond the per-boot windows.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Setup {
    /// Warm-attach Mac: uses the per-boot windows, never persistent pins.
    Windows,
    /// Cold-boot Mac without an opt-in board policy: no pin allowance.
    Refuse,
    /// J314s, J316s, J314c and J316c: one observed provisioning locker.
    PinOne,
    /// J313: two observed provisioning lockers and one in the first activation.
    PinJ313,
    /// J293 has a successful run but no measured count. Preserve existing
    /// pins under opt-in without enrolling any more.
    ExistingPins,
}

impl Setup {
    fn pin_limit(self) -> usize {
        match self {
            Self::PinOne => 1,
            Self::PinJ313 | Self::ExistingPins => MAX_PINS,
            Self::Windows | Self::Refuse => 0,
        }
    }

    fn provisioning_pins(self) -> usize {
        match self {
            Self::PinOne => 1,
            Self::PinJ313 => 2,
            _ => 0,
        }
    }
}

/// Select by the board in the root compatible list, not its shared SoC
/// profile. Unknown boards and other parameter values get no exception.
pub(crate) fn setup(cold: bool, pin: u8, machine_has: impl Fn(&[u8]) -> bool) -> Setup {
    if !cold {
        Setup::Windows
    } else if pin != 1 {
        Setup::Refuse
    } else if machine_has(b"apple,j313") {
        Setup::PinJ313
    } else if machine_has(b"apple,j314s")
        || machine_has(b"apple,j316s")
        || machine_has(b"apple,j314c")
        || machine_has(b"apple,j316c")
    {
        Setup::PinOne
    } else if machine_has(b"apple,j293") {
        Setup::ExistingPins
    } else {
        Setup::Refuse
    }
}

/// The only states that admit new shared lockers are Open and Activating.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum FirstSetup {
    /// Not open this boot, or shut.
    Closed,
    /// The creation/provisioning operation is running.
    Open,
    /// Provisioning has already used its allowance.
    Used,
    /// COPY_KEYBAG returned. Only a successful host keybag commit can arm activation.
    Copied,
    /// J313 completed provisioning this boot. No new locker may be pinned
    /// while waiting for someone to open the biometric device.
    AwaitingActivation,
    /// The driver is recovering and activating the provisioned J313 keybag.
    Activating,
}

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
    /// Unguarded writes are enabled, or a legacy guarded match succeeded this boot.
    Usable = 1,
    /// A guard runs and nothing says it refuses a match, but nothing says it
    /// allows one either.
    Unverified = 2,
    /// A match's write is refused, or known to be.
    Blocked = 3,
    /// A validated keybag and reusable pins (from a prior driver or a
    /// previously committed provisioning, e.g. after a Touch ID reset) exist.
    /// A live match must establish this boot's ability to save the result.
    Legacy = 4,
}

/// Evidence about the identity bag committed on the host.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) enum KeybagEvidence {
    #[default]
    Unknown,
    /// Reusable pins exist without matching this keybag's UUID (from a prior
    /// driver or a previously committed provisioning, e.g. after a Touch ID
    /// reset).
    Legacy,
    /// The guarded commit and the persisted bag have the same UUID.
    Committed,
}

/// What [`Matching`] is derived from.
#[derive(Clone, Copy, Debug)]
pub(crate) struct MatchFacts {
    /// The store opened with writes enabled.
    pub(crate) xart_writable: bool,
    /// The platform cold-boots its enclave.
    pub(crate) cold: bool,
    /// What the list establishes about the validated, persisted identity bag.
    pub(crate) keybag: KeybagEvidence,
    /// The guard's effective level and whether its list loaded, or `None`
    /// when no guard runs.
    pub(crate) guard: Option<(u8, bool)>,
}

impl MatchFacts {
    /// A match may rewrite existing session records. On a cold-boot Mac the
    /// initial diagnostic needs evidence for the persisted identity. A
    /// successful guarded commit establishes its origin. Reusable pins from an
    /// earlier driver or previously committed provisioning (e.g. after a Touch
    /// ID reset) can instead qualify for an actual verification of restored
    /// fingers.
    /// The sysfs read gives any later refusal precedence over this base state.
    pub(crate) fn matching(&self) -> Matching {
        match self.guard {
            _ if !self.xart_writable => Matching::Blocked,
            None => Matching::Usable,
            Some((_, false)) => Matching::Blocked,
            Some(_) if self.cold => match self.keybag {
                KeybagEvidence::Committed => Matching::Unverified,
                KeybagEvidence::Legacy => Matching::Legacy,
                KeybagEvidence::Unknown => Matching::Blocked,
            },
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
    match parse(magic, entry)? {
        (kind @ 3..=4, [0, 0, 0], uuid) => Some(Key::new(kind, uuid)),
        _ => None,
    }
}

/// The kind, the three bytes after it and the session id of a whole entry
/// with `magic`, canonical zero padding and a good CRC; `None` for a torn or
/// foreign one.
fn parse(magic: &[u8; 4], entry: &[u8]) -> Option<(u8, [u8; 3], [u8; 16])> {
    if entry.len() != ENTRY_SIZE || &entry[..4] != magic || entry[28..] != [0; 4] {
        return None;
    }
    let crc = u32::from_le_bytes([entry[24], entry[25], entry[26], entry[27]]);
    if crc != crc32_ieee(&entry[..24]) {
        return None;
    }
    let mut uuid = [0u8; 16];
    uuid.copy_from_slice(&entry[8..24]);
    Some((entry[4], [entry[5], entry[6], entry[7]], uuid))
}

fn with_flag(mut entry: [u8; ENTRY_SIZE], flag: u8) -> [u8; ENTRY_SIZE] {
    entry[5] = flag;
    let crc = crc32_ieee(&entry[..24]);
    entry[24..28].copy_from_slice(&crc.to_le_bytes());
    entry
}

fn entry_bytes(kind: u8, uuid: &[u8; 16]) -> [u8; ENTRY_SIZE] {
    let mut entry = [0u8; ENTRY_SIZE];
    entry[..4].copy_from_slice(ENTRY_MAGIC);
    entry[4] = kind;
    entry[8..24].copy_from_slice(uuid);
    let crc = crc32_ieee(&entry[..24]);
    entry[24..28].copy_from_slice(&crc.to_le_bytes());
    entry
}

/// A tagged entry is never decoded as Linux ownership, including by older drivers.
fn tagged_entry(kind: u8, role: u8, uuid: &[u8; 16]) -> [u8; ENTRY_SIZE] {
    with_flag(entry_bytes(kind, uuid), role)
}

/// The entry that records an earlier driver's first-setup window as used.
pub(crate) fn setup_consumed() -> [u8; ENTRY_SIZE] {
    entry_bytes(0, b"first setup used")
}

/// Distinguish a new cold provisioning attempt from the previous driver's
/// spent marker. An interrupted new attempt must never be mistaken for a
/// legacy installation, even if provisioning had already pinned a locker.
fn cold_setup_consumed() -> [u8; ENTRY_SIZE] {
    entry_bytes(0, b"cold setup spent")
}

/// Encodes the entry that pins `key`, a SEP-xART locker from before Linux.
/// [`decode`] reads it as no record, so it lists nothing as Linux's.
pub(crate) fn encode_pin(key: &Key) -> [u8; ENTRY_SIZE] {
    tagged_entry(key.kind, ENTRY_PINNED, &key.uuid)
}

/// Appended after the guarded keybag is committed on disk. Older drivers
/// still see a nonempty list and skip this entry.
fn committed_keybag(uuid: &[u8; 16]) -> [u8; ENTRY_SIZE] {
    tagged_entry(0, ENTRY_SETUP_UUID, uuid)
}

/// Decodes a pin entry; `None` for anything else, a pin of a record that is
/// not a SEP-xART locker included.
#[cfg(CONFIG_APPLE_SEP_KUNIT_TEST)]
fn decode_pin(entry: &[u8]) -> Option<Key> {
    match parse(ENTRY_MAGIC, entry)? {
        (POLICY_KIND, [ENTRY_PINNED, 0, 0], uuid) => Some(Key::new(POLICY_KIND, uuid)),
        _ => None,
    }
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

    pub(crate) fn is_empty(&self) -> bool {
        self.keys.is_empty()
    }

    pub(crate) fn as_slice(&self) -> &[Key] {
        &self.keys
    }

    pub(crate) fn take(&mut self) -> DeliveredReads {
        core::mem::replace(self, DeliveredReads::new())
    }

    /// Keeps only keys matching `keep` in place (zero allocation).
    pub(crate) fn retain(&mut self, mut keep: impl FnMut(&Key) -> bool) {
        self.keys.retain(|key| keep(key));
    }

    /// Appends unique keys from `other` into `self`, reserving the needed
    /// capacity first so allocation failure leaves both `self` and `other`
    /// intact. When `self` is empty, callers move `other` directly without
    /// allocating.
    pub(crate) fn try_extend_from(&mut self, other: &DeliveredReads) -> Result<()> {
        let extra = other
            .keys
            .iter()
            .filter(|key| !self.keys.contains(key))
            .count();
        if extra == 0 {
            return Ok(());
        }
        self.keys.reserve(extra, GFP_KERNEL)?;
        for key in other.as_slice() {
            if !self.keys.contains(key) {
                let _ = self.keys.push_within_capacity(*key);
            }
        }
        Ok(())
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
    /// What the install's first Touch ID setup may do on this platform.
    setup: Setup,
    first_setup: FirstSetup,
    /// UUID saved after the guarded keybag commit. A spent marker alone
    /// establishes no identity.
    setup_uuid: Option<[u8; 16]>,
    /// A complete older list starts with the original spent marker.
    legacy_setup: bool,
    /// The loaded list ended with a partial trailing entry.
    torn_tail: bool,
    /// Remember old pins even when their use is disabled, so an absent
    /// pinned locker cannot be adopted as a new Linux record.
    pinned: [Option<Key>; MAX_PINS],
    /// Rewrites of pinned lockers let through since probe.
    pinned_writes: usize,
    /// The locker the write just allowed pins, once its previous value is
    /// saved ([`Guard::commit_pin`]).
    pending_pin: Option<Key>,
}

impl Guard {
    /// Opens Linux's list in the host file and records which keys `existing`
    /// holds now, and takes this boot's one-time allowance if there is one.
    /// `setup` is the platform's first-setup rule. Never fails: a list that
    /// cannot be read protects every existing record.
    pub(crate) fn open(level: u8, existing: KVec<Key>, setup: Setup) -> Guard {
        let mut guard = Guard::with_setup_file(
            level,
            existing,
            // Only to create the list if absent; the handle closes here.
            StoreFile::open_host(OWNED_PATH).map(|_| HostListFile),
            setup,
        );
        guard.allowance = take_allowance();
        guard.report = true;
        guard
    }
}

impl<F: ListFile> Guard<F> {
    /// As [`Guard::open`], with the list in `file` and default [`Setup::Windows`].
    #[cfg(CONFIG_APPLE_SEP_KUNIT_TEST)]
    pub(crate) fn with_file(level: u8, existing: KVec<Key>, file: Result<F>) -> Guard<F> {
        Guard::with_setup_file(level, existing, file, Setup::Windows)
    }

    fn with_setup_file(
        level: u8,
        existing: KVec<Key>,
        file: Result<F>,
        setup: Setup,
    ) -> Guard<F> {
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
            setup,
            first_setup: FirstSetup::Closed,
            setup_uuid: None,
            legacy_setup: false,
            torn_tail: false,
            pinned: [None; MAX_PINS],
            pinned_writes: 0,
            pending_pin: None,
        };
        // A list created this boot (or by a crashed one) is only safe to adopt
        // into once its name is durable: fsync() of the file alone does not
        // guarantee that. If the directory cannot be flushed, the file is
        // dropped and nothing is adopted, as without a list.
        let file = file.and_then(|file| file.sync_parent().map(|()| file));
        match file {
            Ok(file) => {
                if let Err(e) = guard.load(&file) {
                    // Nothing a partial read parsed counts: no owned record,
                    // no pin and no used window from an unreadable list.
                    guard.owned = KVec::new();
                    guard.pinned = [None; MAX_PINS];
                    guard.setup_uuid = None;
                    guard.legacy_setup = false;
                    guard.torn_tail = false;
                    guard.end = 0;
                    guard.loaded_entries = 0;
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
        guard.announce_pin();
        guard
    }

    fn load(&mut self, file: &F) -> Result<()> {
        let size = file.size()?;
        let whole = (size as usize / ENTRY_SIZE).min(MAX_ENTRIES + 1);
        if whole > MAX_ENTRIES {
            return Err(EFBIG);
        }
        let mut consumed = false;
        let mut torn = 0usize;
        let mut entry = [0u8; ENTRY_SIZE];
        for i in 0..whole {
            file.read_exact((i * ENTRY_SIZE) as u64, &mut entry)?;
            match decode(&entry) {
                Some(key) if !self.owned.contains(&key) => self.owned.push(key, GFP_KERNEL)?,
                Some(_) => {}
                // Warm-attach Macs never use persistent pins; ignore unreadable
                // entries per-entry so one damaged entry does not drop Linux's
                // rest of the list. It still counts towards MAX_ENTRIES and
                // `loaded_entries`, so may_retry_create sees the list as it is.
                None if self.setup == Setup::Windows => torn += 1,
                None if i == 0 && entry == setup_consumed() => self.legacy_setup = true,
                None if i == 0 && entry == cold_setup_consumed() => consumed = true,
                None => match parse(ENTRY_MAGIC, &entry) {
                    Some((0, [ENTRY_SETUP_UUID, 0, 0], uuid)) if consumed => {
                        if self.setup_uuid.replace(uuid).is_some() {
                            return Err(EINVAL);
                        }
                    }
                    Some((POLICY_KIND, [ENTRY_PINNED, 0, 0], uuid)) => {
                        let key = Key::new(POLICY_KIND, uuid);
                        if !self.is_pinned(&key) {
                            // An omitted pin could be adopted if absent at probe.
                            if self.pin_count() == MAX_PINS {
                                return Err(EINVAL);
                            }
                            self.add_pin(key);
                        }
                    }
                    // A damaged complete entry could hide a pin on a cold-boot
                    // Mac. Trust neither later commits nor ownership without it.
                    _ => return Err(EINVAL),
                },
            }
        }
        if torn != 0 {
            pr_warn_ratelimited!("xART guard: ignored {} unreadable list entries\n", torn);
        }
        if size % ENTRY_SIZE as u64 != 0 {
            self.legacy_setup = false;
            self.torn_tail = true;
        }
        // Pin entries take precedence over owned entries in either order: if
        // an older/unpinned kernel also adopted a pinned UUID, drop it from
        // `owned` so it is never deleted, adopted, or rewritten unread.
        let pinned = self.pinned;
        self.owned
            .retain(|k| !pinned.iter().any(|pin| *pin == Some(*k)));
        // A short tail entry is overwritten by the next adoption.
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

    /// Whether the list loaded and holds no entry, torn ones included: what
    /// the first-setup window needs.
    fn list_empty(&self) -> bool {
        self.file
            .as_ref()
            .is_some_and(|file| file.size().is_ok_and(|size| size == 0))
    }

    /// Says what `xart_guard_pins` and the pinned lockers come to on this boot.
    fn announce_pin(&self) {
        if self.pins_enabled() {
            for key in self.pinned.iter().flatten() {
                pr_info_ratelimited!(
                    "xART guard: existing SEP-xART pin ({}) permits rewrites after a read this boot\n",
                    Id(&key.uuid)
                );
            }
            if self.list_empty() && self.setup.provisioning_pins() != 0 {
                pr_info_ratelimited!(
                    "xART guard: first provisioning may pin up to {} observed SEP-xART lockers on this board\n",
                    self.setup.provisioning_pins()
                );
            }
        } else if self.pinned[0].is_some() {
            pr_info_ratelimited!("xART guard: stored SEP-xART pins are protected on this boot\n");
        }
    }

    /// What a loader can rely on from the running guard. On J293 the opt-in
    /// only preserves a previously populated pin list.
    pub(crate) fn pins_enabled(&self) -> bool {
        self.level == 1
            && self.file.is_some()
            && self.setup.pin_limit() != 0
            && (self.setup != Setup::ExistingPins || self.pinned[0].is_some())
            && self.pin_count() <= self.setup.pin_limit()
    }

    /// Stop admitting new pins before the host validates or writes the bag.
    pub(crate) fn end_copy(&mut self) {
        if matches!(self.first_setup, FirstSetup::Open | FirstSetup::Used) {
            self.first_setup = FirstSetup::Copied;
        }
    }

    /// Called only after the host committed the keybag. A crash before this
    /// entry leaves the window spent and the diagnostic pessimistic.
    pub(crate) fn commit_keybag(&mut self, uuid: &[u8; 16], arm_activation: bool) -> Result<bool> {
        if self.first_setup != FirstSetup::Copied || !self.pins_enabled() {
            return Ok(false);
        }
        self.close_first_setup();
        self.append(&committed_keybag(uuid))?;
        self.setup_uuid = Some(*uuid);
        if arm_activation
            && self.setup == Setup::PinJ313
            && self.pin_count() == self.setup.provisioning_pins()
        {
            self.first_setup = FirstSetup::AwaitingActivation;
        }
        Ok(true)
    }

    pub(crate) fn begin_activation(&mut self, uuid: &[u8; 16]) {
        self.first_setup = if self.first_setup == FirstSetup::AwaitingActivation
            && self.keybag_evidence(uuid) == KeybagEvidence::Committed
        {
            FirstSetup::Activating
        } else {
            FirstSetup::Closed
        };
    }

    /// A caller must supply the UUID of a validated, committed host keybag.
    pub(crate) fn keybag_evidence(&self, uuid: &[u8; 16]) -> KeybagEvidence {
        if !self.pins_enabled() {
            KeybagEvidence::Unknown
        } else if self.setup_uuid.as_ref() == Some(uuid) {
            KeybagEvidence::Committed
        } else if !self.torn_tail
            && (self.legacy_setup || self.setup_uuid.is_some())
            && self.pinned[0].is_some()
        {
            KeybagEvidence::Legacy
        } else {
            KeybagEvidence::Unknown
        }
    }

    /// Diagnostic matching state to publish after provisioning a keybag when
    /// the first-setup window was not open (for example, on the first boot
    /// after `--reset-touchid` while the old guard list remains on disk).
    ///
    /// Returns `Some(Matching::Legacy)` only when `keybag_evidence(uuid)` is
    /// `Legacy`, leaving warm-attach, read-only, and interrupted-setup paths
    /// unchanged. Any guard refusal still takes precedence at sysfs readout.
    pub(crate) fn post_provision_matching(&self, uuid: &[u8; 16]) -> Option<Matching> {
        (self.keybag_evidence(uuid) == KeybagEvidence::Legacy).then_some(Matching::Legacy)
    }

    /// Opens the first-setup window, only on a qualified cold-boot board at
    /// level 1 with an empty loaded list. Recorded durably before opening so
    /// it opens at most once for this list whatever becomes of the keybag.
    pub(crate) fn open_first_setup(&mut self) -> Result<bool> {
        if self.level != 1 || self.setup.provisioning_pins() == 0 {
            return Ok(false);
        }
        let Some(file) = self.file.as_ref() else {
            return Ok(false);
        };
        // The file's length, not `end`: a torn first entry rounds `end` down
        // to 0 but is still an earlier setup. Propagate a size error so
        // provisioning aborts instead of proceeding without the pin window.
        if self.end != 0 || file.size()? != 0 {
            return Ok(false);
        }
        self.append(&cold_setup_consumed())?;
        self.first_setup = FirstSetup::Open;
        pr_info_ratelimited!(
            "xART guard: first provisioning window open (up to {} observed SEP-xART lockers)\n",
            self.setup.provisioning_pins()
        );
        Ok(true)
    }

    /// Closes the first-setup window, used or not.
    pub(crate) fn close_first_setup(&mut self) {
        self.first_setup = FirstSetup::Closed;
    }

    fn is_pinned(&self, key: &Key) -> bool {
        self.pinned.iter().any(|pin| *pin == Some(*key))
    }

    fn pin_count(&self) -> usize {
        self.pinned.iter().flatten().count()
    }

    fn add_pin(&mut self, key: Key) {
        if let Some(slot) = self.pinned.iter_mut().find(|pin| pin.is_none()) {
            *slot = Some(key);
        }
    }

    /// Whether a request the guard would refuse passes as the enclave's
    /// rewrite of one of this install's pinned lockers: under an active board
    /// pin policy at level 1, a rewrite (not a delete) of a locker the list
    /// pins, once the enclave has read it since the store opened.
    fn pinned_allows(&self, key: &Key, write: bool) -> bool {
        self.pins_enabled() && write && self.is_pinned(key) && self.was_read(key)
    }

    /// Whether the first-setup window pins a request the guard would refuse:
    /// a rewrite of a SEP-xART locker the enclave read since the store
    /// opened, during provisioning (`Open`) or J313 first activation
    /// (`Activating`), within the operation's pin allowance.
    fn first_setup_pins(&self, key: &Key, write: bool) -> bool {
        let limit = match self.first_setup {
            FirstSetup::Open => self.setup.provisioning_pins(),
            FirstSetup::Activating => self.setup.pin_limit(),
            _ => return false,
        };
        self.pins_enabled()
            && write
            && key.kind == POLICY_KIND
            && self.was_read(key)
            && !self.is_pinned(key)
            && self.pin_count() < limit
    }

    /// Advance the cursor only after the entry is durable. A failed write or
    /// sync is retried in the same slot; the file never exceeds the read limit.
    fn append(&mut self, entry: &[u8; ENTRY_SIZE]) -> Result<()> {
        let file = self.file.as_ref().ok_or(ENOENT)?;
        if self.end / ENTRY_SIZE as u64 >= MAX_ENTRIES as u64 {
            return Err(ENOSPC);
        }
        file.write_all(self.end, entry)?;
        file.sync()?;
        self.end += ENTRY_SIZE as u64;
        Ok(())
    }

    /// Records `key` as one of this install's pinned lockers, durably.
    fn pin(&mut self, key: &Key) -> Result<()> {
        if self.pin_count() >= self.setup.pin_limit() {
            return Err(ENOSPC);
        }
        self.append(&encode_pin(key))?;
        self.add_pin(*key);
        Ok(())
    }

    /// The write [`Guard::check`] just allowed has its previous value saved:
    /// pins the locker if the first-setup window allowed it, before the
    /// write lands. An error refuses the write.
    pub(crate) fn commit_pin(&mut self, key: &Key) -> Result<()> {
        if self.pending_pin.take() != Some(*key) {
            return Ok(());
        }
        if let Err(e) = self.pin(key) {
            self.report_refusal();
            self.refused += 1;
            pr_warn_ratelimited!(
                "xART guard: could not record SEP-xART locker {} as pinned ({:?}); refusing to rewrite it\n",
                Id(&key.uuid),
                e
            );
            return Err(EPERM);
        }
        if self.first_setup == FirstSetup::Activating {
            self.close_first_setup();
        } else if self.pin_count() >= self.setup.provisioning_pins() {
            self.first_setup = FirstSetup::Used;
        }
        pr_info_ratelimited!(
            "xART guard: pinned the existing SEP-xART locker {} the enclave rewrote during this install's first Touch ID setup ({} of {})\n",
            Id(&key.uuid),
            self.pin_count(),
            self.setup.pin_limit()
        );
        Ok(())
    }

    fn adopt(&mut self, key: &Key) -> Result<()> {
        // Reserve room for the in-memory key before writing, so an entry made
        // durable is always listed in memory as well: no allocation can fail
        // after a record is written.
        self.owned.reserve(1, GFP_KERNEL)?;
        self.append(&encode(key))?;
        self.owned.push_within_capacity(*key).map_err(|_| ENOMEM)
    }

    /// Records that the enclave read `key` after probe. Pre-Linux keys are
    /// bounded by `self.existed.len()`; under an active pin policy, saved
    /// pinned kind-4 lockers (even if absent at probe) are also remembered
    /// (bounded by [`MAX_PINS`]).
    pub(crate) fn note_read(&mut self, key: &Key) {
        let track_pinned =
            self.pins_enabled() && key.kind == POLICY_KIND && self.is_pinned(key);
        if (self.existed.contains(key) || track_pinned) && !self.read_keys.contains(key) {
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
        self.pending_pin = None;
        // A pinned locker is never treated as Linux-owned (never adopted,
        // never deleted, never rewritten unread), even when absent at probe or
        // when an unpinned kernel also wrote an owned entry for the same UUID.
        let verdict = if self.is_pinned(key) {
            Verdict::Refuse
        } else {
            decide(self.level, key, existed, owned)
        };
        match verdict {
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
            Verdict::Refuse if self.pinned_allows(key, write) => {
                self.pinned_writes += 1;
                if self.pinned_writes == 1 {
                    pr_info_ratelimited!(
                        "xART guard: allowed the enclave to rewrite this install's pinned SEP-xART locker {}\n",
                        Id(&key.uuid)
                    );
                }
                Ok(())
            }
            // Under xart_guard_pins the window passes only a locker the
            // enclave read since the store opened. The store saves its
            // previous value, then commit_pin() pins it, before the write.
            Verdict::Refuse if self.first_setup_pins(key, write) => {
                self.save_previous = Some(Rewrite::FirstSetupPin);
                self.pending_pin = Some(*key);
                Ok(())
            }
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
            self.explain_pin_refusal(key, write);
        }
        EPERM
    }

    /// Under an active pin policy, says whether a refused locker was read.
    fn explain_pin_refusal(&self, key: &Key, _write: bool) {
        if !self.pins_enabled() || key.kind != POLICY_KIND {
            return;
        }
        let read = self.was_read(key);
        pr_info_ratelimited!(
            "xART guard: the enclave {} locker {} since the store opened\n",
            if read { "read" } else { "had not read" },
            Id(&key.uuid)
        );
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
            Rewrite::PolicyChange => {
                if self.window_used || self.setup_rewrites >= MAX_KEYBAG_SETUP_REWRITES {
                    return None;
                }
                self.window_used = true;
                self.setup_rewrites += 1;
                Some(Rewrite::PolicyChange)
            }
            Rewrite::KeybagCreate => {
                // Cold-boot boards use board-bounded pins rather than the
                // warm-attach per-boot create/setup windows.
                if self.setup != Setup::Windows
                    || self.window_used
                    || self.setup_rewrites >= MAX_KEYBAG_SETUP_REWRITES
                {
                    return None;
                }
                self.window_used = true;
                self.setup_rewrites += 1;
                Some(Rewrite::KeybagCreate)
            }
            Rewrite::KeybagSetup => {
                if self.setup != Setup::Windows
                    || self.setup_rewrites >= MAX_KEYBAG_SETUP_REWRITES
                    || !self.was_read(key)
                {
                    return None;
                }
                self.window_used = true;
                self.setup_rewrites += 1;
                Some(Rewrite::KeybagSetup)
            }
            Rewrite::BootPolicy | Rewrite::FirstSetupPin => None,
        }
    }

    /// Why the write just allowed rewrites an existing record, if it does.
    pub(crate) fn take_save_previous(&mut self) -> Option<Rewrite> {
        self.save_previous.take()
    }

    /// The previous value could not be saved: the rewrite is refused after
    /// all.
    pub(crate) fn refuse_unsaved(&mut self, key: &Key, why: Rewrite, e: Error) {
        self.pending_pin = None;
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

    const BAG: [u8; 16] = [0x42; 16];

    fn session(byte: u8) -> Key {
        Key::new(4, [byte; 16])
    }

    fn facts(xart_writable: bool, cold: bool, guard: Option<(u8, bool)>) -> Matching {
        MatchFacts {
            xart_writable,
            cold,
            keybag: KeybagEvidence::Unknown,
            guard,
        }
        .matching()
    }

    fn facts_after_setup(xart_writable: bool, cold: bool, guard: Option<(u8, bool)>) -> Matching {
        MatchFacts {
            xart_writable,
            cold,
            keybag: KeybagEvidence::Committed,
            guard,
        }
        .matching()
    }

    #[test]
    fn matching_without_a_guard_is_usable() {
        assert_eq!(facts(true, false, None), Matching::Usable);
        assert_eq!(facts(true, true, None), Matching::Usable);
    }

    #[test]
    fn matching_under_a_listed_guard_is_unverified() {
        // An empty list is still "loaded", and does not make the setup
        // unguarded.
        assert_eq!(facts(true, false, Some((1, true))), Matching::Unverified);
        assert_eq!(facts(true, false, Some((2, true))), Matching::Unverified);
    }

    #[test]
    fn matching_on_a_cold_boot_mac_follows_its_setup() {
        assert_eq!(
            facts_after_setup(true, true, Some((1, true))),
            Matching::Unverified
        );
        assert_eq!(
            facts_after_setup(true, false, Some((1, true))),
            Matching::Unverified
        );
        assert_eq!(facts_after_setup(true, true, None), Matching::Usable);
        assert_eq!(
            facts_after_setup(true, true, Some((1, false))),
            Matching::Blocked
        );
        assert_eq!(facts_after_setup(false, true, None), Matching::Blocked);
    }

    #[test]
    fn matching_is_blocked_where_it_is_known_to_be() {
        // Cold-boot Mac without guarded commit or legacy evidence.
        assert_eq!(facts(true, true, Some((1, true))), Matching::Blocked);
        // No list: nothing that existed at probe is Linux's.
        assert_eq!(facts(true, false, Some((1, false))), Matching::Blocked);
        // xART read-only: no guard runs, and no write can land.
        assert_eq!(facts(false, false, None), Matching::Blocked);
        assert_eq!(facts(false, true, None), Matching::Blocked);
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
        /// Reads at or past this offset fail.
        read_from: Cell<Option<u64>>,
        /// Querying the list's size fails.
        size: Cell<bool>,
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
            if self.fails(|f| &f.size) {
                return Err(EIO);
            }
            Ok(self.0.borrow().len() as u64)
        }

        fn read_exact(&self, off: u64, buf: &mut [u8]) -> Result<()> {
            if self
                .1
                .is_some_and(|faults| faults.read_from.get().is_some_and(|from| off >= from))
            {
                return Err(EIO);
            }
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

    /// A cold-boot guard under `xart_guard_pins`, with the per-boot windows
    /// shut so that only the pins decide.
    fn pinning<'a>(
        level: u8,
        existing: &[Key],
        bytes: &'a RefCell<KVec<u8>>,
        setup: Setup,
    ) -> Result<Guard<MemFile<'a>>> {
        let mut guard = Guard::with_setup_file(level, keys(existing)?, Ok(mem(bytes)), setup);
        guard.window = || None;
        Ok(guard)
    }

    /// One enclave write as the store makes it: the guard's check, the
    /// previous value saved (here: assumed saved), then the pin.
    fn write<F: ListFile>(guard: &mut Guard<F>, key: &Key) -> Result<()> {
        guard.check(key, true)?;
        let _ = guard.take_save_previous();
        guard.commit_pin(key)
    }

    /// The lockers the list in `bytes` pins, entry by entry.
    fn pins(bytes: &RefCell<KVec<u8>>) -> KVec<Option<Key>> {
        let mut entries = KVec::new();
        for entry in bytes.borrow().chunks(ENTRY_SIZE) {
            if entries.push(decode_pin(entry), GFP_KERNEL).is_err() {
                break;
            }
        }
        entries
    }

    #[test]
    fn the_setup_rule_requires_a_qualified_board_and_explicit_opt_in() {
        let select = |cold, pin, board: &[u8]| setup(cold, pin, |compatible| compatible == board);
        assert_eq!(select(false, 0, b"apple,j313"), Setup::Windows);
        assert_eq!(select(false, 1, b"apple,j313"), Setup::Windows);
        assert_eq!(select(true, 0, b"apple,j313"), Setup::Refuse);
        assert_eq!(select(true, 2, b"apple,j313"), Setup::Refuse);
        assert_eq!(select(true, 1, b"apple,j313"), Setup::PinJ313);
        for board in [b"apple,j314s", b"apple,j316s", b"apple,j314c", b"apple,j316c"] {
            assert_eq!(select(true, 1, board), Setup::PinOne);
        }
        assert_eq!(select(true, 1, b"apple,j293"), Setup::ExistingPins);
        assert_eq!(select(true, 1, b"apple,t6001"), Setup::Refuse);
    }

    #[test]
    fn pin_entries_round_trip_and_list_no_record() {
        let locker = session(7);
        let pin = encode_pin(&locker);
        assert_eq!(decode_pin(&pin), Some(locker));
        // To the list of Linux's records, and to a kernel without pinning,
        // a pin is no entry at all, and neither are the window markers or
        // committed-keybag entry.
        assert_eq!(decode(&pin), None);
        assert_eq!(decode(&setup_consumed()), None);
        assert_eq!(decode(&cold_setup_consumed()), None);
        assert_eq!(decode(&committed_keybag(&BAG)), None);
        // Nor is any of them an allowance.
        assert_eq!(Allowance::decode(&pin), None);
        // An owned entry and the markers pin nothing.
        assert_eq!(decode_pin(&encode(&locker)), None);
        assert_eq!(decode_pin(&setup_consumed()), None);
        assert_eq!(decode_pin(&cold_setup_consumed()), None);
        // Nor does a damaged pin, a short one, or one of a USER-xART locker.
        let mut damaged = pin;
        damaged[9] ^= 1;
        assert_eq!(decode_pin(&damaged), None);
        assert_eq!(decode_pin(&pin[..31]), None);
        assert_eq!(decode_pin(&encode_pin(&Key::new(3, [7; 16]))), None);
    }

    #[test]
    fn a_cold_boot_mac_gets_no_first_setup_window_by_default() -> Result<()> {
        let bytes = RefCell::new(KVec::new());
        let locker = session(1);
        let mut guard = pinning(1, &[locker], &bytes, Setup::Refuse)?;
        guard.note_read(&locker);
        assert!(!guard.pins_enabled());
        assert_eq!(guard.open_first_setup(), Ok(false));
        assert_eq!(bytes.borrow().len(), 0);
        assert_eq!(write(&mut guard, &locker), Err(EPERM));
        assert_eq!(guard.keybag_evidence(&BAG), KeybagEvidence::Unknown);
        Ok(())
    }

    #[test]
    fn a_pinning_first_setup_pins_up_to_three_lockers_on_j313() -> Result<()> {
        let bytes = RefCell::new(KVec::new());
        let shared = session(1);
        let unread = session(2);
        let other = session(4);
        let third = session(5);
        let fourth = session(6);
        let user = Key::new(3, [3; 16]);
        let mut guard = pinning(
            1,
            &[shared, unread, other, third, fourth, user],
            &bytes,
            Setup::PinJ313,
        )?;
        guard.note_read(&shared);
        guard.note_read(&other);
        guard.note_read(&third);
        guard.note_read(&fourth);
        guard.note_read(&user);
        assert!(guard.pins_enabled());
        // Reading a locker allows nothing by itself.
        assert_eq!(write(&mut guard, &shared), Err(EPERM));
        assert_eq!(guard.open_first_setup(), Ok(true));
        // A locker the enclave never read, a delete and a USER-xART locker
        // stay refused and do not use the window.
        assert_eq!(write(&mut guard, &unread), Err(EPERM));
        assert_eq!(guard.check(&shared, false), Err(EPERM));
        assert_eq!(write(&mut guard, &user), Err(EPERM));
        assert_eq!(pins(&bytes)[..], [None]);
        // Provisioning admits at most two lockers on J313; the third stays
        // refused until commit + activation.
        assert_eq!(write(&mut guard, &shared), Ok(()));
        assert_eq!(write(&mut guard, &other), Ok(()));
        assert_eq!(write(&mut guard, &third), Err(EPERM));
        guard.end_copy();
        assert_eq!(guard.commit_keybag(&BAG, true), Ok(true));
        // No userspace open yet: other requests still cannot pin anything.
        assert_eq!(write(&mut guard, &third), Err(EPERM));
        guard.begin_activation(&BAG);
        assert_eq!(write(&mut guard, &third), Ok(()));
        assert_eq!(
            pins(&bytes)[..],
            [None, Some(shared), Some(other), None, Some(third)]
        );
        assert_eq!(listed(&bytes)[..], [None, None, None, None, None]);
        // A fourth read locker stays refused.
        assert_eq!(write(&mut guard, &fourth), Err(EPERM));
        // A record the setup adds is listed, as on any Mac.
        let created = session(9);
        assert_eq!(write(&mut guard, &created), Ok(()));
        assert_eq!(
            listed(&bytes)[..],
            [None, None, None, None, None, Some(created)]
        );
        guard.close_first_setup();
        // After the setup the pinned lockers stay writable, for a match's
        // rewrite, and are still never deleted.
        assert_eq!(write(&mut guard, &shared), Ok(()));
        assert_eq!(write(&mut guard, &shared), Ok(()));
        assert_eq!(guard.pinned_writes, 2);
        assert_eq!(guard.check(&shared, false), Err(EPERM));
        assert_eq!(write(&mut guard, &other), Ok(()));
        assert_eq!(write(&mut guard, &third), Ok(()));
        assert_eq!(write(&mut guard, &fourth), Err(EPERM));
        assert_eq!(write(&mut guard, &created), Ok(()));
        assert_eq!(guard.refused, 9);
        assert_eq!(guard.keybag_evidence(&BAG), KeybagEvidence::Committed);
        // None of that added to the list.
        assert_eq!(pins(&bytes).len(), 6);
        Ok(())
    }

    #[test]
    fn a_pin_is_written_only_after_the_previous_value_is_saved() -> Result<()> {
        let bytes = RefCell::new(KVec::new());
        let locker = session(1);
        let mut guard = pinning(1, &[locker], &bytes, Setup::PinOne)?;
        guard.note_read(&locker);
        assert_eq!(guard.open_first_setup(), Ok(true));
        assert_eq!(guard.check(&locker, true), Ok(()));
        // The store is told to save the previous value; nothing is pinned yet.
        assert_eq!(guard.take_save_previous(), Some(Rewrite::FirstSetupPin));
        assert_eq!(pins(&bytes)[..], [None]);
        // Saving it failed: the rewrite is refused and nothing is pinned.
        guard.refuse_unsaved(&locker, Rewrite::FirstSetupPin, EIO);
        assert_eq!(guard.commit_pin(&locker), Ok(()));
        assert_eq!(pins(&bytes)[..], [None]);
        // Next time it is saved, then pinned.
        assert_eq!(write(&mut guard, &locker), Ok(()));
        assert_eq!(pins(&bytes)[..], [None, Some(locker)]);
        // A pinned locker's later rewrites save nothing.
        assert_eq!(guard.check(&locker, true), Ok(()));
        assert_eq!(guard.take_save_previous(), None);
        Ok(())
    }

    #[test]
    fn a_pinning_window_passes_a_locker_only_once_it_is_read() -> Result<()> {
        let bytes = RefCell::new(KVec::new());
        let locker = session(1);
        let mut guard = pinning(1, &[locker], &bytes, Setup::PinOne)?;
        assert_eq!(guard.open_first_setup(), Ok(true));
        assert_eq!(write(&mut guard, &locker), Err(EPERM));
        // Read during the create, it passes: the refusal left the window open.
        guard.note_read(&locker);
        assert_eq!(write(&mut guard, &locker), Ok(()));
        assert_eq!(guard.pinned[0], Some(locker));
        Ok(())
    }

    #[test]
    fn the_pin_survives_a_reboot_and_needs_the_parameter() -> Result<()> {
        let bytes = RefCell::new(KVec::new());
        let shared = session(1);
        let other = session(2);
        let mut guard = pinning(1, &[shared, other], &bytes, Setup::PinOne)?;
        guard.note_read(&shared);
        assert_eq!(guard.open_first_setup(), Ok(true));
        assert_eq!(write(&mut guard, &shared), Ok(()));
        guard.end_copy();
        assert_eq!(guard.commit_keybag(&BAG, true), Ok(true));
        guard.close_first_setup();
        drop(guard);

        // The next boot, with the parameter: the pin holds once the enclave
        // has read the locker, and the window does not open again.
        let mut guard = pinning(1, &[shared, other], &bytes, Setup::PinOne)?;
        assert_eq!(guard.pinned[0], Some(shared));
        assert_eq!(guard.keybag_evidence(&BAG), KeybagEvidence::Committed);
        assert_eq!(guard.open_first_setup(), Ok(false));
        assert_eq!(write(&mut guard, &shared), Err(EPERM));
        guard.note_read(&shared);
        guard.note_read(&other);
        assert_eq!(write(&mut guard, &shared), Ok(()));
        assert_eq!(write(&mut guard, &other), Err(EPERM));
        drop(guard);

        // Without the parameter the pin is not honoured, even once read.
        let mut guard = pinning(1, &[shared, other], &bytes, Setup::Refuse)?;
        guard.note_read(&shared);
        assert_eq!(write(&mut guard, &shared), Err(EPERM));
        assert_eq!(guard.keybag_evidence(&BAG), KeybagEvidence::Unknown);
        drop(guard);

        // Nor at level 2, which refuses the shared roots as well.
        let mut guard = pinning(2, &[shared, other], &bytes, Setup::PinOne)?;
        guard.note_read(&shared);
        assert_eq!(write(&mut guard, &shared), Err(EPERM));
        Ok(())
    }

    #[test]
    fn a_pin_that_cannot_be_recorded_refuses_the_rewrite() -> Result<()> {
        let bytes = RefCell::new(KVec::new());
        let faults = Faults::default();
        let locker = session(1);
        let mut guard =
            Guard::with_setup_file(1, keys(&[locker])?, Ok(faulty(&bytes, &faults)), Setup::PinOne);
        guard.window = || None;
        guard.note_read(&locker);
        assert_eq!(guard.open_first_setup(), Ok(true));
        faults.sync.set(true);
        // The flush fails: the rewrite is refused and nothing is pinned.
        assert_eq!(write(&mut guard, &locker), Err(EPERM));
        assert_eq!(guard.pinned[0], None);
        faults.sync.set(false);
        // The window is still open, and the same slot takes the pin.
        assert_eq!(write(&mut guard, &locker), Ok(()));
        assert_eq!(pins(&bytes)[..], [None, Some(locker)]);
        Ok(())
    }

    #[test]
    fn a_shut_first_setup_window_pins_nothing() -> Result<()> {
        let bytes = RefCell::new(KVec::new());
        let (locker, other) = (session(1), session(2));
        let mut guard = pinning(1, &[locker, other], &bytes, Setup::PinJ313)?;
        guard.note_read(&locker);
        guard.note_read(&other);
        assert_eq!(guard.open_first_setup(), Ok(true));
        assert_eq!(write(&mut guard, &locker), Ok(()));
        // A failed provisioning step, or the first activation's return.
        guard.close_first_setup();
        assert_eq!(write(&mut guard, &other), Err(EPERM));
        assert_eq!(pins(&bytes)[..], [None, Some(locker)]);
        // The window opens once per install, not once per boot.
        assert_eq!(guard.open_first_setup(), Ok(false));
        Ok(())
    }

    #[test]
    fn the_first_setup_window_needs_level_1_and_an_empty_loaded_list() -> Result<()> {
        // Level 2.
        let bytes = RefCell::new(KVec::new());
        let mut guard = pinning(2, &[], &bytes, Setup::PinOne)?;
        assert_eq!(guard.open_first_setup(), Ok(false));
        assert!(bytes.borrow().is_empty());
        // A list holding anything, a torn entry included.
        let torn = RefCell::new(KVec::new());
        torn.borrow_mut()
            .extend_from_slice(&encode(&session(3))[..10], GFP_KERNEL)?;
        let mut guard = pinning(1, &[], &torn, Setup::PinOne)?;
        assert_eq!(guard.open_first_setup(), Ok(false));
        let owned = RefCell::new(list_of(&[session(3)])?);
        let mut guard = pinning(1, &[session(3)], &owned, Setup::PinOne)?;
        assert_eq!(guard.open_first_setup(), Ok(false));
        // No list.
        let mut guard =
            Guard::<MemFile<'_>>::with_setup_file(1, KVec::new(), Err(ENOENT), Setup::PinOne);
        assert_eq!(guard.open_first_setup(), Ok(false));
        // A marker that cannot be made durable keeps it shut.
        let unsynced = RefCell::new(KVec::new());
        let faults = Faults::default();
        let mut guard =
            Guard::with_setup_file(1, KVec::new(), Ok(faulty(&unsynced, &faults)), Setup::PinOne);
        faults.sync.set(true);
        assert_eq!(guard.open_first_setup(), Err(EIO));
        assert_eq!(guard.first_setup, FirstSetup::Closed);
        // A list-size error after load propagates instead of returning Ok(false).
        faults.sync.set(false);
        faults.size.set(true);
        assert_eq!(guard.open_first_setup(), Err(EIO));
        assert_eq!(guard.first_setup, FirstSetup::Closed);
        Ok(())
    }

    #[test]
    fn keybag_create_and_setup_windows_do_not_bypass_board_pin_cap() -> Result<()> {
        // On a PinOne board (J314s/J316s/J314c/J316c), neither KeybagCreate
        // nor KeybagSetup lets unread or over-budget lockers through.
        let bytes = RefCell::new(KVec::new());
        let (a, b, unread) = (session(1), session(2), session(3));
        let mut guard = pinning(1, &[a, b, unread], &bytes, Setup::PinOne)?;
        guard.note_read(&a);
        guard.note_read(&b);
        guard.window = || Some(Rewrite::KeybagCreate);
        assert_eq!(guard.open_first_setup(), Ok(true));
        // Unread stays refused even while KeybagCreate is open.
        assert_eq!(write(&mut guard, &unread), Err(EPERM));
        // First read locker pins cleanly.
        assert_eq!(guard.check(&a, true), Ok(()));
        assert_eq!(guard.take_save_previous(), Some(Rewrite::FirstSetupPin));
        assert_eq!(guard.commit_pin(&a), Ok(()));
        // Second read locker is refused under both KeybagCreate and KeybagSetup.
        assert_eq!(write(&mut guard, &b), Err(EPERM));
        guard.window = || Some(Rewrite::KeybagSetup);
        assert_eq!(write(&mut guard, &b), Err(EPERM));
        assert_eq!(pins(&bytes)[..], [None, Some(a)]);
        drop(guard);

        // On a later boot with a spent pinning window, KeybagSetup still does
        // not bypass the closed pinning window.
        let mut partial = KVec::new();
        partial.extend_from_slice(&cold_setup_consumed(), GFP_KERNEL)?;
        partial.extend_from_slice(&encode_pin(&a), GFP_KERNEL)?;
        let partial_bytes = RefCell::new(partial);
        let mut guard = pinning(1, &[a, b], &partial_bytes, Setup::PinJ313)?;
        guard.window = || Some(Rewrite::KeybagSetup);
        guard.note_read(&a);
        guard.note_read(&b);
        assert_eq!(guard.open_first_setup(), Ok(false));
        assert_eq!(write(&mut guard, &a), Ok(()));
        assert_eq!(write(&mut guard, &b), Err(EPERM));
        Ok(())
    }

    #[test]
    fn a_list_that_fails_partway_counts_for_nothing() -> Result<()> {
        let pinned = session(1);
        let owned = session(2);
        let other = session(3);
        let mut list = KVec::new();
        list.extend_from_slice(&setup_consumed(), GFP_KERNEL)?;
        list.extend_from_slice(&encode_pin(&pinned), GFP_KERNEL)?;
        list.extend_from_slice(&encode(&owned), GFP_KERNEL)?;
        list.extend_from_slice(&encode(&other), GFP_KERNEL)?;
        let bytes = RefCell::new(list);
        let faults = Faults::default();
        faults.read_from.set(Some((3 * ENTRY_SIZE) as u64));
        let mut guard = Guard::with_setup_file(
            1,
            keys(&[pinned, owned, other])?,
            Ok(faulty(&bytes, &faults)),
            Setup::PinOne,
        );
        guard.window = || None;
        guard.note_read(&pinned);
        assert!(!guard.list_loaded());
        assert_eq!(write(&mut guard, &pinned), Err(EPERM));
        assert_eq!(write(&mut guard, &owned), Err(EPERM));
        assert_eq!(guard.keybag_evidence(&BAG), KeybagEvidence::Unknown);
        assert_eq!(guard.listed_at_load(), None);
        assert_eq!(guard.open_first_setup(), Ok(false));
        Ok(())
    }

    #[test]
    fn a_damaged_pin_invalidates_the_following_keybag_commit() -> Result<()> {
        let locker = session(1);
        for offset in [24usize, 28, 31] {
            let mut pin = encode_pin(&locker);
            pin[offset] ^= 1;
            let mut list = KVec::new();
            list.extend_from_slice(&cold_setup_consumed(), GFP_KERNEL)?;
            list.extend_from_slice(&pin, GFP_KERNEL)?;
            list.extend_from_slice(&committed_keybag(&BAG), GFP_KERNEL)?;
            let bytes = RefCell::new(list);
            let mut guard = pinning(1, &[], &bytes, Setup::PinOne)?;
            assert_eq!(guard.keybag_evidence(&BAG), KeybagEvidence::Unknown);
            assert!(!guard.list_loaded());
            assert!(guard.check(&locker, true).is_err());
            assert_eq!(bytes.borrow().len(), 3 * ENTRY_SIZE);
        }
        // Damaged CRC or non-zero reserved padding in owned or completion entries also fails closed.
        for bad_entry in [encode(&session(2)), committed_keybag(&BAG)] {
            for offset in [24usize, 28, 31] {
                let mut bad = bad_entry;
                bad[offset] ^= 1;
                let mut list = KVec::new();
                list.extend_from_slice(&cold_setup_consumed(), GFP_KERNEL)?;
                list.extend_from_slice(&bad, GFP_KERNEL)?;
                let bytes = RefCell::new(list);
                let guard = pinning(1, &[], &bytes, Setup::PinOne)?;
                assert!(!guard.list_loaded());
                assert_eq!(guard.keybag_evidence(&BAG), KeybagEvidence::Unknown);
            }
        }
        Ok(())
    }

    #[test]
    fn a_saved_pin_absent_at_probe_is_never_adopted() -> Result<()> {
        let pinned = session(1);
        let mut list = KVec::new();
        list.extend_from_slice(&setup_consumed(), GFP_KERNEL)?;
        list.extend_from_slice(&encode_pin(&pinned), GFP_KERNEL)?;
        let bytes = RefCell::new(list);
        let mut guard = pinning(1, &[], &bytes, Setup::PinOne)?;
        assert_eq!(write(&mut guard, &pinned), Err(EPERM));
        assert_eq!(guard.check(&pinned, false), Err(EPERM));
        assert!(guard.owned.is_empty());
        assert_eq!(listed(&bytes)[..], [None, None]);
        // Recreated and read, it may be rewritten as the pinned locker, but it
        // is still never listed as Linux's or deleted.
        guard.note_read(&pinned);
        assert_eq!(write(&mut guard, &pinned), Ok(()));
        assert_eq!(guard.check(&pinned, false), Err(EPERM));
        assert!(guard.owned.is_empty());
        assert_eq!(listed(&bytes)[..], [None, None]);
        // A new record that is not pinned is still adopted.
        let created = session(9);
        assert_eq!(write(&mut guard, &created), Ok(()));
        assert_eq!(listed(&bytes)[..], [None, None, Some(created)]);
        Ok(())
    }

    #[test]
    fn an_unrepresentable_pin_list_fails_closed_even_for_absent_records() -> Result<()> {
        let mut list = KVec::new();
        list.extend_from_slice(&setup_consumed(), GFP_KERNEL)?;
        for byte in 1..=4 {
            list.extend_from_slice(&encode_pin(&session(byte)), GFP_KERNEL)?;
        }
        let bytes = RefCell::new(list);
        let mut guard = pinning(1, &[], &bytes, Setup::PinJ313)?;
        assert!(!guard.list_loaded());
        assert!(!guard.pins_enabled());
        assert!(guard.check(&session(4), true).is_err());
        Ok(())
    }

    #[test]
    fn legacy_j293_pins_survive_without_a_new_admission_window() -> Result<()> {
        let empty = RefCell::new(KVec::new());
        let mut fresh = pinning(1, &[], &empty, Setup::ExistingPins)?;
        assert_eq!(fresh.open_first_setup(), Ok(false));
        assert!(!fresh.pins_enabled());
        let pinned = session(1);
        let other = session(2);
        let mut list = KVec::new();
        list.extend_from_slice(&setup_consumed(), GFP_KERNEL)?;
        list.extend_from_slice(&encode_pin(&pinned), GFP_KERNEL)?;
        let bytes = RefCell::new(list);
        let mut guard = pinning(1, &[pinned, other], &bytes, Setup::ExistingPins)?;
        assert!(guard.pins_enabled());
        assert_eq!(guard.keybag_evidence(&BAG), KeybagEvidence::Legacy);
        assert_eq!(
            MatchFacts {
                xart_writable: true,
                cold: true,
                keybag: guard.keybag_evidence(&BAG),
                guard: Some((1, true)),
            }
            .matching(),
            Matching::Legacy
        );
        guard.note_read(&pinned);
        guard.note_read(&other);
        assert_eq!(write(&mut guard, &pinned), Ok(()));
        assert_eq!(guard.check(&pinned, false), Err(EPERM));
        assert_eq!(guard.open_first_setup(), Ok(false));
        assert_eq!(write(&mut guard, &other), Err(EPERM));
        Ok(())
    }

    #[test]
    fn reset_after_finished_setup_is_legacy_not_blocked() -> Result<()> {
        const BAG2: [u8; 16] = [0x22; 16];
        for setup in [Setup::PinOne, Setup::PinJ313] {
            let bytes = RefCell::new(KVec::new());
            let pinned = session(1);
            {
                let mut first = pinning(1, &[pinned], &bytes, setup)?;
                assert_eq!(first.open_first_setup(), Ok(true));
                first.note_read(&pinned);
                assert_eq!(write(&mut first, &pinned), Ok(()));
                first.end_copy();
                assert_eq!(first.commit_keybag(&BAG, true), Ok(true));
                assert_eq!(first.keybag_evidence(&BAG), KeybagEvidence::Committed);
            }
            // After --reset-touchid, the keybag is replaced with BAG2 while the
            // non-empty pin list stays on disk with setup_uuid == Some(BAG).
            let mut after = pinning(1, &[pinned], &bytes, setup)?;
            assert_eq!(after.open_first_setup(), Ok(false));
            assert_eq!(after.commit_keybag(&BAG2, true), Ok(false));
            assert_eq!(after.keybag_evidence(&BAG2), KeybagEvidence::Legacy);
            assert_eq!(
                MatchFacts {
                    xart_writable: true,
                    cold: true,
                    keybag: after.keybag_evidence(&BAG2),
                    guard: Some((1, true)),
                }
                .matching(),
                Matching::Legacy
            );
        }
        // An interrupted first setup never committed a keybag UUID and stays blocked.
        let interrupted_bytes = RefCell::new(KVec::new());
        let pinned = session(1);
        {
            let mut interrupted = pinning(1, &[pinned], &interrupted_bytes, Setup::PinOne)?;
            assert_eq!(interrupted.open_first_setup(), Ok(true));
            interrupted.note_read(&pinned);
            assert_eq!(write(&mut interrupted, &pinned), Ok(()));
        }
        let reloaded = pinning(1, &[pinned], &interrupted_bytes, Setup::PinOne)?;
        assert_eq!(reloaded.keybag_evidence(&BAG2), KeybagEvidence::Unknown);
        assert_eq!(
            MatchFacts {
                xart_writable: true,
                cold: true,
                keybag: reloaded.keybag_evidence(&BAG2),
                guard: Some((1, true)),
            }
            .matching(),
            Matching::Blocked
        );
        Ok(())
    }

    #[test]
    fn post_provision_matching_unblocks_same_boot_reset_only() -> Result<()> {
        const BAG2: [u8; 16] = [0x22; 16];
        for setup in [Setup::PinOne, Setup::PinJ313] {
            let bytes = RefCell::new(KVec::new());
            let pinned = session(1);
            {
                let mut first = pinning(1, &[pinned], &bytes, setup)?;
                assert_eq!(first.open_first_setup(), Ok(true));
                first.note_read(&pinned);
                assert_eq!(write(&mut first, &pinned), Ok(()));
                first.end_copy();
                assert_eq!(first.commit_keybag(&BAG, true), Ok(true));
            }
            // Same boot after --reset-touchid: probe saw no keybag (matching
            // started blocked), open_first_setup() returned Ok(false), and
            // provisioning wrote BAG2 without opening the setup window.
            let mut after = pinning(1, &[pinned, session(2)], &bytes, setup)?;
            assert_eq!(after.open_first_setup(), Ok(false));
            assert_eq!(after.post_provision_matching(&BAG2), Some(Matching::Legacy));
            // Unpinned pre-existing lockers stay refused even after reset.
            after.note_read(&session(2));
            assert_eq!(write(&mut after, &session(2)), Err(EPERM));
        }

        // A legacy pin list without ENTRY_SETUP_UUID also moves to Legacy.
        let mut legacy_list = KVec::new();
        legacy_list.extend_from_slice(&setup_consumed(), GFP_KERNEL)?;
        legacy_list.extend_from_slice(&encode_pin(&session(1)), GFP_KERNEL)?;
        let legacy_bytes = RefCell::new(legacy_list);
        let legacy = pinning(1, &[session(1)], &legacy_bytes, Setup::PinOne)?;
        assert_eq!(legacy.post_provision_matching(&BAG2), Some(Matching::Legacy));

        // An interrupted first setup never committed a keybag and stays blocked.
        let interrupted_bytes = RefCell::new(KVec::new());
        {
            let mut interrupted = pinning(1, &[session(1)], &interrupted_bytes, Setup::PinOne)?;
            assert_eq!(interrupted.open_first_setup(), Ok(true));
            interrupted.note_read(&session(1));
            assert_eq!(write(&mut interrupted, &session(1)), Ok(()));
        }
        let reloaded = pinning(1, &[session(1)], &interrupted_bytes, Setup::PinOne)?;
        assert_eq!(reloaded.post_provision_matching(&BAG2), None);

        // Warm-attach (Setup::Windows) and unloaded lists must not be altered.
        let warm_bytes = RefCell::new(KVec::new());
        let warm = Guard::with_setup_file(
            1,
            keys(&[session(1)])?,
            Ok(mem(&warm_bytes)),
            Setup::Windows,
        );
        assert_eq!(warm.post_provision_matching(&BAG2), None);

        let unloaded = Guard::<MemFile<'_>>::with_setup_file(
            1,
            keys(&[session(1)])?,
            Err(EIO),
            Setup::PinOne,
        );
        assert_eq!(unloaded.post_provision_matching(&BAG2), None);
        Ok(())
    }

    #[test]
    fn torn_tail_after_setup_uuid_is_not_legacy_evidence() -> Result<()> {
        const BAG2: [u8; 16] = [0x22; 16];
        let bytes = RefCell::new(KVec::new());
        let pinned = session(1);
        {
            let mut first = pinning(1, &[pinned], &bytes, Setup::PinOne)?;
            assert_eq!(first.open_first_setup(), Ok(true));
            first.note_read(&pinned);
            assert_eq!(write(&mut first, &pinned), Ok(()));
            first.end_copy();
            assert_eq!(first.commit_keybag(&BAG, true), Ok(true));
        }
        // Append a torn trailing fragment (not a multiple of ENTRY_SIZE).
        bytes
            .borrow_mut()
            .extend_from_slice(&[0xaa; 7], GFP_KERNEL)?;
        let reloaded = pinning(1, &[pinned], &bytes, Setup::PinOne)?;
        // The originally committed bag still matches its complete ENTRY_SETUP_UUID,
        // while a reset bag (BAG2) refuses to treat an incomplete list as Legacy.
        assert_eq!(reloaded.keybag_evidence(&BAG), KeybagEvidence::Committed);
        assert_eq!(reloaded.keybag_evidence(&BAG2), KeybagEvidence::Unknown);
        assert_eq!(reloaded.post_provision_matching(&BAG2), None);
        Ok(())
    }

    #[test]
    fn a_spent_legacy_marker_alone_or_a_damaged_list_is_not_legacy_evidence() -> Result<()> {
        let mut list = KVec::new();
        list.extend_from_slice(&setup_consumed(), GFP_KERNEL)?;
        let bytes = RefCell::new(list);
        let guard = pinning(1, &[], &bytes, Setup::PinOne)?;
        assert_eq!(guard.keybag_evidence(&BAG), KeybagEvidence::Unknown);
        drop(guard);
        bytes
            .borrow_mut()
            .extend_from_slice(&encode_pin(&session(1)), GFP_KERNEL)?;
        bytes.borrow_mut().push(0xab, GFP_KERNEL)?;
        let guard = pinning(1, &[], &bytes, Setup::PinOne)?;
        assert_eq!(guard.keybag_evidence(&BAG), KeybagEvidence::Unknown);
        Ok(())
    }

    #[test]
    fn a_one_locker_board_never_honours_an_over_budget_legacy_set() -> Result<()> {
        let bytes = RefCell::new(KVec::new());
        {
            let mut old = pinning(1, &[session(1), session(2)], &bytes, Setup::PinJ313)?;
            assert_eq!(old.open_first_setup(), Ok(true));
            for i in 1..=2 {
                old.note_read(&session(i));
                assert_eq!(write(&mut old, &session(i)), Ok(()));
            }
        }
        let mut guard = pinning(1, &[session(1), session(2)], &bytes, Setup::PinOne)?;
        assert!(!guard.pins_enabled());
        for i in 1..=2 {
            guard.note_read(&session(i));
            assert_eq!(write(&mut guard, &session(i)), Err(EPERM));
            assert_eq!(guard.check(&session(i), false), Err(EPERM));
        }
        Ok(())
    }

    #[test]
    fn matching_needs_a_committed_bag_with_the_recorded_uuid() -> Result<()> {
        let bytes = RefCell::new(KVec::new());
        {
            let mut guard = pinning(1, &[], &bytes, Setup::PinOne)?;
            assert_eq!(guard.open_first_setup(), Ok(true));
            // A failed or interrupted create leaves only a spent window.
            assert_eq!(guard.keybag_evidence(&BAG), KeybagEvidence::Unknown);
            assert_eq!(guard.commit_keybag(&BAG, true), Ok(false));
            guard.end_copy();
            assert_eq!(guard.keybag_evidence(&BAG), KeybagEvidence::Unknown);
            assert_eq!(guard.commit_keybag(&BAG, true), Ok(true));
        }
        let guard = pinning(1, &[], &bytes, Setup::PinOne)?;
        assert_eq!(guard.keybag_evidence(&BAG), KeybagEvidence::Committed);
        // A later unguarded bag does not inherit the earlier bag's evidence.
        assert_eq!(guard.keybag_evidence(&[0x99; 16]), KeybagEvidence::Unknown);
        Ok(())
    }

    #[test]
    fn a_failed_keybag_completion_cannot_arm_activation() -> Result<()> {
        let bytes = RefCell::new(KVec::new());
        let faults = Faults::default();
        let mut guard = Guard::with_setup_file(
            1,
            keys(&[session(1), session(2), session(3)])?,
            Ok(faulty(&bytes, &faults)),
            Setup::PinJ313,
        );
        guard.window = || None;
        assert_eq!(guard.open_first_setup(), Ok(true));
        for i in 1..=2 {
            guard.note_read(&session(i));
            assert_eq!(write(&mut guard, &session(i)), Ok(()));
        }
        guard.end_copy();
        faults.write.set(true);
        assert_eq!(guard.commit_keybag(&BAG, true), Err(EIO));
        assert_eq!(guard.keybag_evidence(&BAG), KeybagEvidence::Unknown);
        guard.begin_activation(&BAG);
        guard.note_read(&session(3));
        assert_eq!(write(&mut guard, &session(3)), Err(EPERM));
        drop(guard);
        let guard = pinning(1, &[], &bytes, Setup::PinJ313)?;
        assert_eq!(guard.keybag_evidence(&BAG), KeybagEvidence::Unknown);
        Ok(())
    }

    #[test]
    fn activation_only_accepts_the_same_bag_in_the_provisioning_boot() -> Result<()> {
        let bytes = RefCell::new(KVec::new());
        let mut guard = pinning(
            1,
            &[session(1), session(2), session(3)],
            &bytes,
            Setup::PinJ313,
        )?;
        assert_eq!(guard.open_first_setup(), Ok(true));
        for i in 1..=2 {
            guard.note_read(&session(i));
            assert_eq!(write(&mut guard, &session(i)), Ok(()));
        }
        guard.end_copy();
        assert_eq!(guard.commit_keybag(&BAG, true), Ok(true));
        guard.note_read(&session(3));
        guard.begin_activation(&[0x99; 16]);
        assert_eq!(write(&mut guard, &session(3)), Err(EPERM));
        guard.begin_activation(&BAG);
        assert_eq!(write(&mut guard, &session(3)), Err(EPERM));
        drop(guard);
        let mut guard = pinning(1, &[session(3)], &bytes, Setup::PinJ313)?;
        guard.note_read(&session(3));
        guard.begin_activation(&BAG);
        assert_eq!(write(&mut guard, &session(3)), Err(EPERM));
        Ok(())
    }

    #[test]
    fn a_pin_takes_precedence_over_an_owned_entry_in_either_order() -> Result<()> {
        let locker = session(1);
        for pin_first in [true, false] {
            let mut list = KVec::new();
            list.extend_from_slice(&setup_consumed(), GFP_KERNEL)?;
            if pin_first {
                list.extend_from_slice(&encode_pin(&locker), GFP_KERNEL)?;
                list.extend_from_slice(&encode(&locker), GFP_KERNEL)?;
            } else {
                list.extend_from_slice(&encode(&locker), GFP_KERNEL)?;
                list.extend_from_slice(&encode_pin(&locker), GFP_KERNEL)?;
            }
            let bytes = RefCell::new(list);

            // Under Setup::PinOne at level 1: owned entry does not override the
            // pin — unread writes and deletes are refused, only a read rewrite
            // succeeds.
            let mut guard = pinning(1, &[locker], &bytes, Setup::PinOne)?;
            assert!(!guard.owned.contains(&locker));
            assert_eq!(write(&mut guard, &locker), Err(EPERM));
            assert_eq!(guard.check(&locker, false), Err(EPERM));
            guard.note_read(&locker);
            assert_eq!(guard.check(&locker, false), Err(EPERM));
            assert_eq!(write(&mut guard, &locker), Ok(()));
            drop(guard);

            // Under Setup::Refuse (pins off): owned entry still does not
            // override the pin — deletes and rewrites stay refused.
            let mut guard = pinning(1, &[locker], &bytes, Setup::Refuse)?;
            assert!(!guard.owned.contains(&locker));
            guard.note_read(&locker);
            assert_eq!(guard.check(&locker, false), Err(EPERM));
            assert_eq!(write(&mut guard, &locker), Err(EPERM));
        }
        Ok(())
    }

    #[test]
    fn initrd_replayed_reads_allow_pinned_lockers_after_reopen() -> Result<()> {
        let pinned = session(1);
        let other = session(2);
        let mut list = KVec::new();
        list.extend_from_slice(&setup_consumed(), GFP_KERNEL)?;
        list.extend_from_slice(&encode_pin(&pinned), GFP_KERNEL)?;
        let bytes = RefCell::new(list);

        let mut initrd_reads = DeliveredReads::new();
        initrd_reads.record(&pinned, true);
        initrd_reads.record(&other, true);

        // Simulate a failed finish_attach() storing reads in retained_reads,
        // an in-flight read delivered while store is None, and a subsequent
        // retry merging with deduplication and in-place live filtering.
        let mut retained = initrd_reads.take();
        assert!(initrd_reads.is_empty());
        let late = session(3);
        let gone = session(4);
        retained.record(&late, true);
        retained.record(&gone, true);

        let mut from_ro = DeliveredReads::new();
        from_ro.record(&pinned, true);
        from_ro.record(&other, true);
        retained.try_extend_from(&from_ro)?;
        assert_eq!(retained.as_slice(), &[pinned, other, late, gone]);

        let live = [pinned, other, late];
        retained.retain(|k| live.contains(k));
        assert_eq!(retained.as_slice(), &[pinned, other, late]);

        let mut guard = pinning(1, &[pinned, other, late], &bytes, Setup::PinOne)?;
        guard.note_reads(retained.as_slice());
        assert_eq!(write(&mut guard, &pinned), Ok(()));
        assert_eq!(write(&mut guard, &other), Err(EPERM));
        assert_eq!(write(&mut guard, &late), Err(EPERM));
        Ok(())
    }

    #[test]
    fn damaged_middle_entry_ignored_under_windows() -> Result<()> {
        let first = session(1);
        let damaged_key = session(2);
        let second = session(3);
        let created = session(4);

        let mut flipped = encode(&damaged_key);
        flipped[9] ^= 1;
        let zeroed = [0u8; ENTRY_SIZE];

        for bad in [flipped, zeroed] {
            let mut list = KVec::new();
            list.extend_from_slice(&encode(&first), GFP_KERNEL)?;
            list.extend_from_slice(&bad, GFP_KERNEL)?;
            list.extend_from_slice(&encode(&second), GFP_KERNEL)?;
            let bytes = RefCell::new(list);

            // Cold-boot setups fail the entire list on any damaged complete
            // entry because it could hide a pin.
            for cold_setup in [Setup::PinOne, Setup::Refuse] {
                let mut guard =
                    pinning(1, &[first, damaged_key, second], &bytes, cold_setup)?;
                assert!(!guard.list_loaded());
                assert_eq!(guard.listed_at_load(), None);
                assert_eq!(guard.check(&first, true), Err(EPERM));
                assert_eq!(guard.check(&second, true), Err(EPERM));
                assert_eq!(guard.check(&created, true), Err(ENOENT));
            }

            // Warm-attach default (Setup::Windows): ignore only the damaged
            // middle entry; intact owned records stay writable and new records
            // can still be adopted.
            let mut guard = Guard::with_file(
                1,
                keys(&[first, damaged_key, second])?,
                Ok(mem(&bytes)),
            );
            assert!(guard.list_loaded());
            assert_eq!(guard.listed_at_load(), Some(3));
            assert_eq!(guard.check(&first, true), Ok(()));
            assert_eq!(guard.check(&second, true), Ok(()));
            assert_eq!(guard.check(&damaged_key, true), Err(EPERM));
            assert_eq!(guard.check(&created, true), Ok(()));
            assert_eq!(guard.listed_now(), Some(4));
            assert_eq!(
                listed(&bytes).as_slice(),
                &[Some(first), None, Some(second), Some(created)]
            );
        }
        Ok(())
    }
}
