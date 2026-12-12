// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Per-user key-bag protocol and host policy.
//!
//! Today the driver unlocks the designated identity bag at boot with a secret
//! it keeps on disk, and never locks it. This module sketches the macOS model
//! instead:
//!
//! * the machine bag (ref-key, trusted keys, system Catacomb) stays as it is;
//! * each Unix user who enrols gets a second bag, created with that user's
//!   password as the secret, and designated as the biometric user. The
//!   enclave entangles the secret with its own device key, so the bag cannot
//!   be opened off the machine, and root on the machine cannot open it
//!   without the password;
//! * the bag stays locked from boot until the first password unlock, locks
//!   on screen lock after a grace period and at once on suspend;
//! * Touch ID is offered only while [`Policy::biometry_allowed`] says so.
//!
//! The ioctls (UAPI `SEP_BIO_KEYBAG_*`) are meant for the root-only re-arm
//! node, so fprintd never sees a password. Request images are wiped on drop,
//! and the ioctl request copies holding passwords are wiped before return.

#![allow(dead_code)]

use kernel::prelude::*;
use kernel::transmute::FromBytes;
use kernel::uaccess::{UserPtr, UserSlice};

const CLIENT: u64 = crate::sks::SKS_CLIENT_ID;
const CREATE_VARIANT: u32 = 4;
const CREATE_BAG_TYPE: u32 = 0;
const CREATE_ARG: i32 = -1;
const CHANGE_VARIANT: u32 = 3;
const LOCK_STATE_VARIANT: u32 = 1;
const DEVICE_STATE_VARIANT: u32 = 0;
const READ_VARIANT: u32 = 0;
const CHANGE_TRAILER: u32 = 0xff;

#[derive(Debug, PartialEq, Eq)]
struct Create<'a> {
    secret: &'a [u8],
}

#[derive(Debug, PartialEq, Eq)]
struct Designate {
    source_handle: i32,
    user_handle: i32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum TransitionState {
    Unlocked,
    Locked,
}

impl TransitionState {
    const fn wire(self) -> u32 {
        match self {
            TransitionState::Unlocked => 0,
            TransitionState::Locked => 1,
        }
    }
}

/// State passed to the key store's explicit change-lock-state operation.
///
/// Device-state transitions model screen/sleep transitions and may enter the
/// bag's configured grace period.  This operation is the direct key-bag lock
/// used when the caller asked for no grace (logout, suspend, or a zero-grace
/// screen lock).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum LockStateChange {
    Query,
    Locked,
}

impl LockStateChange {
    const fn wire(self) -> i32 {
        match self {
            LockStateChange::Query => -1,
            LockStateChange::Locked => 1,
        }
    }
}

#[derive(Debug, PartialEq, Eq)]
struct Transition<'a> {
    user_handle: i32,
    state: TransitionState,
    flags: u64,
    secret: &'a [u8],
}

#[derive(Debug, PartialEq, Eq)]
struct ChangeSecret<'a> {
    user_handle: i32,
    old: &'a [u8],
    new: &'a [u8],
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct GetState {
    state_word: u32,
    lock_phase: u32,
    failed_attempts: u32,
    attempt_limit: u32,
    handle: i32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Configuration {
    grace_period_s: u32,
    expiry_time_s: u32,
    extended_period_s: u32,
    attempt_limit: u32,
    biometric_disable_limit: u32,
}

struct Cursor<'a> {
    bytes: &'a [u8],
    at: usize,
}

impl<'a> Cursor<'a> {
    fn new(bytes: &'a [u8]) -> Self {
        Self { bytes, at: 0 }
    }

    fn u32(&mut self) -> Option<u32> {
        let end = self.at.checked_add(4)?;
        let value = u32::from_le_bytes(self.bytes.get(self.at..end)?.try_into().ok()?);
        self.at = end;
        Some(value)
    }

    fn i32(&mut self) -> Option<i32> {
        Some(self.u32()? as i32)
    }

    fn u64(&mut self) -> Option<u64> {
        let end = self.at.checked_add(8)?;
        let value = u64::from_le_bytes(self.bytes.get(self.at..end)?.try_into().ok()?);
        self.at = end;
        Some(value)
    }

    fn blob(&mut self) -> Option<&'a [u8]> {
        let (blob, next) = crate::image::read_blob(self.bytes, self.at)?;
        self.at = next;
        Some(blob)
    }

    fn done(self) -> bool {
        self.at == self.bytes.len()
    }
}

fn encode_create(secret: &[u8]) -> Result<crate::image::Body> {
    let mut body = crate::image::Body::new();
    body.put_u32(CREATE_VARIANT)?;
    body.put_u64(CLIENT)?;
    body.put_u32(CREATE_BAG_TYPE)?;
    body.put_i32(CREATE_ARG)?;
    body.put_blob(secret)?;
    // Five absent trailing fields in the captured variant-4 structure.
    for _ in 0..5 {
        body.put_u32(0)?;
    }
    Ok(body)
}

fn decode_create(body: &[u8]) -> Option<Create<'_>> {
    let mut c = Cursor::new(body);
    if c.u32()? != CREATE_VARIANT
        || c.u64()? != CLIENT
        || c.u32()? != CREATE_BAG_TYPE
        || c.i32()? != CREATE_ARG
    {
        return None;
    }
    let secret = c.blob()?;
    for _ in 0..5 {
        if c.u32()? != 0 {
            return None;
        }
    }
    c.done().then_some(Create { secret })
}

fn decode_create_reply(body: &[u8]) -> Option<crate::sks::KeyBagHandle> {
    let mut c = Cursor::new(body);
    if c.u32()? != CREATE_VARIANT {
        return None;
    }
    let handle = c.i32()?;
    if handle < 0 || c.u32()? != 0 || !c.done() {
        return None;
    }
    Some(crate::sks::KeyBagHandle::from_create_reply(handle))
}

// The 13.5 key store (M1/M2 generation, `KeyStore::Sepos13`) takes older
// forms of create and of the loaded-bag lock-state change. Both are the
// hardware-tested J293 encodings: the version-1 create with no options
// and the version-0 CHANGE_LOCK_STATE with no flags trailer. The device-state
// transition and designation are shared with variant 5 (see
// `encode_transition`, `crate::sks::designate_variant`).
const CREATE_VARIANT_13: u32 = 1;
const LOCK_STATE_VARIANT_13: u32 = 0;

fn encode_create_13(secret: &[u8]) -> Result<crate::image::Body> {
    let mut body = crate::image::Body::new();
    body.put_u32(CREATE_VARIANT_13)?;
    body.put_u64(CLIENT)?;
    body.put_u32(0)?;
    body.put_u32(0)?;
    body.put_blob(secret)?;
    body.put_blob(&[])?;
    Ok(body)
}

fn decode_create_reply_13(body: &[u8]) -> Option<crate::sks::KeyBagHandle> {
    let mut c = Cursor::new(body);
    if c.u32()? != CREATE_VARIANT_13 {
        return None;
    }
    let handle = c.i32()?;
    if handle < 0 || !c.done() {
        return None;
    }
    Some(crate::sks::KeyBagHandle::from_create_reply(handle))
}

/// Changes a loaded bag's lock state by its handle: unlocked (0) with the
/// secret, or locked (1) with none. On the 13.5 store the unlock precedes the
/// designated-session transition; neither alone lets a key under the bag
/// run, and the session transition alone does not lock it either.
fn encode_loaded_lock_state_13(bag: i32, state: TransitionState, secret: &[u8]) -> Result<crate::image::Body> {
    if bag < 0 || (state == TransitionState::Unlocked) == secret.is_empty() {
        return Err(EINVAL);
    }
    let mut body = crate::image::Body::new();
    body.put_u32(LOCK_STATE_VARIANT_13)?;
    body.put_u64(CLIENT)?;
    body.put_i32(bag)?;
    body.put_i32(state.wire() as i32)?;
    body.put_blob(secret)?;
    Ok(body)
}

/// Bags the 13.5 store holds loaded for designated users. Variant 5 keeps a
/// designation after its temporary handle is unloaded; on the 13.5 store the
/// loaded-bag unlock needs the handle, so a user's bag stays loaded from
/// import or create until logout. Keyed by the designation's special handle.
///
/// An entry also holds the user's Touch ID preparation once a password
/// unlock has made it: an SCRD context the enclave verified with the bag's
/// password and found TouchIdEnrollment-satisfied. It stays live until the
/// bag locks, and lets a match in that user's domain satisfy the bag's keys
/// without the password, as on macOS after the first unlock. The password
/// itself is never kept.
///
/// The second list names the bags the driver holds locked (`hold_locked`):
/// a lock the store never confirmed. A held bag stays held when it is
/// unloaded, until a later unlock of it succeeds.
///
/// Room for every loaded bag's hold is reserved when the bag is inserted,
/// so recording a hold never allocates: a bag is only locked while it is
/// loaded, and a load that cannot reserve the room is refused.
///
/// The holds live as long as the driver: it is not attached again in the
/// same boot (the SEP's boot marker refuses a second probe), so no later
/// instance can find a bag the store still holds unlocked.
///
/// Each entry has a lock generation, new at insert and again at every lock
/// (`end_unlock`), drawn from the third field so a bag loaded again after a
/// logout never repeats one. A password unlock keeps its Touch ID
/// preparation only if no lock came since it began (`store_touch`), and a
/// match taken under an earlier generation is not reported.
pub(crate) struct LoadedBags(KVec<LoadedBag>, KVec<i32>, u64);

struct LoadedBag {
    user: i32,
    handle: crate::sks::KeyBagHandle,
    gen: u64,
    touch: Option<[u8; crate::scrd::SCRD_ACM_HANDLE_LEN]>,
    /// The user's catacomb was loaded since this bag was (see
    /// `userbag_restore_13`).
    restored: bool,
}

impl LoadedBags {
    pub(crate) const fn new() -> Self {
        LoadedBags(KVec::new(), KVec::new(), 0)
    }

    fn next_gen(&mut self) -> u64 {
        self.2 = self.2.wrapping_add(1);
        self.2
    }

    /// The bag's lock generation; None when it is not loaded.
    fn generation(&self, user: i32) -> Option<u64> {
        self.0.iter().find(|b| b.user == user).map(|b| b.gen)
    }

    /// A lock or logout of the bag: a new generation, and its Touch ID
    /// preparation (if any) for the caller to dispose of.
    fn end_unlock(&mut self, user: i32) -> Option<[u8; crate::scrd::SCRD_ACM_HANDLE_LEN]> {
        let gen = self.next_gen();
        let entry = self.entry(user)?;
        entry.gen = gen;
        entry.touch.take()
    }

    /// Keeps `touch` as the bag's preparation if the bag is still at the
    /// generation `gen` its unlock began at. Returns what the caller must
    /// dispose of: the preparation it replaced, or `touch` itself when a
    /// lock came in between or the bag is gone.
    fn store_touch(
        &mut self,
        user: i32,
        gen: Option<u64>,
        touch: Option<[u8; crate::scrd::SCRD_ACM_HANDLE_LEN]>,
    ) -> Option<[u8; crate::scrd::SCRD_ACM_HANDLE_LEN]> {
        match self.entry(user) {
            Some(entry) if gen == Some(entry.gen) => core::mem::replace(&mut entry.touch, touch),
            _ => touch,
        }
    }

    fn hold_locked(&mut self, user: i32) -> Result<()> {
        if !self.held_locked(user) {
            // Within the room `insert` reserved: does not allocate.
            self.1.push_within_capacity(user).map_err(|_| ENOMEM)?;
        }
        Ok(())
    }

    fn held_locked(&self, user: i32) -> bool {
        self.1.contains(&user)
    }

    fn release_hold(&mut self, user: i32) {
        self.1.retain(|u| *u != user);
    }

    fn entry(&mut self, user: i32) -> Option<&mut LoadedBag> {
        self.0.iter_mut().find(|b| b.user == user)
    }

    fn get(&self, user: i32) -> Option<crate::sks::KeyBagHandle> {
        self.0.iter().find(|b| b.user == user).map(|b| b.handle)
    }

    fn touch(&self, user: i32) -> Option<[u8; crate::scrd::SCRD_ACM_HANDLE_LEN]> {
        self.0.iter().find(|b| b.user == user).and_then(|b| b.touch)
    }

    fn insert(&mut self, user: i32, handle: crate::sks::KeyBagHandle) -> Result<()> {
        if self.get(user).is_some() {
            return Err(EBUSY);
        }
        // Room for this bag's hold and for every other loaded bag's.
        self.1.reserve(self.0.len() + 1, GFP_KERNEL)?;
        let gen = self.next_gen();
        self.0.push(LoadedBag { user, handle, gen, touch: None, restored: false }, GFP_KERNEL)?;
        Ok(())
    }

    /// Tracks a variant-5 bag, which the store addresses by its designation
    /// `user` once designated. Already tracked is not an error: a designation
    /// is kept until logout.
    fn track_designated(&mut self, user: i32) -> Result<()> {
        if self.get(user).is_some() {
            return Ok(());
        }
        self.insert(user, crate::sks::KeyBagHandle::from_load_reply(user))
    }

    /// Removes the entry; the caller disposes of any touch preparation.
    fn remove(&mut self, user: i32) -> Option<(crate::sks::KeyBagHandle, Option<[u8; crate::scrd::SCRD_ACM_HANDLE_LEN]>)> {
        let at = self.0.iter().position(|b| b.user == user)?;
        let b = self.0.remove(at).ok()?;
        Some((b.handle, b.touch))
    }
}

/// What a bag's restore does, from whether the enclave lists a catacomb
/// component for its user, whether a saved file exists, and whether the
/// shared master is loaded (so a missing component means something).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum BagRestore {
    /// Never enrolled: nothing to load.
    Nothing,
    Load,
    /// The loaded master forgot this user: the file is stale.
    StartFresh,
    /// A file but no loaded master to judge it by.
    Refuse,
}

fn bag_restore_plan(component: bool, file: bool, master_active: bool) -> BagRestore {
    match (component, file) {
        (true, _) => BagRestore::Load,
        (false, false) => BagRestore::Nothing,
        (false, true) if master_active => BagRestore::StartFresh,
        (false, true) => BagRestore::Refuse,
    }
}

/// What a verify or an enrolment naming a Unix account does while that
/// account's bag is not loaded (logged out, or not yet unlocked this boot).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum UnloadedBag {
    /// The account never enrolled a finger of its own: the configured
    /// user's domain, as before per-user bags.
    Shared,
    /// The account's fingers are its bag's: refused until its password
    /// loads the bag. The configured user's are not the account's.
    Refuse,
}

/// From whether the account's saved catacomb exists (true unless provably
/// absent). An enrolment into a bag succeeds only once that file is saved
/// (`save_bag_user_components`), so the file is what shows the account has
/// fingers of its own. The master can list a component for a bag that was
/// designated but never enrolled; that alone is no enrolment.
fn unloaded_bag_plan(file: bool) -> UnloadedBag {
    if file {
        UnloadedBag::Refuse
    } else {
        UnloadedBag::Shared
    }
}

fn encode_designate(key_store: crate::profile::KeyStore, source_handle: i32, user_handle: i32) -> Result<crate::image::Body> {
    if source_handle < 0 || user_handle >= 0 {
        return Err(EINVAL);
    }
    let mut body = crate::image::Body::new();
    body.put_u32(crate::sks::designate_variant(key_store))?;
    body.put_u64(CLIENT)?;
    body.put_i32(source_handle)?;
    body.put_i32(user_handle)?;
    body.put_blob(&[])?;
    // The 13.5 structure ends after the empty blob, as in sks_req_designate.
    if key_store == crate::profile::KeyStore::Variant5 {
        body.put_u64(0)?;
    }
    Ok(body)
}

fn decode_designate(key_store: crate::profile::KeyStore, body: &[u8]) -> Option<Designate> {
    let mut c = Cursor::new(body);
    if c.u32()? != crate::sks::designate_variant(key_store) || c.u64()? != CLIENT {
        return None;
    }
    let source_handle = c.i32()?;
    let user_handle = c.i32()?;
    if source_handle < 0 || user_handle >= 0 || !c.blob()?.is_empty()
        || (key_store == crate::profile::KeyStore::Variant5 && c.u64()? != 0) || !c.done()
    {
        return None;
    }
    Some(Designate {
        source_handle,
        user_handle,
    })
}

fn decode_designate_reply(key_store: crate::profile::KeyStore, body: &[u8]) -> bool {
    body == crate::sks::designate_variant(key_store).to_le_bytes()
}

fn encode_transition(
    user_handle: i32,
    state: TransitionState,
    flags: u64,
    secret: &[u8],
) -> Result<crate::image::Body> {
    if user_handle >= 0
        || (state == TransitionState::Unlocked && flags != 0)
        || (state == TransitionState::Locked && (!secret.is_empty() || flags > 1))
    {
        return Err(EINVAL);
    }
    let mut body = crate::image::Body::new();
    body.put_u32(DEVICE_STATE_VARIANT)?;
    body.put_u64(CLIENT)?;
    body.put_i32(user_handle)?;
    body.put_u32(state.wire())?;
    body.put_u64(flags)?;
    body.put_blob(secret)?;
    Ok(body)
}

fn decode_transition(body: &[u8]) -> Option<Transition<'_>> {
    let mut c = Cursor::new(body);
    if c.u32()? != DEVICE_STATE_VARIANT || c.u64()? != CLIENT {
        return None;
    }
    let user_handle = c.i32()?;
    let state = match c.u32()? {
        0 => TransitionState::Unlocked,
        1 => TransitionState::Locked,
        _ => return None,
    };
    let flags = c.u64()?;
    let secret = c.blob()?;
    if user_handle >= 0
        || !c.done()
        || (state == TransitionState::Unlocked && flags != 0)
        || (state == TransitionState::Locked && (!secret.is_empty() || flags > 1))
    {
        return None;
    }
    Some(Transition {
        user_handle,
        state,
        flags,
        secret,
    })
}

fn encode_timer_fire() -> Result<crate::image::Body> {
    let mut body = crate::image::Body::new();
    body.put_u32(0)?;
    body.put_u32(1)?;
    body.put_u32(0)?;
    Ok(body)
}

fn decode_timer_fire(body: &[u8]) -> bool {
    body == [0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0]
}

/// The grace-expiry answer, as the Neo's key store gave it on Linux on
/// 11-09: `u32 0`, the handle whose grace period ended (0 when none has
/// yet), the timer kind (1), `u32 0`, then two opaque words (a token, and a
/// small counter that was 0 while grace ran and 3 when the bag locked).
fn decode_timer_fire_reply(body: &[u8]) -> Option<i32> {
    decode_timer_fire_reply_count(body).map(|(handle, _)| handle)
}

/// As `decode_timer_fire_reply`, with the last word (the counter).
fn decode_timer_fire_reply_count(body: &[u8]) -> Option<(i32, u32)> {
    let mut c = Cursor::new(body);
    let lead = c.u32()?;
    let handle = c.i32()?;
    let kind = c.u32()?;
    let reserved = c.u32()?;
    let _token = c.u32()?;
    let count = c.u32()?;
    (lead == 0 && handle <= 0 && kind == 1 && reserved == 0 && c.done()).then_some((handle, count))
}

fn encode_change_secret(user_handle: i32, old: &[u8], new: &[u8]) -> Result<crate::image::Body> {
    if user_handle >= 0 || old.is_empty() || new.is_empty() {
        return Err(EINVAL);
    }
    let mut body = crate::image::Body::new();
    body.put_u32(CHANGE_VARIANT)?;
    body.put_u64(CLIENT)?;
    body.put_i32(user_handle)?;
    body.put_blob(old)?;
    body.put_blob(new)?;
    body.put_u64(0)?;
    body.put_u32(CHANGE_TRAILER)?;
    body.put_u64(0)?;
    Ok(body)
}

fn decode_change_secret(body: &[u8]) -> Option<ChangeSecret<'_>> {
    let mut c = Cursor::new(body);
    if c.u32()? != CHANGE_VARIANT || c.u64()? != CLIENT {
        return None;
    }
    let user_handle = c.i32()?;
    let old = c.blob()?;
    let new = c.blob()?;
    if user_handle >= 0
        || old.is_empty()
        || new.is_empty()
        || c.u64()? != 0
        || c.u32()? != CHANGE_TRAILER
        || c.u64()? != 0
        || !c.done()
    {
        return None;
    }
    Some(ChangeSecret {
        user_handle,
        old,
        new,
    })
}

/// The 13.5 store's change-secret request (opcode 7): version 1, then the
/// variant-5 fields without its last word, as macOS 13 sends it: client,
/// handle, the old and new secrets, two further blobs (empty, as in the
/// variant-5 capture), a word 0xff (as captured) and the generation
/// option (0).
const CHANGE_VARIANT_13: u32 = 1;

fn encode_change_secret_13(user_handle: i32, old: &[u8], new: &[u8]) -> Result<crate::image::Body> {
    if user_handle >= 0 || old.is_empty() || new.is_empty() {
        return Err(EINVAL);
    }
    let mut body = crate::image::Body::new();
    body.put_u32(CHANGE_VARIANT_13)?;
    body.put_u64(CLIENT)?;
    body.put_i32(user_handle)?;
    body.put_blob(old)?;
    body.put_blob(new)?;
    body.put_blob(&[])?;
    body.put_blob(&[])?;
    body.put_u32(CHANGE_TRAILER)?;
    body.put_u32(0)?;
    Ok(body)
}

/// The 13.5 reply: version 1, then the generation out-value (0).
fn decode_change_secret_reply_13(body: &[u8]) -> bool {
    body.len() == 8
        && body[..4] == CHANGE_VARIANT_13.to_le_bytes()
        && body[4..].iter().all(|b| *b == 0)
}

fn decode_change_secret_reply(body: &[u8]) -> bool {
    body == [3, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]
}

fn encode_lock_state_change(
    user_handle: i32,
    state: LockStateChange,
) -> Result<crate::image::Body> {
    if user_handle >= 0 {
        return Err(EINVAL);
    }
    let mut body = crate::image::Body::new();
    body.put_u32(LOCK_STATE_VARIANT)?;
    body.put_u64(CLIENT)?;
    body.put_i32(user_handle)?;
    body.put_i32(state.wire())?;
    body.put_blob(&[])?;
    body.put_u64(0)?;
    Ok(body)
}

fn encode_lock_query(user_handle: i32) -> Result<crate::image::Body> {
    encode_lock_state_change(user_handle, LockStateChange::Query)
}

fn encode_explicit_lock(user_handle: i32) -> Result<crate::image::Body> {
    encode_lock_state_change(user_handle, LockStateChange::Locked)
}

fn decode_lock_query(body: &[u8]) -> Option<i32> {
    let mut c = Cursor::new(body);
    if c.u32()? != LOCK_STATE_VARIANT || c.u64()? != CLIENT {
        return None;
    }
    let handle = c.i32()?;
    if handle >= 0 || c.i32()? != -1 || !c.blob()?.is_empty() || c.u64()? != 0 || !c.done() {
        return None;
    }
    Some(handle)
}

fn decode_lock_query_reply(body: &[u8]) -> Option<u32> {
    let mut c = Cursor::new(body);
    if c.u32()? != LOCK_STATE_VARIANT {
        return None;
    }
    let state = c.u32()?;
    if c.u32()? != 0 || c.u32()? != 0 || !c.done() {
        return None;
    }
    Some(state)
}

fn encode_get_state(user_handle: i32) -> Result<crate::image::Body> {
    if user_handle >= 0 {
        return Err(EINVAL);
    }
    let mut body = crate::image::Body::new();
    body.put_u32(READ_VARIANT)?;
    body.put_u64(CLIENT)?;
    body.put_i32(user_handle)?;
    body.put_u32(0)?;
    Ok(body)
}

fn decode_get_state_request(body: &[u8]) -> Option<i32> {
    let mut c = Cursor::new(body);
    if c.u32()? != READ_VARIANT || c.u64()? != CLIENT {
        return None;
    }
    let handle = c.i32()?;
    if handle >= 0 || c.u32()? != 0 || !c.done() {
        return None;
    }
    Some(handle)
}

/// A DER-dictionary reply: `u32 0`, then the dictionary as a blob (padded to
/// 4), as the Neo's key store answered on Linux on 11-08.
fn response_der(body: &[u8]) -> Option<&[u8]> {
    let mut c = Cursor::new(body);
    if c.u32()? != 0 {
        return None;
    }
    let der = c.blob()?;
    if !c.done() {
        return None;
    }
    Some(der)
}

fn der_u32(der: &[u8], key: &[u8]) -> Option<u32> {
    crate::der::refkey_find(der, key).and_then(crate::der::integer_u32)
}

fn decode_get_state_reply(body: &[u8]) -> Option<GetState> {
    let der = response_der(body)?;
    Some(GetState {
        state_word: der_u32(der, b"ss")?,
        lock_phase: der_u32(der, b"sls")?,
        failed_attempts: der_u32(der, b"sfa")?,
        attempt_limit: der_u32(der, b"mua")?,
        handle: crate::der::refkey_find(der, b"bh").and_then(crate::der::integer_i32)?,
    })
}

fn encode_get_configuration(user_handle: i32) -> Result<crate::image::Body> {
    if user_handle >= 0 {
        return Err(EINVAL);
    }
    let mut body = crate::image::Body::new();
    body.put_u32(READ_VARIANT)?;
    body.put_u64(CLIENT)?;
    body.put_i32(user_handle)?;
    Ok(body)
}

fn decode_get_configuration_request(body: &[u8]) -> Option<i32> {
    let mut c = Cursor::new(body);
    if c.u32()? != READ_VARIANT || c.u64()? != CLIENT {
        return None;
    }
    let handle = c.i32()?;
    (handle < 0 && c.done()).then_some(handle)
}

fn decode_get_configuration_reply(body: &[u8]) -> Option<Configuration> {
    let der = response_der(body)?;
    Some(Configuration {
        grace_period_s: der_u32(der, b"gp")?,
        expiry_time_s: der_u32(der, b"etp")?,
        extended_period_s: der_u32(der, b"epp")?,
        attempt_limit: der_u32(der, b"mua")?,
        biometric_disable_limit: der_u32(der, b"bd")?,
    })
}

/// macOS: "five unsuccessful biometric authentication match attempts".
pub(crate) const MAX_FAILED_MATCHES: u32 = 5;
/// macOS: "hasn't unlocked their device for more than 48 hours".
pub(crate) const NO_UNLOCK_LIMIT_S: u64 = 48 * 3600;
/// macOS: no password unlock for 156 hours (six and a half days) ...
pub(crate) const NO_PASSWORD_LIMIT_S: u64 = 156 * 3600;
/// ... and no biometric unlock in four hours.
pub(crate) const NO_BIOMETRY_LIMIT_S: u64 = 4 * 3600;
/// Longest grace period a lock request may ask for. The default comes from
/// the user's desktop setting, not from here.
pub(crate) const MAX_GRACE_S: u32 = 3600;

/// Longest secret accepted by the draft UAPI. The enclave's own limit remains
/// unknown; macOS passes the password bytes as typed.
pub(crate) const SECRET_MAX: usize = 256;

/// The lowest designated user the key store accepts (`DesignateUser`).
pub(crate) const MIN_UID: u32 = crate::sks::SKS_DESIGNATE_USER_MIN as u32;

/// Linux user bags are designated at `USER_BAG_BASE + uid`, never at the
/// uid itself: the Linux identity bag (trusted keys, the machine ref-key,
/// Touch ID's catacomb user) is designated as user 1000, which is also the
/// first desktop user's uid. Offsetting every user bag keeps the two apart
/// for every uid.
pub(crate) const USER_BAG_BASE: u32 = 0x0100_0000;
/// The largest Linux uid with a user bag.
pub(crate) const MAX_UID: u32 = i32::MAX as u32 - USER_BAG_BASE;

/// The key store's designated user for `uid`'s bag.
pub(crate) fn bag_designation(uid: u32) -> Result<crate::sks::DesignateUser> {
    if uid > MAX_UID {
        return Err(EINVAL);
    }
    crate::sks::DesignateUser::new((USER_BAG_BASE + uid) as i32).ok_or(EINVAL)
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum BagState {
    /// Since boot (or logout) no password has opened the bag.
    LockedSinceBoot,
    Unlocked,
    /// Locked by the screen; class keys stay until `deadline_s`.
    Locking {
        deadline_s: u64,
    },
    Locked,
}

impl BagState {
    pub(crate) const fn uapi(self) -> u32 {
        match self {
            BagState::LockedSinceBoot => 0,
            BagState::Unlocked => 1,
            BagState::Locking { .. } => 2,
            BagState::Locked => 3,
        }
    }
}

/// Why Touch ID is not offered; the reason the lock screen shows.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum Refusal {
    PasswordSinceBoot,
    NoUnlockIn48h,
    NoPasswordIn156hAndNoBiometryIn4h,
    FailedMatches,
}

impl Refusal {
    pub(crate) const fn uapi(self) -> u32 {
        match self {
            Refusal::PasswordSinceBoot => 1,
            Refusal::NoUnlockIn48h => 2,
            Refusal::NoPasswordIn156hAndNoBiometryIn4h => 3,
            Refusal::FailedMatches => 4,
        }
    }
}

/// What the driver must tell the enclave after a policy step.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum EnclaveAction {
    Nothing,
    /// Send the bag lock.
    LockBag,
}

/// Why an account's Touch ID refuses a verify before any capture.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum AccountRefusal {
    /// The administrator asked for a password after boot
    /// (`SEP_BIO_REQUIRE_PASSWORD`) and this account has not given its own.
    AfterBoot,
    /// Too many failed matches in this account's domain since its last
    /// match or password.
    Lockout,
}

/// One account's Touch ID gates: the failed-attempt count, the lockout and
/// the wait for its first password since boot, kept per account as macOS
/// keeps them per user. A match runs in an account's domain only once its bag
/// was unlocked by its password this boot, so nothing here outlives a
/// restart: the bag's password after it clears the account's state anyway.
#[derive(Clone, Copy, Debug)]
struct AccountGate {
    uid: u32,
    failures: u32,
    locked: bool,
    password_since_boot: bool,
}

impl AccountGate {
    const fn new(uid: u32) -> Self {
        AccountGate { uid, failures: 0, locked: false, password_since_boot: false }
    }
}

/// The Touch ID gates of every account that has matched in its own domain
/// or given its bag's password this boot. The configured user's gates are
/// the machine-wide ones (`bio_lockout`, `bio_after_boot`) and are never
/// kept here; a password clears only the state of its own account.
///
/// The second field fails closed: once an account's gate could not be
/// recorded (no memory for its entry), every account with no entry is
/// refused as locked out, so a miss that was not counted never lets a
/// finger through.
pub(crate) struct AccountGates(KVec<AccountGate>, bool);

impl AccountGates {
    pub(crate) const fn new() -> Self {
        AccountGates(KVec::new(), false)
    }

    fn get(&self, uid: u32) -> AccountGate {
        self.0.iter().find(|g| g.uid == uid).copied().unwrap_or(AccountGate::new(uid))
    }

    fn entry(&mut self, uid: u32) -> Result<&mut AccountGate> {
        if let Some(i) = self.0.iter().position(|g| g.uid == uid) {
            return Ok(&mut self.0[i]);
        }
        if let Err(e) = self.0.push(AccountGate::new(uid), GFP_KERNEL) {
            self.1 = true;
            return Err(e.into());
        }
        let last = self.0.len() - 1;
        Ok(&mut self.0[last])
    }

    /// Whether a verify in `uid`'s domain may capture. `after_boot_asked`:
    /// `SEP_BIO_REQUIRE_PASSWORD` was called this boot.
    pub(crate) fn admit(&self, uid: u32, after_boot_asked: bool) -> core::result::Result<(), AccountRefusal> {
        if self.1 && !self.0.iter().any(|g| g.uid == uid) {
            return Err(AccountRefusal::Lockout);
        }
        let g = self.get(uid);
        if after_boot_asked && !g.password_since_boot {
            return Err(AccountRefusal::AfterBoot);
        }
        if g.locked {
            return Err(AccountRefusal::Lockout);
        }
        Ok(())
    }

    pub(crate) fn failures(&self, uid: u32) -> u32 {
        self.get(uid).failures
    }

    /// A definitive result in `uid`'s domain. A match the enclave answered
    /// for another user never reaches this: the verify refuses it as an
    /// enclave failure, which is not counted. Returns true when this miss locked the account (`limit` misses since
    /// its last match or password).
    pub(crate) fn record(&mut self, uid: u32, matched: bool, limit: u32) -> Result<bool> {
        let g = self.entry(uid)?;
        if matched {
            g.failures = 0;
            return Ok(false);
        }
        g.failures = g.failures.saturating_add(1);
        let newly = !g.locked && g.failures >= limit;
        g.locked |= newly;
        Ok(newly)
    }

    /// The enclave stopped matching in `uid`'s domain: locked until its
    /// password.
    pub(crate) fn lock(&mut self, uid: u32) -> Result<()> {
        self.entry(uid)?.locked = true;
        Ok(())
    }

    /// The enclave accepted `uid`'s own password (its bag's): its failed
    /// attempts and lockout end, and it no longer waits for a password after
    /// boot. No other account's state changes.
    pub(crate) fn password_verified(&mut self, uid: u32) -> Result<()> {
        let g = self.entry(uid)?;
        g.failures = 0;
        g.locked = false;
        g.password_since_boot = true;
        Ok(())
    }
}

/// Host-side copy of the macOS rules for one user's bag. Times are
/// CLOCK_BOOTTIME seconds, so time asleep counts, as it does on macOS.
///
/// Once the user bag is real the enclave enforces the part that matters (no
/// keys without the password after boot). This copy decides when to offer
/// Touch ID at all and when to send the lock.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Policy {
    state: BagState,
    last_unlock_s: Option<u64>,
    last_password_s: Option<u64>,
    last_biometry_s: Option<u64>,
    failed_matches: u32,
}

impl Policy {
    pub(crate) const fn at_boot() -> Policy {
        Policy {
            state: BagState::LockedSinceBoot,
            last_unlock_s: None,
            last_password_s: None,
            last_biometry_s: None,
            failed_matches: 0,
        }
    }

    pub(crate) fn state(&self) -> BagState {
        self.state
    }

    pub(crate) fn failed_matches(&self) -> u32 {
        self.failed_matches
    }

    pub(crate) fn since_password_s(&self, now_s: u64) -> Option<u64> {
        self.last_password_s.map(|t| now_s.saturating_sub(t))
    }

    pub(crate) fn since_unlock_s(&self, now_s: u64) -> Option<u64> {
        self.last_unlock_s.map(|t| now_s.saturating_sub(t))
    }

    /// The macOS rule set, in the order the lock screen should report it.
    pub(crate) fn biometry_allowed(&self, now_s: u64) -> core::result::Result<(), Refusal> {
        let Some(password) = self.last_password_s else {
            return Err(Refusal::PasswordSinceBoot);
        };
        if self.failed_matches >= MAX_FAILED_MATCHES {
            return Err(Refusal::FailedMatches);
        }
        let unlock = self.last_unlock_s.unwrap_or(password);
        if now_s.saturating_sub(unlock) > NO_UNLOCK_LIMIT_S {
            return Err(Refusal::NoUnlockIn48h);
        }
        let no_password = now_s.saturating_sub(password) > NO_PASSWORD_LIMIT_S;
        let no_biometry = self
            .last_biometry_s
            .map_or(true, |t| now_s.saturating_sub(t) > NO_BIOMETRY_LIMIT_S);
        if no_password && no_biometry {
            return Err(Refusal::NoPasswordIn156hAndNoBiometryIn4h);
        }
        Ok(())
    }

    /// The enclave accepted the password: the only way out of every refusal,
    /// the lockout included (macOS sends no separate clear).
    pub(crate) fn password_unlocked(&mut self, now_s: u64) {
        self.state = BagState::Unlocked;
        self.last_unlock_s = Some(now_s);
        self.last_password_s = Some(now_s);
        self.failed_matches = 0;
    }

    /// A match unlocked the bag. Refused (and nothing changes) when the
    /// rules do not allow Touch ID now.
    pub(crate) fn biometry_unlocked(&mut self, now_s: u64) -> core::result::Result<(), Refusal> {
        self.biometry_allowed(now_s)?;
        self.state = BagState::Unlocked;
        self.last_unlock_s = Some(now_s);
        self.last_biometry_s = Some(now_s);
        self.failed_matches = 0;
        Ok(())
    }

    pub(crate) fn match_failed(&mut self) {
        self.failed_matches = self.failed_matches.saturating_add(1);
    }

    /// Screen lock. A zero grace period locks at once.
    pub(crate) fn screen_locked(&mut self, now_s: u64, grace_s: u32) -> EnclaveAction {
        match self.state {
            BagState::Unlocked if grace_s == 0 => {
                self.state = BagState::Locked;
                EnclaveAction::LockBag
            }
            BagState::Unlocked => {
                let grace = u64::from(grace_s.min(MAX_GRACE_S));
                self.state = BagState::Locking {
                    deadline_s: now_s.saturating_add(grace),
                };
                EnclaveAction::Nothing
            }
            _ => EnclaveAction::Nothing,
        }
    }

    /// Called from a timer and before every verify.
    pub(crate) fn tick(&mut self, now_s: u64) -> EnclaveAction {
        match self.state {
            BagState::Locking { deadline_s } if now_s >= deadline_s => {
                self.state = BagState::Locked;
                EnclaveAction::LockBag
            }
            _ => EnclaveAction::Nothing,
        }
    }

    /// Suspend locks at once, grace or not ("locks ... every time it goes to
    /// sleep" on a Mac laptop with Touch ID).
    pub(crate) fn suspending(&mut self) -> EnclaveAction {
        match self.state {
            BagState::Unlocked | BagState::Locking { .. } => {
                self.state = BagState::Locked;
                EnclaveAction::LockBag
            }
            _ => EnclaveAction::Nothing,
        }
    }

    /// Logout: as after a restart, only the password opens the bag again.
    pub(crate) fn logged_out(&mut self) -> EnclaveAction {
        let was_open = matches!(self.state, BagState::Unlocked | BagState::Locking { .. });
        *self = Policy::at_boot();
        if was_open {
            EnclaveAction::LockBag
        } else {
            EnclaveAction::Nothing
        }
    }
}

/// The UAPI `struct sep_keybag_unlock` (also used to create the bag).
#[repr(C)]
pub(crate) struct UnlockRequest {
    pub(crate) uid: u32,
    pub(crate) secret_len: u32,
    pub(crate) secret: [u8; SECRET_MAX],
}

impl Drop for UnlockRequest {
    fn drop(&mut self) {
        crate::image::wipe(&mut self.secret);
    }
}

/// The UAPI `struct sep_keybag_lock`.
#[repr(C)]
pub(crate) struct LockRequest {
    pub(crate) uid: u32,
    pub(crate) reason: u32,
    pub(crate) grace_s: u32,
    pub(crate) reserved: u32,
}

pub(crate) const LOCK_REASON_SCREEN: u32 = 1;
pub(crate) const LOCK_REASON_SUSPEND: u32 = 2;
pub(crate) const LOCK_REASON_LOGOUT: u32 = 3;

/// The UAPI `struct sep_keybag_state`.
#[repr(C)]
pub(crate) struct StateReply {
    pub(crate) uid: u32,
    pub(crate) bag_state: u32,
    /// 0 when Touch ID may be offered, otherwise a `Refusal`.
    pub(crate) biometry: u32,
    pub(crate) failed_matches: u32,
    /// `u64::MAX` when there was none since boot.
    pub(crate) since_password_s: u64,
    pub(crate) since_unlock_s: u64,
    /// The enclave's own state word from GET_DEVICE_STATE.
    pub(crate) enclave_lock_state: u32,
    /// The enclave's lock phase from GET_DEVICE_STATE.
    pub(crate) lock_phase: u32,
}

/// The UAPI `struct sep_keybag_change`.
#[repr(C)]
pub(crate) struct ChangeRequest {
    pub(crate) uid: u32,
    pub(crate) old_len: u32,
    pub(crate) new_len: u32,
    pub(crate) reserved: u32,
    pub(crate) old_secret: [u8; SECRET_MAX],
    pub(crate) new_secret: [u8; SECRET_MAX],
}

impl Drop for ChangeRequest {
    fn drop(&mut self) {
        crate::image::wipe(&mut self.old_secret);
        crate::image::wipe(&mut self.new_secret);
    }
}

static_assert!(core::mem::size_of::<UnlockRequest>() == 8 + SECRET_MAX);
static_assert!(core::mem::size_of::<LockRequest>() == 16);
static_assert!(core::mem::size_of::<StateReply>() == 40);
static_assert!(core::mem::size_of::<ChangeRequest>() == 16 + 2 * SECRET_MAX);

// SAFETY: these C-layout structures contain no padding with uninitialised
// bytes, and every bit pattern of each integer/byte member is valid.
unsafe impl kernel::transmute::FromBytes for UnlockRequest {}
unsafe impl kernel::transmute::FromBytes for LockRequest {}
unsafe impl kernel::transmute::FromBytes for StateReply {}
unsafe impl kernel::transmute::FromBytes for ChangeRequest {}
unsafe impl kernel::transmute::AsBytes for StateReply {}

const IOC_MAGIC: u32 = 0xB1;
pub(crate) const IOC_STATE: u32 = kernel::ioctl::_IOWR::<StateReply>(IOC_MAGIC, 0x30);
pub(crate) const IOC_UNLOCK: u32 = kernel::ioctl::_IOW::<UnlockRequest>(IOC_MAGIC, 0x31);
pub(crate) const IOC_LOCK: u32 = kernel::ioctl::_IOW::<LockRequest>(IOC_MAGIC, 0x32);
pub(crate) const IOC_CHANGE: u32 = kernel::ioctl::_IOW::<ChangeRequest>(IOC_MAGIC, 0x33);
pub(crate) const IOC_CREATE: u32 = kernel::ioctl::_IOW::<UnlockRequest>(IOC_MAGIC, 0x34);
pub(crate) const IOC_EXPORT: u32 = kernel::ioctl::_IOWR::<BagBlob>(IOC_MAGIC, 0x35);
pub(crate) const IOC_IMPORT: u32 = kernel::ioctl::_IOW::<BagBlob>(IOC_MAGIC, 0x36);

/// The largest wrapped user bag `EXPORT`/`IMPORT` carry. A fresh variant-5
/// user bag wraps to 1504 bytes; the bound leaves room for the class keys a
/// bag gains as it is used.
pub(crate) const BAG_BLOB_MAX: usize = 4096;

/// The UAPI `struct sep_keybag_blob`: a user's wrapped bag. It holds no
/// secret: the enclave wrapped it under a key entangled with its own UID
/// key and the bag opens only with the user's password.
/// Only its layout is used: the ioctl handlers copy it to the heap.
#[repr(C)]
#[allow(dead_code)]
pub(crate) struct BagBlob {
    pub(crate) uid: u32,
    pub(crate) len: u32,
    pub(crate) data: [u8; BAG_BLOB_MAX],
}
static_assert!(core::mem::size_of::<BagBlob>() == 8 + BAG_BLOB_MAX);
// SAFETY: C layout, no padding, every bit pattern valid.
unsafe impl kernel::transmute::FromBytes for BagBlob {}
// SAFETY: as above.
unsafe impl kernel::transmute::AsBytes for BagBlob {}

/// `struct sep_keybag_blob`'s uid and len, read from a copy of the whole
/// struct (the ioctl handlers keep the 4 KiB blob on the heap).
fn blob_uid(blob: &[u8]) -> u32 {
    u32::from_ne_bytes([blob[0], blob[1], blob[2], blob[3]])
}
fn blob_len(blob: &[u8]) -> usize {
    u32::from_ne_bytes([blob[4], blob[5], blob[6], blob[7]]) as usize
}

/// The largest sealing-key record `SEP_BIO_FDE_*` carry.
pub(crate) const FDE_RECORD_MAX: usize = 2048;
/// The largest volume secret the enclave seals (a LUKS2 key-slot secret).
pub(crate) const FDE_SECRET_MAX: usize = 64;
/// `ephemeral point (65) || ciphertext || tag (16)` for the largest secret.
pub(crate) const FDE_SEALED_MAX: usize = 256;

/// Magic and version at the front of every sealed FDE plaintext.
const FDE_BINDING_MAGIC: [u8; 8] = *b"AURFDEO1";
/// Magic followed by the 16-byte OS install identity, then the secret.
const FDE_BINDING_LEN: usize = FDE_BINDING_MAGIC.len() + 16;

/// Frames a volume secret with the OS install identity it is sealed under.
/// The frame sits inside the ECIES envelope, so the enclave's AEAD covers it.
pub(crate) fn fde_bind(os: &[u8; 16], secret: &[u8]) -> Result<KVec<u8>> {
    if secret.is_empty() || secret.len() > FDE_SECRET_MAX {
        return Err(EINVAL);
    }
    let mut v = KVec::with_capacity(FDE_BINDING_LEN + secret.len(), GFP_KERNEL)?;
    v.extend_from_slice(&FDE_BINDING_MAGIC, GFP_KERNEL)?;
    v.extend_from_slice(os, GFP_KERNEL)?;
    v.extend_from_slice(secret, GFP_KERNEL)?;
    Ok(v)
}

/// The secret inside a frame made by [`fde_bind`], if it was bound to `os`:
/// `EXDEV` for a secret sealed under another OS install, `EKEYREJECTED` for a
/// plaintext without the frame (not sealed by this driver).
pub(crate) fn fde_unbind<'a>(os: &[u8; 16], framed: &'a [u8]) -> Result<&'a [u8]> {
    if framed.len() <= FDE_BINDING_LEN
        || framed.len() > FDE_BINDING_LEN + FDE_SECRET_MAX
        || framed[..FDE_BINDING_MAGIC.len()] != FDE_BINDING_MAGIC
    {
        return Err(EKEYREJECTED);
    }
    if framed[FDE_BINDING_MAGIC.len()..FDE_BINDING_LEN] != os[..] {
        return Err(EXDEV);
    }
    Ok(&framed[FDE_BINDING_LEN..])
}

/// The UAPI `struct sep_fde_key`: a sealing key made under `uid`'s bag.
#[repr(C)]
pub(crate) struct FdeKey {
    pub(crate) uid: u32,
    pub(crate) record_len: u32,
    pub(crate) record: [u8; FDE_RECORD_MAX],
}

/// The UAPI `struct sep_fde_seal`, for both SEAL and UNSEAL.
#[repr(C)]
pub(crate) struct FdeSeal {
    pub(crate) uid: u32,
    pub(crate) record_len: u32,
    pub(crate) secret_len: u32,
    pub(crate) sealed_len: u32,
    pub(crate) secret: [u8; FDE_SECRET_MAX],
    pub(crate) sealed: [u8; FDE_SEALED_MAX],
    pub(crate) record: [u8; FDE_RECORD_MAX],
}

impl Drop for FdeSeal {
    fn drop(&mut self) {
        crate::image::wipe(&mut self.secret);
    }
}

static_assert!(core::mem::size_of::<FdeKey>() == 8 + FDE_RECORD_MAX);
static_assert!(
    core::mem::size_of::<FdeSeal>() == 16 + FDE_SECRET_MAX + FDE_SEALED_MAX + FDE_RECORD_MAX
);
// SAFETY: C layout, no padding, every bit pattern valid.
unsafe impl kernel::transmute::FromBytes for FdeKey {}
// SAFETY: as above.
unsafe impl kernel::transmute::AsBytes for FdeKey {}
// SAFETY: as above.
unsafe impl kernel::transmute::FromBytes for FdeSeal {}
// SAFETY: as above.
unsafe impl kernel::transmute::AsBytes for FdeSeal {}

pub(crate) const IOC_FDE_CREATE: u32 = kernel::ioctl::_IOWR::<FdeKey>(IOC_MAGIC, 0x37);
pub(crate) const IOC_FDE_SEAL: u32 = kernel::ioctl::_IOWR::<FdeSeal>(IOC_MAGIC, 0x38);
pub(crate) const IOC_FDE_UNSEAL: u32 = kernel::ioctl::_IOWR::<FdeSeal>(IOC_MAGIC, 0x39);

/// Checks a SEAL/UNSEAL request: the user, the record, and on SEAL the
/// secret, on UNSEAL the sealed blob.
pub(crate) fn parse_fde(req: &FdeSeal, seal: bool) -> Result<crate::sks::DesignateUser> {
    let record_len = req.record_len as usize;
    let secret_len = req.secret_len as usize;
    let sealed_len = req.sealed_len as usize;
    if req.uid < MIN_UID || req.uid > i32::MAX as u32 || record_len == 0 || record_len > FDE_RECORD_MAX {
        return Err(EINVAL);
    }
    if seal && (secret_len == 0 || secret_len > FDE_SECRET_MAX || sealed_len != 0) {
        return Err(EINVAL);
    }
    if !seal && (sealed_len == 0 || sealed_len > FDE_SEALED_MAX || secret_len != 0) {
        return Err(EINVAL);
    }
    crate::sks::DesignateUser::new(req.uid as i32).ok_or(EINVAL)
}

pub(crate) fn is_ioctl(cmd: u32) -> bool {
    matches!(
        cmd,
        IOC_STATE
            | IOC_UNLOCK
            | IOC_LOCK
            | IOC_CHANGE
            | IOC_CREATE
            | IOC_EXPORT
            | IOC_IMPORT
            | IOC_FDE_CREATE
            | IOC_FDE_SEAL
            | IOC_FDE_UNSEAL
    )
}

/// The requests a password unlock in the initrd needs: load the bag saved in
/// the volume's token, unlock it with the typed password, open the sealed
/// key-slot secret, lock the bag again, and read its state. Enrolment and
/// password changes (create, change, export, new or re-sealed keys) wait for
/// the real root, where the host state and Touch ID are attached.
pub(crate) fn is_initrd_ioctl(cmd: u32) -> bool {
    matches!(
        cmd,
        IOC_STATE | IOC_IMPORT | IOC_UNLOCK | IOC_LOCK | IOC_FDE_UNSEAL
    )
}

/// Checks an unlock/create request and returns the user and the secret.
pub(crate) fn parse_unlock(
    req: &UnlockRequest,
    allow_empty: bool,
) -> Result<(crate::sks::DesignateUser, &[u8])> {
    let len = req.secret_len as usize;
    if (!allow_empty && len == 0)
        || len > SECRET_MAX
        || req.uid < MIN_UID
        || req.uid > i32::MAX as u32
    {
        return Err(EINVAL);
    }
    let user = bag_designation(req.uid)?;
    Ok((user, &req.secret[..len]))
}

pub(crate) fn parse_lock(req: &LockRequest) -> Result<(u32, u32, u32)> {
    if req.reserved != 0 || req.uid < MIN_UID || req.uid > i32::MAX as u32 {
        return Err(EINVAL);
    }
    match req.reason {
        LOCK_REASON_SCREEN | LOCK_REASON_SUSPEND | LOCK_REASON_LOGOUT => {}
        _ => return Err(EINVAL),
    }
    Ok((req.uid, req.reason, req.grace_s.min(MAX_GRACE_S)))
}

/// Whether this UAPI request is an explicit, no-grace key-bag lock.
///
/// Only a screen lock may retain keys for a requested grace period.  Apple
/// documents sleep and logout as immediate/password-required boundaries, and
/// the UAPI promises the same for suspend and logout.
pub(crate) fn lock_is_immediate(reason: u32, grace_s: u32) -> bool {
    reason != LOCK_REASON_SCREEN || grace_s == 0
}

pub(crate) fn parse_change(
    req: &ChangeRequest,
) -> Result<(crate::sks::DesignateUser, &[u8], &[u8])> {
    let old_len = req.old_len as usize;
    let new_len = req.new_len as usize;
    if req.reserved != 0
        || old_len == 0
        || old_len > SECRET_MAX
        || new_len == 0
        || new_len > SECRET_MAX
        || req.uid < MIN_UID
        || req.uid > i32::MAX as u32
    {
        return Err(EINVAL);
    }
    let user = bag_designation(req.uid)?;
    Ok((user, &req.old_secret[..old_len], &req.new_secret[..new_len]))
}

pub(crate) fn state_reply(uid: u32, p: &Policy, now_s: u64) -> StateReply {
    StateReply {
        uid,
        bag_state: p.state().uapi(),
        biometry: match p.biometry_allowed(now_s) {
            Ok(()) => 0,
            Err(r) => r.uapi(),
        },
        failed_matches: p.failed_matches(),
        since_password_s: p.since_password_s(now_s).unwrap_or(u64::MAX),
        since_unlock_s: p.since_unlock_s(now_s).unwrap_or(u64::MAX),
        enclave_lock_state: 0,
        lock_phase: 0,
    }
}

impl crate::SepData {
    fn userbag_request(
        &self,
        name: &'static CStr,
        body: crate::image::Body,
        encode: impl FnOnce(
            crate::sks::Sequence,
            crate::sks::ImageLen,
        ) -> Result<kernel::soc::apple::mailbox::Message>,
    ) -> Result<crate::SksRequest> {
        let img =
            crate::image::build_request(self.sks_ipc_version(), self.sks_timestamp_us(), &body)?;
        let len = self.sks_image_len(&img)?;
        Ok(crate::SksRequest {
            name,
            msg: encode(self.sks_next_seq(), len)?,
            img,
        })
    }

    fn userbag_body<'a>(&self, name: &CStr, out: &'a crate::SksOutcome) -> Result<&'a [u8]> {
        let body = self.sks_report_response(name, out);
        if body.is_none() {
            dev_info_ratelimited!(self.dev, "userbag: {}: no usable response (status {})\n", name, out.reply.status);
        }
        body.ok_or(EPROTO)
    }

    /// Logs a reply the decoders refused: which step, its length and its
    /// lead word. Nothing else of it, since it may carry key-bag material.
    fn userbag_refused(&self, step: &str, body: &[u8]) -> Error {
        // Length and status only: the replies refused here (create,
        // change-secret, the lock steps) can carry key-bag material.
        dev_info_ratelimited!(
            self.dev,
            "userbag: {}: reply refused, {} bytes, lead word {:?}\n",
            step,
            body.len(),
            crate::image::operation_status(body)
        );
        EPROTO
    }

    fn userbag_transition(
        &self,
        user: crate::sks::DesignateUser,
        state: TransitionState,
        flags: u64,
        secret: &[u8],
    ) -> Result<()> {
        let handle = user.special_handle().value();
        self.sks_step(crate::sks::SKS_DEVICE_STATE_NAME, |_healthy| {
            self.userbag_request(
                crate::sks::SKS_DEVICE_STATE_NAME,
                encode_transition(handle, state, flags, secret)?,
                |seq, len| Ok(crate::sks::encode_sks_device_state_transition(seq, len)),
            )
        })
        .map(|_| ())
        .ok_or(EACCES)
    }

    /// Whether `user`'s designation slot already names the loaded `bag`.
    fn userbag_designation_names(&self, user: crate::sks::DesignateUser, bag: crate::sks::KeyBagHandle) -> bool {
        let Some(loaded) = self.sks_read_uuid(bag) else {
            return false;
        };
        let Some(out) = self.sks_send(self.sks_req_copy_uuid_special(user.special_handle())) else {
            return false;
        };
        out.reply.status == 0 && self.sks_uuid_from_reply(&out) == Some(loaded)
    }

    /// Ends a bag user's Touch ID preparation: deletes its unlock evaluation
    /// in the enclave and wipes the handle.
    fn userbag_dispose_touch(&self, mut handle: [u8; crate::scrd::SCRD_ACM_HANDLE_LEN]) {
        let _ = self.delete_unlock_evaluation(&handle);
        crate::image::wipe(&mut handle);
    }

    pub(crate) fn userbag_sepos13(&self) -> bool {
        matches!(self.profile.key_store, crate::profile::KeyStore::Sepos13 { .. })
    }

    /// Variant 5 unloads a bag once it is designated and addresses it by its
    /// designation from then on. Its entry in `user_bags` holds only the
    /// user's Touch ID preparation and catacomb state; nothing unloads it.
    fn userbag_track_designated(&self, user: crate::sks::DesignateUser) -> Result<()> {
        self.user_bags.lock().track_designated(user.special_handle().value())
    }

    /// A lock of `user`'s bag (variant 5): its contexts and its Touch ID
    /// preparation end before the store is asked, whatever it answers.
    fn userbag_end_touch(&self, user: crate::sks::DesignateUser) {
        // Retained matches for this bag's keys end with the lock.
        if let Some(uid) = u32::try_from(-user.special_handle().value()).ok().and_then(|id| id.checked_sub(USER_BAG_BASE)) {
            self.revoke_bag_contexts(uid);
        }
        let touch = self.user_bags.lock().end_unlock(user.special_handle().value());
        if let Some(t) = touch {
            self.userbag_dispose_touch(t);
        }
        self.userbag_cancel_subject_capture(user);
    }

    /// After a lock of `user`'s bag: a fingerprint prompt waiting in that
    /// account's domain ends as a cancel ends it. A retry asks for the
    /// password, since the preparation is gone; a match already under way
    /// is not reported (`userbag_subject_current`).
    fn userbag_cancel_subject_capture(&self, user: crate::sks::DesignateUser) {
        let mine = (*self.bio_subject.lock()).is_some_and(|s| s.user == -user.special_handle().value());
        if mine && !self.key_touch_active.load(kernel::sync::atomic::Relaxed) && self.bio_cancel_capture() {
            dev_dbg!(self.dev, "userbag: ended a fingerprint prompt for {}'s locked bag\n", user.special_handle().value());
        }
    }

    /// After a lock's requests, whatever the store answered. The 13.5 lock
    /// takes up to `FIRES` seconds of timer fires: a context authenticated
    /// or a password unlock made in that window would outlive the lock, so
    /// the bag's contexts are revoked again and its generation moves on
    /// once more, dropping any Touch ID preparation made meanwhile.
    fn userbag_lock_settled(&self, user: crate::sks::DesignateUser) {
        if let Some(uid) = u32::try_from(-user.special_handle().value()).ok().and_then(|id| id.checked_sub(USER_BAG_BASE)) {
            self.revoke_bag_contexts(uid);
        }
        let touch = self.user_bags.lock().end_unlock(user.special_handle().value());
        if let Some(t) = touch {
            self.userbag_dispose_touch(t);
        }
    }

    /// The bag's lock generation now (see `LoadedBags`), for a password
    /// authentication to hand to `userbag_refresh_touch_13`.
    pub(crate) fn userbag_generation(&self, user: crate::sks::DesignateUser) -> Option<u64> {
        self.user_bags.lock().generation(user.special_handle().value())
    }

    /// Whether `subject`'s bag has not been locked or logged out since the
    /// subject was taken: a match for it may be reported.
    pub(crate) fn userbag_subject_current(&self, subject: &crate::BioSubject) -> bool {
        self.user_bags.lock().generation(-subject.user) == Some(subject.gen)
    }

    /// Opens a user's bag through the captured device-state transition. The
    /// 13.5 store first unlocks the loaded bag itself.
    pub(crate) fn userbag_unlock(
        &self,
        user: crate::sks::DesignateUser,
        secret: &[u8],
    ) -> Result<()> {
        // Taken before the store is asked: a lock that runs after this
        // unlock moves it on, and the preparation below is then dropped.
        let gen = self.user_bags.lock().generation(user.special_handle().value());
        if !self.userbag_sepos13() {
            self.userbag_transition(user, TransitionState::Unlocked, 0, secret)?;
            self.userbag_refresh_touch_13(user, secret, gen);
            return Ok(());
        }
        {
            let mut bags = self.user_bags.lock();
            let bag = bags.get(user.special_handle().value()).ok_or(ENOENT)?;
            self.userbag_loaded_lock_state_13(bag, TransitionState::Unlocked, secret)?;
            self.userbag_transition(user, TransitionState::Unlocked, 0, secret)?;
            // The store has the bag unlocked again: a hold from a lock it
            // never confirmed ends.
            bags.release_hold(user.special_handle().value());
        }
        // The password is accepted; Touch ID for this user is a bonus that
        // never fails the unlock.
        self.userbag_refresh_touch_13(user, secret, gen);
        Ok(())
    }

    /// Makes a fresh Touch ID preparation for `user` after its password was
    /// accepted (a bag unlock, or a bag context's password authentication).
    ///
    /// Loading the user's catacomb resets the enclave's biometry lockout for
    /// that user, which invalidates a preparation made before it. So the
    /// catacomb is loaded first (`userbag_writer_for_restore`); only if that
    /// fails does the first touch find the preparation stale (see
    /// `userbag_touch_subject`).
    ///
    /// `gen` is the bag's lock generation from before the password went to
    /// the store: the preparation is kept only if no lock came since.
    pub(crate) fn userbag_refresh_touch_13(&self, user: crate::sks::DesignateUser, secret: &[u8], gen: Option<u64>) {
        if !self.profile.per_user_keybags() {
            return;
        }
        let uid = u32::try_from(-user.special_handle().value())
            .ok()
            .and_then(|id| id.checked_sub(USER_BAG_BASE));
        // The account's own password: its Touch ID failed attempts and
        // lockout end, and its wait for a password after boot. No other
        // account's state, and not the configured user's, changes.
        if let Some(uid) = uid {
            if self.account_gates.lock().password_verified(uid).is_err() {
                dev_warn_ratelimited!(self.dev, "userbag: could not re-arm Touch ID for uid {} after its password\n", uid);
            }
        }
        if let Some(uid) = uid {
            if let Some(_writer) = self.userbag_writer_for_restore(user, uid) {
                let mut bags = self.user_bags.lock();
                let _ = self.userbag_restore_13(&mut bags, user, uid);
            }
        }
        // Prepared without `user_bags` held: a touch takes `catacomb_writer`
        // before `user_bags`, so this must not take them the other way round.
        let touch = self.userbag_prepare_touch_13(user, secret);
        let dispose = self.user_bags.lock().store_touch(user.special_handle().value(), gen, touch);
        if let Some(t) = dispose {
            self.userbag_dispose_touch(t);
        }
    }

    /// `catacomb_writer`, to load `uid`'s catacomb before a password makes
    /// their Touch ID preparation. A fingerprint wait holds the lock for as
    /// long as its prompt lasts, and a lock screen runs that prompt beside
    /// the password one; loading the catacomb later, at the first touch,
    /// makes the preparation stale, and that touch would need the password
    /// once more. So on the first password since the bag was loaded, a
    /// waiting capture of this account's own verify is ended as a cancel
    /// ends it (fprintd may retry) and the lock is awaited for at most
    /// `WORKER_EXIT_WAIT_MS`. A key's touch, and another account's prompt,
    /// are not ended. None when nothing is left to load or the lock stayed
    /// held.
    fn userbag_writer_for_restore(&self, user: crate::sks::DesignateUser, uid: u32) -> Option<kernel::sync::MutexGuard<'_, ()>> {
        let pending = self.user_bags.lock().entry(user.special_handle().value()).is_some_and(|e| !e.restored);
        if !pending {
            return None;
        }
        if let Some(writer) = self.catacomb_writer.try_lock() {
            return Some(writer);
        }
        if crate::catacomb::is_absent(crate::catacomb::Slot::BagUser(uid)) || self.key_touch_active.load(kernel::sync::atomic::Relaxed) {
            return None;
        }
        // Only this account's own prompt (its lock screen) is ended; another
        // account's, or the configured user's, keeps waiting, and this
        // account's Touch ID needs the password once more instead.
        if crate::bio::verify_account(&self.bio_session.lock()) != Some(uid) {
            dev_info_ratelimited!(self.dev,
                "userbag: another prompt holds Touch ID; uid {} needs the password once more\n", uid);
            return None;
        }
        if self.bio_cancel_capture() {
            dev_dbg!(self.dev, "userbag: ended a waiting fingerprint prompt to load uid {}'s templates\n", uid);
        }
        let mut waited: u32 = 0;
        while waited < crate::WORKER_EXIT_WAIT_MS {
            kernel::time::delay::fsleep(kernel::time::Delta::from_millis(20));
            waited += 20;
            if let Some(writer) = self.catacomb_writer.try_lock() {
                return Some(writer);
            }
        }
        dev_info_ratelimited!(self.dev,
            "userbag: a capture still held Touch ID after {} ms; uid {} needs the password once more\n",
            crate::WORKER_EXIT_WAIT_MS, uid);
        None
    }

    /// After a password unlock on the 13.5 store: loads the user's catacomb
    /// from its file and makes the Touch ID preparation (see `LoadedBags`).
    /// None when the user has no templates or the enclave refuses.
    fn userbag_prepare_touch_13(
        &self,
        user: crate::sks::DesignateUser,
        secret: &[u8],
    ) -> Option<[u8; crate::scrd::SCRD_ACM_HANDLE_LEN]> {
        // The catacomb was loaded before this (`userbag_refresh_touch_13`),
        // or is loaded at the first Touch ID use under `catacomb_writer`.
        let id = -user.special_handle().value();
        let uid = u32::try_from(id).ok()?.checked_sub(USER_BAG_BASE)?;
        let (handle, status) = self.key_context_for(id, Some((user.special_handle(), secret))).ok()?;
        let ready = status == 0
            && matches!(self.scrd_command(&crate::scrd::scrd_verify_touchid_enrollment(&handle)),
                Some((0, ref reply)) if reply.get(..4) == Some(&1u32.to_le_bytes()));
        if !ready {
            self.userbag_dispose_touch(handle);
            dev_info_ratelimited!(self.dev, "userbag: no Touch ID for uid {}: the preparation was refused\n", uid);
            return None;
        }
        dev_dbg!(self.dev, "userbag: Touch ID and enrolment ready for uid {}\n", uid);
        Some(handle)
    }

    /// Loads a bag user's catacomb from its file once per load of their bag.
    /// Called with `catacomb_writer` held, before their first match or
    /// enrolment. A user who never enrolled has neither a component nor a
    /// file: nothing to load. Either one without the other is not that.
    fn userbag_restore_13(&self, bags: &mut LoadedBags, user: crate::sks::DesignateUser, uid: u32) -> bool {
        // Only reached after the bag's password (a Touch ID preparation
        // exists), so starting a bag afresh never lets a finger in: it only
        // costs the owner their enrolled fingers.
        let Some(entry) = bags.entry(user.special_handle().value()) else {
            return false;
        };
        if entry.restored {
            return true;
        }
        let id = -user.special_handle().value();
        let Some(raw) = self.read_component_states() else {
            return false;
        };
        let states = crate::sbio::ComponentStates::new(&raw);
        let state = states.state_for(id);
        let slot = crate::catacomb::Slot::BagUser(uid);
        let master_active = states
            .state_for(crate::sbio::CatacombUser::MASTER.value())
            .is_some_and(|s| s & crate::sbio::COMPONENT_STATE_ACTIVE != 0);
        let plan = bag_restore_plan(state.is_some(), !crate::catacomb::is_absent(slot), master_active);
        if plan == BagRestore::StartFresh {
            // The loaded master lists nothing for this user, so its saved
            // file predates the enclave's current templates: a kernel without
            // per-user bags saved the master since, or the enclave was reset.
            // Nothing in it can load; the next enrolment replaces it.
            dev_info_ratelimited!(
                self.dev,
                "userbag: uid {}'s saved fingerprints are not in the enclave's templates any more (another kernel saved them since); its Touch ID starts afresh: enrol again\n",
                uid
            );
        } else if plan == BagRestore::Refuse {
            dev_info_ratelimited!(self.dev, "userbag: no Touch ID for uid {}: a saved catacomb but no loaded master to check it against\n", uid);
            return false;
        } else if plan == BagRestore::Load {
            let outcome = self.restore_catacomb(state, id, slot, c"bag user catacomb");
            if matches!(outcome, crate::RestoreOutcome::LoadedEmpty) {
                // The file loaded, but its fingerprints did not come back.
                // As for a stale file above: the bag stays usable, so the
                // owner can enrol again, and nothing in it can match.
                dev_warn_ratelimited!(
                    self.dev,
                    "userbag: uid {}'s saved fingerprints loaded empty (cold-transition answer, no identities listed); its Touch ID starts afresh: enrol again\n",
                    uid
                );
            } else if !matches!(outcome, crate::RestoreOutcome::AlreadyActive | crate::RestoreOutcome::Restored) {
                if matches!(outcome, crate::RestoreOutcome::NoStoredFile) {
                    dev_info_ratelimited!(
                        self.dev,
                        "userbag: no Touch ID for uid {}: the enclave expects its saved catacomb and the file is missing; restore the file (it is not recreated)\n",
                        uid
                    );
                } else {
                    dev_info_ratelimited!(self.dev, "userbag: no Touch ID for uid {}: its catacomb did not load ({:?})\n", uid, outcome);
                }
                return false;
            }
            // Loading it resets the enclave's biometry lockout for the user,
            // which invalidates a Touch ID preparation made before it: that
            // one goes, and the next password makes a valid one
            // (`userbag_refresh_touch_13`).
            if matches!(outcome, crate::RestoreOutcome::Restored | crate::RestoreOutcome::LoadedEmpty) {
                if let Some(t) = entry.touch.take() {
                    self.userbag_dispose_touch(t);
                    dev_info_ratelimited!(self.dev,
                        "userbag: Touch ID for uid {} needs the password once more: its templates loaded after the unlock\n", uid);
                }
            }
        }
        entry.restored = true;
        true
    }

    /// The subject of an enrolment or a verify for the Unix account `uid`
    /// (a store with per-user bags): that user's own domain when their bag
    /// is loaded. Refused while it is loaded but not unlocked by the password
    /// since its last lock, as macOS asks for the password then, and while it
    /// is not loaded when the account has an enrolment of its own. None (no
    /// bag and no enrolment of its own) keeps the configured user.
    pub(crate) fn userbag_bio_subject(&self, uid: u32) -> Result<Option<crate::BioSubject>> {
        if !self.profile.per_user_keybags() || uid < MIN_UID {
            return Ok(None);
        }
        let user = bag_designation(uid)?;
        let mut bags = self.user_bags.lock();
        if bags.get(user.special_handle().value()).is_none() {
            let file = !crate::catacomb::is_absent(crate::catacomb::Slot::BagUser(uid));
            return match unloaded_bag_plan(file) {
                UnloadedBag::Shared => Ok(None),
                UnloadedBag::Refuse => {
                    dev_info_ratelimited!(
                        self.dev,
                        "userbag: uid {}'s fingerprints are in its own key bag, which is not loaded: refused until its password\n",
                        uid
                    );
                    Err(EACCES)
                }
            };
        }
        if bags.touch(user.special_handle().value()).is_none() || !self.userbag_restore_13(&mut bags, user, uid) {
            return Err(EACCES);
        }
        let gen = bags.generation(user.special_handle().value()).ok_or(EACCES)?;
        Ok(Some(crate::BioSubject { user: -user.special_handle().value(), uid, gen }))
    }

    /// The current subject's password-verified credential, for BEGIN_ENROL.
    pub(crate) fn userbag_subject_credential(&self) -> Option<[u8; crate::scrd::SCRD_ACM_HANDLE_LEN]> {
        let subject = (*self.bio_subject.lock())?;
        self.user_bags.lock().touch(-subject.user)
    }

    /// Touch ID for a key under `uid`'s bag (a store with per-user bags): the
    /// preparation must exist, i.e. the password has unlocked the bag since
    /// it last locked, and the enclave must still find it
    /// TouchIdEnrollment-satisfied.
    pub(crate) fn userbag_touch_subject(&self, uid: u32) -> Result<Option<crate::BioSubject>> {
        if !self.profile.per_user_keybags() {
            return Ok(None);
        }
        let user = bag_designation(uid)?;
        let handle = {
            let mut bags = self.user_bags.lock();
            let Some(handle) = bags.touch(user.special_handle().value()) else {
                return Err(EACCES);
            };
            if !self.userbag_restore_13(&mut bags, user, uid) {
                return Err(EACCES);
            }
            // Loading the catacomb just now dropped a preparation it made
            // stale (`userbag_restore_13`).
            if bags.touch(user.special_handle().value()).is_none() {
                return Err(EACCES);
            }
            (handle, bags.generation(user.special_handle().value()).ok_or(EACCES)?)
        };
        let (handle, gen) = handle;
        let ready = matches!(self.scrd_command(&crate::scrd::scrd_verify_touchid_enrollment(&handle)),
            Some((0, ref reply)) if reply.get(..4) == Some(&1u32.to_le_bytes()));
        if !ready {
            return Err(EACCES);
        }
        Ok(Some(crate::BioSubject { user: -user.special_handle().value(), uid, gen }))
    }

    fn userbag_loaded_lock_state_13(
        &self,
        bag: crate::sks::KeyBagHandle,
        state: TransitionState,
        secret: &[u8],
    ) -> Result<()> {
        let out = self
            .sks_step(crate::sks::SKS_LOCK_STATE_NAME, |_healthy| {
                self.userbag_request(
                    crate::sks::SKS_LOCK_STATE_NAME,
                    encode_loaded_lock_state_13(bag.value(), state, secret)?,
                    |seq, len| crate::sks::encode_sks_change_lock_state(seq, len).ok_or(EINVAL),
                )
            })
            .ok_or(EACCES)?;
        let body = self.userbag_body(crate::sks::SKS_LOCK_STATE_NAME, &out)?;
        if body.len() != 16 || crate::image::operation_status(body) != Some(0) {
            return Err(self.userbag_refused("loaded-bag lock state", body));
        }
        Ok(())
    }

    /// Locks the session and the loaded bag itself (13.5 store). If the
    /// store does not confirm the lock (a refused request, an unreadable
    /// reply, or no lock within the timer fires), the driver holds the bag
    /// locked: its keys are refused here (`userbag_key_admitted`) until an
    /// unlock of it succeeds, whatever the store still allows.
    fn userbag_lock_13(&self, user: crate::sks::DesignateUser, flags: u64) -> Result<()> {
        let locked = self.userbag_lock_13_steps(user, flags);
        self.userbag_lock_settled(user);
        if let Err(e) = &locked {
            if *e != ENOENT {
                let held = self.user_bags.lock().hold_locked(user.special_handle().value());
                // Cannot fail while the bag is loaded (`LoadedBags::insert`
                // reserved the room), and the lock needs it loaded.
                kernel::warn_on!(held.is_err());
                dev_info_ratelimited!(
                    self.dev,
                    "userbag: the store did not confirm {}'s lock ({:?}); its keys are refused until its next unlock\n",
                    user.special_handle().value(),
                    e
                );
            }
        }
        locked
    }

    /// Whether a key request under `user`'s bag may go to the store: not
    /// while the driver holds the bag locked (`userbag_lock_13`).
    pub(crate) fn userbag_key_admitted(&self, user: crate::sks::DesignateUser) -> Result<()> {
        if self.user_bags.lock().held_locked(user.special_handle().value()) {
            return Err(EACCES);
        }
        Ok(())
    }

    /// The 13.5 store's lock: the session and the loaded bag, then
    /// grace-timer fires until the store reports the bag locked. Both lock
    /// requests are accepted with the bag still usable: the store locks
    /// only when its grace timer fires, about 10 s later even for an
    /// immediate lock on M1. The store acts only on a fire it is sent, and
    /// on macOS the kernel sends them; nothing else on Linux does, so
    /// without these the bag would stay unlocked.
    fn userbag_lock_13_steps(&self, user: crate::sks::DesignateUser, flags: u64) -> Result<()> {
        const FIRES: u32 = 15;
        // Retained matches for this bag's keys end with the lock.
        if let Some(uid) = u32::try_from(-user.special_handle().value()).ok().and_then(|id| id.checked_sub(USER_BAG_BASE)) {
            self.revoke_bag_contexts(uid);
        }
        // Not held across the requests and the waits between fires: every
        // other bag and Touch ID path takes this lock.
        let (bag, touch) = {
            let mut bags = self.user_bags.lock();
            let bag = bags.get(user.special_handle().value()).ok_or(ENOENT)?;
            (bag, bags.end_unlock(user.special_handle().value()))
        };
        // Touch ID ends with the lock, whatever the store answers.
        if let Some(t) = touch {
            self.userbag_dispose_touch(t);
        }
        self.userbag_cancel_subject_capture(user);
        self.userbag_transition(user, TransitionState::Locked, flags, &[])?;
        self.userbag_loaded_lock_state_13(bag, TransitionState::Locked, &[])?;
        for fire in 0..FIRES {
            let out = self
                .sks_step(crate::sks::SKS_HANDLE_TIMER_FIRE_NAME, |_healthy| {
                    self.userbag_request(
                        crate::sks::SKS_HANDLE_TIMER_FIRE_NAME,
                        encode_timer_fire()?,
                        |seq, len| Ok(crate::sks::encode_sks_handle_timer_fire(seq, len)),
                    )
                })
                .ok_or(EACCES)?;
            let body = self.userbag_body(crate::sks::SKS_HANDLE_TIMER_FIRE_NAME, &out)?;
            // The bag is locked once a fire names it with the counter
            // moved off 0 (0 while its grace period runs).
            match decode_timer_fire_reply_count(body) {
                Some((h, count)) if h == user.special_handle().value() && count != 0 => {
                    dev_dbg!(self.dev, "userbag: {}'s bag locked after {} timer fires\n", h, fire + 1);
                    return Ok(());
                }
                Some(_) => {}
                None => return Err(self.userbag_refused("13.5 timer fire", body)),
            }
            kernel::time::delay::fsleep(kernel::time::Delta::from_millis(1000));
        }
        dev_info_ratelimited!(self.dev, "userbag: the store did not lock {}'s bag within {} s\n", user.special_handle().value(), FIRES);
        Err(ETIMEDOUT)
    }

    /// Logout on the 13.5 store: lock the session, then unload the bag. The
    /// caller exports it first; the next login imports it again.
    /// If the unload fails the bag stays tracked, so its hold and a later
    /// logout still apply to the copy the store keeps loaded.
    fn userbag_logout_13(&self, user: crate::sks::DesignateUser) -> Result<()> {
        let locked = self.userbag_lock_13(user, 0);
        let touch = self.user_bags.lock().end_unlock(user.special_handle().value());
        if let Some(t) = touch {
            self.userbag_dispose_touch(t);
        }
        let mut bags = self.user_bags.lock();
        if let Some(bag) = bags.get(user.special_handle().value()) {
            let unloaded = self.sks_send(self.sks_req_unload_keybag(bag));
            if !matches!(unloaded, Some(ref out) if out.reply.status == 0) {
                dev_info_ratelimited!(self.dev, "userbag: unloading {}'s bag at logout failed\n", user.special_handle().value());
                return Err(EIO);
            }
            // A preparation made since the take above goes with the bag.
            let late = bags.remove(user.special_handle().value()).and_then(|(_, t)| t);
            drop(bags);
            if let Some(t) = late {
                self.userbag_dispose_touch(t);
            }
        }
        locked
    }

    pub(crate) fn userbag_lock(
        &self,
        user: crate::sks::DesignateUser,
        screen_lock: bool,
        immediate: bool,
    ) -> Result<()> {
        // The 13.5 store locks as it unlocks: the device-state transition
        // (the variant-5 layout; flags 1 for a screen lock, 0 at once), then
        // the loaded bag. The transition alone leaves the bag usable.
        if self.userbag_sepos13() {
            // A screen lock that keeps the class keys for a grace period has
            // not been captured on this store: lock at once instead, so a
            // caller that does not check the result still gets a lock.
            if screen_lock && !immediate {
                dev_info_ratelimited!(
                    self.dev,
                    "userbag: no grace period on the 13.5 key store; locking at once\n"
                );
            }
            return self.userbag_lock_13(user, 0);
        }
        // Variant 5: this bag's contexts and Touch ID end with any lock,
        // including one with a grace period.
        self.userbag_end_touch(user);
        let locked = if immediate {
            let handle = user.special_handle().value();
            self.sks_step(crate::sks::SKS_LOCK_STATE_NAME, |_healthy| {
                self.userbag_request(
                    crate::sks::SKS_LOCK_STATE_NAME,
                    encode_explicit_lock(handle)?,
                    |seq, len| {
                        crate::sks::encode_sks_change_lock_state(seq, len).ok_or(EINVAL)
                    },
                )
            })
            .map(|_| ())
            .ok_or(EACCES)
        } else {
            self.userbag_transition(user, TransitionState::Locked, u64::from(screen_lock), &[])
        };
        self.userbag_lock_settled(user);
        locked
    }

    pub(crate) fn userbag_change_secret(
        &self,
        user: crate::sks::DesignateUser,
        old: &[u8],
        new: &[u8],
    ) -> Result<()> {
        let handle = user.special_handle().value();
        let sepos13 = self.userbag_sepos13();
        let out = self
            .sks_step(crate::sks::SKS_CHANGE_SECRET_NAME, |_healthy| {
                self.userbag_request(
                    crate::sks::SKS_CHANGE_SECRET_NAME,
                    if sepos13 {
                        encode_change_secret_13(handle, old, new)?
                    } else {
                        encode_change_secret(handle, old, new)?
                    },
                    |seq, len| Ok(crate::sks::encode_sks_change_secret(seq, len)),
                )
            })
            .ok_or(EACCES)?;
        let body = self.userbag_body(crate::sks::SKS_CHANGE_SECRET_NAME, &out)?;
        let ok = if sepos13 { decode_change_secret_reply_13(body) } else { decode_change_secret_reply(body) };
        if !ok {
            return Err(self.userbag_refused("change secret", body));
        }
        Ok(())
    }

    /// The designated user bag's wrapped container (`0x02` against `-uid`),
    /// for userspace to keep across reboots, as macOS saves it.
    pub(crate) fn userbag_export(&self, user: crate::sks::DesignateUser) -> Result<KVec<u8>> {
        let out = self.sks_send(self.sks_req_copy_keybag_special(user.special_handle())).ok_or(EACCES)?;
        let wrapped = self.wrapped_from_copy_reply(&out, c"a user bag").ok_or(EACCES)?;
        if wrapped.len() > BAG_BLOB_MAX {
            dev_info_ratelimited!(self.dev, "userbag: wrapped bag is {} bytes, more than {}\n", wrapped.len(), BAG_BLOB_MAX);
            return Err(E2BIG);
        }
        Ok(wrapped)
    }

    /// Loads a saved wrapped user bag and designates it as `-uid` again (it
    /// stays locked until the password unlocks it), then drops the temporary
    /// handle, in macOS's order.
    pub(crate) fn userbag_import(&self, user: crate::sks::DesignateUser, wrapped: &[u8]) -> Result<()> {
        // A bag still held (locked for a suspend, or a second session) is
        // only unlocked again: EBUSY, before a second copy is loaded. Variant
        // 5 refuses to designate a bag that is already designated.
        if self.user_bags.lock().get(user.special_handle().value()).is_some() {
            return Err(EBUSY);
        }
        let handle = self.sks_load_wrapped(wrapped).ok_or(EACCES)?;
        // The 13.5 store keeps a designation after its bag is unloaded and
        // refuses to designate the slot again: a second login in one boot
        // finds it already naming this bag.
        if self.userbag_sepos13() && self.userbag_designation_names(user, handle) {
            if let Err(e) = self.user_bags.lock().insert(user.special_handle().value(), handle) {
                let _ = self.sks_send(self.sks_req_unload_keybag(handle));
                return Err(e);
            }
            return Ok(());
        }
        let designated = self.sks_step(crate::sks::SKS_DESIGNATE_NAME, |_healthy| {
            self.userbag_request(
                crate::sks::SKS_DESIGNATE_NAME,
                encode_designate(self.profile.key_store, handle.value(), user.special_handle().value())?,
                |seq, len| crate::sks::encode_sks_designate(seq, len).ok_or(EINVAL),
            )
        });
        let valid = designated.as_ref().is_some_and(|out| {
            self.sks_report_response(crate::sks::SKS_DESIGNATE_NAME, out)
                .is_some_and(|body| decode_designate_reply(self.profile.key_store, body))
        });
        if valid && self.userbag_sepos13() {
            // Kept loaded for the session (see `LoadedBags`).
            if let Err(e) = self.user_bags.lock().insert(user.special_handle().value(), handle) {
                let _ = self.sks_send(self.sks_req_unload_keybag(handle));
                return Err(e);
            }
            return Ok(());
        }
        let _ = self.sks_send(self.sks_req_unload_keybag(handle));
        if !valid {
            dev_info_ratelimited!(self.dev, "userbag: designating the imported bag as {} failed\n", user.special_handle().value());
            return Err(EACCES);
        }
        self.userbag_track_designated(user)
    }

    pub(crate) fn userbag_create(
        &self,
        user: crate::sks::DesignateUser,
        secret: &[u8],
    ) -> Result<()> {
        let _healthy = self
            .sks_health_check(crate::sks::SKS_CREATE_NAME)
            .ok_or(EACCES)?;
        let sepos13 = self.userbag_sepos13();
        if sepos13 && self.user_bags.lock().get(user.special_handle().value()).is_some() {
            return Err(EBUSY);
        }
        let request = self.userbag_request(
            crate::sks::SKS_CREATE_NAME,
            if sepos13 { encode_create_13(secret)? } else { encode_create(secret)? },
            |seq, len| crate::sks::encode_sks_create(seq, len).ok_or(EINVAL),
        )?;
        let created = crate::xart_guard::keybag_create_window(|| self.sks_send(Ok(request)))
            .ok_or(EACCES)?;
        if created.reply.status != 0 {
            return Err(EACCES);
        }
        let body = self.userbag_body(crate::sks::SKS_CREATE_NAME, &created)?;
        let handle = if sepos13 { decode_create_reply_13(body) } else { decode_create_reply(body) }
            .ok_or_else(|| self.userbag_refused("create", body))?;

        let designated = self.sks_step(crate::sks::SKS_DESIGNATE_NAME, |_healthy| {
            self.userbag_request(
                crate::sks::SKS_DESIGNATE_NAME,
                encode_designate(self.profile.key_store, handle.value(), user.special_handle().value())?,
                |seq, len| crate::sks::encode_sks_designate(seq, len).ok_or(EINVAL),
            )
        });
        let valid = designated.as_ref().is_some_and(|out| {
            self.sks_report_response(crate::sks::SKS_DESIGNATE_NAME, out)
                .is_some_and(|body| decode_designate_reply(self.profile.key_store, body))
        });
        if !valid {
            let _ = self.sks_send(self.sks_req_unload_keybag(handle));
            return Err(EACCES);
        }
        if sepos13 {
            if let Err(e) = self.user_bags.lock().insert(user.special_handle().value(), handle) {
                let _ = self.sks_send(self.sks_req_unload_keybag(handle));
                return Err(e);
            }
        } else {
            self.userbag_track_designated(user)?;
        }
        // Copying the wrapped bag into a per-user durable store is phase 2.
        // Until then this ioctl establishes only the live designated bag.
        Ok(())
    }

    /// Tells the key store a grace timer is due (`0x2f`), as the Mac's own
    /// kernel does. True when the store locked `user`'s bag; false while its
    /// grace period has not ended (the store names no handle).
    pub(crate) fn userbag_timer_fire(&self, user: crate::sks::DesignateUser) -> Result<bool> {
        let out = self
            .sks_step(crate::sks::SKS_HANDLE_TIMER_FIRE_NAME, |_healthy| {
                self.userbag_request(
                    crate::sks::SKS_HANDLE_TIMER_FIRE_NAME,
                    encode_timer_fire()?,
                    |seq, len| Ok(crate::sks::encode_sks_handle_timer_fire(seq, len)),
                )
            })
            .ok_or(EACCES)?;
        let body = self.userbag_body(crate::sks::SKS_HANDLE_TIMER_FIRE_NAME, &out)?;
        match decode_timer_fire_reply(body) {
            Some(0) => Ok(false),
            Some(h) if h == user.special_handle().value() => Ok(true),
            fired => {
                dev_info_ratelimited!(self.dev, "userbag: timer fire answered {:?}, expected {}\n", fired, user.special_handle().value());
                Err(self.userbag_refused("timer fire", body))
            }
        }
    }

    /// The enclave's lock phase for `user`'s bag (0 unlocked, 1 locked,
    /// 2 locking, 5 asleep in grace), for the key self-tests.
    pub(crate) fn userbag_lock_phase(&self, user: crate::sks::DesignateUser) -> Result<u32> {
        Ok(self.userbag_state(user)?.lock_phase)
    }

    fn userbag_state(&self, user: crate::sks::DesignateUser) -> Result<GetState> {
        let handle = user.special_handle().value();
        let lock = self
            .sks_step(crate::sks::SKS_LOCK_STATE_NAME, |_healthy| {
                self.userbag_request(
                    crate::sks::SKS_LOCK_STATE_NAME,
                    encode_lock_query(handle)?,
                    |seq, len| crate::sks::encode_sks_change_lock_state(seq, len).ok_or(EINVAL),
                )
            })
            .ok_or(EACCES)?;
        let lock_body = self.userbag_body(crate::sks::SKS_LOCK_STATE_NAME, &lock)?;
        let _lock_state = decode_lock_query_reply(lock_body).ok_or_else(|| self.userbag_refused("lock-state query", lock_body))?;

        let state = self
            .sks_step(crate::sks::SKS_GET_DEVICE_STATE_NAME, |_healthy| {
                self.userbag_request(
                    crate::sks::SKS_GET_DEVICE_STATE_NAME,
                    encode_get_state(handle)?,
                    |seq, len| Ok(crate::sks::encode_sks_get_device_state(seq, len)),
                )
            })
            .ok_or(EACCES)?;
        let body = self.userbag_body(crate::sks::SKS_GET_DEVICE_STATE_NAME, &state)?;
        let state = decode_get_state_reply(body).ok_or_else(|| self.userbag_refused("device state", body))?;
        if state.handle != handle {
            dev_info_ratelimited!(self.dev, "userbag: device state names bag handle {}, asked about {}\n", state.handle, handle);
            return Err(self.userbag_refused("device state (handle)", body));
        }
        Ok(state)
    }

    fn userbag_configuration(&self, user: crate::sks::DesignateUser) -> Result<Configuration> {
        let handle = user.special_handle().value();
        let out = self
            .sks_step(crate::sks::SKS_GET_CONFIGURATION_NAME, |_healthy| {
                self.userbag_request(
                    crate::sks::SKS_GET_CONFIGURATION_NAME,
                    encode_get_configuration(handle)?,
                    |seq, len| Ok(crate::sks::encode_sks_get_configuration(seq, len)),
                )
            })
            .ok_or(EACCES)?;
        let body = self.userbag_body(crate::sks::SKS_GET_CONFIGURATION_NAME, &out)?;
        decode_get_configuration_reply(body).ok_or_else(|| self.userbag_refused("configuration", body))
    }

    pub(crate) fn userbag_ioctl(&self, cmd: u32, arg: usize) -> Result<crate::bio::Handled> {
        crate::bio::require_admin()?;
        if !self.profile.per_user_keybags() {
            // An enclave that never answers a user-bag DESIGNATE_KEYBAG
            // would condemn the SKS endpoint for the boot: refuse before
            // sending anything.
            dev_info_ratelimited!(
                self.dev,
                "userbag: per-user key bags are not supported on this Mac's Secure Enclave key store\n"
            );
            return Err(EOPNOTSUPP);
        }
        // Variant 5 (macOS 26 on the Neo) has every layout. The 13.5 store of
        // M1/M2-generation Macs has create, import/export, unlock, lock and
        // password change; its state query and FDE sealing are not captured.
        let supported = match self.profile.key_store {
            crate::profile::KeyStore::Variant5 => true,
            crate::profile::KeyStore::Sepos13 { .. } => {
                matches!(cmd, IOC_CREATE | IOC_IMPORT | IOC_EXPORT | IOC_UNLOCK | IOC_LOCK | IOC_CHANGE)
            }
        };
        if !supported {
            dev_info_ratelimited!(
                self.dev,
                "userbag: this request is not supported on this key store yet\n"
            );
            return Err(EOPNOTSUPP);
        }
        let user_ptr = UserPtr::from_addr(arg);
        // Create, import, export, unlock and lock leave the Touch ID session
        // alone. A lock screen runs its password and fingerprint prompts at
        // once, so a login must not wait for a fingerprint wait to end.
        let reads_or_opens = matches!(cmd, IOC_STATE | IOC_CREATE | IOC_EXPORT | IOC_IMPORT | IOC_UNLOCK | IOC_LOCK);
        if !reads_or_opens && !crate::bio::idle_for_mutation(&self.bio_session.lock()) {
            return Err(EBUSY);
        }
        match cmd {
            IOC_EXPORT => {
                // The blob is 4 KiB: keep it off the kernel stack.
                let (reader, mut writer) = UserSlice::new(user_ptr, core::mem::size_of::<BagBlob>()).reader_writer();
                let mut blob = KVec::<u8>::with_capacity(core::mem::size_of::<BagBlob>(), GFP_KERNEL)?;
                reader.read_all(&mut blob, GFP_KERNEL)?;
                let uid = blob_uid(&blob);
                let user = bag_designation(uid)?;
                if uid < MIN_UID {
                    return Err(EINVAL);
                }
                let wrapped = self.userbag_export(user)?;
                blob.fill(0);
                blob[..4].copy_from_slice(&uid.to_ne_bytes());
                blob[4..8].copy_from_slice(&(wrapped.len() as u32).to_ne_bytes());
                blob[8..8 + wrapped.len()].copy_from_slice(&wrapped);
                writer.write_slice(&blob)?;
                crate::bio::ok()
            }
            IOC_IMPORT => {
                let mut blob = KVec::<u8>::with_capacity(core::mem::size_of::<BagBlob>(), GFP_KERNEL)?;
                UserSlice::new(user_ptr, core::mem::size_of::<BagBlob>()).reader().read_all(&mut blob, GFP_KERNEL)?;
                let uid = blob_uid(&blob);
                let len = blob_len(&blob);
                if uid < MIN_UID || len == 0 || len > BAG_BLOB_MAX {
                    return Err(EINVAL);
                }
                let user = bag_designation(uid)?;
                if !self.xart_writable() {
                    return Err(EROFS);
                }
                self.userbag_import(user, &blob[8..8 + len])?;
                crate::bio::ok()
            }
            IOC_FDE_CREATE => {
                // 2 KiB: keep the request off the kernel stack.
                let (reader, mut writer) =
                    UserSlice::new(user_ptr, core::mem::size_of::<FdeKey>()).reader_writer();
                let mut buf = KVec::<u8>::with_capacity(core::mem::size_of::<FdeKey>(), GFP_KERNEL)?;
                reader.read_all(&mut buf, GFP_KERNEL)?;
                let key = FdeKey::from_bytes_mut(&mut buf).ok_or(EINVAL)?;
                if key.uid < MIN_UID || key.uid > i32::MAX as u32 {
                    return Err(EINVAL);
                }
                let user = crate::sks::DesignateUser::new(key.uid as i32).ok_or(EINVAL)?;
                let record = self.fde_key_create(user)?;
                if record.len() > FDE_RECORD_MAX {
                    return Err(E2BIG);
                }
                key.record.fill(0);
                key.record[..record.len()].copy_from_slice(&record);
                key.record_len = record.len() as u32;
                writer.write_slice(&buf)?;
                crate::bio::ok()
            }
            IOC_FDE_SEAL | IOC_FDE_UNSEAL => {
                let seal = cmd == IOC_FDE_SEAL;
                // 2.4 KiB: keep the request off the kernel stack. It carries the
                // volume secret, so the buffer is wiped when it is dropped.
                let (reader, mut writer) =
                    UserSlice::new(user_ptr, core::mem::size_of::<FdeSeal>()).reader_writer();
                let mut buf = crate::Secret(KVec::<u8>::with_capacity(
                    core::mem::size_of::<FdeSeal>(),
                    GFP_KERNEL,
                )?);
                reader.read_all(&mut buf.0, GFP_KERNEL)?;
                let req = FdeSeal::from_bytes_mut(&mut buf.0).ok_or(EINVAL)?;
                let user = parse_fde(req, seal)?;
                let record_len = req.record_len as usize;
                if seal {
                    let sealed = self.fde_seal(
                        user,
                        &req.record[..record_len],
                        &req.secret[..req.secret_len as usize],
                    )?;
                    if sealed.len() > FDE_SEALED_MAX {
                        return Err(E2BIG);
                    }
                    req.sealed.fill(0);
                    req.sealed[..sealed.len()].copy_from_slice(&sealed);
                    req.sealed_len = sealed.len() as u32;
                    crate::image::wipe(&mut req.secret);
                    req.secret_len = 0;
                } else {
                    let secret = crate::Secret(self.fde_unseal(
                        user,
                        &req.record[..record_len],
                        &req.sealed[..req.sealed_len as usize],
                    )?);
                    if secret.len() > FDE_SECRET_MAX {
                        return Err(E2BIG);
                    }
                    req.secret.fill(0);
                    req.secret[..secret.len()].copy_from_slice(&secret);
                    req.secret_len = secret.len() as u32;
                }
                writer.write_slice(&buf)?;
                crate::bio::ok()
            }
            IOC_CREATE | IOC_UNLOCK => {
                let request: UnlockRequest =
                    UserSlice::new(user_ptr, core::mem::size_of::<UnlockRequest>())
                        .reader()
                        .read()?;
                let (user, secret) = parse_unlock(&request, cmd == IOC_UNLOCK)?;
                if cmd == IOC_CREATE {
                    if !self.xart_writable() {
                        return Err(EROFS);
                    }
                    self.userbag_create(user, secret)?;
                } else {
                    self.userbag_unlock(user, secret)?;
                }
                crate::bio::ok()
            }
            IOC_LOCK => {
                let request: LockRequest =
                    UserSlice::new(user_ptr, core::mem::size_of::<LockRequest>())
                        .reader()
                        .read()?;
                let (uid, reason, grace_s) = parse_lock(&request)?;
                let user = bag_designation(uid)?;
                let screen = reason == LOCK_REASON_SCREEN;
                if reason == LOCK_REASON_LOGOUT && self.userbag_sepos13() {
                    self.userbag_logout_13(user)?;
                    return crate::bio::ok();
                }
                let locked = self.userbag_lock(user, screen, lock_is_immediate(reason, grace_s));
                if reason == LOCK_REASON_LOGOUT {
                    // Variant 5: the next login imports the bag again.
                    let removed = self.user_bags.lock().remove(user.special_handle().value());
                    if let Some((_, Some(t))) = removed {
                        self.userbag_dispose_touch(t);
                    }
                }
                locked?;
                crate::bio::ok()
            }
            IOC_CHANGE => {
                let request: ChangeRequest =
                    UserSlice::new(user_ptr, core::mem::size_of::<ChangeRequest>())
                        .reader()
                        .read()?;
                let (user, old, new) = parse_change(&request)?;
                self.userbag_change_secret(user, old, new)?;
                crate::bio::ok()
            }
            IOC_STATE => {
                let mut reply: StateReply =
                    UserSlice::new(user_ptr, core::mem::size_of::<StateReply>())
                        .reader()
                        .read()?;
                let user =
                    bag_designation(reply.uid).ok()
                        .ok_or(EINVAL)?;
                let state = self.userbag_state(user)?;
                let configuration = self.userbag_configuration(user)?;
                if state.attempt_limit != configuration.attempt_limit {
                    dev_info_ratelimited!(self.dev, "userbag: attempt limit {} in the state, {} in the configuration\n", state.attempt_limit, configuration.attempt_limit);
                    return Err(EPROTO);
                }
                reply.bag_state = match state.lock_phase {
                    0 => BagState::Unlocked.uapi(),
                    2 | 5 => BagState::Locking { deadline_s: 0 }.uapi(),
                    _ => BagState::Locked.uapi(),
                };
                reply.biometry = 0;
                reply.failed_matches = state.failed_attempts;
                reply.since_password_s = u64::MAX;
                reply.since_unlock_s = u64::MAX;
                reply.enclave_lock_state = state.state_word;
                reply.lock_phase = state.lock_phase;
                UserSlice::new(user_ptr, core::mem::size_of::<StateReply>())
                    .writer()
                    .write(&reply)?;
                crate::bio::ok()
            }
            _ => Err(ENOTTY),
        }
    }
}

#[cfg(CONFIG_APPLE_SEP_KUNIT_TEST)]
#[::kernel::macros::kunit_tests(apple_sep_userbag_policy)]
mod tests {
    use super::*;

    #[test]
    fn a_held_bag_stays_held_until_its_unlock() {
        let mut bags = LoadedBags::new();
        let bag = crate::sks::KeyBagHandle::from_create_reply(7);
        assert!(!bags.held_locked(-5));
        // Without a loaded bag there is no room reserved for a hold.
        assert!(bags.hold_locked(-5).is_err());
        bags.insert(-5, bag).expect("insert");
        bags.insert(-6, bag).expect("insert");
        bags.hold_locked(-5).expect("hold");
        bags.hold_locked(-5).expect("hold again");
        bags.hold_locked(-6).expect("second bag's hold");
        assert!(bags.held_locked(-5));
        // Unloading does not end the hold.
        assert!(bags.remove(-5).is_some());
        assert!(bags.held_locked(-5));
        bags.release_hold(-5);
        assert!(!bags.held_locked(-5));
        assert!(bags.held_locked(-6));
    }

    // A lock between an unlock's start and its Touch ID preparation drops
    // the preparation, and a bag loaded again never repeats a generation.
    #[test]
    fn a_lock_during_an_unlock_drops_its_touch_id() {
        let mut bags = LoadedBags::new();
        let bag = crate::sks::KeyBagHandle::from_create_reply(7);
        bags.insert(-5, bag).expect("insert");
        let t1 = [1u8; crate::scrd::SCRD_ACM_HANDLE_LEN];
        let t2 = [2u8; crate::scrd::SCRD_ACM_HANDLE_LEN];
        let before = bags.generation(-5);
        assert!(before.is_some());
        // An unlock with no lock in between keeps its preparation.
        assert_eq!(bags.store_touch(-5, before, Some(t1)), None);
        assert_eq!(bags.touch(-5), Some(t1));
        // A lock hands the preparation back and moves the generation on.
        let unlock_began = bags.generation(-5);
        assert_eq!(bags.end_unlock(-5), Some(t1));
        assert_ne!(bags.generation(-5), unlock_began);
        // The unlock that began before the lock gets its preparation back.
        assert_eq!(bags.store_touch(-5, unlock_began, Some(t2)), Some(t2));
        assert_eq!(bags.touch(-5), None);
        // Logged out and loaded again: a new generation.
        let last = bags.generation(-5);
        assert!(bags.remove(-5).is_some());
        assert_eq!(bags.store_touch(-5, last, Some(t2)), Some(t2));
        bags.insert(-5, bag).expect("insert again");
        assert_ne!(bags.generation(-5), last);
    }

    // Once an account's gate cannot be recorded, accounts without one are
    // refused rather than let through uncounted.
    #[test]
    fn account_gates_fail_closed() {
        let mut g = AccountGates::new();
        g.password_verified(1001).unwrap();
        g.1 = true;
        assert_eq!(g.admit(1001, false), Ok(()));
        assert_eq!(g.admit(1002, false), Err(AccountRefusal::Lockout));
    }

    #[test]
    fn change_secret_reply_13_is_eight_bytes() {
        assert!(decode_change_secret_reply_13(&[1, 0, 0, 0, 0, 0, 0, 0]));
        assert!(!decode_change_secret_reply_13(&[1, 0, 0, 0]));
        assert!(!decode_change_secret_reply_13(&[1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]));
    }

    // One account's misses, lockout and password touch only that account.
    #[test]
    fn touch_id_gates_are_kept_per_account() {
        let (a, b) = (1001, 1002);
        let mut g = AccountGates::new();
        g.password_verified(a).unwrap();
        g.password_verified(b).unwrap();
        for i in 1..5 {
            assert_eq!(g.record(a, false, 5), Ok(false));
            assert_eq!(g.failures(a), i);
        }
        assert_eq!(g.failures(b), 0);
        // The fifth miss locks A.
        assert_eq!(g.record(a, false, 5), Ok(true));
        assert_eq!(g.admit(a, false), Err(AccountRefusal::Lockout));
        assert_eq!(g.record(a, false, 5), Ok(false));
        assert_eq!(g.admit(b, false), Ok(()));
        // B's match and B's password leave A locked.
        assert_eq!(g.record(b, true, 5), Ok(false));
        g.password_verified(b).unwrap();
        assert_eq!(g.admit(a, false), Err(AccountRefusal::Lockout));
        // A's own password re-arms A.
        g.password_verified(a).unwrap();
        assert_eq!(g.admit(a, false), Ok(()));
        assert_eq!(g.failures(a), 0);
        // A match resets only its own account's count.
        g.record(b, false, 5).unwrap();
        g.record(a, true, 5).unwrap();
        assert_eq!(g.failures(b), 1);
    }

    // With a password asked for after boot, each account waits for its own.
    #[test]
    fn each_account_waits_for_its_own_password_after_boot() {
        let mut g = AccountGates::new();
        assert_eq!(g.admit(1001, true), Err(AccountRefusal::AfterBoot));
        assert_eq!(g.admit(1001, false), Ok(()));
        g.password_verified(1002).unwrap();
        assert_eq!(g.admit(1001, true), Err(AccountRefusal::AfterBoot));
        assert_eq!(g.admit(1002, true), Ok(()));
        g.lock(1002).unwrap();
        assert_eq!(g.admit(1002, true), Err(AccountRefusal::Lockout));
    }

    const H: u64 = 3600;
    const T0: u64 = 1000;

    fn unlocked_at(t: u64) -> Policy {
        let mut p = Policy::at_boot();
        p.password_unlocked(t);
        p
    }

    #[test]
    fn initrd_allows_only_the_password_unlock() {
        for cmd in [IOC_STATE, IOC_IMPORT, IOC_UNLOCK, IOC_LOCK, IOC_FDE_UNSEAL] {
            assert!(is_initrd_ioctl(cmd));
            assert!(is_ioctl(cmd));
        }
        for cmd in [IOC_CREATE, IOC_CHANGE, IOC_EXPORT, IOC_FDE_CREATE, IOC_FDE_SEAL] {
            assert!(!is_initrd_ioctl(cmd));
        }
    }

    const USER_HANDLE: i32 = -501;
    const CLIENT_LE: [u8; 8] = [0x53, 0x4b, 0x53, 0x58, 0x55, 0x4e, 0x49, 0x4c];

    #[test]
    fn create_layout_golden_and_round_trip() {
        let body = encode_create(b"pw").expect("create");
        let mut golden = [0u8; 48];
        golden[0..4].copy_from_slice(&4u32.to_le_bytes());
        golden[4..12].copy_from_slice(&CLIENT_LE);
        golden[16..20].copy_from_slice(&(-1i32).to_le_bytes());
        golden[20..24].copy_from_slice(&2u32.to_le_bytes());
        golden[24..26].copy_from_slice(b"pw");
        assert_eq!(body.as_slice(), &golden);
        assert_eq!(
            decode_create(body.as_slice()),
            Some(Create { secret: b"pw" })
        );
        assert_eq!(
            decode_create_reply(&[4, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0])
                .unwrap()
                .value(),
            7
        );
    }

    #[test]
    fn sepos13_create_layout_golden() {
        let body = encode_create_13(b"pw").expect("create");
        let mut golden = [0u8; 32];
        golden[0..4].copy_from_slice(&1u32.to_le_bytes());
        golden[4..12].copy_from_slice(&CLIENT_LE);
        golden[20..24].copy_from_slice(&2u32.to_le_bytes());
        golden[24..26].copy_from_slice(b"pw");
        assert_eq!(body.as_slice(), &golden);
        assert_eq!(decode_create_reply_13(&[1, 0, 0, 0, 7, 0, 0, 0]).unwrap().value(), 7);
        // The variant-5 reply, a negative handle and a trailer are refused.
        assert!(decode_create_reply_13(&[4, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0]).is_none());
        assert!(decode_create_reply_13(&[1, 0, 0, 0, 0xff, 0xff, 0xff, 0xff]).is_none());
        assert!(decode_create_reply_13(&[1, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0]).is_none());
        assert!(decode_create_reply(&[1, 0, 0, 0, 7, 0, 0, 0]).is_none());
    }

    #[test]
    fn sepos13_change_secret_layout_golden() {
        let body = encode_change_secret_13(USER_HANDLE, b"ol", b"nw").expect("change");
        let mut golden = [0u8; 52];
        golden[0..4].copy_from_slice(&1u32.to_le_bytes());
        golden[4..12].copy_from_slice(&CLIENT_LE);
        golden[12..16].copy_from_slice(&USER_HANDLE.to_le_bytes());
        golden[16..20].copy_from_slice(&2u32.to_le_bytes());
        golden[20..22].copy_from_slice(b"ol");
        golden[24..28].copy_from_slice(&2u32.to_le_bytes());
        golden[28..30].copy_from_slice(b"nw");
        // two empty blobs at 32 and 36
        golden[40..44].copy_from_slice(&0xffu32.to_le_bytes());
        assert_eq!(&body.as_slice()[..44], &golden[..44]);
        assert_eq!(body.as_slice().len(), 48);
        assert!(decode_change_secret_reply_13(&[1, 0, 0, 0, 0, 0, 0, 0]));
        assert!(!decode_change_secret_reply_13(&[3, 0, 0, 0, 0, 0, 0, 0]));
        assert!(!decode_change_secret_reply_13(&[1, 0, 0, 0, 5, 0, 0, 0]));
    }

    #[test]
    fn sepos13_loaded_unlock_layout_golden() {
        let body = encode_loaded_lock_state_13(5, TransitionState::Unlocked, b"pw").expect("unlock");
        let mut golden = [0u8; 28];
        golden[4..12].copy_from_slice(&CLIENT_LE);
        golden[12..16].copy_from_slice(&5i32.to_le_bytes());
        golden[20..24].copy_from_slice(&2u32.to_le_bytes());
        golden[24..26].copy_from_slice(b"pw");
        assert_eq!(body.as_slice(), &golden);
        assert_eq!(encode_loaded_lock_state_13(-5, TransitionState::Unlocked, b"pw").err(), Some(EINVAL));
        assert_eq!(encode_loaded_lock_state_13(5, TransitionState::Unlocked, b"").err(), Some(EINVAL));
        let body = encode_loaded_lock_state_13(5, TransitionState::Locked, b"").expect("lock");
        let mut golden = [0u8; 24];
        golden[4..12].copy_from_slice(&CLIENT_LE);
        golden[12..16].copy_from_slice(&5i32.to_le_bytes());
        golden[16..20].copy_from_slice(&1i32.to_le_bytes());
        assert_eq!(body.as_slice(), &golden);
        assert_eq!(encode_loaded_lock_state_13(5, TransitionState::Locked, b"pw").err(), Some(EINVAL));
    }

    #[test]
    fn loaded_bags_hold_one_bag_per_user() {
        let mut bags = LoadedBags::new();
        let h = crate::sks::KeyBagHandle::from_load_reply(3);
        bags.insert(USER_HANDLE, h).expect("insert");
        assert_eq!(bags.insert(USER_HANDLE, h).unwrap_err(), EBUSY);
        assert_eq!(bags.get(USER_HANDLE).unwrap().value(), 3);
        assert!(bags.get(USER_HANDLE - 1).is_none());
        assert_eq!(bags.remove(USER_HANDLE).unwrap().0.value(), 3);
        assert!(bags.remove(USER_HANDLE).is_none());
    }

    #[test]
    fn a_stale_bag_file_starts_afresh_only_against_a_loaded_master() {
        // A component the enclave lists is loaded, file or not (a missing
        // file is then refused by the load).
        assert_eq!(bag_restore_plan(true, true, true), BagRestore::Load);
        assert_eq!(bag_restore_plan(true, false, false), BagRestore::Load);
        assert_eq!(bag_restore_plan(false, false, true), BagRestore::Nothing);
        assert_eq!(bag_restore_plan(false, false, false), BagRestore::Nothing);
        // A file the loaded master no longer knows is stale.
        assert_eq!(bag_restore_plan(false, true, true), BagRestore::StartFresh);
        // Without a loaded master, nothing proves that.
        assert_eq!(bag_restore_plan(false, true, false), BagRestore::Refuse);
    }

    #[test]
    fn an_account_with_its_own_enrolment_is_refused_while_its_bag_is_unloaded() {
        // A saved bag catacomb, or one that cannot be shown absent, holds
        // the account's own fingers.
        assert_eq!(unloaded_bag_plan(true), UnloadedBag::Refuse);
        // A provably absent file means no enrolment of its own, even if the
        // master lists a component for a bag designated but never enrolled:
        // the configured user, as before per-user bags.
        assert_eq!(unloaded_bag_plan(false), UnloadedBag::Shared);
    }

    #[test]
    fn a_designated_bag_is_tracked_once_under_its_designation() {
        let mut bags = LoadedBags::new();
        bags.track_designated(USER_HANDLE).expect("track");
        assert_eq!(bags.get(USER_HANDLE).unwrap().value(), USER_HANDLE);
        // Tracking again (a second import before logout) keeps the entry and
        // its Touch ID preparation.
        bags.entry(USER_HANDLE).unwrap().touch = Some([7; crate::scrd::SCRD_ACM_HANDLE_LEN]);
        bags.track_designated(USER_HANDLE).expect("again");
        assert_eq!(bags.touch(USER_HANDLE), Some([7; crate::scrd::SCRD_ACM_HANDLE_LEN]));
        assert_eq!(bags.remove(USER_HANDLE).unwrap().1, Some([7; crate::scrd::SCRD_ACM_HANDLE_LEN]));
        assert!(bags.get(USER_HANDLE).is_none());
    }

    #[test]
    fn designate_layout_golden_and_round_trip() {
        let key_store = crate::profile::KeyStore::Variant5;
        let body = encode_designate(key_store, 1, USER_HANDLE).expect("designate");
        let mut golden = [0u8; 32];
        golden[0..4].copy_from_slice(&1u32.to_le_bytes());
        golden[4..12].copy_from_slice(&CLIENT_LE);
        golden[12..16].copy_from_slice(&1i32.to_le_bytes());
        golden[16..20].copy_from_slice(&USER_HANDLE.to_le_bytes());
        assert_eq!(body.as_slice(), &golden);
        assert_eq!(
            decode_designate(key_store, body.as_slice()),
            Some(Designate {
                source_handle: 1,
                user_handle: USER_HANDLE
            })
        );
        assert!(decode_designate_reply(key_store, &1u32.to_le_bytes()));
    }

    #[test]
    fn sepos13_designation_has_no_flags_trailer() {
        let key_store = crate::profile::KeyStore::Sepos13 { cpx_encryption_mode: 0 };
        let body = encode_designate(key_store, 1, USER_HANDLE).expect("designate");
        let mut golden = [0u8; 24];
        golden[4..12].copy_from_slice(&CLIENT_LE);
        golden[12..16].copy_from_slice(&1i32.to_le_bytes());
        golden[16..20].copy_from_slice(&USER_HANDLE.to_le_bytes());
        assert_eq!(body.as_slice(), &golden);
        assert_eq!(decode_designate(key_store, body.as_slice()),
            Some(Designate { source_handle: 1, user_handle: USER_HANDLE }));
        assert!(decode_designate_reply(key_store, &0u32.to_le_bytes()));
        assert!(!decode_designate_reply(key_store, &1u32.to_le_bytes()));
        assert!(decode_designate(crate::profile::KeyStore::Variant5, body.as_slice()).is_none());
        let mut extra = [0u8; 32];
        extra[..24].copy_from_slice(body.as_slice());
        assert!(decode_designate(key_store, &extra).is_none());
    }

    #[test]
    fn device_state_layouts_golden_and_round_trip() {
        let lock =
            encode_transition(USER_HANDLE, TransitionState::Locked, 1, &[]).expect("screen lock");
        let mut golden = [0u8; 32];
        golden[4..12].copy_from_slice(&CLIENT_LE);
        golden[12..16].copy_from_slice(&USER_HANDLE.to_le_bytes());
        golden[16..20].copy_from_slice(&1u32.to_le_bytes());
        golden[20..28].copy_from_slice(&1u64.to_le_bytes());
        assert_eq!(lock.as_slice(), &golden);
        assert_eq!(
            decode_transition(lock.as_slice()),
            Some(Transition {
                user_handle: USER_HANDLE,
                state: TransitionState::Locked,
                flags: 1,
                secret: &[],
            })
        );
        let sleep =
            encode_transition(USER_HANDLE, TransitionState::Locked, 0, &[]).expect("sleep lock");
        assert_eq!(decode_transition(sleep.as_slice()).unwrap().flags, 0);

        let unlock =
            encode_transition(USER_HANDLE, TransitionState::Unlocked, 0, b"pw").expect("unlock");
        let mut golden = [0u8; 36];
        golden[4..12].copy_from_slice(&CLIENT_LE);
        golden[12..16].copy_from_slice(&USER_HANDLE.to_le_bytes());
        golden[28..32].copy_from_slice(&2u32.to_le_bytes());
        golden[32..34].copy_from_slice(b"pw");
        assert_eq!(unlock.as_slice(), &golden);
        assert_eq!(decode_transition(unlock.as_slice()).unwrap().secret, b"pw");
        let cancel = encode_transition(USER_HANDLE, TransitionState::Unlocked, 0, &[])
            .expect("grace cancel");
        assert!(decode_transition(cancel.as_slice()).unwrap().secret.is_empty());
    }

    #[test]
    fn grace_expiry_layout_golden_and_round_trip() {
        let body = encode_timer_fire().expect("timer");
        let golden = [0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0];
        assert_eq!(body.as_slice(), &golden);
        assert!(decode_timer_fire(body.as_slice()));
        let mut reply = [0u8; 24];
        reply[4..8].copy_from_slice(&USER_HANDLE.to_le_bytes());
        reply[8..12].copy_from_slice(&1u32.to_le_bytes());
        reply[16..20].copy_from_slice(&0x027e_4cb2u32.to_le_bytes());
        assert_eq!(decode_timer_fire_reply(&reply), Some(USER_HANDLE));
        // Before the grace period ends the store names no handle.
        reply[4..8].copy_from_slice(&0i32.to_le_bytes());
        assert_eq!(decode_timer_fire_reply(&reply), Some(0));
        // When the bag locks, the store names it and the last word is not 0.
        reply[4..8].copy_from_slice(&USER_HANDLE.to_le_bytes());
        reply[20..24].copy_from_slice(&3u32.to_le_bytes());
        assert_eq!(decode_timer_fire_reply(&reply), Some(USER_HANDLE));
        assert_eq!(decode_timer_fire_reply_count(&reply), Some((USER_HANDLE, 3)));
        reply[20..24].copy_from_slice(&0u32.to_le_bytes());
        assert_eq!(decode_timer_fire_reply_count(&reply), Some((USER_HANDLE, 0)));
        reply[0] = 1;
        assert_eq!(decode_timer_fire_reply(&reply), None);
    }

    #[test]
    fn change_secret_layout_golden_and_round_trip() {
        let body = encode_change_secret(USER_HANDLE, b"old", b"new").expect("change");
        let mut golden = [0u8; 52];
        golden[0..4].copy_from_slice(&3u32.to_le_bytes());
        golden[4..12].copy_from_slice(&CLIENT_LE);
        golden[12..16].copy_from_slice(&USER_HANDLE.to_le_bytes());
        golden[16..20].copy_from_slice(&3u32.to_le_bytes());
        golden[20..23].copy_from_slice(b"old");
        golden[24..28].copy_from_slice(&3u32.to_le_bytes());
        golden[28..31].copy_from_slice(b"new");
        golden[40..44].copy_from_slice(&0xffu32.to_le_bytes());
        assert_eq!(body.as_slice(), &golden);
        assert_eq!(
            decode_change_secret(body.as_slice()),
            Some(ChangeSecret {
                user_handle: USER_HANDLE,
                old: b"old",
                new: b"new"
            })
        );
        assert!(decode_change_secret_reply(&[
            3, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        ]));
    }

    #[test]
    fn lock_query_layout_golden_and_round_trip() {
        let body = encode_lock_query(USER_HANDLE).expect("lock query");
        let mut golden = [0u8; 32];
        golden[0..4].copy_from_slice(&1u32.to_le_bytes());
        golden[4..12].copy_from_slice(&CLIENT_LE);
        golden[12..16].copy_from_slice(&USER_HANDLE.to_le_bytes());
        golden[16..20].copy_from_slice(&(-1i32).to_le_bytes());
        assert_eq!(body.as_slice(), &golden);
        assert_eq!(decode_lock_query(body.as_slice()), Some(USER_HANDLE));
        assert_eq!(
            decode_lock_query_reply(&[1, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]),
            Some(1)
        );

        let lock = encode_explicit_lock(USER_HANDLE).expect("explicit lock");
        let mut golden = [0u8; 32];
        golden[0..4].copy_from_slice(&LOCK_STATE_VARIANT.to_le_bytes());
        golden[4..12].copy_from_slice(&CLIENT_LE);
        golden[12..16].copy_from_slice(&USER_HANDLE.to_le_bytes());
        golden[16..20].copy_from_slice(&LockStateChange::Locked.wire().to_le_bytes());
        assert_eq!(lock.as_slice(), &golden);
    }

    #[test]
    fn get_state_layout_and_der_reply() {
        let body = encode_get_state(USER_HANDLE).expect("get state");
        let mut golden = [0u8; 20];
        golden[4..12].copy_from_slice(&CLIENT_LE);
        golden[12..16].copy_from_slice(&USER_HANDLE.to_le_bytes());
        assert_eq!(body.as_slice(), &golden);
        assert_eq!(decode_get_state_request(body.as_slice()), Some(USER_HANDLE));

        // Canonical SET members, sorted by key: bh, mua, sfa, sls, ss.
        let der = [
            0x31, 0x34, 0x30, 0x08, 0x0c, 0x02, b'b', b'h', 0x02, 0x02, 0xfe, 0x0b, 0x30, 0x08,
            0x0c, 0x03, b'm', b'u', b'a', 0x02, 0x01, 10, 0x30, 0x08, 0x0c, 0x03, b's', b'f', b'a',
            0x02, 0x01, 3, 0x30, 0x08, 0x0c, 0x03, b's', b'l', b's', 0x02, 0x01, 2, 0x30, 0x0a,
            0x0c, 0x02, b's', b's', 0x02, 0x04, 0x06, 0, 0, 0x15,
        ];
        let mut response = crate::image::Body::new();
        response.put_u32(0).unwrap();
        response.put_blob(&der).unwrap();
        assert_eq!(
            decode_get_state_reply(response.as_slice()),
            Some(GetState {
                state_word: 0x0600_0015,
                lock_phase: 2,
                failed_attempts: 3,
                attempt_limit: 10,
                handle: USER_HANDLE,
            })
        );
    }

    #[test]
    fn configuration_layout_and_der_reply() {
        let body = encode_get_configuration(USER_HANDLE).expect("get config");
        let mut golden = [0u8; 16];
        golden[4..12].copy_from_slice(&CLIENT_LE);
        golden[12..16].copy_from_slice(&USER_HANDLE.to_le_bytes());
        assert_eq!(body.as_slice(), &golden);
        assert_eq!(
            decode_get_configuration_request(body.as_slice()),
            Some(USER_HANDLE)
        );

        // Canonical SET members, sorted by key: bd, epp, etp, gp, mua.
        let der = [
            0x31, 0x35, 0x30, 0x07, 0x0c, 0x02, b'b', b'd', 0x02, 0x01, 5, 0x30, 0x0a, 0x0c, 0x03,
            b'e', b'p', b'p', 0x02, 0x03, 0x09, 0x3a, 0x80, 0x30, 0x0a, 0x0c, 0x03, b'e', b't',
            b'p', 0x02, 0x03, 0x02, 0xa3, 0x00, 0x30, 0x08, 0x0c, 0x02, b'g', b'p', 0x02, 0x02,
            0x01, 0x2c, 0x30, 0x08, 0x0c, 0x03, b'm', b'u', b'a', 0x02, 0x01, 10,
        ];
        let mut response = crate::image::Body::new();
        response.put_u32(0).unwrap();
        response.put_blob(&der).unwrap();
        assert_eq!(
            decode_get_configuration_reply(response.as_slice()),
            Some(Configuration {
                grace_period_s: 300,
                expiry_time_s: 172800,
                extended_period_s: 604800,
                attempt_limit: 10,
                biometric_disable_limit: 5,
            })
        );
    }

    #[test]
    fn protocol_decoders_reject_trailing_or_nonzero_reserved_data() {
        let create = encode_create(b"pw").expect("create");
        let mut bad = [0u8; 48];
        bad.copy_from_slice(create.as_slice());
        bad[47] = 1;
        assert!(decode_create(&bad).is_none());
        assert!(decode_lock_query_reply(&[1, 0, 0, 0, 1, 0, 0, 0]).is_none());
        assert!(encode_transition(USER_HANDLE, TransitionState::Locked, 2, &[]).is_err());
    }

    #[test]
    fn password_is_required_after_boot() {
        let mut p = Policy::at_boot();
        assert_eq!(p.state(), BagState::LockedSinceBoot);
        assert_eq!(p.biometry_allowed(T0), Err(Refusal::PasswordSinceBoot));
        assert_eq!(p.biometry_unlocked(T0), Err(Refusal::PasswordSinceBoot));
        assert_eq!(p.state(), BagState::LockedSinceBoot);
        p.password_unlocked(T0);
        assert_eq!(p.biometry_allowed(T0 + 1), Ok(()));
    }

    #[test]
    fn five_failed_matches_lock_out_until_the_password() {
        let mut p = unlocked_at(T0);
        for _ in 0..MAX_FAILED_MATCHES - 1 {
            p.match_failed();
        }
        assert_eq!(p.biometry_allowed(T0 + 1), Ok(()));
        p.match_failed();
        assert_eq!(p.biometry_allowed(T0 + 1), Err(Refusal::FailedMatches));
        // A match cannot clear it; only the password does.
        assert_eq!(p.biometry_unlocked(T0 + 2), Err(Refusal::FailedMatches));
        p.password_unlocked(T0 + 3);
        assert_eq!(p.failed_matches(), 0);
        assert_eq!(p.biometry_allowed(T0 + 4), Ok(()));
    }

    #[test]
    fn a_successful_match_resets_the_failure_count() {
        let mut p = unlocked_at(T0);
        p.match_failed();
        p.match_failed();
        assert_eq!(p.biometry_unlocked(T0 + 1), Ok(()));
        assert_eq!(p.failed_matches(), 0);
    }

    #[test]
    fn no_unlock_for_48_hours_needs_the_password() {
        let mut p = unlocked_at(T0);
        assert_eq!(p.biometry_allowed(T0 + 48 * H), Ok(()));
        assert_eq!(
            p.biometry_allowed(T0 + 48 * H + 1),
            Err(Refusal::NoUnlockIn48h)
        );
        // Touch ID unlocks restart the 48 h window.
        assert_eq!(p.biometry_unlocked(T0 + 47 * H), Ok(()));
        assert_eq!(p.biometry_allowed(T0 + 94 * H), Ok(()));
    }

    #[test]
    fn the_156_hour_rule_needs_both_conditions() {
        let mut p = unlocked_at(T0);
        // Keep unlocking by finger every 3 h: the 4 h condition never holds.
        let mut t = T0;
        while t < T0 + 160 * H {
            t += 3 * H;
            assert_eq!(p.biometry_unlocked(t), Ok(()));
        }
        assert!(t - T0 > NO_PASSWORD_LIMIT_S);
        assert_eq!(p.biometry_allowed(t + 4 * H), Ok(()));
        // Over 156 h since the password and over 4 h since a finger.
        assert_eq!(
            p.biometry_allowed(t + 4 * H + 1),
            Err(Refusal::NoPasswordIn156hAndNoBiometryIn4h)
        );
    }

    #[test]
    fn screen_lock_waits_for_the_grace_period() {
        let mut p = unlocked_at(T0);
        assert_eq!(p.screen_locked(T0, 10), EnclaveAction::Nothing);
        assert_eq!(
            p.state(),
            BagState::Locking {
                deadline_s: T0 + 10
            }
        );
        assert_eq!(p.tick(T0 + 9), EnclaveAction::Nothing);
        assert_eq!(p.tick(T0 + 10), EnclaveAction::LockBag);
        assert_eq!(p.state(), BagState::Locked);
        assert_eq!(p.tick(T0 + 11), EnclaveAction::Nothing);
    }

    #[test]
    fn a_match_inside_the_grace_period_keeps_the_bag_open() {
        let mut p = unlocked_at(T0);
        p.screen_locked(T0, 10);
        assert_eq!(p.biometry_unlocked(T0 + 4), Ok(()));
        assert_eq!(p.state(), BagState::Unlocked);
        assert_eq!(p.tick(T0 + 20), EnclaveAction::Nothing);
    }

    #[test]
    fn zero_grace_and_suspend_lock_at_once() {
        let mut p = unlocked_at(T0);
        assert_eq!(p.screen_locked(T0, 0), EnclaveAction::LockBag);
        let mut q = unlocked_at(T0);
        q.screen_locked(T0, 300);
        assert_eq!(q.suspending(), EnclaveAction::LockBag);
        assert_eq!(q.state(), BagState::Locked);
        assert_eq!(q.suspending(), EnclaveAction::Nothing);
        // Touch ID may still open a bag locked by sleep.
        assert_eq!(q.biometry_unlocked(T0 + 60), Ok(()));
    }

    #[test]
    fn grace_is_capped() {
        let mut p = unlocked_at(T0);
        p.screen_locked(T0, u32::MAX);
        assert_eq!(
            p.state(),
            BagState::Locking {
                deadline_s: T0 + u64::from(MAX_GRACE_S)
            }
        );
    }

    #[test]
    fn logout_behaves_like_a_restart() {
        let mut p = unlocked_at(T0);
        assert_eq!(p.logged_out(), EnclaveAction::LockBag);
        assert_eq!(p.biometry_allowed(T0 + 1), Err(Refusal::PasswordSinceBoot));
        assert_eq!(p.logged_out(), EnclaveAction::Nothing);
    }

    #[test]
    fn requests_are_checked() {
        let mut req = UnlockRequest {
            uid: 1000,
            secret_len: 4,
            secret: [0x61; SECRET_MAX],
        };
        let (user, secret) = parse_unlock(&req, false).expect("valid request");
        // uid 1000's bag is not the identity bag's designation (1000).
        assert_eq!(user.special_handle().value(), -((USER_BAG_BASE + 1000) as i32));
        assert_eq!(secret.len(), 4);
        req.secret_len = 0;
        assert!(parse_unlock(&req, false).is_err());
        assert!(parse_unlock(&req, true).is_ok());
        req.secret_len = SECRET_MAX as u32 + 1;
        assert!(parse_unlock(&req, false).is_err());
        req.secret_len = 4;
        req.uid = 0;
        assert!(parse_unlock(&req, false).is_err());
        req.uid = u32::MAX;
        assert!(parse_unlock(&req, false).is_err());

        let mut lock = LockRequest {
            uid: 1000,
            reason: LOCK_REASON_SCREEN,
            grace_s: 99999,
            reserved: 0,
        };
        assert_eq!(
            parse_lock(&lock).ok(),
            Some((1000, LOCK_REASON_SCREEN, MAX_GRACE_S))
        );
        lock.reason = 0;
        assert!(parse_lock(&lock).is_err());
        lock.reason = LOCK_REASON_SUSPEND;
        lock.reserved = 1;
        assert!(parse_lock(&lock).is_err());
    }

    #[test]
    fn only_a_screen_lock_with_grace_uses_the_grace_transition() {
        assert!(!lock_is_immediate(LOCK_REASON_SCREEN, 300));
        assert!(lock_is_immediate(LOCK_REASON_SCREEN, 0));
        assert!(lock_is_immediate(LOCK_REASON_SUSPEND, 300));
        assert!(lock_is_immediate(LOCK_REASON_LOGOUT, 0));
        assert!(lock_is_immediate(LOCK_REASON_LOGOUT, 300));
    }

    #[test]
    fn the_user_bag_handle_is_minus_the_uid() {
        let user = crate::sks::DesignateUser::new(501).expect("user");
        assert_eq!(user.special_handle().value(), -501);
    }

    #[test]
    fn state_reply_reports_the_refusal() {
        let p = Policy::at_boot();
        let r = state_reply(1000, &p, T0);
        assert_eq!(r.bag_state, 0);
        assert_eq!(r.biometry, Refusal::PasswordSinceBoot.uapi());
        assert_eq!(r.since_password_s, u64::MAX);
        let q = unlocked_at(T0);
        let r = state_reply(1000, &q, T0 + 5);
        assert_eq!(r.bag_state, 1);
        assert_eq!(r.biometry, 0);
        assert_eq!(r.since_password_s, 5);
        assert_eq!(r.enclave_lock_state, 0);
    }

    fn fde_request(uid: u32, record_len: u32, secret_len: u32, sealed_len: u32) -> FdeSeal {
        FdeSeal {
            uid,
            record_len,
            secret_len,
            sealed_len,
            secret: [0; FDE_SECRET_MAX],
            sealed: [0; FDE_SEALED_MAX],
            record: [0; FDE_RECORD_MAX],
        }
    }

    #[test]
    fn fde_secret_is_bound_to_its_os_install() {
        let a = [0x11u8; 16];
        let b = [0x22u8; 16];
        let secret = [0x5au8; 32];
        let framed = fde_bind(&a, &secret).expect("bind");
        assert_eq!(framed.len(), FDE_BINDING_LEN + secret.len());
        assert_eq!(fde_unbind(&a, &framed).expect("same install"), &secret[..]);
        assert_eq!(fde_unbind(&b, &framed), Err(EXDEV));
        // A plaintext without the frame (an older draft's blob) is refused.
        assert_eq!(fde_unbind(&a, &secret), Err(EKEYREJECTED));
        let mut bad = [0u8; FDE_BINDING_LEN + 32];
        bad.copy_from_slice(&framed);
        bad[0] ^= 1;
        assert_eq!(fde_unbind(&a, &bad), Err(EKEYREJECTED));
        assert_eq!(fde_unbind(&a, &framed[..FDE_BINDING_LEN]), Err(EKEYREJECTED));
        assert!(fde_bind(&a, &[]).is_err());
        assert!(fde_bind(&a, &[0u8; FDE_SECRET_MAX + 1]).is_err());
        assert!(fde_bind(&a, &[0u8; FDE_SECRET_MAX]).is_ok());
    }

    #[test]
    fn fde_parse_bounds() {
        let ok = MIN_UID + 1;
        assert!(parse_fde(&fde_request(ok, 600, 32, 0), true).is_ok());
        assert!(parse_fde(&fde_request(ok, 600, 0, 113), false).is_ok());
        // SEAL needs a secret and no sealed blob, UNSEAL the reverse.
        assert!(parse_fde(&fde_request(ok, 600, 0, 0), true).is_err());
        assert!(parse_fde(&fde_request(ok, 600, 32, 113), true).is_err());
        assert!(parse_fde(&fde_request(ok, 600, 32, 113), false).is_err());
        assert!(parse_fde(&fde_request(ok, 600, 0, 0), false).is_err());
        // Lengths past the arrays and system uids are refused.
        assert!(parse_fde(&fde_request(ok, 600, FDE_SECRET_MAX as u32 + 1, 0), true).is_err());
        assert!(parse_fde(&fde_request(ok, 600, 0, FDE_SEALED_MAX as u32 + 1), false).is_err());
        assert!(parse_fde(&fde_request(ok, 0, 32, 0), true).is_err());
        assert!(parse_fde(&fde_request(ok, FDE_RECORD_MAX as u32 + 1, 32, 0), true).is_err());
        assert!(parse_fde(&fde_request(MIN_UID - 1, 600, 32, 0), true).is_err());
        assert!(parse_fde(&fde_request(u32::MAX, 600, 32, 0), true).is_err());
    }

    #[test]
    fn fde_ioctls_are_userbag_ioctls() {
        assert!(is_ioctl(IOC_FDE_CREATE));
        assert!(is_ioctl(IOC_FDE_SEAL));
        assert!(is_ioctl(IOC_FDE_UNSEAL));
        assert_ne!(IOC_FDE_SEAL, IOC_FDE_UNSEAL);
        // The largest sealed secret fits: point || ciphertext || tag.
        assert!(65 + FDE_SECRET_MAX + 16 <= FDE_SEALED_MAX);
    }
}
