// SPDX-License-Identifier: GPL-2.0-only OR MIT
// Copyright 2026 Dj
//! Machine ref-key: Secure-Enclave key sealing, signing, and attestation.
//!
//! A ref-key (op `0x22`) is an EC keypair the enclave keeps; the private half
//! never leaves the SEP. The host-side ECIES encrypt lives in [`refkey_seal`];
//! every half that needs the private key runs in the enclave.

use crate::{image, keybag, profile, proto, refkey_seal, shim};
use crate::{LockState, MachineRefKey, SepData, SksRequest};
use kernel::prelude::*;
use kernel::sync::atomic::Relaxed;

pub(crate) const REFKEY_ENVELOPE_VERSION: u32 = 2;

/// The key store: the directory that holds the machine ref-key files.
const MACHINE_REFKEY_DIR: &CStr = c"/var/lib";
const MACHINE_REFKEY_PATH: &CStr = c"/var/lib/aurora-sep-refkey.bin";
const MACHINE_REFKEY_NAME: &CStr = c"aurora-sep-refkey.bin";
const MACHINE_REFKEY_V2_PATH: &CStr = c"/var/lib/aurora-sep-refkey-v2.bin";
const MACHINE_REFKEY_V2_NAME: &CStr = c"aurora-sep-refkey-v2.bin";

/// The machine ref-key file the refkey_v2 parameter selects. Creation,
/// sealing and export must all read the same one.
fn machine_refkey_path() -> &'static CStr {
    if *crate::module_parameters::refkey_v2.value() != 0 {
        MACHINE_REFKEY_V2_PATH
    } else {
        MACHINE_REFKEY_PATH
    }
}

/// The name of [`machine_refkey_path`] in [`MACHINE_REFKEY_DIR`].
fn machine_refkey_name() -> &'static CStr {
    if *crate::module_parameters::refkey_v2.value() != 0 {
        MACHINE_REFKEY_V2_NAME
    } else {
        MACHINE_REFKEY_NAME
    }
}

/// The system keys `oskgp` may be asked for: SIK (1,1) and committed UIK (2,2).
fn system_key_selector_ok(system_key_type: u32, generation: u32) -> bool {
    matches!((system_key_type, generation), (1, 1) | (2, 2))
}

/// Machine ref-key state kept for the boot, behind `SepData::refkey_session`.
/// Holding the lock serialises every sequence here that recovers, unlocks
/// and unloads the identity keybag, so one sequence's unload cannot land in
/// the middle of another's.
pub(crate) struct RefkeySession {
    /// A key this boot created could not be kept (it failed its round trip
    /// or could not be persisted). No further key is created until reboot;
    /// a key file that exists is still loaded.
    rejected: bool,
    /// The enclave's refusal to attest has been logged this boot.
    attest_refusal_logged: bool,
    /// The refusal of `refkey_attest_acl=1` on a profile without ref-key
    /// attestation has been logged.
    acl_refusal_logged: bool,
}

impl RefkeySession {
    pub(crate) const fn new() -> Self {
        Self {
            rejected: false,
            attest_refusal_logged: false,
            acl_refusal_logged: false,
        }
    }

    /// `EKEYREJECTED` once a created key has been rejected this boot.
    fn may_create(&self) -> Result {
        if self.rejected {
            Err(EKEYREJECTED)
        } else {
            Ok(())
        }
    }
}

/// Whether a key just created may be kept. One created with the attestation
/// ACL is kept only once it has proved it still unseals and signs; the
/// round trip runs only then.
fn keep_new_refkey(attest_acl: bool, round_trip: impl FnOnce() -> bool) -> bool {
    !attest_acl || round_trip()
}

/// The `oc` request that creates the machine ref-key. With `attest_acl` it
/// carries an ACL that permits attestation (`oa`) and deletion (`odel`);
/// the ACL can only be set at creation.
fn refkey_create_request(
    protection_class: u32,
    key_type: u32,
    attest_acl: bool,
) -> Result<KVec<u8>> {
    use crate::der::RefKeyValue as RV;
    let acl = if attest_acl {
        crate::der::encode_refkey_set(&[
            (b"oa".as_slice(), RV::Bool(true)),
            (b"odel".as_slice(), RV::Bool(true)),
        ])?
    } else {
        KVec::new()
    };
    let mut items: KVec<(&[u8], RV<'_>)> = KVec::new();
    items.push((b"o", RV::Utf8(b"oc")), GFP_KERNEL)?;
    items.push((b"bc", RV::Integer(protection_class)), GFP_KERNEL)?;
    items.push((b"kt", RV::Integer(key_type)), GFP_KERNEL)?;
    // Without `oa` the ref-key cannot produce the attestation-chained proof
    // that device identity needs.
    if attest_acl {
        items.push((b"acl", RV::Der(&acl)), GFP_KERNEL)?;
    }
    crate::der::encode_refkey_set(&items)
}

/// The uapi error for a failed open of the machine ref-key file: `ENOKEY`
/// only when it is missing, as `SEP_BIO_EXPORT_ATTESTATION` documents.
fn refkey_open_error(error: Error) -> Error {
    if error == ENOENT {
        ENOKEY
    } else {
        error
    }
}

/// The size of a machine ref-key file that may hold a reference.
fn machine_refkey_size(size: u64) -> Result<usize> {
    if (1..=8192).contains(&size) {
        Ok(size as usize)
    } else {
        Err(EINVAL)
    }
}

/// The uncompressed public point a persisted reference names, or `EINVAL`.
fn existing_refkey_point(blob: &[u8]) -> Result<&[u8]> {
    match SepData::refkey_pub(blob) {
        Some(point) if point.first() == Some(&4) => Ok(point),
        _ => Err(EINVAL),
    }
}

/// What follows trying the existing key file before a create: `Ok(true)`
/// when it loaded, `Ok(false)` when it is missing (`ENOKEY`) and a key may
/// be created, or the error. The file is always tried first, so a key
/// rejected earlier this boot never hides one that exists.
fn existing_or_may_create(load: Result, session: &RefkeySession) -> Result<bool> {
    match load {
        Ok(()) => Ok(true),
        Err(e) if e == ENOKEY => session.may_create().map(|()| false),
        Err(e) => Err(e),
    }
}

/// How a failed publish of a new key file is handled.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum PersistFailure {
    /// A key file appeared meanwhile: keep that one and load it.
    Appeared,
    /// The key store went away or read-only (`/var` not mounted, remounted):
    /// drop the new key and retry on a later request.
    NotReady,
    /// Anything else: drop the new key and create none again this boot.
    Failed,
}

fn persist_failure(error: Error) -> PersistFailure {
    if error == EEXIST {
        PersistFailure::Appeared
    } else if [EAGAIN, ENOENT, ENOTDIR, EROFS].contains(&error) {
        PersistFailure::NotReady
    } else {
        PersistFailure::Failed
    }
}

/// What [`load_or_create_refkey`] reports to the log.
#[derive(Clone, Copy)]
enum Note {
    AclUnsupported,
    StoreNotReady(Error),
    RoundTripFailed,
    Appeared,
    PersistFailed(Error),
    Latched,
}

/// The steps of loading or creating the machine ref-key: the key file and
/// the enclave, behind a trait so their order is tested without either.
trait RefkeySteps {
    /// The key file's bytes, a validated reference; `ENOENT` when the file
    /// is missing, any other error when it exists but cannot be used.
    fn read_file(&self) -> Result<KVec<u8>>;
    /// `Ok` once the key store keeps files across boots; `EAGAIN` before.
    fn store_ready(&self) -> Result;
    /// A new enclave ref-key, a validated reference.
    fn create(&self) -> Result<KVec<u8>>;
    /// Whether a new key still unseals and signs.
    fn passes_round_trip(&self, blob: &[u8]) -> bool;
    /// Writes `blob` as the key file atomically: `EEXIST`, replacing
    /// nothing, when one exists; never a partial file.
    fn publish(&self, blob: &[u8]) -> Result;
    /// Asks the enclave to delete a new key that is not kept.
    fn delete(&self, blob: &[u8]);
    fn note(&self, note: Note);
}

/// Drops a new key; with `latch`, no other is created until reboot, so a
/// key the enclave or the store keeps rejecting is not created on every
/// request.
fn reject_new_refkey(
    steps: &impl RefkeySteps,
    session: &mut RefkeySession,
    blob: &[u8],
    latch: bool,
) {
    steps.delete(blob);
    if latch {
        session.rejected = true;
        steps.note(Note::Latched);
    }
}

/// The machine ref-key: its file when one exists, otherwise a new key,
/// created only once the key store is ready and returned only once its file
/// is in place. The file is tried before anything else, so neither a key
/// rejected earlier this boot nor a store that was not ready then hides one.
fn load_or_create_refkey(
    steps: &impl RefkeySteps,
    session: &mut RefkeySession,
    attest_acl: bool,
    acl_supported: bool,
) -> Result<KVec<u8>> {
    match steps.read_file() {
        Err(e) if e == ENOENT => {}
        // An existing file, usable or not, is never replaced.
        loaded => return loaded,
    }
    session.may_create()?;
    // The ACL is fixed at creation and has only been tried on the profiles
    // with ref-key attestation. Elsewhere create no key at all rather than
    // one without the ACL the parameter asked for, which could never be
    // changed.
    if attest_acl && !acl_supported {
        if !session.acl_refusal_logged {
            session.acl_refusal_logged = true;
            steps.note(Note::AclUnsupported);
        }
        return Err(EOPNOTSUPP);
    }
    // A missing file says nothing while the store is not mounted: a key
    // created now could not be kept, or would hide the one there.
    if let Err(e) = steps.store_ready() {
        steps.note(Note::StoreNotReady(e));
        return Err(e);
    }
    let blob = steps.create()?;
    // A key created with an explicit ACL is persisted only once it has
    // proved it still signs and unseals: an existing key file is never
    // replaced, so a key the ACL locked out would end trusted-key sealing
    // on this slot for good.
    if !keep_new_refkey(attest_acl, || steps.passes_round_trip(&blob)) {
        steps.note(Note::RoundTripFailed);
        reject_new_refkey(steps, session, &blob, true);
        return Err(EKEYREJECTED);
    }
    let Err(e) = steps.publish(&blob) else {
        return Ok(blob);
    };
    // No file names the new key: it is deleted whatever the cause.
    match persist_failure(e) {
        PersistFailure::Appeared => {
            steps.note(Note::Appeared);
            reject_new_refkey(steps, session, &blob, false);
            steps.read_file()
        }
        PersistFailure::NotReady => {
            steps.note(Note::StoreNotReady(e));
            reject_new_refkey(steps, session, &blob, false);
            Err(EAGAIN)
        }
        PersistFailure::Failed => {
            steps.note(Note::PersistFailed(e));
            reject_new_refkey(steps, session, &blob, true);
            Err(e)
        }
    }
}

/// The machine ref-key file's bytes once they hold a usable reference.
/// Open errors are returned as they are (`ENOENT`: missing).
fn read_machine_refkey_file() -> Result<KVec<u8>> {
    let file = shim::StoreFile::open_readonly(machine_refkey_path())?;
    let size = machine_refkey_size(file.size()?)?;
    let mut blob = KVec::new();
    blob.resize(size, 0u8, GFP_KERNEL)?;
    file.read_exact(0, &mut blob)?;
    existing_refkey_point(&blob)?;
    Ok(blob)
}

/// [`RefkeySteps`] on the enclave, with `handle` recovered and unlocked.
struct EnclaveRefkeySteps<'a> {
    sep: &'a SepData,
    handle: crate::sks::KeyBagHandle,
    secret: &'a [u8],
}

impl RefkeySteps for EnclaveRefkeySteps<'_> {
    fn read_file(&self) -> Result<KVec<u8>> {
        let read = read_machine_refkey_file();
        if let Err(e) = &read {
            if *e != ENOENT {
                dev_err!(
                    self.sep.dev,
                    "sks: the machine ref-key file exists but cannot be used ({:?}); refusing replacement\n",
                    e
                );
            }
        }
        read
    }

    fn store_ready(&self) -> Result {
        shim::store_dir_ready(MACHINE_REFKEY_DIR)
    }

    fn create(&self) -> Result<KVec<u8>> {
        let Some(blob) = self.sep.sks_create_refkey(self.handle, self.secret) else {
            dev_warn!(
                self.sep.dev,
                "sks: could not create the machine ref-key; trusted-key sealing is unavailable for now\n"
            );
            return Err(EIO);
        };
        if existing_refkey_point(&blob).is_err() {
            dev_err!(self.sep.dev, "sks: the new ref-key names no usable public point\n");
            self.sep.sks_refkey_delete(self.handle, &blob);
            return Err(EIO);
        }
        Ok(blob)
    }

    fn passes_round_trip(&self, blob: &[u8]) -> bool {
        self.sep.sks_refkey_round_trip(self.handle, blob)
    }

    fn publish(&self, blob: &[u8]) -> Result {
        shim::store_publish(MACHINE_REFKEY_DIR, machine_refkey_name(), blob)
    }

    fn delete(&self, blob: &[u8]) {
        self.sep.sks_refkey_delete(self.handle, blob);
    }

    fn note(&self, note: Note) {
        let sep = self.sep;
        match note {
            Note::AclUnsupported => dev_err!(
                sep.dev,
                "sks: refkey_attest_acl=1 is only supported on profiles with ref-key attestation, not {}; not creating the machine ref-key (unset it to create one without the ACL)\n",
                sep.profile.name
            ),
            Note::StoreNotReady(e) => dev_warn!(
                sep.dev,
                "sks: the machine ref-key store (/var/lib) is not ready ({:?}); no key is created until it is\n",
                e
            ),
            Note::RoundTripFailed => dev_err!(
                sep.dev,
                "sks: the new ref-key with the attestation ACL failed its sign/unseal round trip; not persisting it\n"
            ),
            Note::Appeared => dev_warn!(
                sep.dev,
                "sks: a machine ref-key file appeared while creating one; loading it instead of this key\n"
            ),
            Note::PersistFailed(e) => {
                dev_err!(sep.dev, "sks: could not persist the machine ref-key ({:?})\n", e)
            }
            Note::Latched => dev_err!(
                sep.dev,
                "sks: no machine ref-key will be created again this boot; while its file is missing, trusted-key sealing and SEP_BIO_ATTEST fail with EKEYREJECTED until reboot\n"
            ),
        }
    }
}

// Validate only the envelope's DER framing. Its content may be encrypted and
// must remain byte-for-byte intact for the attestation consumer.
fn complete_attestation_der(der: &[u8]) -> bool {
    if der.len() < 2 || der[0] != 0x30 {
        return false;
    }
    let first = der[1];
    let (header, len) = if first < 0x80 {
        (2, usize::from(first))
    } else {
        let n = usize::from(first & 0x7f);
        // The export is bounded to 4096 bytes; longer DER length fields cannot
        // be canonical here. Also reject indefinite and overlong encodings.
        if n == 0 || n > 2 || der.len() < 2 + n || der[2] == 0 {
            return false;
        }
        let mut len = 0usize;
        for byte in &der[2..2 + n] {
            len = (len << 8) | usize::from(*byte);
        }
        if len < 128 {
            return false;
        }
        (2 + n, len)
    };
    len != 0 && header + len == der.len()
}

impl SepData {
    // System-key getters use keybag -1, not the target ref-key's designated
    // identity bag. Keep only the negotiated profile's operation envelope.
    // Only profiles with `refkey_attestation` (J314c, envelope 3) send it;
    // the variant-5 envelope here is unverified and unreached.
    fn sks_req_system_public_key(&self, der_set: &[u8]) -> Result<SksRequest> {
        let envelope = match self.profile.key_store {
            profile::KeyStore::Sepos13 { .. } => 3,
            profile::KeyStore::Variant5 => REFKEY_ENVELOPE_VERSION,
        };
        let mut body = image::Body::new();
        body.put_u32(0)?;
        body.put_u64(crate::sks::SKS_CLIENT_ID)?;
        body.put_i32(-1)?;
        body.put_u32(envelope)?;
        body.put_blob(der_set)?;
        let img = image::build_request(image::Version::V1, self.sks_timestamp_us(), &body)?;
        let len = self.sks_image_len(&img)?;
        let msg = crate::sks::encode_sks_perform_operation(self.sks_next_seq(), len).ok_or(EINVAL)?;
        Ok(SksRequest { name: crate::sks::SKS_PERFORM_OP_NAME, msg, img })
    }

    fn sks_req_refkey(&self, keybag: i32, der_set: &[u8]) -> Result<SksRequest> {
        let (keybag, envelope) = match self.profile.key_store {
            // The 13.5 operation envelope is 3. Use the designated identity
            // session rather than the source handle; class F with -1 expired
            // at the next boot on J313.
            profile::KeyStore::Sepos13 { .. } => {
                let user = crate::sks::DesignateUser::new(crate::SBIO_PROBE_USER_ID)
                    .ok_or(EINVAL)?;
                (user.special_handle().value(), 3)
            }
            profile::KeyStore::Variant5 => (keybag, REFKEY_ENVELOPE_VERSION),
        };
        let mut body = image::Body::new();
        body.put_u32(0)?;
        body.put_u64(crate::sks::SKS_CLIENT_ID)?;
        body.put_i32(keybag)?;
        body.put_u32(envelope)?;
        body.put_blob(der_set)?;
        let img = image::build_request(image::Version::V1, self.sks_timestamp_us(), &body)?;
        let len = self.sks_image_len(&img)?;
        let msg =
            crate::sks::encode_sks_perform_operation(self.sks_next_seq(), len).ok_or(EINVAL)?;
        Ok(SksRequest {
            name: crate::sks::SKS_PERFORM_OP_NAME,
            msg,
            img,
        })
    }

    fn sks_prepare_identity_refkey(
        &self,
        handle: crate::sks::KeyBagHandle,
        secret: &[u8],
    ) -> bool {
        if !self.keybag_designated.load(Relaxed) {
            self.sks_designate_user_keybag(handle, secret);
        }
        if !self.keybag_designated.load(Relaxed) {
            dev_warn!(self.dev, "sks: ref-key identity designation failed\n");
            return false;
        }
        let Some(user) = crate::sks::DesignateUser::new(crate::SBIO_PROBE_USER_ID) else {
            return false;
        };
        let Some(healthy) = self.sks_health_check(c"ref-key identity unlock") else {
            return false;
        };
        let Some(out) = self.sks_send(self.sks_req_unlock_special(
            user.special_handle(),
            secret,
            healthy,
        )) else {
            dev_warn!(self.dev, "sks: ref-key identity unlock got no reply\n");
            return false;
        };
        dev_info!(
            self.dev,
            "sks: ref-key identity unlock mailbox status {}\n",
            out.reply.status
        );
        if out.reply.status != 0 {
            return false;
        }
        let Some(body) = self.sks_report_response(c"DEVICE_STATE_TRANSITION", &out) else {
            return false;
        };
        body.len() == 20 && body[..4] == [0; 4]
    }

    fn sks_create_refkey(
        &self,
        handle: crate::sks::KeyBagHandle,
        secret: &[u8],
    ) -> Option<KVec<u8>> {
        let (protection_class, key_type) = match self.profile.key_store {
            // J313 accepted this non-class-F class and 13.5 EC key type for
            // creation, same-boot unseal, and post-reboot unseal. The exact
            // Apple policy name for class 9 is not established here.
            profile::KeyStore::Sepos13 { .. } => (9, 4),
            profile::KeyStore::Variant5 => (9, 5),
        };

        if self.profile.key_store == profile::KeyStore::Variant5 {
            // On variant 5 the ref-key is bound to the unlocked identity bag.
            if let Some(healthy) = self.sks_health_check(c"ref-key create") {
                let _ = self.sks_send(self.sks_req_change_lock_state(
                    handle,
                    LockState::Unlocked,
                    secret,
                    healthy,
                ));
            }
        } else if !self.sks_prepare_identity_refkey(handle, secret) {
            return None;
        }

        let attest_acl = *crate::module_parameters::refkey_attest_acl.value() != 0;
        let create_der = refkey_create_request(protection_class, key_type, attest_acl).ok()?;
        let cout = match self.sks_send(self.sks_req_refkey(handle.value(), &create_der)) {
            Some(out) => out,
            None => {
                dev_warn!(self.dev, "sks: ref-key create got no usable reply\n");
                return None;
            }
        };
        dev_info!(
            self.dev,
            "sks: ref-key create mailbox status {}, response {} bytes\n",
            cout.reply.status,
            cout.response.len()
        );
        if cout.reply.status != 0 {
            return None;
        }
        let cbody = self.sks_report_response(crate::sks::SKS_PERFORM_OP_NAME, &cout)?;
        let mut cf = proto::FieldCursor::new(cbody);
        let (Some(version), Some(cblob)) = (cf.i32(), cf.blob()) else {
            dev_warn!(self.dev, "sks: ref-key create reply was malformed\n");
            return None;
        };
        if version != 0 {
            dev_warn!(self.dev, "sks: ref-key create reply version {}\n", version);
            return None;
        }
        let mut refkey_blob: KVec<u8> = KVec::new();
        refkey_blob.extend_from_slice(cblob, GFP_KERNEL).ok()?;
        Some(refkey_blob)
    }

    /// Whether a freshly created ref-key signs (`osgn`) and unseals (`oecd`)
    /// a throwaway value, with `handle` still unlocked from its creation.
    fn sks_refkey_round_trip(&self, handle: crate::sks::KeyBagHandle, blob: &[u8]) -> bool {
        let Some(public_key) = Self::refkey_pub(blob) else {
            return false;
        };
        let probe = [0x5au8; 32];
        let Ok(sealed) = refkey_seal::ecies_seal(public_key, &probe) else {
            return false;
        };
        let unsealed = self.sks_refkey_unseal(handle, blob, &sealed);
        if unsealed.as_deref() != Some(&probe[..]) {
            return false;
        }
        self.sks_refkey_sign(handle, blob, &[0u8; 32]).is_some()
    }

    fn refkey_pub(blob: &[u8]) -> Option<&[u8]> {
        let rk_tlv = crate::der::refkey_find(blob, b"rk")?;
        let pub_raw =
            crate::der::refkey_find(rk_tlv, b"pub").and_then(crate::der::octet_string_body)?;
        (pub_raw.len() == refkey_seal::POINT_LEN).then_some(pub_raw)
    }

    /// Op `odel`: ask the enclave to delete a ref-key this boot created and
    /// does not keep. Best effort: the key is dropped either way.
    fn sks_refkey_delete(&self, handle: crate::sks::KeyBagHandle, blob: &[u8]) {
        use crate::der::RefKeyValue as RV;
        let request = crate::der::encode_refkey_set(&[
            (b"o".as_slice(), RV::Utf8(b"odel")),
            (b"rk".as_slice(), RV::Der(blob)),
        ]);
        let status = match request {
            Ok(der) => self
                .sks_send(self.sks_req_refkey(handle.value(), &der))
                .map(|out| out.reply.status),
            Err(_) => None,
        };
        match status {
            Some(0) => dev_info!(self.dev, "sks: deleted the rejected ref-key\n"),
            Some(status) => dev_warn!(
                self.dev,
                "sks: the enclave refused to delete the rejected ref-key (status {})\n",
                status
            ),
            None => dev_warn!(self.dev, "sks: deleting the rejected ref-key got no reply\n"),
        }
    }

    /// Load the machine ref-key, or create and persist one when its file is
    /// missing, with `handle` recovered and unlocked by the caller.
    pub(crate) fn sks_machine_refkey(&self, handle: crate::sks::KeyBagHandle, secret: &[u8]) {
        let mut session = self.refkey_session.lock();
        let _ = self.machine_refkey_locked(&mut session, handle, secret);
    }

    fn machine_refkey_locked(
        &self,
        session: &mut RefkeySession,
        handle: crate::sks::KeyBagHandle,
        secret: &[u8],
    ) -> Result {
        if self.machine_refkey.lock().is_some() {
            return Ok(());
        }
        let steps = EnclaveRefkeySteps { sep: self, handle, secret };
        let attest_acl = *crate::module_parameters::refkey_attest_acl.value() != 0;
        let blob =
            load_or_create_refkey(&steps, session, attest_acl, self.profile.refkey_attestation)?;
        self.cache_machine_refkey(blob)
    }

    /// Caches a validated reference, unless a key is cached already: a
    /// consumer may have loaded one meanwhile, and it is never replaced.
    fn cache_machine_refkey(&self, blob: KVec<u8>) -> Result {
        let mut pub_raw: KVec<u8> = KVec::new();
        pub_raw.extend_from_slice(existing_refkey_point(&blob)?, GFP_KERNEL)?;
        let mut cached = self.machine_refkey.lock();
        if cached.is_none() {
            *cached = Some(MachineRefKey { blob, pub_raw });
        }
        Ok(())
    }

    // Export must work after reboot without taking ensure_machine_refkey's
    // create-on-missing path. Loading an existing wrapped reference is read-only.
    fn load_existing_machine_refkey(&self) -> Result<()> {
        if self.machine_refkey.lock().is_some() {
            return Ok(());
        }
        self.cache_machine_refkey(read_machine_refkey_file().map_err(refkey_open_error)?)
    }

    /// The cached machine ref-key, loaded or, when its file is missing,
    /// created. An existing file is loaded first, always; `EKEYREJECTED`
    /// only when it is missing and a key created this boot was rejected,
    /// `EAGAIN` while the key store is not mounted.
    fn ensure_machine_refkey(&self) -> Result<()> {
        if self.machine_refkey.lock().is_some() {
            return Ok(());
        }
        let mut session = self.refkey_session.lock();
        if existing_or_may_create(self.load_existing_machine_refkey(), &session)? {
            return Ok(());
        }
        if !self.sks_ready() {
            return Err(ENODEV);
        }
        let keybag::State::Present(stored) = keybag::read(keybag::Slot::Identity)? else {
            return Err(ENODEV);
        };
        let (handle, _uuid) = self.sks_recover(&stored).ok_or(EIO)?;
        let result = self.machine_refkey_locked(&mut session, handle, stored.secret());
        let _ = self.sks_send(self.sks_req_unload_keybag(handle));
        result
    }

    pub(crate) fn refkey_seal_trusted(&self, key: &[u8]) -> Result<KVec<u8>> {
        self.wait_for_trusted_ready()?;
        self.ensure_machine_refkey()?;
        let sealed = {
            let guard = self.machine_refkey.lock();
            let mk = guard.as_ref().ok_or(ENODEV)?;
            refkey_seal::ecies_seal(&mk.pub_raw, key)?
        };

        // The cached public key can still encrypt after the identity bag
        // stops admitting its private ref-key. Do not return a new trusted
        // blob unless this bag can recover it. Release the cache lock before
        // unsealing, which acquires that lock again.
        let recovered = crate::Secret(self.refkey_unseal_trusted(&sealed)?);
        if &*recovered != key {
            dev_err!(self.dev, "trusted-keys: refusing a new blob whose private-key round trip failed\n");
            return Err(EIO);
        }
        Ok(sealed)
    }

    pub(crate) fn refkey_unseal_trusted(&self, sealed: &[u8]) -> Result<KVec<u8>> {
        self.wait_for_trusted_ready()?;
        self.ensure_machine_refkey()?;
        let blob = {
            let guard = self.machine_refkey.lock();
            let mk = guard.as_ref().ok_or(ENODEV)?;
            let mut b: KVec<u8> = KVec::new();
            b.extend_from_slice(&mk.blob, GFP_KERNEL)?;
            b
        };
        let _session = self.refkey_session.lock();
        let keybag::State::Present(stored) = keybag::read(keybag::Slot::Identity)? else {
            return Err(ENODEV);
        };
        let (handle, _uuid) = self.sks_recover(&stored).ok_or(EIO)?;
        if self.profile.key_store == profile::KeyStore::Variant5 {
            if let Some(healthy) = self.sks_health_check(c"trusted-key unseal") {
                let _ = self.sks_send(self.sks_req_change_lock_state(
                    handle,
                    LockState::Unlocked,
                    stored.secret(),
                    healthy,
                ));
            }
        } else if !self.sks_prepare_identity_refkey(handle, stored.secret()) {
            let _ = self.sks_send(self.sks_req_unload_keybag(handle));
            return Err(EIO);
        }
        let recovered = self.sks_refkey_unseal(handle, &blob, sealed);
        let _ = self.sks_send(self.sks_req_unload_keybag(handle));
        recovered.ok_or(EIO)
    }

    /// Op `osgn`: ECDSA-P256 over `challenge` as the pre-computed digest.
    fn sks_refkey_sign(
        &self,
        handle: crate::sks::KeyBagHandle,
        refkey_blob: &[u8],
        challenge: &[u8],
    ) -> Option<KVec<u8>> {
        use crate::der::RefKeyValue as RV;
        let mut items: KVec<(&[u8], RV<'_>)> = KVec::new();
        items.push((b"o", RV::Utf8(b"osgn")), GFP_KERNEL).ok()?;
        items.push((b"d", RV::Octets(challenge)), GFP_KERNEL).ok()?;
        items.push((b"rk", RV::Der(refkey_blob)), GFP_KERNEL).ok()?;
        let der = crate::der::encode_refkey_set(&items).ok()?;
        let out = self.sks_send(self.sks_req_refkey(handle.value(), &der))?;
        if out.reply.status != 0 {
            dev_warn!(
                self.dev,
                "sks: ref-key attest sign failed (status {})\n",
                out.reply.status
            );
            return None;
        }
        let body = self.sks_report_response(crate::sks::SKS_PERFORM_OP_NAME, &out)?;
        let mut f = proto::FieldCursor::new(body);
        let (Some(0), Some(sig)) = (f.i32(), f.blob()) else {
            return None;
        };
        // Enclave wraps the sig in OCTET STRING { SEQUENCE { r, s } }; strip to inner DER.
        let der_sig = crate::der::octet_string_body(sig).unwrap_or(sig);
        let mut owned: KVec<u8> = KVec::new();
        owned.extend_from_slice(der_sig, GFP_KERNEL).ok()?;
        Some(owned)
    }

    /// Proof of key possession: the machine ref-key signs `challenge` (`osgn`).
    /// This is a bare signature, not an attestation chain; committed-UIK
    /// attestation of the same key is [`Self::refkey_export_attestation`],
    /// which needs a key created with `refkey_attest_acl=1`.
    ///
    /// Only with `may_create` (a CAP_SYS_ADMIN caller) is a missing key
    /// created; otherwise an existing one is loaded, and `ENOKEY` means
    /// there is none. Touch ID activation creates it at boot.
    pub(crate) fn refkey_attest_sign(
        &self,
        challenge: &[u8],
        may_create: bool,
    ) -> Result<(KVec<u8>, KVec<u8>)> {
        if may_create {
            self.ensure_machine_refkey()?;
        } else {
            self.load_existing_machine_refkey()?;
        }
        let (blob, pubk) = {
            let guard = self.machine_refkey.lock();
            let mk = guard.as_ref().ok_or(ENODEV)?;
            let mut b: KVec<u8> = KVec::new();
            b.extend_from_slice(&mk.blob, GFP_KERNEL)?;
            let mut p: KVec<u8> = KVec::new();
            p.extend_from_slice(&mk.pub_raw, GFP_KERNEL)?;
            (b, p)
        };
        let _session = self.refkey_session.lock();
        let keybag::State::Present(stored) = keybag::read(keybag::Slot::Identity)? else {
            return Err(ENODEV);
        };
        let (handle, _uuid) = self.sks_recover(&stored).ok_or(EIO)?;
        // As for unseal and export: on the 13.5 key store sks_req_refkey()
        // addresses the designated identity session, not `handle`, so that
        // session is what must be unlocked; unlocking `handle` alone does
        // not reach it. This path matches the creation round trip, which
        // signs after the same preparation, but a standalone attest sign
        // on it has not been run on hardware. It fails closed (EIO) when
        // the preparation fails.
        if self.profile.key_store == profile::KeyStore::Variant5 {
            if let Some(healthy) = self.sks_health_check(c"ref-key attest") {
                let _ = self.sks_send(self.sks_req_change_lock_state(
                    handle,
                    LockState::Unlocked,
                    stored.secret(),
                    healthy,
                ));
            }
        } else if !self.sks_prepare_identity_refkey(handle, stored.secret()) {
            dev_warn!(self.dev, "sks: ref-key attest could not unlock the identity session\n");
            let _ = self.sks_send(self.sks_req_unload_keybag(handle));
            return Err(EIO);
        }
        let sig = self.sks_refkey_sign(handle, &blob, challenge);
        let _ = self.sks_send(self.sks_req_unload_keybag(handle));
        Ok((sig.ok_or(EIO)?, pubk))
    }

    /// Export committed-UIK attestation of the existing machine key.
    /// This path never creates, replaces, or persists a key, and never logs its
    /// reference blob, public point, or attestation payload.
    ///
    /// Only on J314c, the one board `oska` has run on; elsewhere
    /// `EOPNOTSUPP` before any exchange. On J314c (the T6000 profile, the
    /// 13.5 key store) the request goes through the envelope-3 branches
    /// below; the variant-5 branches are unreached until another board is
    /// verified and enabled in its profile.
    pub(crate) fn refkey_export_attestation(&self) -> Result<(KVec<u8>, KVec<u8>)> {
        use crate::der::RefKeyValue as RV;
        if !self.profile.refkey_attestation {
            return Err(EOPNOTSUPP);
        }
        self.wait_for_trusted_ready()?;
        self.load_existing_machine_refkey()?;
        let (blob, public_key) = {
            let guard = self.machine_refkey.lock();
            let mk = guard.as_ref().ok_or(ENOKEY)?;
            // Take both from one cached snapshot and verify the public point
            // is the point embedded in the exact reference passed to oska.
            if Self::refkey_pub(&mk.blob) != Some(mk.pub_raw.as_slice())
                || mk.pub_raw.first() != Some(&4)
            {
                return Err(EIO);
            }
            let mut blob = KVec::new();
            blob.extend_from_slice(&mk.blob, GFP_KERNEL)?;
            let mut public_key = KVec::new();
            public_key.extend_from_slice(&mk.pub_raw, GFP_KERNEL)?;
            (blob, public_key)
        };
        let mut session = self.refkey_session.lock();
        let keybag::State::Present(stored) = keybag::read(keybag::Slot::Identity)? else {
            return Err(ENOKEY);
        };
        let (handle, _uuid) = self.sks_recover(&stored).ok_or(EIO)?;
        // Keep every failure inside this closure so the recovered bag is
        // unloaded on both success and failure.
        let result = (|| {
            if self.profile.key_store == profile::KeyStore::Variant5 {
                let healthy = self.sks_health_check(c"system-key attestation").ok_or(EIO)?;
                let out = self.sks_send(self.sks_req_change_lock_state(
                    handle, LockState::Unlocked, stored.secret(), healthy,
                )).ok_or(EIO)?;
                if out.reply.status != 0 {
                    return Err(EIO);
                }
            } else if !self.sks_prepare_identity_refkey(handle, stored.secret()) {
                return Err(EIO);
            }
            let mut items: KVec<(&[u8], RV<'_>)> = KVec::new();
            items.push((b"o", RV::Utf8(b"oska")), GFP_KERNEL)?;
            items.push((b"rk", RV::Der(&blob)), GFP_KERNEL)?;
            items.push((b"skt", RV::Integer(2)), GFP_KERNEL)?;
            items.push((b"skg", RV::Integer(2)), GFP_KERNEL)?;
            let request = crate::der::encode_refkey_set(&items)?;
            let out = self.sks_send(self.sks_req_refkey(handle.value(), &request)).ok_or(EIO)?;
            if out.reply.status != 0 {
                // A ref-key created without the attestation ACL is refused;
                // the ACL is fixed at creation. The status does not say
                // whether that is the cause. Logged once a boot: every
                // export of such a key is refused the same way.
                if !session.attest_refusal_logged {
                    session.attest_refusal_logged = true;
                    dev_warn!(
                        self.dev,
                        "sks: the enclave refused to attest the machine ref-key (status {}); a key created without refkey_attest_acl=1 is refused this way, but the status does not name the cause (not logged again this boot)\n",
                        out.reply.status
                    );
                }
                return Err(EIO);
            }
            let body = self.sks_report_response(crate::sks::SKS_PERFORM_OP_NAME, &out).ok_or(EIO)?;
            let mut fields = proto::FieldCursor::new(body);
            let (Some(0), Some(der)) = (fields.i32(), fields.blob()) else {
                return Err(EIO);
            };
            if der.len() > crate::bio::EXPORT_ATTESTATION_MAX {
                return Err(EOVERFLOW);
            }
            if !complete_attestation_der(der) {
                return Err(EIO);
            }
            let mut exported = KVec::new();
            exported.extend_from_slice(der, GFP_KERNEL)?;
            Ok(exported)
        })();
        let _ = self.sks_send(self.sks_req_unload_keybag(handle));
        Ok((result?, public_key))
    }

    /// Read SIK (1,1) or committed UIK (2,2) public data, without creating a key.
    /// The returned bytes are opaque; callers must not assume a point encoding.
    pub(crate) fn refkey_system_public_key(
        &self,
        system_key_type: u32,
        generation: u32,
    ) -> Result<KVec<u8>> {
        use crate::der::RefKeyValue as RV;
        if !system_key_selector_ok(system_key_type, generation) {
            return Err(EINVAL);
        }
        // As the export: only on J314c, where `oskgp` has run.
        if !self.profile.refkey_attestation {
            return Err(EOPNOTSUPP);
        }
        self.wait_for_trusted_ready()?;
        let mut items: KVec<(&[u8], RV<'_>)> = KVec::new();
        items.push((b"o", RV::Utf8(b"oskgp")), GFP_KERNEL)?;
        items.push((b"skt", RV::Integer(system_key_type)), GFP_KERNEL)?;
        items.push((b"skg", RV::Integer(generation)), GFP_KERNEL)?;
        let request = crate::der::encode_refkey_set(&items)?;
        let out = self.sks_send(self.sks_req_system_public_key(&request)).ok_or(EIO)?;
        if out.reply.status != 0 {
            return Err(EIO);
        }
        // As for other SKS operations, strip the IPC image, then require a
        // successful status and one bounded length-delimited blob. Reject an
        // unexpected layout instead of returning framed bytes.
        let body = self.sks_report_response(crate::sks::SKS_PERFORM_OP_NAME, &out).ok_or(EIO)?;
        let mut fields = proto::FieldCursor::new(body);
        let (Some(0), Some(data)) = (fields.i32(), fields.blob()) else {
            return Err(EIO);
        };
        if data.is_empty() {
            return Err(EIO);
        }
        if data.len() > crate::bio::EXPORT_ATTESTATION_MAX {
            return Err(EOVERFLOW);
        }
        let mut exported = KVec::new();
        exported.extend_from_slice(data, GFP_KERNEL)?;
        Ok(exported)
    }

    /// Enclave ECIES-decrypt (o = "oecd"); takes the ephemeral from the front of `d`.
    fn sks_refkey_unseal(
        &self,
        handle: crate::sks::KeyBagHandle,
        refkey_blob: &[u8],
        sealed: &[u8],
    ) -> Option<KVec<u8>> {
        use crate::der::RefKeyValue as RV;
        let mut items: KVec<(&[u8], RV<'_>)> = KVec::new();
        items.push((b"o", RV::Utf8(b"oecd")), GFP_KERNEL).ok()?;
        items.push((b"d", RV::Octets(sealed)), GFP_KERNEL).ok()?;
        items.push((b"rk", RV::Der(refkey_blob)), GFP_KERNEL).ok()?;
        let der = crate::der::encode_refkey_set(&items).ok()?;
        let out = self.sks_send(self.sks_req_refkey(handle.value(), &der))?;
        if out.reply.status != 0 {
            dev_warn!(
                self.dev,
                "trusted-keys: ref-key unseal failed (status {})\n",
                out.reply.status
            );
            return None;
        }
        let body = self.sks_report_response(crate::sks::SKS_PERFORM_OP_NAME, &out)?;
        let mut f = proto::FieldCursor::new(body);
        match (f.i32(), f.blob()) {
            (Some(0), Some(rec)) => {
                let mut owned = KVec::new();
                owned.extend_from_slice(rec, GFP_KERNEL).ok()?;
                Some(owned)
            }
            _ => None,
        }
    }
}

#[cfg(CONFIG_APPLE_SEP_KUNIT_TEST)]
#[::kernel::macros::kunit_tests(apple_sep_refkey_der)]
mod tests {
    use super::*;

    fn sequence(header: &[u8], body_len: usize) -> Result<KVec<u8>> {
        let mut der = KVec::new();
        der.extend_from_slice(header, GFP_KERNEL)?;
        der.resize(header.len() + body_len, 0x5a, GFP_KERNEL)?;
        Ok(der)
    }

    #[test]
    fn attestation_der_accepts_canonical_lengths() -> Result<()> {
        assert!(complete_attestation_der(&sequence(&[0x30, 0x02], 2)?));
        assert!(complete_attestation_der(&sequence(&[0x30, 0x7f], 127)?));
        assert!(complete_attestation_der(&sequence(&[0x30, 0x81, 0x80], 128)?));
        assert!(complete_attestation_der(&sequence(&[0x30, 0x82, 0x01, 0x00], 256)?));
        assert!(complete_attestation_der(&sequence(&[0x30, 0x82, 0x0f, 0xfc], 4092)?));
        Ok(())
    }

    #[test]
    fn attestation_der_rejects_bad_framing() -> Result<()> {
        assert!(!complete_attestation_der(&[]));
        assert!(!complete_attestation_der(&[0x30]));
        // Not a SEQUENCE, empty, truncated, trailing bytes.
        assert!(!complete_attestation_der(&sequence(&[0x31, 0x02], 2)?));
        assert!(!complete_attestation_der(&[0x30, 0x00]));
        assert!(!complete_attestation_der(&sequence(&[0x30, 0x03], 2)?));
        assert!(!complete_attestation_der(&sequence(&[0x30, 0x02], 3)?));
        // Indefinite, non-minimal, leading zero, length field too long.
        assert!(!complete_attestation_der(&sequence(&[0x30, 0x80], 2)?));
        assert!(!complete_attestation_der(&sequence(&[0x30, 0x81, 0x7f], 127)?));
        assert!(!complete_attestation_der(&sequence(&[0x30, 0x82, 0x00, 0x80], 128)?));
        assert!(!complete_attestation_der(&sequence(&[0x30, 0x83, 0x00, 0x01, 0x00], 256)?));
        // Long form with the length bytes cut off.
        assert!(!complete_attestation_der(&[0x30, 0x82, 0x01]));
        Ok(())
    }

    /// A reference as the enclave returns it: `rk` holding `pub`.
    fn reference(point: &[u8]) -> Result<KVec<u8>> {
        use crate::der::RefKeyValue as RV;
        let rk = crate::der::encode_refkey_set(&[(b"pub".as_slice(), RV::Octets(point))])?;
        crate::der::encode_refkey_set(&[(b"rk".as_slice(), RV::Der(&rk))])
    }

    #[test]
    fn the_create_request_carries_the_acl_only_when_asked() -> Result<()> {
        use crate::der::refkey_find;
        let plain = refkey_create_request(9, 4, false)?;
        assert!(refkey_find(&plain, b"o") == Some(&[0x0c, 0x02, b'o', b'c'][..]));
        assert!(refkey_find(&plain, b"bc") == Some(&[0x02, 0x01, 9][..]));
        assert!(refkey_find(&plain, b"kt") == Some(&[0x02, 0x01, 4][..]));
        assert!(refkey_find(&plain, b"acl").is_none());

        let attest = refkey_create_request(9, 5, true)?;
        assert!(refkey_find(&attest, b"o") == Some(&[0x0c, 0x02, b'o', b'c'][..]));
        assert!(refkey_find(&attest, b"kt") == Some(&[0x02, 0x01, 5][..]));
        let acl = refkey_find(&attest, b"acl").ok_or(EINVAL)?;
        // Exactly oa and odel, both true, as a canonical SET.
        let expected: &[u8] = &[
            0x31, 0x14, //
            0x30, 0x07, 0x0c, 0x02, b'o', b'a', 0x01, 0x01, 0xff, //
            0x30, 0x09, 0x0c, 0x04, b'o', b'd', b'e', b'l', 0x01, 0x01, 0xff,
        ];
        assert_eq!(acl, expected);
        Ok(())
    }

    #[test]
    fn only_an_acl_key_must_pass_the_round_trip() {
        let mut ran = false;
        assert!(keep_new_refkey(false, || {
            ran = true;
            false
        }));
        assert!(!ran);
        assert!(keep_new_refkey(true, || true));
        assert!(!keep_new_refkey(true, || false));
    }

    use core::cell::Cell;

    /// The key file and enclave as [`load_or_create_refkey`] sees them.
    /// `file` is `None` while missing, `Some(Ok(byte))` holding a one-byte
    /// reference, `Some(Err(e))` existing but unusable.
    struct FakeSteps {
        file: Cell<Option<core::result::Result<u8, Error>>>,
        ready: Cell<Result>,
        round_trip: bool,
        publish: Cell<Result>,
        /// A key file holding this byte appears while publishing (`EEXIST`).
        appears: Option<u8>,
        created: Cell<u32>,
        deleted: Cell<u32>,
        published: Cell<u32>,
    }

    /// The byte of a reference this fake's enclave creates.
    const NEW: u8 = 0x20;

    impl FakeSteps {
        fn new() -> Self {
            Self {
                file: Cell::new(None),
                ready: Cell::new(Ok(())),
                round_trip: true,
                publish: Cell::new(Ok(())),
                appears: None,
                created: Cell::new(0),
                deleted: Cell::new(0),
                published: Cell::new(0),
            }
        }
    }

    fn one_byte(byte: u8) -> Result<KVec<u8>> {
        let mut blob = KVec::new();
        blob.push(byte, GFP_KERNEL)?;
        Ok(blob)
    }

    impl RefkeySteps for FakeSteps {
        fn read_file(&self) -> Result<KVec<u8>> {
            match self.file.get() {
                None => Err(ENOENT),
                Some(Ok(byte)) => one_byte(byte),
                Some(Err(e)) => Err(e),
            }
        }

        fn store_ready(&self) -> Result {
            self.ready.get()
        }

        fn create(&self) -> Result<KVec<u8>> {
            self.created.set(self.created.get() + 1);
            one_byte(NEW)
        }

        fn passes_round_trip(&self, _blob: &[u8]) -> bool {
            self.round_trip
        }

        fn publish(&self, blob: &[u8]) -> Result {
            if let Some(byte) = self.appears {
                self.file.set(Some(Ok(byte)));
                return Err(EEXIST);
            }
            self.publish.get()?;
            self.published.set(self.published.get() + 1);
            self.file.set(Some(Ok(blob[0])));
            Ok(())
        }

        fn delete(&self, _blob: &[u8]) {
            self.deleted.set(self.deleted.get() + 1);
        }

        fn note(&self, _note: Note) {}
    }

    fn obtain(steps: &FakeSteps, session: &mut RefkeySession) -> Result<u8> {
        load_or_create_refkey(steps, session, false, true).map(|blob| blob[0])
    }

    #[test]
    fn a_missing_file_gets_a_new_persisted_key() {
        let steps = FakeSteps::new();
        let mut session = RefkeySession::new();
        assert_eq!(obtain(&steps, &mut session), Ok(NEW));
        assert_eq!((steps.created.get(), steps.published.get()), (1, 1));
        assert_eq!(steps.deleted.get(), 0);
        // The next request loads the file rather than creating again.
        assert_eq!(obtain(&steps, &mut session), Ok(NEW));
        assert_eq!(steps.created.get(), 1);
    }

    #[test]
    fn the_latch_never_hides_an_existing_file() {
        let steps = FakeSteps::new();
        steps.file.set(Some(Ok(7)));
        let mut session = RefkeySession::new();
        session.rejected = true;
        assert_eq!(obtain(&steps, &mut session), Ok(7));
        assert_eq!(steps.created.get(), 0);

        // ensure_machine_refkey: the file is tried before the latch.
        assert_eq!(existing_or_may_create(Ok(()), &session), Ok(true));
        assert_eq!(existing_or_may_create(Err(ENOKEY), &session), Err(EKEYREJECTED));
        assert_eq!(existing_or_may_create(Err(EIO), &session), Err(EIO));
        session.rejected = false;
        assert_eq!(existing_or_may_create(Err(ENOKEY), &session), Ok(false));
        assert_eq!(existing_or_may_create(Err(EACCES), &session), Err(EACCES));
    }

    #[test]
    fn an_unusable_file_is_never_replaced() {
        let steps = FakeSteps::new();
        let mut session = RefkeySession::new();
        for error in [EINVAL, EACCES, EIO] {
            steps.file.set(Some(Err(error)));
            assert_eq!(obtain(&steps, &mut session), Err(error));
        }
        assert_eq!(steps.created.get(), 0);
        assert!(!session.rejected);
    }

    #[test]
    fn nothing_is_created_or_latched_before_the_store_is_ready() {
        let steps = FakeSteps::new();
        steps.ready.set(Err(EAGAIN));
        let mut session = RefkeySession::new();
        assert_eq!(obtain(&steps, &mut session), Err(EAGAIN));
        assert_eq!(obtain(&steps, &mut session), Err(EAGAIN));
        assert_eq!((steps.created.get(), steps.deleted.get()), (0, 0));
        assert!(!session.rejected);

        // /var is mounted later, holding a key: it loads.
        steps.ready.set(Ok(()));
        steps.file.set(Some(Ok(9)));
        assert_eq!(obtain(&steps, &mut session), Ok(9));
        assert_eq!(steps.created.get(), 0);
    }

    #[test]
    fn a_store_lost_while_persisting_is_retried_not_latched() {
        let mut session = RefkeySession::new();
        for error in [ENOENT, EROFS, ENOTDIR, EAGAIN] {
            let steps = FakeSteps::new();
            steps.publish.set(Err(error));
            assert_eq!(obtain(&steps, &mut session), Err(EAGAIN));
            // The new key is deleted, no file is left, nothing latched.
            assert_eq!(steps.deleted.get(), 1);
            assert!(steps.file.get().is_none());
            assert!(!session.rejected);
        }
    }

    #[test]
    fn a_failed_persist_deletes_the_key_and_latches() {
        let steps = FakeSteps::new();
        steps.publish.set(Err(EIO));
        let mut session = RefkeySession::new();
        assert_eq!(obtain(&steps, &mut session), Err(EIO));
        assert_eq!((steps.created.get(), steps.deleted.get()), (1, 1));
        // No partial file is left to block later boots.
        assert!(steps.file.get().is_none());
        assert!(session.rejected);
        assert_eq!(obtain(&steps, &mut session), Err(EKEYREJECTED));
        assert_eq!(steps.created.get(), 1);
        // A key file that shows up later still loads.
        steps.file.set(Some(Ok(3)));
        assert_eq!(obtain(&steps, &mut session), Ok(3));
    }

    #[test]
    fn a_file_that_appears_while_creating_is_loaded() {
        let mut steps = FakeSteps::new();
        steps.appears = Some(5);
        let mut session = RefkeySession::new();
        assert_eq!(obtain(&steps, &mut session), Ok(5));
        assert_eq!((steps.created.get(), steps.deleted.get()), (1, 1));
        assert_eq!(steps.published.get(), 0);
        assert!(!session.rejected);
    }

    #[test]
    fn a_key_failing_its_round_trip_is_deleted_and_latched() {
        let mut steps = FakeSteps::new();
        steps.round_trip = false;
        let mut session = RefkeySession::new();
        assert_eq!(
            load_or_create_refkey(&steps, &mut session, true, true).map(|b| b[0]),
            Err(EKEYREJECTED)
        );
        assert_eq!((steps.deleted.get(), steps.published.get()), (1, 0));
        assert!(session.rejected);
    }

    #[test]
    fn the_acl_is_refused_without_ref_key_attestation() {
        let steps = FakeSteps::new();
        let mut session = RefkeySession::new();
        let result = load_or_create_refkey(&steps, &mut session, true, false);
        assert_eq!(result.err(), Some(EOPNOTSUPP));
        assert!(session.acl_refusal_logged);
        assert_eq!(steps.created.get(), 0);
        // Without the ACL nothing needs the round trip.
        assert_eq!(obtain(&steps, &mut session), Ok(NEW));
    }

    #[test]
    fn persist_failures_are_sorted() {
        assert_eq!(persist_failure(EEXIST), PersistFailure::Appeared);
        for error in [EAGAIN, ENOENT, ENOTDIR, EROFS] {
            assert_eq!(persist_failure(error), PersistFailure::NotReady);
        }
        for error in [EIO, ENOSPC, EDQUOT, EOPNOTSUPP, EACCES, EXDEV] {
            assert_eq!(persist_failure(error), PersistFailure::Failed);
        }
    }

    #[test]
    fn a_rejected_key_stops_creation_for_the_boot() {
        let mut session = RefkeySession::new();
        assert_eq!(session.may_create(), Ok(()));
        session.rejected = true;
        assert_eq!(session.may_create(), Err(EKEYREJECTED));
        assert_eq!(session.may_create(), Err(EKEYREJECTED));
    }

    #[test]
    fn only_a_missing_key_file_is_enokey() {
        assert_eq!(refkey_open_error(ENOENT), ENOKEY);
        for error in [EACCES, EIO, EPERM, ENOTDIR, ELOOP, ENOMEM] {
            assert_eq!(refkey_open_error(error), error);
        }
    }

    #[test]
    fn key_file_sizes_are_bounded() {
        assert_eq!(machine_refkey_size(0), Err(EINVAL));
        assert_eq!(machine_refkey_size(1), Ok(1));
        assert_eq!(machine_refkey_size(8192), Ok(8192));
        assert_eq!(machine_refkey_size(8193), Err(EINVAL));
        assert_eq!(machine_refkey_size(u64::MAX), Err(EINVAL));
    }

    #[test]
    fn an_existing_key_needs_an_uncompressed_point() -> Result<()> {
        let mut point = [0x11u8; refkey_seal::POINT_LEN];
        point[0] = 4;
        let blob = reference(&point)?;
        assert!(existing_refkey_point(&blob) == Ok(&point[..]));

        // Compressed or otherwise prefixed, short, long, no rk, no pub.
        point[0] = 2;
        assert_eq!(existing_refkey_point(&reference(&point)?).err(), Some(EINVAL));
        point[0] = 4;
        let short = reference(&point[..point.len() - 1])?;
        assert_eq!(existing_refkey_point(&short).err(), Some(EINVAL));
        let mut long = KVec::new();
        long.extend_from_slice(&point, GFP_KERNEL)?;
        long.push(0, GFP_KERNEL)?;
        assert_eq!(existing_refkey_point(&reference(&long)?).err(), Some(EINVAL));
        use crate::der::RefKeyValue as RV;
        let no_rk = crate::der::encode_refkey_set(&[(b"pub".as_slice(), RV::Octets(&point))])?;
        assert_eq!(existing_refkey_point(&no_rk).err(), Some(EINVAL));
        let empty_rk = crate::der::encode_refkey_set(&[])?;
        let no_pub = crate::der::encode_refkey_set(&[(b"rk".as_slice(), RV::Der(&empty_rk))])?;
        assert_eq!(existing_refkey_point(&no_pub).err(), Some(EINVAL));
        assert_eq!(existing_refkey_point(&[]).err(), Some(EINVAL));
        assert_eq!(existing_refkey_point(&[0x31, 0x00]).err(), Some(EINVAL));
        Ok(())
    }

    #[test]
    fn only_sik_and_committed_uik_are_exported() {
        assert!(system_key_selector_ok(1, 1));
        assert!(system_key_selector_ok(2, 2));
        for (system_key_type, generation) in [(0, 0), (1, 2), (2, 1), (1, 0), (3, 3), (u32::MAX, 2)]
        {
            assert!(!system_key_selector_ok(system_key_type, generation));
        }
    }
}
