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

fn system_key_selector_ok(system_key_type: u32, generation: u32) -> bool {
    matches!((system_key_type, generation), (1, 1) | (2, 2))
}

fn complete_attestation_der(der: &[u8]) -> bool {
    if der.len() < 2 || der[0] != 0x30 {
        return false;
    }
    let first = der[1];
    let (header, len) = if first < 0x80 {
        (2, usize::from(first))
    } else {
        let n = usize::from(first & 0x7f);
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

/// System key types allowed by read-only system-key queries (`oskgp`, `oskc2`)
/// and ref-key attestation (`oska`).
pub(crate) const SYSKEY_SIK: u32 = 1;
pub(crate) const ATTEST_KEY_UIK: u32 = 2;
pub(crate) const SYSKEY_OIK: u32 = 6;
pub(crate) const ATTEST_KEY_DAK: u32 = 9;
pub(crate) const SYSKEY_SDAK: u32 = 10;
/// System key generations allowed for read-only queries: factory (1, SIK only)
/// and committed (2, UIK/OIK/DAK/SDAK). Proposed (3) is never admitted.
pub(crate) const SYSKEY_GEN_FACTORY: u32 = 1;
pub(crate) const ATTEST_GEN_COMMITTED: u32 = 2;

/// Strict read-only `(skt, skg)` allowlist for `oskgp` and `oskc2`.
/// Never permits generation 3 (proposed) or unknown key types.
pub(crate) const fn syskey_readonly_allowed(skt: u32, skg: u32) -> bool {
    matches!(
        (skt, skg),
        (SYSKEY_SIK, SYSKEY_GEN_FACTORY)
            | (ATTEST_KEY_UIK, ATTEST_GEN_COMMITTED)
            | (SYSKEY_OIK, ATTEST_GEN_COMMITTED)
            | (ATTEST_KEY_DAK, ATTEST_GEN_COMMITTED)
            | (SYSKEY_SDAK, ATTEST_GEN_COMMITTED)
    )
}

/// Builds the canonical key-sorted DER `SET OF SEQUENCE` for read-only SKS
/// system-key public-key lookup (`o = "oskgp"`).
pub(crate) fn build_syskey_pub_der(skt: u32, skg: u32) -> Result<KVec<u8>> {
    use crate::der::RefKeyValue as RV;

    if !syskey_readonly_allowed(skt, skg) {
        return Err(EINVAL);
    }
    crate::der::encode_refkey_set(&[
        (b"o".as_slice(), RV::Utf8(b"oskgp")),
        (b"skg".as_slice(), RV::Integer(skg)),
        (b"skt".as_slice(), RV::Integer(skt)),
    ])
}

/// Builds the canonical key-sorted DER `SET OF SEQUENCE` for read-only SKS
/// system-key certification (`o = "oskc2"`) with an optional bounded `salt`.
pub(crate) fn build_syskey_cert_der(skt: u32, skg: u32, salt: &[u8]) -> Result<KVec<u8>> {
    use crate::der::RefKeyValue as RV;

    if !syskey_readonly_allowed(skt, skg) || salt.len() > crate::key::ATTEST_SALT_MAX {
        return Err(EINVAL);
    }
    let mut items: KVec<(&[u8], RV<'_>)> = KVec::new();
    items.push((b"o", RV::Utf8(b"oskc2")), GFP_KERNEL)?;
    items.push((b"skt", RV::Integer(skt)), GFP_KERNEL)?;
    items.push((b"skg", RV::Integer(skg)), GFP_KERNEL)?;
    if !salt.is_empty() {
        items.push((b"salt", RV::Octets(salt)), GFP_KERNEL)?;
    }
    crate::der::encode_refkey_set(&items)
}

/// Builds the canonical key-sorted DER `SET OF SEQUENCE` for read-only SKS
/// system-key attestation (`o = "oska"`) of a validated ref-key record.
///
/// Mutating SKS operations (`osko`, key creation, keybag updates) have no
/// representation here; only committed UIK (`skt = 2, skg = 2`) and DAK
/// (`skt = 9, skg = 2`) are admitted.
pub(crate) fn build_refkey_attest_der(
    skt: u32,
    skg: u32,
    refkey_blob: &[u8],
    salt: &[u8],
    data: &[u8],
) -> Result<KVec<u8>> {
    use crate::der::RefKeyValue as RV;

    if !matches!(skt, ATTEST_KEY_UIK | ATTEST_KEY_DAK) || skg != ATTEST_GEN_COMMITTED {
        return Err(EINVAL);
    }
    if refkey_blob.is_empty()
        || salt.len() > crate::key::ATTEST_SALT_MAX
        || data.len() > crate::key::ATTEST_DATA_MAX
    {
        return Err(EINVAL);
    }

    let mut items: KVec<(&[u8], RV<'_>)> = KVec::new();
    items.push((b"o", RV::Utf8(b"oska")), GFP_KERNEL)?;
    items.push((b"skt", RV::Integer(skt)), GFP_KERNEL)?;
    items.push((b"skg", RV::Integer(skg)), GFP_KERNEL)?;
    items.push((b"rk", RV::Der(refkey_blob)), GFP_KERNEL)?;
    if !salt.is_empty() {
        items.push((b"salt", RV::Octets(salt)), GFP_KERNEL)?;
    }
    if !data.is_empty() {
        items.push((b"d", RV::Octets(data)), GFP_KERNEL)?;
    }
    crate::der::encode_refkey_set(&items)
}

fn refkey_target(key_store: profile::KeyStore, keybag: i32) -> Result<(i32, u32)> {
    match key_store {
        // Explicit user designations retain their own bag on the 13.5 protocol.
        profile::KeyStore::Sepos13 { .. } if keybag <= -crate::sks::SKS_DESIGNATE_USER_MIN => {
            Ok((keybag, 3))
        }
        profile::KeyStore::Sepos13 { .. } => {
            // Identity calls use the designated session. A loaded source
            // handle and class F with -1 did not persist correctly on J313.
            let user = crate::sks::DesignateUser::new(crate::SBIO_PROBE_USER_ID)
                .ok_or(EINVAL)?;
            Ok((user.special_handle().value(), 3))
        }
        profile::KeyStore::Variant5 => Ok((keybag, REFKEY_ENVELOPE_VERSION)),
    }
}

/// Validates a `DEVICE_STATE_TRANSITION` response body and clears any stale
/// refusal via `clear_refusal` so a subsequent loader run probes again. `Ready`
/// stays tied to a successful trusted-key unseal.
fn record_identity_unlock_with(body: &[u8], clear_refusal: impl FnOnce()) -> bool {
    if body.len() == 20 && body[..4] == [0; 4] {
        clear_refusal();
        true
    } else {
        false
    }
}

fn record_identity_unlock(body: &[u8]) -> bool {
    record_identity_unlock_with(body, crate::diag::clear_trusted_refusal)
}

impl SepData {
    /// Keep only decoded bytes across switch-root, never an open initrd file.
    fn with_identity_keybag<T>(
        &self,
        f: impl FnOnce(&keybag::StoredKeyBag) -> Result<T>,
    ) -> Result<T> {
        let mut cache = self.identity_keybag.lock();
        if self.keystore_only.load(Relaxed) {
            if cache.is_none() {
                let keybag::State::Present(stored) = keybag::read(keybag::Slot::Identity)? else {
                    return Err(ENODEV);
                };
                *cache = Some(stored);
            }
            return f(cache.as_ref().ok_or(ENODEV)?);
        }
        drop(cache);
        let keybag::State::Present(stored) = keybag::read(keybag::Slot::Identity)? else {
            return Err(ENODEV);
        };
        f(&stored)
    }

    fn sks_req_refkey(&self, keybag: i32, der_set: &[u8]) -> Result<SksRequest> {
        let (keybag, envelope) = refkey_target(self.profile.key_store, keybag)?;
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
            dev_warn_ratelimited!(self.dev, "sks: ref-key identity designation failed\n");
            return false;
        }
        self.sks_unlock_designated_identity(secret)
    }

    fn sks_unlock_designated_identity(&self, secret: &[u8]) -> bool {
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
            dev_warn_ratelimited!(self.dev, "sks: ref-key identity unlock got no reply\n");
            return false;
        };
        dev_dbg!(
            self.dev,
            "sks: ref-key identity unlock mailbox status {}\n",
            out.reply.status
        );
        if out.reply.status != 0 {
            dev_warn_ratelimited!(
                self.dev,
                "sks: ref-key identity unlock refused (status {})\n",
                out.reply.status
            );
            // An answer, not a lost reply: the enclave decided on this bag.
            // diag/trusted lets readers stop on it instead of asking again.
            crate::diag::trusted(crate::diag::Trusted::Refused(out.reply.status));
            return false;
        }
        let Some(body) = self.sks_report_response(c"DEVICE_STATE_TRANSITION", &out) else {
            return false;
        };
        record_identity_unlock(body)
    }

    fn sks_create_refkey(
        &self,
        handle: crate::sks::KeyBagHandle,
        secret: &[u8],
        acl: Option<&[u8]>,
    ) -> Option<KVec<u8>> {
        let (protection_class, key_type) = match self.profile.key_store {
            // J313 accepted this non-class-F class and 13.5 EC key type for
            // creation, same-boot unseal, and post-reboot unseal. The exact
            // Apple policy name for class 9 is not established here.
            profile::KeyStore::Sepos13 { .. } => (9, 4),
            profile::KeyStore::Variant5 => (9, 5),
        };

        // A ref-key created this boot belongs to the current boot policy.
        crate::xart_guard::close_policy_window();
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

        self.sks_create_refkey_at(handle.value(), protection_class, key_type, acl)
    }

    /// The ref-key create itself, with `handle` as the outer key-bag handle:
    /// a loaded bag, or a designated user's special handle `-uid` (the bag a
    /// macOS Secure Enclave key lives under). The bag must already be
    /// unlocked.
    fn sks_create_refkey_at(
        &self,
        handle: i32,
        protection_class: u32,
        key_type: u32,
        acl: Option<&[u8]>,
    ) -> Option<KVec<u8>> {
        use crate::der::RefKeyValue as RV;
        let create_der = {
            let mut items: KVec<(&[u8], RV<'_>)> = KVec::new();
            if items.push((b"o", RV::Utf8(b"oc")), GFP_KERNEL).is_err()
                || items
                    .push((b"bc", RV::Integer(protection_class)), GFP_KERNEL)
                    .is_err()
                || items
                    .push((b"kt", RV::Integer(key_type)), GFP_KERNEL)
                    .is_err()
            {
                return None;
            }
            // `ed` carries the key's access-control list; the enclave keeps it
            // in the record and enforces it on every later operation.
            if let Some(acl) = acl {
                items.push((b"ed", RV::Der(acl)), GFP_KERNEL).ok()?;
            }
            crate::der::encode_refkey_set(&items).ok()?
        };
        let cout = match self.sks_send(self.sks_req_refkey(handle, &create_der)) {
            Some(out) => out,
            None => {
                dev_warn_ratelimited!(self.dev, "sks: ref-key create got no usable reply\n");
                return None;
            }
        };
        dev_dbg!(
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
            dev_warn_ratelimited!(self.dev, "sks: ref-key create reply was malformed\n");
            return None;
        };
        if version != 0 {
            dev_warn_ratelimited!(self.dev, "sks: ref-key create reply version {}\n", version);
            return None;
        }
        let mut refkey_blob: KVec<u8> = KVec::new();
        refkey_blob.extend_from_slice(cblob, GFP_KERNEL).ok()?;
        Some(refkey_blob)
    }

    fn refkey_pub(blob: &[u8]) -> Option<&[u8]> {
        let rk_tlv = crate::der::refkey_find(blob, b"rk")?;
        let pub_raw =
            crate::der::refkey_find(rk_tlv, b"pub").and_then(crate::der::octet_string_body)?;
        (pub_raw.len() == refkey_seal::POINT_LEN).then_some(pub_raw)
    }

    fn machine_refkey_path() -> &'static CStr {
        const MACHINE_REFKEY_PATH: &CStr = c"/var/lib/aurora-sep-refkey.bin";
        const MACHINE_REFKEY_V2_PATH: &CStr = c"/var/lib/aurora-sep-refkey-v2.bin";
        if crate::module_parameters::refkey_v2.value() != 0 {
            MACHINE_REFKEY_V2_PATH
        } else {
            MACHINE_REFKEY_PATH
        }
    }

    /// Loads an existing persisted machine ref-key read-only without ever
    /// provisioning new material. Returns `Err(ENOENT)` only when no file
    /// exists at the active path.
    pub(crate) fn load_cached_machine_refkey(&self) -> Result<()> {
        if self.machine_refkey.lock().is_some() {
            return Ok(());
        }
        let f = shim::StoreFile::open_readonly(Self::machine_refkey_path())?;
        let sz = f.size().unwrap_or(0);
        if (1..=8192).contains(&sz) {
            let mut blob: KVec<u8> = KVec::new();
            if blob.resize(sz as usize, 0u8, GFP_KERNEL).is_ok()
                && f.read_exact(0, &mut blob).is_ok()
                && self.cache_machine_refkey(blob)
            {
                return Ok(());
            }
        }
        Err(EIO)
    }

    pub(crate) fn sks_machine_refkey(&self, handle: crate::sks::KeyBagHandle, secret: &[u8]) {
        let path = Self::machine_refkey_path();
        match self.load_cached_machine_refkey() {
            Ok(()) => return,
            Err(ENOENT) => {}
            Err(error) => {
                dev_err_ratelimited!(
                    self.dev,
                    "sks: cannot read existing machine ref-key: {:?}; refusing replacement\n",
                    error
                );
                return;
            }
        }

        if self.keystore_only.load(Relaxed) {
            // A missing initrd copy is never permission to replace an identity.
            return;
        }
        let Some(blob) = self.sks_create_refkey(handle, secret, None) else {
            dev_warn_ratelimited!(
                self.dev,
                "sks: could not create the machine ref-key; trusted-key sealing is unavailable this boot.\n"
            );
            return;
        };
        let Ok(f) = shim::StoreFile::open(path) else {
            dev_err_ratelimited!(self.dev, "sks: could not persist machine ref-key\n");
            return;
        };
        if f.write_all(0, &blob).is_err() || f.sync().is_err() {
            dev_err_ratelimited!(self.dev, "sks: machine ref-key persistence failed\n");
            return;
        }
        let _ = self.cache_machine_refkey(blob);
    }

    fn cache_machine_refkey(&self, blob: KVec<u8>) -> bool {
        let Some(pubv) = Self::refkey_pub(&blob) else {
            return false;
        };
        let mut pub_raw: KVec<u8> = KVec::new();
        if pub_raw.extend_from_slice(pubv, GFP_KERNEL).is_err() {
            return false;
        }
        *self.machine_refkey.lock() = Some(MachineRefKey { blob, pub_raw });
        true
    }

    fn ensure_machine_refkey(&self) -> Result<()> {
        if self.machine_refkey.lock().is_some() {
            return Ok(());
        }
        if !self.sks_ready() {
            return Err(ENODEV);
        }
        // The identity bag is loaded, used and unloaded under
        // `key_bag_lock`, as `with_identity_bag` does: /dev/sep-key calls run
        // concurrently, and an unload here must not end the handle one of
        // them is using.
        let _bag = self.key_bag_lock.lock();
        self.with_identity_keybag(|stored| {
            let (handle, _uuid) = self.sks_recover(stored).ok_or(EIO)?;
            self.sks_machine_refkey(handle, stored.secret());
            let _ = self.sks_send(self.sks_req_unload_keybag(handle));
            Ok(())
        })?;
        if self.machine_refkey.lock().is_some() {
            Ok(())
        } else {
            Err(EIO)
        }
    }

    pub(crate) fn refkey_seal_trusted(&self, key: &[u8]) -> Result<KVec<u8>> {
        self.check_trusted_ready()?;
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
            dev_err_ratelimited!(self.dev, "trusted-keys: refusing a new blob whose private-key round trip failed\n");
            return Err(EIO);
        }
        Ok(sealed)
    }

    pub(crate) fn refkey_unseal_trusted(&self, sealed: &[u8]) -> Result<KVec<u8>> {
        let refusals = self.keystore_write_refusals.load(Relaxed);
        let recovered = self.refkey_unseal_cached(sealed)?;
        if !crate::attach::unseal_allowed(refusals, self.keystore_write_refusals.load(Relaxed)) {
            drop(crate::Secret(recovered));
            return Err(EIO); // trusted.rs maps every unseal rejection to EBADMSG.
        }
        // A seal's round trip ends here too.
        crate::diag::trusted(crate::diag::Trusted::Ready);
        Ok(recovered)
    }

    fn refkey_unseal_cached(&self, sealed: &[u8]) -> Result<KVec<u8>> {
        self.check_trusted_ready()?;
        self.ensure_machine_refkey()?;
        let blob = {
            let guard = self.machine_refkey.lock();
            let mk = guard.as_ref().ok_or(ENODEV)?;
            let mut b: KVec<u8> = KVec::new();
            b.extend_from_slice(&mk.blob, GFP_KERNEL)?;
            b
        };
        // See `ensure_machine_refkey`.
        let _bag = self.key_bag_lock.lock();
        self.with_identity_keybag(|stored| {
            let (handle, _uuid) = self.sks_recover(stored).ok_or(EIO)?;
            // The first unlock under a changed boot policy rewrites one session
            // record; see crate::xart_guard.
            let unlock = || {
                if self.profile.key_store == profile::KeyStore::Variant5 {
                    if let Some(healthy) = self.sks_health_check(c"trusted-key unseal") {
                        let _ = self.sks_send(self.sks_req_change_lock_state(
                            handle,
                            LockState::Unlocked,
                            stored.secret(),
                            healthy,
                        ));
                    }
                    true
                } else {
                    self.sks_prepare_identity_refkey(handle, stored.secret())
                }
            };
            // Do not consume the real root's one policy window in the initrd.
            let unlocked = if self.keystore_only.load(Relaxed) {
                unlock()
            } else {
                crate::xart_guard::policy_window(unlock)
            };
            if !unlocked {
                let _ = self.sks_send(self.sks_req_unload_keybag(handle));
                return Err(EIO);
            }
            let recovered = self.sks_refkey_unseal(handle, &blob, sealed);
            let _ = self.sks_send(self.sks_req_unload_keybag(handle));
            recovered.ok_or(EIO)
        })
    }

    /// Op `osgn`: ECDSA-P256 over `challenge` as the pre-computed digest.
    /// `acm` is the credential context an access-controlled key's operation
    /// is checked against (`acmh`). `EKEYREJECTED` when the enclave refuses
    /// the operation (a record another SEP or key bag made, or an access-
    /// control list the context does not satisfy), `EIO` for no or a
    /// malformed reply. The enclave's status is logged and kept in
    /// `last_key_status` for the self-test.
    fn sks_refkey_sign(
        &self,
        handle: crate::sks::KeyBagHandle,
        refkey_blob: &[u8],
        challenge: &[u8],
        acm: Option<&[u8; crate::scrd::SCRD_ACM_HANDLE_LEN]>,
    ) -> Result<KVec<u8>> {
        use crate::der::RefKeyValue as RV;
        let mut items: KVec<(&[u8], RV<'_>)> = KVec::new();
        items.push((b"o", RV::Utf8(b"osgn")), GFP_KERNEL)?;
        items.push((b"d", RV::Octets(challenge)), GFP_KERNEL)?;
        items.push((b"rk", RV::Der(refkey_blob)), GFP_KERNEL)?;
        if let Some(acm) = acm {
            items.push((b"acmh", RV::Octets(acm)), GFP_KERNEL)?;
        }
        let der = crate::der::encode_refkey_set(&items)?;
        let Some(out) = self.sks_send(self.sks_req_refkey(handle.value(), &der)) else {
            self.last_key_status.store(i32::MIN as u32, Relaxed);
            return Err(EIO);
        };
        self.last_key_status.store(i32::from(out.reply.status) as u32, Relaxed);
        if out.reply.status != 0 {
            dev_info_refusal!(
                self.dev,
                "sks: ref-key sign refused by the enclave (status {}{})\n",
                out.reply.status,
                (if acm.is_some() { ", with a credential context" } else { "" })
            );
            return Err(EKEYREJECTED);
        }
        let body = self
            .sks_report_response(crate::sks::SKS_PERFORM_OP_NAME, &out)
            .ok_or(EIO)?;
        let mut f = proto::FieldCursor::new(body);
        let (Some(0), Some(sig)) = (f.i32(), f.blob()) else {
            return Err(EIO);
        };
        // Enclave wraps the sig in OCTET STRING { SEQUENCE { r, s } }; strip to inner DER.
        let der_sig = crate::der::octet_string_body(sig).unwrap_or(sig);
        let mut owned: KVec<u8> = KVec::new();
        owned.extend_from_slice(der_sig, GFP_KERNEL)?;
        Ok(owned)
    }

    /// Attestation of key possession by signing proof; op `oa` (attestation-chained)
    /// needs the SEP device attestation key, absent on a Linux-attached SEP.
    pub(crate) fn refkey_attest_sign(&self, challenge: &[u8]) -> Result<(KVec<u8>, KVec<u8>)> {
        self.ensure_machine_refkey()?;
        let (blob, pubk) = {
            let guard = self.machine_refkey.lock();
            let mk = guard.as_ref().ok_or(ENODEV)?;
            let mut b: KVec<u8> = KVec::new();
            b.extend_from_slice(&mk.blob, GFP_KERNEL)?;
            let mut p: KVec<u8> = KVec::new();
            p.extend_from_slice(&mk.pub_raw, GFP_KERNEL)?;
            (b, p)
        };
        // See `ensure_machine_refkey`.
        let _bag = self.key_bag_lock.lock();
        let keybag::State::Present(stored) = keybag::read(keybag::Slot::Identity)? else {
            return Err(ENODEV);
        };
        let (handle, _uuid) = self.sks_recover(&stored).ok_or(EIO)?;
        crate::xart_guard::policy_window(|| {
            if let Some(healthy) = self.sks_health_check(c"ref-key attest") {
                let _ = self.sks_send(self.sks_req_change_lock_state(
                    handle,
                    LockState::Unlocked,
                    stored.secret(),
                    healthy,
                ));
            }
        });
        let sig = self.sks_refkey_sign(handle, &blob, challenge, None);
        let _ = self.sks_send(self.sks_req_unload_keybag(handle));
        Ok((sig?, pubk))
    }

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
        let msg =
            crate::sks::encode_sks_perform_operation(self.sks_next_seq(), len).ok_or(EINVAL)?;
        Ok(SksRequest {
            name: crate::sks::SKS_PERFORM_OP_NAME,
            msg,
            img,
        })
    }

    pub(crate) fn refkey_export_attestation(&self) -> Result<(KVec<u8>, KVec<u8>)> {
        use crate::der::RefKeyValue as RV;
        self.wait_for_trusted_ready()?;
        let (blob, public_key) = {
            let guard = self.machine_refkey.lock();
            let mk = guard.as_ref().ok_or(ENOKEY)?;
            if mk.pub_raw.first() != Some(&4) {
                return Err(EIO);
            }
            let mut blob = KVec::new();
            blob.extend_from_slice(&mk.blob, GFP_KERNEL)?;
            let mut public_key = KVec::new();
            public_key.extend_from_slice(&mk.pub_raw, GFP_KERNEL)?;
            (blob, public_key)
        };
        let der = self.with_identity_bag(|handle, _secret| {
            let mut items: KVec<(&[u8], RV<'_>)> = KVec::new();
            items.push((b"o", RV::Utf8(b"oska")), GFP_KERNEL)?;
            items.push((b"rk", RV::Der(&blob)), GFP_KERNEL)?;
            items.push((b"skt", RV::Integer(2)), GFP_KERNEL)?;
            items.push((b"skg", RV::Integer(2)), GFP_KERNEL)?;
            let request = crate::der::encode_refkey_set(&items)?;
            let out = self
                .sks_send(self.sks_req_refkey(handle.value(), &request))
                .ok_or(EIO)?;
            if out.reply.status != 0 {
                dev_info_refusal!(
                    self.dev,
                    "sks: ref-key attestation refused by the enclave (status {})\n",
                    out.reply.status
                );
                return Err(EIO);
            }
            let body = self
                .sks_report_response(crate::sks::SKS_PERFORM_OP_NAME, &out)
                .ok_or(EIO)?;
            let mut fields = proto::FieldCursor::new(body);
            let op_status = fields.i32().ok_or(EIO)?;
            if op_status != 0 {
                dev_info_refusal!(
                    self.dev,
                    "sks: ref-key attestation operation failed (status {})\n",
                    op_status
                );
                return Err(EIO);
            }
            let der = fields.blob().ok_or(EIO)?;
            if der.len() > crate::bio::EXPORT_ATTESTATION_MAX {
                return Err(EOVERFLOW);
            }
            if !complete_attestation_der(der) {
                return Err(EIO);
            }
            let mut exported = KVec::new();
            exported.extend_from_slice(der, GFP_KERNEL)?;
            Ok(exported)
        })?;
        Ok((der, public_key))
    }

    pub(crate) fn refkey_system_public_key(
        &self,
        system_key_type: u32,
        generation: u32,
    ) -> Result<KVec<u8>> {
        use crate::der::RefKeyValue as RV;
        if !system_key_selector_ok(system_key_type, generation) {
            return Err(EINVAL);
        }
        self.wait_for_trusted_ready()?;
        let mut items: KVec<(&[u8], RV<'_>)> = KVec::new();
        items.push((b"o", RV::Utf8(b"oskgp")), GFP_KERNEL)?;
        items.push((b"skt", RV::Integer(system_key_type)), GFP_KERNEL)?;
        items.push((b"skg", RV::Integer(generation)), GFP_KERNEL)?;
        let request = crate::der::encode_refkey_set(&items)?;
        let out = self
            .sks_send(self.sks_req_system_public_key(&request))
            .ok_or(EIO)?;
        if out.reply.status != 0 {
            dev_info_refusal!(
                self.dev,
                "sks: system public key refused by the enclave (status {})\n",
                out.reply.status
            );
            return Err(EIO);
        }
        let body = self
            .sks_report_response(crate::sks::SKS_PERFORM_OP_NAME, &out)
            .ok_or(EIO)?;
        let mut fields = proto::FieldCursor::new(body);
        let op_status = fields.i32().ok_or(EIO)?;
        if op_status != 0 {
            dev_info_refusal!(
                self.dev,
                "sks: system public key operation failed (status {})\n",
                op_status
            );
            return Err(EIO);
        }
        let data = fields.blob().ok_or(EIO)?;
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

    /// Runs `op` with the identity key bag loaded and unlocked, as a trusted
    /// key unseal does, and unloads the bag afterwards whatever `op` returns.
    /// Called only from `/dev/sep-key` ioctls (outside `key_construction_mutex`),
    /// so waiting for bring-up completion is safe here.
    fn with_identity_bag<T>(
        &self,
        op: impl FnOnce(crate::sks::KeyBagHandle, &[u8]) -> Result<T>,
    ) -> Result<T> {
        self.wait_for_trusted_ready()?;
        let _bag = self.key_bag_lock.lock();
        let keybag::State::Present(stored) = keybag::read(keybag::Slot::Identity)? else {
            return Err(ENODEV);
        };
        let (handle, _uuid) = self.sks_recover(&stored).ok_or(EIO)?;
        let unlocked = crate::xart_guard::policy_window(|| {
            if self.profile.key_store == profile::KeyStore::Variant5 {
                if let Some(healthy) = self.sks_health_check(c"sep-key unlock") {
                    let _ = self.sks_send(self.sks_req_change_lock_state(
                        handle,
                        LockState::Unlocked,
                        stored.secret(),
                        healthy,
                    ));
                }
                true
            } else {
                self.sks_prepare_identity_refkey(handle, stored.secret())
            }
        });
        let result = if unlocked {
            op(handle, stored.secret())
        } else {
            Err(EIO)
        };
        let _ = self.sks_send(self.sks_req_unload_keybag(handle));
        result
    }

    /// `/dev/sep-key` create: a new enclave P-256 ref-key under the identity
    /// key bag. Returns its record and public point; the private half stays
    /// in the enclave. With `acl` the record carries that access-control
    /// list (see `bio_acl`).
    pub(crate) fn user_key_create(
        &self,
        acl: Option<&[u8]>,
    ) -> Result<(KVec<u8>, [u8; refkey_seal::POINT_LEN])> {
        let blob = self.with_identity_bag(|handle, secret| {
            self.sks_create_refkey(handle, secret, acl).ok_or(EIO)
        })?;
        let mut point = [0u8; refkey_seal::POINT_LEN];
        point.copy_from_slice(Self::refkey_pub(&blob).ok_or(EIO)?);
        Ok((blob, point))
    }

    /// Test only (`key_selftest`): a ref-key under the designated user bag
    /// `user` (outer handle `-uid`), which the caller has unlocked. The key
    /// type follows the key store, as for identity-bag keys: the 13.5 store
    /// makes EC type 4 under a designated user bag as it does under the
    /// identity bag.
    pub(crate) fn user_key_create_in_bag(
        &self,
        user: crate::sks::DesignateUser,
        acl: Option<&[u8]>,
    ) -> Result<KVec<u8>> {
        if !self.profile.per_user_keybags() {
            return Err(EOPNOTSUPP);
        }
        self.userbag_key_admitted(user)?;
        let key_type = match self.profile.key_store {
            profile::KeyStore::Sepos13 { .. } => 4,
            profile::KeyStore::Variant5 => 5,
        };
        crate::xart_guard::close_policy_window();
        self.sks_create_refkey_at(user.special_handle().value(), 9, key_type, acl).ok_or(EIO)
    }

    /// Unseal (enclave `ock` + kernel decrypt, as `user_key_unseal`) with a
    /// ref-key under the designated user bag `user`.
    pub(crate) fn user_key_unseal_in_bag(
        &self,
        user: crate::sks::DesignateUser,
        blob: &[u8],
        sealed: &[u8],
        acm: Option<&[u8; crate::scrd::SCRD_ACM_HANDLE_LEN]>,
    ) -> Result<KVec<u8>> {
        Self::refkey_pub(blob).ok_or(EINVAL)?;
        self.userbag_key_admitted(user)?;
        let eph = refkey_seal::sealed_ephemeral(sealed)?;
        let handle = crate::sks::KeyBagHandle::from_load_reply(user.special_handle().value());
        let shared = crate::Secret(self.sks_refkey_key_exchange(handle, blob, eph, acm)?);
        refkey_seal::ecies_open_with_shared(&shared, sealed)
    }

    /// Sign with a ref-key under the designated user bag `user`.
    pub(crate) fn user_key_sign_in_bag(
        &self,
        user: crate::sks::DesignateUser,
        blob: &[u8],
        digest: &[u8; 32],
        acm: Option<&[u8; crate::scrd::SCRD_ACM_HANDLE_LEN]>,
    ) -> Result<KVec<u8>> {
        self.userbag_key_admitted(user)?;
        let handle = crate::sks::KeyBagHandle::from_load_reply(user.special_handle().value());
        self.sks_refkey_sign(handle, blob, digest, acm)
    }

    /// The public point recorded in a ref-key record; no enclave round trip.
    pub(crate) fn user_key_public(blob: &[u8]) -> Result<[u8; refkey_seal::POINT_LEN]> {
        let mut point = [0u8; refkey_seal::POINT_LEN];
        point.copy_from_slice(Self::refkey_pub(blob).ok_or(EINVAL)?);
        Ok(point)
    }

    /// `/dev/sep-key` sign: the enclave's ECDSA-P256 over `digest` with the
    /// key in `blob`, checked against the credential context `acm` when one
    /// is given. A record this SEP and key bag did not make, or an access-
    /// control list `acm` does not satisfy, is refused by the enclave
    /// (`EKEYREJECTED`).
    pub(crate) fn user_key_sign(
        &self,
        blob: &[u8],
        digest: &[u8; 32],
        acm: Option<&[u8; crate::scrd::SCRD_ACM_HANDLE_LEN]>,
    ) -> Result<KVec<u8>> {
        // A record without a public point is not a ref-key record at all.
        Self::refkey_pub(blob).ok_or(EINVAL)?;
        self.with_identity_bag(|handle, _secret| self.sks_refkey_sign(handle, blob, digest, acm))
    }

    /// Executes a strictly read-only SKS `PERFORM_OP` DER query (`oska`,
    /// `oskgp`, or `oskc2`) under the identity bag and returns its raw reply
    /// blob. Never creates keys, bumps generations, or mutates xART/keybags.
    fn sks_readonly_blob_op(
        &self,
        handle: crate::sks::KeyBagHandle,
        op_name: &str,
        skt: u32,
        skg: u32,
        der: &[u8],
    ) -> Result<KVec<u8>> {
        let Some(out) = self.sks_send(self.sks_req_refkey(handle.value(), der)) else {
            self.last_key_status.store(i32::MIN as u32, Relaxed);
            return Err(EIO);
        };
        self.last_key_status.store(i32::from(out.reply.status) as u32, Relaxed);
        if out.reply.status != 0 {
            dev_info_refusal!(
                self.dev,
                "sks: {} (skt {}, skg {}) refused by the enclave (status {})\n",
                op_name,
                skt,
                skg,
                out.reply.status
            );
            return Err(EKEYREJECTED);
        }
        let body = self
            .sks_report_response(crate::sks::SKS_PERFORM_OP_NAME, &out)
            .ok_or(EIO)?;
        let mut f = proto::FieldCursor::new(body);
        let Some(op_status) = f.i32() else {
            return Err(EIO);
        };
        if op_status != 0 {
            self.last_key_status.store(op_status as u32, Relaxed);
            dev_info_refusal!(
                self.dev,
                "sks: {} (skt {}, skg {}) operation failed (status {})\n",
                op_name,
                skt,
                skg,
                op_status
            );
            return Err(EKEYREJECTED);
        }
        let Some(reply_blob) = f.blob() else {
            return Err(EIO);
        };
        if reply_blob.is_empty() {
            return Err(EIO);
        }
        let mut owned: KVec<u8> = KVec::new();
        owned.extend_from_slice(reply_blob, GFP_KERNEL)?;
        Ok(owned)
    }

    fn sks_unlock_variant5(
        &self,
        handle: crate::sks::KeyBagHandle,
        secret: &[u8],
        why: &CStr,
    ) -> bool {
        let Some(healthy) = self.sks_health_check(why) else {
            dev_warn_ratelimited!(self.dev, "sks: {}: health check failed\n", why);
            return false;
        };
        let Some(out) = self.sks_send(self.sks_req_change_lock_state(
            handle,
            LockState::Unlocked,
            secret,
            healthy,
        )) else {
            dev_warn_ratelimited!(self.dev, "sks: {}: unlock got no reply\n", why);
            return false;
        };
        if !crate::attest::variant5_unlock_ok(out.reply.status) {
            dev_warn_ratelimited!(
                self.dev,
                "sks: {}: unlock refused (status {}, {} B)\n",
                why,
                out.reply.status,
                out.response.len()
            );
            return false;
        }
        true
    }

    /// Attestation borrows a previously provisioned machine key without
    /// provisioning missing material. Prepares and unlocks the existing
    /// identity keybag inside the boot policy window (matching
    /// `with_identity_bag`) and unloads the recovered handle on every exit.
    pub(crate) fn attest_cached_machine(&self, salt: &[u8]) -> Result<KVec<u8>> {
        crate::attest::validate_dak_salt(salt)?;
        self.load_cached_machine_refkey()?;
        let der = {
            let cache = self.machine_refkey.lock();
            crate::attest::dak_der(&cache.as_ref().ok_or(ENOENT)?.blob, salt)?
        };
        self.wait_for_trusted_ready()?;
        let _bag = self.key_bag_lock.lock();
        self.with_identity_keybag(|stored| {
            let Some((handle, _)) = self.sks_recover(stored) else {
                dev_warn_ratelimited!(
                    self.dev,
                    "sks: machine attest could not recover identity keybag\n"
                );
                return Err(EIO);
            };
            let unlock = || match self.profile.key_store {
                profile::KeyStore::Variant5 => {
                    self.sks_unlock_variant5(handle, stored.secret(), c"attest unlock")
                }
                profile::KeyStore::Sepos13 { .. } => {
                    self.sks_prepare_identity_refkey(handle, stored.secret())
                }
            };
            // As in refkey_unseal_cached, reserve the policy window for real root.
            let unlocked = if self.keystore_only.load(Relaxed) {
                unlock()
            } else {
                crate::xart_guard::policy_window(unlock)
            };
            let result = if unlocked {
                self.sks_readonly_blob_op(
                    handle, "machine attest", ATTEST_KEY_DAK, ATTEST_GEN_COMMITTED, &der,
                )
            } else {
                Err(EIO)
            };
            let _ = self.sks_send(self.sks_req_unload_keybag(handle));
            result
        })
    }

    /// `/dev/sep-key` attest: strictly read-only system-key (`oska`)
    /// attestation of a validated identity-bag ref-key record.
    pub(crate) fn user_key_attest(
        &self,
        blob: &[u8],
        skt: u32,
        skg: u32,
        salt: &[u8],
        data: &[u8],
    ) -> Result<KVec<u8>> {
        Self::refkey_pub(blob).ok_or(EINVAL)?;
        let der = build_refkey_attest_der(skt, skg, blob, salt, data)?;
        self.with_identity_bag(|handle, _secret| {
            self.sks_readonly_blob_op(handle, "ref-key attest", skt, skg, &der)
        })
    }

    /// `/dev/sep-key` syskey public key: strictly read-only `oskgp` query for
    /// an allowlisted committed/factory system key.
    pub(crate) fn user_syskey_pub(&self, skt: u32, skg: u32) -> Result<KVec<u8>> {
        let der = build_syskey_pub_der(skt, skg)?;
        self.with_identity_bag(|handle, _secret| {
            self.sks_readonly_blob_op(handle, "syskey pub", skt, skg, &der)
        })
    }

    /// `/dev/sep-key` syskey certification: strictly read-only `oskc2` query
    /// for an allowlisted committed/factory system key.
    pub(crate) fn user_syskey_cert(&self, skt: u32, skg: u32, salt: &[u8]) -> Result<KVec<u8>> {
        let der = build_syskey_cert_der(skt, skg, salt)?;
        self.with_identity_bag(|handle, _secret| {
            self.sks_readonly_blob_op(handle, "syskey cert", skt, skg, &der)
        })
    }

    /// Volume-key sealing: a ref-key without an access-control list under
    /// the designated user bag `user` (outer handle `-uid`), protection
    /// class 9, so the enclave uses it only while that bag is unlocked. The
    /// caller has unlocked the bag with the user's password. Variant-5 key
    /// store only.
    pub(crate) fn fde_key_create(&self, user: crate::sks::DesignateUser) -> Result<KVec<u8>> {
        if !self.profile.per_user_keybags() {
            return Err(EOPNOTSUPP);
        }
        crate::xart_guard::close_policy_window();
        let blob = self
            .sks_create_refkey_at(user.special_handle().value(), 9, 5, None)
            .ok_or(EACCES)?;
        Self::refkey_pub(&blob).ok_or(EIO)?;
        Ok(blob)
    }

    /// The OS install this kernel runs as (the explicit `os_uuid_hi/lo`
    /// identity, else `/chosen/apfs-preboot-uuid`), which FDE secrets are
    /// bound to, as FileVault binds a volume key to its volume.
    fn fde_os_identity(&self) -> Result<[u8; 16]> {
        self.xarm.lock().os_uuid.ok_or(ENOKEY)
    }

    /// ECIES-encrypts `secret`, framed with this OS install's identity, to the
    /// sealing key in `record` and has the enclave open the result once before
    /// returning it, so a sealed blob this bag cannot open is never handed
    /// out. `ENOKEY` when this kernel has no OS identity.
    pub(crate) fn fde_seal(
        &self,
        user: crate::sks::DesignateUser,
        record: &[u8],
        secret: &[u8],
    ) -> Result<KVec<u8>> {
        let os = self.fde_os_identity()?;
        let framed = crate::Secret(crate::userbag::fde_bind(&os, secret)?);
        let sealed = refkey_seal::ecies_seal(Self::refkey_pub(record).ok_or(EINVAL)?, &framed)?;
        let recovered = crate::Secret(self.fde_unseal(user, record, &sealed)?);
        if &*recovered != secret {
            dev_err_ratelimited!(self.dev, "fde: refusing a sealed volume secret whose round trip failed\n");
            return Err(EIO);
        }
        Ok(sealed)
    }

    /// Has the enclave open `sealed` with the sealing key in `record`. It
    /// does so only on the Mac whose enclave made the key and only while
    /// `user`'s bag is unlocked; any refusal is `EKEYREJECTED`. The secret is
    /// returned only to the OS install it was sealed under: `EXDEV` for
    /// another install, `ENOKEY` when this kernel has no OS identity.
    pub(crate) fn fde_unseal(
        &self,
        user: crate::sks::DesignateUser,
        record: &[u8],
        sealed: &[u8],
    ) -> Result<KVec<u8>> {
        if !self.profile.per_user_keybags() {
            return Err(EOPNOTSUPP);
        }
        Self::refkey_pub(record).ok_or(EINVAL)?;
        let os = self.fde_os_identity()?;
        let handle = crate::sks::KeyBagHandle::from_load_reply(user.special_handle().value());
        let framed =
            crate::Secret(self.sks_refkey_unseal(handle, record, sealed).ok_or(EKEYREJECTED)?);
        let secret = crate::userbag::fde_unbind(&os, &framed)?;
        let mut out = KVec::with_capacity(secret.len(), GFP_KERNEL)?;
        out.extend_from_slice(secret, GFP_KERNEL)?;
        Ok(out)
    }

    /// `/dev/sep-key` unseal of `sealed` (from `refkey_seal::ecies_seal` to
    /// this key's public point), checked against the credential context `acm`
    /// when one is given, as `user_key_sign` is. The enclave refuses its own
    /// decrypt (`oecd`) for every key with an access-control list, so, as on
    /// macOS, it does only the key exchange (`ock`, which a biometric list
    /// constrains like the signature) and the AES-GCM decrypt runs here.
    /// `EKEYREJECTED` when the enclave refuses (a record from elsewhere, or a
    /// list `acm` does not satisfy), `EBADMSG` for a blob sealed to another
    /// key or modified.
    pub(crate) fn user_key_unseal(
        &self,
        blob: &[u8],
        sealed: &[u8],
        acm: Option<&[u8; crate::scrd::SCRD_ACM_HANDLE_LEN]>,
    ) -> Result<KVec<u8>> {
        Self::refkey_pub(blob).ok_or(EINVAL)?;
        let eph = refkey_seal::sealed_ephemeral(sealed)?;
        let shared = crate::Secret(self.with_identity_bag(|handle, _secret| self.sks_refkey_key_exchange(handle, blob, eph, acm))?);
        refkey_seal::ecies_open_with_shared(&shared, sealed)
    }

    /// Self-test only: one ref-key operation `op` with data `d` (under the
    /// key `field`) on the key in `blob`, with an optional credential
    /// context. Returns the enclave's status and, when it is 0, the record the
    /// reply carries.
    pub(crate) fn user_key_raw_op(
        &self,
        blob: &[u8],
        op: &[u8],
        field: &[u8],
        d: &[u8],
        acm: Option<&[u8; crate::scrd::SCRD_ACM_HANDLE_LEN]>,
    ) -> Result<(i32, KVec<u8>)> {
        use crate::der::RefKeyValue as RV;
        Self::refkey_pub(blob).ok_or(EINVAL)?;
        self.with_identity_bag(|handle, _secret| {
            let mut items: KVec<(&[u8], RV<'_>)> = KVec::new();
            if let Some(acm) = acm {
                items.push((b"acmh", RV::Octets(acm)), GFP_KERNEL)?;
            }
            items.push((field, RV::Octets(d)), GFP_KERNEL)?;
            items.push((b"o", RV::Utf8(op)), GFP_KERNEL)?;
            items.push((b"rk", RV::Der(blob)), GFP_KERNEL)?;
            let der = crate::der::encode_refkey_set(&items)?;
            let out = self.sks_send(self.sks_req_refkey(handle.value(), &der)).ok_or(EIO)?;
            let status = i32::from(out.reply.status);
            let mut owned: KVec<u8> = KVec::new();
            if status == 0 {
                if let Some(body) = self.sks_report_response(crate::sks::SKS_PERFORM_OP_NAME, &out) {
                    let mut f = proto::FieldCursor::new(body);
                    if let (Some(0), Some(rec)) = (f.i32(), f.blob()) {
                        owned.extend_from_slice(rec, GFP_KERNEL)?;
                    }
                }
            }
            Ok((status, owned))
        })
    }

    /// Op `ock` (`pub` = the peer point) with an optional credential context
    /// (`acmh`): the ECDH shared X of the peer and the key. The enclave's
    /// status is kept in `last_key_status` like a signature's.
    fn sks_refkey_key_exchange(
        &self,
        handle: crate::sks::KeyBagHandle,
        refkey_blob: &[u8],
        peer: &[u8],
        acm: Option<&[u8; crate::scrd::SCRD_ACM_HANDLE_LEN]>,
    ) -> Result<KVec<u8>> {
        use crate::der::RefKeyValue as RV;
        let mut items: KVec<(&[u8], RV<'_>)> = KVec::new();
        items.push((b"o", RV::Utf8(b"ock")), GFP_KERNEL)?;
        items.push((b"pub", RV::Octets(peer)), GFP_KERNEL)?;
        items.push((b"rk", RV::Der(refkey_blob)), GFP_KERNEL)?;
        if let Some(acm) = acm {
            items.push((b"acmh", RV::Octets(acm)), GFP_KERNEL)?;
        }
        let der = crate::der::encode_refkey_set(&items)?;
        let Some(out) = self.sks_send(self.sks_req_refkey(handle.value(), &der)) else {
            self.last_key_status.store(i32::MIN as u32, Relaxed);
            return Err(EIO);
        };
        self.last_key_status.store(i32::from(out.reply.status) as u32, Relaxed);
        if out.reply.status != 0 {
            dev_info_refusal!(
                self.dev,
                "sks: ref-key key exchange refused by the enclave (status {}{})\n",
                out.reply.status,
                (if acm.is_some() { ", with a credential context" } else { "" })
            );
            return Err(EKEYREJECTED);
        }
        let body = self
            .sks_report_response(crate::sks::SKS_PERFORM_OP_NAME, &out)
            .ok_or(EIO)?;
        let mut f = proto::FieldCursor::new(body);
        let (Some(0), Some(rec)) = (f.i32(), f.blob()) else {
            return Err(EIO);
        };
        // The record is the shared X as a DER OCTET STRING.
        let x = crate::der::octet_string_body(rec).filter(|x| x.len() == 32).ok_or(EIO)?;
        let mut owned: KVec<u8> = KVec::new();
        owned.extend_from_slice(x, GFP_KERNEL)?;
        Ok(owned)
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
            dev_info_refusal!(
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
#[::kernel::macros::kunit_tests(apple_sep_refkey_target)]
mod target_tests {
    use super::*;

    #[test]
    fn user_designations_keep_their_bag_on_each_protocol() -> Result<()> {
        let old = profile::KeyStore::Sepos13 { cpx_encryption_mode: 2 };
        let identity = crate::sks::DesignateUser::new(crate::SBIO_PROBE_USER_ID)
            .ok_or(EINVAL)?.special_handle().value();
        for handle in [0, 7, -1, -(crate::sks::SKS_DESIGNATE_USER_MIN - 1)] {
            assert_eq!(refkey_target(old, handle)?, (identity, 3));
        }
        for handle in [-crate::sks::SKS_DESIGNATE_USER_MIN, -0x0100_03e8] {
            assert_eq!(refkey_target(old, handle)?, (handle, 3));
        }
        for handle in [0, 7, -1, -0x0100_03e8] {
            assert_eq!(refkey_target(profile::KeyStore::Variant5, handle)?,
                (handle, REFKEY_ENVELOPE_VERSION));
        }
        Ok(())
    }
}

#[cfg(CONFIG_APPLE_SEP_KUNIT_TEST)]
#[::kernel::macros::kunit_tests(apple_sep_refkey_trusted)]
mod tests {
    use super::*;
    use kernel::sync::atomic::Atomic;

    #[test]
    fn validated_unlock_clears_refusal_without_setting_ready() {
        let state = Atomic::new(0i32);
        crate::diag::set_trusted_for_test(&state, crate::diag::Trusted::Refused(-8));
        assert_eq!(state.load(Relaxed) & 0xff, 2);
        assert_eq!((state.load(Relaxed) >> 8) as i8, -8);

        assert!(!record_identity_unlock_with(&[0; 19], || {
            crate::diag::clear_trusted_refusal_for_test(&state)
        }));
        assert_eq!(state.load(Relaxed) & 0xff, 2);
        assert_eq!((state.load(Relaxed) >> 8) as i8, -8);

        let mut bad_status = [0u8; 20];
        bad_status[0] = 1;
        assert!(!record_identity_unlock_with(&bad_status, || {
            crate::diag::clear_trusted_refusal_for_test(&state)
        }));
        assert_eq!(state.load(Relaxed) & 0xff, 2);

        assert!(record_identity_unlock_with(&[0; 20], || {
            crate::diag::clear_trusted_refusal_for_test(&state)
        }));
        assert_eq!(state.load(Relaxed), 0);

        crate::diag::set_trusted_for_test(&state, crate::diag::Trusted::Ready);
        assert_eq!(state.load(Relaxed), 1);
    }

    #[test]
    fn validated_unlock_preserves_ready() {
        let state = Atomic::new(0i32);
        crate::diag::set_trusted_for_test(&state, crate::diag::Trusted::Ready);
        assert!(record_identity_unlock_with(&[0; 20], || {
            crate::diag::clear_trusted_refusal_for_test(&state)
        }));
        assert_eq!(state.load(Relaxed), 1);
    }

    #[test]
    fn attest_der_enforces_readonly_allowlist_and_canonical_order() {
        let rk = [0x31u8, 0x02, 0x05, 0x00];
        let salt = [0xaa; 32];
        let data = [0x55; 16];

        // Allowed: committed UIK (2, 2) and committed DAK (9, 2).
        let uik_der = build_refkey_attest_der(ATTEST_KEY_UIK, ATTEST_GEN_COMMITTED, &rk, &salt, &[])
            .unwrap();
        assert_eq!(uik_der[0], 0x31);
        assert!(uik_der.windows(4).any(|w| w == b"oska"));
        assert!(!uik_der.windows(4).any(|w| w == b"osko"));
        assert!(uik_der.windows(4).any(|w| w == b"salt"));

        let dak_der = build_refkey_attest_der(ATTEST_KEY_DAK, ATTEST_GEN_COMMITTED, &rk, &salt, &data)
            .unwrap();
        // Canonical sort places "d" before "o", "rk", "salt", "skg", "skt".
        let pos_o = dak_der.windows(3).position(|w| w == b"\x0c\x01o").unwrap();
        let pos_d = dak_der.windows(3).position(|w| w == b"\x0c\x01d").unwrap();
        let pos_rk = dak_der.windows(4).position(|w| w == b"\x0c\x02rk").unwrap();
        let pos_salt = dak_der.windows(6).position(|w| w == b"\x0c\x04salt").unwrap();
        let pos_skg = dak_der.windows(5).position(|w| w == b"\x0c\x03skg").unwrap();
        let pos_skt = dak_der.windows(5).position(|w| w == b"\x0c\x03skt").unwrap();
        assert!(pos_d < pos_o && pos_o < pos_rk && pos_rk < pos_salt && pos_salt < pos_skg && pos_skg < pos_skt);

        // Disallowed system key types (SIK=1, OIK=6, SDAK=10, 0, arbitrary).
        for bad_skt in [0u32, 1, 3, 6, 10, 255] {
            assert_eq!(
                build_refkey_attest_der(bad_skt, ATTEST_GEN_COMMITTED, &rk, &[], &[]).err(),
                Some(EINVAL)
            );
        }
        // Disallowed generations (none=1, proposed=3, 0, arbitrary).
        for bad_skg in [0u32, 1, 3, 4, 255] {
            assert_eq!(
                build_refkey_attest_der(ATTEST_KEY_UIK, bad_skg, &rk, &[], &[]).err(),
                Some(EINVAL)
            );
        }
        // Empty refkey and oversized salt/data refused.
        assert_eq!(build_refkey_attest_der(ATTEST_KEY_UIK, ATTEST_GEN_COMMITTED, &[], &[], &[]).err(), Some(EINVAL));
        assert_eq!(
            build_refkey_attest_der(ATTEST_KEY_UIK, ATTEST_GEN_COMMITTED, &rk, &[0; crate::key::ATTEST_SALT_MAX + 1], &[]).err(),
            Some(EINVAL)
        );
        assert_eq!(
            build_refkey_attest_der(ATTEST_KEY_UIK, ATTEST_GEN_COMMITTED, &rk, &[], &[0; crate::key::ATTEST_DATA_MAX + 1]).err(),
            Some(EINVAL)
        );
    }

    #[test]
    fn syskey_pub_and_cert_der_enforce_readonly_allowlist_and_canonical_order() {
        let salt = [0x42u8; 32];

        for &(skt, skg) in &[
            (SYSKEY_SIK, SYSKEY_GEN_FACTORY),
            (ATTEST_KEY_UIK, ATTEST_GEN_COMMITTED),
            (SYSKEY_OIK, ATTEST_GEN_COMMITTED),
            (ATTEST_KEY_DAK, ATTEST_GEN_COMMITTED),
            (SYSKEY_SDAK, ATTEST_GEN_COMMITTED),
        ] {
            let pub_der = build_syskey_pub_der(skt, skg).unwrap();
            assert_eq!(pub_der[0], 0x31);
            assert_eq!(pub_der.len(), 34);
            let pos_o = pub_der.windows(3).position(|w| w == b"\x0c\x01o").unwrap();
            let pos_skg = pub_der.windows(5).position(|w| w == b"\x0c\x03skg").unwrap();
            let pos_skt = pub_der.windows(5).position(|w| w == b"\x0c\x03skt").unwrap();
            assert!(pos_o < pos_skg && pos_skg < pos_skt);
            assert!(pub_der.windows(5).any(|w| w == b"oskgp"));
            assert!(!pub_der.windows(4).any(|w| w == b"osko"));

            let cert_nosalt = build_syskey_cert_der(skt, skg, &[]).unwrap();
            assert_eq!(cert_nosalt[0], 0x31);
            assert_eq!(cert_nosalt.len(), 34);
            assert!(cert_nosalt.windows(5).any(|w| w == b"oskc2"));

            let cert_salt = build_syskey_cert_der(skt, skg, &salt).unwrap();
            assert_eq!(cert_salt[0], 0x31);
            assert_eq!(cert_salt.len(), 76);
            let c_o = cert_salt.windows(3).position(|w| w == b"\x0c\x01o").unwrap();
            let c_salt = cert_salt.windows(6).position(|w| w == b"\x0c\x04salt").unwrap();
            let c_skg = cert_salt.windows(5).position(|w| w == b"\x0c\x03skg").unwrap();
            let c_skt = cert_salt.windows(5).position(|w| w == b"\x0c\x03skt").unwrap();
            assert!(c_o < c_salt && c_salt < c_skg && c_skg < c_skt);
        }

        // Mismatched generations and proposed generation (3) are always refused.
        for &(bad_skt, bad_skg) in &[
            (0u32, 2u32),
            (SYSKEY_SIK, ATTEST_GEN_COMMITTED),
            (SYSKEY_SIK, 3),
            (ATTEST_KEY_UIK, SYSKEY_GEN_FACTORY),
            (ATTEST_KEY_UIK, 3),
            (SYSKEY_OIK, 3),
            (ATTEST_KEY_DAK, SYSKEY_GEN_FACTORY),
            (ATTEST_KEY_DAK, 3),
            (SYSKEY_SDAK, 3),
            (11, 2),
        ] {
            assert_eq!(build_syskey_pub_der(bad_skt, bad_skg).err(), Some(EINVAL));
            assert_eq!(build_syskey_cert_der(bad_skt, bad_skg, &[]).err(), Some(EINVAL));
        }

        // Oversized salt refused.
        assert_eq!(
            build_syskey_cert_der(
                ATTEST_KEY_UIK,
                ATTEST_GEN_COMMITTED,
                &[0u8; crate::key::ATTEST_SALT_MAX + 1],
            )
            .err(),
            Some(EINVAL)
        );
    }
}

#[cfg(CONFIG_APPLE_SEP_KUNIT_TEST)]
#[::kernel::macros::kunit_tests(apple_sep_refkey_der)]
mod der_tests {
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
        assert!(complete_attestation_der(&sequence(
            &[0x30, 0x81, 0x80],
            128
        )?));
        assert!(complete_attestation_der(&sequence(
            &[0x30, 0x82, 0x01, 0x00],
            256
        )?));
        assert!(complete_attestation_der(&sequence(
            &[0x30, 0x82, 0x0f, 0xfc],
            4092
        )?));
        Ok(())
    }

    #[test]
    fn attestation_der_rejects_bad_framing() -> Result<()> {
        assert!(!complete_attestation_der(&[]));
        assert!(!complete_attestation_der(&[0x30]));
        assert!(!complete_attestation_der(&sequence(&[0x31, 0x02], 2)?));
        assert!(!complete_attestation_der(&[0x30, 0x00]));
        assert!(!complete_attestation_der(&sequence(&[0x30, 0x03], 2)?));
        assert!(!complete_attestation_der(&sequence(&[0x30, 0x02], 3)?));
        assert!(!complete_attestation_der(&sequence(&[0x30, 0x80], 2)?));
        assert!(!complete_attestation_der(&sequence(
            &[0x30, 0x81, 0x7f],
            127
        )?));
        assert!(!complete_attestation_der(&sequence(
            &[0x30, 0x82, 0x00, 0x80],
            128
        )?));
        assert!(!complete_attestation_der(&sequence(
            &[0x30, 0x83, 0x00, 0x01, 0x00],
            256
        )?));
        assert!(!complete_attestation_der(&[0x30, 0x82, 0x01]));
        Ok(())
    }

    #[test]
    fn only_the_two_system_key_selectors_are_accepted() {
        assert!(system_key_selector_ok(1, 1));
        assert!(system_key_selector_ok(2, 2));
        assert!(!system_key_selector_ok(0, 0));
        assert!(!system_key_selector_ok(1, 2));
        assert!(!system_key_selector_ok(2, 1));
        assert!(!system_key_selector_ok(3, 3));
    }
}
