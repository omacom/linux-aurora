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
        use crate::der::RefKeyValue as RV;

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

        let acl = if *crate::module_parameters::refkey_attest_acl.value() != 0 {
            crate::der::encode_refkey_set(&[
                (b"oa".as_slice(), RV::Bool(true)),
                (b"odel".as_slice(), RV::Bool(true)),
            ])
            .ok()?
        } else {
            KVec::new()
        };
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
            // Attestation (`oa`) is an ACL permission and only settable at
            // create time. Without it the ref-key cannot produce the
            // attestation-chained proof that device identity needs.
            if !acl.is_empty()
                && items.push((b"acl", RV::Der(&acl)), GFP_KERNEL).is_err()
            {
                return None;
            }
            crate::der::encode_refkey_set(&items).ok()?
        };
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

    fn refkey_pub(blob: &[u8]) -> Option<&[u8]> {
        let rk_tlv = crate::der::refkey_find(blob, b"rk")?;
        let pub_raw =
            crate::der::refkey_find(rk_tlv, b"pub").and_then(crate::der::octet_string_body)?;
        (pub_raw.len() == refkey_seal::POINT_LEN).then_some(pub_raw)
    }

    pub(crate) fn sks_machine_refkey(&self, handle: crate::sks::KeyBagHandle, secret: &[u8]) {
        const MACHINE_REFKEY_PATH: &CStr = c"/var/lib/aurora-sep-refkey.bin";
        const MACHINE_REFKEY_V2_PATH: &CStr = c"/var/lib/aurora-sep-refkey-v2.bin";
        let path = if *crate::module_parameters::refkey_v2.value() != 0 {
            MACHINE_REFKEY_V2_PATH
        } else {
            MACHINE_REFKEY_PATH
        };

        if self.machine_refkey.lock().is_some() {
            return;
        }

        if let Ok(f) = shim::StoreFile::open_readonly(path) {
            let sz = f.size().unwrap_or(0);
            if (1..=8192).contains(&sz) {
                let mut blob: KVec<u8> = KVec::new();
                if blob.resize(sz as usize, 0u8, GFP_KERNEL).is_ok()
                    && f.read_exact(0, &mut blob).is_ok()
                    && self.cache_machine_refkey(blob)
                {
                    return;
                }
            }
            dev_err!(
                self.dev,
                "sks: existing machine ref-key is unreadable or invalid; refusing replacement\n"
            );
            return;
        }

        let Some(blob) = self.sks_create_refkey(handle, secret) else {
            dev_warn!(
                self.dev,
                "sks: could not create the machine ref-key; trusted-key sealing is unavailable this boot.\n"
            );
            return;
        };
        let Ok(f) = shim::StoreFile::open(path) else {
            dev_err!(self.dev, "sks: could not persist machine ref-key\n");
            return;
        };
        if f.write_all(0, &blob).is_err() || f.sync().is_err() {
            dev_err!(self.dev, "sks: machine ref-key persistence failed\n");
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

    // Export must work after reboot without taking ensure_machine_refkey's
    // create-on-missing path. Loading an existing wrapped reference is read-only.
    fn load_existing_machine_refkey(&self) -> Result<()> {
        if self.machine_refkey.lock().is_some() {
            return Ok(());
        }
        let path = if *crate::module_parameters::refkey_v2.value() != 0 {
            c"/var/lib/aurora-sep-refkey-v2.bin"
        } else {
            c"/var/lib/aurora-sep-refkey.bin"
        };
        let file = shim::StoreFile::open_readonly(path).map_err(|error| {
            if error == ENOENT { ENOKEY } else { error }
        })?;
        let size = file.size()?;
        if !(1..=8192).contains(&size) {
            return Err(EINVAL);
        }
        let mut blob = KVec::new();
        blob.resize(size as usize, 0u8, GFP_KERNEL)?;
        file.read_exact(0, &mut blob)?;
        let point = Self::refkey_pub(&blob).ok_or(EINVAL)?;
        if point.first() != Some(&4) {
            return Err(EINVAL);
        }
        let mut public_key = KVec::new();
        public_key.extend_from_slice(point, GFP_KERNEL)?;
        let mut cached = self.machine_refkey.lock();
        // Another consumer may have loaded the key while the file was read.
        // Never replace that cached key with our file snapshot.
        if cached.is_none() {
            *cached = Some(MachineRefKey { blob, pub_raw: public_key });
        }
        Ok(())
    }

    fn ensure_machine_refkey(&self) -> Result<()> {
        if self.machine_refkey.lock().is_some() {
            return Ok(());
        }
        if !self.sks_ready() {
            return Err(ENODEV);
        }
        let keybag::State::Present(stored) = keybag::read(keybag::Slot::Identity)? else {
            return Err(ENODEV);
        };
        let (handle, _uuid) = self.sks_recover(&stored).ok_or(EIO)?;
        self.sks_machine_refkey(handle, stored.secret());
        let _ = self.sks_send(self.sks_req_unload_keybag(handle));
        if self.machine_refkey.lock().is_some() {
            Ok(())
        } else {
            Err(EIO)
        }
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
        dev_warn!(self.dev, "sks: oa sent {} bytes dig {}", der.len(), challenge.len());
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
        let keybag::State::Present(stored) = keybag::read(keybag::Slot::Identity)? else {
            return Err(ENODEV);
        };
        let (handle, _uuid) = self.sks_recover(&stored).ok_or(EIO)?;
        if let Some(healthy) = self.sks_health_check(c"ref-key attest") {
            let _ = self.sks_send(self.sks_req_change_lock_state(
                handle,
                LockState::Unlocked,
                stored.secret(),
                healthy,
            ));
        }
        let sig = self.sks_refkey_sign(handle, &blob, challenge);
        if *crate::module_parameters::refkey_attest_acl.value() != 0 {
            let _ = self.refkey_oa(handle, &blob, challenge);
            for (t, g) in [(1u32, 1u32), (3, 1), (2, 3), (2, 2)] {
                let _ = self.refkey_oska(handle, &blob, t, g);
            }
        }
        let _ = self.sks_send(self.sks_req_unload_keybag(handle));
        Ok((sig.ok_or(EIO)?, pubk))
    }

    /// Export committed-UIK attestation of the existing machine key.
    /// This path never creates, replaces, or persists a key, and never logs its
    /// reference blob, public point, or attestation payload.
    pub(crate) fn refkey_export_attestation(&self) -> Result<(KVec<u8>, KVec<u8>)> {
        use crate::der::RefKeyValue as RV;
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
        if !matches!((system_key_type, generation), (1, 1) | (2, 2)) {
            return Err(EINVAL);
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

    /// Attestation-chained (op `oa`): the enclave returns its own attestation over
    /// the ref-key, which only works when the key was created with the `oa` ACL bit.
    pub(crate) fn refkey_oa(
        &self,
        handle: crate::sks::KeyBagHandle,
        blob: &[u8],
        digest: &[u8],
    ) -> Option<KVec<u8>> {
        use crate::der::RefKeyValue as RV;
        let mut items: KVec<(&[u8], RV<'_>)> = KVec::new();
        // oa takes a nested request: d is a dictionary naming the key to be
        // attested, and the outer rk is the attesting key. With a single key
        // the two are the same blob. `inner` must outlive `items`.
        let inner = {
            let mut it: KVec<(&[u8], RV<'_>)> = KVec::new();
            it.push((b"rk", RV::Der(blob)), GFP_KERNEL).ok()?;
            crate::der::encode_refkey_set(&it).ok()?
        };
        let mut items: KVec<(&[u8], RV<'_>)> = KVec::new();
        items.push((b"o", RV::Utf8(b"oa")), GFP_KERNEL).ok()?;
        items.push((b"d", RV::Der(&inner)), GFP_KERNEL).ok()?;
        items.push((b"rk", RV::Der(blob)), GFP_KERNEL).ok()?;
        if let Ok(d) = crate::der::encode_refkey_set(&items) {
            dev_warn!(self.dev, "sks: oa der len {}", d.len());
            for (n, chunk) in d.chunks(16).enumerate() {
                if n > 3 { break; }
                dev_warn!(self.dev, "sks: oa {:02x?}", chunk);
            }
        }
        let der = crate::der::encode_refkey_set(&items).ok()?;
        let out = self.sks_send(self.sks_req_refkey(handle.value(), &der))?;
        let out_ver = out.reply.status;
        dev_warn!(
            self.dev,
            "sks: oa probe status {} response {} bytes\n",
            out.reply.status,
            out.response.len()
        );
        if out.reply.status != 0 {
            return None;
        }
        let mut owned: KVec<u8> = KVec::new();
        owned.extend_from_slice(&out.response, GFP_KERNEL).ok()?;
        Some(owned)
    }

    /// System-key attestation (op `oska`): attests `target` using a committed
    /// system key selected by type, e.g. 2 = UIK committed (`com.apple.setoken.uikc`).
    /// Apple reaches this via aks_system_key_attest (0x187DC24DC), which adds the
    /// system-key type and a generation number (0x187DC2548).
    pub(crate) fn refkey_oska(
        &self,
        handle: crate::sks::KeyBagHandle,
        target: &[u8],
        syskey_type: u32,
        generation: u32,
    ) -> Option<KVec<u8>> {
        use crate::der::RefKeyValue as RV;
        let mut items: KVec<(&[u8], RV<'_>)> = KVec::new();
        items.push((b"o", RV::Utf8(b"oska")), GFP_KERNEL).ok()?;
        items.push((b"rk", RV::Der(target)), GFP_KERNEL).ok()?;
        items.push((b"skt", RV::Integer(syskey_type)), GFP_KERNEL).ok()?;
        items.push((b"skg", RV::Integer(generation)), GFP_KERNEL).ok()?;
        let der = crate::der::encode_refkey_set(&items).ok()?;
        let out = self.sks_send(self.sks_req_refkey(handle.value(), &der))?;
        dev_warn!(
            self.dev,
            "sks: oska skt={} skg={} status {} resp {} bytes\n",
            syskey_type,
            generation,
            out.reply.status,
            out.response.len()
        );
        if out.reply.status != 0 {
            return None;
        }
        if out.reply.status == 0 {
            dev_warn!(self.dev, "sks: oska raw head {:02x?}", &out.response[..out.response.len().min(24)]);
            if let Some(b) = self.sks_report_response(crate::sks::SKS_PERFORM_OP_NAME, &out) {
                dev_warn!(self.dev, "sks: oska unwrapped {} bytes", b.len());
                for chunk in b.chunks(20) {
                    dev_warn!(self.dev, "sks: oska body {:02x?}", chunk);
                }
            } else {
                dev_warn!(self.dev, "sks: oska unwrap FAILED");
            }
        }
        let mut owned: KVec<u8> = KVec::new();
        owned.extend_from_slice(&out.response, GFP_KERNEL).ok()?;
        Some(owned)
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
