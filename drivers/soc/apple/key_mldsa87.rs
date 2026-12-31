// SPDX-License-Identifier: GPL-2.0-only OR MIT
//! `/dev/sep-key` ML-DSA-87 (FIPS 204) keys created inside the SEP.
//!
//! EXPERIMENTAL, not a stable ABI; off unless the module is loaded with
//! `mldsa87=1`. The enclave key store takes the same `oc` / `osgn`
//! reference-key operations as for P-256, with key type 16, and signs the
//! 64-byte external mu
//! `SHAKE256(SHAKE256(pk, 64) || 0 || len(ctx) || ctx || M, 64)`, which the
//! caller computes from public data (FIPS 204, Algorithm 7, line 6). The
//! private key never leaves the enclave and there is no host signer.
//! `SEP_KEY_CREATE_BIOMETRY_CURRENT_SET` puts the driver's biometric
//! access-control list in the record, as for P-256 keys: the enclave then
//! refuses `osgn` outside a credential context a Touch ID match satisfied.
//! Measured on a J715 (T8132) only.

use super::{
    may_create_machine_key, read_user_boxed, write_user, TouchOp, CREATE_BIOMETRY_CURRENT_SET, DIGEST_LEN,
    HANDLE_BIOMETRY, MAGIC,
};
use crate::SepData;
use kernel::ioctl::_IOWR;
use kernel::prelude::*;
use kernel::sync::atomic::Relaxed;
use kernel::uaccess::UserPtr;

pub(super) const FEATURE: u32 = 0x100;
pub(crate) const KEY_TYPE: u32 = 16;
pub(crate) const PUBLIC: usize = 2592;
pub(crate) const SIGNATURE: usize = 4627;
pub(crate) const MU: usize = 64;
const HANDLE: usize = 4096;
const HEADER: usize = 12;
const HANDLE_MAGIC: &[u8; 4] = b"SEPM";

#[repr(C)]
pub(crate) struct Key {
    flags: u32,
    handle_len: u32,
    handle: [u8; HANDLE],
    public_key: [u8; PUBLIC],
}

#[repr(C)]
pub(crate) struct Sign {
    flags: u32,
    handle_len: u32,
    handle: [u8; HANDLE],
    mu: [u8; MU],
    signature: [u8; SIGNATURE],
    reserved: [u8; 1],
}

const _: () = assert!(core::mem::size_of::<Key>() == 8 + HANDLE + PUBLIC);
const _: () = assert!(core::mem::size_of::<Sign>() == 8 + HANDLE + MU + SIGNATURE + 1);

// SAFETY: repr(C), only u32 and u8 arrays, all bit patterns valid.
unsafe impl kernel::transmute::FromBytes for Key {}
// SAFETY: the size assertion above excludes any padding.
unsafe impl kernel::transmute::AsBytes for Key {}
// SAFETY: repr(C), only u32 and u8 arrays, all bit patterns valid.
unsafe impl kernel::transmute::FromBytes for Sign {}
// SAFETY: the size assertion above excludes any padding.
unsafe impl kernel::transmute::AsBytes for Sign {}

const CREATE: u32 = _IOWR::<Key>(MAGIC, 0x49);
const PUBLIC_KEY: u32 = _IOWR::<Key>(MAGIC, 0x4a);
const SIGN: u32 = _IOWR::<Sign>(MAGIC, 0x4b);

pub(super) fn handles(cmd: u32) -> bool {
    matches!(cmd, CREATE | PUBLIC_KEY | SIGN)
}

/// Opt-in: off unless the module was loaded with `mldsa87=1`.
pub(super) fn supported(_sep: &SepData) -> bool {
    crate::module_parameters::mldsa87.value() != 0
}

/// Handle flag for a key with the biometric list. It only tells the driver to wait for a touch:
/// the enclave enforces the list in the record whatever the handle says.
const FLAG_BIOMETRY: u8 = 1;

fn encode(blob: &[u8], flags: u8, out: &mut [u8; HANDLE]) -> Result<u32> {
    if blob.is_empty() || blob.len() > HANDLE - HEADER {
        return Err(EIO);
    }
    out.fill(0);
    out[..4].copy_from_slice(HANDLE_MAGIC);
    out[4] = 1;
    out[5] = flags;
    out[8..12].copy_from_slice(&(blob.len() as u32).to_le_bytes());
    out[HEADER..HEADER + blob.len()].copy_from_slice(blob);
    Ok((HEADER + blob.len()) as u32)
}

fn decode(handle: &[u8; HANDLE], len: u32) -> Result<(&[u8], u8)> {
    let len = len as usize;
    if !(HEADER + 1..=HANDLE).contains(&len) || handle[len..].iter().any(|b| *b != 0) {
        return Err(EINVAL);
    }
    if &handle[..4] != HANDLE_MAGIC || handle[4] != 1 || handle[5] & !FLAG_BIOMETRY != 0 || handle[6..8] != [0, 0] {
        return Err(EINVAL);
    }
    let n = u32::from_le_bytes([handle[8], handle[9], handle[10], handle[11]]) as usize;
    if n != len - HEADER {
        return Err(EINVAL);
    }
    Ok((&handle[HEADER..len], handle[5]))
}

// Called from key_ioctl, inside key_device::Call, after its shutdown and
// failed-context checks.
pub(super) fn ioctl(sep: &SepData, cmd: u32, user: UserPtr) -> Result {
    if !supported(sep) {
        return Err(EOPNOTSUPP);
    }
    if sep.suspending.load(Relaxed) {
        return Err(EBUSY);
    }
    match cmd {
        CREATE => {
            // Only making a machine-identity key is reserved to root, as for
            // SEP_KEY_CREATE; PUBLIC and SIGN follow the device node's access.
            may_create_machine_key(crate::shim::capable_admin(), crate::shim::current_euid())?;
            let mut req = read_user_boxed::<Key>(user)?;
            if req.handle_len != 0 || req.flags & !CREATE_BIOMETRY_CURRENT_SET != 0 {
                return Err(EINVAL);
            }
            let biometry = req.flags == CREATE_BIOMETRY_CURRENT_SET;
            let bio = if biometry { Some(sep.key_bio_acl(false)?) } else { None };
            let acl = bio.as_ref().map(|list| &list.ed[..]);
            let flags = if biometry { FLAG_BIOMETRY } else { 0 };
            if !sep.xart_writable() {
                return Err(EROFS);
            }
            let blob = sep.mldsa87_key_create(acl)?;
            req.public_key.copy_from_slice(SepData::mldsa87_public(&blob).ok_or(EIO)?);
            req.handle_len = encode(&blob, flags, &mut req.handle)?;
            write_user(user, &*req)
        }
        PUBLIC_KEY => {
            let mut req = read_user_boxed::<Key>(user)?;
            if req.flags != 0 {
                return Err(EINVAL);
            }
            let mut public = [0u8; PUBLIC];
            public.copy_from_slice(
                SepData::mldsa87_public(decode(&req.handle, req.handle_len)?.0).ok_or(EINVAL)?,
            );
            req.public_key = public;
            write_user(user, &*req)
        }
        SIGN => {
            let mut req = read_user_boxed::<Sign>(user)?;
            if req.flags != 0 || req.reserved != [0] {
                return Err(EINVAL);
            }
            let sig = {
                let (blob, flags) = decode(&req.handle, req.handle_len)?;
                if flags & FLAG_BIOMETRY != 0 {
                    // One Touch ID match, one enclave operation, as for P-256.
                    SepData::mldsa87_public(blob).ok_or(EINVAL)?;
                    sep.key_touch_run(blob, HANDLE_BIOMETRY, TouchOp::SignMu, &[0; DIGEST_LEN], &req.mu, None, None)?
                        .into_result()?
                } else {
                    crate::Secret(sep.mldsa87_key_sign(blob, &req.mu, None)?)
                }
            };
            if sig.len() != SIGNATURE {
                return Err(EIO);
            }
            req.signature.copy_from_slice(&sig);
            write_user(user, &*req)
        }
        _ => Err(ENOTTY),
    }
}

#[::kernel::macros::kunit_tests(apple_sep_key_mldsa87)]
mod tests {
    use super::*;

    #[test]
    fn handle_round_trips_and_keeps_its_flag() -> Result {
        let mut h = KBox::new([0u8; HANDLE], GFP_KERNEL)?;
        let blob = [7u8; 2785];
        for flags in [0, FLAG_BIOMETRY] {
            let len = encode(&blob, flags, &mut h)?;
            assert_eq!(len as usize, HEADER + blob.len());
            let (got, f) = decode(&h, len)?;
            assert_eq!(got, &blob[..]);
            assert_eq!(f, flags);
        }
        Ok(())
    }

    #[test]
    fn foreign_and_damaged_handles_are_refused() -> Result {
        let mut h = KBox::new([0u8; HANDLE], GFP_KERNEL)?;
        let len = encode(&[7u8; 100], 0, &mut h)?;
        // A P-256 handle, an unknown flag, a wrong length, bytes after the end.
        let mut p256 = KBox::new(*h, GFP_KERNEL)?;
        p256[..4].copy_from_slice(b"SEPK");
        assert!(decode(&p256, len).is_err());
        let mut flagged = KBox::new(*h, GFP_KERNEL)?;
        flagged[5] = 2;
        assert!(decode(&flagged, len).is_err());
        assert!(decode(&h, len - 1).is_err());
        assert!(decode(&h, 0).is_err());
        assert!(decode(&h, HANDLE as u32 + 1).is_err());
        let mut tail = KBox::new(*h, GFP_KERNEL)?;
        tail[len as usize] = 1;
        assert!(decode(&tail, len).is_err());
        assert!(encode(&[], 0, &mut h).is_err());
        assert!(encode(&[0u8; HANDLE], 0, &mut h).is_err());
        Ok(())
    }

    #[test]
    fn only_a_key_type_16_record_has_a_public_key() {
        // SET { SEQ { "rk", SET { SEQ { "kt", INTEGER 4 } } } }: a P-256 record.
        let p256 = [0x31, 0x0f, 0x30, 0x0d, 0x0c, 0x02, b'r', b'k', 0x31, 0x07, 0x30, 0x05, 0x0c, 0x02, b'k', b't', 0x02];
        assert!(SepData::mldsa87_public(&p256).is_none());
        assert!(SepData::mldsa87_public(&[]).is_none());
        assert!(SepData::mldsa87_public(&[0x31, 0x00]).is_none());
    }

    #[test]
    fn requests_have_their_sizes() {
        assert_eq!(core::mem::size_of::<Key>(), 6696);
        assert_eq!(core::mem::size_of::<Sign>(), 8796);
    }
}
