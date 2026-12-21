// SPDX-License-Identifier: GPL-2.0-only OR MIT
//! Read-only machine attestation. See include/uapi/linux/apple_sep_attest.h.
//! Userspace supplies a challenge, never a key, request frame or DER.

use crate::{pnon, refkey, shim, SepData};
use kernel::{
    ffi::{c_int, c_long, c_uint, c_ulong, c_void},
    ioctl::{_IOR, _IOWR},
    prelude::*,
    sync::atomic::{Acquire, Relaxed},
    uaccess::{UserPtr, UserSlice},
};

const ATTEST_INFO_CMD: u32 = _IOR::<[u8; 96]>(b'A' as u32, 0);
const ATTEST_OSKA_DAK_CMD: u32 = _IOWR::<[u8; 64]>(b'A' as u32, 1);
const ATTEST_PNON_RO_CMD: u32 = _IOWR::<[u8; 16]>(b'A' as u32, 2);
const ATTEST_MBL_READ_CMD: u32 = _IOWR::<[u8; 16]>(b'A' as u32, 3);

fn argument_size(cmd: u32) -> Result<usize> {
    match cmd {
        ATTEST_INFO_CMD => Ok(96),
        ATTEST_OSKA_DAK_CMD => Ok(64),
        ATTEST_PNON_RO_CMD | ATTEST_MBL_READ_CMD => Ok(16),
        _ => Err(ENOTTY),
    }
}

fn pnon_request(op: u32) -> Result<[u8; pnon::HEADER_LEN]> {
    if !matches!(op, pnon::OP_READ_OIC | pnon::OP_READ_BOOTED_POLICY | 0x3e) {
        return Err(EINVAL);
    }
    let mut req = [0; pnon::HEADER_LEN];
    req[..4].copy_from_slice(&pnon::REQUEST_SIGNATURE.to_le_bytes());
    req[4..8].copy_from_slice(&op.to_le_bytes());
    Ok(req)
}

/// `CHANGE_LOCK_STATE` (`0x04`) on Variant-5 key stores signals success via
/// mailbox status `0`; its OOL response is empty or starts with the struct
/// variant (`1`), never a `PERFORM_OPERATION`-style `i32` status word.
pub(crate) fn variant5_unlock_ok(mbox_status: i8) -> bool {
    mbox_status == 0
}

pub(crate) fn validate_dak_salt(salt: &[u8]) -> Result<()> {
    if !(16..=32).contains(&salt.len()) {
        return Err(EINVAL);
    }
    Ok(())
}

pub(crate) fn dak_der(blob: &[u8], salt: &[u8]) -> Result<KVec<u8>> {
    validate_dak_salt(salt)?;
    refkey::build_refkey_attest_der(
        refkey::ATTEST_KEY_DAK,
        refkey::ATTEST_GEN_COMMITTED,
        blob,
        salt,
        &[],
    )
}

// Encode bytes explicitly: no Rust structure padding crosses the ABI.
// The other commands return only payload bytes and the four-byte length.
pub(crate) fn encode_info(
    sks_ready: bool,
    pnon_available: bool,
    machine_refkey_present: bool,
    h: Option<&crate::handoff::SepHandoff>,
) -> [u8; 96] {
    let mut out = [0; 96];
    let words = [
        1u32,
        u32::from(sks_ready),
        u32::from(pnon_available),
        u32::from(machine_refkey_present),
        u32::from(h.is_some()),
        u32::from(h.is_some_and(|h| h.csr_locked())),
        h.map_or(0, |h| h.measured_boot_log.len() as u32),
    ];
    for (dst, word) in out.chunks_exact_mut(4).zip(words) {
        dst.copy_from_slice(&word.to_le_bytes());
    }
    if let Some(h) = h {
        out[28..44].copy_from_slice(&h.csr_slot_uuid);
        out[44..48].copy_from_slice(&h.csr_slot_flags.to_le_bytes());
        out[48..].copy_from_slice(&h.csr_digest);
    }
    out
}

impl SepData {
    fn attest_info(&self) -> [u8; 96] {
        let _ = self.load_cached_machine_refkey();
        encode_info(
            self.sks_initialized.load(Acquire) && self.ool_registered(&self.ool_sks),
            self.ool_registered(&self.ool_pnon),
            self.machine_refkey.lock().is_some(),
            self.handoff.as_ref(),
        )
    }

    fn attest_ioctl(&self, cmd: u32, arg: usize) -> Result<()> {
        if !shim::capable_admin() {
            return Err(EPERM);
        }
        if self.shutting_down.load(Relaxed) {
            return Err(ENODEV);
        }
        let size = argument_size(cmd)?;
        if cmd == ATTEST_INFO_CMD {
            return UserSlice::new(UserPtr::from_addr(arg), size)
                .writer()
                .write_slice(&self.attest_info());
        }
        let mut a = [0; 64];
        UserSlice::new(UserPtr::from_addr(arg), size)
            .reader()
            .read_slice(&mut a[..size])?;
        let ptr = u64::from_le_bytes(a[..8].try_into().map_err(|_| EINVAL)?) as usize;
        let cap = u32::from_le_bytes(a[8..12].try_into().map_err(|_| EINVAL)?) as usize;
        let selector = u32::from_le_bytes(a[12..16].try_into().map_err(|_| EINVAL)?);
        let owned;
        let bytes: &[u8] = match cmd {
            ATTEST_MBL_READ_CMD => {
                let log = &self.handoff.as_ref().ok_or(ENODATA)?.measured_boot_log;
                let tail = log.get(selector as usize..).ok_or(EINVAL)?;
                &tail[..tail.len().min(cap)]
            }
            ATTEST_OSKA_DAK_CMD | ATTEST_PNON_RO_CMD => {
                if self.suspending.load(Relaxed) || self.sep_unusable.load(Relaxed) {
                    return Err(EBUSY);
                }
                owned = if cmd == ATTEST_OSKA_DAK_CMD {
                    let salt = a[16..].get(..selector as usize).ok_or(EINVAL)?;
                    self.attest_cached_machine(salt)?
                } else {
                    let req = pnon_request(selector)?;
                    let (status, reply) = self.pnon_call(&req, true)?;
                    match status {
                        pnon::Outcome::Reply { result: 0 } => reply,
                        pnon::Outcome::NoReply => return Err(ETIMEDOUT),
                        _ => return Err(EIO),
                    }
                };
                &owned
            }
            _ => return Err(ENOTTY),
        };
        if bytes.len() > cap {
            return Err(ENOBUFS);
        }
        if !bytes.is_empty() {
            UserSlice::new(UserPtr::from_addr(ptr), bytes.len())
                .writer()
                .write_slice(bytes)?;
        }
        UserSlice::new(UserPtr::from_addr(arg.checked_add(8).ok_or(EFAULT)?), 4)
            .writer()
            .write_slice(&(bytes.len() as u32).to_le_bytes())
    }

    pub(crate) fn register_attest(&self) -> Result<()> {
        let ctx = core::ptr::from_ref(self).cast_mut().cast();
        // SAFETY: remove drains the shim's serialized callbacks while the
        // driver still owns the Arc and all endpoint state.
        let dev = unsafe {
            shim::BioChardev::register(c"sep-attest", 0o600, ctx, open, release, ioctl, ready)
        }?;
        *self.attest_dev.lock() = Some(dev);
        Ok(())
    }
}

/// # Safety
/// Invoked by `shim::BioChardev` with the registered `SepData` context.
unsafe extern "C" fn open(_ctx: *mut c_void) -> c_int {
    if shim::capable_admin() {
        0
    } else {
        EPERM.to_errno()
    }
}

/// # Safety
/// Invoked by `shim::BioChardev` when a file descriptor closes.
unsafe extern "C" fn release(_ctx: *mut c_void) {}

/// # Safety
/// Invoked by `shim::BioChardev` on readiness queries.
unsafe extern "C" fn ready(_ctx: *mut c_void) -> c_int {
    0
}

/// # Safety
/// `ctx` must be the live `SepData` pointer passed to `BioChardev::register`.
unsafe extern "C" fn ioctl(ctx: *mut c_void, cmd: c_uint, arg: c_ulong) -> c_long {
    // SAFETY: the registration keeps ctx live until this callback returns.
    let sep = unsafe { &*ctx.cast::<SepData>() };
    match sep.attest_ioctl(cmd, arg) {
        Ok(()) => 0,
        Err(e) => e.to_errno() as c_long,
    }
}

#[cfg(CONFIG_APPLE_SEP_KUNIT_TEST)]
#[::kernel::macros::kunit_tests(apple_sep_attest)]
mod tests {
    use super::*;

    #[test]
    fn only_four_commands_and_three_policy_reads() {
        assert_eq!(argument_size(0x8060_4100), Ok(96));
        assert_eq!(argument_size(0xc040_4101), Ok(64));
        assert_eq!(argument_size(0xc010_4102), Ok(16));
        assert_eq!(argument_size(0xc010_4103), Ok(16));
        for cmd in [
            0,
            0xc060_4100,
            0xc010_4101,
            0xc010_4104,
            0xc020_5001,
            u32::MAX,
        ] {
            assert_eq!(argument_size(cmd), Err(ENOTTY));
        }
        for op in 0..=255 {
            let req = pnon_request(op);
            assert_eq!(req.is_ok(), matches!(op, 0x26 | 0x36 | 0x3e));
            if let Ok(req) = req {
                assert!(pnon::header_only_ok(&req));
                assert_eq!(pnon::user_op(&req), Some(op));
                assert!(!pnon::rewrites_policy_record(op));
            }
        }
    }

    #[test]
    fn variant5_unlock_checks_mailbox_status() {
        assert!(variant5_unlock_ok(0));
        assert!(!variant5_unlock_ok(-1));
        assert!(!variant5_unlock_ok(-12));
        assert!(!variant5_unlock_ok(1));
    }

    #[test]
    fn canonical_dak_challenge() -> Result {
        let rk = b"\x31\x02\x05\x00";
        let der = dak_der(rk, b"0123456789abcdef")?;
        assert_eq!(
            der.as_slice(),
            b"\x31\x43\x30\x09\x0c\x01o\x0c\x04oska\
              \x30\x08\x0c\x02rk\x31\x02\x05\x00\
              \x30\x18\x0c\x04salt\x04\x100123456789abcdef\
              \x30\x08\x0c\x03skg\x02\x01\x02\
              \x30\x08\x0c\x03skt\x02\x01\x09"
        );
        for n in [0, 1, 15, 16, 17, 32, 33, 47, 48, 49, 64] {
            assert_eq!(
                validate_dak_salt(&[0; 64][..n]).is_ok(),
                (16..=32).contains(&n)
            );
            assert_eq!(dak_der(rk, &[0; 64][..n]).is_ok(), (16..=32).contains(&n));
        }
        assert!(dak_der(&[], &[1; 16]).is_err());
        Ok(())
    }
}
