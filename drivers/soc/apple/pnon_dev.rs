// SPDX-License-Identifier: GPL-2.0-only OR MIT
// Copyright 2026 Ryan Murray

//! `/dev/sep-pnon`: root's boot-policy requests to the enclave.
//!
//! This is how Linux makes the first LocalPolicy of a new volume group
//! (a macOS stub it built), as macOS's `bless` does: the owner proves who
//! they are with their password, a local-policy nonce transaction is opened,
//! the enclave creates the group's paired recovery policy and re-signs every
//! other group's policies under the proposed nonce, and once userspace has
//! written all of them to iSCPreboot it commits the nonce.
//!
//! Two ioctls:
//!
//! - [`OWNER_CMD`]: the owner proof. The password and the owner's two
//!   keybag records go in; the enclave checks the password itself. On
//!   success the driver keeps the owner context it made and never hands it
//!   out; requests that need it carry [`OWNER_MARKER`] in its place.
//! - [`XFER_CMD`]: one request in [`pnon::USER_OPS`], and its whole reply.
//!
//! Fail-closed: any other operation, a malformed request, or a request that
//! needs the owner context while the file holds none is refused before
//! anything reaches the enclave. Opening a nonce transaction needs the owner
//! context too. The nonce commit, the one irreversible request, is sent only
//! as the bare transaction frame, only while a transaction this file opened
//! is open and only once a policy create or re-sign in it got result 0. The
//! device opens once at a time; closing it (or unbinding the driver) resets a
//! transaction left open and deletes the owner context. The xART guard's
//! boot-policy window and the request timeouts are `pnon::pnon_call`'s.

use super::*;
use crate::pnon::{
    commit_frame_ok, header_only_ok, user_op, Outcome, HEADER_LEN, OP_BEGIN_LOCAL, OP_COMMIT_LOCAL,
    OP_READ_BOOTED_POLICY, OP_READ_OIC, OP_RESET_LOCAL, REQUEST_SIGNATURE, TXN_REQUEST_LEN,
};
use crate::scrd::SCRD_ACM_HANDLE_LEN;
use kernel::ffi::{c_int, c_long, c_uint, c_ulong, c_void};
use kernel::prelude::*;
use kernel::sync::atomic::Relaxed;
use kernel::uaccess::{UserPtr, UserSlice};

pub(crate) const DEVICE_NAME: &CStr = c"sep-pnon";
const DEVICE_MODE: u16 = 0o600;

/// `_IOWR('P', 1, 32)`: u64 request pointer, u64 reply pointer, u32 request
/// length, u32 reply capacity (at least the endpoint's receive buffer, so no
/// answer is lost after the enclave acted); out: u32 [`Kind`], u32 reply
/// length (or the enclave's status when refused).
pub(crate) const XFER_CMD: u32 = 0xC020_5001;
const XFER_ARG_LEN: usize = 32;
/// `_IOWR('P', 2, 48)`: u64 password, keybag unlock record and volume
/// record pointers, their u32 lengths, i32 uid; out: i32 status at +40
/// (0 when the enclave accepted the password).
pub(crate) const OWNER_CMD: u32 = 0xC030_5002;
const OWNER_ARG_LEN: usize = 48;
const PASSWORD_MAX: usize = 256;
const RECORD_MAX: usize = 0x1000;

/// Where a request carries the owner context, userspace puts these bytes;
/// the driver swaps in the context it holds.
pub(crate) const OWNER_MARKER: [u8; SCRD_ACM_HANDLE_LEN] = *b"aurora-owner-ctx";

const OP_CREATE_PAIRED: u32 = 0x52;
const OP_CREATE_MAIN: u32 = 0x4e;
const OP_RESIGN: u32 = 0x13;
const OP_CHECK: u32 = 0x50;

/// The operations that carry the owner context.
const fn needs_owner(op: u32) -> bool {
    matches!(
        op,
        OP_CREATE_PAIRED | OP_CREATE_MAIN | OP_RESIGN | OP_CHECK
    )
}

/// In a re-sign, the context's 16-bit length and the context follow the
/// policy slot.
const RESIGN_CONTEXT_AT: usize = HEADER_LEN + 8 + 0x4000;

/// Where `op` carries the owner context in `req`: the one place the marker
/// may sit. A create or check ends with the context as its last field (tag
/// 5, 16 bytes); a re-sign has it at a fixed offset with its length.
fn context_at(op: u32, req: &[u8]) -> Option<usize> {
    let n = SCRD_ACM_HANDLE_LEN;
    match op {
        OP_CREATE_PAIRED | OP_CREATE_MAIN | OP_CHECK if req.len() >= HEADER_LEN + 4 + 2 + n => {
            let at = req.len() - n;
            (req[at - 2..at] == [0x85, n as u8]).then_some(at)
        }
        OP_RESIGN if req.len() >= RESIGN_CONTEXT_AT + 2 + n => {
            let len = u16::from_le_bytes([req[RESIGN_CONTEXT_AT], req[RESIGN_CONTEXT_AT + 1]]);
            (usize::from(len) == n).then_some(RESIGN_CONTEXT_AT + 2)
        }
        _ => None,
    }
}

/// Checks that the marker is where `op` carries the context and nowhere
/// else, and returns that place.
fn marker_place(op: u32, req: &[u8]) -> Result<usize> {
    let at = context_at(op, req).ok_or(EINVAL)?;
    if req[at..at + SCRD_ACM_HANDLE_LEN] != OWNER_MARKER {
        return Err(EINVAL);
    }
    let elsewhere = req
        .windows(SCRD_ACM_HANDLE_LEN)
        .enumerate()
        .any(|(i, w)| i != at && w == OWNER_MARKER);
    if elsewhere {
        return Err(EINVAL);
    }
    Ok(at)
}

fn contains(haystack: &[u8], needle: &[u8]) -> bool {
    haystack.windows(needle.len()).any(|w| w == needle)
}

/// Lifecycle state of the file's local-policy nonce transaction.
#[repr(u32)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) enum TxnState {
    /// No transaction is open or pending cleanup.
    #[default]
    Idle = 0,
    /// `OP_BEGIN_LOCAL` got `Outcome::Reply { result: 0 }` and no
    /// subsequent reset or commit has invalidated it.
    Open = 1,
    /// A transaction-changing request (`OP_BEGIN_LOCAL`, `OP_RESET_LOCAL`,
    /// or `OP_COMMIT_LOCAL`) ended without a confirmed reply: the enclave
    /// may still hold an open transaction (so close/unbind must reset it
    /// and a new `BEGIN` or owner proof is refused), but `OP_CREATE_MAIN`
    /// and `OP_COMMIT_LOCAL` are not authorized until an explicit reset
    /// succeeds and a fresh `BEGIN` is confirmed.
    Cleanup = 2,
}

impl TxnState {
    const fn from_raw(raw: u32) -> Self {
        match raw {
            0 => Self::Idle,
            1 => Self::Open,
            _ => Self::Cleanup,
        }
    }
}

/// What the file holds when a request comes in.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct State {
    /// The owner proof succeeded and its context is held.
    owner: bool,
    /// State of the file's nonce transaction.
    txn: TxnState,
    /// A policy create or re-sign got result 0 in a confirmed-open transaction.
    signed: bool,
    /// An earlier request is still unanswered.
    stray: bool,
}

/// Whether `op` (already on [`pnon::USER_OPS`]) may be sent now. A request
/// that changes the enclave's nonce state needs the owner context; creating a
/// main policy needs a confirmed-open nonce transaction, and the commit also
/// needs a policy signed in that transaction.
fn gate(op: u32, req: &[u8], st: State) -> Result<()> {
    if st.stray {
        return Err(EBUSY);
    }
    match op {
        OP_READ_OIC | OP_READ_BOOTED_POLICY if !header_only_ok(req) => Err(EINVAL),
        OP_BEGIN_LOCAL | OP_RESET_LOCAL if req.len() != TXN_REQUEST_LEN => Err(EINVAL),
        OP_COMMIT_LOCAL if !commit_frame_ok(req) => Err(EINVAL),
        OP_BEGIN_LOCAL | OP_RESET_LOCAL | OP_COMMIT_LOCAL if !st.owner => Err(ENOKEY),
        _ if needs_owner(op) && !st.owner => Err(ENOKEY),
        OP_BEGIN_LOCAL if st.txn != TxnState::Idle => Err(EBUSY),
        OP_CREATE_MAIN if st.txn != TxnState::Open => Err(EPERM),
        OP_COMMIT_LOCAL if st.txn != TxnState::Open || !st.signed => Err(EPERM),
        _ => Ok(()),
    }
}

/// Computes the next `(txn, signed)` state after `op` finishes with `outcome`.
fn next_txn_state(cur: TxnState, signed: bool, op: u32, outcome: Outcome) -> (TxnState, bool) {
    match outcome {
        Outcome::Reply { result } => match op {
            OP_BEGIN_LOCAL if result == 0 => (TxnState::Open, false),
            OP_CREATE_PAIRED | OP_CREATE_MAIN | OP_RESIGN
                if result == 0 && cur == TxnState::Open =>
            {
                (TxnState::Open, true)
            }
            OP_RESET_LOCAL => (TxnState::Idle, false),
            OP_COMMIT_LOCAL if result == 0 => (TxnState::Idle, false),
            _ => (cur, signed),
        },
        Outcome::Refused(_) => (cur, signed),
        Outcome::NoReply | Outcome::Malformed | Outcome::Digest(_) => match op {
            // The enclave may have opened, reset, or committed the transaction:
            // mark cleanup-pending so release resets it without authorizing
            // main-policy creation or commit on an unconfirmed state.
            OP_BEGIN_LOCAL => (TxnState::Cleanup, false),
            OP_RESET_LOCAL | OP_COMMIT_LOCAL if cur != TxnState::Idle => (TxnState::Cleanup, false),
            _ => (cur, signed),
        },
    }
}

/// What became of a request, in the reply's first word.
#[repr(u32)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Kind {
    /// The service answered; its reply was copied out.
    Reply = 0,
    /// The enclave refused it at the mailbox; the status is returned.
    Refused = 1,
    /// No answer in time. For a commit the nonces must be read back.
    NoReply = 2,
    /// An answer that did not check out.
    Malformed = 3,
}

fn le32(b: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]])
}

fn le64(b: &[u8], at: usize) -> u64 {
    let mut w = [0u8; 8];
    w.copy_from_slice(&b[at..at + 8]);
    u64::from_le_bytes(w)
}

/// The scrd step the enclave expects on an owner context after its password
/// was accepted, before a boot-policy request uses it.
const SCRD_CMD_OWNER_SETTLE: u8 = 0x25;

impl SepData {
    /// Checks and sends one request from userspace.
    fn pnon_user_call(&self, req: &mut [u8]) -> Result<(Kind, u32, KVec<u8>)> {
        let r = self.pnon_user_call_inner(req);
        // The context went to the enclave in the clear for this request.
        req.fill(0);
        r
    }

    fn pnon_user_call_inner(&self, req: &mut [u8]) -> Result<(Kind, u32, KVec<u8>)> {
        let op = user_op(req).ok_or(EPERM)?;
        let owner = *self.pnon_owner.lock();
        gate(op, req, self.pnon_state(owner.is_some()))?;
        if needs_owner(op) {
            let at = marker_place(op, req)?;
            let handle = owner.ok_or(ENOKEY)?;
            if !matches!(
                self.scrd_command(&crate::scrd::scrd_context_externalize(&handle)),
                Some((0, _))
            ) {
                return Err(EIO);
            }
            req[at..at + SCRD_ACM_HANDLE_LEN].copy_from_slice(&handle);
        } else if contains(req, &OWNER_MARKER) {
            return Err(EINVAL);
        }
        let (outcome, reply) = self.pnon_call(req, true)?;
        if let Some(handle) = owner {
            if contains(&reply, &handle) {
                dev_warn_ratelimited!(self.dev, "pnon: a reply held the owner context; withheld\n");
                return Err(EIO);
            }
        }
        let (next_txn, next_signed) = next_txn_state(
            self.pnon_txn_state(),
            self.pnon_signed.load(Relaxed),
            op,
            outcome,
        );
        self.set_pnon_txn(next_txn);
        self.pnon_signed.store(next_signed, Relaxed);
        let r = match outcome {
            Outcome::Reply { .. } => (Kind::Reply, reply.len() as u32, reply),
            Outcome::Refused(s) => (Kind::Refused, s, KVec::new()),
            Outcome::NoReply => (Kind::NoReply, 0, KVec::new()),
            _ => (Kind::Malformed, 0, KVec::new()),
        };
        dev_dbg!(self.dev, "pnon: op {:#04x}: {:?} ({})\n", op, r.0, r.1);
        Ok(r)
    }

    fn pnon_txn_state(&self) -> TxnState {
        TxnState::from_raw(self.pnon_txn.load(Relaxed))
    }

    fn set_pnon_txn(&self, state: TxnState) {
        self.pnon_txn.store(state as u32, Relaxed);
    }

    fn pnon_state(&self, owner: bool) -> State {
        State {
            owner,
            txn: self.pnon_txn_state(),
            signed: self.pnon_signed.load(Relaxed),
            stray: self.pnon_rx.lock().stray_pending(),
        }
    }

    /// Resets the transaction this file left open or pending cleanup, and forgets it.
    fn pnon_reset_if_open(&self) {
        if self.pnon_txn_state() == TxnState::Idle {
            return;
        }
        let mut req = [0u8; TXN_REQUEST_LEN];
        req[0..4].copy_from_slice(&REQUEST_SIGNATURE.to_le_bytes());
        req[4..8].copy_from_slice(&OP_RESET_LOCAL.to_le_bytes());
        match self.pnon_call(&req, true) {
            Ok((Outcome::Reply { result: 0 }, _)) => {}
            Err(e) if e == EBUSY => dev_err_ratelimited!(
                self.dev,
                "pnon: a request is still unanswered, so the nonce transaction left open cannot be reset; it stays open until the answer comes or a reboot\n"
            ),
            r => dev_err_ratelimited!(
                self.dev,
                "pnon: could not reset the nonce transaction left open ({:?}); reset it before anything else\n",
                r.map(|(o, _)| o)
            ),
        }
        // Whatever the answer, this file no longer holds a transaction.
        self.set_pnon_txn(TxnState::Idle);
        self.pnon_signed.store(false, Relaxed);
    }

    /// Deletes the owner context. A failure is only logged: this context
    /// authorizes no key, so unlike a key operation's it does not stop
    /// /dev/sep-key.
    fn pnon_drop_owner(&self) {
        if let Some(handle) = self.pnon_owner.lock().take() {
            if self.delete_unlock_evaluation(&handle).is_err() {
                dev_warn_ratelimited!(self.dev, "pnon: could not delete the owner context\n");
            }
        }
    }

    /// Ends what an open file left behind when the driver goes away while it
    /// is open: the device is detached first, so no request is in flight and
    /// release will not run, then the transaction is reset and the owner
    /// context deleted while the mailbox still works.
    pub(crate) fn pnon_unbind(&self) {
        let dev = self.pnon_dev.lock().take();
        drop(dev);
        self.pnon_reset_if_open();
        self.pnon_drop_owner();
    }

    fn pnon_owner_ioctl(&self, arg: usize) -> Result<()> {
        let mut a = [0u8; OWNER_ARG_LEN];
        UserSlice::new(UserPtr::from_addr(arg), OWNER_ARG_LEN)
            .reader()
            .read_slice(&mut a)?;
        let (pl, kl, vl) = (
            le32(&a, 24) as usize,
            le32(&a, 28) as usize,
            le32(&a, 32) as usize,
        );
        let uid = le32(&a, 36) as i32;
        if pl == 0 || pl > PASSWORD_MAX || kl == 0 || kl > RECORD_MAX || vl == 0 || vl > RECORD_MAX
        {
            return Err(EINVAL);
        }
        let ptr = |at: usize| UserPtr::from_addr(le64(&a, at) as usize);
        let mut password = KVec::from_elem(0u8, pl, GFP_KERNEL)?;
        let mut unlock = KVec::from_elem(0u8, kl, GFP_KERNEL)?;
        let mut volume = KVec::from_elem(0u8, vl, GFP_KERNEL)?;
        let status = UserSlice::new(ptr(0), pl)
            .reader()
            .read_slice(&mut password)
            .and_then(|()| UserSlice::new(ptr(8), kl).reader().read_slice(&mut unlock))
            .and_then(|()| UserSlice::new(ptr(16), vl).reader().read_slice(&mut volume))
            .and_then(|()| self.pnon_owner_proof(uid, &password, &unlock, &volume));
        image::wipe(&mut password);
        let status = status?;
        UserSlice::new(UserPtr::from_addr(arg + 40), 4)
            .writer()
            .write_slice(&status.to_le_bytes())
    }

    /// The owner proof: a credential context for `uid`, then the keystore's
    /// volume-key unwrap with options 0, which binds the password's check to
    /// that context. The enclave answers with its status; on 0 the context
    /// is the owner's and is kept for the requests that carry it.
    fn pnon_owner_proof(
        &self,
        uid: i32,
        password: &[u8],
        unlock: &[u8],
        volume: &[u8],
    ) -> Result<i32> {
        // The transaction belongs to the context it was opened under, and an
        // unanswered request may still rewrite records in this proof's window.
        if self.pnon_txn_state() != TxnState::Idle || self.pnon_rx.lock().stray_pending() {
            return Err(EBUSY);
        }
        self.pnon_drop_owner();
        if !self.scrd_ready() {
            return Err(ENODEV);
        }
        let (ctx, _) = self.key_context_for(uid, None)?;
        let built = (|| -> Result<SksRequest> {
            // Sized up front, so the buffer holding the password is never
            // reallocated and left behind unwiped.
            let blobs = [
                crate::fv::FV_PARAMS_DER.len(),
                password.len(),
                unlock.len(),
                volume.len(),
                ctx.len(),
            ];
            let size = 4 + 8 + 4 + blobs.iter().map(|n| 4 + n + 3).sum::<usize>();
            let mut body = image::Body::with_capacity(size)?;
            body.put_u32(0)?;
            body.put_u64(1)?;
            body.put_blob(&crate::fv::FV_PARAMS_DER)?;
            body.put_u32(0)?;
            body.put_blob(password)?;
            body.put_blob(unlock)?;
            body.put_blob(volume)?;
            body.put_blob(&ctx)?;
            let img = image::build_request(image::Version::V1, self.sks_timestamp_us(), &body)?;
            let len = self.sks_image_len(&img)?;
            let msg = crate::sks::encode_sks_unwrap_vek(self.sks_next_seq(), len).ok_or(EINVAL)?;
            Ok(SksRequest {
                name: crate::sks::SKS_UNWRAP_VEK_NAME,
                msg,
                img,
            })
        })();
        let status = self
            .sks_send_boot_policy(built)
            .map(|out| out.reply.status as i32);
        let settled = status == Some(0)
            && matches!(
                self.scrd_command(&crate::scrd::scrd_verify_boot_policy(&ctx)),
                Some((0, _))
            )
            && (0..2).all(|_| {
                matches!(
                    self.scrd_command(&crate::scrd::scrd_context_command(
                        SCRD_CMD_OWNER_SETTLE,
                        &ctx
                    )),
                    Some((0, _))
                )
            });
        if !settled {
            if self.delete_unlock_evaluation(&ctx).is_err() {
                dev_warn_ratelimited!(self.dev, "pnon: could not delete a refused owner context\n");
            }
            // No answer, or a step after an accepted password failed, is an
            // error; a refusal (a wrong password) is the enclave's status.
            return match status {
                Some(s) if s != 0 => Ok(s),
                _ => Err(EIO),
            };
        }
        *self.pnon_owner.lock() = Some(ctx);
        Ok(0)
    }

    fn pnon_xfer_ioctl(&self, arg: usize) -> Result<()> {
        let mut a = [0u8; XFER_ARG_LEN];
        UserSlice::new(UserPtr::from_addr(arg), XFER_ARG_LEN)
            .reader()
            .read_slice(&mut a)?;
        let (req_at, reply_at) = (le64(&a, 0) as usize, le64(&a, 8) as usize);
        let (req_len, reply_cap) = (le32(&a, 16) as usize, le32(&a, 20) as usize);
        if !(HEADER_LEN..=crate::pnon::OOL_SIZE_PNON).contains(&req_len) {
            return Err(EINVAL);
        }
        // Checked before sending: once the enclave has acted, its answer must
        // reach the caller.
        let receive = self.pnon_receive_len();
        if receive == 0 {
            return Err(ENODEV);
        }
        if reply_cap < receive {
            return Err(ENOBUFS);
        }
        let mut req = KVec::from_elem(0u8, req_len, GFP_KERNEL)?;
        UserSlice::new(UserPtr::from_addr(req_at), req_len)
            .reader()
            .read_slice(&mut req)?;
        let (kind, word, reply) = self.pnon_user_call(&mut req)?;
        if !reply.is_empty() {
            UserSlice::new(UserPtr::from_addr(reply_at), reply.len())
                .writer()
                .write_slice(&reply)?;
        }
        let mut out = [0u8; 8];
        out[0..4].copy_from_slice(&(kind as u32).to_le_bytes());
        out[4..8].copy_from_slice(&word.to_le_bytes());
        UserSlice::new(UserPtr::from_addr(arg + 24), 8)
            .writer()
            .write_slice(&out)
    }

    fn pnon_ioctl(&self, cmd: u32, arg: usize) -> Result<()> {
        if !crate::shim::capable_admin() {
            return Err(EPERM);
        }
        match cmd {
            XFER_CMD => self.pnon_xfer_ioctl(arg),
            OWNER_CMD => self.pnon_owner_ioctl(arg),
            _ => Err(ENOTTY),
        }
    }

    pub(crate) fn register_pnon(&self) -> Result<()> {
        let ctx = core::ptr::from_ref(self).cast_mut().cast::<c_void>();
        self.publish_chardev(&self.pnon_dev, || {
            // SAFETY: as `register_bio`: `remove()` drops the registration
            // before the `Arc` keeping `ctx` alive, and the shim serialises
            // open, release and the ioctls under its device lock and waits
            // for them on unregister.
            unsafe {
                crate::shim::BioChardev::register(
                    DEVICE_NAME,
                    DEVICE_MODE,
                    ctx,
                    pnon_open_trampoline,
                    pnon_release_trampoline,
                    pnon_ioctl_trampoline,
                    pnon_ready_trampoline,
                )
            }
        })
        .map(|_| ())
    }
}

/// # Safety
/// `ctx` is the `SepData` pointer given to `register_pnon`.
unsafe extern "C" fn pnon_open_trampoline(ctx: *mut c_void) -> c_int {
    // SAFETY: per the contract above.
    let this = unsafe { &*ctx.cast::<SepData>() };
    if this.shutting_down.load(Relaxed) {
        return ENODEV.to_errno();
    }
    // Only a holder with CAP_SYS_ADMIN may keep the device busy.
    if !crate::shim::capable_admin() {
        return EPERM.to_errno();
    }
    // One open file at a time, so the transaction and the owner context
    // belong to it. The shim's device lock serialises this with release.
    if this.pnon_open.xchg(true, Relaxed) {
        return EBUSY.to_errno();
    }
    0
}

/// # Safety
/// As for `pnon_open_trampoline`.
unsafe extern "C" fn pnon_release_trampoline(ctx: *mut c_void) {
    // SAFETY: per the contract above.
    let this = unsafe { &*ctx.cast::<SepData>() };
    this.pnon_reset_if_open();
    this.pnon_drop_owner();
    this.pnon_open.store(false, Relaxed);
}

/// # Safety
/// As for `pnon_open_trampoline`.
unsafe extern "C" fn pnon_ioctl_trampoline(ctx: *mut c_void, cmd: c_uint, arg: c_ulong) -> c_long {
    // SAFETY: per the contract above.
    let this = unsafe { &*ctx.cast::<SepData>() };
    match this.pnon_ioctl(cmd, arg as usize) {
        Ok(()) => 0,
        Err(e) => e.to_errno() as c_long,
    }
}

/// # Safety
/// As for `pnon_open_trampoline`.
unsafe extern "C" fn pnon_ready_trampoline(_ctx: *mut c_void) -> c_int {
    0
}

#[cfg(CONFIG_APPLE_SEP_KUNIT_TEST)]
#[::kernel::macros::kunit_tests(apple_sep_pnon_dev)]
mod tests {
    use super::*;
    use crate::pnon::{rewrites_policy_record, USER_OPS};

    fn request(op: u32, len: usize) -> KVec<u8> {
        let mut r = KVec::from_elem(0u8, len, GFP_KERNEL).unwrap();
        r[0..4].copy_from_slice(&REQUEST_SIGNATURE.to_le_bytes());
        r[4..8].copy_from_slice(&op.to_le_bytes());
        r
    }

    #[test]
    fn only_the_listed_operations_pass() {
        for op in USER_OPS {
            assert_eq!(user_op(&request(op, HEADER_LEN)), Some(op));
        }
        // The remote nonce, the other commits and the policy updates never
        // pass.
        for op in [0x0c, 0x43, 0x06, 0x09, 0x4f, 0x53, 0x01, 0xffff_ffff] {
            assert_eq!(user_op(&request(op, HEADER_LEN)), None);
        }
        // Nor a short request or the wrong signature.
        assert_eq!(user_op(&request(0x0e, HEADER_LEN - 1)), None);
        let mut bad = request(0x0e, HEADER_LEN);
        bad[0] ^= 1;
        assert_eq!(user_op(&bad), None);
    }

    #[test]
    fn a_commit_is_the_bare_frame() {
        assert!(commit_frame_ok(&request(OP_COMMIT_LOCAL, TXN_REQUEST_LEN)));
        assert!(!commit_frame_ok(&request(
            OP_COMMIT_LOCAL,
            TXN_REQUEST_LEN + 1
        )));
        let mut with_ctx = request(OP_COMMIT_LOCAL, TXN_REQUEST_LEN);
        with_ctx[0x20] = 16;
        assert!(!commit_frame_ok(&with_ctx));
        let mut late = request(OP_COMMIT_LOCAL, TXN_REQUEST_LEN);
        late[TXN_REQUEST_LEN - 1] = 1;
        assert!(!commit_frame_ok(&late));
    }

    #[test]
    fn the_marker_is_taken_only_where_the_context_goes() {
        // A create (paired recovery or main) ends with tag 5 and the 16-byte context.
        for op in [OP_CREATE_PAIRED, OP_CREATE_MAIN] {
            let mut r = request(op, 0x100);
            let at = r.len() - 16;
            r[at - 2] = 0x85;
            r[at - 1] = 16;
            assert_eq!(marker_place(op, &r), Err(EINVAL));
            r[at..].copy_from_slice(&OWNER_MARKER);
            assert_eq!(marker_place(op, &r), Ok(at));
            // Anywhere else too (where the enclave might echo it): refused.
            r[0x40..0x50].copy_from_slice(&OWNER_MARKER);
            assert_eq!(marker_place(op, &r), Err(EINVAL));
        }
        // Not as the last field: refused.
        let mut r = request(OP_CHECK, 0x100);
        r[0x40..0x50].copy_from_slice(&OWNER_MARKER);
        assert_eq!(marker_place(OP_CHECK, &r), Err(EINVAL));
        // A re-sign has it after its length, after the policy slot.
        let mut r = request(OP_RESIGN, RESIGN_CONTEXT_AT + 2 + 0x100 + 6);
        r[RESIGN_CONTEXT_AT] = 16;
        r[RESIGN_CONTEXT_AT + 2..RESIGN_CONTEXT_AT + 18].copy_from_slice(&OWNER_MARKER);
        assert_eq!(marker_place(OP_RESIGN, &r), Ok(RESIGN_CONTEXT_AT + 2));
        r[RESIGN_CONTEXT_AT] = 15;
        assert_eq!(marker_place(OP_RESIGN, &r), Err(EINVAL));
        assert!(contains(&r, &OWNER_MARKER));
    }

    #[test]
    fn the_gate_keeps_the_nonce_to_the_owner() {
        let txn = request(OP_BEGIN_LOCAL, TXN_REQUEST_LEN);
        let reset = request(OP_RESET_LOCAL, TXN_REQUEST_LEN);
        let commit = request(OP_COMMIT_LOCAL, TXN_REQUEST_LEN);
        let read = request(0x0e, HEADER_LEN);
        let create = request(OP_CREATE_PAIRED, 0x100);
        let create_main = request(OP_CREATE_MAIN, 0x100);
        let none = State::default();
        let owner = State {
            owner: true,
            ..none
        };
        let open = State {
            txn: TxnState::Open,
            ..owner
        };
        let cleanup = State {
            txn: TxnState::Cleanup,
            ..owner
        };
        let signed = State {
            signed: true,
            ..open
        };
        // Reads need nothing; nothing passes while a request is unanswered.
        assert_eq!(gate(0x0e, &read, none), Ok(()));
        for st in [none, owner, open, cleanup, signed] {
            let stray = State { stray: true, ..st };
            for (op, r) in [
                (0x0e, &read),
                (OP_BEGIN_LOCAL, &txn),
                (OP_CREATE_MAIN, &create_main),
                (OP_COMMIT_LOCAL, &commit),
            ] {
                assert_eq!(gate(op, r, stray), Err(EBUSY));
            }
        }
        // Without the owner: no begin, reset, commit or owner operation.
        assert_eq!(gate(OP_BEGIN_LOCAL, &txn, none), Err(ENOKEY));
        assert_eq!(gate(OP_RESET_LOCAL, &reset, none), Err(ENOKEY));
        assert_eq!(gate(OP_COMMIT_LOCAL, &commit, none), Err(ENOKEY));
        assert_eq!(gate(OP_CREATE_PAIRED, &create, none), Err(ENOKEY));
        assert_eq!(gate(OP_CREATE_MAIN, &create_main, none), Err(ENOKEY));
        // With it: one transaction at a time; cleanup-pending blocks BEGIN but allows RESET.
        assert_eq!(gate(OP_BEGIN_LOCAL, &txn, owner), Ok(()));
        assert_eq!(gate(OP_BEGIN_LOCAL, &txn, open), Err(EBUSY));
        assert_eq!(gate(OP_BEGIN_LOCAL, &txn, cleanup), Err(EBUSY));
        assert_eq!(gate(OP_RESET_LOCAL, &reset, cleanup), Ok(()));
        // Main policy creation requires a confirmed-open nonce transaction.
        assert_eq!(gate(OP_CREATE_MAIN, &create_main, owner), Err(EPERM));
        assert_eq!(gate(OP_CREATE_MAIN, &create_main, cleanup), Err(EPERM));
        assert_eq!(gate(OP_CREATE_MAIN, &create_main, open), Ok(()));
        assert_eq!(gate(OP_CREATE_MAIN, &create_main, signed), Ok(()));
        // The commit needs a confirmed-open transaction and a signed policy in it.
        assert_eq!(gate(OP_COMMIT_LOCAL, &commit, owner), Err(EPERM));
        assert_eq!(gate(OP_COMMIT_LOCAL, &commit, cleanup), Err(EPERM));
        assert_eq!(
            gate(OP_COMMIT_LOCAL, &commit, State { signed: true, ..cleanup }),
            Err(EPERM)
        );
        assert_eq!(gate(OP_COMMIT_LOCAL, &commit, open), Err(EPERM));
        assert_eq!(gate(OP_COMMIT_LOCAL, &commit, signed), Ok(()));
        // Frames are checked first.
        assert_eq!(
            gate(OP_COMMIT_LOCAL, &request(OP_COMMIT_LOCAL, 0x125), signed),
            Err(EINVAL)
        );
        assert_eq!(gate(OP_BEGIN_LOCAL, &read, owner), Err(EINVAL));
    }

    #[test]
    fn timed_out_txn_ops_require_cleanup_not_dispatch() {
        let create_main = request(OP_CREATE_MAIN, 0x100);
        let commit = request(OP_COMMIT_LOCAL, TXN_REQUEST_LEN);
        let begin = request(OP_BEGIN_LOCAL, TXN_REQUEST_LEN);
        let reset = request(OP_RESET_LOCAL, TXN_REQUEST_LEN);

        // Timed-out BEGIN enters Cleanup (not Open), so once a late refusal is
        // drained OP_CREATE_MAIN and OP_COMMIT_LOCAL are refused while RESET is allowed.
        let (txn, signed) =
            next_txn_state(TxnState::Idle, false, OP_BEGIN_LOCAL, Outcome::NoReply);
        assert_eq!((txn, signed), (TxnState::Cleanup, false));
        let st = State {
            owner: true,
            txn,
            signed,
            stray: false,
        };
        assert_eq!(gate(OP_CREATE_MAIN, &create_main, st), Err(EPERM));
        assert_eq!(gate(OP_COMMIT_LOCAL, &commit, st), Err(EPERM));
        assert_eq!(gate(OP_BEGIN_LOCAL, &begin, st), Err(EBUSY));
        assert_eq!(gate(OP_RESET_LOCAL, &reset, st), Ok(()));
        // A paired/resign reply in Cleanup does not mark signed or promote to Open.
        assert_eq!(
            next_txn_state(txn, signed, OP_CREATE_PAIRED, Outcome::Reply { result: 0 }),
            (TxnState::Cleanup, false)
        );
        // Explicit RESET clears Cleanup back to Idle.
        assert_eq!(
            next_txn_state(txn, signed, OP_RESET_LOCAL, Outcome::Reply { result: 0 }),
            (TxnState::Idle, false)
        );

        // Timed-out RESET or COMMIT from a confirmed-open signed transaction
        // drops to Cleanup and clears signed, blocking OP_CREATE_MAIN/OP_COMMIT_LOCAL.
        for op in [OP_RESET_LOCAL, OP_COMMIT_LOCAL] {
            for outcome in [Outcome::NoReply, Outcome::Malformed] {
                let (txn, signed) = next_txn_state(TxnState::Open, true, op, outcome);
                assert_eq!((txn, signed), (TxnState::Cleanup, false));
                let st = State {
                    owner: true,
                    txn,
                    signed,
                    stray: false,
                };
                assert_eq!(gate(OP_CREATE_MAIN, &create_main, st), Err(EPERM));
                assert_eq!(gate(OP_COMMIT_LOCAL, &commit, st), Err(EPERM));
                assert_eq!(gate(OP_BEGIN_LOCAL, &begin, st), Err(EBUSY));
            }
        }

        // Confirmed BEGIN -> signed CREATE_MAIN -> confirmed COMMIT returns to Idle.
        let (txn, signed) = next_txn_state(
            TxnState::Idle,
            false,
            OP_BEGIN_LOCAL,
            Outcome::Reply { result: 0 },
        );
        assert_eq!((txn, signed), (TxnState::Open, false));
        let (txn, signed) = next_txn_state(
            txn,
            signed,
            OP_CREATE_MAIN,
            Outcome::Reply { result: 0 },
        );
        assert_eq!((txn, signed), (TxnState::Open, true));
        let (txn, signed) = next_txn_state(
            txn,
            signed,
            OP_COMMIT_LOCAL,
            Outcome::Reply { result: 0 },
        );
        assert_eq!((txn, signed), (TxnState::Idle, false));
    }

    #[test]
    fn the_rewriting_operations_are_the_window_ones() {
        for op in [
            OP_BEGIN_LOCAL,
            OP_RESET_LOCAL,
            OP_COMMIT_LOCAL,
            0x52,
            0x4e,
            0x13,
            0x50,
        ] {
            assert!(rewrites_policy_record(op));
        }
        for op in [
            0x0b,
            0x0d,
            0x0e,
            0x0f,
            0x10,
            OP_READ_OIC,
            0x2d,
            OP_READ_BOOTED_POLICY,
            0x3e,
            0x44,
            0x3d,
        ] {
            assert!(!rewrites_policy_record(op));
        }
        // Every operation that carries the owner context rewrites the record.
        for op in USER_OPS {
            assert!(!needs_owner(op) || rewrites_policy_record(op));
        }
    }

    #[test]
    fn oic_and_booted_policy_reads_are_read_only_header_queries() {
        let none = State::default();
        let stray = State {
            stray: true,
            ..none
        };
        for op in [OP_READ_OIC, OP_READ_BOOTED_POLICY] {
            assert!(!needs_owner(op));
            assert!(!rewrites_policy_record(op));

            let ok = request(op, HEADER_LEN);
            assert_eq!(user_op(&ok), Some(op));
            assert_eq!(gate(op, &ok, none), Ok(()));
            assert_eq!(gate(op, &ok, stray), Err(EBUSY));

            // Extra trailing bytes or nonzero reserved header words fail closed.
            let oversized = request(op, HEADER_LEN + 1);
            assert_eq!(gate(op, &oversized, none), Err(EINVAL));

            let mut dirty = request(op, HEADER_LEN);
            dirty[8] = 1;
            assert_eq!(gate(op, &dirty, none), Err(EINVAL));

            // Read-only queries never mutate nonce transaction state.
            for (cur, signed) in [
                (TxnState::Idle, false),
                (TxnState::Open, false),
                (TxnState::Open, true),
                (TxnState::Cleanup, false),
            ] {
                for outcome in [
                    Outcome::Reply { result: 0 },
                    Outcome::Refused(1),
                    Outcome::NoReply,
                    Outcome::Malformed,
                ] {
                    assert_eq!(next_txn_state(cur, signed, op, outcome), (cur, signed));
                }
            }
        }
    }
}
