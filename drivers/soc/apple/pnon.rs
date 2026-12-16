// SPDX-License-Identifier: GPL-2.0-only OR MIT
// Copyright 2026 Ryan Murray

//! The enclave's boot-policy endpoint (`pnon`).
//!
//! The service behind it keeps the LocalPolicy anti-replay state: the nonce
//! that the blessed LocalPolicy of the running OS is bound to stays inside the
//! enclave, and the service hands out its SHA-384 digest. That digest is the
//! enclave's own account of which LocalPolicy admitted this boot. It changes
//! only when the policy is replaced (from recoveryOS), so it lets the boot
//! chain report be checked against something no earlier boot stage can
//! write.
//!
//! The driver sends exactly one request: read the blessed LocalPolicy nonce
//! digest, once after the bring-up. Recorded on a J616s under macOS 27 (a
//! system daemon asks the same at every display power change):
//!
//! ```text
//! TX 0x0000_0020_0000_0215   endpoint 0x15, call tag 2, 32 request bytes out of line
//!    out of line: "hcPB" (request header), operation 0x0e, 24 zero bytes
//! RX 0x0000_0050_0000_0215   call tag 2, status 0, 80 reply bytes out of line
//!    out of line: "hrPB" (reply header), result 0, 24 zero bytes, 48-byte digest
//! ```
//!
//! The mailbox word carries no operation: `data` is the request length, and
//! in the reply `type` is the status and `data` the reply length. The digest
//! is read-only for root in `diag/local_policy_digest`. Beyond that, root can
//! send the requests in [`USER_OPS`] through `/dev/sep-pnon` (see
//! `pnon_dev`), which is how Linux creates the LocalPolicy of a new volume
//! group; any other operation is refused before it reaches the enclave. A
//! message the driver did not ask for is counted as unhandled.

use super::*;
use crate::proto::*;
use kernel::prelude::*;
use kernel::soc::apple::mailbox::Message;

pub(crate) const EP_PNON: u8 = 0x15;

/// The name in the endpoint's discovery descriptor (upper half of `msg0`).
pub(crate) const PNON_NAME: u32 = u32::from_be_bytes(*b"pnon");

/// One enclave page.
pub(crate) const SEP_PAGE: usize = 0x4000;

/// The endpoint's buffer limits from its discovery configuration word, in
/// enclave pages. Byte for byte from the top: the least the host-to-enclave
/// buffer may be, the least the enclave-to-host buffer may be, then the most
/// each may be. `sks` advertises 2/1/2/1 and the driver registers two pages
/// out and one back for it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Layout {
    pub(crate) send_min: u8,
    pub(crate) receive_min: u8,
    pub(crate) send_max: u8,
    pub(crate) receive_max: u8,
}

impl Layout {
    pub(crate) const fn from_word(word: u32) -> Layout {
        Layout {
            send_min: (word >> 24) as u8,
            receive_min: (word >> 16) as u8,
            send_max: (word >> 8) as u8,
            receive_max: word as u8,
        }
    }
}

/// The layout the endpoint advertises on M4 Pro: five to seven pages each
/// way. The driver talks to the endpoint only when it advertises this one.
/// M1 Pro, M2 and A18 Pro advertise two to four pages; the A18 Pro answers
/// the recorded request there with a one-byte reply and writes nothing, so
/// those SEPs speak another version of the service and are left alone.
pub(crate) const LAYOUT_7: Layout = Layout {
    send_min: 5,
    receive_min: 5,
    send_max: 7,
    receive_max: 7,
};

/// The buffer sizes registered for the known layout: the largest send
/// buffer and the smallest receive buffer it allows, which is what macOS
/// registers on the M4 Pro (seven pages out, five back).
pub(crate) fn ool_sizes(word: u32) -> Option<(usize, usize)> {
    let layout = Layout::from_word(word);
    if layout != LAYOUT_7 {
        return None;
    }
    Some((
        usize::from(layout.send_max) * SEP_PAGE,
        usize::from(layout.receive_min) * SEP_PAGE,
    ))
}

/// What the driver allocates each way: the largest size [`ool_sizes`]
/// can return.
pub(crate) const OOL_SIZE_PNON: usize = 7 * SEP_PAGE;

/// The call tag the host uses; the reply carries it back.
pub(crate) const CALL_TAG: u8 = 0x02;

/// Request and reply header signatures, as they travel: the ASCII bytes
/// "hcPB" and "hrPB" read as little-endian words.
pub(crate) const REQUEST_SIGNATURE: u32 = u32::from_le_bytes(*b"hcPB");
pub(crate) const REPLY_SIGNATURE: u32 = u32::from_le_bytes(*b"hrPB");

/// The operation that reads the blessed LocalPolicy nonce digest.
pub(crate) const OP_READ_BLESSED_DIGEST: u32 = 0x0e;

/// Request and reply headers: signature, operation (request) or result
/// (reply), then 24 reserved bytes.
pub(crate) const HEADER_LEN: usize = 32;
pub(crate) const DIGEST_LEN: usize = 48;
pub(crate) const DIGEST_REPLY_LEN: usize = HEADER_LEN + DIGEST_LEN;
static_assert!(HEADER_LEN <= 2 * SEP_PAGE && DIGEST_REPLY_LEN <= 2 * SEP_PAGE);

/// How long the enclave gets to answer. It answered within 0.2 ms in the
/// recording.
pub(crate) const PNON_TIMEOUT_MS: u32 = 2000;

/// How long a request that rewrites the policy record gets: each rewrite is
/// a saved previous value plus a flushed xART write on the host. The
/// keystore's 6 s floor, plus 30 s for a host stall: an answer within that
/// is the request's own, and a slow commit simply finishes inside its
/// window.
pub(crate) const PNON_REWRITE_TIMEOUT_MS: u32 = 36_000;

/// The request word for `len` out-of-line bytes.
pub(crate) const fn request_message(len: u32) -> Message {
    Message {
        msg0: (EP_PNON as u64)
            | ((CALL_TAG as u64) << MSG_TAG_SHIFT)
            | ((len as u64) << MSG_DATA_SHIFT),
        msg1: 0,
    }
}

// The request word in the recording.
static_assert!(request_message(HEADER_LEN as u32).msg0 == 0x0000_0020_0000_0215);

/// The out-of-line bytes of a digest read: the header alone.
pub(crate) fn digest_request() -> [u8; HEADER_LEN] {
    let mut out = [0u8; HEADER_LEN];
    out[0..4].copy_from_slice(&REQUEST_SIGNATURE.to_le_bytes());
    out[4..8].copy_from_slice(&OP_READ_BLESSED_DIGEST.to_le_bytes());
    out
}

/// What a reply word says, before its out-of-line bytes are looked at.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Arrival {
    /// The answer to a call: its status and how many bytes it wrote.
    Reply { status: u8, len: u32 },
    /// Anything else.
    Other,
}

pub(crate) fn classify(msg: &Message) -> Arrival {
    let f = decode(msg);
    if f.ep != EP_PNON || f.tag != CALL_TAG || f.param != 0 {
        return Arrival::Other;
    }
    Arrival::Reply {
        status: f.ty,
        len: f.data_lo,
    }
}

/// The result of one digest read.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Outcome {
    /// The service answered with this digest.
    Digest([u8; DIGEST_LEN]),
    /// The enclave answered with this nonzero status (mailbox or header).
    Refused(u32),
    /// The answer was not the one asked for, or its header did not check out.
    Malformed,
    /// No answer within [`PNON_TIMEOUT_MS`].
    NoReply,
    /// A whole reply was kept for the caller (see [`check_full`]); this is
    /// the service's result word from its header.
    Reply { result: u32 },
}

/// The operations root may send through `/dev/sep-pnon`: the nonce, OIC, and
/// booted-LocalPolicy reads, the pairing check, a local-policy nonce
/// transaction (begin, reset; the commit is checked on its own, see
/// [`commit_frame_ok`]), creating the paired recovery and main LocalPolicies
/// of a new volume group, re-signing an existing policy under the proposed
/// nonce, the policy check before a commit, and a named digest of a policy.
pub(crate) const USER_OPS: [u32; 18] = [
    0x0b,
    0x0d,
    0x0e,
    0x0f,
    0x10,
    OP_READ_OIC,
    0x2d,
    OP_READ_BOOTED_POLICY,
    0x3e, // nonce, OIC, booted LocalPolicy, and state reads
    0x44, // is this recovery policy paired to this main policy
    OP_BEGIN_LOCAL,
    OP_RESET_LOCAL,
    0x52, // create the paired recovery policy of a volume group
    0x4e, // create the main LocalPolicy of a volume group
    0x13, // re-sign one policy under the proposed local nonce
    0x50, // check a policy against its manifest
    0x3d, // a named digest of a policy
    OP_COMMIT_LOCAL,
];
pub(crate) const OP_BEGIN_LOCAL: u32 = 0x02;
pub(crate) const OP_COMMIT_LOCAL: u32 = 0x03;
pub(crate) const OP_RESET_LOCAL: u32 = 0x04;
/// Read-only query returning the enclave's Owner Identity Certificate chain.
pub(crate) const OP_READ_OIC: u32 = 0x26;
/// Read-only query returning the booted LocalPolicy IM4M.
pub(crate) const OP_READ_BOOTED_POLICY: u32 = 0x36;
/// The fixed frame of the transaction operations: the header, a 16-bit
/// owner-context length and room for the context.
pub(crate) const TXN_REQUEST_LEN: usize = 0x124;

/// The operations during which the enclave rewrites its policy record on
/// the xART volume: the transaction steps and the policy creates and
/// re-signs.
pub(crate) const fn rewrites_policy_record(op: u32) -> bool {
    matches!(
        op,
        OP_BEGIN_LOCAL | OP_COMMIT_LOCAL | OP_RESET_LOCAL | 0x52 | 0x4e | 0x13 | 0x50
    )
}

/// The operation of a request from userspace, if it is one root may send.
pub(crate) fn user_op(req: &[u8]) -> Option<u32> {
    if req.len() < HEADER_LEN || req.len() > OOL_SIZE_PNON {
        return None;
    }
    let word = |at: usize| u32::from_le_bytes([req[at], req[at + 1], req[at + 2], req[at + 3]]);
    if word(0) != REQUEST_SIGNATURE {
        return None;
    }
    let op = word(4);
    USER_OPS.contains(&op).then_some(op)
}

/// A commit is the exact transaction frame with no owner context: it carries
/// nothing but the operation.
pub(crate) fn commit_frame_ok(req: &[u8]) -> bool {
    req.len() == TXN_REQUEST_LEN && req[8..].iter().all(|&b| b == 0)
}

/// A header-only read query carries nothing beyond the signature and operation.
pub(crate) fn header_only_ok(req: &[u8]) -> bool {
    req.len() == HEADER_LEN && req[8..].iter().all(|&b| b == 0)
}

/// Checks a reply kept whole: `status` and `len` from the mailbox word,
/// `bytes` the `len` bytes the enclave wrote.
pub(crate) fn check_full(status: u8, len: u32, bytes: &[u8]) -> Outcome {
    if status != 0 {
        return Outcome::Refused(u32::from(status));
    }
    let len = len as usize;
    if len < HEADER_LEN || bytes.len() != len {
        return Outcome::Malformed;
    }
    let word =
        |at: usize| u32::from_le_bytes([bytes[at], bytes[at + 1], bytes[at + 2], bytes[at + 3]]);
    if word(0) != REPLY_SIGNATURE {
        return Outcome::Malformed;
    }
    Outcome::Reply { result: word(4) }
}

/// Checks a digest reply: `status` and `len` from the mailbox word, `bytes`
/// the first [`DIGEST_REPLY_LEN`] bytes of the receive buffer.
pub(crate) fn check_reply(status: u8, len: u32, bytes: &[u8]) -> Outcome {
    if status != 0 {
        return Outcome::Refused(u32::from(status));
    }
    let len = len as usize;
    if len < HEADER_LEN || bytes.len() < HEADER_LEN || bytes.len() < len.min(DIGEST_REPLY_LEN) {
        return Outcome::Malformed;
    }
    let word =
        |at: usize| u32::from_le_bytes([bytes[at], bytes[at + 1], bytes[at + 2], bytes[at + 3]]);
    if word(0) != REPLY_SIGNATURE {
        return Outcome::Malformed;
    }
    // A refusal can come back as a header alone.
    let result = word(4);
    if result != 0 {
        return Outcome::Refused(result);
    }
    if len != DIGEST_REPLY_LEN || bytes.len() < DIGEST_REPLY_LEN {
        return Outcome::Malformed;
    }
    let mut digest = [0u8; DIGEST_LEN];
    digest.copy_from_slice(&bytes[HEADER_LEN..DIGEST_REPLY_LEN]);
    Outcome::Digest(digest)
}

/// The single exchange the endpoint can have in flight.
pub(crate) struct Exchange {
    waiting: bool,
    generation: u64,
    outcome: Option<Outcome>,
    /// The caller wants the whole reply, kept in `reply`.
    full: bool,
    reply: KVec<u8>,
    /// A request went unanswered and may still be answered. The reply
    /// header carries no operation, so until its answer comes no other
    /// request is sent: a late answer would be taken as that one's.
    stray: bool,
}

impl Exchange {
    pub(crate) fn new() -> Exchange {
        Exchange {
            waiting: false,
            generation: 0,
            outcome: None,
            full: false,
            reply: KVec::new(),
            stray: false,
        }
    }

    /// Gives up waiting on the exchange. Its answer may still come, and no
    /// other exchange starts until it does: if the enclave never answers,
    /// the endpoint stays closed until the driver is bound again.
    pub(crate) fn abandon(&mut self) {
        self.end();
        self.stray = true;
    }

    /// Whether an abandoned exchange may still be answered.
    pub(crate) fn stray_pending(&self) -> bool {
        self.stray
    }

    /// Takes a late answer to the abandoned exchange: `true` if one was
    /// pending, and it no longer is.
    pub(crate) fn drain_stray(&mut self) -> bool {
        core::mem::replace(&mut self.stray, false)
    }

    /// Starts an exchange; returns its number. With `full`, the answer's
    /// whole reply is kept for [`Exchange::take_reply`].
    pub(crate) fn begin(&mut self, full: bool) -> u64 {
        self.generation = self.generation.wrapping_add(1);
        self.waiting = true;
        self.outcome = None;
        self.full = full;
        self.reply = KVec::new();
        self.generation
    }

    /// Whether the exchange waiting now wants its whole reply.
    pub(crate) fn wants_full(&self) -> bool {
        self.full
    }

    /// Records the whole reply of exchange `generation` together with its
    /// outcome. `false` as for [`Exchange::answer`].
    pub(crate) fn answer_full(
        &mut self,
        generation: u64,
        outcome: Outcome,
        reply: KVec<u8>,
    ) -> bool {
        if !self.answer(generation, outcome) {
            return false;
        }
        self.reply = reply;
        true
    }

    /// The whole reply of the last exchange, once.
    pub(crate) fn take_reply(&mut self) -> KVec<u8> {
        core::mem::replace(&mut self.reply, KVec::new())
    }

    /// The exchange a message arriving now can answer, if one is waiting.
    pub(crate) fn current(&self) -> Option<u64> {
        if self.waiting {
            Some(self.generation)
        } else {
            None
        }
    }

    /// Records the answer to exchange `generation`. `false` if it is not the
    /// one waiting: it timed out, or an answer was already taken.
    pub(crate) fn answer(&mut self, generation: u64, outcome: Outcome) -> bool {
        if !self.waiting || generation != self.generation || self.outcome.is_some() {
            return false;
        }
        self.outcome = Some(outcome);
        true
    }

    pub(crate) fn take(&mut self) -> Option<Outcome> {
        let outcome = self.outcome.take();
        if outcome.is_some() {
            self.waiting = false;
        }
        outcome
    }

    pub(crate) fn end(&mut self) {
        self.waiting = false;
        self.outcome = None;
    }
}

impl SepData {
    /// The buffer sizes for the endpoint, if the enclave offers it as the
    /// driver knows it.
    fn pnon_offered(&self) -> Option<(usize, usize)> {
        if !self.endpoint_present(EP_PNON) || !self.pnon_named.load(Relaxed) {
            return None;
        }
        ool_sizes(self.pnon_layout.load(Relaxed))
    }

    /// Records the discovery messages of the endpoint.
    pub(crate) fn pnon_discovered(&self, f: &Fields) {
        if f.param != EP_PNON {
            return;
        }
        match f.ty {
            DISCOVER_TYPE_DESCRIPTOR => self.pnon_named.store(f.data_lo == PNON_NAME, Relaxed),
            DISCOVER_TYPE_CONFIG => self.pnon_layout.store(f.data_lo, Relaxed),
            _ => {}
        }
    }

    /// Queues the digest read, once after the bring-up. Runs on a freezable
    /// queue, so a suspend waits for an exchange in flight.
    pub(crate) fn queue_pnon_digest(this: Arc<SepData>) {
        if this.shutting_down.load(Relaxed) {
            return;
        }
        let _ = workqueue::system_freezable().enqueue::<Arc<SepData>, PNON_WORK_ID>(this);
    }

    pub(crate) fn run_pnon_digest(&self) {
        if self.shutting_down.load(Relaxed) {
            return;
        }
        // Once per probe: the digest changes only when the policy is
        // replaced, which needs a reboot.
        if self.pnon_done.load(Relaxed) {
            return;
        }
        let Some(sizes) = self.pnon_offered() else {
            if self.endpoint_present(EP_PNON) {
                dev_dbg!(
                    self.dev,
                    "pnon: the endpoint advertises layout {:#010x}; left alone\n",
                    self.pnon_layout.load(Relaxed)
                );
            }
            self.pnon_done.store(true, Relaxed);
            diag::pnon(diag::Pnon::Absent, None);
            return;
        };
        let registered = self
            .size_ool(&self.ool_pnon, sizes)
            .and_then(|()| self.register_ool(&self.ool_pnon));
        if let Err(e) = registered {
            dev_err_ratelimited!(
                self.dev,
                "pnon: out-of-line buffer registration failed ({:?})\n",
                e
            );
            self.pnon_done.store(true, Relaxed);
            diag::pnon(diag::Pnon::Failed, None);
            return;
        }
        self.pnon_done.store(true, Relaxed);
        match self.pnon_read_digest() {
            Ok(Outcome::Digest(digest)) => {
                diag::pnon(diag::Pnon::Read, Some(&digest));
                dev_dbg!(self.dev, "pnon: read the LocalPolicy nonce digest\n");
            }
            Ok(outcome) => {
                diag::pnon(diag::Pnon::Failed, None);
                dev_warn_ratelimited!(
                    self.dev,
                    "pnon: the boot-policy service did not return the digest ({:?})\n",
                    outcome
                );
            }
            Err(e) => {
                diag::pnon(diag::Pnon::Failed, None);
                dev_dbg!(self.dev, "pnon: digest read not sent ({:?})\n", e);
            }
        }
    }

    fn pnon_read_digest(&self) -> Result<Outcome> {
        self.pnon_call(&digest_request(), false)
            .map(|(outcome, _)| outcome)
    }

    /// Sends one request and waits for its answer. With `full`, a reply that
    /// checks out is [`Outcome::Reply`] and comes back with its bytes;
    /// without, the reply must be a digest.
    ///
    /// One request at a time: the endpoint has one reply buffer. After a
    /// request goes unanswered, none is sent (EBUSY) until its late answer
    /// has arrived; if it never does, until the driver is bound again.
    ///
    /// A request that makes the enclave rewrite its policy record (see
    /// [`rewrites_policy_record`]) waits [`PNON_REWRITE_TIMEOUT_MS`] and, for
    /// all of it, holds the keystore's exchange lock and the xART guard's
    /// boot-policy window, so a slow request finishes inside its own window
    /// and no keystore request runs in it.
    pub(crate) fn pnon_call(&self, req: &[u8], full: bool) -> Result<(Outcome, KVec<u8>)> {
        if req.len() < HEADER_LEN || req.len() > OOL_SIZE_PNON {
            return Err(EINVAL);
        }
        let op = u32::from_le_bytes([req[4], req[5], req[6], req[7]]);
        let rewrites = full && rewrites_policy_record(op);
        let _one = self.pnon_serial.lock();
        if !self.ool_registered(&self.ool_pnon) {
            return Err(ENODEV);
        }
        if self.pnon_rx.lock().stray_pending() {
            return Err(EBUSY);
        }
        let timeout_ms = if rewrites {
            PNON_REWRITE_TIMEOUT_MS
        } else {
            PNON_TIMEOUT_MS
        };
        let _keystore = rewrites.then(|| self.sks_exchange_lock.lock());
        let _window = rewrites.then(|| crate::xart_guard::BootPolicyWindow::open(timeout_ms));
        self.pnon_rx.lock().begin(full);
        // The last answer must not be taken for this one's.
        self.ool_repoison(&self.ool_pnon, 0, OOL_SIZE_PNON);
        let sent = self
            .ool_write(&self.ool_pnon, 0, req)
            .and_then(|()| self.send(request_message(req.len() as u32)));
        if let Err(e) = sent {
            self.pnon_rx.lock().end();
            return Err(e);
        }

        let mut remaining = time::msecs_to_jiffies(timeout_ms);
        let mut guard = self.pnon_rx.lock();
        loop {
            if self.shutting_down.load(Relaxed) {
                guard.end();
                return Err(ENODEV);
            }
            if let Some(outcome) = guard.take() {
                return Ok((outcome, guard.take_reply()));
            }
            if remaining == 0 {
                guard.abandon();
                return Ok((Outcome::NoReply, KVec::new()));
            }
            // Uninterruptible, as the other reply waits.
            match self.pnon_wq.wait_timeout(&mut guard, remaining) {
                CondVarTimeoutResult::Woken { jiffies } => remaining = jiffies,
                CondVarTimeoutResult::Signal { .. } => remaining = 0,
                CondVarTimeoutResult::Timeout => remaining = 0,
            }
        }
    }

    pub(crate) fn on_pnon(&self, msg: Message) {
        let Arrival::Reply { status, len } = classify(&msg) else {
            self.pnon_unexpected(&msg);
            return;
        };
        // Sampled before the buffer is read: an exchange that times out
        // meanwhile and is followed by another must not take this answer.
        let (generation, full) = {
            let mut rx = self.pnon_rx.lock();
            let Some(generation) = rx.current() else {
                // The late answer to a request given up on: nothing waits
                // for it, and the endpoint may take requests again.
                let late = rx.drain_stray();
                drop(rx);
                if late {
                    self.ool_repoison(&self.ool_pnon, 0, OOL_SIZE_PNON);
                    dev_dbg!(
                        self.dev,
                        "pnon: a late answer arrived (status {}, {} bytes)\n",
                        status,
                        len
                    );
                } else {
                    self.pnon_unexpected(&msg);
                }
                return;
            };
            (generation, rx.wants_full())
        };
        if full {
            self.on_pnon_full(generation, status, len);
            return;
        }
        let outcome = if status != 0 {
            check_reply(status, len, &[])
        } else if !(HEADER_LEN..=DIGEST_REPLY_LEN).contains(&(len as usize))
            || !self.ool_await_written(&self.ool_pnon, 0, len as usize)
        {
            Outcome::Malformed
        } else {
            match self.ool_read(&self.ool_pnon, 0, len as usize) {
                Ok(bytes) => check_reply(status, len, &bytes),
                Err(_) => Outcome::Malformed,
            }
        };
        if outcome == Outcome::Malformed {
            self.pnon_malformed(&msg);
        }
        self.ool_repoison(&self.ool_pnon, 0, DIGEST_REPLY_LEN);
        if self.pnon_rx.lock().answer(generation, outcome) {
            self.pnon_wq.notify_all();
        }
    }

    /// The size of the receive buffer registered for the endpoint: the
    /// longest reply it can deliver.
    pub(crate) fn pnon_receive_len(&self) -> usize {
        self.pnon_offered().map_or(0, |(_, receive)| receive)
    }

    /// Keeps the whole reply of a request from `/dev/sep-pnon`.
    fn on_pnon_full(&self, generation: u64, status: u8, len: u32) {
        let mut bytes = KVec::new();
        let outcome = if status != 0 {
            check_full(status, len, &[])
        } else if !(HEADER_LEN..=self.pnon_receive_len()).contains(&(len as usize))
            || !self.ool_await_written(&self.ool_pnon, 0, len as usize)
        {
            Outcome::Malformed
        } else {
            match self.ool_read(&self.ool_pnon, 0, len as usize) {
                Ok(b) => {
                    bytes = b;
                    check_full(status, len, &bytes)
                }
                Err(_) => Outcome::Malformed,
            }
        };
        if !matches!(outcome, Outcome::Reply { .. }) {
            bytes = KVec::new();
        }
        self.ool_repoison(&self.ool_pnon, 0, OOL_SIZE_PNON);
        if self.pnon_rx.lock().answer_full(generation, outcome, bytes) {
            self.pnon_wq.notify_all();
        }
    }

    /// Says what a reply that did not check out looked like: its word, the
    /// reply header (signature and result, never the digest) and where the
    /// enclave's bytes start in the receive buffer.
    fn pnon_malformed(&self, msg: &Message) {
        let mut header = [0u8; 8];
        let sampled = self.ool_peek(&self.ool_pnon, 0, &mut header);
        let mut first = None;
        let mut chunk = [0u8; 64];
        let mut at = 0;
        while first.is_none() && at + chunk.len() <= 2 * SEP_PAGE {
            if !self.ool_peek(&self.ool_pnon, at, &mut chunk) {
                break;
            }
            first = chunk
                .iter()
                .position(|&b| b != OOL_POISON_OUTBOUND)
                .map(|i| at + i);
            at += chunk.len();
        }
        dev_info_ratelimited!(
            self.dev,
            "pnon: reply msg0 {:#018x}, header {:02x?} (sampled {}), first enclave byte at {:?}\n",
            msg.msg0,
            header,
            sampled,
            first
        );
    }

    fn pnon_unexpected(&self, msg: &Message) {
        if diag::unhandled() <= UNHANDLED_LOG_LIMIT {
            dev_info_ratelimited!(
                self.dev,
                "pnon: unexpected message (msg0 {:#018x})\n",
                msg.msg0
            );
        }
    }
}

#[cfg(CONFIG_APPLE_SEP_KUNIT_TEST)]
#[::kernel::macros::kunit_tests(apple_sep_pnon)]
mod tests {
    use super::*;

    // Recorded on a J616s under macOS 27.0 (lane SEPENDPTS, 11-13): the
    // mailbox words of a blessed-digest read and the request header the host
    // put in the send buffer.
    const TRACE_TX: u64 = 0x0000_0020_0000_0215;
    const TRACE_RX: u64 = 0x0000_0050_0000_0215;
    const TRACE_REQUEST: [u8; HEADER_LEN] = [
        0x68, 0x63, 0x50, 0x42, 0x0e, 0x00, 0x00, 0x00, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    ];
    // The reply header the enclave wrote (the digest itself is not kept).
    const TRACE_REPLY_HEADER: [u8; 8] = [0x68, 0x72, 0x50, 0x42, 0x00, 0x00, 0x00, 0x00];
    // The endpoint's discovery messages in our Linux boot logs: M1 Pro, M2
    // and A18 Pro, then M4 Pro.
    const DISCOVER_NAME: u64 = 0x706e_6f6e_1500_00fd;
    const DISCOVER_LAYOUT_4: u64 = 0x0202_0404_1501_00fd;
    const DISCOVER_LAYOUT_7: u64 = 0x0505_0707_1501_00fd;
    // sks, whose sizes the driver registers already.
    const SKS_LAYOUT: u32 = 0x0201_0201;

    fn reply(digest_byte: u8) -> [u8; DIGEST_REPLY_LEN] {
        let mut r = [0u8; DIGEST_REPLY_LEN];
        r[..8].copy_from_slice(&TRACE_REPLY_HEADER);
        r[HEADER_LEN..].fill(digest_byte);
        r
    }

    #[test]
    fn the_request_matches_the_recording() {
        let msg = request_message(HEADER_LEN as u32);
        assert_eq!(msg.msg0, TRACE_TX);
        assert_eq!(msg.msg1, 0);
        assert_eq!(digest_request(), TRACE_REQUEST);
    }

    #[test]
    fn the_recorded_answer_is_a_digest() {
        let arrival = classify(&Message {
            msg0: TRACE_RX,
            msg1: 0,
        });
        assert_eq!(
            arrival,
            Arrival::Reply {
                status: 0,
                len: DIGEST_REPLY_LEN as u32
            }
        );
        assert_eq!(
            check_reply(0, DIGEST_REPLY_LEN as u32, &reply(0xab)),
            Outcome::Digest([0xab; DIGEST_LEN])
        );
    }

    #[test]
    fn refusals_and_bad_answers_are_not_digests() {
        assert_eq!(check_reply(3, 0, &[]), Outcome::Refused(3));
        let mut r = reply(1);
        r[4] = 7;
        assert_eq!(
            check_reply(0, DIGEST_REPLY_LEN as u32, &r),
            Outcome::Refused(7)
        );
        let mut r = reply(1);
        r[0] = b'x';
        assert_eq!(
            check_reply(0, DIGEST_REPLY_LEN as u32, &r),
            Outcome::Malformed
        );
        // The request header back is not a reply header.
        let mut r = reply(1);
        r[..HEADER_LEN].copy_from_slice(&TRACE_REQUEST);
        assert_eq!(
            check_reply(0, DIGEST_REPLY_LEN as u32, &r),
            Outcome::Malformed
        );
        // A refusal that comes back as a header alone.
        let mut r = reply(1);
        r[4] = 9;
        assert_eq!(
            check_reply(0, HEADER_LEN as u32, &r[..HEADER_LEN]),
            Outcome::Refused(9)
        );
        // A header alone that says success carries no digest.
        assert_eq!(
            check_reply(0, HEADER_LEN as u32, &reply(1)[..HEADER_LEN]),
            Outcome::Malformed
        );
        // The pairing-status reply length.
        assert_eq!(check_reply(0, 0x24, &reply(1)), Outcome::Malformed);
        assert_eq!(
            check_reply(0, DIGEST_REPLY_LEN as u32, &reply(1)[..40]),
            Outcome::Malformed
        );
    }

    #[test]
    fn other_words_are_not_replies() {
        // Another endpoint, another tag, a nonzero param.
        for w in [
            0x0000_0050_0000_0218u64,
            0x0000_0050_0000_0115,
            0x0000_0050_0100_0215,
        ] {
            assert_eq!(classify(&Message { msg0: w, msg1: 0 }), Arrival::Other);
        }
    }

    #[test]
    fn the_discovery_words_name_the_endpoint_and_its_layout() {
        let name = decode(&Message {
            msg0: DISCOVER_NAME,
            msg1: 0,
        });
        assert_eq!(name.ep, EP_DISCOVER);
        assert_eq!(name.param, EP_PNON);
        assert_eq!(name.ty, DISCOVER_TYPE_DESCRIPTOR);
        assert_eq!(name.data_lo, PNON_NAME);
        let f = decode(&Message {
            msg0: DISCOVER_LAYOUT_7,
            msg1: 0,
        });
        assert_eq!(f.param, EP_PNON);
        assert_eq!(f.ty, DISCOVER_TYPE_CONFIG);
        assert_eq!(ool_sizes(f.data_lo), Some((0x1c000, 0x14000)));
        assert_eq!(OOL_SIZE_PNON, 0x1c000);
        // The two-to-four-page layout of M1 Pro, M2 and A18 Pro is left alone.
        let f = decode(&Message {
            msg0: DISCOVER_LAYOUT_4,
            msg1: 0,
        });
        assert_eq!(f.param, EP_PNON);
        assert_eq!(ool_sizes(f.data_lo), None);
    }

    #[test]
    fn the_layout_bytes_read_as_the_sks_sizes() {
        let l = Layout::from_word(SKS_LAYOUT);
        assert_eq!(usize::from(l.send_max) * SEP_PAGE, 0x8000);
        assert_eq!(usize::from(l.receive_min) * SEP_PAGE, 0x4000);
        // An unknown layout is left alone.
        assert_eq!(ool_sizes(SKS_LAYOUT), None);
        assert_eq!(ool_sizes(0x0202_0202), None);
    }

    #[test]
    fn a_late_answer_does_not_complete_a_later_exchange() {
        let mut x = Exchange::new();
        let first = x.begin(false);
        x.end();
        let second = x.begin(false);
        assert!(!x.answer(first, Outcome::Digest([1; DIGEST_LEN])));
        assert!(x.answer(second, Outcome::NoReply));
        assert!(!x.answer(second, Outcome::Malformed));
        assert_eq!(x.take(), Some(Outcome::NoReply));
        assert_eq!(x.current(), None);
    }

    #[test]
    fn an_abandoned_exchange_holds_the_endpoint_until_answered() {
        let mut x = Exchange::new();
        let _ = x.begin(true);
        x.abandon();
        // Nothing is waiting, so a late answer cannot complete anything...
        assert_eq!(x.current(), None);
        // ...and the endpoint is held until it comes, however long that is.
        assert!(x.stray_pending());
        assert!(x.stray_pending());
        assert!(x.drain_stray());
        assert!(!x.stray_pending());
        assert!(!x.drain_stray());
    }

    #[test]
    fn a_full_reply_is_checked_and_kept_whole() {
        let mut r = [0u8; HEADER_LEN + 4];
        r[0..4].copy_from_slice(&REPLY_SIGNATURE.to_le_bytes());
        r[4] = 11;
        assert_eq!(
            check_full(0, r.len() as u32, &r),
            Outcome::Reply { result: 11 }
        );
        assert_eq!(check_full(5, 0, &[]), Outcome::Refused(5));
        assert_eq!(check_full(0, r.len() as u32 + 1, &r), Outcome::Malformed);
        assert_eq!(check_full(0, 8, &r[..8]), Outcome::Malformed);
        r[0] ^= 1;
        assert_eq!(check_full(0, r.len() as u32, &r), Outcome::Malformed);
    }
}
