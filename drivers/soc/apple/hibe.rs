// SPDX-License-Identifier: GPL-2.0-only OR MIT
// Copyright 2026 Ryan Murray

//! The enclave's hibernation endpoint (`hibe`).
//!
//! The service behind it protects a hibernation image: before the image is
//! committed it hands the host a wrapped image key and a resume
//! authorisation, and on the cold boot that resumes the image it takes the
//! authorisation back and decides whether the resume may go on. That gives
//! the saved memory image the enclave's protection against disclosure,
//! modification and replay. Ordinary suspend never uses it: macOS sends
//! nothing on the endpoint at boot, at idle, at display sleep or across
//! system sleep (our 11-12 traces on a J616s under macOS 27 agree).
//!
//! Linux writes no hibernation image on these machines, so the driver does
//! what macOS does at boot and nothing more: it checks that the enclave
//! offers the endpoint with the layout it knows (one page each way) and
//! reports it in `diag/hibe`. No request is sent and no buffer is
//! registered. The two exchanges a hibernation writer would need are typed
//! below by their fixed layouts; they are not sent until such a writer exists
//! and their mailbox words come from our own recording of a hibernation. A
//! message on the endpoint is counted as unhandled.

use super::*;
use crate::proto::*;
use kernel::prelude::*;
use kernel::soc::apple::mailbox::Message;

pub(crate) const EP_HIBE: u8 = 0x14;

/// The name in the endpoint's discovery descriptor (upper half of `msg0`).
pub(crate) const HIBE_NAME: u32 = u32::from_be_bytes(*b"hibe");

/// The buffer layout the endpoint advertises in its discovery configuration
/// word on every SEP we have booted (M1 Pro, M2, M4 Pro, A18 Pro): one page
/// each way.
pub(crate) const HIBE_LAYOUT: u32 = 0x0101_0101;

/// Sizes of the opaque objects the service hands out and takes back. The
/// host never interprets them: neither is a plain key.
pub(crate) const WRAPPED_KEY_LEN: usize = 64;
pub(crate) const RESUME_AUTH_LEN: usize = 64;

/// The prepare reply: the wrapped image key, a boot word for the image
/// metadata, then the resume authorisation, at fixed offsets.
pub(crate) const PREPARE_REPLY_LEN: usize = WRAPPED_KEY_LEN + 4 + RESUME_AUTH_LEN;
static_assert!(PREPARE_REPLY_LEN <= 0x4000 && RESUME_AUTH_LEN <= 0x4000);

/// What the service gives a hibernation writer before the image is committed.
/// Kept by the writer until the resume, then cleared.
#[allow(dead_code)]
pub(crate) struct Prepared {
    pub(crate) wrapped_image_key: [u8; WRAPPED_KEY_LEN],
    pub(crate) boot_word: u32,
    pub(crate) resume_authorization: [u8; RESUME_AUTH_LEN],
}

impl Prepared {
    /// Scrubs the wrapped key and resume authorisation in place so sensitive
    /// material does not outlive a hibernation attempt or abort.
    #[allow(dead_code)]
    pub(crate) fn wipe(&mut self) {
        image::wipe(&mut self.wrapped_image_key);
        // SAFETY: `boot_word` is uniquely borrowed and valid.
        unsafe { core::ptr::write_volatile(&mut self.boot_word, 0) };
        image::wipe(&mut self.resume_authorization);
    }
}

impl Drop for Prepared {
    fn drop(&mut self) {
        self.wipe();
    }
}

/// Splits a prepare reply at its fixed boundaries. `None` unless `bytes` is
/// exactly one reply long: the layout has no length field to trust.
pub(crate) fn split_prepare_reply(bytes: &[u8]) -> Option<Prepared> {
    if bytes.len() != PREPARE_REPLY_LEN {
        return None;
    }
    let mut wrapped_image_key = [0u8; WRAPPED_KEY_LEN];
    wrapped_image_key.copy_from_slice(&bytes[..WRAPPED_KEY_LEN]);
    let at = WRAPPED_KEY_LEN;
    let boot_word = u32::from_le_bytes([bytes[at], bytes[at + 1], bytes[at + 2], bytes[at + 3]]);
    let mut resume_authorization = [0u8; RESUME_AUTH_LEN];
    resume_authorization.copy_from_slice(&bytes[at + 4..]);
    Some(Prepared {
        wrapped_image_key,
        boot_word,
        resume_authorization,
    })
}


/// The endpoint's two exchanges, named by the opcode the enclave reads from
/// `ty` (byte 2 of `msg0`). A reply carries its status in the same field;
/// `0` is success. The prepare opcode is `0`, the resume opcode `1`.
pub(crate) const HIBE_OP_PREPARE: u8 = 0x00;
pub(crate) const HIBE_OP_RESUME: u8 = 0x01;
pub(crate) const HIBE_STATUS_OK: u8 = 0x00;

/// One page each way, as the layout word advertises: the prepare reply is
/// read from the inbound buffer, the resume authorisation written to the
/// outbound one. Same size as the enclave's other per-endpoint buffers.
pub(crate) const HIBE_OOL_INBOUND: usize = 0x4000;
pub(crate) const HIBE_OOL_OUTBOUND: usize = 0x4000;
static_assert!(PREPARE_REPLY_LEN <= HIBE_OOL_INBOUND && RESUME_AUTH_LEN <= HIBE_OOL_OUTBOUND);

/// Builds a request to the endpoint: the endpoint in `ep`, the opcode in
/// `ty`, nothing inline. The payload, when there is one, travels in the
/// outbound buffer and the reply in the inbound one.
const fn hibe_request(op: u8) -> Message {
    Message {
        msg0: (EP_HIBE as u64) | ((op as u64) << MSG_TYPE_SHIFT),
        msg1: 0,
    }
}

/// Prepare (op0): asked before the image is committed; the reply fills the
/// inbound buffer with one [`PREPARE_REPLY_LEN`] reply. Carries no payload.
pub(crate) fn prepare_request() -> Message {
    hibe_request(HIBE_OP_PREPARE)
}

/// Resume (op1): asked on the cold boot that resumes the image, after the
/// [`RESUME_AUTH_LEN`] authorisation has been written to the outbound buffer.
pub(crate) fn resume_request() -> Message {
    hibe_request(HIBE_OP_RESUME)
}

/// A reply on the endpoint is for us only when it names the endpoint and its
/// status field is clear.
pub(crate) fn hibe_reply_ok(f: &Fields) -> bool {
    f.ep == EP_HIBE && f.ty == HIBE_STATUS_OK
}

impl SepData {
    /// Records the discovery messages of the endpoint.
    pub(crate) fn hibe_discovered(&self, f: &Fields) {
        if f.param != EP_HIBE {
            return;
        }
        match f.ty {
            DISCOVER_TYPE_DESCRIPTOR => self.hibe_named.store(f.data_lo == HIBE_NAME, Relaxed),
            DISCOVER_TYPE_CONFIG => self.hibe_layout.store(f.data_lo, Relaxed),
            _ => {}
        }
    }

    /// Reports the endpoint once the bring-up has ended. Sends nothing.
    pub(crate) fn hibe_attach(&self) {
        let layout = self.hibe_layout.load(Relaxed);
        let offer = diag::Offer::of(
            self.endpoint_present(EP_HIBE),
            self.hibe_named.load(Relaxed),
            layout == HIBE_LAYOUT,
        );
        if offer == diag::Offer::Unknown {
            dev_dbg!(
                self.dev,
                "hibe: the endpoint advertises layout {:#010x}; left alone\n",
                layout
            );
        }
        // Size the held buffers to the advertised one-page-each-way layout
        // so a future prepare/resume can register them without re-sizing.
        // Registering and sending happen only when a hibernation image is
        // actually prepared, in the op0/op1 writer.
        if offer != diag::Offer::Absent && layout == HIBE_LAYOUT {
            let _ = self.size_ool(&self.ool_hibe, (HIBE_OOL_INBOUND, HIBE_OOL_OUTBOUND));
        }
        diag::hibe(offer);
    }

    /// A reply is taken only while an exchange is waiting; anything else on
    /// the endpoint is counted as unhandled.
    pub(crate) fn on_hibe(&self, msg: Message) {
        let mut rx = self.hibe_rx.lock();
        if let Some(generation) = rx.current() {
            if rx.answer(generation, msg.msg0) {
                drop(rx);
                self.hibe_wq.notify_all();
                return;
            }
        }
        drop(rx);
        if diag::unhandled() <= UNHANDLED_LOG_LIMIT {
            dev_info_ratelimited!(
                self.dev,
                "hibe: unexpected message (msg0 {:#018x})\n",
                msg.msg0
            );
        }
    }

    /// Whether the enclave offers the endpoint as the driver knows it.
    fn hibe_offered(&self) -> bool {
        self.endpoint_present(EP_HIBE)
            && self.hibe_named.load(Relaxed)
            && self.hibe_layout.load(Relaxed) == HIBE_LAYOUT
    }

    /// Registers the endpoint's buffers, once per enclave boot.
    fn hibe_register(&self) -> Result<()> {
        if self.sep_unusable.load(Relaxed) {
            return Err(ENODEV);
        }
        if !self.hibe_offered() {
            return Err(ENODEV);
        }
        let registered = self.ool_hibe.lock().as_ref().map(|p| p.registered);
        if registered == Some(true) {
            return Ok(());
        }
        self.size_ool(&self.ool_hibe, (HIBE_OOL_INBOUND, HIBE_OOL_OUTBOUND))
            .and_then(|()| self.register_ool(&self.ool_hibe))
    }

    /// Sends one request and waits for its reply word. `Ok(None)` when the
    /// enclave did not answer within the device-tree boot timeout.
    fn hibe_exchange(&self, request: Message) -> Result<Option<u64>> {
        self.hibe_rx.lock().begin();
        if let Err(e) = self.send(request) {
            self.hibe_rx.lock().end();
            return Err(e);
        }
        let timeout_ms = crate::dt::sep_node()
            .map_or(crate::dt::DEFAULT_BOOT_TIMEOUT_MS, |n| crate::dt::boot_timeout_ms(&n));
        let mut remaining = time::msecs_to_jiffies(timeout_ms);
        let mut guard = self.hibe_rx.lock();
        loop {
            if self.shutting_down.load(Relaxed) {
                guard.end();
                return Err(ENODEV);
            }
            if let Some(word) = guard.take() {
                return Ok(Some(word));
            }
            if remaining == 0 {
                guard.end();
                return Ok(None);
            }
            match self.hibe_wq.wait_timeout(&mut guard, remaining) {
                CondVarTimeoutResult::Woken { jiffies } => remaining = jiffies,
                CondVarTimeoutResult::Signal { .. } => remaining = 0,
                CondVarTimeoutResult::Timeout => remaining = 0,
            }
        }
    }

    /// Prepare (op0): the enclave's wrapped image key, boot word and resume
    /// authorisation for an image about to be committed.
    // The in-flow production entry a hibernation image writer calls; no such
    // writer is upstream yet, so it has no in-tree caller.
    #[allow(dead_code)]
    pub(crate) fn hibe_prepare(&self) -> Result<(u64, Prepared)> {
        // The enclave powers its hibernation service up only when it is told
        // the hibernation sleep-type; a prepare asked outside that flow is
        // not serviced and wedges the endpoint. Drive it in-flow only.
        if !self.hibernating.load(Relaxed) {
            dev_warn_ratelimited!(self.dev, "hibe: prepare refused outside a hibernation flow\n");
            return Err(EAGAIN);
        }
        self.hibe_register()?;
        self.ool_repoison(&self.ool_hibe, 0, PREPARE_REPLY_LEN);
        let word = self.hibe_exchange(prepare_request())?.ok_or(ETIMEDOUT)?;
        let f = decode(&Message { msg0: word, msg1: 0 });
        if !hibe_reply_ok(&f) {
            dev_warn_ratelimited!(self.dev, "hibe: prepare refused (msg0 {:#018x})\n", word);
            return Err(EIO);
        }
        if !self.ool_await_written(&self.ool_hibe, 0, PREPARE_REPLY_LEN) {
            dev_warn_ratelimited!(self.dev, "hibe: prepare reply not written (msg0 {:#018x})\n", word);
            return Err(EIO);
        }
        let mut bytes = self.ool_read(&self.ool_hibe, 0, PREPARE_REPLY_LEN)?;
        let prepared = split_prepare_reply(&bytes).ok_or(EIO);
        bytes.iter_mut().for_each(|b| *b = 0);
        self.ool_repoison(&self.ool_hibe, 0, PREPARE_REPLY_LEN);
        Ok((word, prepared?))
    }

    /// Resume (op1): hands the enclave back the authorisation it gave at
    /// prepare. Success is a clear status in the reply word.
    #[allow(dead_code)]
    pub(crate) fn hibe_resume(&self, auth: &[u8; RESUME_AUTH_LEN]) -> Result<u64> {
        self.hibe_register()?;
        self.ool_write(&self.ool_hibe, 0, auth)?;
        let word = self.hibe_exchange(resume_request());
        let _ = self.ool_write(&self.ool_hibe, 0, &[0u8; RESUME_AUTH_LEN]);
        let word = word?.ok_or(ETIMEDOUT)?;
        if !hibe_reply_ok(&decode(&Message { msg0: word, msg1: 0 })) {
            dev_warn_ratelimited!(self.dev, "hibe: resume refused (msg0 {:#018x})\n", word);
            return Err(EIO);
        }
        Ok(word)
    }

}

/// The single exchange the endpoint can have in flight; the answer is the
/// reply word, its payload stays in the buffers.
pub(crate) struct Exchange {
    waiting: bool,
    generation: u64,
    reply: Option<u64>,
}

impl Exchange {
    pub(crate) fn new() -> Exchange {
        Exchange { waiting: false, generation: 0, reply: None }
    }
    pub(crate) fn begin(&mut self) -> u64 {
        self.generation = self.generation.wrapping_add(1);
        self.waiting = true;
        self.reply = None;
        self.generation
    }
    pub(crate) fn current(&self) -> Option<u64> {
        if self.waiting { Some(self.generation) } else { None }
    }
    pub(crate) fn answer(&mut self, generation: u64, word: u64) -> bool {
        if !self.waiting || generation != self.generation || self.reply.is_some() {
            return false;
        }
        self.reply = Some(word);
        true
    }
    pub(crate) fn take(&mut self) -> Option<u64> {
        let r = self.reply.take();
        if r.is_some() {
            self.waiting = false;
        }
        r
    }
    pub(crate) fn end(&mut self) {
        self.waiting = false;
        self.reply = None;
    }
}

#[cfg(CONFIG_APPLE_SEP_KUNIT_TEST)]
#[::kernel::macros::kunit_tests(apple_sep_hibe)]
mod tests {
    use super::*;

    // The endpoint's discovery messages in our Linux boot logs (all four Macs).
    const DISCOVER_NAME: u64 = 0x6869_6265_1400_00fd;
    const DISCOVER_LAYOUT: u64 = 0x0101_0101_1401_00fd;

    #[test]
    fn the_discovery_words_name_the_endpoint_and_its_layout() {
        let name = decode(&Message {
            msg0: DISCOVER_NAME,
            msg1: 0,
        });
        assert_eq!(name.ep, EP_DISCOVER);
        assert_eq!(name.param, EP_HIBE);
        assert_eq!(name.ty, DISCOVER_TYPE_DESCRIPTOR);
        assert_eq!(name.data_lo, HIBE_NAME);
        let f = decode(&Message {
            msg0: DISCOVER_LAYOUT,
            msg1: 0,
        });
        assert_eq!(f.param, EP_HIBE);
        assert_eq!(f.ty, DISCOVER_TYPE_CONFIG);
        assert_eq!(
            diag::Offer::of(true, true, f.data_lo == HIBE_LAYOUT),
            diag::Offer::Idle
        );
    }

    #[test]
    fn only_a_named_endpoint_with_the_known_layout_is_offered() {
        assert_eq!(diag::Offer::of(false, false, false), diag::Offer::Absent);
        assert_eq!(diag::Offer::of(true, false, true), diag::Offer::Unknown);
        assert_eq!(diag::Offer::of(true, true, false), diag::Offer::Unknown);
    }

    #[test]
    fn a_prepare_reply_splits_at_fixed_offsets() {
        let mut r = [0u8; PREPARE_REPLY_LEN];
        r[..WRAPPED_KEY_LEN].fill(0x11);
        r[WRAPPED_KEY_LEN..WRAPPED_KEY_LEN + 4].copy_from_slice(&0x0403_0201u32.to_le_bytes());
        r[WRAPPED_KEY_LEN + 4..].fill(0x22);
        let p = split_prepare_reply(&r).unwrap();
        assert_eq!(p.wrapped_image_key, [0x11; WRAPPED_KEY_LEN]);
        assert_eq!(p.boot_word, 0x0403_0201);
        assert_eq!(p.resume_authorization, [0x22; RESUME_AUTH_LEN]);
        assert!(split_prepare_reply(&r[..PREPARE_REPLY_LEN - 1]).is_none());
        let mut long = [0u8; PREPARE_REPLY_LEN + 1];
        long[..PREPARE_REPLY_LEN].copy_from_slice(&r);
        assert!(split_prepare_reply(&long).is_none());
    }

    #[test]
    fn the_request_words_carry_the_endpoint_and_opcode() {
        // Prepare: endpoint in ep, opcode 0 in ty, nothing else.
        let p = decode(&prepare_request());
        assert_eq!(p.ep, EP_HIBE);
        assert_eq!(p.ty, HIBE_OP_PREPARE);
        assert_eq!(prepare_request().msg0, EP_HIBE as u64);
        assert_eq!(prepare_request().msg1, 0);

        // Resume: endpoint in ep, opcode 1 in ty. The opcode sits in byte 2
        // (0x1_0000 before the endpoint byte is added).
        let r = decode(&resume_request());
        assert_eq!(r.ep, EP_HIBE);
        assert_eq!(r.ty, HIBE_OP_RESUME);
        assert_eq!(resume_request().msg0, (EP_HIBE as u64) | (1u64 << MSG_TYPE_SHIFT));
        assert_eq!(resume_request().msg0 & !0xff, 0x1_0000);
    }

    #[test]
    fn a_reply_is_ours_only_when_named_and_clear() {
        let ok = decode(&Message { msg0: EP_HIBE as u64, msg1: 0 });
        assert!(hibe_reply_ok(&ok));
        // A non-zero status is an error, not for us to accept.
        let err = decode(&Message {
            msg0: (EP_HIBE as u64) | (1u64 << MSG_TYPE_SHIFT),
            msg1: 0,
        });
        assert!(!hibe_reply_ok(&err));
        // A reply naming another endpoint is not ours.
        let other = decode(&Message { msg0: EP_SKS as u64, msg1: 0 });
        assert!(!hibe_reply_ok(&other));
    }

    #[test]
    fn prepared_material_is_wiped() {
        let mut r = [0u8; PREPARE_REPLY_LEN];
        r[..WRAPPED_KEY_LEN].fill(0xaa);
        r[WRAPPED_KEY_LEN..WRAPPED_KEY_LEN + 4].copy_from_slice(&0x1234_5678u32.to_le_bytes());
        r[WRAPPED_KEY_LEN + 4..].fill(0x55);
        let mut p = split_prepare_reply(&r).unwrap();
        p.wipe();
        assert_eq!(p.wrapped_image_key, [0u8; WRAPPED_KEY_LEN]);
        assert_eq!(p.boot_word, 0);
        assert_eq!(p.resume_authorization, [0u8; RESUME_AUTH_LEN]);
    }
}
