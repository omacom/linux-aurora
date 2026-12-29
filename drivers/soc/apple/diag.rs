// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Rust side of `diag_shim.c`: the passive diagnostics in sysfs.
//!
//! The driver reports each decision here as it makes it, and the shim caches
//! it for the `diag` attributes. Every call only stores a word, so none of them
//! can block a bring-up step, and a sysfs read never reaches back into the
//! driver or the SEP.

use kernel::{
    device,
    prelude::*,
    sync::atomic::{Atomic, Relaxed}, //
};

use crate::{
    profile,
    registration,
    xart_guard::{KeybagEvidence, MatchFacts}, //
};

extern "C" {
    // `struct device *`, passed untyped: its lockdep map is a zero-sized
    // struct in some configurations, which Rust does not accept across FFI.
    fn sep_diag_register(
        dev: *mut c_void,
        profile: *const c_char,
        profile_len: usize,
        cold: bool,
        sepos13: bool,
        xart: bool,
    ) -> c_int;
    fn sep_diag_set_policy(
        trusted_keys: bool,
        filevault_api: bool,
        xarm_trace: bool,
        refkey_v2: bool,
        identity_override: bool,
    );
    fn sep_diag_set_identity_source(source: c_uint);
    fn sep_diag_set_attach(attached: bool);
    fn sep_diag_set_endpoints(count: c_uint);
    fn sep_diag_set_keystore_open();
    fn sep_diag_keystore_ended();
    fn sep_diag_set_xart(writable: bool);
    fn sep_diag_set_keybag(state: c_int);
    fn sep_diag_sensor_bind() -> c_uint;
    fn sep_diag_set_sensor_result(bind: c_uint, online: bool);
    fn sep_diag_set_bio_published();
    fn sep_diag_set_touchid(started: bool);
    fn sep_diag_set_touchid_absent();
    fn sep_diag_set_sensor_attach(state: c_int);
    fn sep_diag_set_restore(state: c_int);
    fn sep_diag_set_xart_guard(level: c_uint, list_loaded: bool, pins: bool, matching: c_int);
    fn sep_diag_set_matching(matching: c_int);
    fn sep_diag_xart_guard_refused();
    #[cfg(CONFIG_APPLE_SEP_KUNIT_TEST)]
    fn sep_diag_xart_guard_refusals() -> c_uint;
    fn sep_diag_verified_match();
    fn sep_diag_set_trusted(state: c_int, status: c_int);
    #[cfg(CONFIG_APPLE_SEP_KUNIT_TEST)]
    fn sep_diag_set_trusted_atomic(
        word: *mut kernel::bindings::atomic_t,
        state: c_int,
        status: c_int,
    );
    fn sep_diag_clear_trusted_refusal();
    #[cfg(CONFIG_APPLE_SEP_KUNIT_TEST)]
    fn sep_diag_clear_trusted_refusal_atomic(word: *mut kernel::bindings::atomic_t);
    fn sep_diag_bringup_ended();
    fn sep_diag_set_endpoint(id: u8, name: u32);
    fn sep_diag_set_os_identity(source: c_int);
    fn sep_diag_set_hwrng(registered: bool);
    fn sep_diag_set_stac(state: c_int);
    fn sep_diag_set_pnon(state: c_int, digest: *const u8, len: usize);
    fn sep_diag_set_xars(state: c_int);
    fn sep_diag_set_hdcp(state: c_int);
    fn sep_diag_set_offer(endpoint: u8, state: c_int);
    fn sep_diag_sse_event() -> c_uint;
    fn sep_diag_xarm_failed() -> c_uint;
    fn sep_diag_unhandled() -> c_uint;
    fn sep_diag_sensor_bringup_failed() -> c_uint;
    fn sep_diag_capture_frame_error() -> c_uint;
    fn sep_diag_log_summary(dev: *mut c_void);
}

/// The identity keybag, as `SEP_DIAG_KEYBAG_*` in `shim.h` spells it.
#[derive(Clone, Copy)]
pub(crate) enum Keybag {
    Present = 1,
    Missing = 2,
    Failed = 3,
}

/// Where the OS identity the driver answers xART's GET_OS_UUID with came from,
/// as `SEP_DIAG_OS_IDENTITY_*` in `shim.h` spells it.
#[derive(Clone, Copy)]
pub(crate) enum OsIdentity {
    /// The `os_uuid_hi`/`os_uuid_lo` parameters.
    Explicit = 1,
    /// `/chosen/apfs-preboot-uuid`.
    Chosen = 2,
    /// Neither: GET_OS_UUID is answered "unavailable".
    Unavailable = 3,
}

/// The enrolled fingerprints at attach, as `SEP_DIAG_RESTORE_*` in `shim.h`
/// spells it.
#[derive(Clone, Copy)]
pub(crate) enum Restore {
    /// The enclave listed them and the restore was proven: the driver logged
    /// "Touch ID: restored N".
    Restored = 1,
    /// The enclave lists no enrolled identity.
    Empty = 2,
    /// It lists some, but the restore could not be proven.
    Unproven = 3,
    /// The enclave refused the stored enrolment; it has to be enrolled again.
    Refused = 4,
}

/// Boot-time policy, without identity values or key material.
pub(crate) struct Policy {
    pub trusted_keys: bool,
    pub filevault_api: bool,
    pub xarm_trace: bool,
    pub refkey_v2: bool,
    pub identity_override: bool,
}

/// The source selected by prepare_os_uuid, not the UUID itself.
pub(crate) enum IdentitySource {
    DeviceTree = 1,
    Override = 2,
    Missing = 3,
}

pub(crate) fn identity_source(source: IdentitySource) {
    // SAFETY: this only stores the source enum in the passive cache.
    unsafe { sep_diag_set_identity_source(source as c_uint) };
}

/// Adds the `diag` group to the SEP device, with the facts fixed at probe. The
/// group goes away when the driver unbinds.
///
/// `guard` is the xART guard as the store opened it: its effective level,
/// whether Linux's list loaded, and whether its pin policy is effective, or
/// `None` when no guard runs. `keybag` describes the guard's evidence for
/// the validated, persisted identity bag.
pub(crate) fn register(
    dev: &device::Device<device::Bound>,
    profile: &profile::PlatformProfile,
    xart_writable: bool,
    guard: Option<(u8, bool, bool)>,
    keybag: KeybagEvidence,
    policy: Policy,
) -> Result {
    // Exhaustive, so a new bootstrap or key store fails to build here until
    // the ABI has a value for it.
    let cold = match profile.bootstrap {
        profile::Bootstrap::Boot => true,
        profile::Bootstrap::WarmRegister => false,
    };
    let sepos13 = match profile.key_store {
        profile::KeyStore::Sepos13 { .. } => true,
        profile::KeyStore::Variant5 => false,
    };
    COLD.store(cold, Relaxed);
    let (level, list_loaded, pins) = guard.unwrap_or((0, false, false));
    let matching = MatchFacts {
        xart_writable,
        cold,
        keybag,
        guard: guard.map(|(level, list_loaded, _)| (level, list_loaded)),
    }
    .matching();
    // SAFETY: no preconditions; caches the probe's fixed facts.
    unsafe { sep_diag_set_xart_guard(c_uint::from(level), list_loaded, pins, matching as c_int) };

    // SAFETY: the facts are fixed before the attribute group is published.
    unsafe {
        sep_diag_set_policy(
            policy.trusted_keys,
            policy.filevault_api,
            policy.xarm_trace,
            policy.refkey_v2,
            policy.identity_override,
        )
    };

    // SAFETY: `dev` is bound for the duration of the call, which is what devres
    // needs. `profile.name` is a `str`, valid for reads of `profile.name.len()`
    // bytes; the shim copies at most that many, needs no NUL terminator, and
    // keeps no pointer to it.
    let ret = unsafe {
        sep_diag_register(
            dev.as_raw().cast(),
            profile.name.as_ptr().cast::<c_char>(),
            profile.name.len(),
            cold,
            sepos13,
            xart_writable,
        )
    };
    kernel::error::to_result(ret)
}

pub(crate) fn xart_state(
    writable: bool,
    guard: Option<(u8, bool, bool)>,
    keybag: KeybagEvidence,
) {
    let (level, loaded, pins) = guard.unwrap_or((0, false, false));
    let matching = MatchFacts {
        xart_writable: writable,
        cold: COLD.load(Relaxed),
        keybag,
        guard: guard.map(|(level, loaded, _)| (level, loaded)),
    }
    .matching();
    // SAFETY: each setter only publishes diagnostic state.
    unsafe {
        sep_diag_set_xart(writable);
        sep_diag_set_xart_guard(c_uint::from(level), loaded, pins, matching as c_int);
    }
}

pub(crate) fn keystore_ended() {
    // SAFETY: no preconditions; updates one diagnostic word.
    unsafe { sep_diag_keystore_ended() };
}

pub(crate) fn attach(attached: bool) {
    // SAFETY: no preconditions; stores one word.
    unsafe { sep_diag_set_attach(attached) };
}

pub(crate) fn endpoints(count: usize) {
    let count = c_uint::try_from(count).unwrap_or(c_uint::MAX);
    // SAFETY: no preconditions; stores one word.
    unsafe { sep_diag_set_endpoints(count) };
}

pub(crate) fn keystore_open() {
    // SAFETY: no preconditions; stores one word.
    unsafe { sep_diag_set_keystore_open() };
}

pub(crate) fn keybag(state: Keybag) {
    // SAFETY: no preconditions; stores one word.
    unsafe { sep_diag_set_keybag(state as c_int) };
}

/// Which bind of the sensor a bring-up ran against.
#[derive(Clone, Copy)]
pub(crate) struct SensorBind(c_uint);

/// Taken as a sensor bring-up begins, so that its result is dropped if the
/// sensor has been unbound or bound again by the time it finishes.
pub(crate) fn sensor_bind() -> SensorBind {
    // SAFETY: no preconditions; loads one word.
    SensorBind(unsafe { sep_diag_sensor_bind() })
}

/// The result of a sensor bring-up, attach-time or later.
pub(crate) fn sensor_brought_up(bind: SensorBind, online: bool) {
    // SAFETY: no preconditions; updates one word.
    unsafe { sep_diag_set_sensor_result(bind.0, online) };
}

pub(crate) fn bio_published() {
    // SAFETY: no preconditions; updates one word.
    unsafe { sep_diag_set_bio_published() };
}

/// Touch ID activation, run by the first open of `/dev/sep-bio`, finished.
pub(crate) fn touchid(started: bool) {
    // SAFETY: no preconditions; stores one word.
    unsafe { sep_diag_set_touchid(started) };
}

/// The machine has no fingerprint sensor: `/dev/sep-bio` is not published.
pub(crate) fn touchid_absent() {
    // SAFETY: no preconditions; updates one word.
    unsafe { sep_diag_set_touchid_absent() };
}

/// How far the attach of the sensor got, `SEP_DIAG_SENSOR_ATTACH_*`.
pub(crate) fn sensor_attach(state: registration::AttachState) {
    // SAFETY: no preconditions; stores one word.
    unsafe { sep_diag_set_sensor_attach(state as c_int) };
}

/// What became of the enrolled fingerprints at attach.
pub(crate) fn restore(state: Restore) {
    // SAFETY: no preconditions; stores one word.
    unsafe { sep_diag_set_restore(state as c_int) };
}

static COLD: Atomic<bool> = Atomic::new(false);

/// The caller verified the guarded identity after the keybag commit.
pub(crate) fn xart_guard_keybag_committed() {
    // SAFETY: stores the base status. A refusal takes precedence at readout.
    unsafe { sep_diag_set_matching(crate::xart_guard::Matching::Unverified as c_int) };
}

/// A newly provisioned keybag reuses a previously pinned guard list, so
/// matching moves to `legacy` on this boot instead of staying `blocked`.
pub(crate) fn xart_guard_keybag_legacy() {
    // SAFETY: stores the base status. A refusal takes precedence at readout.
    unsafe { sep_diag_set_matching(crate::xart_guard::Matching::Legacy as c_int) };
}

/// The xART guard refused one of the enclave's writes or deletes.
pub(crate) fn xart_guard_refused() {
    // SAFETY: no preconditions; increments one counter.
    unsafe { sep_diag_xart_guard_refused() };
}

/// The current userspace verification completed with a durably saved match.
pub(crate) fn verified_match() {
    // SAFETY: promotes the base status only for a legacy pin list.
    unsafe { sep_diag_verified_match() };
}

/// What the next trusted-key seal or unseal can expect, as
/// `SEP_DIAG_TRUSTED_*` in `shim.h` spells it.
#[derive(Clone, Copy)]
pub(crate) enum Trusted {
    /// A trusted-key unseal, on its own or as a seal's round trip, worked.
    Ready,
    /// The enclave answered the identity key-bag unlock that every seal and
    /// unseal needs with this status.
    Refused(i8),
}

impl Trusted {
    fn raw(self) -> (c_int, c_int) {
        match self {
            Trusted::Ready => (1, 0),
            Trusted::Refused(status) => (2, c_int::from(status)),
        }
    }
}

/// The latest trusted-key outcome; it replaces the one before.
pub(crate) fn trusted(state: Trusted) {
    let (state, status) = state.raw();
    // SAFETY: no preconditions; stores one word.
    unsafe { sep_diag_set_trusted(state, status) };
}

/// Clears a stale refusal after a validated identity unlock, leaving `Ready`
/// tied to a working trusted-key unseal.
pub(crate) fn clear_trusted_refusal() {
    // SAFETY: no preconditions; updates one atomic word.
    unsafe { sep_diag_clear_trusted_refusal() };
}

/// Refusals counted since the last reset, for the tests.
#[cfg(CONFIG_APPLE_SEP_KUNIT_TEST)]
pub(crate) fn xart_guard_refusals_for_test() -> u32 {
    // SAFETY: reads one atomic counter in the passive diag cache.
    unsafe { sep_diag_xart_guard_refusals() }
}

#[cfg(CONFIG_APPLE_SEP_KUNIT_TEST)]
pub(crate) fn set_trusted_for_test(word: &Atomic<i32>, state: Trusted) {
    kernel::static_assert!(size_of::<Atomic<i32>>() == size_of::<kernel::bindings::atomic_t>());
    kernel::static_assert!(align_of::<Atomic<i32>>() == align_of::<kernel::bindings::atomic_t>());
    let (state, status) = state.raw();
    // SAFETY: `Atomic<i32>` matches `atomic_t` in size and alignment (asserted
    // above) and `word` is valid for atomic writes.
    unsafe { sep_diag_set_trusted_atomic(word.as_ptr().cast(), state, status) };
}

#[cfg(CONFIG_APPLE_SEP_KUNIT_TEST)]
pub(crate) fn clear_trusted_refusal_for_test(word: &Atomic<i32>) {
    kernel::static_assert!(size_of::<Atomic<i32>>() == size_of::<kernel::bindings::atomic_t>());
    kernel::static_assert!(align_of::<Atomic<i32>>() == align_of::<kernel::bindings::atomic_t>());
    // SAFETY: `Atomic<i32>` matches `atomic_t` in size and alignment (asserted
    // above) and `word` is valid for atomic read-modify-write.
    unsafe { sep_diag_clear_trusted_refusal_atomic(word.as_ptr().cast()) };
}

/// The boot-time bring-up is over, however far it got.
pub(crate) fn bringup_ended() {
    // SAFETY: no preconditions; updates two words.
    unsafe { sep_diag_bringup_ended() };
}

/// An endpoint the SEP advertised, with the four-character name its
/// descriptor carries in the upper half of `msg0`.
pub(crate) fn endpoint(id: u8, name: u32) {
    // SAFETY: no preconditions; stores one word and sets one bit.
    unsafe { sep_diag_set_endpoint(id, name) };
}

pub(crate) fn os_identity(source: OsIdentity) {
    // SAFETY: no preconditions; stores one word.
    unsafe { sep_diag_set_os_identity(source as c_int) };
}

/// The hwrng survey registered the enclave's entropy source, or gave up.
pub(crate) fn hwrng(registered: bool) {
    // SAFETY: no preconditions; stores one word.
    unsafe { sep_diag_set_hwrng(registered) };
}

/// The trusted-accessory power-state report, as `SEP_DIAG_STAC_*` in
/// `shim.h` spells it.
#[derive(Clone, Copy)]
pub(crate) enum Stac {
    /// The service took the online state.
    Online = 1,
    /// The enclave does not offer the endpoint as the driver knows it.
    Absent = 2,
    /// The last report was refused, malformed, unanswered or not sent.
    Failed = 3,
}

/// The outcome of a trusted-accessory power-state report; an accepted one is
/// also counted.
pub(crate) fn stac(state: Stac) {
    // SAFETY: no preconditions; updates two words.
    unsafe { sep_diag_set_stac(state as c_int) };
}

/// The boot-policy digest read, as `SEP_DIAG_PNON_*` in `shim.h` spells it.
#[derive(Clone, Copy)]
pub(crate) enum Pnon {
    /// The service returned the blessed LocalPolicy nonce digest.
    Read = 1,
    /// The enclave does not offer the endpoint as the driver knows it.
    Absent = 2,
    /// The read was refused, malformed, unanswered or not sent.
    Failed = 3,
}

/// The outcome of the boot-policy digest read, with the digest when read.
pub(crate) fn pnon(state: Pnon, digest: Option<&[u8; crate::pnon::DIGEST_LEN]>) {
    let (ptr, len) = digest.map_or((core::ptr::null(), 0), |d| (d.as_ptr(), d.len()));
    // SAFETY: `ptr` is null or points at `len` readable bytes for the call;
    // the shim copies them.
    unsafe { sep_diag_set_pnon(state as c_int, ptr, len) };
}

/// The xART control endpoint (`xars`), as `SEP_DIAG_XARS_*` in `shim.h` spells it.
#[derive(Clone, Copy)]
pub(crate) enum Xars {
    /// Endpoint offered with known layout and xART writable; shutdown barrier armed.
    Ready = 1,
    /// Endpoint offered with known layout, but xART is read-only.
    ReadOnly = 2,
    /// Endpoint absent or advertises an unknown layout.
    Absent = 3,
    /// Shutdown unmount and non-forced flush barrier completed.
    Flushed = 4,
    /// Shutdown barrier failed or ended indeterminate.
    Failed = 5,
}

/// Reports the `xars` endpoint / shutdown-barrier state.
pub(crate) fn xars(state: Xars) {
    // SAFETY: no preconditions; updates one word.
    unsafe { sep_diag_set_xars(state as c_int) };
}

/// The HDCP 2.2 transmitter endpoint (`hdcp`), as `SEP_DIAG_HDCP_*` in
/// `shim.h` spells it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Hdcp {
    /// Endpoint offered with a known layout; ready for DRM display sessions.
    Ready = 1,
    /// Endpoint absent or advertises an unknown layout; left alone.
    Absent = 2,
    /// An exchange went unanswered; endpoint quarantined until reset.
    Quarantined = 3,
}

/// Reports the `hdcp` endpoint state.
pub(crate) fn hdcp(state: Hdcp) {
    // SAFETY: no preconditions; updates one word.
    unsafe { sep_diag_set_hdcp(state as c_int) };
}

/// An endpoint the driver checks at bring-up and sends nothing to, as
/// `SEP_DIAG_OFFER_*` in `shim.h` spells the reported states.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Offer {
    /// Discovered with its name and the layout the driver knows.
    Idle,
    /// Discovered with another name or layout; left alone.
    Unknown,
    /// Not discovered.
    Absent,
}

impl Offer {
    pub(crate) fn of(present: bool, named: bool, layout_known: bool) -> Offer {
        match (present, named && layout_known) {
            (false, _) => Offer::Absent,
            (true, true) => Offer::Idle,
            (true, false) => Offer::Unknown,
        }
    }

    fn state(self) -> c_int {
        match self {
            Offer::Idle => 1,
            // Reported as absent: the driver does not use it.
            Offer::Unknown | Offer::Absent => 2,
        }
    }
}

/// The secure-element sharing endpoint at bring-up (see `sse`).
pub(crate) fn sse(offer: Offer) {
    // SAFETY: no preconditions; updates one word.
    unsafe { sep_diag_set_offer(crate::sse::EP_SSE, offer.state()) };
}

/// The hibernation endpoint at bring-up (see `hibe`).
pub(crate) fn hibe(offer: Offer) {
    // SAFETY: no preconditions; updates one word.
    unsafe { sep_diag_set_offer(crate::hibe::EP_HIBE, offer.state()) };
}

/// The kernel deny-list endpoint at bring-up (see `skdl`).
pub(crate) fn skdl(offer: Offer) {
    // SAFETY: no preconditions; updates one word.
    unsafe { sep_diag_set_offer(crate::skdl::EP_SKDL, offer.state()) };
}

/// The secure-repair endpoint at bring-up (see `srep`).
pub(crate) fn srep(offer: Offer) {
    // SAFETY: no preconditions; updates one word.
    unsafe { sep_diag_set_offer(crate::srep::EP_SREP, offer.state()) };
}

/// The secure-element sharing service announced an event. Returns how many
/// it has announced since probe, this one included.
pub(crate) fn sse_event() -> u32 {
    // SAFETY: no preconditions; updates one word.
    unsafe { sep_diag_sse_event() }
}

/// The driver answered an xART request with the failure status. Returns how
/// many it has answered so since probe, this one included.
pub(crate) fn xarm_failed() -> u32 {
    // SAFETY: no preconditions; updates one word.
    unsafe { sep_diag_xarm_failed() }
}

/// A message arrived on an endpoint the driver has no handler for. Returns
/// how many have, this one included.
pub(crate) fn unhandled() -> u32 {
    // SAFETY: no preconditions; updates one word.
    unsafe { sep_diag_unhandled() }
}

/// One sensor bring-up attempt failed, whether or not another follows.
/// Returns how many have since probe, this one included.
pub(crate) fn sensor_bringup_failed() -> u32 {
    // SAFETY: no preconditions; updates one word.
    unsafe { sep_diag_sensor_bringup_failed() }
}

/// A capture's frame was refused for a bad checksum or an unusable length,
/// and the user was asked to touch again. Returns how many have since
/// probe, this one included.
pub(crate) fn capture_frame_error() -> u32 {
    // SAFETY: no preconditions; updates one word.
    unsafe { sep_diag_capture_frame_error() }
}

/// Logs the one-line summary of the boot-time bring-up. Call it after
/// [`bringup_ended`].
pub(crate) fn log_summary(dev: &device::Device) {
    // SAFETY: `dev` is the bound SEP device for the duration of the call; the
    // shim only passes it to `dev_info()` and keeps no reference.
    unsafe { sep_diag_log_summary(dev.as_raw().cast()) };
}
