// SPDX-License-Identifier: GPL-2.0-only OR MIT
//! Inherit Aura's running SEP session. A bad descriptor must stop probe:
//! replaying even one registration can strand the enclave until reboot.

use crate::{dt, proto, shmem, EndpointTable, OolPair, MAX_ENDPOINTS, OOL_SIZE_XARM, SKS_ALLOC};
use kernel::{bindings, device, error::to_result, prelude::*, soc::apple::mailbox::Message};

const SLOT_UUID: [u8; 16] = [
    0xeb, 0xf9, 0x55, 0xd9, 0xc5, 0x65, 0x5d, 0x26, 0xa5, 0x9b, 0xab, 0xed, 0xaa, 0xfd, 0xcc, 0x7f,
];
const HANDOFF_SHMEM_LIVE: u32 = 1;
const HANDOFF_XARM_OOL_LIVE: u32 = 2;
const HANDOFF_SKS_OOL_LIVE: u32 = 4;
const HANDOFF_CSR_LOCKED: u32 = 8;
const CSR_RATCHET: u32 = 2;
const CSR_RATCHET_LOCKED: u32 = 4;
const CSR_LOCKED_FLAGS: u32 = CSR_RATCHET | CSR_RATCHET_LOCKED;
const MAX_DISCOVERY_MESSAGES: usize = 64;
const PAGE: u64 = 0x4000;
const HEADER: usize = 88;
const ENTRY: usize = 128;

#[derive(Clone, Copy)]
struct HandoffRegion {
    pa: u64,
    iova: u64,
    size: usize,
}

fn valid_range(start: u64, size: usize) -> bool {
    start != 0 && start % PAGE == 0 && size != 0 && start.checked_add(size as u64).is_some()
}

// Both ranges have already been checked for overflow.
fn overlaps(a: u64, n: usize, b: u64, m: usize) -> bool {
    a < b + m as u64 && b < a + n as u64
}

pub(crate) struct SepHandoff {
    flags: u32,
    shmem: HandoffRegion,
    xarm: [HandoffRegion; 2],
    sks: [HandoffRegion; 2],
    endpoints: KVec<u8>,
    messages: KVec<u64>,
    pub(crate) sks_seq: u32,
    mbl_pa: u64,
    mbl_size: usize,
    pub(crate) csr_slot_uuid: [u8; 16],
    pub(crate) csr_slot_flags: u32,
    pub(crate) csr_digest: [u8; 48],
    pub(crate) measured_boot_log: KVec<u8>,
}

impl SepHandoff {
    pub(crate) fn parse<'a>(get: impl Fn(&CStr) -> Result<&'a [u8]>) -> Result<Self> {
        let word = |key: &CStr| -> Result<u32> {
            Ok(u32::from_be_bytes(
                get(key)?.try_into().map_err(|_| EINVAL)?,
            ))
        };
        let addr = |key: &CStr| -> Result<u64> {
            Ok(u64::from_be_bytes(
                get(key)?.try_into().map_err(|_| EINVAL)?,
            ))
        };
        let region = |pa, iova, size| -> Result<HandoffRegion> {
            Ok(HandoffRegion {
                pa: addr(pa)?,
                iova: addr(iova)?,
                size: word(size)? as usize,
            })
        };
        if word(c"version")? != 1 {
            return Err(EINVAL);
        }
        let ids = get(c"discovered-endpoints")?;
        if ids.is_empty()
            || ids.len() > MAX_ENDPOINTS
            || ids.iter().enumerate().any(|(i, id)| ids[..i].contains(id))
        {
            return Err(EINVAL);
        }
        let mut endpoints = KVec::new();
        endpoints.extend_from_slice(ids, GFP_KERNEL)?;
        let raw = get(c"discovered-messages")?;
        if raw.len() % 8 != 0 || raw.len() / 8 > MAX_DISCOVERY_MESSAGES {
            return Err(EINVAL);
        }
        let mut messages = KVec::new();
        for bytes in raw.chunks_exact(8) {
            let msg0 = u64::from_be_bytes(bytes.try_into().map_err(|_| EINVAL)?);
            let f = proto::decode(&Message { msg0, msg1: 0 });
            if f.ep != proto::EP_DISCOVER
                || !matches!(
                    f.ty,
                    proto::DISCOVER_TYPE_DESCRIPTOR | proto::DISCOVER_TYPE_CONFIG
                )
                || !ids.contains(&f.param)
            {
                return Err(EINVAL);
            }
            messages.push(msg0, GFP_KERNEL)?;
        }
        let h = Self {
            flags: word(c"flags")?,
            shmem: region(c"shmem-pa", c"shmem-iova", c"shmem-size")?,
            xarm: [
                region(c"xarm-in-pa", c"xarm-in-iova", c"xarm-size")?,
                region(c"xarm-out-pa", c"xarm-out-iova", c"xarm-size")?,
            ],
            sks: [
                region(c"sks-in-pa", c"sks-in-iova", c"sks-size")?,
                region(c"sks-out-pa", c"sks-out-iova", c"sks-size")?,
            ],
            endpoints,
            messages,
            sks_seq: word(c"sks-seq")?,
            mbl_pa: addr(c"mbl-pa")?,
            mbl_size: word(c"mbl-size")? as usize,
            csr_slot_uuid: get(c"csr-slot-uuid")?.try_into().map_err(|_| EINVAL)?,
            csr_slot_flags: word(c"csr-slot-flags")?,
            csr_digest: get(c"csr-digest")?.try_into().map_err(|_| EINVAL)?,
            measured_boot_log: KVec::new(),
        };
        h.validate()?;
        Ok(h)
    }

    fn validate(&self) -> Result<()> {
        if self.flags & !0xf != 0
            || self.csr_slot_uuid != SLOT_UUID
            || !self.csr_locked()
            || !matches!(self.csr_slot_flags, 0 | CSR_LOCKED_FLAGS)
            || !valid_range(self.mbl_pa, self.mbl_size)
            || !(HEADER + ENTRY..=PAGE as usize).contains(&self.mbl_size)
            || !self.shmem_live()
            || (self.flags & HANDOFF_XARM_OOL_LIVE != 0
                && (!self.endpoints.contains(&proto::EP_XARM) || self.xarm[0].size < OOL_SIZE_XARM))
            || (self.flags & HANDOFF_SKS_OOL_LIVE != 0
                && (!self.endpoints.contains(&proto::EP_SKS) || self.sks[0].size < SKS_ALLOC))
        {
            return Err(EINVAL);
        }
        proto::shmem_registration(self.shmem.iova, self.shmem.size)?;
        let regions = [
            self.shmem,
            self.xarm[0],
            self.xarm[1],
            self.sks[0],
            self.sks[1],
        ];
        for (i, r) in regions.iter().enumerate() {
            if !valid_range(r.pa, r.size)
                || !valid_range(r.iova, r.size)
                || (r.iova + r.size as u64) > (1u64 << (32 + proto::IOVA_SHIFT))
                || r.size as u64 % PAGE != 0
                || overlaps(r.pa, r.size, self.mbl_pa, self.mbl_size)
                || regions[..i].iter().any(|s| {
                    overlaps(r.pa, r.size, s.pa, s.size) || overlaps(r.iova, r.size, s.iova, s.size)
                })
            {
                return Err(EINVAL);
            }
        }
        Ok(())
    }

    /// Preserve firmware order, including repeated descriptors and updates.
    pub(crate) fn replay(&self, mut receive: impl FnMut(Message, proto::Fields)) {
        for &msg0 in self.messages.iter() {
            let msg = Message { msg0, msg1: 0 };
            let fields = proto::decode(&msg);
            receive(msg, fields);
        }
    }

    fn shmem_live(&self) -> bool {
        self.flags & HANDOFF_SHMEM_LIVE != 0
    }

    pub(crate) fn csr_locked(&self) -> bool {
        self.flags & HANDOFF_CSR_LOCKED != 0
    }

    pub(crate) fn shmem_iova(&self) -> u64 {
        self.shmem.iova
    }

    pub(crate) fn load(dev: &device::Device, table: &mut EndpointTable) -> Result<Option<Self>> {
        let Some(mut h) = dt::sep_handoff()? else {
            return Ok(None);
        };
        h.shmem.check(dev)?;
        for &id in h.endpoints.iter() {
            table.slot(id)?;
        }
        // The descriptor bounds the log to its 16 KiB reservation. Copy
        // once, then validate the exact length and digest on the owned bytes.
        let size = h.mbl_size;
        let mut log = KVec::from_elem(0u8, size, GFP_KERNEL | __GFP_NOWARN)?;
        // SAFETY: log is writable for size bytes and the shim checks the
        // reservation before mapping, copying and unmapping the log.
        to_result(unsafe { sep_copy_mbl(h.mbl_pa, log.as_mut_ptr(), size) })?;
        MblHeader::parse(&log, &h)?;
        h.measured_boot_log = log;
        Ok(Some(h))
    }

    pub(crate) fn pair(&self, dev: &device::Device, endpoint: u8) -> Result<Option<OolPair>> {
        let (regions, allocated, declared) = match endpoint {
            proto::EP_XARM if self.flags & HANDOFF_XARM_OOL_LIVE != 0 => {
                (self.xarm, OOL_SIZE_XARM, (OOL_SIZE_XARM, OOL_SIZE_XARM))
            }
            proto::EP_SKS if self.flags & HANDOFF_SKS_OOL_LIVE != 0 => {
                (self.sks, SKS_ALLOC, crate::sks_declared_sizes())
            }
            _ => return Ok(None),
        };
        Ok(Some(OolPair {
            endpoint,
            allocated,
            declared_in: declared.0,
            declared_out: declared.1,
            inbound: Buffer::inherit(dev, regions[0])?,
            outbound: Buffer::inherit(dev, regions[1])?,
            registered: true,
        }))
    }
}

struct MblHeader {
    total_bytes: usize,
}

fn sha384(bytes: &[u8]) -> [u8; 48] {
    let mut digest = [0; 48];
    // SAFETY: input is readable for its length, output has SHA384_DIGEST_SIZE bytes.
    unsafe { bindings::sha384(bytes.as_ptr(), bytes.len(), digest.as_mut_ptr()) };
    digest
}

impl MblHeader {
    fn decode(log: &[u8], h: &SepHandoff) -> Result<Self> {
        let head = log.get(..HEADER).ok_or(EINVAL)?;
        let word = |i: usize| u32::from_le_bytes([head[i], head[i + 1], head[i + 2], head[i + 3]]);
        let count = word(12) as usize;
        let total_bytes = word(20) as usize;
        if &head[..8] != b"AURMBL01"
            || word(8) != 1
            || count == 0
            || word(16) != h.csr_slot_flags
            || total_bytes != h.mbl_size
            || count.checked_mul(ENTRY).and_then(|n| n.checked_add(HEADER)) != Some(total_bytes)
            || head[24..40] != h.csr_slot_uuid
            || head[40..] != h.csr_digest
        {
            return Err(EINVAL);
        }
        Ok(Self { total_bytes })
    }

    // Validate the event independently of its digest. The hashed component
    // name includes its terminator, but excludes the remaining zero padding.
    fn event_name(entry: &[u8], sequence: u32) -> Result<&[u8]> {
        let entry: &[u8; ENTRY] = entry.try_into().map_err(|_| EINVAL)?;
        let event_type = u32::from_le_bytes(entry[4..8].try_into().map_err(|_| EINVAL)?);
        let name = &entry[64..];
        let end = name.iter().position(|&c| c == 0).ok_or(EINVAL)?;
        if entry[..4] != sequence.to_le_bytes()
            || !(1..=9).contains(&event_type)
            || end == 0
            || !name[..end].is_ascii()
            || name[end..].iter().any(|&c| c != 0)
        {
            return Err(EINVAL);
        }
        Ok(&name[..=end])
    }

    fn parse(log: &[u8], h: &SepHandoff) -> Result<Self> {
        let Self { total_bytes } = Self::decode(log, h)?;
        if log.len() != total_bytes {
            return Err(EINVAL);
        }
        let entries = &log[HEADER..];
        let mut hashes = KVec::new();
        for (i, entry) in entries.chunks_exact(ENTRY).enumerate() {
            let name = Self::event_name(entry, i as u32)?;
            // SHA-384(domain || type_le || verdict_le || name_z || component_sha384).
            let mut event = [0u8; 14 + 8 + 64 + 48];
            event[..14].copy_from_slice(b"AURORA-MBL-V1\0");
            event[14..22].copy_from_slice(&entry[4..12]);
            let at = 22 + name.len();
            event[22..at].copy_from_slice(name);
            event[at..at + 48].copy_from_slice(&entry[16..64]);
            hashes.extend_from_slice(&sha384(&event[..at + 48]), GFP_KERNEL)?;
        }
        if sha384(&hashes) != h.csr_digest {
            return Err(EINVAL);
        }
        Ok(Self { total_bytes })
    }
}

extern "C" {
    fn sep_copy_mbl(pa: u64, out: *mut u8, size: usize) -> i32;
    fn sep_check_dma(dev: *mut core::ffi::c_void, pa: u64, iova: u64, size: usize) -> i32;
    fn sep_map_ool(dev: *mut core::ffi::c_void, pa: u64, size: usize) -> *mut u8;
    fn sep_unmap_ool(ptr: *mut u8);
    fn sep_handoff_publish(dev: *mut core::ffi::c_void, log: *const u8, size: usize) -> i32;
    fn sep_handoff_unpublish(dev: *mut core::ffi::c_void);
}

impl HandoffRegion {
    fn check(&self, dev: &device::Device) -> Result<()> {
        // SAFETY: the device is live, the shim only queries its DMA domain.
        to_result(unsafe { sep_check_dma(dev.as_raw().cast(), self.pa, self.iova, self.size) })
    }
}

// Inherited pages and translations are firmware reservations. Only the
// temporary CPU mapping belongs to this driver.
pub(crate) enum Buffer {
    Allocated(shmem::ShMem),
    Inherited(Mapping),
}

// Only inherit() can construct a live mapping.
pub(crate) struct Mapping {
    ptr: *mut u8,
    iova: u64,
    size: usize,
}

impl Buffer {
    fn inherit(dev: &device::Device, region: HandoffRegion) -> Result<Self> {
        region.check(dev)?;
        // SAFETY: checked reserved, disjoint and device mapped above.
        let ptr = unsafe { sep_map_ool(dev.as_raw().cast(), region.pa, region.size) };
        if ptr.is_null() {
            return Err(ENOMEM);
        }
        Ok(Self::Inherited(Mapping {
            ptr,
            iova: region.iova,
            size: region.size,
        }))
    }

    pub(crate) fn dma_address(&self) -> u64 {
        match self {
            Self::Allocated(buf) => buf.dma_address(),
            Self::Inherited(m) => m.iova,
        }
    }

    /// # Safety
    /// The caller must exclude writes by the enclave and host until the borrow ends.
    pub(crate) unsafe fn as_ref(&self) -> &[u8] {
        // SAFETY: both variants own the CPU mapping for the borrow. Caller
        // provides the same exclusion as dma::Coherent::as_ref.
        unsafe {
            match self {
                Self::Allocated(buf) => buf.as_ref(),
                Self::Inherited(m) => core::slice::from_raw_parts(m.ptr, m.size),
            }
        }
    }

    /// # Safety
    /// The caller must have exclusive access, including against the enclave.
    #[allow(clippy::mut_from_ref)]
    pub(crate) unsafe fn as_mut(&self) -> &mut [u8] {
        // SAFETY: as above, with exclusive access guaranteed by the caller.
        unsafe {
            match self {
                Self::Allocated(buf) => buf.as_mut(),
                Self::Inherited(m) => core::slice::from_raw_parts_mut(m.ptr, m.size),
            }
        }
    }
}

impl Drop for Mapping {
    fn drop(&mut self) {
        // SAFETY: paired exactly once with sep_map_ool.
        unsafe { sep_unmap_ool(self.ptr) };
    }
}

impl crate::SepData {
    pub(crate) fn publish_handoff(&self) -> Result<()> {
        let log = self
            .handoff
            .as_ref()
            .map_or(&[][..], |h| &h.measured_boot_log[..]);
        // SAFETY: SepDriver holds this Arc and drains sysfs before dropping
        // it. The validated log is immutable for the whole registration.
        to_result(unsafe { sep_handoff_publish(self.dev.as_raw().cast(), log.as_ptr(), log.len()) })
    }

    pub(crate) fn unpublish_handoff(&self) {
        // SAFETY: called once on the same device before SepData is released.
        unsafe { sep_handoff_unpublish(self.dev.as_raw().cast()) };
    }
}

#[cfg(CONFIG_APPLE_SEP_KUNIT_TEST)]
#[::kernel::macros::kunit_tests(apple_sep_handoff)]
mod tests {
    use super::*;

    // verify_attestation.py build_measured_boot_log([(1, 2, 3, "aura", bytes(range(48)))])
    const DIGEST: [u8; 48] = [
        0x4f, 0x13, 0xb1, 0xc6, 0x42, 0x0e, 0x7f, 0xfe, 0xfa, 0x08, 0x6f, 0x1c, 0x97, 0x90, 0x46,
        0x0c, 0x6f, 0xbd, 0xba, 0xf6, 0x20, 0x89, 0x01, 0x9b, 0x75, 0x7e, 0xd2, 0x11, 0xa8, 0xee,
        0x3d, 0x40, 0xcb, 0xd2, 0xfc, 0x94, 0x76, 0x77, 0x93, 0x13, 0xa3, 0x69, 0xbb, 0xba, 0xe7,
        0xec, 0xf8, 0x1c,
    ];

    fn fixture(key: &CStr) -> Result<&'static [u8]> {
        Ok(match key.to_bytes() {
            b"version" => &[0, 0, 0, 1],
            b"flags" => &[0, 0, 0, 15],
            b"shmem-size" => &[0, 4, 0, 0],
            b"xarm-size" | b"sks-size" => &[0, 0, 0x80, 0],
            b"shmem-pa" => &[0, 0, 0, 8, 0, 1, 0, 0],
            b"shmem-iova" => &[0, 0, 0, 0, 0, 1, 0, 0],
            b"xarm-in-pa" => &[0, 0, 0, 8, 0, 5, 0, 0],
            b"xarm-in-iova" => &[0, 0, 0, 0, 0, 5, 0, 0],
            b"xarm-out-pa" => &[0, 0, 0, 8, 0, 6, 0, 0],
            b"xarm-out-iova" => &[0, 0, 0, 0, 0, 6, 0, 0],
            b"sks-in-pa" => &[0, 0, 0, 8, 0, 7, 0, 0],
            b"sks-in-iova" => &[0, 0, 0, 0, 0, 7, 0, 0],
            b"sks-out-pa" => &[0, 0, 0, 8, 0, 8, 0, 0],
            b"sks-out-iova" => &[0, 0, 0, 0, 0, 8, 0, 0],
            b"discovered-endpoints" => &[0, 0x13, 0x12, 0x15, 0x14],
            b"discovered-messages" => &[
                0x70, 0x6e, 0x6f, 0x6e, 0x15, 0, 0, 0xfd, 0x68, 0x69, 0x62, 0x65, 0x14, 0, 0, 0xfd,
                0x05, 0x05, 0x07, 0x07, 0x15, 1, 0, 0xfd, 0x01, 0x01, 0x01, 0x01, 0x14, 1, 0, 0xfd,
            ],
            b"sks-seq" => &[0, 0, 1, 2],
            b"mbl-pa" => &[0, 0, 0, 8, 0, 9, 0, 0],
            b"mbl-size" => &[0, 0, 0, 216],
            b"csr-slot-uuid" => &SLOT_UUID,
            b"csr-slot-flags" => &[0, 0, 0, 6],
            b"csr-digest" => &DIGEST,
            _ => return Err(EINVAL),
        })
    }

    #[test]
    fn parse_big_endian_descriptor() -> Result {
        let h = SepHandoff::parse(fixture)?;
        assert!(h.shmem_live() && h.csr_locked());
        assert_eq!(h.sks_seq, 258);
        assert_eq!(h.shmem.pa, 0x8_0001_0000);
        assert_eq!(h.sks[1].iova, 0x80000);
        assert_eq!(h.endpoints.as_slice(), &[0, 0x13, 0x12, 0x15, 0x14]);
        Ok(())
    }

    #[test]
    fn reject_bad_descriptors() {
        let bad = |name: &CStr, value: &[u8]| {
            SepHandoff::parse(|k| if k == name { Ok(value) } else { fixture(k) }).is_err()
        };
        assert!(bad(c"version", &[0, 0, 0, 2]));
        assert!(bad(c"flags", &[0, 0, 0, 31]));
        assert!(bad(c"flags", &[0, 0, 0, 14]));
        assert!(bad(c"flags", &[0, 0, 0, 8]));
        assert!(bad(c"mbl-size", &215u32.to_be_bytes()));
        assert!(bad(c"mbl-size", &0x4001u32.to_be_bytes()));
        assert!(bad(c"shmem-pa", &[0; 4]));
        assert!(bad(c"shmem-size", &[0; 4]));
        assert!(bad(c"xarm-size", &[0, 0, 0x40, 0]));
        assert!(bad(c"sks-in-pa", &[0, 0, 0, 8, 0, 5, 0, 0]));
        assert!(bad(c"sks-in-iova", &[0, 0, 0, 0, 0, 4, 0, 0]));
        assert!(bad(c"sks-out-pa", &0xffff_ffff_ffff_c000u64.to_be_bytes()));
        assert!(bad(c"sks-out-iova", &(1u64 << 44).to_be_bytes()));
        assert!(bad(c"mbl-pa", &[0, 0, 0, 8, 0, 8, 0, 0]));
        assert!(bad(c"mbl-pa", &[0, 0, 0, 8, 0, 9, 0, 1]));
        assert!(bad(c"csr-slot-uuid", &[0; 16]));
        assert!(bad(c"csr-digest", &[0; 47]));
        assert!(bad(c"flags", &[0, 0, 0, 7]));
        for flags in [1u32, 2, 4, 7, 0x0e, 0x10006, u32::MAX] {
            assert!(bad(c"csr-slot-flags", &flags.to_be_bytes()));
        }
        assert!(!bad(c"discovered-messages", &[]));
        assert!(bad(c"discovered-messages", &[0; 7]));
        let mut raw = [0; 65 * 8];
        for chunk in raw.chunks_exact_mut(8) {
            chunk.copy_from_slice(&0x1501_00fdu64.to_be_bytes());
        }
        assert!(!bad(c"discovered-messages", &raw[..64 * 8]));
        assert!(bad(c"discovered-messages", &raw));
        raw[15] = 0;
        assert!(bad(c"discovered-messages", &raw[..16]));
        for msg0 in [0x1500_00feu64, 0x1502_00fd, 0x1601_00fd] {
            assert!(bad(c"discovered-messages", &msg0.to_be_bytes()));
        }
        assert!(!bad(c"csr-slot-flags", &[0; 4]));
        assert!(bad(c"discovered-endpoints", &[0x13, 0x13, 0x12]));
        assert!(bad(c"discovered-endpoints", &[0x13]));
    }

    #[test]
    fn info_reports_both_lock_modes() -> Result {
        let mut expected = [0u8; 96];
        expected[0] = 1;
        assert_eq!(
            crate::attest::encode_info(false, false, false, None),
            expected
        );
        expected[16] = 1;
        expected[20] = 1;
        expected[28..44].copy_from_slice(&SLOT_UUID);
        expected[48..].copy_from_slice(&DIGEST);
        for flags in [0u32, 6] {
            let be = flags.to_be_bytes();
            let h = SepHandoff::parse(|k| {
                if k == c"csr-slot-flags" {
                    Ok(&be)
                } else {
                    fixture(k)
                }
            })?;
            expected[44..48].copy_from_slice(&flags.to_le_bytes());
            assert_eq!(
                crate::attest::encode_info(false, false, false, Some(&h)),
                expected
            );
        }
        Ok(())
    }

    #[test]
    fn replay_pnon_and_hibe() -> Result {
        use crate::{hibe, pnon};

        let h = SepHandoff::parse(fixture)?;
        let mut replayed = [(0, 0, 0); 4];
        let mut count = 0;
        h.replay(|msg, f| {
            assert_eq!(msg.msg1, 0);
            if let Some(slot) = replayed.get_mut(count) {
                *slot = (f.param, f.ty, f.data_lo);
            }
            count += 1;
        });
        assert_eq!(count, 4);
        let descriptor = proto::DISCOVER_TYPE_DESCRIPTOR;
        let config = proto::DISCOVER_TYPE_CONFIG;
        assert_eq!(replayed[0], (pnon::EP_PNON, descriptor, pnon::PNON_NAME));
        assert_eq!(replayed[1], (hibe::EP_HIBE, descriptor, hibe::HIBE_NAME));
        assert_eq!(replayed[2], (pnon::EP_PNON, config, 0x0505_0707));
        assert_eq!(replayed[3], (hibe::EP_HIBE, config, hibe::HIBE_LAYOUT));
        assert_eq!(pnon::ool_sizes(replayed[2].2), Some((0x1c000, 0x14000)));
        Ok(())
    }

    #[test]
    fn require_canonical_events_before_hashing() -> Result {
        let mut event = [0u8; ENTRY];
        event[64] = b'a';
        for ty in 1u32..=9 {
            event[4..8].copy_from_slice(&ty.to_le_bytes());
            assert_eq!(MblHeader::event_name(&event, 0)?, b"a\0");
        }
        for ty in [0u32, 10, 257] {
            event[4..8].copy_from_slice(&ty.to_le_bytes());
            assert!(MblHeader::event_name(&event, 0).is_err());
        }
        event[4..8].copy_from_slice(&1u32.to_le_bytes());
        assert!(MblHeader::event_name(&event, 1).is_err());
        event[64] = 0xff;
        assert!(MblHeader::event_name(&event, 0).is_err());
        event[64] = 0;
        assert!(MblHeader::event_name(&event, 0).is_err());
        event[64..].fill(b'a');
        assert!(MblHeader::event_name(&event, 0).is_err());
        event[65] = 0;
        assert!(MblHeader::event_name(&event, 0).is_err());
        Ok(())
    }

    #[test]
    fn validate_log_and_replay() -> Result {
        let h = SepHandoff::parse(fixture)?;
        let mut log = [0u8; HEADER + ENTRY];
        log[..8].copy_from_slice(b"AURMBL01");
        log[8] = 1;
        log[12] = 1;
        log[16] = 6;
        log[20] = 216;
        log[24..40].copy_from_slice(&SLOT_UUID);
        log[40..88].copy_from_slice(&DIGEST);
        log[92] = 1;
        log[96] = 2;
        log[100] = 3;
        for (i, byte) in log[104..152].iter_mut().enumerate() {
            *byte = i as u8;
        }
        log[152..156].copy_from_slice(b"aura");
        assert_eq!(MblHeader::parse(&log, &h)?.total_bytes, 216);
        let mut padded = [0; HEADER + ENTRY + 1];
        padded[..log.len()].copy_from_slice(&log);
        assert!(MblHeader::parse(&padded, &h).is_err());
        let mut ro = SepHandoff::parse(|k| {
            if k == c"csr-slot-flags" {
                Ok(&[0; 4])
            } else {
                fixture(k)
            }
        })?;
        assert!(ro.csr_locked());
        assert!(MblHeader::parse(&log, &ro).is_err());
        log[16] = 0;
        MblHeader::parse(&log, &ro)?;
        ro.mbl_size += 1;
        assert!(MblHeader::parse(&log, &ro).is_err());
        log[16] = 6;
        assert!(MblHeader::parse(&log[..87], &h).is_err());
        assert!(MblHeader::parse(&log[..215], &h).is_err());
        for at in [0, 8, 12, 15, 16, 20, 24, 40, 88, 92, 96, 104, 152, 157] {
            log[at] ^= 1;
            assert!(MblHeader::parse(&log, &h).is_err());
            log[at] ^= 1;
        }
        Ok(())
    }
}
