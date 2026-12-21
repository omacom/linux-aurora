// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Exact GPU firmware identity.
//!
//! A build is the SHA-256 of the loaded TEXT with the 8 entropy bytes of its entropy records
//! (`GKTS` and `ECAP`, each a tag, the length 8 and the bytes) zeroed, plus the TEXT and DATA
//! sizes and the records' offsets. One TEXT region can hold several firmware roles back to back
//! (two GPU roles' TEXT loaded one after the other), each with its own pair of records. A build
//! can also name other ranges the boot loader fills (two sections it patches with the boot
//! arguments and the image header's load fields, which can change from boot to boot); they are
//! zeroed too, so the digest is that of the firmware's TEXT with the same ranges zeroed. An
//! unknown build is refused with its measured identity, so nothing is written to a firmware the
//! driver was not written for.

use core::ops::Range;
use kernel::{bindings, device, fmt, prelude::*};

/// A qualified GPU firmware build, identified by its loaded TEXT.
pub(crate) struct FirmwareBuild {
    pub(crate) name: &'static str,
    pub(crate) text_size: u64,
    pub(crate) data_size: u64,
    /// Offsets of each role's GKTS and ECAP entropy records in TEXT, in TEXT order; their 8
    /// entropy bytes are zeroed before hashing.
    pub(crate) entropy: &'static [[u32; 2]],
    /// Other (offset, length) ranges of TEXT the boot loader fills, zeroed before hashing.
    pub(crate) boot_filled: &'static [(u32, u32)],
    pub(crate) text_sha256: [u8; 32],
}

extern "C" {
    fn asahi_fw_sha256(data: *const u8, len: usize, out: *mut u8);
}

/// SHA-256 (`sha256()`).
pub(crate) fn sha256(data: &[u8]) -> [u8; 32] {
    let mut out = [0u8; 32];
    // SAFETY: `data` is valid for its length and `out` holds the 32-byte digest.
    unsafe { asahi_fw_sha256(data.as_ptr(), data.len(), out.as_mut_ptr()) };
    out
}

/// Lowercase hex of a byte string, as `%*phN` prints it.
pub(crate) struct Hex<'a>(pub(crate) &'a [u8]);

impl fmt::Display for Hex<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        for b in self.0 {
            write!(f, "{:02x}", b)?;
        }
        Ok(())
    }
}

/// Copies `size` bytes at physical `phys`, a range outside the kernel's System RAM, into a
/// private copy through a temporary write-combined mapping.
pub(crate) fn copy_physical(phys: u64, size: usize) -> Result<KVVec<u8>> {
    // SAFETY: memremap() of a boot-loader range creates a temporary mapping; it has no other
    // side effects.
    let map = unsafe { bindings::memremap(phys, size, bindings::MEMREMAP_WC as usize) };
    if map.is_null() {
        return Err(ENOMEM);
    }
    let copy = KVVec::from_elem(0u8, size, GFP_KERNEL).map(|mut copy| {
        // SAFETY: `map` is a live mapping of `size` bytes and `copy` holds `size` bytes; the two do
        // not overlap.
        unsafe { core::ptr::copy_nonoverlapping(map as *const u8, copy.as_mut_ptr(), size) };
        copy
    });
    // SAFETY: `map` came from memremap() above and is not used afterwards.
    unsafe { bindings::memunmap(map) };
    Ok(copy?)
}

/// Entropy record tags, in TEXT order within a role.
const ENTROPY_TAGS: [[u8; 4]; 2] = [*b"GKTS", *b"ECAP"];

/// Firmware roles one TEXT region can hold.
const MAX_ROLES: usize = 2;

/// The record (tag, then the length 8) that holds a role's entropy of `tag`.
fn record(tag: [u8; 4]) -> [u8; 8] {
    let mut record = [0u8; 8];
    record[..4].copy_from_slice(&tag);
    record[4..].copy_from_slice(&8u32.to_le_bytes());
    record
}

/// Whether `image` holds a whole entropy record of `tag` at `off`: the tag, the length 8 and the
/// 8 entropy bytes, all inside `image`.
fn record_at(image: &[u8], off: usize, tag: [u8; 4]) -> bool {
    off.checked_add(16)
        .and_then(|end| image.get(off..end))
        .is_some_and(|whole| whole[..8] == record(tag))
}

/// The SHA-256 of `image` with the 8 entropy bytes of the records at `at` (one GKTS/ECAP pair
/// per role) and the `filled` ranges zeroed, or `None` if a record or range is not there.
/// `image` is left as it was.
fn digest_at(image: &mut [u8], at: &[[u32; 2]], filled: &[(u32, u32)]) -> Option<[u8; 32]> {
    if at.is_empty() || at.len() > MAX_ROLES {
        return None;
    }
    if !filled.is_empty() {
        for (off, tag) in at.iter().flat_map(|pair| pair.iter().zip(ENTROPY_TAGS)) {
            if !record_at(image, *off as usize, tag) {
                return None;
            }
        }
        let mut copy = KVVec::from_elem(0u8, image.len(), GFP_KERNEL).ok()?;
        copy.copy_from_slice(image);
        for off in at.iter().flatten() {
            copy[*off as usize + 8..*off as usize + 16].fill(0);
        }
        for &(off, len) in filled {
            let off = off as usize;
            copy.get_mut(off..off.checked_add(len as usize)?)?.fill(0);
        }
        return Some(sha256(&copy));
    }
    let records = || {
        at.iter()
            .flat_map(|pair| pair.iter().map(|&off| off as usize).zip(ENTROPY_TAGS))
    };
    let mut saved = [[0u8; 8]; 2 * MAX_ROLES];
    for ((off, tag), save) in records().zip(saved.iter_mut()) {
        if !record_at(image, off, tag) {
            return None;
        }
        save.copy_from_slice(&image[off + 8..off + 16]);
    }
    for (off, _) in records() {
        image[off + 8..off + 16].fill(0);
    }
    let digest = sha256(image);
    for ((off, _), save) in records().zip(saved) {
        image[off + 8..off + 16].copy_from_slice(&save);
    }
    Some(digest)
}

/// The entropy records of each role found in `image`, to report an unknown build: each GKTS
/// record with the first ECAP record after it, at most [`MAX_ROLES`] pairs.
struct Records {
    at: [[u32; 2]; MAX_ROLES],
    roles: usize,
}

impl Records {
    fn find(image: &[u8]) -> Option<Records> {
        let [gkts, ecap] = ENTROPY_TAGS.map(record);
        let mut found = Records {
            at: [[0; 2]; MAX_ROLES],
            roles: 0,
        };
        let mut from = 0;
        while found.roles < MAX_ROLES {
            let Some(g) = image.get(from..)?.windows(8).position(|w| w == gkts) else {
                break;
            };
            let g = from + g;
            let Some(e) = image.get(g + 8..)?.windows(8).position(|w| w == ecap) else {
                break;
            };
            let e = g + 8 + e;
            // A record whose entropy bytes run past TEXT is no record ([`record_at`]).
            if !record_at(image, g, ENTROPY_TAGS[0]) || !record_at(image, e, ENTROPY_TAGS[1]) {
                break;
            }
            found.at[found.roles] = [u32::try_from(g).ok()?, u32::try_from(e).ok()?];
            found.roles += 1;
            from = e + 8;
        }
        (found.roles > 0).then_some(found)
    }

    fn as_slice(&self) -> &[[u32; 2]] {
        &self.at[..self.roles]
    }
}

/// Finds an exact identity, measuring each candidate at its own entropy offsets.
fn lookup(
    builds: &'static [FirmwareBuild],
    text_size: u64,
    data_size: u64,
    mut digest: impl FnMut(&FirmwareBuild) -> Option<[u8; 32]>,
) -> Option<&'static FirmwareBuild> {
    builds.iter().find(|build| {
        build.text_size == text_size
            && build.data_size == data_size
            && digest(build) == Some(build.text_sha256)
    })
}

/// A private, stable copy of a loaded TEXT, with the size of its DATA.
pub(crate) struct Measured {
    text: KVVec<u8>,
    data_size: u64,
}

/// Copies the TEXT loaded at `text` (DATA `data_size` bytes) twice, before any firmware-visible
/// write, and keeps the copy if both agree (`EAGAIN` if the TEXT changed meanwhile).
pub(crate) fn measure(text: Range<u64>, data_size: u64) -> Result<Measured> {
    let size = usize::try_from(text.end.checked_sub(text.start).ok_or(EINVAL)?)?;
    let copy = copy_physical(text.start, size)?;
    let again = copy_physical(text.start, size)?;
    if copy.as_slice() != again.as_slice() {
        return Err(EAGAIN);
    }
    Ok(Measured {
        text: copy,
        data_size,
    })
}

impl Measured {
    /// The build among `builds` this TEXT is exactly, if any.
    pub(crate) fn find(
        &mut self,
        builds: &'static [FirmwareBuild],
    ) -> Option<&'static FirmwareBuild> {
        let text_size = self.text.len() as u64;
        let text = &mut self.text;
        lookup(builds, text_size, self.data_size, |build| {
            digest_at(&mut text[..], build.entropy, build.boot_filled)
        })
    }

    /// The measured identity, to report a build that is not admitted: normalized as the first
    /// of `builds` with this TEXT size would be, else with only its entropy records zeroed.
    pub(crate) fn identity(
        &mut self,
        builds: impl IntoIterator<Item = &'static FirmwareBuild>,
    ) -> Identity {
        let text_size = self.text.len() as u64;
        let filled = builds
            .into_iter()
            .find(|build| build.text_size == text_size && !build.boot_filled.is_empty())
            .map_or(&[][..], |build| build.boot_filled);
        let records = Records::find(&self.text);
        let digest = records
            .as_ref()
            .and_then(|r| digest_at(&mut self.text, r.as_slice(), filled));
        Identity {
            text_size,
            data_size: self.data_size,
            filled: filled.len(),
            measured: records.zip(digest),
        }
    }
}

/// A measured identity, as a pinned [`FirmwareBuild`] would state it.
pub(crate) struct Identity {
    text_size: u64,
    data_size: u64,
    /// How many boot-filled ranges were zeroed besides the entropy.
    filled: usize,
    measured: Option<(Records, [u8; 32])>,
}

/// Where an image-info header can be in TEXT: the 14.x images, and the later ones.
const IMAGE_INFO: [usize; 2] = [0x4200, 0x200];

/// The UUID in `text`'s image-info header (a branch, the magic `uuid`, version 5), if it has one.
fn image_uuid(text: &[u8]) -> Option<&[u8; 16]> {
    IMAGE_INFO.into_iter().find_map(|at| {
        let header = text.get(at..at + 0x24)?;
        (header[4..12] == *b"uuid\x05\0\0\0")
            .then(|| header[0x14..].try_into().ok())
            .flatten()
    })
}

/// The UUID of a loaded image, as a load command or the original ADT prints it.
struct Uuid<'a>(Option<&'a [u8; 16]>);

impl fmt::Display for Uuid<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let Some(uuid) = self.0 else {
            return f.write_str("unknown");
        };
        for (i, b) in uuid.iter().enumerate() {
            if matches!(i, 4 | 6 | 8 | 10) {
                f.write_str("-")?;
            }
            write!(f, "{:02X}", b)?;
        }
        Ok(())
    }
}

impl fmt::Display for Identity {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "TEXT {:#x} DATA {:#x}", self.text_size, self.data_size)?;
        let Some((records, digest)) = &self.measured else {
            return write!(f, " has no entropy records");
        };
        write!(f, " entropy")?;
        for (i, [gkts, ecap]) in records.as_slice().iter().enumerate() {
            write!(
                f,
                "{}{:#x}/{:#x}",
                if i == 0 { " " } else { "," },
                gkts,
                ecap
            )?;
        }
        if self.filled != 0 {
            write!(f, " ({} boot-filled ranges zeroed)", self.filled)?;
        }
        write!(f, " sha256 ")?;
        fmt::Display::fmt(&Hex(digest), f)
    }
}

/// Selects a fallback build when no pinned digest matches: requires exact TEXT and DATA sizes.
/// Returns `None` for empty tables, zero-sized firmware regions, or any size mismatch.
#[cfg_attr(not(CONFIG_DRM_ASAHI_G16), allow(dead_code))]
fn fallback(
    builds: &'static [FirmwareBuild],
    text_size: u64,
    data_size: u64,
) -> Option<&'static FirmwareBuild> {
    if builds.is_empty() || text_size == 0 || data_size == 0 {
        return None;
    }
    builds
        .iter()
        .rfind(|build| build.text_size == text_size && build.data_size == data_size)
}

/// Identifies the firmware build loaded at `text` (DATA `data_size` bytes) among `builds`,
/// before any firmware-visible write. Prefers an exact SHA-256 match and falls back with a
/// warning only to a build with identical TEXT and DATA sizes when no pinned digest matches.
#[cfg_attr(not(CONFIG_DRM_ASAHI_G16), allow(dead_code))]
#[inline(never)]
pub(crate) fn identify(
    dev: &device::Device,
    text: Range<u64>,
    data_size: u64,
    builds: &'static [FirmwareBuild],
) -> Result<&'static FirmwareBuild> {
    let mut measured = measure(text, data_size).inspect_err(|e| {
        if *e == EAGAIN {
            dev_err!(dev, "GPU firmware TEXT changed while it was measured\n");
        }
    })?;
    let found = measured.find(builds);
    // Normalized as the build it is, else as `identity()` reports an unknown one.
    let identity = measured.identity(found.map_or(builds, core::slice::from_ref));
    dev_info!(
        dev,
        "GPU firmware image: UUID {}, {}\n",
        Uuid(image_uuid(&measured.text)),
        identity
    );
    if let Some(build) = found {
        dev_info!(dev, "GPU firmware build: {}\n", build.name);
        return Ok(build);
    }
    if let Some(build) = fallback(builds, measured.text.len() as u64, data_size) {
        dev_warn!(
            dev,
            "GPU firmware build not in hash table ({}); falling back to {}\n",
            identity,
            build.name
        );
        return Ok(build);
    }
    dev_err!(dev, "unsupported GPU firmware build: {}\n", identity);
    for build in builds {
        dev_err!(dev, "supported: {}\n", build.name);
    }
    Err(EINVAL)
}

#[kunit_tests(asahi_fwid)]
mod tests {
    use super::*;

    /// `roles` GKTS/ECAP pairs, at 0/32 within each 64 bytes.
    fn image<const N: usize>() -> [u8; N] {
        let mut image = [0x5a; N];
        for role in 0..N / 64 {
            for (off, tag) in [0usize, 32].into_iter().zip(ENTROPY_TAGS) {
                image[role * 64 + off..role * 64 + off + 8].copy_from_slice(&record(tag));
            }
        }
        image
    }

    #[test]
    fn entropy_is_normalized_without_changing_the_image() {
        let mut first = image::<64>();
        let original = first;
        let digest = digest_at(&mut first, &[[0, 32]], &[]).unwrap();
        assert_eq!(first, original);
        let mut second = first;
        second[8..16].fill(0xff);
        second[40..48].fill(0x01);
        assert_eq!(digest_at(&mut second, &[[0, 32]], &[]), Some(digest));
        second[63] ^= 1;
        assert_ne!(digest_at(&mut second, &[[0, 32]], &[]), Some(digest));
    }

    #[test]
    fn every_role_is_normalized() {
        let mut first = image::<128>();
        let original = first;
        let both = &[[0, 32], [64, 96]];
        let digest = digest_at(&mut first, both, &[]).unwrap();
        assert_eq!(first, original);
        let mut second = first;
        second[72..80].fill(0xff);
        second[104..112].fill(0x01);
        assert_eq!(digest_at(&mut second, both, &[]), Some(digest));
        // The second role's entropy is part of the digest unless its records are named.
        assert_ne!(
            digest_at(&mut second, &[[0, 32]], &[]),
            digest_at(&mut first, &[[0, 32]], &[])
        );
        second[127] ^= 1;
        assert_ne!(digest_at(&mut second, both, &[]), Some(digest));
        let found = Records::find(&first).unwrap();
        assert_eq!(found.as_slice(), both);
        assert_eq!(
            digest_at(&mut first, &[[0, 32], [64, 96], [0, 32]], &[]),
            None
        );
    }

    #[test]
    fn boot_filled_ranges_are_normalized() {
        let mut first = image::<128>();
        let original = first;
        let filled = &[(16, 8), (100, 28)];
        let digest = digest_at(&mut first, &[[0, 32]], filled).unwrap();
        assert_eq!(first, original);
        let mut second = first;
        second[16..24].fill(0x11);
        second[100..128].fill(0x22);
        assert_eq!(digest_at(&mut second, &[[0, 32]], filled), Some(digest));
        second[99] ^= 1;
        assert_ne!(digest_at(&mut second, &[[0, 32]], filled), Some(digest));
        assert_eq!(digest_at(&mut first, &[[0, 32]], &[(120, 9)]), None);
    }

    #[test]
    fn a_record_without_its_entropy_bytes_is_refused() {
        // The role's ECAP record is in the last 8 bytes, so it has no entropy bytes.
        let mut tail = image::<64>();
        tail[32..40].fill(0x5a);
        tail[56..64].copy_from_slice(&record(ENTROPY_TAGS[1]));
        let original = tail;
        assert_eq!(digest_at(&mut tail, &[[0, 56]], &[(16, 8)]), None);
        assert_eq!(digest_at(&mut tail, &[[0, 56]], &[]), None);
        assert_eq!(tail, original);
        assert!(Records::find(&tail).is_none());
        // An unknown build with a pinned build's TEXT size is reported, not a panic.
        static PINNED: [FirmwareBuild; 1] = [FirmwareBuild {
            name: "pinned",
            text_size: 64,
            data_size: 0,
            entropy: &[[0, 32]],
            boot_filled: &[(16, 8)],
            text_sha256: [0; 32],
        }];
        let mut text = KVVec::from_elem(0u8, tail.len(), GFP_KERNEL).unwrap();
        text.copy_from_slice(&tail);
        let mut measured = Measured { text, data_size: 0 };
        assert!(measured.find(&PINNED).is_none());
        assert!(measured.identity(&PINNED).measured.is_none());
    }

    #[test]
    fn malformed_records_are_refused_without_changing_the_image() {
        let mut image = image::<64>();
        assert_eq!(digest_at(&mut image, &[[0, 56]], &[]), None);
        assert_eq!(digest_at(&mut image, &[], &[]), None);
        image[36] = 7;
        let original = image;
        assert_eq!(digest_at(&mut image, &[[0, 32]], &[]), None);
        assert_eq!(image, original);
        assert!(Records::find(&image).is_none());
    }

    #[test]
    fn the_image_uuid_is_read_from_either_header() {
        let uuid: [u8; 16] = core::array::from_fn(|i| 0xa0 + i as u8);
        for at in IMAGE_INFO {
            let mut text = KVVec::from_elem(0u8, 0x4300, GFP_KERNEL).unwrap();
            assert!(image_uuid(&text).is_none());
            text[at + 4..at + 12].copy_from_slice(b"uuid\x05\0\0\0");
            text[at + 0x14..at + 0x24].copy_from_slice(&uuid);
            assert_eq!(image_uuid(&text), Some(&uuid));
            // Another header version, and a TEXT that ends inside the header.
            text[at + 8] = 6;
            assert!(image_uuid(&text).is_none());
            text[at + 8] = 5;
            assert!(image_uuid(&text[..at + 0x23]).is_none());
        }
    }

    fn measured(
        builds: &'static [FirmwareBuild],
        data_size: u64,
        entropy: &[[u32; 2]],
        digest: [u8; 32],
    ) -> Option<&'static FirmwareBuild> {
        lookup(builds, 0x60000, data_size, |build| {
            (build.entropy == entropy).then_some(digest)
        })
    }

    #[test]
    fn t6040_accepts_all_loaded_images() {
        let crate::g17::fw::variant::Firmware::Identified(builds) =
            crate::hw::t6040::CONFIG.firmware
        else {
            panic!("T6040 must identify its loaded firmware");
        };
        let build = builds.iter().find(|b| b.os_version == [26, 6, 2]).unwrap();
        let digests = [
            [
                0x03, 0xdf, 0x75, 0x48, 0x4a, 0x7f, 0xdd, 0x6e, 0x4b, 0x47, 0x7f, 0x95, 0x6c, 0xaa,
                0x5b, 0x44, 0x06, 0xdf, 0xff, 0x4d, 0x19, 0x17, 0x28, 0x62, 0x7f, 0x53, 0x10, 0xe0,
                0x63, 0x87, 0x6d, 0xcd,
            ],
            [
                0x19, 0x0c, 0xef, 0x19, 0x46, 0xa2, 0x3d, 0xfb, 0xde, 0x18, 0x05, 0x92, 0x62, 0x96,
                0x31, 0xc3, 0xb2, 0x8d, 0x05, 0x09, 0xa1, 0x7e, 0xb7, 0x61, 0x08, 0xb7, 0xc9, 0xa5,
                0x2a, 0xcc, 0xd9, 0xac,
            ],
            [
                0xd7, 0x25, 0x26, 0x4d, 0x48, 0x31, 0xb9, 0x5a, 0x5b, 0x8a, 0x37, 0x5a, 0xbf, 0x2f,
                0xb5, 0xcd, 0xfb, 0xd6, 0xd7, 0xcb, 0xc7, 0xf1, 0xba, 0xa2, 0xcc, 0x8b, 0x37, 0xee,
                0x5d, 0x6e, 0x5e, 0x98,
            ],
            [
                0x19, 0xd9, 0x97, 0x49, 0x3e, 0x00, 0x76, 0x3d, 0xe3, 0x1f, 0x40, 0x0a, 0x59, 0x2d,
                0x8a, 0xea, 0xe6, 0xbd, 0x11, 0x72, 0xc5, 0x85, 0x96, 0x61, 0x78, 0x1b, 0x42, 0x15,
                0xde, 0xbc, 0x87, 0x0b,
            ],
        ];
        for (i, digest) in digests.into_iter().enumerate() {
            let found = measured(build.images, 0x138000, &[[0x59839, 0x5991c]], digest).unwrap();
            // images[0] is the boot-filled rule entry; the per-board digests follow it.
            assert!(core::ptr::eq(found, &build.images[i + 1]));
            assert!(measured(build.images, 0x13c000, &[[0x59839, 0x5991c]], digest).is_none());
            assert!(measured(build.images, 0x138000, &[[0x5c8df, 0x5c9c2]], digest).is_none());
            assert!(lookup(build.images, 0x60001, 0x138000, |_| Some(digest)).is_none());
        }
        assert!(measured(build.images, 0x138000, &[[0x59839, 0x5991c]], [0; 32]).is_none());
    }

    #[test]
    fn t6040_25g83_zeroes_what_iboot_fills() {
        let crate::g17::fw::variant::Firmware::Identified(builds) =
            crate::hw::t6040::CONFIG.firmware
        else {
            panic!("T6040 must identify its loaded firmware");
        };
        let images = builds
            .iter()
            .find(|b| b.os_version == [26, 6, 2])
            .unwrap()
            .images;
        let filled = crate::hw::t6040::BOOT_FILLED_25G83;
        let build = &images[0];
        assert_eq!(build.boot_filled, filled);
        let [gkts, ecap] = build.entropy[0];
        assert!(filled
            .iter()
            .all(|&(offset, len)| u64::from(offset) + u64::from(len) <= build.text_size));
        // The header's per-boot word and DATA address, then one value per parameter record:
        // each follows its 8-byte tag and length, back to back from the GKTS record.
        assert_eq!(filled[..2], [(0x224, 4), (0x23c, 8)]);
        let mut next = gkts;
        for &(off, len) in &filled[2..filled.len() - 4] {
            assert_eq!(off, next + 8);
            next = off + len;
        }
        assert_eq!(next, 0x59839 + 0x231);
        assert!(filled.contains(&(gkts + 8, 8)));
        assert!(filled.contains(&(ecap + 8, 8)));
        // Then each tunable table's count byte and body, 0x350 bytes from its header.
        for (i, table) in [next, next + 0x350].into_iter().enumerate() {
            let at = filled.len() - 4 + 2 * i;
            assert_eq!(filled[at..at + 2], [(table + 3, 1), (table + 4, 0x34c)]);
        }
        // The rule entry's own digest resolves to it, and only on this DATA size and layout.
        let found = measured(images, 0x138000, &[[gkts, ecap]], build.text_sha256).unwrap();
        assert!(core::ptr::eq(found, build));
        assert!(measured(images, 0x13c000, &[[gkts, ecap]], build.text_sha256).is_none());
        assert!(measured(images, 0x138000, &[[0x5c8df, 0x5c9c2]], build.text_sha256).is_none());
    }

    #[test]
    fn t6040_26b123_zeroes_what_iboot_fills() {
        let crate::g17::fw::variant::Firmware::Identified(builds) =
            crate::hw::t6040::CONFIG.firmware
        else {
            panic!("T6040 must identify its loaded firmware");
        };
        let images = builds
            .iter()
            .find(|b| b.os_version == [27, 2, 0])
            .unwrap()
            .images;
        let filled = crate::hw::t604x::BOOT_FILLED_26B123;
        let build = &images[0];
        assert_eq!(build.boot_filled, filled);
        let [gkts, ecap] = build.entropy[0];
        assert!(filled
            .iter()
            .all(|&(offset, len)| u64::from(offset) + u64::from(len) <= build.text_size));
        // Same shape as 25G83: the header's per-boot word and DATA address, then one value per
        // parameter record back to back from the GKTS record, then the two tunable tables.
        assert_eq!(filled[..2], [(0x224, 4), (0x23c, 8)]);
        let mut next = gkts;
        for &(off, len) in &filled[2..filled.len() - 4] {
            assert_eq!(off, next + 8);
            next = off + len;
        }
        assert_eq!(next, 0x5d88c + 0x231);
        assert!(filled.contains(&(gkts + 8, 8)));
        assert!(filled.contains(&(ecap + 8, 8)));
        for (i, table) in [next, next + 0x350].into_iter().enumerate() {
            let at = filled.len() - 4 + 2 * i;
            assert_eq!(filled[at..at + 2], [(table + 3, 1), (table + 4, 0x34c)]);
        }
        // The rule entry's own digest resolves to it, and only on this DATA size and layout.
        let admit = |text, data, entropy: [[u32; 2]; 1]| {
            lookup(images, text, data, |b| {
                (b.entropy == entropy).then_some(build.text_sha256)
            })
        };
        assert!(core::ptr::eq(admit(0x64000, 0xcc000, [[gkts, ecap]]).unwrap(), build));
        assert!(admit(0x64000, 0x138000, [[gkts, ecap]]).is_none());
        assert!(admit(0x60000, 0xcc000, [[gkts, ecap]]).is_none());
        assert!(admit(0x64000, 0xcc000, [[0x59839, 0x5991c]]).is_none());
    }

    #[test]
    fn t6040_26b123_admits_only_its_image() {
        let crate::g17::fw::variant::Firmware::Identified(builds) =
            crate::hw::t6040::CONFIG.firmware
        else {
            panic!("T6040 must identify its loaded firmware");
        };
        assert_eq!(builds.len(), 2);
        let (g83, b123) = (&builds[0], &builds[1]);
        assert_eq!(b123.os_version, [27, 2, 0]);
        for image in b123.images {
            let digest = image.text_sha256;
            let found = lookup(b123.images, 0x64000, 0xcc000, |_| Some(digest));
            assert!(core::ptr::eq(found.unwrap(), image));
            assert!(lookup(g83.images, 0x64000, 0xcc000, |_| Some(digest)).is_none());
            assert!(lookup(b123.images, 0x60000, 0xcc000, |_| Some(digest)).is_none());
            assert!(lookup(b123.images, 0x64000, 0x138000, |_| Some(digest)).is_none());
        }
        for image in g83.images {
            let (digest, text, data) = (image.text_sha256, image.text_size, image.data_size);
            assert!(lookup(b123.images, text, data, |_| Some(digest)).is_none());
        }
        // 25G83 runs the base configuration; 26B123 runs the 26B123 graph for 2 clusters.
        assert!(g83.config.is_none());
        let config = b123.config.unwrap();
        assert_eq!(config.core_layout.cores, Some((2, 20)));
        let chip = config.chip.unwrap().v26b123.unwrap();
        assert_eq!(chip.clusters, 2);
        assert_eq!(chip.aon_sensors.len(), 3);
        assert!(chip.relative.is_none());
        assert!(chip
            .hardware_words
            .iter()
            .all(|&(offset, _)| offset % 4 == 0 && offset < 0x2850));
        assert!(chip
            .power_state_words
            .iter()
            .all(|&(offset, _)| offset % 4 == 0 && offset < 0x6d8));
        // T6041 keeps its graph unchanged.
        let crate::g17::fw::variant::Firmware::Identified(t6041) =
            crate::hw::t6041::CONFIG.firmware
        else {
            panic!("T6041 must identify its loaded firmware");
        };
        for build in &t6041[3..] {
            let chip = build.config.unwrap().chip.unwrap().v26b123.unwrap();
            assert!(chip.hardware_words.is_empty() && chip.power_state_words.is_empty());
        }
    }

    #[test]
    fn t6041_builds_admit_only_their_own_images() {
        let crate::g17::fw::variant::Firmware::Identified(builds) =
            crate::hw::t6041::CONFIG.firmware
        else {
            panic!("T6041 must identify its loaded firmware");
        };
        assert_eq!(builds.len(), 5);
        // Builds 1..=2 (25G83) and 3..=4 (26B123) admit the 40- and 32-core configurations.
        assert_eq!(builds[1].images.len(), builds[2].images.len());
        for (a, b) in builds[1].images.iter().zip(builds[2].images) {
            assert_eq!((a.entropy, a.text_sha256), (b.entropy, b.text_sha256));
        }
        assert_eq!(builds[3].images.len(), builds[4].images.len());
        for (a, b) in builds[3].images.iter().zip(builds[4].images) {
            assert_eq!((a.entropy, a.text_sha256), (b.entropy, b.text_sha256));
        }
        for (i, build) in builds[..2].iter().enumerate() {
            let other = &builds[1 - i];
            for image in build.images {
                let (entropy, digest) = (image.entropy, image.text_sha256);
                let found = measured(build.images, image.data_size, entropy, digest);
                assert!(core::ptr::eq(found.unwrap(), image));
                assert!(measured(other.images, image.data_size, entropy, digest).is_none());
                assert!(measured(builds[3].images, image.data_size, entropy, digest).is_none());
                assert!(measured(build.images, 0x13c000, entropy, digest).is_none());
            }
        }
        // The first 26B123 image is the shipped one, with what iBoot fills zeroed.
        let filled = crate::hw::t604x::BOOT_FILLED_26B123;
        let shipped = &builds[3].images[0];
        assert_eq!(shipped.boot_filled, filled);
        assert!(builds[3].images[1..].iter().all(|image| image.boot_filled.is_empty()));
        let [gkts, ecap] = shipped.entropy[0];
        assert_eq!(filled[..2], [(0x224, 4), (0x23c, 8)]);
        // One value per parameter record, each after its 8-byte tag and length, back to back.
        let mut next = gkts;
        for &(off, len) in &filled[2..filled.len() - 4] {
            assert_eq!(off, next + 8);
            next = off + len;
        }
        assert!(filled.contains(&(gkts + 8, 8)) && filled.contains(&(ecap + 8, 8)));
        // Then each tunable table's count byte and body.
        for (i, table) in [next, next + 0x350].into_iter().enumerate() {
            let at = filled.len() - 4 + 2 * i;
            assert_eq!(filled[at..at + 2], [(table + 3, 1), (table + 4, 0x34c)]);
        }
        for image in builds[3].images {
            let digest = image.text_sha256;
            let found = lookup(builds[3].images, image.text_size, image.data_size, |_| {
                Some(digest)
            });
            assert!(core::ptr::eq(found.unwrap(), image));
            assert!(
                lookup(builds[0].images, image.text_size, image.data_size, |_| Some(digest))
                    .is_none()
            );
            assert!(
                lookup(builds[1].images, image.text_size, image.data_size, |_| Some(digest))
                    .is_none()
            );
            assert!(lookup(builds[3].images, 0x60000, image.data_size, |_| Some(digest)).is_none());
        }
        // 25F84 uses CONFIG directly; 25G83 and 26B123 pair 40- and 32-core configurations.
        assert!(builds[0].config.is_none());
        let g83 = builds[1].config.unwrap();
        let map = &crate::hw::t6041::REGISTER_WINDOWS_25G83;
        assert_eq!(g83.windows.len(), map.len());
        for (window, expected) in g83.windows.iter().zip(map.iter()) {
            assert_eq!((window.slot, window.va), (expected.slot, expected.va));
        }
        assert!(g83.reserved_slots.is_empty());
        // 25G83 does not run work on 40 cores with the 25F84 word +0x2610 = 1.
        let chip = g83.chip.unwrap();
        assert!(chip
            .hw_data_words
            .iter()
            .all(|&(offset, _, _)| offset != 0x2610));
        let cores = crate::hw::t6041::CONFIG.core_layout.cores;
        assert_eq!(g83.core_layout.cores, cores);
        assert_eq!(cores, Some((4, 40)));
        let g83_32 = builds[2].config.unwrap();
        assert_eq!(g83_32.core_layout.cores, Some((4, 32)));
        assert!(g83_32.reserved_slots.is_empty());
        assert_eq!(g83_32.windows.len(), map.len());
        let b123_40 = builds[3].config.unwrap();
        assert_eq!(b123_40.core_layout.cores, Some((4, 40)));
        // Both restart the GPU after a real sleep; without it every deep sleep is refused.
        assert!(b123_40.sleep_restart);
        let b123_32 = builds[4].config.unwrap();
        assert_eq!(b123_32.core_layout.cores, Some((4, 32)));
        assert!(b123_32.sleep_restart);
        assert_eq!(b123_32.windows.len(), map.len());
    }

    #[cfg(CONFIG_DRM_ASAHI_G16)]
    #[test]
    fn j713_accepts_all_loaded_images() {
        let builds = crate::g16::hw::t8132::CONFIG.firmware;
        let digests = [
            [
                0x5f, 0x65, 0xf6, 0x14, 0x58, 0x72, 0x54, 0x70, 0xb4, 0xb0, 0xc0, 0x20, 0x28, 0x47,
                0x7b, 0xf2, 0xea, 0x57, 0x3a, 0xfb, 0x4e, 0x0c, 0x49, 0x6e, 0xf9, 0x95, 0xe9, 0x6a,
                0xff, 0xb0, 0xd8, 0x6c,
            ],
            [
                0x3b, 0x36, 0x8e, 0xe4, 0x2d, 0xcc, 0xc6, 0x26, 0xe8, 0x49, 0x67, 0xff, 0x40, 0x87,
                0x64, 0x71, 0x0a, 0x64, 0xbf, 0xf1, 0x59, 0x4f, 0x3c, 0xfd, 0x2c, 0x6e, 0x4d, 0x34,
                0xd0, 0x65, 0x24, 0x8b,
            ],
            [
                0xd9, 0x61, 0x42, 0xd1, 0xef, 0x52, 0xaf, 0x13, 0x25, 0x08, 0xca, 0x06, 0xb7, 0xd0,
                0x14, 0x58, 0xe2, 0x91, 0x0b, 0x85, 0xc8, 0xd7, 0x55, 0x78, 0xbf, 0x01, 0xc8, 0x29,
                0x86, 0x8b, 0xc9, 0xcf,
            ],
        ];
        // builds[0] is the normalized entry; the per-board J713 entries follow it.
        let normalized = &builds[0];
        assert!(normalized
            .boot_filled
            .iter()
            .all(|&(offset, len)| u64::from(offset) + u64::from(len) <= normalized.text_size));
        let found = measured(
            builds,
            0x13c000,
            &[[0x5c8df, 0x5c9c2]],
            normalized.text_sha256,
        )
        .unwrap();
        assert!(core::ptr::eq(found, normalized));
        for (i, digest) in digests.into_iter().enumerate() {
            let found = measured(builds, 0x13c000, &[[0x5c8df, 0x5c9c2]], digest).unwrap();
            assert!(core::ptr::eq(found, &builds[i + 1]));
            assert!(measured(builds, 0x138000, &[[0x5c8df, 0x5c9c2]], digest).is_none());
        }
        assert!(measured(builds, 0x13c000, &[[0x5c8df, 0x5c9c2]], [0; 32]).is_none());
    }

    #[cfg(CONFIG_DRM_ASAHI_G16)]
    #[test]
    fn j773g_accepts_its_loaded_image() {
        let builds = crate::g16::hw::t8132::CONFIG.firmware;
        let digest = [
            0x91, 0x54, 0xc7, 0xf8, 0x4b, 0xce, 0x32, 0x15, 0x1e, 0x8a, 0x97, 0x41, 0x7d, 0x6a,
            0x20, 0x7a, 0x9e, 0xaf, 0x03, 0x54, 0xb4, 0xb8, 0xd6, 0xf0, 0x2a, 0xf5, 0x29, 0x95,
            0x40, 0xd3, 0xe8, 0x5a,
        ];
        let found = measured(builds, 0x13c000, &[[0x5c8df, 0x5c9c2]], digest).unwrap();
        assert_eq!(found.name, "Apple GFX 25G83 (normalized loaded image, J773g)");
        assert_eq!(found.boot_filled, &[(0x224, 4), (0x5c917, 8)]);
        assert!(measured(builds, 0x138000, &[[0x5c8df, 0x5c9c2]], digest).is_none());
    }

    #[cfg(CONFIG_DRM_ASAHI_G16)]
    #[test]
    fn t8132_25g83_b000_zeroes_what_iboot_fills() {
        let builds = crate::g16::hw::t8132::CONFIG.firmware;
        let filled = crate::g16::hw::t8132::BOOT_FILLED_25G83_B000;
        let build = builds.iter().find(|b| b.boot_filled == filled).unwrap();
        let [gkts, ecap] = build.entropy[0];
        // The header's per-boot word and DATA address, then one value per parameter record:
        // each follows its 8-byte tag and length, back to back from the GKTS record.
        assert_eq!(filled[..2], [(0x224, 4), (0x23c, 8)]);
        let mut next = gkts;
        for &(off, len) in &filled[2..filled.len() - 4] {
            assert_eq!(off, next + 8);
            next = off + len;
        }
        assert_eq!(next, 0x5c8df + 0x231);
        assert!(filled.contains(&(gkts + 8, 8)));
        assert!(filled.contains(&(ecap + 8, 8)));
        // Then each tunable table's count byte and body, 0x350 bytes from its header.
        for (i, table) in [next, next + 0x350].into_iter().enumerate() {
            let at = filled.len() - 4 + 2 * i;
            assert_eq!(filled[at..at + 2], [(table + 3, 1), (table + 4, 0x34c)]);
        }
        let found = measured(builds, 0x13c000, &[[gkts, ecap]], build.text_sha256).unwrap();
        assert!(core::ptr::eq(found, build));
        assert!(measured(builds, 0x138000, &[[gkts, ecap]], build.text_sha256).is_none());
    }

    #[cfg(CONFIG_DRM_ASAHI_G16)]
    #[test]
    fn t8122_26b123_zeroes_what_iboot_fills() {
        let builds = crate::g16::hw::t8122::CONFIG.firmware;
        let filled = crate::g16::hw::t8122::BOOT_FILLED_26B123;
        let build = builds.iter().find(|b| b.boot_filled == filled).unwrap();
        let [gkts, ecap] = build.entropy[0];
        assert!(filled
            .iter()
            .all(|&(offset, len)| u64::from(offset) + u64::from(len) <= build.text_size));
        // Header's per-boot word and DATA address, then one value per parameter record:
        // each follows its 8-byte tag and length, back to back from the GKTS record.
        assert_eq!(filled[..2], [(0x224, 4), (0x23c, 8)]);
        let mut next = gkts;
        for &(off, len) in &filled[2..filled.len() - 4] {
            assert_eq!(off, next + 8);
            next = off + len;
        }
        assert_eq!(next, 0x60f60 + 0x231);
        assert!(filled.contains(&(gkts + 8, 8)));
        assert!(filled.contains(&(ecap + 8, 8)));
        // Then each tunable table's count byte and body, 0x2d8 bytes from its header.
        for (i, table) in [next, next + 0x2d8].into_iter().enumerate() {
            let at = filled.len() - 4 + 2 * i;
            assert_eq!(filled[at..at + 2], [(table + 3, 1), (table + 4, 0x2d4)]);
        }
        // `measured` stands for a 0x60000 TEXT; this one is larger.
        let at = |data_size, digest| {
            lookup(builds, build.text_size, data_size, |b| {
                (b.entropy == [[gkts, ecap]]).then_some(digest)
            })
        };
        assert!(core::ptr::eq(at(0xbc000, build.text_sha256).unwrap(), build));
        assert!(at(0xb8000, build.text_sha256).is_none());
        assert!(at(0xbc000, [0; 32]).is_none());
    }

    #[cfg(CONFIG_DRM_ASAHI_G16)]
    #[test]
    fn t6031_26b123_zeroes_what_iboot_fills() {
        use crate::g16::hw::{t6030, t6031};
        let builds = t6031::CONFIG.firmware;
        let [build] = builds else {
            panic!("the J516c's build is the only one");
        };
        let filled = build.boot_filled;
        assert_eq!(filled, t6031::BOOT_FILLED_B000);
        let [gkts, ecap] = build.entropy[0];
        // The header's per-boot word and DATA address, then one value per parameter record:
        // each follows its 8-byte tag and length, back to back from the GKTS record.
        assert_eq!(filled[..2], [(0x224, 4), (0x23c, 8)]);
        let mut next = gkts;
        for &(off, len) in &filled[2..filled.len() - 4] {
            assert_eq!(off, next + 8);
            next = off + len;
        }
        assert_eq!(next, gkts + 0x231);
        assert!(filled.contains(&(gkts + 8, 8)));
        assert!(filled.contains(&(ecap + 8, 8)));
        // Then each tunable table's count byte and body, 0x2d8 bytes from its header.
        for (i, table) in [next, next + 0x2d8].into_iter().enumerate() {
            let at = filled.len() - 4 + 2 * i;
            assert_eq!(filled[at..at + 2], [(table + 3, 1), (table + 4, 0x2d4)]);
        }
        // The G15S records, value for value, at this image's place.
        let g15s = &t6030::CONFIG.firmware[0];
        assert_eq!(filled.len(), g15s.boot_filled.len());
        let moved = gkts - g15s.entropy[0][0];
        for (&(off, len), &(g15s_off, g15s_len)) in filled[2..].iter().zip(&g15s.boot_filled[2..]) {
            assert_eq!((off, len), (g15s_off + moved, g15s_len));
        }
        assert_eq!(
            (build.text_size, build.data_size),
            (g15s.text_size, g15s.data_size)
        );
        let at = &[[gkts, ecap]];
        let found = measured(builds, build.data_size, at, build.text_sha256).unwrap();
        assert!(core::ptr::eq(found, build));
        assert!(measured(builds, build.data_size, at, g15s.text_sha256).is_none());
        assert!(measured(builds, 0x12c000, at, build.text_sha256).is_none());
        let other = t6030::CONFIG.firmware;
        assert!(measured(other, build.data_size, at, build.text_sha256).is_none());
    }

    #[cfg(CONFIG_DRM_ASAHI_G16)]
    #[test]
    fn t6031_26b123_selects_four_cluster_initdata() {
        use crate::g16::hw::{t6030, t6031, FwAbi};

        let cfg = &t6031::CONFIG;
        let [layout] = cfg.layouts else {
            panic!("expected one G15C layout");
        };
        // G15S has the same handoff geometry. Selecting its InitData would
        // drop two voltage lanes and allocate a smaller context store.
        let peer = t6030::CONFIG.layouts[0];
        assert!(layout.matches(peer.handoff_version, peer.segment_vas, peer.segment_flags));
        assert!(layout.unknown().next().is_none());
        assert!(layout.unmeasured.is_empty());
        assert_eq!(layout.abi, FwAbi::V26B123G15C);
        assert_ne!(layout.initdata.version, peer.initdata.version);
        assert_eq!(layout.initdata.main_core_slots, Some(cfg.core_slots()));
        assert_eq!(layout.initdata.voltage_lanes, cfg.perf_tables);
        assert_eq!(layout.initdata.voltage_lanes, 4);
        assert_eq!(layout.abi.compute().context_store_size, 0x80000);
    }

    #[test]
    fn t6050_admits_only_its_pinned_image() {
        for cfg in [
            &crate::hw::t6050::CONFIG_ULTRA,
            &crate::hw::t6050::CONFIG_MAX,
            &crate::hw::t6050::CONFIG,
        ] {
            let crate::g17::fw::variant::Firmware::Identified(builds) = cfg.firmware else {
                panic!("an M5 board on bare metal must identify its loaded firmware");
            };
            t6050_admits_only(builds);
        }
    }

    #[test]
    fn m5_builds_name_their_layouts() {
        use crate::g17::fw::variant::{Firmware, M5Layouts};
        for cfg in [
            &crate::hw::t6050::CONFIG,
            &crate::hw::t6050::CONFIG_MAX,
            &crate::hw::t6050::CONFIG_ULTRA,
        ] {
            let Firmware::Identified(builds) = cfg.firmware else {
                panic!("the M5 Pro, Max and Ultra must identify their loaded firmware");
            };
            for (i, build) in builds.iter().enumerate() {
                // 27.2 (26B123) moved the InitData layouts; 27.3 (26C5035r) added a HW-data word.
                let layouts = if build.os_version >= [27, 3, 0] {
                    M5Layouts::V26C5035
                } else if build.os_version >= [27, 2, 0] {
                    M5Layouts::V26B123
                } else {
                    M5Layouts::V26A428
                };
                assert_eq!(build.variant.m5_layouts, Some(layouts));
                for other in &builds[i + 1..] {
                    assert_ne!(build.images[0].text_sha256, other.images[0].text_sha256);
                }
            }
        }
    }

    #[test]
    fn m5_ultra_identifies_each_build() {
        use crate::g17::fw::variant::{Firmware, M5Layouts};
        let Firmware::Identified(builds) = crate::hw::t6050::CONFIG_ULTRA.firmware else {
            panic!("the M5 Ultra must identify its loaded firmware");
        };
        t6050_admits_only(builds);
        let b123 = builds
            .iter()
            .find(|build| build.os_version == [27, 2, 0])
            .expect("the M5 Ultra must identify its 27.2 build");
        let a428 = builds
            .iter()
            .find(|build| build.os_version == [27, 0, 0])
            .expect("the M5 Ultra must identify its 27.0 build");
        // Same TEXT and DATA sizes for both builds, so each is told apart by its digest and its
        // own record offsets.
        assert_ne!(b123.images[0].entropy, a428.images[0].entropy);
        for (image, other) in [(&b123.images[0], a428.images), (&a428.images[0], b123.images)] {
            assert!(lookup(other, image.text_size, image.data_size, |m| {
                (m.entropy == image.entropy).then_some(image.text_sha256)
            })
            .is_none());
            assert!(lookup(other, image.text_size, image.data_size, |_| {
                Some(image.text_sha256)
            })
            .is_none());
        }
        // 27.2 runs the board on the 26B123 layouts, 27.0 on 26A428's; both as probed.
        assert_eq!(b123.variant.m5_layouts, Some(M5Layouts::V26B123));
        assert_eq!(a428.variant.m5_layouts, Some(M5Layouts::V26A428));
        assert!(builds.iter().all(|build| build.config.is_none()));
    }

    fn t6050_admits_only(builds: &[crate::g17::fw::variant::Build]) {
        for image in builds.iter().flat_map(|build| build.images) {
            // Both roles' records, inside TEXT.
            assert_eq!(image.entropy.len(), 2);
            assert!(image
                .entropy
                .iter()
                .flatten()
                .all(|&o| u64::from(o) + 16 <= image.text_size));
            let admit = |text, data, at: &[[u32; 2]], digest| {
                lookup(core::slice::from_ref(image), text, data, |m| {
                    (m.entropy == at).then_some(digest)
                })
            };
            // The header fields and both boot-filled sections of each role, and on T8140 the
            // two tunable tables after each role's records.
            assert!(matches!(image.boot_filled.len(), 8 | 12));
            let (t, d, e, h) = (
                image.text_size,
                image.data_size,
                image.entropy,
                image.text_sha256,
            );
            assert!(core::ptr::eq(admit(t, d, e, h).unwrap(), image));
            let mut wrong = h;
            wrong[31] ^= 1;
            assert!(admit(t, d, e, wrong).is_none());
            assert!(admit(t, d + 0x4000, e, h).is_none());
            assert!(admit(t + 0x4000, d, e, h).is_none());
            assert!(admit(t, d, &e[..1], h).is_none());
        }
    }

    #[test]
    fn t8140_identifies_current_and_26b123_graphs() {
        use crate::g17::fw::m5::initdata::RootProfile;
        let crate::g17::fw::variant::Firmware::IdentifiedOrUnmeasured { builds, unmeasured } =
            crate::hw::t8140::CONFIG.firmware
        else {
            panic!("T8140 must identify its loaded firmware");
        };
        // Only the 25G83 build may run unmeasured, with the configuration it always had.
        assert_eq!(unmeasured.os_version, [26, 6, 2]);
        assert!(unmeasured.config.is_none());
        assert_eq!(
            unmeasured.images[0].text_sha256,
            builds[1].images[0].text_sha256
        );
        assert_eq!(builds.len(), 2);
        assert_eq!(builds[0].os_version, [27, 2, 0]);
        assert_eq!(builds[1].os_version, [26, 6, 2]);
        t6050_admits_only(builds);

        let [b123, g83] = [&builds[0].images[0], &builds[1].images[0]];
        assert_eq!((b123.text_size, b123.data_size), (0x9c000, 0x188000));
        assert_eq!((g83.text_size, g83.data_size), (0x98000, 0x260000));
        assert_ne!(b123.text_sha256, g83.text_sha256);
        for image in [b123, g83] {
            for &[gkts, _] in image.entropy {
                // The record block, then the count byte and body of the two tunable tables
                // after it (0x350 apart); the tables' 3-byte headers stay in the digest.
                assert!(image.boot_filled.contains(&(gkts, 0x231)));
                assert!(image.boot_filled.contains(&(gkts + 0x231 + 3, 0x34d)));
                assert!(image.boot_filled.contains(&(gkts + 0x231 + 0x350 + 3, 0x34d)));
            }
        }

        assert!(builds[1].config.is_none());
        let config = builds[0].config.expect("26B123 needs its own graph");
        assert_eq!(
            config
                .m5
                .expect("26B123 needs a common-graph board")
                .graph
                .profile,
            RootProfile::J700G17P26B123
        );
    }

    #[test]
    fn t8142_identifies_each_build() {
        use crate::g17::fw::m5::initdata::RootProfile;
        let crate::g17::fw::variant::Firmware::Identified(builds) = crate::hw::t8142::CONFIG.firmware
        else {
            panic!("the J813 must identify its loaded firmware");
        };
        assert_eq!(builds.len(), 2);
        // Same TEXT and DATA sizes for both builds, so each is told apart by its digest at its
        // own record offsets.
        t6050_admits_only(builds);
        let [a428, b123] = [&builds[0].images[0], &builds[1].images[0]];
        for (image, other) in [(a428, builds[1].images), (b123, builds[0].images)] {
            assert!(lookup(other, image.text_size, image.data_size, |_| {
                Some(image.text_sha256)
            })
            .is_none());
        }
        // 26A428 runs the board as probed; 26B123 runs it on the 26B123 graph.
        assert!(builds[0].config.is_none());
        let config = builds[1].config.unwrap();
        assert_eq!(config.m5.unwrap().graph.profile, RootProfile::J873G18G26B123);
        assert_eq!(
            crate::hw::t8142::CONFIG.m5.unwrap().graph.profile,
            RootProfile::J873G18G26A428
        );
    }

    const fn fake_build(name: &'static str, text_size: u64, data_size: u64) -> FirmwareBuild {
        FirmwareBuild {
            name,
            text_size,
            data_size,
            entropy: &[],
            boot_filled: &[],
            text_sha256: [0; 32],
        }
    }

    #[test]
    fn fallback_requires_exact_text_and_data_sizes() {
        static BUILDS: [FirmwareBuild; 3] = [
            fake_build("older", 0x60000, 0x13c000),
            fake_build("newer", 0x64000, 0xd8000),
            fake_build("newer-point", 0x64000, 0xd8000),
        ];
        assert!(fallback(&[], 0x60000, 0x13c000).is_none());
        assert!(fallback(&BUILDS, 0, 0x13c000).is_none());
        assert!(fallback(&BUILDS, 0x60000, 0).is_none());
        // Exact TEXT + DATA size selects the latest matching entry.
        assert_eq!(fallback(&BUILDS, 0x60000, 0x13c000).unwrap().name, "older");
        assert_eq!(
            fallback(&BUILDS, 0x64000, 0xd8000).unwrap().name,
            "newer-point"
        );
        // Any TEXT or DATA size mismatch must be rejected.
        assert!(fallback(&BUILDS, 0x68000, 0x13c000).is_none());
        assert!(fallback(&BUILDS, 0x60000, 0x140000).is_none());
        assert!(fallback(&BUILDS, 0x64000, 0xe0000).is_none());
        assert!(fallback(&BUILDS, 0x68000, 0xe0000).is_none());
    }
}
