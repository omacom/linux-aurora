// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Pure firmware-build identification: the GKTS marker search, the lookup of a measured build in
//! the qualified list, the `g15_accept_text_prefix` escape and the refusal hint.
//!
//! A qualified build pins only through [`super::matching::exact`]: its sizes, marker and digest,
//! and the machine it names.
//!
//! Core-only (no `kernel` imports): this file is compiled by the host test harness as well.

use super::matching;

/// The GKTS marker: the 8 bytes after it are per-boot entropy.
pub(crate) const MARKER: [u8; 8] = [0x47, 0x4b, 0x54, 0x53, 0x08, 0, 0, 0];

/// Appended to the refusal of an unknown build: what a user reports so that it can be pinned.
pub(crate) const REPORT_HINT: &str =
    "to have it supported, report this line and the macOS version of the boot chain that loaded it";

/// The identity of a loaded firmware build: segment sizes, marker offset and the TEXT digest with
/// the marker's entropy zeroed.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) struct Measured {
    pub(crate) text_size: u64,
    pub(crate) data_size: u64,
    pub(crate) marker: u32,
    pub(crate) sha256: [u8; 32],
}

/// The outcome of identifying a measured build.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) enum Verdict {
    /// The qualified build at this index.
    Pinned(usize),
    /// Not qualified, admitted for this boot because its digest prefix was named.
    Admitted,
    /// Not qualified and not admitted.
    Refused,
}

/// Offsets of the 8-byte-aligned GKTS markers in `text` that have their 8 entropy bytes in
/// range: `Ok(offset)` for exactly one, `Err(count)` otherwise.
pub(crate) fn marker(text: &[u8]) -> Result<usize, usize> {
    let mut at = 0usize;
    let mut found = 0usize;
    let mut off = 0usize;
    while off + 16 <= text.len() {
        if text[off..off + 8] == MARKER {
            at = off;
            found += 1;
        }
        off += 8;
    }
    if found == 1 {
        Ok(at)
    } else {
        Err(found)
    }
}

/// The first 8 digest bytes, big-endian, as `g15_accept_text_prefix` names them.
pub(crate) fn prefix(sha256: &[u8; 32]) -> u64 {
    let mut first = [0u8; 8];
    first.copy_from_slice(&sha256[..8]);
    u64::from_be_bytes(first)
}

/// Validates that every `(offset, len)` range in `ranges` is non-empty, sorted, non-overlapping
/// and stays within `image_len` without arithmetic overflow.
pub(crate) fn validate_boot_filled(image_len: usize, ranges: &[(u32, u32)]) -> bool {
    let mut prev_end = 0usize;
    for &(off, len) in ranges {
        if len == 0 {
            return false;
        }
        let start = off as usize;
        let Some(end) = start.checked_add(len as usize) else {
            return false;
        };
        if start < prev_end || end > image_len {
            return false;
        }
        prev_end = end;
    }
    true
}

/// Streams `image` into `update`, replacing every `(offset, len)` range in `ranges` with zero
/// bytes without allocating or mutating `image`. Returns `false` without invoking `update` if
/// `ranges` fails [`validate_boot_filled`].
pub(crate) fn stream_boot_filled(
    image: &[u8],
    ranges: &[(u32, u32)],
    mut update: impl FnMut(&[u8]),
) -> bool {
    if !validate_boot_filled(image.len(), ranges) {
        return false;
    }
    const ZEROS: [u8; 64] = [0u8; 64];
    let mut cursor = 0usize;
    for &(off, len) in ranges {
        let start = off as usize;
        let end = start + len as usize;
        if start > cursor {
            update(&image[cursor..start]);
        }
        let mut rem = len as usize;
        while rem > 0 {
            let n = rem.min(ZEROS.len());
            update(&ZEROS[..n]);
            rem -= n;
        }
        cursor = end;
    }
    if cursor < image.len() {
        update(&image[cursor..]);
    }
    true
}

/// Looks `m` up in `qualified`, each build with whether this machine is the one it names and any
/// `boot_filled` ranges to zero before hashing. Exact GKTS-only pins (`boot_filled.is_empty()`)
/// always take priority over normalized pins so previously pinned machines never perform extra
/// hashing or change pins. Builds with non-empty `boot_filled` call `hash` only after machine,
/// segment sizes and marker offset match. An unqualified build is admitted only when
/// `accept_prefix` is nonzero and equals the GKTS-only digest prefix of `m`.
pub(crate) fn verdict_normalized<'a, I, F>(
    m: &Measured,
    qualified: I,
    accept_prefix: u64,
    mut hash: F,
) -> Verdict
where
    I: IntoIterator<Item = (Measured, bool, &'a [(u32, u32)])> + Clone,
    F: FnMut(&[(u32, u32)]) -> Option<[u8; 32]>,
{
    for (i, (q, machine, boot_filled)) in qualified.clone().into_iter().enumerate() {
        if !boot_filled.is_empty() {
            continue;
        }
        if matching::exact(
            (q.text_size, q.data_size),
            (m.text_size, m.data_size),
            q.marker,
            m.marker as usize,
            &q.sha256,
            &m.sha256,
            machine,
        ) {
            return Verdict::Pinned(i);
        }
    }
    for (i, (q, machine, boot_filled)) in qualified.into_iter().enumerate() {
        if boot_filled.is_empty()
            || !machine
            || q.text_size != m.text_size
            || q.data_size != m.data_size
            || q.marker != m.marker
        {
            continue;
        }
        let Some(actual) = hash(boot_filled) else {
            continue;
        };
        if matching::exact(
            (q.text_size, q.data_size),
            (m.text_size, m.data_size),
            q.marker,
            m.marker as usize,
            &q.sha256,
            &actual,
            machine,
        ) {
            return Verdict::Pinned(i);
        }
    }
    if accept_prefix != 0 && accept_prefix == prefix(&m.sha256) {
        Verdict::Admitted
    } else {
        Verdict::Refused
    }
}

/// Selects a fallback build index when no pinned digest matches: prefers a qualified build with
/// matching TEXT and DATA sizes, else a qualified build with matching DATA size. Returns `None`
/// for zero-sized regions or when no qualified build matches.
pub(crate) fn fallback<I>(m: &Measured, qualified: I) -> Option<usize>
where
    I: IntoIterator<Item = (Measured, bool)>,
{
    if m.text_size == 0 || m.data_size == 0 {
        return None;
    }
    let mut exact = None;
    let mut data_only = None;
    for (i, (q, machine)) in qualified.into_iter().enumerate() {
        if !machine || q.data_size != m.data_size {
            continue;
        }
        if q.text_size == m.text_size {
            exact = Some(i);
        } else {
            data_only = Some(i);
        }
    }
    exact.or(data_only)
}

/// Looks `m` up in `qualified`, each build with whether this machine is the one it names; an
/// unqualified build is admitted only when `accept_prefix` is nonzero and equals its digest
/// prefix.
#[allow(dead_code)]
pub(crate) fn verdict(
    m: &Measured,
    qualified: impl IntoIterator<Item = (Measured, bool)>,
    accept_prefix: u64,
) -> Verdict {
    for (i, (q, machine)) in qualified.into_iter().enumerate() {
        if matching::exact(
            (q.text_size, q.data_size),
            (m.text_size, m.data_size),
            q.marker,
            m.marker as usize,
            &q.sha256,
            &m.sha256,
            machine,
        ) {
            return Verdict::Pinned(i);
        }
    }
    if accept_prefix != 0 && accept_prefix == prefix(&m.sha256) {
        Verdict::Admitted
    } else {
        Verdict::Refused
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn build(n: u8) -> Measured {
        let mut sha256 = [0u8; 32];
        sha256[0] = 0x1b;
        sha256[7] = n;
        sha256[31] = n;
        Measured {
            text_size: 0x64000,
            data_size: 0x140000,
            marker: 0x5cf28,
            sha256,
        }
    }

    #[test]
    fn finds_one_marker() {
        let mut text = [0u8; 64];
        text[16..24].copy_from_slice(&MARKER);
        assert_eq!(marker(&text), Ok(16));
    }

    #[test]
    fn refuses_none_two_or_misaligned_markers() {
        let mut text = [0u8; 64];
        assert_eq!(marker(&text), Err(0));
        text[12..20].copy_from_slice(&MARKER);
        assert_eq!(marker(&text), Err(0));
        text = [0u8; 64];
        text[8..16].copy_from_slice(&MARKER);
        text[32..40].copy_from_slice(&MARKER);
        assert_eq!(marker(&text), Err(2));
    }

    #[test]
    fn needs_the_entropy_bytes_in_range() {
        let mut text = [0u8; 64];
        text[56..64].copy_from_slice(&MARKER);
        assert_eq!(marker(&text), Err(0));
    }

    #[test]
    fn prefix_is_the_first_eight_bytes_big_endian() {
        let mut sha256 = [0u8; 32];
        sha256[..8].copy_from_slice(&[0x1b, 0xf2, 0xfd, 0x34, 0x76, 0xbe, 0xfe, 0x73]);
        sha256[8] = 0xff;
        assert_eq!(prefix(&sha256), 0x1bf2fd3476befe73);
    }

    #[test]
    fn pins_the_matching_build() {
        assert_eq!(
            verdict(&build(2), [(build(1), true), (build(2), true)], 0),
            Verdict::Pinned(1)
        );
    }

    #[test]
    fn pinned_wins_over_the_prefix() {
        let m = build(1);
        assert_eq!(verdict(&m, [(m, true)], prefix(&m.sha256)), Verdict::Pinned(0));
    }

    #[test]
    fn every_field_must_match() {
        let q = build(1);
        let mut m = q;
        m.text_size += 0x1000;
        assert_eq!(verdict(&m, [(q, true)], 0), Verdict::Refused);
        m = q;
        m.data_size += 0x1000;
        assert_eq!(verdict(&m, [(q, true)], 0), Verdict::Refused);
        m = q;
        m.marker += 8;
        assert_eq!(verdict(&m, [(q, true)], 0), Verdict::Refused);
        m = q;
        m.sha256[31] ^= 1;
        assert_eq!(verdict(&m, [(q, true)], 0), Verdict::Refused);
    }

    #[test]
    fn another_machines_build_is_not_pinned() {
        let m = build(1);
        assert_eq!(verdict(&m, [(m, false)], 0), Verdict::Refused);
        assert_eq!(
            verdict(&m, [(m, false), (m, true)], 0),
            Verdict::Pinned(1)
        );
        // The digest-prefix escape still applies to it, as to any unqualified build.
        assert_eq!(
            verdict(&m, [(m, false)], prefix(&m.sha256)),
            Verdict::Admitted
        );
    }

    #[test]
    fn admits_only_the_named_prefix() {
        let m = build(3);
        assert_eq!(
            verdict(&m, [(build(1), true)], prefix(&m.sha256)),
            Verdict::Admitted
        );
        assert_eq!(
            verdict(&m, [(build(1), true)], prefix(&build(4).sha256)),
            Verdict::Refused
        );
    }

    #[test]
    fn zero_prefix_admits_nothing() {
        let m = Measured {
            sha256: [0u8; 32],
            ..build(0)
        };
        assert_eq!(verdict(&m, [(build(1), true)], 0), Verdict::Refused);
    }

    #[test]
    fn hint_says_what_to_report() {
        assert!(REPORT_HINT.contains("report this line"));
        assert!(REPORT_HINT.contains("macOS version"));
    }

    #[test]
    fn stream_boot_filled_zeroes_only_named_ranges() {
        let image = [0xaa; 32];
        let mut streamed = [0u8; 32];
        let mut pos = 0usize;
        assert!(stream_boot_filled(&image, &[(4, 4), (16, 8)], |chunk| {
            streamed[pos..pos + chunk.len()].copy_from_slice(chunk);
            pos += chunk.len();
        }));
        assert_eq!(pos, 32);
        assert_eq!(&streamed[0..4], &[0xaa; 4]);
        assert_eq!(&streamed[4..8], &[0; 4]);
        assert_eq!(&streamed[8..16], &[0xaa; 8]);
        assert_eq!(&streamed[16..24], &[0; 8]);
        assert_eq!(&streamed[24..32], &[0xaa; 8]);
    }

    #[test]
    fn stream_boot_filled_rejects_invalid_ranges_without_emitting() {
        let image = [0x55; 32];
        for bad in [
            &[(4, 4), (28, 8)][..],    // out of bounds
            &[(u32::MAX, 4)][..],      // overflow
            &[(16, 4), (4, 4)][..],    // unsorted
            &[(4, 8), (8, 4)][..],     // overlapping
            &[(4, 0)][..],             // empty range
        ] {
            assert!(!validate_boot_filled(image.len(), bad));
            let mut calls = 0usize;
            assert!(!stream_boot_filled(&image, bad, |_| calls += 1));
            assert_eq!(calls, 0);
        }
    }

    #[test]
    fn verdict_normalized_prioritizes_raw_pins_and_normalizes_fallback() {
        let raw = build(1);
        let norm = build(9);
        let ranges: &[(u32, u32)] = &[(0x423c, 8)];

        // Exact raw pin wins over a matching normalized row even if listed later,
        // and never calls the normalized hasher.
        let mut calls = 0usize;
        let got = verdict_normalized(
            &raw,
            [(norm, true, ranges), (raw, true, &[][..])],
            0,
            |_| {
                calls += 1;
                Some(norm.sha256)
            },
        );
        assert_eq!(got, Verdict::Pinned(1));
        assert_eq!(calls, 0);

        // Unpinned raw digest falls through to normalized row.
        calls = 0;
        let got = verdict_normalized(
            &raw,
            [(build(2), true, &[][..]), (norm, true, ranges)],
            0,
            |r| {
                calls += 1;
                assert_eq!(r, ranges);
                Some(norm.sha256)
            },
        );
        assert_eq!(got, Verdict::Pinned(1));
        assert_eq!(calls, 1);

        // Machine/size mismatch must skip hashing entirely and still allow prefix override.
        calls = 0;
        let mut wrong_size = norm;
        wrong_size.text_size += 0x4000;
        let got = verdict_normalized(
            &raw,
            [(norm, false, ranges), (wrong_size, true, ranges)],
            prefix(&raw.sha256),
            |_| {
                calls += 1;
                Some(norm.sha256)
            },
        );
        assert_eq!(got, Verdict::Admitted);
        assert_eq!(calls, 0);

        // Invalid range (None) refuses rather than matching.
        let got = verdict_normalized(&raw, [(norm, true, ranges)], 0, |_| None);
        assert_eq!(got, Verdict::Refused);
    }

    #[test]
    fn size_fallback_returns_index_and_keeps_prefix_opt_in() {
        let (older_text, older_data) = (0x5c000, 0x114000);
        let (newer_text, newer_data) = (0x64000, 0x140000);
        let older = Measured {
            text_size: older_text,
            data_size: older_data,
            marker: 0x58e88,
            sha256: [0x11; 32],
        };
        let newer = Measured {
            text_size: newer_text,
            data_size: newer_data,
            marker: 0x5cf28,
            sha256: [0x22; 32],
        };
        let unpinned = Measured {
            sha256: [0x99; 32],
            ..older
        };
        let list = [(older, true), (newer, true)];

        // Without g15_accept_text_prefix, verdict_normalized refuses rather than admitting.
        assert_eq!(
            verdict_normalized(
                &unpinned,
                [(older, true, &[][..]), (newer, true, &[][..])],
                0,
                |_| None,
            ),
            Verdict::Refused
        );
        // Size-matched fallback identifies the concrete build index (mapped to Some(build)).
        assert_eq!(fallback(&unpinned, list), Some(0));
        assert_eq!(
            fallback(&Measured { text_size: 0x60000, ..unpinned }, list),
            Some(0)
        );
        // Machine qualification, DATA size, and non-zero sizes are enforced.
        assert_eq!(fallback(&unpinned, [(older, false), (newer, true)]), None);
        assert_eq!(
            fallback(&Measured { data_size: 0x180000, ..unpinned }, list),
            None
        );
        assert_eq!(fallback(&Measured { text_size: 0, ..unpinned }, list), None);
        assert_eq!(fallback(&Measured { data_size: 0, ..unpinned }, list), None);
    }
}
