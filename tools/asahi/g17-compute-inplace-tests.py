#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host tests for non-M5 ComputeDescriptor::write_in_place().

Compiles the production `ComputeDescriptor` (`fw/compute.rs`) and `RegisterArray`
/ `McacheRange` (`fw/kick.rs`) alongside structural checks on `queue/compute.rs`
and `object.rs` to verify:
1. Bit-for-bit equality of all 16,384 bytes between `write_in_place()` on a
   dirty reused slot and freshly zeroed `write_zeroed()` + `write_mcache()`
   across `G17P` and `V25F84`, `scs` true/false transitions, `mcache` 16->3->0->8
   transitions, sampler heap non-zero->zero transitions, and firmware writes to
   `unk_f9c` (`+0xfac`).
2. Immutable zero-initialized padding (`unk_fd4`, `registers.entries[42..128]`,
   `alt_registers.entries[4..128]`, `alt_registers.mcache`) is NOT touched by
   `write_in_place()`, proving the 12.3 KiB + 1.76 KiB WC zeroing is skipped.
3. All validation completes before mutating any byte of `self`, leaving the
   descriptor untouched on error.
4. `queue/compute.rs` uses `object.edit::<ComputeDescriptor>` with per-slot
   `mcache_slots` tracking reset on `vacate_ring` / `rearm_ring`, and initial
   ring allocations / pool reuses / `DescriptorRing::clear` zero the backing.

  --mutation NAME   break the production source first; the run must fail
"""
import argparse
import os
import subprocess
import sys
import tempfile
from pathlib import Path

G17 = Path(__file__).resolve().parents[2] / 'drivers/gpu/drm/asahi/g17'

MUTATIONS = {
    'skip-scs-tail-clear': (
        'compute',
        '            self.registers.entries[active_registers.len()..COMPUTE_REGISTERS_MAX]\n'
        '                .fill(RegisterWrite::new(0, 0));\n',
        '',
    ),
    'skip-mcache-tail-clear': (
        'compute',
        '            if mcache_len < clear_end {\n'
        '                self.registers.mcache[mcache_len..clear_end]\n'
        '                    .fill(McacheRange { start: 0, end: 0 });\n'
        '            }\n',
        '',
    ),
    'skip-unk-f9c-clear': (
        'compute',
        '        if CLEAR_STALE {\n'
        '            self.unk_f9c = [0; 0x14];\n'
        '        }\n',
        '',
    ),
    'skip-g17p-tail-zero': (
        'compute',
        '                self.unk_fbe[0] = 0;\n',
        '',
    ),
    'revert-to-initialize': (
        'queue_compute',
        'object.edit::<ComputeDescriptor>(offset, |descriptor| {',
        'object.initialize::<ComputeDescriptor>(offset, |descriptor| {',
    ),
    'skip-mcache-slot-reset': (
        'queue_compute',
        '    fn vacate_ring(&mut self) -> Option<DescriptorRing> {\n'
        '        self.mcache_slots = [0; DESCRIPTORS];\n',
        '    fn vacate_ring(&mut self) -> Option<DescriptorRing> {\n',
    ),
    'skip-mcache-slot-update': (
        'queue_compute',
        '                self.graph.mcache_slots[slot] = mcache_writes.len() as u8;\n',
        '',
    ),
    'zero-unk-fd4': (
        'compute',
        '        self.context_generation = args.context_generation;\n',
        '        self.context_generation = args.context_generation;\n'
        '        if CLEAR_STALE { self.unk_fd4.fill(0); }\n',
    ),
}


def replace_once(text: str, old: str, new: str) -> str:
    assert text.count(old) == 1, f'{old!r}: {text.count(old)} matches, expected 1'
    return text.replace(old, new, 1)


def item(text: str, signature: str) -> str:
    assert text.count(signature) == 1, f'{signature!r}: {text.count(signature)} matches'
    start = text.index(signature)
    depth, end = 1, text.index('{', start) + 1
    while depth:
        depth += (text[end] == '{') - (text[end] == '}')
        end += 1
    return text[start:end]


def line(text: str, prefix: str) -> str:
    found = [l for l in text.splitlines() if l.strip().startswith(prefix)]
    assert len(found) == 1, f'{prefix!r}: {len(found)} lines'
    return found[0].strip()


def build_harness(src: dict) -> str:
    fwmod = src['fwmod']
    kick = src['kick']
    compute = src['compute']
    queue_compute = src['queue_compute']
    object_rs = src['object']

    # Strip header imports and trailing #[kunit_tests(...)] module from fw/compute.rs.
    body_start = compute.index('/// Size of a compute descriptor.')
    kunit_start = compute.index('#[kunit_tests(asahi_g17_compute_program)]')
    compute_body = compute[body_start:kunit_start]
    compute_body = compute_body.replace('kernel::transmute::FromBytes', 'FromBytes')

    # Structural assertions on queue/compute.rs and object.rs.
    publish_fn = item(queue_compute, '    pub(in crate::g17) fn publish_with_native_waits(')
    vacate_fn = item(queue_compute, '    fn vacate_ring(&mut self) -> Option<DescriptorRing> {')
    rearm_fn = item(queue_compute, '    fn rearm_ring(&mut self, ring: DescriptorRing) -> Option<DescriptorRing> {')
    clear_fn = item(queue_compute, '    pub(crate) fn clear(&mut self) {')
    pool_alloc_fn = item(object_rs, '    pub(crate) fn allocate(')

    uses_edit = (
        'object.edit::<ComputeDescriptor>(offset, |descriptor| {' in publish_fn
        and 'descriptor.write_in_place(args, mcache_writes, mcache_context, prev_mcache)' in publish_fn
        and 'object.initialize::<ComputeDescriptor>' not in publish_fn
    )
    updates_slot = 'self.graph.mcache_slots[slot] = mcache_writes.len() as u8;' in publish_fn
    resets_slots = (
        'self.mcache_slots = [0; DESCRIPTORS];' in vacate_fn
        and 'self.mcache_slots = [0; DESCRIPTORS];' in rearm_fn
    )
    zeroes_reused_ring = (
        'entry.object.bytes_mut().fill(0);' in pool_alloc_fn
        and 'self.object.bytes_mut().fill(0);' in clear_fn
    )

    kick_parts = '\n'.join([
        line(kick, 'pub(crate) const KICK_SLOTS:'),
        line(kick, 'pub(crate) const KICK_ENTRY_STRIDE:'),
        line(kick, 'pub(crate) const CONTEXT_MAX:'),
        line(kick, 'const KICK_TIMESTAMP_BITS:'),
        line(kick, 'const KICK_TIMESTAMP_MASK:'),
        line(kick, 'const KICK_TIMESTAMP_HALF:'),
        line(kick, 'const KICK_SLOT_MASK:'),
        line(kick, 'const PACKED_VA_SHIFT:'),
        line(kick, 'const PACKED_VA_LIMIT:'),
        line(kick, 'pub(crate) const REGISTER_ARRAY_ENTRIES:'),
        line(kick, 'pub(crate) const MCACHE_INLINE_RANGES:'),
        item(kick, 'fn packed_va(va: u64) -> Result<u64> {'),
        '#[derive(Copy, Clone, Debug, PartialEq, Eq)]',
        line(kick, 'pub(crate) struct KickTimestamp('),
        item(kick, 'impl KickTimestamp {'),
        '#[repr(C, packed)]\n#[derive(Copy, Clone, Debug)]',
        item(kick, 'pub(crate) struct RegisterWrite {'),
        item(kick, 'impl RegisterWrite {'),
        '#[derive(Copy, Clone, Debug)]',
        item(kick, 'pub(crate) struct WriteRange {'),
        '#[derive(Copy, Clone, Debug, PartialEq, Eq)]\n#[repr(u32)]',
        item(kick, 'pub(crate) enum McacheClass {'),
        '#[repr(C, packed)]\n#[derive(Copy, Clone, Debug)]',
        item(kick, 'pub(crate) struct McacheRange {'),
        item(kick, 'impl McacheRange {'),
        '#[derive(Copy, Clone, Debug, PartialEq, Eq)]',
        item(kick, 'pub(crate) struct McacheTable {'),
        item(kick, 'impl McacheTable {'),
        '#[repr(C, packed)]\n#[derive(Copy, Clone, Debug)]',
        item(kick, 'pub(crate) struct RegisterArray {'),
        item(kick, 'impl RegisterArray {'),
        '#[derive(Copy, Clone, Debug, PartialEq, Eq)]',
        item(kick, 'pub(crate) struct RegisterArrayBinding {'),
        item(kick, 'impl RegisterArrayBinding {'),
    ])

    fwmod_parts = '\n'.join([
        line(fwmod, 'const TIMESTAMP_SIZE:'),
        item(fwmod, 'pub(crate) fn offset_va(va: u64, offset: u64) -> Result<u64> {'),
        item(fwmod, 'pub(crate) fn timestamp_end_va(start_va: u64) -> Result<u64> {'),
        item(fwmod, 'pub(crate) const fn work_key(context_id: u16, state_word: u32) -> u64 {'),
        item(fwmod, 'pub(crate) fn sampler_max(count: u32) -> Result<u32> {'),
        item(fwmod, 'pub(crate) const fn stamp_value(sequence: u32) -> u32 {'),
        '#[derive(Copy, Clone, Debug, PartialEq, Eq)]',
        item(fwmod, 'pub(crate) struct ObjectIds {'),
        item(fwmod, 'impl ObjectIds {'),
        line(fwmod, 'pub(crate) const UNK_0A599:'),
        line(fwmod, 'pub(crate) const UNK_0D411:'),
        line(fwmod, 'pub(crate) const UNK_101D9:'),
        line(fwmod, 'pub(crate) const UNK_1A0E9:'),
        line(fwmod, 'pub(crate) const UNK_10791:'),
        line(fwmod, 'pub(crate) const UNK_1C8F8:'),
    ])

    return f'''
#![allow(dead_code, unused_imports, unused_variables)]
use core::mem::size_of;

type Result<T = ()> = core::result::Result<T, i32>;
const EINVAL: i32 = -22;

macro_rules! static_assert {{
    ($cond:expr $(,)?) => {{
        const _: () = assert!($cond);
    }};
}}

unsafe trait Zeroable {{}}
unsafe trait FromBytes {{}}

#[repr(u32)]
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) enum CommandTag {{
    Compute = 3,
}}

{fwmod_parts}
{kick_parts}
{compute_body}

fn zeroed_descriptor() -> Box<ComputeDescriptor> {{
    let raw = vec![0u8; size_of::<ComputeDescriptor>()].into_boxed_slice();
    let ptr = Box::into_raw(raw) as *mut ComputeDescriptor;
    // SAFETY: `ComputeDescriptor` is `Zeroable` and sized `COMPUTE_DESCRIPTOR_SIZE`.
    unsafe {{ Box::from_raw(ptr) }}
}}

fn as_bytes(desc: &ComputeDescriptor) -> &[u8] {{
    // SAFETY: `ComputeDescriptor` is `#[repr(C, packed)]` of integer fields with no padding.
    unsafe {{
        core::slice::from_raw_parts(
            (desc as *const ComputeDescriptor).cast(),
            size_of::<ComputeDescriptor>(),
        )
    }}
}}

fn as_bytes_mut(desc: &mut ComputeDescriptor) -> &mut [u8] {{
    // SAFETY: `ComputeDescriptor` is `FromBytes` + `#[repr(C, packed)]` of integer fields.
    unsafe {{
        core::slice::from_raw_parts_mut(
            (desc as *mut ComputeDescriptor).cast(),
            size_of::<ComputeDescriptor>(),
        )
    }}
}}

fn fixture(program: ComputeProgram, scs: bool) -> ComputeArgs {{
    let scratch = ScratchRequest::new(if scs {{ (1 << 32) | (1 << 24) | 8 }} else {{ 0 }}).unwrap();
    let intersection = if scs {{
        IntersectionTables::new(0x10_0004_0000, 0x4000, 0, 4, 0, 0).unwrap()
    }} else {{
        IntersectionTables::NONE
    }};
    ComputeArgs {{
        program,
        intersection,
        scratch,
        usc_base: 0x10_0000_0000,
        cdm_va: 0x10_0001_0000,
        cdm_end_va: 0x10_0001_0100,
        sampler_heap_va: 0,
        sampler_count: 0,
        descriptor_va: 0x10_0002_0000,
        context_id: 1,
        context_generation: 1,
        work_state: 1,
        work_state_va: 0x10_0005_0000,
        qid: 0,
        kick_count: 0,
        kick: KickTimestamp::FIRST,
        preempt_va: 0x10_0003_0000,
        operand_state_va: 0x10_0010_0000,
        operand: &OperandState::FOUR_BY_TEN,
        usage_va: 0x10_0006_0000,
        usage_fw_va: 0x10_0006_0000,
        free_list_slot: 1,
        free_list_control_va: 0x10_0007_0000,
        stamp_va: 0x10_0008_0000,
        aux_stamp_va: 0x10_0008_0008,
        status_va: [0x10_0009_0000, 0x10_0009_0008],
        timestamp_va: 0x10_000a_0000,
    }}
}}

fn test_structural_wiring() {{
    assert!({str(uses_edit).lower()}, "queue/compute.rs must use object.edit::<ComputeDescriptor> + write_in_place");
    assert!({str(updates_slot).lower()}, "queue/compute.rs must record mcache_slots[slot] after write_in_place");
    assert!({str(resets_slots).lower()}, "Graph::vacate_ring and rearm_ring must reset mcache_slots");
    assert!({str(zeroes_reused_ring).lower()}, "Pool::allocate and DescriptorRing::clear must zero reused rings");
}}

fn test_bit_exact_transitions_from_dirty_slot() {{
    let full_writes: [WriteRange; MCACHE_INLINE_RANGES] = core::array::from_fn(|i| WriteRange {{
        va: 0x10_0020_0000 + (i as u64) * 0x10000,
        size: 0x2000 + (i as u64) * 0x1000,
    }});

    let mut reused = zeroed_descriptor();
    // Seed every writable active region with non-zero state (G17P + SCS + 16 MCache + samplers).
    let mut seed = fixture(ComputeProgram::G17P, true);
    seed.sampler_heap_va = 0x10_0030_0000;
    seed.sampler_count = 12;
    reused.write_zeroed(&seed).unwrap();
    reused.write_mcache(&full_writes, 5).unwrap();
    let mut prev_mcache = full_writes.len();

    let transitions = [
        (ComputeProgram::V25F84, true, 16usize, 8u32, 1u32),
        (ComputeProgram::V25F84, false, 3usize, 0u32, 2u32),
        (ComputeProgram::V25F84, false, 0usize, 0u32, 3u32),
        (ComputeProgram::V25F84, true, 8usize, 4u32, 4u32),
        (ComputeProgram::G17P, true, 5usize, 16u32, 5u32),
        (ComputeProgram::G17P, false, 0usize, 0u32, 6u32),
        (ComputeProgram::G17P, false, 16usize, 7u32, 7u32),
        (ComputeProgram::V25F84, false, 0usize, 0u32, 8u32),
        (ComputeProgram::G17P, false, 0usize, 0u32, 9u32),
    ];

    for (program, scs, mcache_count, sampler_count, kick_count) in transitions {{
        // Simulate firmware accounting write inside unk_f9c (+0xfac) and arbitrary dirty bytes in active fields.
        reused.unk_f9c.fill(0xa5);
        reused.tag = 0xdead_beef;
        reused.context_id = 0xffff;
        reused.work_state_va = 0x5555_5555_5555_5555;
        reused.checkpoints = [0x9999; 4];
        reused.sampler_heap_va = 0x7777_7777_7777_7770;
        reused.sampler_count = 99;
        reused.sampler_max = 100;

        let mut args = fixture(program, scs);
        args.kick_count = kick_count;
        args.kick = KickTimestamp::new(u64::from(kick_count) + 10).unwrap();
        args.context_id = (kick_count as u16) + 3;
        args.context_generation = (kick_count as u8) + 2;
        args.work_state = kick_count + 7;
        args.qid = (kick_count as u8) & 0x3f;
        args.descriptor_va = 0x10_0002_0000 + u64::from(kick_count) * 0x4000;
        if sampler_count != 0 {{
            args.sampler_heap_va = 0x10_0040_0000 + u64::from(kick_count) * 0x100;
            args.sampler_count = sampler_count;
        }}
        let writes = &full_writes[..mcache_count];
        let mcache_ctx = (kick_count as u8) + 1;

        reused.write_in_place(&args, writes, mcache_ctx, prev_mcache).unwrap();
        prev_mcache = writes.len();

        let mut fresh = zeroed_descriptor();
        fresh.write_zeroed(&args).unwrap();
        fresh.write_mcache(writes, mcache_ctx).unwrap();
        assert_eq!(
            as_bytes(&reused),
            as_bytes(&fresh),
            "descriptor mismatch on program={{program:?}} scs={{scs}} mcache={{mcache_count}} kick={{kick_count}}"
        );
    }}
}}

fn test_skips_unused_wc_padding() {{
    let mut desc = zeroed_descriptor();
    // Place sentinel bytes in immutable zero-initialized padding regions that
    // write_in_place must never touch (12.3 KiB unk_fd4 + unused register/alt tails).
    desc.unk_fd4.fill(0x5a);
    let unused_reg_start = COMPUTE_REGISTERS_MAX;
    for entry in &mut desc.registers.entries[unused_reg_start..] {{
        *entry = RegisterWrite::new(0x5a5a_5a5a, 0x5a5a_5a5a_5a5a_5a5a);
    }}
    for entry in &mut desc.alt_registers.entries[ALT_REGISTERS..] {{
        *entry = RegisterWrite::new(0x3c3c_3c3c, 0x3c3c_3c3c_3c3c_3c3c);
    }}
    desc.alt_registers.mcache.fill(McacheRange {{
        start: 0x6969_6969_6969_6969,
        end: 0x9696_9696_9696_9696,
    }});

    let args = fixture(ComputeProgram::V25F84, false);
    desc.write_in_place(&args, &[], 0, 0).unwrap();

    assert!(
        desc.unk_fd4.iter().all(|&b| b == 0x5a),
        "write_in_place must not touch 12.3 KiB unk_fd4 tail"
    );
    for entry in &desc.registers.entries[unused_reg_start..] {{
        assert_eq!({{ entry.reg }}, 0x5a5a_5a5a);
        assert_eq!({{ entry.value }}, 0x5a5a_5a5a_5a5a_5a5a);
    }}
    for entry in &desc.alt_registers.entries[ALT_REGISTERS..] {{
        assert_eq!({{ entry.reg }}, 0x3c3c_3c3c);
        assert_eq!({{ entry.value }}, 0x3c3c_3c3c_3c3c_3c3c);
    }}
    for entry in &desc.alt_registers.mcache {{
        assert_eq!({{ entry.start }}, 0x6969_6969_6969_6969);
        assert_eq!({{ entry.end }}, 0x9696_9696_9696_9696);
    }}
}}

fn test_error_leaves_slot_untouched() {{
    let mut desc = zeroed_descriptor();
    let valid = fixture(ComputeProgram::V25F84, true);
    desc.write_zeroed(&valid).unwrap();
    let before = as_bytes(&desc).to_vec();

    // 1. cdm_end_va < cdm_va
    let mut bad_cdm = fixture(ComputeProgram::V25F84, false);
    bad_cdm.cdm_end_va = bad_cdm.cdm_va - 1;
    assert_eq!(desc.write_in_place(&bad_cdm, &[], 0, 0), Err(EINVAL));
    assert_eq!(as_bytes(&desc), before.as_slice());

    // 2. misaligned sampler_heap_va
    let mut bad_sampler = fixture(ComputeProgram::G17P, false);
    bad_sampler.sampler_heap_va = 0x10_0030_0004;
    bad_sampler.sampler_count = 4;
    assert_eq!(desc.write_in_place(&bad_sampler, &[], 0, 0), Err(EINVAL));
    assert_eq!(as_bytes(&desc), before.as_slice());

    // 3. invalid mcache range (size == 0)
    let bad_write = [WriteRange {{ va: 0x10_0020_0000, size: 0 }}];
    assert_eq!(desc.write_in_place(&fixture(ComputeProgram::G17P, false), &bad_write, 1, 0), Err(EINVAL));
    assert_eq!(as_bytes(&desc), before.as_slice());

    // 4. too many mcache ranges (> 16)
    let too_many = [WriteRange {{ va: 0x10_0020_0000, size: 0x1000 }}; MCACHE_INLINE_RANGES + 1];
    assert_eq!(desc.write_in_place(&fixture(ComputeProgram::G17P, false), &too_many, 1, 0), Err(EINVAL));
    assert_eq!(as_bytes(&desc), before.as_slice());

    // 5. descriptor_va overflow
    let mut bad_va = fixture(ComputeProgram::V25F84, false);
    bad_va.descriptor_va = u64::MAX - 0x20;
    assert_eq!(desc.write_in_place(&bad_va, &[], 0, 0), Err(EINVAL));
    assert_eq!(as_bytes(&desc), before.as_slice());
}}

fn main() {{
    test_structural_wiring();
    test_bit_exact_transitions_from_dirty_slot();
    test_skips_unused_wc_padding();
    test_error_leaves_slot_untouched();
    println!("PASS: g17-compute-inplace-tests");
}}
'''


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument('--mutation', choices=sorted(MUTATIONS), default=None)
    args = parser.parse_args()

    src = {
        'fwmod': (G17 / 'fw/mod.rs').read_text(),
        'kick': (G17 / 'fw/kick.rs').read_text(),
        'compute': (G17 / 'fw/compute.rs').read_text(),
        'queue_compute': (G17 / 'queue/compute.rs').read_text(),
        'object': (G17 / 'object.rs').read_text(),
    }
    if args.mutation:
        key, old, new = MUTATIONS[args.mutation]
        src[key] = replace_once(src[key], old, new)

    code = build_harness(src)
    with tempfile.TemporaryDirectory(prefix='g17-compute-inplace-') as tmp:
        rs = Path(tmp) / 'test.rs'
        exe = Path(tmp) / 'test'
        rs.write_text(code)
        rustc = os.environ.get('RUSTC', 'rustc')
        comp = subprocess.run([rustc, '--edition=2021', '-O', str(rs), '-o', str(exe)],
                              capture_output=True, text=True)
        if comp.returncode != 0:
            sys.stderr.write(comp.stdout + comp.stderr)
            return 2
        run = subprocess.run([str(exe)], capture_output=True, text=True)
        sys.stdout.write(run.stdout)
        sys.stderr.write(run.stderr)
        return run.returncode


if __name__ == '__main__':
    raise SystemExit(main())
