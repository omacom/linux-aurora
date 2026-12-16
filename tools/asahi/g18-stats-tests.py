#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Compile and execute G18 qualified telemetry (agx_stats / fdinfo) host tests."""

import argparse
from pathlib import Path
import re
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]


def extract_block(text: str, marker: str) -> str:
    start = text.index(marker)
    idx = text.index("{", start) + 1
    depth = 1
    while depth:
        depth += (text[idx] == "{") - (text[idx] == "}")
        idx += 1
    return text[start:idx]


def extract_j873_perf_states(initdata_text: str) -> list[int]:
    m = re.search(
        r"pub\(crate\)\s+const\s+J873_GPU_PERF_STATES:\s*\[\(u32,\s*u32\);\s*\d+\]\s*=\s*\[(.*?)\];",
        initdata_text,
        re.S,
    )
    if not m:
        raise RuntimeError("J873_GPU_PERF_STATES missing in g18/fw/initdata.rs")
    pairs = re.findall(r"\(\s*(\d+)\s*,\s*\d+\s*\)", m.group(1))
    if not pairs:
        raise RuntimeError("No entries parsed from J873_GPU_PERF_STATES")
    return [int(mhz) for mhz in pairs]


def extract_j873_num_perf_states(initdata_text: str) -> int:
    m = re.search(
        r"pub\(crate\)\s+const\s+J873_GPU_NUM_PERF_STATES:\s*u32\s*=\s*(\d+);",
        initdata_text,
    )
    if not m:
        raise RuntimeError("J873_GPU_NUM_PERF_STATES missing in g18/fw/initdata.rs")
    return int(m.group(1))


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "--mutation",
        choices=(
            "drop-26b123-protocol",
            "admit-26a428-pstate",
            "drop-register-qualified",
            "drop-stats-snapshot",
            "drop-detach-clear",
            "drop-suspend-guard",
            "drop-util-unsupported",
            "drop-pstate-ts-order",
            "drop-invalid-ts-order",
            "allow-equal-ts-conflict",
            "drop-immediate-discard",
        ),
    )
    args = ap.parse_args()

    driver_text = (ROOT / "drivers/gpu/drm/asahi/driver.rs").read_text()
    drm_text = (ROOT / "drivers/gpu/drm/asahi/g18/drm.rs").read_text()
    g18_stats_text = (ROOT / "drivers/gpu/drm/asahi/g18/stats.rs").read_text()
    g17_stats_text = (ROOT / "drivers/gpu/drm/asahi/g17/stats.rs").read_text()
    initdata_text = (ROOT / "drivers/gpu/drm/asahi/g18/fw/initdata.rs").read_text()
    telemetry_path = ROOT / "drivers/gpu/drm/asahi/g17/telemetry.rs"

    if args.mutation == "drop-26b123-protocol":
        mutated = g18_stats_text.replace(
            "RootProfile::J873G18G26B123 => PSTATE_ONLY,",
            "RootProfile::J873G18G26B123 => Protocol::NONE,",
            1,
        )
        assert mutated != g18_stats_text
        g18_stats_text = mutated
    elif args.mutation == "admit-26a428-pstate":
        mutated = g18_stats_text.replace(
            "_ => Protocol::NONE,",
            "_ => PSTATE_ONLY,",
            1,
        )
        assert mutated != g18_stats_text
        g18_stats_text = mutated
    elif args.mutation == "drop-register-qualified":
        probe = extract_block(driver_text, "pub(crate) fn probe_g18")
        mutated_probe = probe.replace(
            "crate::sysfs_exports::register_qualified(",
            "crate::sysfs_exports::register(",
            1,
        )
        assert mutated_probe != probe
        driver_text = driver_text.replace(probe, mutated_probe, 1)
    elif args.mutation == "drop-stats-snapshot":
        impl_gpu = extract_block(drm_text, "impl gpu::Gpu for G18DrmGpu")
        mutated_impl = impl_gpu.replace(
            "fn stats_snapshot(&self) -> Option<Arc<stats::StatsSnapshot>> { self.stats.clone() }",
            "fn stats_snapshot(&self) -> Option<Arc<stats::StatsSnapshot>> { None }",
            1,
        )
        assert mutated_impl != impl_gpu
        drm_text = drm_text.replace(impl_gpu, mutated_impl, 1)
    elif args.mutation == "drop-detach-clear":
        detach = extract_block(g18_stats_text, "pub(crate) fn detach")
        mutated_detach = detach.replace("inner.rings = [None, None];", "", 1)
        assert mutated_detach != detach
        g18_stats_text = g18_stats_text.replace(detach, mutated_detach, 1)
    elif args.mutation == "drop-suspend-guard":
        drain = extract_block(g18_stats_text, "fn drain_role")
        mutated_drain = drain.replace("self.suspended || ", "", 1)
        assert mutated_drain != drain
        g18_stats_text = g18_stats_text.replace(drain, mutated_drain, 1)
    elif args.mutation == "drop-util-unsupported":
        read_fn = extract_block(g18_stats_text, "fn read_qualified(&mut self")
        mutated_read = read_fn.replace("view.util_status = UNSUPPORTED;", "", 1)
        assert mutated_read != read_fn
        g18_stats_text = g18_stats_text.replace(read_fn, mutated_read, 1)
    elif args.mutation == "drop-pstate-ts-order":
        drain = extract_block(g18_stats_text, "fn drain_role")
        mutated_drain = drain.replace(
            "ts > self.latest_pstate_ts",
            "true",
            1,
        )
        assert mutated_drain != drain
        g18_stats_text = g18_stats_text.replace(drain, mutated_drain, 1)
    elif args.mutation == "drop-invalid-ts-order":
        drain = extract_block(g18_stats_text, "fn drain_role")
        mutated_drain = drain.replace(
            "self.latest_pstate_ts = ts;",
            "if view.pstate_status == VALID { self.latest_pstate_ts = ts; }",
            1,
        )
        assert mutated_drain != drain
        g18_stats_text = g18_stats_text.replace(drain, mutated_drain, 1)
    elif args.mutation == "allow-equal-ts-conflict":
        drain = extract_block(g18_stats_text, "fn drain_role")
        mutated_drain = drain.replace(
            "self.pstate_view.pstate_status = UNAVAILABLE;\n                            self.pstate_view.pstate = 0;",
            "self.pstate_view = view;",
            1,
        )
        assert mutated_drain != drain
        g18_stats_text = g18_stats_text.replace(drain, mutated_drain, 1)
    elif args.mutation == "drop-immediate-discard":
        inv = extract_block(g18_stats_text, "fn invalidate")
        mutated_inv = inv.replace("self.discard_queued_now(0);", "", 1)
        assert mutated_inv != inv
        g18_stats_text = g18_stats_text.replace(inv, mutated_inv, 1)

    probe_g18 = extract_block(driver_text, "pub(crate) fn probe_g18")
    impl_gpu = extract_block(drm_text, "impl gpu::Gpu for G18DrmGpu")
    pstate_only = extract_block(g18_stats_text, "pub(crate) const PSTATE_ONLY:") + ";"
    proto_fn = extract_block(g18_stats_text, "pub(crate) const fn protocol_for_profile")
    ptrs_struct = extract_block(g18_stats_text, "pub(crate) struct StatsRingPtrs")
    inner_struct = extract_block(g18_stats_text, "struct G18StatsInner")
    inner_impl = extract_block(g18_stats_text, "impl G18StatsInner")
    detach_fn = extract_block(g18_stats_text, "pub(crate) fn detach")

    state_freqs_struct = extract_block(g17_stats_text, "pub(crate) struct StateFrequencies")
    state_freqs_impl = extract_block(g17_stats_text, "impl StateFrequencies")
    reports_pstate_fn = extract_block(g17_stats_text, "pub(crate) const fn reports_pstate")
    qualify_fn = extract_block(g17_stats_text, "pub(crate) fn qualify")
    qualify_fn = qualify_fn.replace("super::telemetry::", "telemetry::")
    reports_pstate_fn = reports_pstate_fn.replace("super::telemetry::", "telemetry::")

    j873_mhz = extract_j873_perf_states(initdata_text)
    j873_num = extract_j873_num_perf_states(initdata_text)

    has_register_qualified = "crate::sysfs_exports::register_qualified(" in probe_g18
    has_stats_snapshot = "self.stats.clone()" in impl_gpu
    has_detach_clear = "inner.rings = [None, None];" in detach_fn and "inner.invalidate();" in detach_fn

    mhz_literal = ", ".join(str(x) for x in j873_mhz[: j873_num + 1])

    rust_src = f"""
#![allow(dead_code)]
#[path = "{telemetry_path}"]
mod telemetry;

use core::sync::atomic::{{fence, AtomicU64, Ordering}};
use telemetry::{{Protocol, Readout, Telemetry, STALE, UNAVAILABLE, UNSUPPORTED, VALID}};

const STATS_CAPACITY: u32 = telemetry::STATISTICS_RING_RECORDS;
const STATS_PRODUCER_OFFSET: usize = 0x20;
const MAX_AGE_NS: u64 = 16_000_000;
const ALLOWED_TAGS: u64 = 0x1_5fff_0000;
const EVENT_WORDS: usize = 18;
const EVENT_RECORD_SIZE: usize = EVENT_WORDS * core::mem::size_of::<u32>();
const UTIL_SOURCE_UNSUPPORTED: u32 = 2;

static HOST_NS: AtomicU64 = AtomicU64::new(1_000_000);
fn now_ns() -> u64 {{
    HOST_NS.load(Ordering::Relaxed)
}}

macro_rules! pr_err {{
    ($($arg:tt)*) => {{}};
}}
macro_rules! pr_warn {{
    ($($arg:tt)*) => {{}};
}}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum RootProfile {{
    J873G18G26A428,
    J873G18G26B123,
}}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
{state_freqs_struct}

{state_freqs_impl}

{reports_pstate_fn}

{qualify_fn}

{pstate_only}

{proto_fn}

#[derive(Clone, Copy)]
{ptrs_struct}

{inner_struct}

{inner_impl}

struct MockRing {{
    state: Box<[u32; 16]>,
    entries: Box<[[u32; EVENT_WORDS]; 256]>,
}}

impl MockRing {{
    fn new() -> Self {{
        Self {{
            state: Box::new([0u32; 16]),
            entries: Box::new([[0u32; EVENT_WORDS]; 256]),
        }}
    }}

    fn ptrs(&self) -> StatsRingPtrs {{
        StatsRingPtrs {{
            state: self.state.as_ptr() as usize,
            ring: self.entries.as_ptr() as usize,
        }}
    }}

    fn consumer(&self) -> u32 {{
        u32::from_le(self.state[0])
    }}

    fn producer(&self) -> u32 {{
        u32::from_le(self.state[STATS_PRODUCER_OFFSET / 4])
    }}

    fn push(&mut self, words: [u32; EVENT_WORDS]) {{
        let prod = self.producer();
        for (i, &w) in words.iter().enumerate() {{
            self.entries[prod as usize][i] = w.to_le();
        }}
        let next = (prod + 1) & (STATS_CAPACITY - 1);
        self.state[STATS_PRODUCER_OFFSET / 4] = next.to_le();
    }}

    fn push_pstate(&mut self, end_ts: u64, state: u32) {{
        let mut interval = [0u32; EVENT_WORDS];
        interval[0] = 0x19;
        interval[1] = end_ts as u32;
        interval[2] = (end_ts >> 32) as u32;
        self.push(interval);

        let mut rep = [0u32; EVENT_WORDS];
        rep[0] = 0x1b;
        rep[1] = state;
        rep[3] = state;
        self.push(rep);
    }}
}}

fn main() {{
    assert!({str(has_register_qualified).lower()}, "probe_g18 must call sysfs_exports::register_qualified");
    assert!({str(has_stats_snapshot).lower()}, "G18DrmGpu::stats_snapshot must return self.stats.clone()");
    assert!({str(has_detach_clear).lower()}, "G18Stats::detach must clear ring pointers and invalidate telemetry");

    let j873_mhz: [u32; {j873_num + 1}] = [{mhz_literal}];
    let freqs = StateFrequencies::new(j873_mhz.iter().copied())
        .expect("J873 14 states fit in StateFrequencies");
    assert_eq!(freqs.max_pstate(), {j873_num});
    assert_eq!(freqs.hz(0), None);
    assert_eq!(freqs.hz(1), Some(u64::from(j873_mhz[1]) * 1_000_000));
    assert_eq!(freqs.hz({j873_num}), Some(u64::from(j873_mhz[{j873_num}]) * 1_000_000));
    assert_eq!(freqs.hz({j873_num + 1}), None);
    assert_eq!(freqs.max_hz(), Some(1_735_000_000));

    let proto_b123 = protocol_for_profile(RootProfile::J873G18G26B123);
    assert!(proto_b123.reports_pstate(), "26B123 must report pstate");
    assert_eq!(proto_b123.util_period_ticks, 0, "26B123 does not emit tag-0x13 utilisation");
    let proto_a428 = protocol_for_profile(RootProfile::J873G18G26A428);
    assert!(!proto_a428.reports_pstate(), "unmeasured 26A428 must fail closed");

    // 1. Live ring decode + zero-filled tag-0x13 exclusion.
    let mut r0 = MockRing::new();
    let mut r1 = MockRing::new();
    let mut inner = G18StatsInner::new(proto_b123, freqs.max_pstate());
    inner.rings = [Some(r0.ptrs()), Some(r1.ptrs())];

    let mut util13 = [0u32; EVENT_WORDS];
    util13[0] = 0x13;
    util13[1] = 192_000;
    util13[3] = 50;
    util13[4] = 50;
    util13[6] = 50;
    r0.push(util13);
    r0.push_pstate(200, {j873_num});
    // Older pstate on role 1 must NOT replace newer pstate on role 0.
    r1.push_pstate(100, 1);

    let view = inner.read_qualified(Some(&freqs));
    assert_eq!(view.pstate_status, VALID);
    assert_eq!(view.pstate, {j873_num}, "newer role-0 pstate (ts=200) must beat older role-1 pstate (ts=100)");
    assert_eq!(view.pstate_timestamp, 200);
    assert_eq!(view.achieved_frequency_hz, 1_735_000_000);
    assert_eq!(view.util_status, UNSUPPORTED, "26B123 must fail closed on tag-0x13 utilisation");
    assert_eq!(view.util_source, UTIL_SOURCE_UNSUPPORTED);
    assert_eq!(view.busy_status, UNSUPPORTED);
    assert_eq!(r0.consumer(), r0.producer());
    assert_eq!(r1.consumer(), r1.producer());

    // Reverse drain order (role 1 drained before role 0) gives the same newer pstate.
    let mut r0b = MockRing::new();
    let mut r1b = MockRing::new();
    let mut inner_rev = G18StatsInner::new(proto_b123, freqs.max_pstate());
    inner_rev.rings = [Some(r0b.ptrs()), Some(r1b.ptrs())];
    r0b.push_pstate(200, {j873_num});
    r1b.push_pstate(100, 1);
    inner_rev.drain_role(1);
    inner_rev.drain_role(0);
    let view_rev = inner_rev.read_qualified(Some(&freqs));
    assert_eq!(view_rev.pstate_status, VALID);
    assert_eq!(view_rev.pstate, {j873_num});
    assert_eq!(view_rev.pstate_timestamp, 200);

    // Newer observation on role 1 DOES supersede role 0.
    r1.push_pstate(300, 5);
    let view_newer = inner.read_qualified(Some(&freqs));
    assert_eq!(view_newer.pstate_status, VALID);
    assert_eq!(view_newer.pstate, 5);
    assert_eq!(view_newer.pstate_timestamp, 300);

    // 2. Recovery invalidating an EMPTY ring must NOT drop the first new post-recovery pstate.
    assert_eq!(r0.consumer(), r0.producer());
    assert_eq!(r1.consumer(), r1.producer());
    inner.invalidate();
    let stale_after_empty_rec = inner.read_qualified(Some(&freqs));
    assert_eq!(stale_after_empty_rec.pstate_status, STALE);
    r0.push_pstate(500, {j873_num});
    let after_first_post_rec = inner.read_qualified(Some(&freqs));
    assert_eq!(r0.consumer(), r0.producer());
    assert_eq!(after_first_post_rec.pstate_status, VALID, "first post-recovery record on empty ring must not be dropped");
    assert_eq!(after_first_post_rec.pstate, {j873_num});
    assert_eq!(after_first_post_rec.achieved_frequency_hz, 1_735_000_000);

    // 3. Recovery invalidating a NON-EMPTY ring immediately discards queued pre-recovery records.
    r0.push_pstate(600, 7);
    assert_ne!(r0.consumer(), r0.producer());
    inner.invalidate();
    assert_eq!(r0.consumer(), r0.producer(), "invalidate must discard already-queued pre-recovery records immediately");
    let stale_after_nonempty_rec = inner.read_qualified(Some(&freqs));
    assert_eq!(stale_after_nonempty_rec.pstate_status, STALE, "discarded pre-recovery record must never be published");
    r0.push_pstate(700, 11);
    let fresh_after_nonempty_rec = inner.read_qualified(Some(&freqs));
    assert_eq!(fresh_after_nonempty_rec.pstate_status, VALID);
    assert_eq!(fresh_after_nonempty_rec.pstate, 11);

    // 4. Suspend guard advances consumer cursors without publishing pstate.
    inner.suspended = true;
    inner.invalidate();
    r0.push_pstate(800, 12);
    inner.drain_role(0);
    assert_eq!(r0.consumer(), r0.producer());
    let view_susp = inner.read_qualified(Some(&freqs));
    assert_eq!(view_susp.pstate_status, STALE, "suspended drain must not publish valid pstate");
    inner.suspended = false;
    inner.invalidate();

    // 5. Malformed / out-of-range 0x1b timestamp ordering is drain-order independent:
    //    (a) newer malformed (ts=300) beats older valid reports (ts=200, 250) in BOTH drain orders.
    for &drain_malformed_first in &[false, true] {{
        let mut ra = MockRing::new();
        let mut rb = MockRing::new();
        let mut t = G18StatsInner::new(proto_b123, freqs.max_pstate());
        t.rings = [Some(ra.ptrs()), Some(rb.ptrs())];
        ra.push_pstate(200, {j873_num});
        ra.push_pstate(250, 5);
        rb.push_pstate(300, {j873_num + 1});
        if drain_malformed_first {{
            t.drain_role(1);
            t.drain_role(0);
        }} else {{
            t.drain_role(0);
            t.drain_role(1);
        }}
        let v = t.read_qualified(Some(&freqs));
        assert_eq!(v.pstate_status, UNAVAILABLE, "newer malformed 0x1b must fail closed regardless of drain order");
    }}
    //    (b) older malformed (ts=100) must NOT override newer valid (ts=200) in EITHER drain order.
    for &drain_malformed_first in &[false, true] {{
        let mut ra = MockRing::new();
        let mut rb = MockRing::new();
        let mut t = G18StatsInner::new(proto_b123, freqs.max_pstate());
        t.rings = [Some(ra.ptrs()), Some(rb.ptrs())];
        ra.push_pstate(200, {j873_num});
        rb.push_pstate(100, {j873_num + 1});
        if drain_malformed_first {{
            t.drain_role(1);
            t.drain_role(0);
        }} else {{
            t.drain_role(0);
            t.drain_role(1);
        }}
        let v = t.read_qualified(Some(&freqs));
        assert_eq!(v.pstate_status, VALID);
        assert_eq!(v.pstate, {j873_num});
        assert_eq!(v.pstate_timestamp, 200);
    }}
    //    (c) equal-timestamp valid vs malformed fails closed in BOTH drain orders.
    for &drain_malformed_first in &[false, true] {{
        let mut ra = MockRing::new();
        let mut rb = MockRing::new();
        let mut t = G18StatsInner::new(proto_b123, freqs.max_pstate());
        t.rings = [Some(ra.ptrs()), Some(rb.ptrs())];
        ra.push_pstate(400, 5);
        rb.push_pstate(400, {j873_num + 1});
        if drain_malformed_first {{
            t.drain_role(1);
            t.drain_role(0);
        }} else {{
            t.drain_role(0);
            t.drain_role(1);
        }}
        assert_eq!(t.read_qualified(Some(&freqs)).pstate_status, UNAVAILABLE);
    }}
    //    (d) equal-timestamp conflicting valid states (1 vs 13) fail closed in BOTH drain orders,
    //        while matching valid states at the same timestamp stay valid.
    for &drain_role1_first in &[false, true] {{
        let mut ra = MockRing::new();
        let mut rb = MockRing::new();
        let mut t = G18StatsInner::new(proto_b123, freqs.max_pstate());
        t.rings = [Some(ra.ptrs()), Some(rb.ptrs())];
        ra.push_pstate(450, 1);
        rb.push_pstate(450, {j873_num});
        if drain_role1_first {{
            t.drain_role(1);
            t.drain_role(0);
        }} else {{
            t.drain_role(0);
            t.drain_role(1);
        }}
        let v = t.read_qualified(Some(&freqs));
        assert_eq!(v.pstate_status, UNAVAILABLE, "conflicting valid states at equal timestamp must fail closed in both drain orders");
        assert_eq!(v.achieved_frequency_hz, 0);
        // A strictly newer valid observation recovers cleanly after an equal-timestamp conflict.
        ra.push_pstate(460, 5);
        let recovered = t.read_qualified(Some(&freqs));
        assert_eq!(recovered.pstate_status, VALID);
        assert_eq!(recovered.pstate, 5);
    }}
    for &drain_role1_first in &[false, true] {{
        let mut ra = MockRing::new();
        let mut rb = MockRing::new();
        let mut t = G18StatsInner::new(proto_b123, freqs.max_pstate());
        t.rings = [Some(ra.ptrs()), Some(rb.ptrs())];
        ra.push_pstate(470, {j873_num});
        rb.push_pstate(470, {j873_num});
        if drain_role1_first {{
            t.drain_role(1);
            t.drain_role(0);
        }} else {{
            t.drain_role(0);
            t.drain_role(1);
        }}
        let v = t.read_qualified(Some(&freqs));
        assert_eq!(v.pstate_status, VALID, "matching valid states at equal timestamp must stay valid");
        assert_eq!(v.pstate, {j873_num});
        assert_eq!(v.achieved_frequency_hz, 1_735_000_000);
    }}

    // 6. Unexpected tag quarantines the role, invalidates telemetry, and drains valid cursors.
    r0.push_pstate(1000, 3);
    assert_eq!(inner.read_qualified(Some(&freqs)).pstate, 3);
    let mut bad = [0u32; EVENT_WORDS];
    bad[0] = 0x3f;
    r0.push(bad);
    let view_q = inner.read_qualified(Some(&freqs));
    assert!(inner.any_quarantined());
    assert_eq!(r0.consumer(), r0.producer());
    assert_eq!(view_q.pstate_status, STALE);

    // 7. Unmeasured 26A428 fails closed on pstate, utilisation, and busy_ns.
    let mut inner_a428 = G18StatsInner::new(proto_a428, freqs.max_pstate());
    let view_a428 = inner_a428.read_qualified(Some(&freqs));
    assert_eq!(view_a428.pstate_status, UNSUPPORTED);
    assert_eq!(view_a428.util_status, UNSUPPORTED);
    assert_eq!(view_a428.busy_status, UNSUPPORTED);

    println!("ok: g18 qualified telemetry tests passed");
}}
"""

    with tempfile.TemporaryDirectory() as td:
        src = Path(td) / "test.rs"
        exe = Path(td) / "test"
        src.write_text(rust_src)
        subprocess.run(["rustc", "--edition=2021", str(src), "-o", str(exe)], check=True)
        run = subprocess.run([str(exe)])
        return run.returncode


if __name__ == "__main__":
    sys.exit(main())
