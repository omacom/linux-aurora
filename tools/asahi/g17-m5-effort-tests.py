#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host test for M5 submission_effort() honoring BusyRuns::bound alongside waited.

Extracts production `submission_effort()` from `drivers/gpu/drm/asahi/g17/initdata.rs`
and `Effort` / `BusyRuns` from `drivers/gpu/drm/asahi/g17/power.rs`, verifying:
1. M5 publishes FULL_EFFORT when a client is continuously GPU-bound (`bound == true`)
   even when `waited == false` (pipelined submission loops).
2. M5 still publishes FULL_EFFORT when `waited == true` (submit-and-wait loops).
3. M5 publishes FULL_EFFORT when `compute_waited == true` (scoped pure-compute syncobj waits).
4. M5 publishes 0 when none of `waited`, `bound`, or `compute_waited` hold (paced work with
   idle gaps >= 2 ms) and decays cleanly back to 0 after IDLE_HOLD_NS of idle.
5. `idle_check()` in `drivers/gpu/drm/asahi/g17/mod.rs` arms the idle recheck when a direct
   submission was submitted and already retired before it ran: the work in flight it passes to
   `Effort::idle()` and `idle_hold()` (evaluated from its source) is false then.
"""
import argparse
import os
import re
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
G17 = ROOT / 'drivers/gpu/drm/asahi/g17'


def item(source, signature):
    assert source.count(signature) == 1, signature
    start = source.index(signature)
    begin = source.index('{', start)
    depth, end = 1, begin + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


def build_harness(mutation=None):
    init_src = (G17 / 'initdata.rs').read_text()
    power_src = (G17 / 'power.rs').read_text()
    mod_src = (G17 / 'mod.rs').read_text()
    runtime_src = (G17 / 'runtime.rs').read_text()

    idle_fn = item(mod_src, 'fn idle_check(')
    assert re.search(
        r'let\s+active\s*=\s*self\s*\.\s*direct_idle\s*\.\s*observe\('
        r'\s*&mut\s+self\s*\.\s*effort\s*,'
        r'\s*direct\s*\.\s*submissions\s*,'
        r'\s*direct\s*\.\s*exits\s*,'
        r'\s*in_flight\s*,'
        r'\s*direct_publishing\s*,?\s*\)',
        idle_fn,
    ), idle_fn
    idle_args = [' '.join(a.split()) for a in
                 re.findall(r'self\s*\.\s*effort\s*\.\s*idle\(\s*now_ns\s*,\s*([^)]*?)\s*,?\s*\)',
                            idle_fn)]
    hold_args = [' '.join(a.split()) for a in
                 re.findall(r'self\s*\.\s*idle_hold\(\s*now_ns\s*,\s*([^,)]*?)\s*(?:,\s*[^)]*)?\)',
                            idle_fn)]
    assert len(idle_args) == 1 and len(hold_args) == 1, (idle_args, hold_args)
    for arg in idle_args + hold_args:
        assert re.fullmatch(r'[a-z_ |!&()]+', arg), arg

    sub_fn = item(init_src, 'pub(super) fn submission_effort(').replace('pub(super) ', '')
    if mutation == 'm5-ignores-bound':
        sub_fn = sub_fn.replace('if waited || bound', 'if waited', 1)

    effort_struct = item(power_src, 'pub(super) struct Effort')
    effort_impl = item(power_src, 'impl Effort')
    direct_idle_struct = item(power_src, 'pub(super) struct DirectIdle')
    direct_idle_impl = item(power_src, 'impl DirectIdle')
    if mutation == 'idle-counts-submitted':
        assert 'in_flight || direct_publishing' in direct_idle_impl
        direct_idle_impl = direct_idle_impl.replace(
            'in_flight || direct_publishing',
            'in_flight || direct_publishing || progressed',
            1,
        )
    busy_struct = item(power_src, 'pub(super) struct BusyRuns')
    busy_run_struct = item(power_src, 'struct BusyRun ')
    busy_run_impl = item(power_src, 'impl BusyRun ')
    busy_impl = item(power_src, 'impl BusyRuns')
    decode_fn = item(power_src, 'pub(super) const fn decode_idle_hold_policy(').replace('pub(super) ', '')
    ac_policy_fn = item(power_src, 'pub(super) const fn ac_policy_enabled(').replace('pub(super) ', '')
    policy_struct = item(power_src, 'pub(super) struct IdleHoldPolicy')
    eff_hold_fn = item(power_src, 'pub(super) fn effective_idle_hold_ms(').replace('pub(super) ', '')
    hold_struct = item(power_src, 'pub(super) struct Hold')
    hold_impl = item(power_src, 'impl Hold')
    idle_hold_fn = item(mod_src, 'fn idle_hold(')
    assert 'power::idle_hold_policy()' in idle_hold_fn, idle_hold_fn
    fw_submit_fn = item(mod_src, 'fn note_submission(&mut self) -> Result')
    assert 'power::ac_policy_enabled(' in fw_submit_fn, fw_submit_fn
    assert 'power::ac_policy_enabled(' in idle_fn, idle_fn
    compute_host_impl = item(runtime_src, "impl compute::Host for ComputeHost<'_>")
    compute_submit_fn = item(compute_host_impl, 'fn note_submission(&mut self) -> Result')
    assert 'power::ac_policy_enabled(' in compute_submit_fn, compute_submit_fn

    parts = '\n'.join([
        effort_struct, effort_impl, direct_idle_struct, direct_idle_impl,
        busy_run_struct, busy_run_impl, busy_struct, busy_impl,
        hold_struct, hold_impl,
        decode_fn, ac_policy_fn,
        '#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]\n' + policy_struct, eff_hold_fn,
    ]).replace('pub(super) ', '')

    return f'''
const FULL_EFFORT: u32 = 0x10000;
const IDLE_HOLD_NS: u64 = 16_000_000;
const FIRMWARE_IDLE_OFF_MS: u32 = 2;
const AC_BUSY_HOLD_MS: u32 = 100;
const AC_BUSY_HOLD_NS: u64 = AC_BUSY_HOLD_MS as u64 * 1_000_000;
const AC_BUSY_PERMILLE: u32 = 200;
const IDLE_HOLD_USER_OVERRIDE_BIT: u32 = 1 << 31;
const IDLE_HOLD_MS_MASK: u32 = !IDLE_HOLD_USER_OVERRIDE_BIT;
const CLIENT_RUNS: usize = 16;

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
enum IdleAction {{ None, Clear, Recheck(u64) }}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
enum HoldAction {{ None, Assert, Release, Recheck(u64) }}

{parts}

struct MockInitData {{
    m5: bool,
    coarse_base_opp: bool,
    active_effort: u32,
}}

impl MockInitData {{
    fn uses_base_for_light_work(&self) -> bool {{
        !self.m5 && self.coarse_base_opp
    }}

    {sub_fn}
}}

fn main() {{
    let m5 = MockInitData {{ m5: true, coarse_base_opp: false, active_effort: 0 }};
    let g17p = MockInitData {{ m5: false, coarse_base_opp: false, active_effort: 0x5555 }};
    let large_gap = MockInitData {{ m5: false, coarse_base_opp: true, active_effort: 0x5555 }};

    // Direct policy matrix on M5 vs non-M5 (and a coarse base OPP).
    assert_eq!(m5.submission_effort(FULL_EFFORT, false, false, false), 0);
    assert_eq!(m5.submission_effort(FULL_EFFORT, false, false, true), FULL_EFFORT);
    assert_eq!(m5.submission_effort(FULL_EFFORT, true, false, false), FULL_EFFORT);
    assert_eq!(m5.submission_effort(FULL_EFFORT, false, true, false), FULL_EFFORT);
    assert_eq!(m5.submission_effort(FULL_EFFORT, true, true, false), FULL_EFFORT);
    assert_eq!(m5.submission_effort(0, true, true, true), 0);

    assert_eq!(g17p.submission_effort(FULL_EFFORT, false, false, false), 0x5555);
    assert_eq!(g17p.submission_effort(FULL_EFFORT, false, true, false), FULL_EFFORT);
    assert_eq!(g17p.submission_effort(FULL_EFFORT, false, false, true), FULL_EFFORT);

    assert_eq!(large_gap.submission_effort(FULL_EFFORT, false, false, false), 0);
    assert_eq!(large_gap.submission_effort(FULL_EFFORT, true, false, false), 0);
    assert_eq!(large_gap.submission_effort(FULL_EFFORT, false, true, false), FULL_EFFORT);
    assert_eq!(large_gap.submission_effort(FULL_EFFORT, false, false, true), FULL_EFFORT);
    assert_eq!(large_gap.submission_effort(0, true, true, true), 0);

    // End-to-end pipelined compute loop on M5 without host waiters:
    // 24 MHz clock -> idle_ticks = 2 ms = 48_000 ticks, hold_ticks = 16 ms = 384_000 ticks.
    let idle_ticks = 48_000u64;
    let hold_ticks = 384_000u64;
    let mut runs = BusyRuns::new();
    let mut effort = Effort::new();

    effort.submit();
    let mut tick = 100_000u64;
    for _ in 0..500 {{
        // 40 us execution + 10 us gap (< 2 ms idle_ticks) -> sustained busy run (> 20 ms total).
        runs.note(7, tick, tick + 960, idle_ticks);
        tick += 1_200;
    }}
    assert!(runs.bound(tick, hold_ticks, idle_ticks));
    let changed = effort.note_bound(true);
    assert!(changed);
    assert_eq!(
        m5.submission_effort(
            FULL_EFFORT,
            effort.waited(),
            effort.bound(),
            effort.compute_waited(),
        ),
        FULL_EFFORT,
        "M5 must publish FULL_EFFORT when BusyRuns::bound is true even without a waiter",
    );

    // Idle decay clears streaming, bound, and effort cleanly back to 0.
    assert_eq!(effort.idle(1_000_000, false), IdleAction::Recheck(IDLE_HOLD_NS));
    assert_eq!(effort.idle(1_000_000 + IDLE_HOLD_NS, false), IdleAction::Clear);
    runs.end();
    assert!(!effort.bound());
    assert!(!runs.bound(tick, hold_ticks, idle_ticks));
    assert_eq!(
        m5.submission_effort(0, effort.waited(), effort.bound(), effort.compute_waited()),
        0,
    );

    // Paced work with 5 ms idle gaps stays unbound and publishes 0 on M5.
    let mut paced = 1_000_000u64;
    for _ in 0..20 {{
        runs.note(9, paced, paced + 24_000, idle_ticks);
        paced += 120_000; // 5 ms > 2 ms idle_ticks
    }}
    assert!(!runs.bound(paced, hold_ticks, idle_ticks));
    assert_eq!(m5.submission_effort(FULL_EFFORT, false, false, false), 0);

    // idle_check(): a direct submission submitted and retired before the check, so the port's
    // submission count moved but nothing is in flight. The effort must arm its recheck (and
    // later clear), and the idle hold must see no work, or the effort stays full until the
    // next submission.
    {{
        let mut direct_idle = DirectIdle::new();
        let mut direct = Effort::new();
        let active = direct_idle.observe(&mut direct, 1, 1, false, false);
        assert_eq!(
            direct.idle(5_000_000, {idle_args[0]}),
            IdleAction::Recheck(IDLE_HOLD_NS),
            "idle_check() must arm the idle recheck when the submission already retired",
        );
        assert_eq!(direct.idle(5_000_000 + IDLE_HOLD_NS, {idle_args[0]}), IdleAction::Clear);
        assert!(!({hold_args[0]}), "idle_hold() must see no work in flight");
    }}
    // ... and work still in flight keeps the effort and the hold, retired or not.
    for &submitted in &[false, true] {{
        let mut direct_idle = DirectIdle::new();
        let mut busy = Effort::new();
        let count = if submitted {{ 1 }} else {{ 0 }};
        let active = direct_idle.observe(&mut busy, count, count, true, false);
        if !submitted {{
            busy.submit();
        }}
        assert_eq!(busy.idle(5_000_000, {idle_args[0]}), IdleAction::None,
                   "idle_check() must keep the effort while work is in flight");
        assert!({hold_args[0]}, "idle_hold() must see the work in flight");
    }}

    // Atomic idle-hold snapshot: transitioning DT 16 ms -> sysfs 2 ms never tears into (16, true).
    {{
        let base = IdleHoldPolicy {{
            configured_ms: 16,
            coarse_base_opp: true,
            ..IdleHoldPolicy::default()
        }};
        let (dt_ms, dt_ov) = decode_idle_hold_policy(16);
        assert_eq!((dt_ms, dt_ov), (16, false));
        assert_eq!(
            effective_idle_hold_ms(IdleHoldPolicy {{
                configured_ms: dt_ms,
                user_overridden: dt_ov,
                ..base
            }}),
            FIRMWARE_IDLE_OFF_MS,
        );
        let (u2_ms, u2_ov) = decode_idle_hold_policy(2 | IDLE_HOLD_USER_OVERRIDE_BIT);
        assert_eq!((u2_ms, u2_ov), (2, true));
        assert_eq!(
            effective_idle_hold_ms(IdleHoldPolicy {{
                configured_ms: u2_ms,
                user_overridden: u2_ov,
                ..base
            }}),
            FIRMWARE_IDLE_OFF_MS,
        );
        let (u16_ms, u16_ov) = decode_idle_hold_policy(16 | IDLE_HOLD_USER_OVERRIDE_BIT);
        assert_eq!((u16_ms, u16_ov), (16, true));
        assert_eq!(
            effective_idle_hold_ms(IdleHoldPolicy {{
                configured_ms: u16_ms,
                user_overridden: u16_ov,
                ..base
            }}),
            16,
        );
    }}

    // AC inter-frame hold & warm-resume effort across 20-45 ms CPU gaps:
    // keeps Hold active and lifts Frame N+1 submission #1 to FULL_EFFORT on AC, while leaving
    // battery, low-power, s2idle, light compositing, and sysfs overrides untouched.
    {{
        const NS_MS: u64 = 1_000_000;
        let mut eff = Effort::new();
        let mut hold = Hold::new();
        eff.submit();
        eff.note_bound(true);
        eff.note_heavy(100 * NS_MS, false);
        assert_eq!(hold.step(100 * NS_MS, true, eff.submissions(), AC_BUSY_HOLD_MS), HoldAction::Assert);
        hold.asserted();
        assert_eq!(hold.step(100 * NS_MS, false, eff.submissions(), AC_BUSY_HOLD_MS), HoldAction::Recheck(AC_BUSY_HOLD_NS));
        assert_eq!(eff.idle(100 * NS_MS, false), IdleAction::Recheck(IDLE_HOLD_NS));

        // At +16 ms, Effort clears Region C to 0 (idle cores rest at base OPP) while recently_heavy
        // keeps Hold alive on both T6040 and coarse-base-OPP T6041.
        assert_eq!(eff.idle(116 * NS_MS, false), IdleAction::Clear);
        assert!(!eff.bound() && !eff.warm_boost() && eff.recently_heavy(116 * NS_MS));
        for coarse_base_opp in [false, true] {{
            assert_eq!(
                effective_idle_hold_ms(IdleHoldPolicy {{
                    configured_ms: 16,
                    coarse_base_opp,
                    ac_power: true,
                    recently_heavy: eff.recently_heavy(116 * NS_MS),
                    ..IdleHoldPolicy::default()
                }}),
                AC_BUSY_HOLD_MS,
            );
            // Battery, low-power, and sleep never extend.
            assert_eq!(
                effective_idle_hold_ms(IdleHoldPolicy {{
                    configured_ms: 16,
                    coarse_base_opp,
                    ac_power: false,
                    recently_heavy: true,
                    ..IdleHoldPolicy::default()
                }}),
                if coarse_base_opp {{ FIRMWARE_IDLE_OFF_MS }} else {{ 16 }},
            );
            assert_eq!(
                effective_idle_hold_ms(IdleHoldPolicy {{
                    configured_ms: 16,
                    coarse_base_opp,
                    ac_power: true,
                    low_power: true,
                    bound: true,
                    recently_heavy: true,
                    ..IdleHoldPolicy::default()
                }}),
                16,
            );
            assert_eq!(
                effective_idle_hold_ms(IdleHoldPolicy {{
                    configured_ms: 500,
                    user_overridden: true,
                    coarse_base_opp,
                    ac_power: true,
                    sleeping: true,
                    bound: true,
                    ..IdleHoldPolicy::default()
                }}),
                FIRMWARE_IDLE_OFF_MS,
            );
        }}
        assert_eq!(hold.step(116 * NS_MS, false, eff.submissions(), AC_BUSY_HOLD_MS), HoldAction::Recheck(84 * NS_MS));

        // Frame N+1 arrives after a 35 ms CPU gap: warm_boost immediately lifts to FULL_EFFORT
        // on both T6040 and coarse-base-OPP T6041, unless DT opted out or sysfs overrode.
        eff.submit();
        assert!(!ac_policy_enabled(FIRMWARE_IDLE_OFF_MS, false));
        assert!(!ac_policy_enabled(16, true));
        assert!(ac_policy_enabled(16, false));
        assert!(!eff.note_warm_boost(ac_policy_enabled(FIRMWARE_IDLE_OFF_MS, false) && eff.recently_heavy(135 * NS_MS)));
        assert!(!eff.warm_boost());
        assert!(!eff.note_warm_boost(ac_policy_enabled(16, true) && eff.recently_heavy(135 * NS_MS)));
        assert!(!eff.warm_boost());
        assert!(eff.note_warm_boost(ac_policy_enabled(16, false) && eff.recently_heavy(135 * NS_MS)));
        assert_eq!(g17p.submission_effort(FULL_EFFORT, false, eff.bound() || eff.warm_boost(), false), FULL_EFFORT);
        assert_eq!(large_gap.submission_effort(FULL_EFFORT, false, eff.bound() || eff.warm_boost(), false), FULL_EFFORT);

        // Expires cleanly after AC_BUSY_HOLD_NS even under a continuous light compositor.
        assert!(!eff.recently_heavy(100 * NS_MS + AC_BUSY_HOLD_NS));
        assert!(eff.note_warm_boost(false));
        assert_eq!(large_gap.submission_effort(FULL_EFFORT, false, eff.bound() || eff.warm_boost(), false), 0);

        // BusyShare >= AC_BUSY_PERMILLE refreshes heavy without BusyRuns::bound.
        eff.note_heavy(300 * NS_MS, 250 >= AC_BUSY_PERMILLE);
        assert!(eff.recently_heavy(340 * NS_MS));
        eff.clear_heavy();
        assert!(!eff.recently_heavy(340 * NS_MS));
    }}

    println!("PASS g17-m5-effort-tests");
}}
'''


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mutation', choices=['m5-ignores-bound', 'idle-counts-submitted'])
    args = parser.parse_args()
    src = build_harness(args.mutation)
    rustc = os.environ.get('HOSTRUSTC', 'rustc')
    with tempfile.TemporaryDirectory(prefix='g17-m5-eff-') as td:
        rs = Path(td) / 'test.rs'
        exe = Path(td) / 'test'
        rs.write_text(src)
        subprocess.run([rustc, '-O', '-o', str(exe), str(rs)], check=True)
        res = subprocess.run([str(exe)])
        sys.exit(res.returncode)


if __name__ == '__main__':
    main()
