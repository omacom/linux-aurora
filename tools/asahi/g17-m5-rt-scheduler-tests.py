#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Host tests for M5 RtScheduler watchdog slot reservation and rt_events in_task guard."""

import argparse
import pathlib
import subprocess
import sys
import tempfile

ROOT = pathlib.Path(__file__).resolve().parents[2]
G17 = ROOT / "drivers/gpu/drm/asahi/g17"


def item(source: str, anchor: str) -> str:
    start = source.index(anchor)
    brace = source.index("{", start)
    depth = 0
    end = brace
    while end < len(source):
        ch = source[end]
        if ch == "{":
            depth += 1
        elif ch == "}":
            depth -= 1
            if depth == 0:
                return source[start : end + 1]
        end += 1
    raise AssertionError(f"unterminated block for {anchor}")


def build_harness(mutation=None):
    job_src = (G17 / "job.rs").read_text()
    rt_c = (G17 / "rt_events.c").read_text()

    # Verify structural pieces in rt_events.c.
    cb_fn = item(rt_c, "static void asahi_g17_rt_sub_fence_cb(")
    if mutation == "drop-in-task-guard":
        assert "in_task() &&" in cb_fn
        cb_fn = cb_fn.replace("in_task() &&", "", 1)
    has_in_task = "in_task() &&" in cb_fn
    has_depth_int = "static int rt_inline_depth;" in rt_c
    has_dfl_wq = "queue_delayed_work(system_dfl_wq," in rt_c
    has_shared_wq = (
        'alloc_workqueue("aurora_g17_sub",' in rt_c
        and "WQ_UNBOUND | WQ_HIGHPRI | WQ_MEM_RECLAIM, 0" in rt_c
        and "asahi_max_capacity_cpus(max_cpus)" in rt_c
        and "asahi_g17_wq_restrict(rt_sub_wq, max_cpus);" in rt_c
    )

    # Extract reap_completed() and the watchdog head-take / put-back logic from job.rs.
    reap_fn = item(job_src, "fn reap_completed(&mut self,")
    wdog_fn = item(job_src, "fn watchdog(&self)")

    assert "self.wdog_slot != Some(self.active_head)" in reap_fn
    assert "self.wdog_slot.is_none()" in reap_fn
    assert "q.wdog_slot = Some(idx);" in wdog_fn
    assert "let slot_idx = q.wdog_slot.take().unwrap_or(slot_idx);" in wdog_fn
    assert "q.active_head = q.active_head.min(slot_idx);" in wdog_fn

    if mutation == "drop-wdog-slot-guard":
        reap_fn = reap_fn.replace("&& self.wdog_slot != Some(self.active_head)", "", 1)
        wdog_fn = wdog_fn.replace("q.active_head = q.active_head.min(slot_idx);", "", 1)
    elif mutation == "drop-deadline-check":
        assert "if now < job.deadline_ns {" in wdog_fn
        wdog_fn = wdog_fn.replace("if now < job.deadline_ns {", "if false {", 1)

    # Adapt kernel types to std Rust while executing the real reap_completed body verbatim.
    reap_adapted = (
        reap_fn.replace("ReapedJobs<B>", "Vec<ActiveJob>")
        .replace("super::now_ns()", "now_ns()")
    )

    wdog_respects_deadline = "if now < job.deadline_ns {" in wdog_fn
    wdog_putback_clamps_head = "q.active_head = q.active_head.min(slot_idx);" in wdog_fn

    return f"""
use std::cell::Cell;

const TIMEOUT_MS: u32 = 2000;
const GFP_NOWAIT: u32 = 0;

trait PushOrReturn<T> {{
    fn push_or_return(&mut self, value: T, _flags: u32) -> Result<(), T>;
}}

impl<T> PushOrReturn<T> for Vec<T> {{
    fn push_or_return(&mut self, value: T, _flags: u32) -> Result<(), T> {{
        self.push(value);
        Ok(())
    }}
}}

thread_local! {{
    static CLOCK_NS: Cell<u64> = const {{ Cell::new(10_000_000_000) }};
}}

fn now_ns() -> u64 {{
    CLOCK_NS.with(|c| c.get())
}}

fn set_now_ns(v: u64) {{
    CLOCK_NS.with(|c| c.set(v));
}}

#[derive(Clone)]
struct Fence {{
    signaled: std::rc::Rc<Cell<bool>>,
}}

impl Fence {{
    fn new(signaled: bool) -> Self {{
        Self {{ signaled: std::rc::Rc::new(Cell::new(signaled)) }}
    }}
    fn signal(&self) {{
        self.signaled.set(true);
    }}
}}

fn completion_fence_status(f: &Fence) -> i32 {{
    if f.signaled.get() {{ 1 }} else {{ 0 }}
}}

struct ActiveJob {{
    id: u32,
    fence: Fence,
    deadline_ns: u64,
}}

struct RtQueue {{
    active: Vec<Option<ActiveJob>>,
    active_head: usize,
    active_live: usize,
    wdog_slot: Option<usize>,
    wdog_fence: Option<Fence>,
}}

impl RtQueue {{
    fn new() -> Self {{
        Self {{
            active: Vec::new(),
            active_head: 0,
            active_live: 0,
            wdog_slot: None,
            wdog_fence: None,
        }}
    }}

    fn push_active(&mut self, id: u32, fence: Fence) {{
        let was_empty = self.active_live == 0;
        let deadline_ns = if was_empty {{
            now_ns().saturating_add(u64::from(TIMEOUT_MS) * 1_000_000)
        }} else {{
            0
        }};
        self.active.push(Some(ActiveJob {{ id, fence, deadline_ns }}));
        self.active_live += 1;
    }}

    {reap_adapted}

    fn watchdog_take_head(&mut self) -> Result<(usize, ActiveJob), Option<u32>> {{
        let mut reaped = Vec::new();
        self.reap_completed(&mut reaped);
        if self.wdog_slot.is_some() {{
            return Err(None);
        }}
        let now = now_ns();
        let timeout_ns = u64::from(TIMEOUT_MS) * 1_000_000;
        let active_head = self.active_head;
        for (idx, slot) in self.active.iter_mut().enumerate().skip(active_head) {{
            if let Some(job) = slot.as_mut() {{
                if job.deadline_ns == 0 {{
                    job.deadline_ns = now.saturating_add(timeout_ns);
                }}
                if {str(wdog_respects_deadline).lower()} && now < job.deadline_ns {{
                    let rem = ((job.deadline_ns - now) / 1_000_000)
                        .max(1)
                        .min(u64::from(TIMEOUT_MS)) as u32;
                    return Err(Some(rem));
                }}
                let job = self.active[idx].take().unwrap();
                self.wdog_slot = Some(idx);
                self.wdog_fence = Some(job.fence.clone());
                return Ok((idx, job));
            }}
        }}
        Err(None)
    }}

    fn watchdog_put_back(&mut self, slot_idx: usize, mut head: ActiveJob, done_now: bool) {{
        let timeout_ns = u64::from(TIMEOUT_MS) * 1_000_000;
        let slot_idx = self.wdog_slot.take().unwrap_or(slot_idx);
        self.wdog_fence = None;
        let now_after = now_ns();
        if done_now {{
            self.active_live = self.active_live.saturating_sub(1);
            while self.active_head < self.active.len() && self.active[self.active_head].is_none() {{
                self.active_head += 1;
            }}
            if self.active_head >= self.active.len() {{
                self.active.clear();
                self.active_head = 0;
            }}
        }} else {{
            head.deadline_ns = now_after.saturating_add(timeout_ns);
            self.active[slot_idx] = Some(head);
            if {str(wdog_putback_clamps_head).lower()} {{
                self.active_head = self.active_head.min(slot_idx);
            }}
        }}
    }}
}}

fn main() {{
    assert!({str(has_in_task).lower()}, "rt_events.c: missing in_task() guard in asahi_g17_rt_sub_fence_cb");
    assert!({str(has_depth_int).lower()}, "rt_events.c: missing int rt_inline_depth");
    assert!({str(has_dfl_wq).lower()}, "rt_events.c: missing system_dfl_wq");
    assert!({str(has_shared_wq).lower()}, "rt_events.c: rt_sub must share a bounded P-core highpri workqueue");

    // Case 1: Take head -> concurrent reap_completed() (sole active job) -> put back -> next watchdog sees it.
    {{
        set_now_ns(10_000_000_000);
        let mut q = RtQueue::new();
        let f0 = Fence::new(false);
        q.push_active(10, f0.clone());

        // Advance past deadline so watchdog takes head slot 0.
        set_now_ns(12_500_000_000);
        let (slot_idx, head) = q.watchdog_take_head().expect("should take expired head");
        assert_eq!(slot_idx, 0);
        assert_eq!(head.id, 10);

        // Concurrent drain() calls reap_completed() while head is taken out.
        let mut reaped = Vec::new();
        q.reap_completed(&mut reaped);
        assert!(reaped.is_empty());
        assert_eq!(q.active_head, 0, "reap_completed advanced active_head past wdog_slot!");
        assert_eq!(q.active.len(), 1, "reap_completed cleared active while wdog_slot held!");

        // Watchdog excuses head and puts it back.
        q.watchdog_put_back(slot_idx, head, false);
        assert_eq!(q.active_head, 0);
        assert_eq!(q.active_live, 1);

        // Next watchdog scan before renewed deadline must see job 10 and re-arm, not lose it.
        set_now_ns(13_000_000_000);
        match q.watchdog_take_head() {{
            Err(Some(rem)) => assert!(rem >= 1400 && rem <= 1600, "unexpected rem={{}}", rem),
            other => panic!("expected early re-arm for excused head, got {{:?}}", other.is_ok()),
        }}

        // Once renewed deadline passes, watchdog must take job 10 again.
        set_now_ns(15_000_000_000);
        let (slot2, head2) = q.watchdog_take_head().expect("excused job disappeared from watchdog scan!");
        assert_eq!(slot2, 0);
        assert_eq!(head2.id, 10);

        // Mark finished and retire.
        f0.signal();
        q.watchdog_put_back(slot2, head2, true);
        assert_eq!(q.active_live, 0);
        assert!(q.active.is_empty());
        assert_eq!(q.active_head, 0);
    }}

    // Case 2: Take head (slot 0) with a second job (slot 1) that completes concurrently.
    {{
        set_now_ns(20_000_000_000);
        let mut q = RtQueue::new();
        let f0 = Fence::new(false);
        let f1 = Fence::new(false);
        q.push_active(1, f0.clone());
        q.push_active(2, f1.clone());

        set_now_ns(22_500_000_000);
        let (slot_idx, head) = q.watchdog_take_head().expect("should take head 1");
        assert_eq!(slot_idx, 0);

        // Job 2 finishes while job 1 is being inspected by watchdog.
        f1.signal();
        let mut reaped = Vec::new();
        q.reap_completed(&mut reaped);
        assert_eq!(reaped.len(), 1);
        assert_eq!(reaped[0].id, 2);
        assert_eq!(q.active_live, 1);
        assert_eq!(q.active_head, 0, "active_head must stay pinned at wdog_slot 0");

        // Excuse job 1 and put back -> must still be visible and reclaimable.
        q.watchdog_put_back(slot_idx, head, false);
        assert_eq!(q.active_head, 0);
        f0.signal();
        let mut reaped2 = Vec::new();
        q.reap_completed(&mut reaped2);
        assert_eq!(reaped2.len(), 1);
        assert_eq!(reaped2[0].id, 1);
        assert_eq!(q.active_live, 0);
        assert!(q.active.is_empty());
    }}

    // Case 3: Newly promoted head job gets a fresh deadline and is NOT prematurely timed out.
    {{
        set_now_ns(30_000_000_000);
        let mut q = RtQueue::new();
        let f0 = Fence::new(false);
        let f1 = Fence::new(false);
        q.push_active(100, f0.clone());
        q.push_active(101, f1.clone());

        // Old timer fires at +2.0s, right after job 100 completed.
        set_now_ns(32_000_000_000);
        f0.signal();
        match q.watchdog_take_head() {{
            Err(Some(rem)) => assert_eq!(rem, TIMEOUT_MS, "promoted head must get full TIMEOUT_MS"),
            other => panic!("promoted head was prematurely timed out! ok={{}}", other.is_ok()),
        }}
    }}

    // Case 4: Continuous overlapping in-flight jobs (5,000 jobs, never empty) must compact active.
    {{
        set_now_ns(40_000_000_000);
        let mut q = RtQueue::new();
        let mut fences = std::collections::VecDeque::new();
        // Prime 3 overlapping in-flight jobs so active never drains to empty.
        for i in 0..3u32 {{
            let f = Fence::new(false);
            q.push_active(i, f.clone());
            fences.push_back(f);
        }}
        let mut max_len = q.active.len();
        for i in 3..5000u32 {{
            let oldest = fences.pop_front().unwrap();
            oldest.signal();
            let f = Fence::new(false);
            q.push_active(i, f.clone());
            fences.push_back(f);
            let mut reaped = Vec::new();
            q.reap_completed(&mut reaped);
            assert_eq!(reaped.len(), 1);
            assert_eq!(q.active_live, 3);
            max_len = max_len.max(q.active.len());
            assert!(
                q.active.len() <= 132,
                "RtQueue.active grew unbounded: len={{}} at job {{}}",
                q.active.len(),
                i
            );
        }}
        assert!(max_len <= 132, "unexpected max_len={{}}", max_len);
    }}

    // Case 5: Compaction while wdog_slot is held must shift wdog_slot and preserve put-back.
    {{
        set_now_ns(50_000_000_000);
        let mut q = RtQueue::new();
        let mut prefix_fences = Vec::new();
        for i in 0..64u32 {{
            let f = Fence::new(false);
            q.push_active(i, f.clone());
            prefix_fences.push(f);
        }}
        let f_wdog = Fence::new(false);
        let f_tail = Fence::new(false);
        q.push_active(1000, f_wdog.clone());
        q.push_active(1001, f_tail.clone());

        // Complete first 63 jobs (active_head=63, below 64 so no compaction yet).
        for f in &prefix_fences[..63] {{
            f.signal();
        }}
        let mut reaped = Vec::new();
        q.reap_completed(&mut reaped);
        assert_eq!(reaped.len(), 63);
        assert_eq!(q.active_head, 63);

        // Complete job 63 so watchdog_take_head() reaps and compacts 0..64, promoting job 1000
        // to slot 0 with a fresh TIMEOUT_MS deadline.
        prefix_fences[63].signal();
        set_now_ns(55_000_000_000);
        match q.watchdog_take_head() {{
            Err(Some(rem)) => assert_eq!(rem, TIMEOUT_MS, "compacted promoted head must get fresh TIMEOUT_MS"),
            other => panic!("expected fresh deadline after compaction, got ok={{}}", other.is_ok()),
        }}
        assert_eq!(q.active_head, 0);
        assert_eq!(q.active.len(), 2);
        // Advance past job 1000's fresh deadline; watchdog must take job 1000 from compacted slot 0.
        set_now_ns(57_500_000_000);
        let (slot_idx, head) = q.watchdog_take_head().expect("should take job 1000 after deadline");
        assert_eq!(slot_idx, 0);
        assert_eq!(head.id, 1000);
        assert_eq!(q.wdog_slot, Some(0));
        q.watchdog_put_back(slot_idx, head, false);
        assert_eq!(q.active[0].as_ref().unwrap().id, 1000);
        assert_eq!(q.active[1].as_ref().unwrap().id, 1001);
    }}

    // Case 6: Direct wdog_slot shift during compaction (active_head=64, wdog_slot=Some(64), len=128).
    {{
        set_now_ns(60_000_000_000);
        let mut q = RtQueue::new();
        for i in 0..128u32 {{
            q.push_active(i, Fence::new(i < 64));
        }}
        // Simulate watchdog having taken slot 64 before active_head caught up.
        let head = q.active[64].take().unwrap();
        q.wdog_slot = Some(64);
        q.wdog_fence = Some(head.fence.clone());
        let mut reaped = Vec::new();
        q.reap_completed(&mut reaped);
        assert_eq!(reaped.len(), 64);
        assert_eq!(q.active_head, 0);
        assert_eq!(q.active.len(), 64);
        assert_eq!(q.wdog_slot, Some(0), "wdog_slot must shift by -active_head on compaction");
        // Put back with stale pre-compaction slot_idx=64; watchdog_put_back must use shifted slot 0.
        q.watchdog_put_back(64, head, false);
        assert_eq!(q.active_head, 0);
        assert_eq!(q.active[0].as_ref().unwrap().id, 64);
        assert_eq!(q.active_live, 64);
    }}

    println!("PASS g17 M5 RtScheduler watchdog slot & in_task tests");
}}
"""


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "--mutation",
        choices=[
            "drop-wdog-slot-guard",
            "drop-deadline-check",
            "drop-in-task-guard",
        ],
    )
    args = ap.parse_args()
    src = build_harness(args.mutation)
    with tempfile.TemporaryDirectory() as td:
        rs = pathlib.Path(td) / "test.rs"
        binp = pathlib.Path(td) / "test"
        rs.write_text(src)
        subprocess.run(["rustc", "-O", str(rs), "-o", str(binp)], check=True)
        res = subprocess.run([str(binp)], check=False)
        return res.returncode


if __name__ == "__main__":
    sys.exit(main())
