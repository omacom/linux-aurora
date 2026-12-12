#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""G17 queue-creation identity wakeups and rollback without self-wake.

Verifies two properties of G17 logical-queue creation (`Gpu::new_queue` /
`Backend::new`):

1. `QosIds` and fixed `RenderIds` wake `shared.queues` waiters when a live
   `QosLease` or fixed `RenderId` is dropped, without advancing waiters on an
   exhausted refusal.
2. `Backend::new` checks `qos_ids.has_room()` and `render_ids.has_room()`
   before reserving a `QueueSlot`, acquires `QosLease` under `shared.state`
   (before calling `Context::new`), and rolls back any claimed `QueueSlot`,
   `QosLease`, or fixed `RenderId` via `cancel(*observed)` (`notify_own`) so a
   refused creator never self-wakes `Gpu::new_queue`'s wait loop.

Supports `--ref <git-rev>` for negative-control testing against unfixed commits
and `--mutation <name>` to verify each invariant fails when weakened.
"""
import argparse
from pathlib import Path
import re
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
G17 = "drivers/gpu/drm/asahi/g17"

MUTATIONS = (
    "no-qos-wake",
    "no-render-id-wake",
    "no-qos-cancel",
    "no-render-id-cancel",
    "no-qos-precheck",
    "no-render-id-precheck",
    "qos-after-slot",
    "no-qos-wire",
    "no-render-id-wire",
)


def read_source(relpath, ref):
    if ref is None:
        return (ROOT / relpath).read_text()
    return subprocess.check_output(
        ["git", "-C", str(ROOT), "show", f"{ref}:{relpath}"],
        text=True,
    )


def extract_block(source, marker):
    start = source.index(marker)
    begin = source.index("{", start)
    depth = 1
    end = begin + 1
    while depth:
        ch = source[end]
        if ch == "{":
            depth += 1
        elif ch == "}":
            depth -= 1
        end += 1
    return source[start:end]


def extract_fn(source, signature):
    return extract_block(source, signature)


def replace_once(text, old, new, label):
    if text.count(old) != 1:
        raise AssertionError(f"mutation {label}: expected 1 match for {old!r}, got {text.count(old)}")
    return text.replace(old, new, 1)


def apply_mutation(sources, mutation):
    if mutation is None:
        return sources
    out = dict(sources)
    if mutation == "no-qos-wake":
        out["context.rs"] = replace_once(
            out["context.rs"],
            "        if !self.suppress_notify.load(Ordering::Acquire) {\n"
            "            if let Some(waiters) = &self.ids.waiters {\n"
            "                waiters.notify();\n"
            "            }\n"
            "        }",
            "        let _ = &self.ids.waiters;",
            mutation,
        )
    elif mutation == "no-render-id-wake":
        out["freelist.rs"] = replace_once(
            out["freelist.rs"],
            "                if let Some(waiters) = &self.allocator.waiters {\n"
            "                    waiters.notify();\n"
            "                }",
            "                let _ = &self.allocator.waiters;",
            mutation,
        )
    elif mutation == "no-qos-cancel":
        out["context.rs"] = replace_once(
            out["context.rs"],
            "        this.suppress_notify.store(true, Ordering::Release);\n"
            "        drop(this);\n"
            "        ids.waiters\n"
            "            .as_ref()\n"
            "            .map_or(observed, |waiters| waiters.notify_own(observed))",
            "        drop(this);\n        let _ = ids;\n        observed",
            mutation,
        )
    elif mutation == "no-render-id-cancel":
        out["freelist.rs"] = replace_once(
            out["freelist.rs"],
            "                allocator\n"
            "                    .waiters\n"
            "                    .as_ref()\n"
            "                    .map_or(observed, |waiters| waiters.notify_own(observed))",
            "                if let Some(waiters) = &allocator.waiters {\n"
            "                    waiters.notify();\n"
            "                }\n"
            "                observed",
            mutation,
        )
    elif mutation == "no-qos-precheck":
        out["runtime.rs"] = replace_once(
            out["runtime.rs"],
            "            if !firmware.queues.qos_ids.has_room() {\n"
            "                return Err(super::capacity::refused(super::capacity::Site::QosIds));\n"
            "            }\n",
            "",
            mutation,
        )
    elif mutation == "no-render-id-precheck":
        out["runtime.rs"] = replace_once(
            out["runtime.rs"],
            "            if shared.variant.render_id_at_create && !firmware.render_ids.has_room() {\n"
            "                return Err(super::capacity::refused(super::capacity::Site::RenderPoolIds));\n"
            "            }\n",
            "",
            mutation,
        )
    elif mutation == "qos-after-slot":
        out["context.rs"] = replace_once(
            out["context.rs"],
            "        qos: Arc<QosLease>,",
            "        qos: &Arc<QosIds>,",
            mutation,
        )
        out["context.rs"] = replace_once(
            out["context.rs"],
            "        let hold = execution.hold(super::channel::control_fence)?;",
            "        let hold = execution.hold(super::channel::control_fence)?;\n"
            "        let qos = qos.acquire()?;",
            mutation,
        )
    elif mutation == "no-qos-wire":
        out["runtime.rs"] = replace_once(
            out["runtime.rs"],
            "qos_ids: QosIds::with_waiters(queues.clone())?,",
            "qos_ids: QosIds::new()?,",
            mutation,
        )
    elif mutation == "no-render-id-wire":
        out["mod.rs"] = out["mod.rs"].replace(
            "render_ids: freelist::RenderIds::with_waiters(Some(shared.queues.clone()))?,",
            "render_ids: freelist::RenderIds::new()?,",
            1,
        )
    else:
        raise ValueError(f"unknown mutation {mutation}")
    return out


def check_wiring_and_order(sources):
    context_src = sources["context.rs"]
    runtime_src = sources["runtime.rs"]
    mod_src = sources["mod.rs"]

    # 1. Registry::with_waiters wires shared.queues into QosIds.
    reg_fn = extract_fn(runtime_src, "pub(super) fn with_waiters(")
    if "QosIds::with_waiters(queues.clone())" not in reg_fn:
        raise AssertionError("Registry::with_waiters must pass queues into QosIds::with_waiters")

    # 2. Both Firmware initializers in mod.rs wire shared.queues into RenderIds.
    expected_wire = "render_ids: freelist::RenderIds::with_waiters(Some(shared.queues.clone()))?"
    if mod_src.count(expected_wire) != 2:
        raise AssertionError(
            f"mod.rs must wire shared.queues into both RenderIds initializers (found {mod_src.count(expected_wire)})"
        )

    # 3. Gpu::new_queue passes &mut observed into Backend::new.
    new_queue_fn = extract_fn(mod_src, "fn new_queue(")
    if "Backend::new(&self.shared, &vm, owner, policy, &mut observed)" not in new_queue_fn:
        raise AssertionError("Gpu::new_queue must pass &mut observed into Backend::new")

    # 4. Context::new accepts an already-acquired Arc<QosLease> and never calls qos.acquire().
    ctx_impl = extract_block(context_src, "impl Context {")
    ctx_new = extract_fn(ctx_impl, "pub(super) fn new(")
    if "qos: Arc<QosLease>" not in ctx_new or "qos.acquire()" in ctx_new:
        raise AssertionError("Context::new must take pre-acquired Arc<QosLease>, not call qos.acquire()")

    # 5. Backend::new pre-checks QosIds and RenderPoolIds before sibling reclaim / QueueSlot reservation,
    #    and cancels temporary leases against *observed on rollback.
    backend_impl = extract_block(runtime_src, "impl Backend {")
    backend_new = extract_fn(backend_impl, "pub(super) fn new(")
    idx_qos_pre = backend_new.find("firmware.queues.qos_ids.has_room()")
    idx_rid_pre = backend_new.find("firmware.render_ids.has_room()")
    idx_reclaim = backend_new.find("needs_warmed_sibling_reclaim")
    idx_slot = backend_new.find("try_reserve_queue_reclaiming")
    idx_qos_acq = backend_new.find("firmware.queues.qos_ids.acquire()")
    idx_ctx_new = backend_new.find("Context::new(")

    if idx_qos_pre < 0:
        raise AssertionError("Backend::new must pre-check qos_ids.has_room()")
    if idx_rid_pre < 0:
        raise AssertionError("Backend::new must pre-check render_ids.has_room()")
    if not (idx_qos_pre < idx_reclaim and idx_rid_pre < idx_reclaim):
        raise AssertionError("Backend::new must pre-check QoS and render-pool IDs before reclaiming siblings")
    if not (idx_qos_acq >= 0 and idx_qos_acq < idx_slot < idx_ctx_new):
        raise AssertionError("Backend::new must acquire QosLease before reserving QueueSlot and calling Context::new")
    if "*observed = QosLease::cancel(qos_lease, *observed);" not in backend_new:
        raise AssertionError("Backend::new must cancel qos_lease against *observed on rollback")
    if "*observed = id.cancel(*observed);" not in backend_new:
        raise AssertionError("Backend::new must cancel render_id against *observed on rollback")
    if "*observed = slot.cancel(*observed);" not in backend_new:
        raise AssertionError("Backend::new must cancel QueueSlot against *observed on rollback")


def build_and_run_rust_tests(sources):
    ctx_src = sources["context.rs"]
    fl_src = sources["freelist.rs"]

    # Extract real production structs & impls from context.rs and freelist.rs.
    qos_state = extract_block(ctx_src, "struct QosState")
    qos_ids_struct = extract_block(ctx_src, "pub(crate) struct QosIds")
    qos_ids_impl = extract_block(ctx_src, "impl QosIds")
    qos_lease_struct = extract_block(ctx_src, "pub(super) struct QosLease")
    qos_lease_impl = extract_block(ctx_src, "impl QosLease")
    qos_lease_drop = extract_block(ctx_src, "impl Drop for QosLease")

    rid_new = extract_fn(fl_src, "pub(super) fn new(allocator: &Arc<RenderIds>)")
    rid_cancel = extract_fn(fl_src, "pub(super) fn cancel(self, observed: u64)")
    rid_drop = extract_block(fl_src, "impl Drop for RenderId {")
    rids_has_room = extract_fn(fl_src, "pub(crate) fn has_room(&self)")

    # Strip kernel pin_init / cfg attributes so the real logic compiles under host rustc.
    def strip_kernel_attrs(code):
        code = code.replace("#[pin_data]\n", "")
        code = code.replace("#[pin]\n", "")
        code = code.replace("#[cfg(CONFIG_KUNIT = \"y\")]\n", "")
        code = re.sub(
            r"Arc::pin_init\(\s*pin_init!\((Self\s*\{.*?\})\s*\),\s*GFP_KERNEL,\s*\)",
            lambda m: (
                "Ok(Arc::new("
                + m.group(1).replace("<- new_mutex!(", ": Mutex::new(")
                + "))"
            ),
            code,
            flags=re.S,
        )
        code = re.sub(
            r"Arc::new\(\s*(QosLease\s*\{.*?\}),\s*GFP_KERNEL,\s*\)\?",
            r"Arc::new(\1)",
            code,
            flags=re.S,
        )
        code = code.replace("super::availability::Availability", "crate::availability::Availability")
        code = code.replace("super::channel::", "crate::channel::")
        code = code.replace("super::capacity::", "crate::capacity::")
        code = code.replace("mmu::", "crate::mmu::")
        return code

    qos_code = strip_kernel_attrs(
        "\n".join([qos_state, qos_ids_struct, qos_ids_impl, qos_lease_struct, qos_lease_impl, qos_lease_drop])
    )
    # Remove the second label argument passed to Mutex::new(..., "G17 QoS IDs")
    qos_code = re.sub(r',\s*"G17 QoS IDs"\s*\)', ")", qos_code)

    rid_code = strip_kernel_attrs("\n".join([rid_new, rid_cancel]))
    rid_drop_code = strip_kernel_attrs(rid_drop)
    rids_has_room_code = strip_kernel_attrs(rids_has_room)

    harness = f"""
#![allow(dead_code, unused_imports, unused_variables)]
use std::sync::{{Arc, Mutex}};
use std::sync::atomic::{{AtomicBool, AtomicU64, Ordering}};

type Error = i32;
type Result<T = ()> = std::result::Result<T, Error>;
const ENOSPC: i32 = -28;

mod availability {{
    use std::sync::Arc;
    use std::sync::atomic::{{AtomicU64, Ordering}};

    pub(crate) struct Availability {{
        generation: AtomicU64,
    }}
    impl Availability {{
        pub(crate) fn new() -> Arc<Self> {{
            Arc::new(Self {{ generation: AtomicU64::new(0) }})
        }}
        pub(crate) fn observe(&self) -> u64 {{
            self.generation.load(Ordering::Acquire)
        }}
        pub(crate) fn notify(&self) {{
            self.advance();
        }}
        pub(crate) fn notify_own(&self, observed: u64) -> u64 {{
            if self.advance() == observed {{
                observed.wrapping_add(1)
            }} else {{
                observed
            }}
        }}
        fn advance(&self) -> u64 {{
            self.generation.fetch_add(1, Ordering::SeqCst)
        }}
    }}
}}

mod channel {{
    pub(crate) fn control_witnessed() -> u64 {{ 1 }}
    pub(crate) fn control_fence() -> u64 {{ 2 }}
}}

mod capacity {{
    #[derive(Clone, Copy, Debug)]
    pub(crate) enum Site {{ QosIds, RenderPoolIds }}
    pub(crate) fn refused(_site: Site) -> i32 {{ crate::ENOSPC }}
}}

mod mmu {{
    pub(crate) fn pick_returned(
        mut free: impl Iterator<Item = usize>,
        _returns: &[u64],
        _fences: &[u64],
        _witnessed: u64,
    ) -> Option<(usize, bool)> {{
        free.next().map(|id| (id, true))
    }}
}}

mod context_mod {{
    use std::sync::{{Arc, Mutex}};
    use std::sync::atomic::{{AtomicBool, Ordering}};
    use crate::{{Result, ENOSPC}};

    struct MutexWrap<T>(Mutex<T>);
    impl<T> MutexWrap<T> {{
        fn new(v: T) -> Self {{ Self(Mutex::new(v)) }}
        fn lock(&self) -> std::sync::MutexGuard<'_, T> {{ self.0.lock().unwrap() }}
    }}
    use MutexWrap as MutexAlias;

    const QOS_IDS: usize = 128;

    {qos_code.replace("Mutex<QosState>", "MutexAlias<QosState>").replace("Mutex::new(", "MutexAlias::new(")}
}}

mod freelist_mod {{
    use std::sync::Arc;
    use std::sync::atomic::{{AtomicU64, Ordering}};
    use crate::{{Result, ENOSPC}};

    pub(crate) struct RenderIdCell;
    pub(crate) struct RenderIds {{
        used: [AtomicU64; 2],
        waiters: Option<Arc<crate::availability::Availability>>,
    }}
    impl RenderIds {{
        pub(crate) fn with_waiters(waiters: Option<Arc<crate::availability::Availability>>) -> Arc<Self> {{
            Arc::new(Self {{
                used: [AtomicU64::new(0), AtomicU64::new(1 << 63)],
                waiters,
            }})
        }}
        fn close(&self, _cell: &Arc<RenderIdCell>) {{}}
        {rids_has_room_code}
    }}
    enum RenderIdKind {{
        Fixed(u16),
        Rebindable(Arc<RenderIdCell>),
    }}
    pub(super) struct RenderId {{
        kind: RenderIdKind,
        allocator: Arc<RenderIds>,
    }}
    impl RenderId {{
        {rid_code}
    }}
    {rid_drop_code}
}}

fn main() {{
    // 1. QosIds: exhaustion does not advance waiters; Drop wakes waiters;
    //    cancel avoids self-wake while waking a peer observer.
    {{
        let waiters = availability::Availability::new();
        let ids = context_mod::QosIds::with_waiters(Some(waiters.clone())).unwrap();
        let mut leases = Vec::new();
        for _ in 0..126 {{
            assert!(ids.has_room());
            leases.push(ids.acquire().unwrap());
        }}
        assert!(!ids.has_room());
        let observed = waiters.observe();
        assert_eq!(ids.acquire().err(), Some(ENOSPC));
        assert_eq!(waiters.observe(), observed, "QosIds refusal must not self-wake");

        drop(leases.pop());
        assert!(ids.has_room());
        let after_drop = waiters.observe();
        assert_ne!(after_drop, observed, "dropping a live QosLease must wake queue waiters");

        let peer = waiters.observe();
        let lease = ids.acquire().unwrap();
        let next = context_mod::QosLease::cancel(lease, after_drop);
        assert_eq!(next, waiters.observe(), "QosLease::cancel must not self-wake");
        assert_ne!(waiters.observe(), peer, "QosLease::cancel must still wake peers");

        // Concurrent release before cancel must be preserved (return old observed).
        let base = waiters.observe();
        let lease2 = ids.acquire().unwrap();
        drop(leases.pop()); // concurrent release advances waiters
        let next2 = context_mod::QosLease::cancel(lease2, base);
        assert_eq!(next2, base, "QosLease::cancel must not swallow concurrent release");
        assert_ne!(waiters.observe(), next2);
    }}

    // 2. RenderIds (Fixed): exhaustion does not advance waiters; Drop wakes waiters;
    //    cancel avoids self-wake while waking a peer observer.
    {{
        let waiters = availability::Availability::new();
        let ids = freelist_mod::RenderIds::with_waiters(Some(waiters.clone()));
        let mut pools = Vec::new();
        for _ in 0..127 {{
            assert!(ids.has_room());
            pools.push(freelist_mod::RenderId::new(&ids).unwrap());
        }}
        assert!(!ids.has_room());
        let observed = waiters.observe();
        assert_eq!(freelist_mod::RenderId::new(&ids).err(), Some(ENOSPC));
        assert_eq!(waiters.observe(), observed, "RenderIds refusal must not self-wake");

        drop(pools.pop());
        assert!(ids.has_room());
        let after_drop = waiters.observe();
        assert_ne!(after_drop, observed, "dropping a fixed RenderId must wake queue waiters");

        let peer = waiters.observe();
        let id = freelist_mod::RenderId::new(&ids).unwrap();
        let next = id.cancel(after_drop);
        assert_eq!(next, waiters.observe(), "RenderId::cancel must not self-wake");
        assert_ne!(waiters.observe(), peer, "RenderId::cancel must still wake peers");

        // Concurrent release before cancel must be preserved.
        let base = waiters.observe();
        let id2 = freelist_mod::RenderId::new(&ids).unwrap();
        drop(pools.pop());
        let next2 = id2.cancel(base);
        assert_eq!(next2, base, "RenderId::cancel must not swallow concurrent release");
        assert_ne!(waiters.observe(), next2);
    }}

    println!("ok: g17 queue-id wakeup and cancel-without-self-wake tests passed");
}}
"""
    with tempfile.TemporaryDirectory(prefix="g17-queue-id-wakeup-") as tmp:
        src = Path(tmp) / "test.rs"
        exe = Path(tmp) / "test"
        src.write_text(harness)
        comp = subprocess.run(
            ["rustc", "--edition=2021", str(src), "-o", str(exe)],
            capture_output=True,
            text=True,
        )
        if comp.returncode != 0:
            raise AssertionError(f"rustc failed:\n{comp.stderr}")
        run = subprocess.run([str(exe)], capture_output=True, text=True)
        if run.returncode != 0:
            raise AssertionError(f"test failed:\n{run.stdout}\n{run.stderr}")
        print(run.stdout.strip())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ref", help="Git revision to test instead of the working tree")
    parser.add_argument("--mutation", choices=MUTATIONS)
    args = parser.parse_args()

    sources = {
        name: read_source(f"{G17}/{name}", args.ref)
        for name in ("context.rs", "freelist.rs", "runtime.rs", "mod.rs")
    }
    sources = apply_mutation(sources, args.mutation)
    check_wiring_and_order(sources)
    build_and_run_rust_tests(sources)


if __name__ == "__main__":
    try:
        main()
    except AssertionError as exc:
        print(f"Assertion failed: {exc}", file=sys.stderr)
        sys.exit(1)
