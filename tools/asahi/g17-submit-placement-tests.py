#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host test for where a G17 logical queue's submit work and its event work run.

The submit queue (each scheduler's run and free work) was restricted to the cluster of the
CPU that created it. On a part with an efficiency cluster (an M4 Pro: E-cores 1-4,
P-clusters 0,5-8 and 9-13) that kept an app's whole session on the efficiency cores whenever
its queue was created there, and the event work followed the publications made there.

1. Compiles the real `asahi_max_capacity_cpus()` (`drivers/gpu/drm/asahi/cpu_capacity.c`)
   against a mock topology and checks the mask it builds: the most capable CPUs, and false
   (no restriction) where every CPU has the same capacity.
2. Compiles the real `Shared::note_submitter()` (`drivers/gpu/drm/asahi/g17/mod.rs`) against
   mocks of `CpuId::current()` and `cpu_capacity()` and checks that a CPU below the highest
   capacity is recorded only while no submitter is.
3. Structure: `Scheduler::new_submit_queue()` (`g17/job.rs`) restricts the queue to that mask,
   only when the mask is a strict subset, and no longer to the creator's cluster.

Mutations (each must fail): `restrict-uniform` (restrict even when every CPU is the most
capable), `record-efficiency` (record every submitter), `ignore-first` (never record an
efficiency core, not even as the first submitter).
"""
import argparse
import os
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
CAP = ROOT / 'drivers/gpu/drm/asahi/cpu_capacity.c'
MOD = ROOT / 'drivers/gpu/drm/asahi/g17/mod.rs'
JOB = ROOT / 'drivers/gpu/drm/asahi/g17/job.rs'
RT_EVENTS = ROOT / 'drivers/gpu/drm/asahi/g17/rt_events.c'
SLEEP = ROOT / 'drivers/gpu/drm/asahi/g17/sleep.rs'


def item(source, signature):
    assert source.count(signature) == 1, signature
    start = source.index(signature)
    begin = source.index('{', start)
    depth, end = 1, begin + 1
    while depth:
        depth += {'{': 1, '}': -1}.get(source[end], 0)
        end += 1
    return source[start:end]


C_HARNESS = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdio.h>

struct cpumask { unsigned long bits; };
static unsigned int ncpus;
static unsigned long caps[64];
static struct cpumask possible;
#define cpu_possible_mask (&possible)
#define for_each_possible_cpu(cpu) for ((cpu) = 0; (cpu) < ncpus; (cpu)++)
#define arch_scale_cpu_capacity(cpu) (caps[(cpu)])
#define max(a, b) ((a) > (b) ? (a) : (b))
static inline void cpumask_clear(struct cpumask *m) { m->bits = 0; }
static inline void cpumask_set_cpu(unsigned int cpu, struct cpumask *m) { m->bits |= 1UL << cpu; }
static inline bool cpumask_empty(const struct cpumask *m) { return !m->bits; }
static inline bool cpumask_equal(const struct cpumask *a, const struct cpumask *b) { return a->bits == b->bits; }

%(fn)s

static void topo(unsigned int n, const unsigned long *c)
{
	ncpus = n;
	possible.bits = (1UL << n) - 1;
	for (unsigned int i = 0; i < n; i++)
		caps[i] = c[i];
}

int main(void)
{
	struct cpumask m;
	/* J616s: E-cores 1-4 at 383, P-clusters 0,5-8 and 9-13 at 1024. */
	const unsigned long m4_pro[14] = {1024, 383, 383, 383, 383, 1024, 1024, 1024, 1024,
					  1024, 1024, 1024, 1024, 1024};
	const unsigned long uniform[8] = {1024, 1024, 1024, 1024, 1024, 1024, 1024, 1024};
	/* t6050-like: M-cores 0x31a, P-cores 0x400. */
	const unsigned long mixed[8] = {0x31a, 0x31a, 0x400, 0x400, 0x31a, 0x31a, 0x400, 0x400};

	topo(14, m4_pro);
	assert(asahi_max_capacity_cpus(&m) && "M4 Pro: restrict to the P-cores");
	assert(m.bits == 0x3fe1 && "M4 Pro: CPUs 0 and 5-13");
	topo(8, uniform);
	assert(!asahi_max_capacity_cpus(&m) && "uniform capacity: no restriction");
	topo(8, mixed);
	assert(asahi_max_capacity_cpus(&m) && m.bits == 0xcc && "mixed: the 0x400 cores only");
	puts("PASS max-capacity mask");
	return 0;
}
'''

RS_HARNESS = r'''
#![allow(dead_code)]
use std::cell::{{Cell, RefCell}};
use std::sync::atomic::{{AtomicU32, Ordering}};

thread_local! {{
    static CPU: Cell<u32> = Cell::new(0);
    static CAPS: RefCell<Vec<u32>> = RefCell::new(Vec::new());
}}

mod kernel {{
    pub mod bindings {{
        pub const SCHED_CAPACITY_SCALE: u32 = 1024;
    }}
    pub mod cpu {{
        #[derive(Clone, Copy)]
        pub struct CpuId(pub u32);
        impl CpuId {{
            pub fn current() -> Self {{ CpuId(super::super::CPU.with(|c| c.get())) }}
            pub fn as_u32(&self) -> u32 {{ self.0 }}
        }}
    }}
}}

fn cpu_capacity(cpu: kernel::cpu::CpuId) -> u32 {{ CAPS.with(|c| c.borrow()[cpu.0 as usize]) }}

struct Shared {{ submitter: AtomicU32 }}

impl Shared {{
    {note}
}}

fn on(s: &Shared, cpu: u32) -> u32 {{
    CPU.with(|c| c.set(cpu));
    s.note_submitter();
    s.submitter.load(Ordering::Relaxed)
}}

fn main() {{
    // J616s: E-cores 1-4, P-clusters 0,5-8 and 9-13.
    CAPS.with(|c| *c.borrow_mut() = (0..14).map(|c| if (1..=4).contains(&c) {{ 383 }} else {{ 1024 }}).collect());
    let s = Shared {{ submitter: AtomicU32::new(u32::MAX) }};
    assert_eq!(on(&s, 2), 2, "the first submitter is recorded, even on an E-core");
    assert_eq!(on(&s, 3), 2, "another E-core does not move it");
    assert_eq!(on(&s, 10), 10, "a P-core takes over");
    assert_eq!(on(&s, 1), 10, "a passing E-core publication does not move it");
    assert_eq!(on(&s, 6), 6, "it follows the submitter across P-clusters");

    let s = Shared {{ submitter: AtomicU32::new(u32::MAX) }};
    assert_eq!(on(&s, 7), 7);
    assert_eq!(on(&s, 4), 7, "an E-core never replaces a P-core");

    // Uniform capacity: every move is followed, as before.
    CAPS.with(|c| *c.borrow_mut() = vec![1024; 8]);
    let s = Shared {{ submitter: AtomicU32::new(u32::MAX) }};
    for cpu in [3, 0, 5, 1] {{
        assert_eq!(on(&s, cpu), cpu, "uniform capacity follows every submitter");
    }}
    assert!({rt_ev_pinned}, "asahi_g17_rt_events_create must restrict aurora_g17_rt_ev to asahi_max_capacity_cpus");
    assert!({sleep_flushes_rt}, "sleep::join_event_workers must flush aurora_g17_rt_ev");
    println!("PASS note_submitter");
}}
'''


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        '--mutation',
        choices=['restrict-uniform', 'record-efficiency', 'ignore-first', 'unpin-rt-events'],
    )
    args = parser.parse_args()

    fn = item(CAP.read_text(), 'bool asahi_max_capacity_cpus(struct cpumask *mask)\n{')
    note = item(MOD.read_text(), 'fn note_submitter(&self)')
    queue = item(JOB.read_text(), 'pub(crate) fn new_submit_queue(')
    rt_create = item(
        RT_EVENTS.read_text(),
        'struct asahi_g17_rt_events *asahi_g17_rt_events_create(void (*cb)(void *), void *ctx)\n{',
    )
    join_workers = item(SLEEP.read_text(), 'fn join_event_workers(')
    if args.mutation == 'restrict-uniform':
        fn = fn.replace(' && !cpumask_equal(mask, cpu_possible_mask)', '', 1)
    elif args.mutation == 'record-efficiency':
        note = note.replace('cpu_capacity(cpu) < kernel::bindings::SCHED_CAPACITY_SCALE', 'false', 1)
    elif args.mutation == 'ignore-first':
        note = note.replace('recorded != u32::MAX && ', '', 1)
    elif args.mutation == 'unpin-rt-events':
        assert 'kthread_affine_preferred(rt->worker->task, max_cpus);' in rt_create
        rt_create = rt_create.replace('kthread_affine_preferred(rt->worker->task, max_cpus);', '', 1)

    structure = ('if max_capacity_cpus(&mut cpus) {' in queue and 'queue.restrict(&cpus)?;' in queue
                 and 'cluster_of(' not in queue)
    if not structure:
        print('FAIL new_submit_queue() must restrict to max_capacity_cpus() only, not the creator\'s cluster')
        sys.exit(1)

    rt_ev_pinned = (
        'asahi_max_capacity_cpus(max_cpus)' in rt_create
        and 'cpumask_intersects(max_cpus, cpu_online_mask)' in rt_create
        and 'kthread_affine_preferred(rt->worker->task, max_cpus);' in rt_create
        and rt_create.index('kthread_affine_preferred(rt->worker->task, max_cpus);')
            < rt_create.index('wake_up_process(rt->worker->task);')
    )
    sleep_flushes_rt = (
        'self.flush_rt_events();' in join_workers
        and join_workers.index('self.flush_rt_events();')
            < join_workers.index('self.cancel_timer(&self.poll);')
    )

    cc = os.environ.get('HOSTCC', 'cc')
    rustc = os.environ.get('HOSTRUSTC', 'rustc')
    with tempfile.TemporaryDirectory(prefix='g17-submit-placement-') as td:
        c, cexe = Path(td) / 'cap.c', Path(td) / 'cap'
        c.write_text(C_HARNESS % {'fn': fn})
        subprocess.run([cc, '-std=gnu11', '-Wall', '-Werror', '-o', str(cexe), str(c)], check=True)
        if subprocess.run([str(cexe)]).returncode:
            sys.exit(1)
        rs, rexe = Path(td) / 'note.rs', Path(td) / 'note'
        rs.write_text(
            RS_HARNESS.format(
                note=note,
                rt_ev_pinned=str(rt_ev_pinned).lower(),
                sleep_flushes_rt=str(sleep_flushes_rt).lower(),
            )
        )
        subprocess.run([rustc, '--edition', '2021', '-O', '-o', str(rexe), str(rs)], check=True)
        sys.exit(subprocess.run([str(rexe)]).returncode)


if __name__ == '__main__':
    main()
