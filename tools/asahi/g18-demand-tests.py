#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host tests for production drivers/gpu/drm/asahi/g18/demand.c."""
import argparse
from pathlib import Path
import re
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
DEMAND_C = ROOT / 'drivers/gpu/drm/asahi/g18/demand.c'

MUTATIONS = {
    'no-idle-reset': (
        'now_ns - b->idle_since_ns >= G18_BUSY_IDLE_RESET_NS',
        'false',
    ),
    'no-long-lift': (
        'if (long_run || high_duty)',
        'if (high_duty)',
    ),
    'no-high-duty-lift': (
        'if (long_run || high_duty)',
        '(void)high_duty;\n\t\t\tif (long_run)',
    ),
    'no-window-charge': (
        'b->busy_ns += now_ns - b->busy_since_ns;\n\t\tb->busy_since_ns = now_ns;',
        'b->busy_since_ns = now_ns;',
    ),
    'no-recheck-cancel': (
        'cancel_delayed_work(&demand->recheck);',
        '/* omitted */',
    ),
}

HARNESS = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef uint64_t u64;
typedef uint32_t u32;

#define NSEC_PER_MSEC 1000000ULL
#define HZ 250
#define GFP_KERNEL 0
#define EPROBE_DEFER 517
#define ENOMEM 12

#define min(a, b) ((a) < (b) ? (a) : (b))
#define max(a, b) ((a) > (b) ? (a) : (b))
#define min_t(type, a, b) ((type)(a) < (type)(b) ? (type)(a) : (type)(b))
#define max_t(type, a, b) ((type)(a) > (type)(b) ? (type)(a) : (type)(b))
#define WARN_ON_ONCE(cond) (!!(cond))

static inline u64 mul_u64_u32_div(u64 a, u32 mul, u64 div)
{
	return (u64)(((__uint128_t)a * mul) / div);
}

static inline unsigned long msecs_to_jiffies(unsigned int m)
{
	return (unsigned long)m;
}

static inline unsigned long nsecs_to_jiffies(u64 ns)
{
	return (unsigned long)(ns / NSEC_PER_MSEC);
}

struct device { int dummy; };
struct mutex { int locked; };
static inline void mutex_init(struct mutex *m) { m->locked = 0; }
static inline void mutex_destroy(struct mutex *m) { assert(!m->locked); }
static inline void mutex_lock(struct mutex *m) { assert(!m->locked); m->locked = 1; }
static inline void mutex_unlock(struct mutex *m) { assert(m->locked); m->locked = 0; }

#define kzalloc(sz, flags) calloc(1, (sz))
#define kfree(p) free(p)
#define dev_warn(dev, fmt, ...) ((void)0)

struct work_struct;
typedef void (*work_func_t)(struct work_struct *work);
struct work_struct { work_func_t func; };
struct delayed_work {
	struct work_struct work;
	bool pending;
	u64 due_ns;
};

#define container_of(ptr, type, member) \
	((type *)((char *)(ptr) - __builtin_offsetof(type, member)))
static inline struct delayed_work *to_delayed_work(struct work_struct *w)
{
	return container_of(w, struct delayed_work, work);
}

#define INIT_DELAYED_WORK(dw, fn) do { \
	(dw)->work.func = (fn); \
	(dw)->pending = false; \
	(dw)->due_ns = 0; \
} while (0)

static void *system_dfl_wq = (void *)1;
static u64 fake_now_ns = 1000ULL * NSEC_PER_MSEC;

static u64 ktime_get_ns(void) { return fake_now_ns; }

static bool mod_delayed_work(void *wq, struct delayed_work *dw, unsigned long delay_ms)
{
	(void)wq;
	dw->pending = true;
	dw->due_ns = fake_now_ns + (u64)delay_ms * NSEC_PER_MSEC;
	return true;
}

static bool cancel_delayed_work(struct delayed_work *dw)
{
	bool was = dw->pending;
	dw->pending = false;
	return was;
}

static bool cancel_delayed_work_sync(struct delayed_work *dw)
{
	return cancel_delayed_work(dw);
}

enum ev_kind { EV_ACTIVE, EV_INACTIVE, EV_BUSY, EV_CLEAR, EV_PUT };
struct ev {
	enum ev_kind kind;
	unsigned int val;
	u64 ts_ns;
};

struct apple_clpc_gpu {
	bool active;
	bool busy_valid;
	unsigned int busy;
	bool put_called;
	struct ev log[256];
	int nlog;
};

static struct apple_clpc_gpu mock_gpu;

static void record_ev(struct apple_clpc_gpu *g, enum ev_kind kind, unsigned int val)
{
	if (g->nlog < 256)
		g->log[g->nlog++] = (struct ev){ kind, val, fake_now_ns };
}

static int apple_clpc_gpu_get(struct device *dev, struct apple_clpc_gpu **out)
{
	(void)dev;
	memset(&mock_gpu, 0, sizeof(mock_gpu));
	*out = &mock_gpu;
	return 0;
}

static void apple_clpc_gpu_set_active(struct apple_clpc_gpu *gpu, bool active)
{
	gpu->active = active;
	record_ev(gpu, active ? EV_ACTIVE : EV_INACTIVE, 0);
}

static void apple_clpc_gpu_set_busy(struct apple_clpc_gpu *gpu, unsigned int permille)
{
	gpu->busy_valid = true;
	gpu->busy = permille;
	record_ev(gpu, EV_BUSY, permille);
}

static void apple_clpc_gpu_clear_busy(struct apple_clpc_gpu *gpu)
{
	gpu->busy_valid = false;
	gpu->busy = 0;
	record_ev(gpu, EV_CLEAR, 0);
}

static void apple_clpc_gpu_put(struct apple_clpc_gpu *gpu)
{
	gpu->active = false;
	gpu->busy_valid = false;
	gpu->put_called = true;
	record_ev(gpu, EV_PUT, 0);
}

/* Production code under test */
__PROD_CODE__

static void fire_due(struct g18_demand *d, u64 target_ns)
{
	for (;;) {
		struct delayed_work *next = NULL;
		if (d->idle.pending && d->idle.due_ns <= target_ns)
			next = &d->idle;
		if (d->recheck.pending && d->recheck.due_ns <= target_ns &&
		    (!next || d->recheck.due_ns < next->due_ns))
			next = &d->recheck;
		if (!next)
			break;
		fake_now_ns = next->due_ns;
		next->pending = false;
		next->work.func(&next->work);
	}
	fake_now_ns = target_ns;
}

int main(void)
{
	struct device dev = { 0 };
	struct g18_demand *d = NULL;
	const u64 MS = NSEC_PER_MSEC;

	/* 1. Light 60 Hz compositor (1 ms every 16 ms -> ~62 permille) + recheck cancelled at idle */
	fake_now_ns = 1000 * MS;
	assert(g18_demand_get(&dev, &d) == 0 && d != NULL);
	for (int i = 0; i < 14; i++) {
		u64 t0 = 1000 * MS + (u64)i * 16 * MS;
		fire_due(d, t0);
		g18_demand_begin(d);
		assert(mock_gpu.active);
		assert(d->recheck.pending);
		fire_due(d, t0 + 1 * MS);
		g18_demand_end(d);
		assert(!d->recheck.pending);
		assert(d->idle.pending);
	}
	assert(mock_gpu.busy_valid);
	assert(mock_gpu.busy >= 55 && mock_gpu.busy <= 70);
	assert(d->busy.below_top);

	/* 2. Genuine idle (>= 100 ms) clears busy BEFORE set_active(true) on next burst */
	int before = mock_gpu.nlog;
	fire_due(d, fake_now_ns + 120 * MS);
	assert(!mock_gpu.active);
	g18_demand_begin(d);
	assert(!mock_gpu.busy_valid);
	assert(mock_gpu.active);
	bool saw_clear = false, saw_active_after_clear = false;
	for (int i = before; i < mock_gpu.nlog; i++) {
		if (mock_gpu.log[i].kind == EV_CLEAR)
			saw_clear = true;
		if (saw_clear && mock_gpu.log[i].kind == EV_ACTIVE)
			saw_active_after_clear = true;
	}
	assert(saw_clear && saw_active_after_clear);
	fire_due(d, fake_now_ns + 1 * MS);
	g18_demand_end(d);

	/* 3. Drop below top again, then solo long job lifts at 50 ms via recheck */
	u64 base_t = fake_now_ns + 20 * MS;
	for (int i = 0; i < 14; i++) {
		u64 t0 = base_t + (u64)i * 16 * MS;
		fire_due(d, t0);
		g18_demand_begin(d);
		fire_due(d, t0 + 1 * MS);
		g18_demand_end(d);
	}
	assert(d->busy.below_top && mock_gpu.busy < 100);
	u64 long_t0 = fake_now_ns + 10 * MS;
	fire_due(d, long_t0);
	g18_demand_begin(d);
	fire_due(d, long_t0 + 49 * MS);
	assert(mock_gpu.busy < 100);
	fire_due(d, long_t0 + 50 * MS);
	assert(mock_gpu.busy_valid && mock_gpu.busy == 1000);
	assert(!d->busy.below_top);
	/* Run across a 200 ms window boundary and verify no double-counting on next light window */
	fire_due(d, long_t0 + 260 * MS);
	assert(mock_gpu.busy == 1000);
	g18_demand_end(d);

	/* 4. Drop below top again, then high-duty multi-job burst (>=800 permille over 50 ms) lifts early */
	u64 hd_base = fake_now_ns + 120 * MS;
	fire_due(d, hd_base);
	for (int i = 0; i < 14; i++) {
		u64 t0 = hd_base + (u64)i * 16 * MS;
		fire_due(d, t0);
		g18_demand_begin(d);
		fire_due(d, t0 + 1 * MS);
		g18_demand_end(d);
	}
	assert(d->busy.below_top);
	/* Keep light frames running up to the next window boundary so idle reset does not fire */
	u64 win_end = d->busy.window_start_ns + 200 * MS;
	for (u64 t0 = fake_now_ns + 15 * MS; t0 < win_end; t0 += 16 * MS) {
		fire_due(d, t0);
		g18_demand_begin(d);
		fire_due(d, t0 + 1 * MS);
		g18_demand_end(d);
	}
	fire_due(d, win_end);
	g18_demand_begin(d);
	assert(d->busy.below_top);
	assert(mock_gpu.busy < 100);
	/* 9 ms busy + 1 ms gap repeated 6 times (900 permille, each run < 50 ms) */
	for (int i = 0; i < 6; i++) {
		if (i > 0) {
			fire_due(d, fake_now_ns + 1 * MS);
			g18_demand_begin(d);
		}
		fire_due(d, fake_now_ns + 9 * MS);
		g18_demand_end(d);
	}
	assert(mock_gpu.busy == 1000 && !d->busy.below_top);

	/* 5. Continuous busy window rolling charges full busy time (not 0) */
	u64 c_t0 = fake_now_ns + 150 * MS;
	fire_due(d, c_t0);
	g18_demand_begin(d);
	fire_due(d, c_t0 + 210 * MS);
	assert(mock_gpu.busy == 1000);
	g18_demand_end(d);
	/* Next window starts at c_t0 + 200 ms, ends at c_t0 + 400 ms, had 10 ms busy -> 50 permille */
	fire_due(d, c_t0 + 400 * MS);
	g18_demand_begin(d);
	/* Wait: c_t0+210 -> c_t0+400 is 190 ms idle (>= 100 ms), so idle reset triggers CLEAR */
	assert(!mock_gpu.busy_valid);
	g18_demand_end(d);

	/* 6. Straddling window with no double-counting (50 ms before boundary, 50 ms after) */
	u64 s_t0 = fake_now_ns + 150 * MS;
	fire_due(d, s_t0);
	g18_demand_begin(d);
	fire_due(d, s_t0 + 1 * MS);
	g18_demand_end(d);
	/* Start 100 ms job at s_t0 + 150 ms -> straddles boundary at s_t0 + 200 ms */
	fire_due(d, s_t0 + 150 * MS);
	/* Wait: 149 ms idle triggers reset -> window starts at s_t0 + 150 ms. Instead keep gap < 100 ms: */
	g18_demand_end(d);
	s_t0 = fake_now_ns + 150 * MS;
	fire_due(d, s_t0);
	g18_demand_begin(d);
	fire_due(d, s_t0 + 1 * MS);
	g18_demand_end(d);
	fire_due(d, s_t0 + 80 * MS);
	g18_demand_begin(d);
	fire_due(d, s_t0 + 81 * MS);
	g18_demand_end(d);
	/* Start 80 ms job at s_t0 + 160 ms (40 ms in window 1, 40 ms in window 2) */
	fire_due(d, s_t0 + 160 * MS);
	g18_demand_begin(d);
	fire_due(d, s_t0 + 200 * MS);
	/* Window 1 had 1 + 1 + 40 = 42 ms in 200 ms = 210 permille */
	assert(mock_gpu.busy == 210);
	fire_due(d, s_t0 + 240 * MS);
	g18_demand_end(d);
	/* Keep window 2 alive with brief taps until s_t0 + 400 ms */
	fire_due(d, s_t0 + 320 * MS);
	g18_demand_begin(d);
	fire_due(d, s_t0 + 321 * MS);
	g18_demand_end(d);
	fire_due(d, s_t0 + 400 * MS);
	g18_demand_begin(d);
	/* Window 2 had 40 + 1 = 41 ms in 200 ms = 205 permille (not 81 ms!) */
	assert(mock_gpu.busy == 205);
	g18_demand_end(d);

	/* 7. Overlapping jobs stay busy across inner end */
	u64 ov_t0 = fake_now_ns + 150 * MS;
	fire_due(d, ov_t0);
	g18_demand_begin(d);
	fire_due(d, ov_t0 + 10 * MS);
	g18_demand_begin(d);
	fire_due(d, ov_t0 + 20 * MS);
	g18_demand_end(d);
	assert(d->jobs == 1 && d->busy.busy && !d->idle.pending);
	fire_due(d, ov_t0 + 30 * MS);
	g18_demand_end(d);
	assert(d->jobs == 0 && !d->busy.busy && d->idle.pending);

	/* 8. Teardown */
	g18_demand_put(d);
	assert(mock_gpu.put_called);

	printf("g18-demand-tests: PASS\n");
	return 0;
}
'''


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mutation', choices=sorted(MUTATIONS), default=None)
    args = ap.parse_args()

    src = DEMAND_C.read_text()
    # Strip kernel #includes so host stubs supply everything.
    body = re.sub(r'^#include <linux/[^>]+>\n', '', src, flags=re.M)
    if args.mutation:
        old, new = MUTATIONS[args.mutation]
        if old not in body:
            sys.exit(f'mutation {args.mutation!r} target not found')
        body = body.replace(old, new, 1)

    c_src = HARNESS.replace('__PROD_CODE__', body)
    with tempfile.TemporaryDirectory(prefix='g18-demand-test-') as td:
        c_path = Path(td) / 'test.c'
        bin_path = Path(td) / 'test'
        c_path.write_text(c_src)
        subprocess.run(
            ['cc', '-Wall', '-Wextra', '-Werror', '-O2', str(c_path), '-o', str(bin_path)],
            check=True,
        )
        res = subprocess.run([str(bin_path)], capture_output=True, text=True)
        if res.stdout:
            sys.stdout.write(res.stdout)
        if res.stderr:
            sys.stderr.write(res.stderr)
        sys.exit(res.returncode)


if __name__ == '__main__':
    main()
