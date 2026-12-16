#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host tests for apple-pmp-thermal polling: cadence, dark-sensor holds and sleep pause/resume."""
import os
import re
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SRC = (ROOT / 'drivers/thermal/apple-pmp-thermal.c').read_text()


def extract_fn(name):
    start = SRC.index(name)
    end = SRC.index('\n}\n', start) + 3
    return SRC[start:end]


# Ensure prepare() never bypasses sleep pausing or cancels poll_timer outside apple_pmp_poll_stop().
prep_fn = extract_fn('static int apple_pmp_thermal_prepare(')
assert 'pm_suspend_via_firmware' not in prep_fn, 'prepare() must pause samplers across s2idle too'
assert 'hrtimer_cancel' not in prep_fn, 'prepare() must stop polling via apple_pmp_poll_stop()'

# The policy headers the driver uses, with their includes resolved by the harness.
HEADERS = '\n'.join(re.sub(r'^#include .*\n', '', (ROOT / path).read_text(), flags=re.M) for path in (
    'include/linux/soc/apple/pmp-cooling.h',
    'include/linux/soc/apple/pmp-emergency-policy.h',
    'include/linux/soc/apple/pmp-power-policy.h',
    'drivers/thermal/apple-pmp-confirm.h',
    'drivers/thermal/apple-pmp-hold.h',
))

code = '\n'.join([
    extract_fn('static int apple_pmp_sample('),
    extract_fn('static void apple_pmp_poll_ensure_fast('),
    extract_fn('static void apple_pmp_poll_reschedule('),
    extract_fn('static void apple_pmp_poll_start('),
    extract_fn('static void apple_pmp_poll_stop('),
    extract_fn('static enum hrtimer_restart apple_pmp_poll_timer('),
    prep_fn,
    extract_fn('static void apple_pmp_thermal_complete('),
])

HARNESS = r'''
#include <assert.h>
#include <errno.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uint64_t u64;
typedef uint64_t ktime_t;
struct device { int dummy; };
struct work_struct { int dummy; };
struct delayed_work { struct work_struct work; };
struct hrtimer { int dummy; };
struct workqueue_struct { int dummy; };
struct mutex { int locked; };
typedef struct { int locked; } spinlock_t;
enum hrtimer_restart { HRTIMER_NORESTART = 0, HRTIMER_RESTART = 1 };
#define HRTIMER_MODE_REL 0
#define BIT(x) (1U << (x))
#define APPLE_PMP_POLL_MS 5
#define APPLE_PMP_SLOW_POLL_MS 100
#define APPLE_PMP_POWER_POLL_MS 500
#define PMP_TEMP_CHANNELS 6
#define U64_MAX UINT64_MAX
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define DIV_ROUND_UP(n, d) (((n) + (d) - 1) / (d))
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define pr_info_ratelimited(...) discard(__VA_ARGS__)
#define pr_debug_ratelimited(...) discard(__VA_ARGS__)
#define pr_warn_ratelimited(...) discard(__VA_ARGS__)

static void discard(const char *fmt, ...) { (void)fmt; }
static u64 div64_u64(u64 a, u64 b) { return a / b; }

@HEADERS@

struct apple_pmp_snapshot {
	u64 started_ns;
	u64 finished_ns;
	long values[PMP_TEMP_CHANNELS];
	int errors[PMP_TEMP_CHANNELS];
};
struct thermal_cooling_device;
struct thermal_cooling_device_ops {
	int (*get_cur_state)(struct thermal_cooling_device *cdev, unsigned long *state);
};
struct thermal_cooling_device {
	unsigned long max_state;
	const struct thermal_cooling_device_ops *ops;
	struct mutex lock;
};
struct apple_pmp_cluster { struct thermal_cooling_device *cdev; };

static struct workqueue_struct mock_dfl_wq, mock_poll_wq;
static struct workqueue_struct *system_dfl_wq = &mock_dfl_wq;

static bool timer_active;
static bool poll_work_pending;
static unsigned long poll_work_delay;
static bool power_work_pending;
static unsigned int poll_work_queued;
static unsigned int gpu_publishes;
static u64 last_gpu_ns;
static u64 mock_now_ns = 1000000000ULL;

static u64 ktime_get_ns(void) { return mock_now_ns; }
static ktime_t ms_to_ktime(unsigned int ms) { return (ktime_t)ms * 1000000ULL; }
static unsigned long msecs_to_jiffies(unsigned int ms) { return ms; }

static void hrtimer_start(struct hrtimer *t, ktime_t tim, int mode)
{
	(void)t; (void)tim; (void)mode;
	timer_active = true;
}

static int hrtimer_cancel(struct hrtimer *t)
{
	(void)t;
	bool was = timer_active;
	timer_active = false;
	return was;
}

static u64 hrtimer_forward_now(struct hrtimer *t, ktime_t interval)
{
	(void)t; (void)interval;
	return 1;
}

static struct {
	const void *sensors;
	struct apple_pmp_cluster clusters[2];
	struct apple_pmp_cooling cooling;
	struct apple_pmp_confirmation critical;
	struct apple_pmp_gated_hold hold;
	struct apple_pmp_idle_tracker idle;
	unsigned int rail_mw[3];
	int power_error;
	unsigned int guard_level;
	bool enabled;
	bool critical_dumped;
	long cached_mc;
	int cached_error;
	struct mutex lock;
	struct mutex lifecycle_lock;
	spinlock_t poll_lock;
	struct workqueue_struct *poll_wq;
	struct apple_pmp_power_policy power;
	struct delayed_work power_work;
	u64 gpu_epoch;
	bool gpu_published;
	bool power_polling;
	struct hrtimer poll_timer;
	struct delayed_work poll_work;
	bool polling;
	bool poll_armed;
	bool fast_timer_armed;
	bool fast_poll;
	bool sleep_paused;
	u64 sleep_paused_ns;
} pmp_thermal = {
	.poll_wq = &mock_poll_wq,
};

static bool queue_delayed_work(struct workqueue_struct *wq,
			       struct delayed_work *dw, unsigned long delay)
{
	if (dw == &pmp_thermal.poll_work) {
		assert(wq == pmp_thermal.poll_wq);
		poll_work_pending = true;
		poll_work_delay = delay;
		poll_work_queued++;
	} else if (dw == &pmp_thermal.power_work) {
		assert(wq == system_dfl_wq);
		power_work_pending = true;
	}
	return true;
}

static bool cancel_delayed_work(struct delayed_work *dw)
{
	if (dw == &pmp_thermal.poll_work) {
		bool was = poll_work_pending;
		poll_work_pending = false;
		poll_work_delay = 0;
		return was;
	}
	if (dw == &pmp_thermal.power_work) {
		bool was = power_work_pending;
		power_work_pending = false;
		return was;
	}
	return false;
}

static bool cancel_delayed_work_sync(struct delayed_work *dw)
{
	if (dw == &pmp_thermal.poll_work)
		poll_work_queued = 0;
	return cancel_delayed_work(dw);
}

static bool sensors_dark;

static int apple_pmp_sample_all(struct apple_pmp_snapshot *snapshot, long *value)
{
	memset(snapshot, 0, sizeof(*snapshot));
	snapshot->finished_ns = mock_now_ns;
	for (unsigned int i = 0; i < PMP_TEMP_CHANNELS; i++)
		snapshot->errors[i] = sensors_dark ? -ENODATA : 0;
	if (sensors_dark)
		return -ENODATA;
	*value = 46000;
	return 0;
}

static int apple_pmp_guard(unsigned int level)
{
	pmp_thermal.guard_level = level;
	return 0;
}

static void apple_pmp_critical_dump(const struct apple_pmp_snapshot *snapshot,
				    const char *reason, long value, int error)
{
	(void)snapshot; (void)reason; (void)value; (void)error;
	assert(0);
}

static void apple_pmp_gpu_publish(const void *s, u64 epoch, unsigned int level, u64 ns)
{
	(void)s; (void)epoch; (void)level;
	last_gpu_ns = ns;
	gpu_publishes++;
}

static inline struct mutex *guard_mutex_enter(struct mutex *m)
{
	assert(!m->locked);
	m->locked = 1;
	return m;
}
static inline void guard_mutex_exit(struct mutex **m)
{
	assert((*m)->locked);
	(*m)->locked = 0;
}
static inline spinlock_t *guard_spin_enter(spinlock_t *s)
{
	assert(!s->locked);
	s->locked = 1;
	return s;
}
static inline void guard_spin_exit(spinlock_t **s)
{
	assert((*s)->locked);
	(*s)->locked = 0;
}

#define CONCAT2(a, b) a##b
#define CONCAT(a, b) CONCAT2(a, b)
#define guard_mutex(m) struct mutex *CONCAT(_gm_, __LINE__) __attribute__((cleanup(guard_mutex_exit))) = guard_mutex_enter(m)
#define guard_spinlock_irqsave(s) spinlock_t *CONCAT(_gs_, __LINE__) __attribute__((cleanup(guard_spin_exit))) = guard_spin_enter(s)
#define guard(type) guard_##type
#define scoped_guard_mutex(m) for (struct mutex *_sgm __attribute__((cleanup(guard_mutex_exit))) = guard_mutex_enter(m), *_once = (struct mutex *)1; _once; _once = NULL)
#define scoped_guard_cooling_dev(c) scoped_guard_mutex(&(c)->lock)
#define scoped_guard_spinlock_irqsave(s) for (spinlock_t *_sgs __attribute__((cleanup(guard_spin_exit))) = guard_spin_enter(s), *_once = (spinlock_t *)1; _once; _once = NULL)
#define scoped_guard(type, arg) scoped_guard_##type(arg)

@CODE@

static void reset_live(bool fast)
{
	memset(&pmp_thermal, 0, sizeof(pmp_thermal));
	mock_now_ns = 1000000000ULL;
	pmp_thermal.poll_wq = &mock_poll_wq;
	pmp_thermal.polling = true;
	pmp_thermal.power_polling = true;
	pmp_thermal.poll_armed = true;
	pmp_thermal.fast_poll = fast;
	pmp_thermal.power.last_ns = 700000000ULL;
	pmp_thermal.power.active = BIT(0) | BIT(1) | BIT(2);
	pmp_thermal.power.level[2] = 3;
	pmp_thermal.gpu_published = true;
	timer_active = fast;
	pmp_thermal.fast_timer_armed = fast;
	poll_work_pending = !fast;
	poll_work_delay = fast ? 0 : APPLE_PMP_SLOW_POLL_MS;
	power_work_pending = true;
	poll_work_queued = 0;
	gpu_publishes = 0;
	last_gpu_ns = 0;
}

/* One sample at the cadence the last one chose. */
static int sample(bool cpus_idle)
{
	mock_now_ns += (pmp_thermal.fast_poll ? APPLE_PMP_POLL_MS :
			APPLE_PMP_SLOW_POLL_MS) * 1000000ULL;
	return apple_pmp_sample(cpus_idle);
}

/* A cool die that has read long enough to poll slowly and unrestricted. */
static void settle(int power_error, unsigned int gpu_mw)
{
	memset(&pmp_thermal, 0, sizeof(pmp_thermal));
	apple_pmp_cooling_init(&pmp_thermal.cooling);
	pmp_thermal.enabled = true;
	pmp_thermal.fast_poll = true;
	pmp_thermal.power_error = power_error;
	pmp_thermal.rail_mw[2] = gpu_mw;
	sensors_dark = false;
	while (pmp_thermal.fast_poll)
		assert(sample(true) == 0);
	assert(!pmp_thermal.guard_level);
}

/* How long a dark die is held before the first sensor error. */
static u64 hold_ms(bool cpus_idle, int power_error, unsigned int gpu_mw)
{
	u64 start;

	settle(power_error, gpu_mw);
	start = mock_now_ns;
	sensors_dark = true;
	while (sample(cpus_idle) == 0)
		;
	assert(pmp_thermal.fast_poll && pmp_thermal.guard_level == 8);
	return (mock_now_ns - start) / 1000000;
}

/*
 * Ten idle minutes with one reading every @dark_ms: no error, slow polls
 * outside the bounded dark-span fast window [HOLD, HOLD + DARK_FAST).
 */
static void idle_rate(unsigned int dark_ms, int power_error, unsigned int gpu_mw)
{
	const u64 hold_ns = APPLE_PMP_GATED_HOLD_NS;
	const u64 fast_end_ns = hold_ns + APPLE_PMP_DARK_FAST_NS;
	const unsigned int max_fast_per_span =
		APPLE_PMP_DARK_FAST_NS / (APPLE_PMP_POLL_MS * 1000000ULL);
	unsigned int polls = 0, fast_polls = 0, span_fast = 0;
	u64 end, read_ns, elapsed_ms;

	settle(power_error, gpu_mw);
	read_ns = mock_now_ns;
	end = mock_now_ns + 600000000000ULL;
	for (; mock_now_ns < end; polls++) {
		bool fast_step = pmp_thermal.fast_poll;

		sensors_dark = mock_now_ns - read_ns < dark_ms * 1000000ULL;
		assert(sample(true) == 0);
		if (fast_step) {
			fast_polls++;
			span_fast++;
			assert(span_fast <= max_fast_per_span);
		}
		if (!sensors_dark) {
			assert(!pmp_thermal.fast_poll);
			read_ns = mock_now_ns;
			span_fast = 0;
		} else {
			u64 age = mock_now_ns - read_ns;
			bool in_window = age >= hold_ns && age < fast_end_ns;

			assert(pmp_thermal.fast_poll == in_window);
		}
	}
	elapsed_ms = (u64)(polls - fast_polls) * APPLE_PMP_SLOW_POLL_MS +
		     (u64)fast_polls * APPLE_PMP_POLL_MS;
	assert(elapsed_ms >= 600000 && elapsed_ms < 600000 + APPLE_PMP_SLOW_POLL_MS);
	if (dark_ms * 1000000ULL < hold_ns) {
		assert(fast_polls == 0);
		assert(polls == 600000 / APPLE_PMP_SLOW_POLL_MS);
	} else {
		assert(fast_polls > 0);
	}
}

static void dark_sensor_tests(void)
{
	/*
	 * A rail that reads idle, reads nothing yet, or failed after reading busy
	 * (as when both CPU rails read zero) must not shorten an idle hold.
	 */
	static const struct { int error; unsigned int mw; } idle_rails[] = {
		{ 0, 0 }, { 0, 43 }, { -EAGAIN, 0 }, { -ENODATA, 1630 },
	};

	for (unsigned int i = 0; i < ARRAY_SIZE(idle_rails); i++) {
		assert(hold_ms(true, idle_rails[i].error, idle_rails[i].mw) == 15000);
		assert(hold_ms(false, idle_rails[i].error, idle_rails[i].mw) == 2000);
		for (unsigned int s = 1; s < 15; s++)
			idle_rate(s * 1000, idle_rails[i].error, idle_rails[i].mw);
	}
	/* GPU work ends the hold as CPU work does. */
	assert(hold_ms(true, 0, 1630) == 2000);
}

static unsigned int cdev_reads;

static int mock_cdev_get_cur_state(struct thermal_cooling_device *cdev, unsigned long *state)
{
	assert(cdev->lock.locked == 1);
	cdev_reads++;
	*state = 4;
	return 0;
}

int main(void)
{
	struct device dev = {};
	struct thermal_cooling_device_ops cdev_ops = { .get_cur_state = mock_cdev_get_cur_state };
	struct thermal_cooling_device cdev = { .max_state = 8, .ops = &cdev_ops };

	dark_sensor_tests();

	/* 0. Cooling-device observation holds cdev->lock across get_cur_state(). */
	settle(0, 0);
	pmp_thermal.clusters[0].cdev = &cdev;
	cdev_reads = 0;
	assert(sample(true) == 0);
	assert(cdev_reads == 1 && !cdev.lock.locked && pmp_thermal.guard_level == 4);
	pmp_thermal.clusters[0].cdev = NULL;

	/* 1. Hot s2idle: prepare stops fast timer + power_work, complete re-arms both. */
	reset_live(true);
	assert(apple_pmp_thermal_prepare(&dev) == 0);
	assert(pmp_thermal.sleep_paused);
	assert(!pmp_thermal.poll_armed && !pmp_thermal.fast_timer_armed);
	assert(!timer_active && !poll_work_pending && !power_work_pending);

	mock_now_ns = 20000000000ULL;
	apple_pmp_thermal_complete(&dev);
	assert(!pmp_thermal.sleep_paused);
	assert(pmp_thermal.poll_armed && pmp_thermal.fast_timer_armed);
	assert(timer_active && power_work_pending);
	assert(mock_now_ns - pmp_thermal.power.last_ns == 300000000ULL);
	assert(gpu_publishes == 1 && last_gpu_ns == pmp_thermal.power.last_ns);
	assert(apple_pmp_poll_timer(&pmp_thermal.poll_timer) == HRTIMER_RESTART);
	assert(poll_work_queued == 1 && timer_active && pmp_thermal.fast_timer_armed);

	/* 1b. Invalidated GPU budget (e.g. dark sample) is never revived on resume. */
	reset_live(true);
	pmp_thermal.gpu_published = false;
	assert(apple_pmp_thermal_prepare(&dev) == 0);
	mock_now_ns = 20000000000ULL;
	apple_pmp_thermal_complete(&dev);
	assert(gpu_publishes == 0);

	/* 1c. Already-stale pre-suspend sample (including fractional-ms >3 s) is invalidated on resume. */
	reset_live(true);
	mock_now_ns = 4001100000ULL;
	pmp_thermal.power.last_ns = 1000800000ULL; /* 3000.3 ms old (> 3 s stale) */
	assert(apple_pmp_thermal_prepare(&dev) == 0);
	mock_now_ns = 4051400000ULL; /* 50.3 ms aborted suspend; ms diff would truncate to 3000 */
	apple_pmp_thermal_complete(&dev);
	assert(mock_now_ns - pmp_thermal.power.last_ns == 3000300000ULL);
	assert(!pmp_thermal.gpu_published);
	assert(gpu_publishes == 1 && last_gpu_ns == 0);
	mock_now_ns += 100000000ULL;
	assert(apple_pmp_thermal_prepare(&dev) == 0);
	mock_now_ns += 50000000ULL;
	apple_pmp_thermal_complete(&dev);
	assert(mock_now_ns - pmp_thermal.power.last_ns == 3100300000ULL);
	assert(!pmp_thermal.gpu_published && gpu_publishes == 1);

	/* 2. Cool s2idle: prepare stops poll_work + power_work, complete re-arms and hands off. */
	reset_live(false);
	assert(apple_pmp_thermal_prepare(&dev) == 0);
	assert(pmp_thermal.sleep_paused && !timer_active && !poll_work_pending && !power_work_pending);
	apple_pmp_thermal_complete(&dev);
	assert(!pmp_thermal.sleep_paused && timer_active && power_work_pending);
	assert(apple_pmp_poll_timer(&pmp_thermal.poll_timer) == HRTIMER_NORESTART);
	assert(!pmp_thermal.fast_timer_armed && poll_work_pending && poll_work_delay == 0);
	poll_work_pending = false; /* worker runs and reschedules directly on poll_wq */
	apple_pmp_poll_reschedule();
	assert(!pmp_thermal.fast_timer_armed && poll_work_pending && poll_work_delay == APPLE_PMP_SLOW_POLL_MS);

	/* 3. Race: poll_reschedule enters after ensure_fast() armed poll_timer and fast_poll flipped false. */
	reset_live(false);
	poll_work_pending = false; /* timer fired and worker is finishing callback */
	pmp_thermal.fast_poll = true;
	apple_pmp_poll_ensure_fast();
	assert(timer_active && pmp_thermal.fast_timer_armed);
	pmp_thermal.fast_poll = false;
	poll_work_queued = 0;
	apple_pmp_poll_reschedule();
	assert(!poll_work_pending && poll_work_queued == 0 && timer_active && pmp_thermal.fast_timer_armed);

	puts("PASS pmp-thermal-poll: s2idle/sleep prepare+complete and fast/slow handoff invariants");
	return 0;
}
'''


def run(headers):
    with tempfile.TemporaryDirectory() as td:
        c = Path(td) / 'pmp-thermal-poll.c'
        b = Path(td) / 'pmp-thermal-poll'
        c.write_text(HARNESS.replace('@HEADERS@', headers).replace('@CODE@', code))
        subprocess.run([os.environ.get('CC', 'cc'), '-std=gnu11', '-Wall', '-Wextra', '-Werror',
                        '-Wno-unused-function', '-Wno-unused-parameter',
                        '-fsanitize=undefined', '-fno-sanitize-recover=all',
                        str(c), '-o', str(b)], check=True)
        return subprocess.run([str(b)], stderr=subprocess.PIPE, text=True)


result = run(HEADERS)
assert result.returncode == 0, result.stderr

MUTATIONS = {
    'a hold cap of 7.5 s': ('#define APPLE_PMP_GATED_IDLE_CAP_NS\t15000000000ULL',
                            '#define APPLE_PMP_GATED_IDLE_CAP_NS\t7500000000ULL'),
    'a failed rail read counts as GPU work': ('(rail_error || gpu_mw <', '(!rail_error && gpu_mw <'),
    'GPU work does not end the hold': ('(rail_error || gpu_mw <', '(true || gpu_mw <'),
}
for name, (old, new) in MUTATIONS.items():
    assert HEADERS.count(old) == 1, name
    result = run(HEADERS.replace(old, new))
    assert 'Assertion' in result.stderr, f'survived: {name}'
    print(f'PASS mutation caught: {name}')
