#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Execute the PMU RTC callbacks against a byte-addressed W1C regmap model.

C bodies and match data are extracted from the driver. The hardware model has
independent Baku, Abbey, Stowe, Sera (DT-rebased Stowe) and Maverick addresses. This checks arithmetic, alarm transactions,
shared control preservation, stale events and I/O failures, not physical wake.
"""
import argparse
import os
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
MUTATIONS = {
    'ack-clobber': ('control | rtc->hw->event_bit', 'rtc->hw->event_bit'),
    'arm-ack': ('control &= ~rtc->hw->event_bit;', 'control |= rtc->hw->event_bit;'),
    'offset-seconds': ('sign_extend64(offset, 47) * 2', '(s64)offset'),
    'offset-sign': ('sign_extend64(offset, 47) * 2', '(s64)offset * 2'),
    'event-bit': ('.event_bit = BIT(1)', '.event_bit = BIT(0)'),
    'wrong-control': ('.base = 0x2000', '.base = 0xf800'),
    'maverick-event': ('.event = 0xc0', '.event = 0x0c'),
    'control-event-clear': ('control &= ~rtc->hw->control_event_bit;',
                            'control |= rtc->hw->control_event_bit;'),
    'stowe-offset': ('static const struct apple_pmu_rtc_hw apple_pmu_rtc_stowe = {',
                     'static const struct apple_pmu_rtc_hw apple_pmu_rtc_stowe = {\n\t.offset_in_seconds = true,'),
    'reg-base': ('return rtc->base + offset;', 'return rtc->hw->base + offset;'),
    'baku-limit': ('.offset_in_seconds = true,\n\t/* As far as the comparator reaches: macOS\'s own deep-sleep wakes use it. */\n\t.max_delay = U32_MAX,',
                   '.offset_in_seconds = true,\n\t.max_delay = APPLE_PMU_RTC_MAX_DELAY,'),
    'abbey-limit': ('.event_bit = BIT(1),\n\t.monitor_bit = BIT(0),\n\t/* As far as the comparator reaches: macOS\'s own deep-sleep wakes use it. */\n\t.max_delay = U32_MAX,',
                    '.event_bit = BIT(1),\n\t.monitor_bit = BIT(0),\n\t.max_delay = APPLE_PMU_RTC_MAX_DELAY,'),
    'set-no-round': ('(counter + BIT(APPLE_PMU_RTC_HZ_SHIFT - 1))', '(counter)'),
    'set-negative': ('if (offset < 0 || offset', 'if (offset'),
    'validate-no-carry': ('now = ((s64)counter + off) >> APPLE_PMU_RTC_HZ_SHIFT;',
                          'now = (s64)(counter >> APPLE_PMU_RTC_HZ_SHIFT) + (off >> APPLE_PMU_RTC_HZ_SHIFT);'),
    'init-disarm-on-io': ('if (error != -ETIME && error != -ERANGE)',
                          'if (0)'),
    'init-sentinel': ('if (comparator >= APPLE_PMU_RTC_SENTINEL_MIN) {',
                      'if (0) {'),
    'init-wall-sentinel': ('if (alarm_sec >= APPLE_PMU_RTC_WALL_SENTINEL_MIN &&\n\t\t\t    alarm_sec <= APPLE_PMU_RTC_WALL_SENTINEL_MAX)',
                           'if (0)'),
}

PRELUDE = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int64_t s64;
typedef uint32_t __le32;
typedef uint64_t __le64;
#define BIT(n) (1U << (n))
#define U32_MAX UINT32_MAX
#define RTC_TIMESTAMP_END_9999 253402300799LL
#define cpu_to_le32(x) (x)
#define le32_to_cpu(x) (x)
#define le64_to_cpu(x) (x)
#define cpu_to_le64(x) (x)
#define IS_ERR(x) ((intptr_t)(x) < 0)
#define PTR_ERR(x) ((int)(intptr_t)(x))
#define kfree free
#define guard(x) (void)
#define dev_err(...) ((void)0)
#define PM_SUSPEND_ON 0
#define PM_SUSPEND_TO_IDLE 1
#define RTC_IRQF 0x80
#define RTC_AF 0x20
#define IRQ_HANDLED 1
#define IRQ_NONE 0
typedef int irqreturn_t;
struct mutex { int unused; };
struct rtc_time { s64 seconds; };
struct rtc_wkalrm { struct rtc_time time; bool enabled, pending; };
struct rtc_device { int events; };
struct device { void *data; bool wake; int wake_events; };
struct nvmem_cell { u8 data[8]; size_t bytes; int error, write_error; };
struct regmap {
    u8 bytes[65536];
    unsigned ctrl, counter, compare, mask, event, bit, control_event;
    int ops, fail;
};
static int disabled, pm_suspend_target_state = PM_SUSPEND_TO_IDLE;
static bool firmware_suspend;
static bool pm_suspend_via_firmware(void) { return firmware_suspend; }
static inline __attribute__((unused)) s64 sign_extend64(u64 v, int bit) { return (s64)(v << (63 - bit)) >> (63 - bit); }
static u64 get_unaligned_le64(const void *p) { u64 v; memcpy(&v, p, 8); return v; }
static void mutex_lock(struct mutex *m) { (void)m; }
static void mutex_unlock(struct mutex *m) { (void)m; }
static void *dev_get_drvdata(struct device *d) { return d->data; }
static bool device_may_wakeup(struct device *d) { return d->wake; }
static void pm_wakeup_dev_event(struct device *d, int n, bool hard) {
    assert(n == 0 && hard); d->wake_events++;
}
static void disable_irq_nosync(int irq) { assert(irq == 7); disabled++; }
static void rtc_update_irq(struct rtc_device *r, int n, int flags) {
    assert(n == 1 && flags == (RTC_IRQF | RTC_AF)); r->events++;
}
static void rtc_time64_to_tm(s64 t, struct rtc_time *tm) { tm->seconds = t; }
static s64 rtc_tm_to_time64(const struct rtc_time *tm) { return tm->seconds; }
static void *nvmem_cell_read(struct nvmem_cell *c, size_t *bytes) {
    if (c->error) return (void *)(intptr_t)c->error;
    void *p = malloc(c->bytes); assert(p); memcpy(p, c->data, c->bytes);
    *bytes = c->bytes; return p;
}
static int nvmem_cell_write(struct nvmem_cell *c, void *buf, size_t bytes) {
    if (c->write_error) return c->write_error;
    assert(bytes == c->bytes); memcpy(c->data, buf, bytes); return bytes;
}
static bool io_error(struct regmap *m) { return ++m->ops == m->fail; }
static int regmap_read(struct regmap *m, unsigned reg, unsigned *v) {
    if (io_error(m)) return -EIO;
    *v = m->bytes[reg]; return 0;
}
static int regmap_write(struct regmap *m, unsigned reg, unsigned v) {
    if (io_error(m)) return -EIO;
    if (reg == m->event) {
        /* W1C event, normal R/W bits in the same byte. */
        m->bytes[reg] = (v & ~m->bit) | (m->bytes[reg] & m->bit & ~v);
    } else if (reg == m->ctrl && m->control_event) {
        /* Maverick's control-side event latch is cleared by writing zero. */
        m->bytes[reg] = (v & ~m->control_event) |
                        (m->bytes[reg] & m->control_event & v);
    } else m->bytes[reg] = v;
    return 0;
}
static int regmap_update_bits(struct regmap *m, unsigned reg, unsigned mask, unsigned val) {
    unsigned old; int ret = regmap_read(m, reg, &old);
    if (ret) return ret;
    return regmap_write(m, reg, (old & ~mask) | (val & mask));
}
static int regmap_bulk_read(struct regmap *m, unsigned reg, void *v, size_t n) {
    if (io_error(m)) return -EIO;
    assert(reg + n <= sizeof(m->bytes)); memcpy(v, m->bytes + reg, n); return 0;
}
static int regmap_bulk_write(struct regmap *m, unsigned reg, const void *v, size_t n) {
    if (io_error(m)) return -EIO;
    /* Comparator programming must happen with the alarm masked and disarmed. */
    assert(reg == m->compare && n == 4);
    assert(!(m->bytes[m->ctrl] & 0x40) && (m->bytes[m->mask] & 1));
    memcpy(m->bytes + reg, v, n); return 0;
}
static bool fire_alarm(struct regmap *m) {
    assert(m->bytes[m->ctrl] & 0x40);
    m->bytes[m->ctrl] &= ~0x40;
    if (m->control_event) {
        /* A stale control latch suppresses the next separate-event edge. */
        if (m->bytes[m->ctrl] & m->control_event) return false;
        m->bytes[m->ctrl] |= m->control_event;
    }
    m->bytes[m->event] |= m->bit;
    return true;
}
'''

CASES = r'''
static struct regmap map;
static struct nvmem_cell offset;
static struct rtc_device clock_model;
static struct apple_pmu_rtc rtc;
static struct device dev;
enum { BAKU, ABBEY, STOWE, SERA, MAVERICK };
static bool abbey; /* offset in 1/32768 s and monitor bit */
static void set_counter(u64 ticks) { memcpy(map.bytes + map.counter, &ticks, 6); }
static void set_offset(s64 ticks) {
    offset.bytes = abbey ? 6 : 8; memcpy(offset.data, &ticks, offset.bytes);
}
static void set_wall_offset(s64 sec) { set_offset(abbey ? sec * 32768 + 16384 : sec); }
static int variant;
static void reset(int v) {
    static const struct regmap layout[] = {
        [BAKU] = {.ctrl = 0xf800, .counter = 0xf802, .compare = 0xf808, .mask = 0xf80e,
                  .event = 0xf80c, .bit = 1},
        [ABBEY] = {.ctrl = 0x2000, .counter = 0x2002, .compare = 0x2008, .mask = 0x200e,
                   .event = 0x2000, .bit = 2},
        [STOWE] = {.ctrl = 0xf800, .counter = 0xf802, .compare = 0xf808, .mask = 0xf80e,
                   .event = 0xf80c, .bit = 1},
        [SERA] = {.ctrl = 0xd000, .counter = 0xd002, .compare = 0xd008, .mask = 0xd00e,
                  .event = 0xd00c, .bit = 1},
        [MAVERICK] = {.ctrl = 0x1401, .counter = 0x1406, .compare = 0x140c, .mask = 0x14c2,
                      .event = 0x14c0, .bit = 1, .control_event = 2},
    };
    static const struct apple_pmu_rtc_hw *hw[] = {
        [BAKU] = &apple_pmu_rtc_baku, [ABBEY] = &apple_pmu_rtc_abbey,
        [STOWE] = &apple_pmu_rtc_stowe, [SERA] = &apple_pmu_rtc_stowe,
        [MAVERICK] = &apple_pmu_rtc_maverick,
    };
    bool a = v != BAKU;
    variant = v; abbey = a; map = layout[v];
    offset = (struct nvmem_cell){0}; clock_model = (struct rtc_device){0};
    rtc = (struct apple_pmu_rtc){.hw = hw[v], .base = v == SERA ? 0xd000 : hw[v]->base,
        .map = &map, .offset = &offset, .clock = &clock_model};
    dev = (struct device){.data = &rtc, .wake = true}; disabled = 0;
    /* Keep an unrelated writable bit, and each variant's monitor bit. */
    map.bytes[map.ctrl] = a ? 0x81 : 0x80;
    if (v == MAVERICK) map.bytes[map.ctrl] = 0x03;
    set_counter(100ULL << 16);
    set_offset(a ? 1000LL * 32768 + 16384 : 1000);
}
static u32 comparator(void) { u32 v; memcpy(&v, map.bytes + map.compare, 4); return v; }
static void run_variant(int v) {
    bool a = v != BAKU;
    struct rtc_time time;
    struct rtc_wkalrm alarm = {.time.seconds = 1130, .enabled = true}, readback;
    s64 ticks;
    reset(v);
    if (v == MAVERICK) {
        /* A stale 0x03 latch suppresses a new edge until control bit 1 clears. */
        assert(map.bytes[map.ctrl] == 0x03 && !(map.bytes[map.event] & map.bit));
        map.bytes[map.ctrl] |= 0x40;
        assert(!fire_alarm(&map));
        assert(map.bytes[map.ctrl] == 0x03 && !(map.bytes[map.event] & map.bit));
    }
    assert(!apple_pmu_rtc_read_time(&dev, &time) && time.seconds == 1100);
    set_counter((100ULL << 16) + 49152);
    assert(!apple_pmu_rtc_read_time(&dev, &time) && time.seconds == (a ? 1101 : 1100));
    assert(!apple_pmu_rtc_set_alarm(&dev, &alarm));
    assert(comparator() == 130 && (map.bytes[map.ctrl] & 0x40));
    assert(map.bytes[map.ctrl] == (v == MAVERICK ? 0x41 : (a ? 0xc1 : 0xc0)));
    assert(!(map.bytes[map.mask] & 1));
    assert(!apple_pmu_rtc_read_alarm(&dev, &readback));
    assert(readback.time.seconds == 1130 && readback.enabled && !readback.pending);
    /* Acknowledge without changing ARM, monitor or the unrelated bit. */
    assert(fire_alarm(&map));
    if (v == MAVERICK) assert(map.bytes[map.ctrl] == 0x03);
    assert(!apple_pmu_rtc_ack_alarm(&rtc));
    assert(map.bytes[map.ctrl] == (a ? (v == MAVERICK ? 0x03 : 0x81) : 0x80));
    assert(!(map.bytes[map.event] & map.bit));
    assert(!apple_pmu_rtc_arm(&rtc, true));
    /* An ordinary control write must not consume a latched event. */
    map.bytes[map.event] |= map.bit;
    assert(!apple_pmu_rtc_arm(&rtc, false));
    assert(map.bytes[map.event] & map.bit);
    assert(!apple_pmu_rtc_read_alarm(&dev, &readback) && readback.pending);
    assert(apple_pmu_rtc_interrupt(7, &dev) == IRQ_HANDLED);
    assert(clock_model.events == 1 && dev.wake_events == 1);
    assert(map.bytes[map.ctrl] == (v == MAVERICK ? 0x01 : (a ? 0x81 : 0x80)));
    assert(!(map.bytes[map.event] & map.bit) && (map.bytes[map.mask] & 1));
    assert(apple_pmu_rtc_interrupt(7, &dev) == IRQ_NONE && clock_model.events == 1);
    /* Repeat arm/fire; no stuck status or stale IRQ after the first alarm. */
    assert(!apple_pmu_rtc_alarm_enable(&dev, 1));
    assert(fire_alarm(&map));
    dev.wake = false;
    assert(apple_pmu_rtc_interrupt(7, &dev) == IRQ_HANDLED);
    assert(clock_model.events == 2 && dev.wake_events == 1);
    assert(!apple_pmu_rtc_alarm_enable(&dev, 0));
    assert(!apple_pmu_rtc_offset(&rtc, &ticks));
    assert(!apple_pmu_rtc_validate_alarm(&rtc, 101, &ticks));
    assert(apple_pmu_rtc_validate_alarm(&rtc, 100, &ticks) == -ETIME);
    assert(!apple_pmu_rtc_validate_alarm(&rtc, 3700, &ticks));
    alarm.time.seconds = 1100;
    assert(apple_pmu_rtc_set_alarm(&dev, &alarm) == -ETIME);
    alarm.time.seconds = 4701;
    if (v != BAKU && v != ABBEY) {
        /*
         * With counter=100.75 s and offset=1000.5 s, read_time() reports 1101 s,
         * so 4701 s is exactly max_delay (3600 s) ahead and must succeed (and
         * remain valid across re-enable / init), while 4702 s exceeds max_delay.
         */
        assert(!apple_pmu_rtc_validate_alarm(&rtc, 3701, &ticks));
        assert(!apple_pmu_rtc_set_alarm(&dev, &alarm) && comparator() == 3701);
        assert(!apple_pmu_rtc_alarm_enable(&dev, 1));
        assert(!apple_pmu_rtc_init_alarm(&rtc) && (map.bytes[map.ctrl] & 0x40));
        /* If NVMEM offset validation fails at the carry boundary, preserve ARM and mask. */
        offset.error = -EIO;
        assert(apple_pmu_rtc_init_alarm(&rtc) == -EIO);
        assert((map.bytes[map.ctrl] & 0x40) && !(map.bytes[map.mask] & 1));
        assert(apple_pmu_rtc_alarm_enable(&dev, 1) == -EIO);
        offset.error = 0;
        assert(!apple_pmu_rtc_alarm_enable(&dev, 0));
        assert(apple_pmu_rtc_validate_alarm(&rtc, 3702, &ticks) == -ERANGE);
        alarm.time.seconds = 4702;
        assert(apple_pmu_rtc_set_alarm(&dev, &alarm) == -ERANGE);
        /* Without fractional carry (read_time() == 1100 s), 4701 s exceeds 3600 s. */
        set_counter(100ULL << 16);
        assert(!apple_pmu_rtc_read_time(&dev, &time) && time.seconds == 1100);
        assert(apple_pmu_rtc_validate_alarm(&rtc, 3701, &ticks) == -ERANGE);
        alarm.time.seconds = 4701;
        assert(apple_pmu_rtc_set_alarm(&dev, &alarm) == -ERANGE);
        alarm.time.seconds = 4700;
        assert(!apple_pmu_rtc_set_alarm(&dev, &alarm) && comparator() == 3700);
        assert(!apple_pmu_rtc_alarm_enable(&dev, 0));
        set_counter((100ULL << 16) + 49152);
    } else {
        /* Baku and Abbey: as far as the 32-bit comparator reaches outside the sentinel windows. */
        const s64 modern_off = 1773764409LL; /* 2026-03-17T15:00:09Z */
        const u32 below_wall_cmp = (u32)(APPLE_PMU_RTC_WALL_SENTINEL_MIN - 1000 - 1);
        assert(!apple_pmu_rtc_validate_alarm(&rtc, 3701, &ticks));
        assert(!apple_pmu_rtc_validate_alarm(&rtc, below_wall_cmp, &ticks));
        assert(apple_pmu_rtc_validate_alarm(&rtc, below_wall_cmp + 1, &ticks) == -ERANGE);
        assert(apple_pmu_rtc_validate_alarm(&rtc, APPLE_PMU_RTC_SENTINEL_MIN, &ticks) == -ERANGE);
        assert(apple_pmu_rtc_validate_alarm(&rtc, U32_MAX, &ticks) == -ERANGE);
        assert(!apple_pmu_rtc_set_alarm(&dev, &alarm) && comparator() == 3701);
        alarm.time.seconds = 86400 * 7 + 1000;
        assert(!apple_pmu_rtc_set_alarm(&dev, &alarm) && comparator() == 86400 * 7);
        alarm.time.seconds = APPLE_PMU_RTC_WALL_SENTINEL_MIN - 1;
        assert(!apple_pmu_rtc_set_alarm(&dev, &alarm) && comparator() == below_wall_cmp);
        alarm.time.seconds = APPLE_PMU_RTC_WALL_SENTINEL_MIN;
        assert(apple_pmu_rtc_set_alarm(&dev, &alarm) == -ERANGE);
        /* With a modern offset, raw comparators up to SENTINEL_MIN - 1 lie past the wall window. */
        set_wall_offset(modern_off);
        assert(!apple_pmu_rtc_offset(&rtc, &ticks));
        assert(!apple_pmu_rtc_validate_alarm(&rtc, APPLE_PMU_RTC_SENTINEL_MIN - 1, &ticks));
        assert(apple_pmu_rtc_validate_alarm(&rtc, APPLE_PMU_RTC_SENTINEL_MIN, &ticks) == -ERANGE);
        assert(apple_pmu_rtc_validate_alarm(&rtc, U32_MAX, &ticks) == -ERANGE);
        alarm.time.seconds = modern_off + (s64)(APPLE_PMU_RTC_SENTINEL_MIN - 1);
        assert(!apple_pmu_rtc_set_alarm(&dev, &alarm) &&
               comparator() == APPLE_PMU_RTC_SENTINEL_MIN - 1);
        alarm.time.seconds = modern_off + (s64)APPLE_PMU_RTC_SENTINEL_MIN;
        assert(apple_pmu_rtc_set_alarm(&dev, &alarm) == -ERANGE);
        alarm.time.seconds = modern_off + (s64)U32_MAX;
        assert(apple_pmu_rtc_set_alarm(&dev, &alarm) == -ERANGE);
        alarm.time.seconds = modern_off + (s64)U32_MAX + 1;
        assert(apple_pmu_rtc_set_alarm(&dev, &alarm) == -ERANGE);
        set_wall_offset(1000);
        assert(!apple_pmu_rtc_alarm_enable(&dev, 0));
    }
    /* Reject malformed offsets and propagate NVMEM errors. */
    offset.bytes = a ? 8 : 6;
    assert(apple_pmu_rtc_offset(&rtc, &ticks) == -EINVAL);
    offset.error = -EIO;
    assert(apple_pmu_rtc_read_time(&dev, &time) == -EIO);
    if (!a) {
        /* Baku sets its whole-second offset, rounding the counter to the second. */
        reset(v);
        time.seconds = 5000;
        set_counter((100ULL << 16) + 32767);
        assert(!apple_pmu_rtc_set_time(&dev, &time));
        assert(get_unaligned_le64(offset.data) == 4900);
        assert(!apple_pmu_rtc_read_time(&dev, &time) && time.seconds == 5000);
        time.seconds = 5000;
        set_counter((100ULL << 16) + 32768);
        assert(!apple_pmu_rtc_set_time(&dev, &time));
        assert(get_unaligned_le64(offset.data) == 4899);
        /* Alarms follow the new offset. */
        alarm.time.seconds = 5030;
        assert(!apple_pmu_rtc_set_alarm(&dev, &alarm) && comparator() == 131);
        assert(!apple_pmu_rtc_alarm_enable(&dev, 0));
        /* Before the counter's own time, and past what the offset may hold. */
        time.seconds = 99;
        assert(apple_pmu_rtc_set_time(&dev, &time) == -ERANGE);
        time.seconds = RTC_TIMESTAMP_END_9999;
        assert(apple_pmu_rtc_set_time(&dev, &time) == -ERANGE);
        assert(get_unaligned_le64(offset.data) == 4899);
        time.seconds = 5000;
        offset.write_error = -EIO;
        assert(apple_pmu_rtc_set_time(&dev, &time) == -EIO);
        offset.write_error = 0;
        map.ops = 0; map.fail = 1;
        assert(apple_pmu_rtc_set_time(&dev, &time) == -EIO);
        assert(get_unaligned_le64(offset.data) == 4899);
    }
    reset(v);
    set_offset(-32768);
    if (a) {
        assert(!apple_pmu_rtc_offset(&rtc, &ticks) && ticks == -65536);
        assert(!apple_pmu_rtc_read_time(&dev, &time) && time.seconds == 99);
        alarm.time.seconds = 129;
        assert(!apple_pmu_rtc_set_alarm(&dev, &alarm) && comparator() == 130);
    } else assert(apple_pmu_rtc_offset(&rtc, &ticks) == -ERANGE);
    /* Keep a valid firmware alarm and discard a stale one at probe. */
    reset(v); alarm.time.seconds = 1130;
    assert(!apple_pmu_rtc_set_alarm(&dev, &alarm));
    map.ops = 0;
    assert(!apple_pmu_rtc_init_alarm(&rtc) && (map.bytes[map.ctrl] & 0x40));
    /* Within max_delay of the raw counter, init and enable do not need NVMEM. */
    offset.error = -EIO;
    assert(!apple_pmu_rtc_init_alarm(&rtc));
    assert((map.bytes[map.ctrl] & 0x40) && !(map.bytes[map.mask] & 1));
    assert(!apple_pmu_rtc_alarm_enable(&dev, 1));
    assert((map.bytes[map.ctrl] & 0x40) && !(map.bytes[map.mask] & 1));
    offset.error = 0;
    set_counter(131ULL << 16); assert(fire_alarm(&map));
    assert(!apple_pmu_rtc_init_alarm(&rtc));
    assert(!(map.bytes[map.ctrl] & 0x40) && !(map.bytes[map.event] & map.bit));
    assert(map.bytes[map.mask] & 1);
    /* Valid > 3600 s alarms on Baku and Abbey are preserved across probe/reprobe. */
    if (v == BAKU || v == ABBEY) {
        struct rtc_wkalrm long_alarm = { .enabled = true };
        const s64 modern_off = 1773764409LL;
        u32 below_wall_sentinel = (u32)(APPLE_PMU_RTC_WALL_SENTINEL_MIN - 1000 - 1);
        u32 above_wall_sentinel = (u32)(APPLE_PMU_RTC_WALL_SENTINEL_MAX + 1 - modern_off);
        u32 below_sentinel = APPLE_PMU_RTC_SENTINEL_MIN - 1;
        reset(v);
        long_alarm.time.seconds = 1100 + 7200;
        assert(!apple_pmu_rtc_set_alarm(&dev, &long_alarm));
        assert(!apple_pmu_rtc_init_alarm(&rtc));
        assert((map.bytes[map.ctrl] & 0x40) && !(map.bytes[map.mask] & 1));
        assert(!apple_pmu_rtc_read_alarm(&dev, &readback));
        assert(readback.enabled && readback.time.seconds == 1100 + 7200);
        long_alarm.time.seconds = 1100 + 86400 * 7;
        assert(!apple_pmu_rtc_set_alarm(&dev, &long_alarm));
        assert(!apple_pmu_rtc_init_alarm(&rtc));
        assert((map.bytes[map.ctrl] & 0x40) && !(map.bytes[map.mask] & 1));
        /* Just below the wall-clock sentinel window is still preserved. */
        reset(v);
        map.bytes[map.ctrl] |= 0x40;
        map.bytes[map.mask] = 0;
        memcpy(map.bytes + map.compare, &below_wall_sentinel, 4);
        assert(!apple_pmu_rtc_init_alarm(&rtc));
        assert((map.bytes[map.ctrl] & 0x40) && !(map.bytes[map.mask] & 1));
        /* Just above the wall-clock window and below the raw-comparator window are preserved. */
        reset(v);
        set_wall_offset(modern_off);
        map.bytes[map.ctrl] |= 0x40;
        map.bytes[map.mask] = 0;
        memcpy(map.bytes + map.compare, &above_wall_sentinel, 4);
        assert(!apple_pmu_rtc_init_alarm(&rtc));
        assert((map.bytes[map.ctrl] & 0x40) && !(map.bytes[map.mask] & 1));
        memcpy(map.bytes + map.compare, &below_sentinel, 4);
        assert(!apple_pmu_rtc_init_alarm(&rtc));
        assert((map.bytes[map.ctrl] & 0x40) && !(map.bytes[map.mask] & 1));
    } else {
        /* Shorter-limit PMUs still disarm pending alarms beyond 3600 s at probe. */
        u32 far_cmp = 100 + 7200;
        reset(v);
        map.bytes[map.ctrl] |= 0x40;
        map.bytes[map.mask] = 0;
        memcpy(map.bytes + map.compare, &far_cmp, 4);
        assert(!apple_pmu_rtc_init_alarm(&rtc));
        assert(!(map.bytes[map.ctrl] & 0x40) && (map.bytes[map.mask] & 1));
    }
    /* Firmware sentinels near end of 32-bit time are disarmed even when max_delay == U32_MAX. */
    {
        static const u32 sentinels[] = { U32_MAX, U32_MAX - 1, APPLE_PMU_RTC_SENTINEL_MIN };
        static const s64 test_offsets[] = { 1000LL, 1773764409LL };
        for (size_t o = 0; o < sizeof(test_offsets) / sizeof(test_offsets[0]); ++o) {
            for (size_t s = 0; s < sizeof(sentinels) / sizeof(sentinels[0]); ++s) {
                reset(v);
                set_wall_offset(test_offsets[o]);
                map.bytes[map.ctrl] |= 0x40;
                map.bytes[map.event] |= map.bit;
                map.bytes[map.mask] = 0;
                memcpy(map.bytes + map.compare, &sentinels[s], 4);
                assert(comparator() == sentinels[s]);
                assert(!apple_pmu_rtc_init_alarm(&rtc));
                assert(!(map.bytes[map.ctrl] & 0x40) && !(map.bytes[map.event] & map.bit));
                assert(map.bytes[map.mask] & 1);
            }
        }
        /* I/O error reading the counter during sentinel check propagates without disarming. */
        reset(v);
        map.bytes[map.ctrl] |= 0x40;
        map.bytes[map.mask] = 0;
        memcpy(map.bytes + map.compare, &sentinels[0], 4);
        map.ops = 0;
        map.fail = 4;
        assert(apple_pmu_rtc_init_alarm(&rtc) == -EIO);
        assert((map.bytes[map.ctrl] & 0x40) && !(map.bytes[map.mask] & 1));
        /* Firmware sentinels cannot be armed via alarm_enable() either. */
        for (size_t o = 0; o < sizeof(test_offsets) / sizeof(test_offsets[0]); ++o) {
            reset(v);
            set_wall_offset(test_offsets[o]);
            memcpy(map.bytes + map.compare, &sentinels[0], 4);
            assert(apple_pmu_rtc_alarm_enable(&dev, 1) == -ERANGE);
            assert(!(map.bytes[map.ctrl] & 0x40));
        }
        /* Wall-clock sentinels (e.g. J700 2^32 - 86400 = 0xfffeae80 at modern offset). */
        {
            const s64 j700_off = 1773764409LL; /* 0x69b97f39: 2026-03-17T15:00:09Z */
            const u64 j700_cnt = (23487049ULL << 16) + 0x7d6c;
            const u32 j700_cmp = 0x96452f47U; /* offset + cmp = 0xfffeae80 = 2^32 - 86400 */
            static const s64 wall_sentinels[] = {
                APPLE_PMU_RTC_WALL_SENTINEL_MIN,
                (s64)U32_MAX + 1 - 86400, /* 0xfffeae80, 2106-02-06 06:28:16 UTC */
                (s64)U32_MAX,
                (s64)U32_MAX + 1,
                APPLE_PMU_RTC_WALL_SENTINEL_MAX,
            };
            struct rtc_wkalrm wall_alarm = { .enabled = true };

            /* Exact observed J700 boot state: probe disarms, enable/set reject, -EIO preserves. */
            reset(v);
            set_wall_offset(j700_off);
            set_counter(j700_cnt);
            map.bytes[map.ctrl] |= 0x40;
            map.bytes[map.event] |= map.bit;
            map.bytes[map.mask] = 0;
            memcpy(map.bytes + map.compare, &j700_cmp, 4);
            if (v == BAKU || v == ABBEY) {
                offset.error = -EIO;
                assert(apple_pmu_rtc_init_alarm(&rtc) == -EIO);
                assert((map.bytes[map.ctrl] & 0x40) && !(map.bytes[map.mask] & 1));
                assert(apple_pmu_rtc_alarm_enable(&dev, 1) == -EIO);
                offset.error = 0;
            }
            assert(!apple_pmu_rtc_init_alarm(&rtc));
            assert(!(map.bytes[map.ctrl] & 0x40) && !(map.bytes[map.event] & map.bit));
            assert(map.bytes[map.mask] & 1);
            assert(apple_pmu_rtc_alarm_enable(&dev, 1) == -ERANGE);
            assert(!(map.bytes[map.ctrl] & 0x40));
            wall_alarm.time.seconds = j700_off + (s64)j700_cmp;
            assert(apple_pmu_rtc_set_alarm(&dev, &wall_alarm) == -ERANGE);
            assert(!(map.bytes[map.ctrl] & 0x40));

            /* Every point in [WALL_SENTINEL_MIN, WALL_SENTINEL_MAX] is rejected and disarmed. */
            for (size_t s = 0; s < sizeof(wall_sentinels) / sizeof(wall_sentinels[0]); ++s) {
                u32 cmp = (u32)(wall_sentinels[s] - j700_off);
                reset(v);
                set_wall_offset(j700_off);
                set_counter(j700_cnt);
                map.bytes[map.ctrl] |= 0x40;
                map.bytes[map.event] |= map.bit;
                map.bytes[map.mask] = 0;
                memcpy(map.bytes + map.compare, &cmp, 4);
                assert(!apple_pmu_rtc_init_alarm(&rtc));
                assert(!(map.bytes[map.ctrl] & 0x40) && !(map.bytes[map.event] & map.bit));
                assert(map.bytes[map.mask] & 1);
                assert(apple_pmu_rtc_alarm_enable(&dev, 1) == -ERANGE);
                wall_alarm.time.seconds = wall_sentinels[s];
                assert(apple_pmu_rtc_set_alarm(&dev, &wall_alarm) == -ERANGE);
            }

            /* Near-term alarm landing on 2^32 - 86400 in 2106: <= 3600 s and carry boundary. */
            reset(v);
            set_wall_offset(j700_off);
            set_counter(((u64)j700_cmp - APPLE_PMU_RTC_MAX_DELAY) << 16);
            wall_alarm.time.seconds = j700_off + (s64)j700_cmp;
            assert(!apple_pmu_rtc_set_alarm(&dev, &wall_alarm));
            assert(comparator() == j700_cmp);
            map.ops = 0;
            offset.error = -EIO;
            assert(!apple_pmu_rtc_init_alarm(&rtc));
            assert(map.ops == 4);
            assert((map.bytes[map.ctrl] & 0x40) && !(map.bytes[map.mask] & 1));
            offset.error = 0;

            reset(v);
            set_wall_offset(j700_off);
            set_counter(((u64)j700_cmp - APPLE_PMU_RTC_MAX_DELAY - 1) << 16);
            assert(apple_pmu_rtc_set_alarm(&dev, &wall_alarm) == -ERANGE);
            map.bytes[map.ctrl] |= 0x40;
            map.bytes[map.mask] = 0;
            memcpy(map.bytes + map.compare, &j700_cmp, 4);
            assert(!apple_pmu_rtc_init_alarm(&rtc));
            assert(!(map.bytes[map.ctrl] & 0x40) && (map.bytes[map.mask] & 1));

            reset(v);
            set_wall_offset(j700_off);
            set_counter((((u64)j700_cmp - APPLE_PMU_RTC_MAX_DELAY - 1) << 16) + 49152);
            if (a) {
                assert(!apple_pmu_rtc_set_alarm(&dev, &wall_alarm));
                assert(comparator() == j700_cmp);
                assert(!apple_pmu_rtc_init_alarm(&rtc));
                assert((map.bytes[map.ctrl] & 0x40) && !(map.bytes[map.mask] & 1));
                offset.error = -EIO;
                assert(apple_pmu_rtc_init_alarm(&rtc) == -EIO);
                assert((map.bytes[map.ctrl] & 0x40) && !(map.bytes[map.mask] & 1));
                offset.error = 0;
            } else {
                assert(apple_pmu_rtc_set_alarm(&dev, &wall_alarm) == -ERANGE);
                map.bytes[map.ctrl] |= 0x40;
                map.bytes[map.mask] = 0;
                memcpy(map.bytes + map.compare, &j700_cmp, 4);
                assert(!apple_pmu_rtc_init_alarm(&rtc));
                assert(!(map.bytes[map.ctrl] & 0x40) && (map.bytes[map.mask] & 1));
            }
        }
        /* Near 32-bit rollover: setter and probe enforce the exact same sentinel boundary. */
        {
            struct rtc_wkalrm edge_alarm = { .enabled = true };
            u32 max_cmp = U32_MAX;
            /*
             * counter = U32_MAX - 3601, +3601 s lands on U32_MAX (inside sentinel window):
             * without fractional carry, set_alarm() must reject it with -ERANGE instead of
             * arming an alarm that init_alarm() would disarm.
             */
            reset(v);
            set_counter(((u64)U32_MAX - APPLE_PMU_RTC_MAX_DELAY - 1) << 16);
            edge_alarm.time.seconds = 1000 + (s64)U32_MAX;
            assert(apple_pmu_rtc_set_alarm(&dev, &edge_alarm) == -ERANGE);
            assert(!(map.bytes[map.ctrl] & 0x40));
            /* Same +3601 s delay from U32_MAX - 7202 lands below sentinel window on Baku/Abbey. */
            if (v == BAKU || v == ABBEY) {
                const s64 modern_off = 1773764409LL;
                reset(v);
                set_wall_offset(modern_off);
                set_counter(((u64)U32_MAX - 2 * APPLE_PMU_RTC_MAX_DELAY - 2) << 16);
                edge_alarm.time.seconds = modern_off + (s64)(APPLE_PMU_RTC_SENTINEL_MIN - 1);
                assert(!apple_pmu_rtc_set_alarm(&dev, &edge_alarm));
                assert(comparator() == APPLE_PMU_RTC_SENTINEL_MIN - 1);
                assert(!apple_pmu_rtc_init_alarm(&rtc));
                assert((map.bytes[map.ctrl] & 0x40) && !(map.bytes[map.mask] & 1));
            }
            /* delta == 3600: set_alarm() accepts and init_alarm() preserves in 4 SPMI ops. */
            reset(v);
            set_counter(((u64)U32_MAX - APPLE_PMU_RTC_MAX_DELAY) << 16);
            edge_alarm.time.seconds = 1000 + (s64)U32_MAX;
            assert(!apple_pmu_rtc_set_alarm(&dev, &edge_alarm));
            assert(comparator() == U32_MAX);
            map.ops = 0;
            assert(!apple_pmu_rtc_init_alarm(&rtc));
            assert(map.ops == 4);
            assert((map.bytes[map.ctrl] & 0x40) && !(map.bytes[map.mask] & 1));
            /* delta == 3601 without fractional carry: disarmed on all PMUs. */
            reset(v);
            set_counter(((u64)U32_MAX - APPLE_PMU_RTC_MAX_DELAY - 1) << 16);
            map.bytes[map.ctrl] |= 0x40;
            map.bytes[map.mask] = 0;
            memcpy(map.bytes + map.compare, &max_cmp, 4);
            assert(!apple_pmu_rtc_init_alarm(&rtc));
            assert(!(map.bytes[map.ctrl] & 0x40) && (map.bytes[map.mask] & 1));
            /* delta == 3601 with fractional carry: set_alarm() and init_alarm() agree. */
            reset(v);
            set_counter((((u64)U32_MAX - APPLE_PMU_RTC_MAX_DELAY - 1) << 16) + 49152);
            edge_alarm.time.seconds = 1000 + (s64)U32_MAX;
            if (a) {
                assert(!apple_pmu_rtc_set_alarm(&dev, &edge_alarm));
                assert(comparator() == U32_MAX);
                assert(!apple_pmu_rtc_init_alarm(&rtc));
                assert((map.bytes[map.ctrl] & 0x40) && !(map.bytes[map.mask] & 1));
                /* NVMEM -EIO at that carry boundary propagates without disarming. */
                offset.error = -EIO;
                assert(apple_pmu_rtc_init_alarm(&rtc) == -EIO);
                assert((map.bytes[map.ctrl] & 0x40) && !(map.bytes[map.mask] & 1));
                offset.error = 0;
            } else {
                assert(apple_pmu_rtc_set_alarm(&dev, &edge_alarm) == -ERANGE);
                map.bytes[map.ctrl] |= 0x40;
                map.bytes[map.mask] = 0;
                memcpy(map.bytes + map.compare, &max_cmp, 4);
                assert(!apple_pmu_rtc_init_alarm(&rtc));
                assert(!(map.bytes[map.ctrl] & 0x40) && (map.bytes[map.mask] & 1));
            }
        }
        /* Near rollover: short future preserved; cmp == now and cmp < now disarmed. */
        {
            u32 near_future = U32_MAX - 50;
            u32 near_now = U32_MAX - 100;
            u32 near_past = U32_MAX - 200;
            reset(v);
            set_counter(((u64)U32_MAX - 100) << 16);
            map.bytes[map.ctrl] |= 0x40;
            map.bytes[map.mask] = 0;
            memcpy(map.bytes + map.compare, &near_future, 4);
            assert(!apple_pmu_rtc_init_alarm(&rtc));
            assert((map.bytes[map.ctrl] & 0x40) && !(map.bytes[map.mask] & 1));
            memcpy(map.bytes + map.compare, &near_now, 4);
            assert(!apple_pmu_rtc_init_alarm(&rtc));
            assert(!(map.bytes[map.ctrl] & 0x40) && (map.bytes[map.mask] & 1));
            reset(v);
            set_counter(((u64)U32_MAX - 100) << 16);
            map.bytes[map.ctrl] |= 0x40;
            map.bytes[map.mask] = 0;
            memcpy(map.bytes + map.compare, &near_past, 4);
            assert(!apple_pmu_rtc_init_alarm(&rtc));
            assert(!(map.bytes[map.ctrl] & 0x40) && (map.bytes[map.mask] & 1));
        }
    }
    /* Every failed transaction is reported; later enables fail after IRQ I/O failure. */
    reset(v); assert(!apple_pmu_rtc_set_alarm(&dev, &alarm));
    int count = map.ops;
    for (int fail = 1; fail <= count; ++fail) {
        reset(v); map.fail = fail;
        assert(apple_pmu_rtc_set_alarm(&dev, &alarm) == -EIO);
    }
    reset(v); map.bytes[map.event] |= map.bit;
    assert(apple_pmu_rtc_interrupt(7, &dev) == IRQ_HANDLED);
    count = map.ops;
    for (int fail = 1; fail <= count; ++fail) {
        reset(v); map.bytes[map.event] |= map.bit; map.fail = fail;
        assert(apple_pmu_rtc_interrupt(7, &dev) == IRQ_HANDLED);
        assert(rtc.io_failed && disabled == 1 && dev.wake_events == 1);
        assert(clock_model.events == 0);
        assert(apple_pmu_rtc_alarm_enable(&dev, 1) == -EIO);
        assert(apple_pmu_rtc_set_alarm(&dev, &alarm) == -EIO);
        assert(apple_pmu_rtc_prepare(&dev) == -EBUSY);
    }
    reset(v); assert(!apple_pmu_rtc_prepare(&dev));
    pm_suspend_target_state = 2;
    assert(apple_pmu_rtc_prepare(&dev) == -EBUSY);
    /* A firmware-driven suspend programs the wake itself. */
    firmware_suspend = true;
    assert(!apple_pmu_rtc_prepare(&dev));
    firmware_suspend = false;
    /* Hibernation has no suspend target: a cold boot wakes it. */
    pm_suspend_target_state = PM_SUSPEND_ON;
    assert(!apple_pmu_rtc_prepare(&dev));
    pm_suspend_target_state = PM_SUSPEND_TO_IDLE;
}
int main(void) {
    run_variant(BAKU); run_variant(ABBEY); run_variant(STOWE); run_variant(SERA);
    run_variant(MAVERICK);
    puts("PMU RTC: Baku, Abbey, Stowe, Sera and Maverick arithmetic, W1C transactions, Baku clock setting and fault injection passed");
    return 0;
}
'''


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path)
    parser.add_argument('--mutation', choices=MUTATIONS)
    args = parser.parse_args()
    source = (ROOT / 'drivers/rtc/rtc-apple-pmu.c').read_text()
    code = source[source.index('#define APPLE_PMU_RTC_ARM'):
                  source.index('static const struct rtc_class_ops')]
    code += source[source.index('static int apple_pmu_rtc_prepare('):
                   source.index('static const struct dev_pm_ops')]
    if args.mutation:
        old, new = MUTATIONS[args.mutation]
        assert old in code, f'missing mutation site: {old}'
        code = code.replace(old, new)
    with tempfile.TemporaryDirectory(prefix='pmu-rtc-') as tmp:
        out = args.out or Path(tmp)
        out.mkdir(parents=True, exist_ok=True)
        unit = out / 'pmu-rtc.c'
        binary = out / 'pmu-rtc'
        unit.write_text(PRELUDE + code + CASES)
        subprocess.run([os.environ.get('CC', 'cc'), '-std=gnu11', '-Wall', '-Wextra',
                        '-Werror', str(unit), '-o', str(binary)], check=True)
        result = subprocess.run([str(binary)])
        raise SystemExit(1 if result.returncode else 0)


if __name__ == '__main__':
    main()
