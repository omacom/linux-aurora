#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Exercise GP104 fan encoding, RPCs and lifecycle with synthetic VBIOS data."""

import argparse
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

NOUVEAU = Path(__file__).resolve().parents[2] / "drivers/gpu/drm/nouveau"
PMU = NOUVEAU / "nvkm/subdev/pmu"
HWMON = NOUVEAU / "nouveau_hwmon.c"
THERM = NOUVEAU / "nvkm/subdev/therm"

MUTATIONS = {
    "drop-link-check": (
        "if (nvkm_rd32(pmu->subdev.device, 0x000000) == ~0U)\n\t\treturn -ENODEV;",
        "",
    ),
    "drop-floor": ("gp102_fan_fraction(percent)", "gp102_fan_fraction(0)"),
    "drop-feedback-age": ("time_after(jiffies, READ_ONCE(fan->sampled) + HZ)", "false"),
    "date-at-reply": ("WRITE_ONCE(fan->base.sampled, requested);",
                      "WRITE_ONCE(fan->base.sampled, jiffies);"),
    "hide-stale-tach": (
        "if (therm->subdev.device->pmu && therm->subdev.device->pmu->fan)\n\t\treturn 0444;",
        "",
    ),
    "ignore-duty-loss": ("if (duty >= fan->floor)", "if (true)"),
    "ignore-manual-stall": ("fan->floor > fan->stop_duty || ", ""),
    "delay-spin-check": ("if (percent > fan->stop_duty)", "if (false)"),
    "ignore-spin-stall": ("READ_ONCE(fan->spin_stalled) ||", ""),
    "ignore-pivot-stall": ("temp >= READ_ONCE(fan->pivot_temp)", "false"),
    "clear-stall-on-cool": (
        "} else if (temp >= 0) {\n\t\tfan->spin_waiting = false;",
        "} else if (temp >= 0) {\n\t\tfan->spin_waiting = false;\n\t\tWRITE_ONCE(fan->base.spin_stalled, false);",
    ),
    "ignore-feedback-regression": ("timestamp < fan->timestamp", "false"),
    "drop-fan-fb-pause-lock": (
        "nvkm_ram_fb_pause_lock(ram);\n\t\tnvkm_kmap(fan->mem);\n\t\tnvkm_wobj(",
        "nvkm_kmap(fan->mem);\n\t\tnvkm_wobj(",
    ),
    "ignore-cooler-set": (
        "ret = gp102_fan_rpc(fan, GP102_FAN_COOLER_SET, fan->cooler, 80, false);",
        "gp102_fan_rpc(fan, GP102_FAN_COOLER_SET, fan->cooler, 80, false); ret = 0;",
    ),
}


def section(path, start, end):
    text = path.read_text()
    pos = text.index(start)
    return text[pos:text.index(end, pos)]


def source(mutation):
    def include(name):
        return re.sub(r"^#include .*", "", (PMU / name).read_text(), flags=re.M)

    controller = include("gp102_fan.c")
    encoder = include("gp102_fan.h")
    # Simulate a qualified board without embedding a ROM, hashes or fan tuning.
    cooler_crc, policy_crc = re.findall(r"crc32_le\(.*?\) \^ ~0U\) != (0x\w+)", encoder)
    fixture = f"#define MOCK_COOLER_CRC {cooler_crc}\n#define MOCK_POLICY_CRC {policy_crc}\n"
    result = "\n".join([
        fixture, SHIMS,
        section(NOUVEAU / "include/nvkm/subdev/pmu.h", "struct nvkm_pmu_fan {", "struct nvkm_pmu {"),
        section(NOUVEAU / "include/nvfw/pmu.h", "struct nv_pmu_rpc_hdr {", "};") + "};",
        include("gp102_fan_priv.h"), encoder, MOCKS, controller, HWMON_MOCKS,
        section(THERM / "base.c", "bool\nnvkm_therm_fan_degraded(", "static int\nnvkm_therm_update_trip("),
        section(THERM.parent / "clk/gp100.c", "static bool\ngp100_clk_therm_fault(",
                "static int\ngp100_clk_plan_gpc_locked("),
        section(THERM / "gp100.c", "static int\ngp100_therm_fan_sense(", "static void\ngp100_therm_init("),
        TACH_MOCKS,
        section(HWMON, "static umode_t\nnouveau_fan_is_visible(", "static int\nnouveau_chip_read("),
        section(HWMON, "static int\nnouveau_fan_read(", "static int\nnouveau_in_read("),
        section(HWMON, "static int\nnouveau_pwm_read(", "static int\nnouveau_power_read("),
        section(HWMON, "static int\nnouveau_pwm_write(", "static umode_t\nnouveau_is_visible("),
        TESTS,
    ])
    if mutation:
        target, replacement = MUTATIONS[mutation]
        if result.count(target) != 1:
            raise ValueError(f"Cannot identify {mutation} target")
        result = result.replace(target, replacement)
    return result


SHIMS = r"""
#include <assert.h>
#include <errno.h>
#include <limits.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
#define __aligned(n) __attribute__((aligned(n)))
#define BIT(i) (1U << (i))
#define max(x,y) ((x) > (y) ? (x) : (y))
#define DIV_ROUND_CLOSEST(x,d) (((x) + (d) / 2) / (d))
#define DIV_ROUND_UP(x,d) (((x) + (d) - 1) / (d))
#define MSEC_PER_SEC 1000
#define container_of(p,t,m) ((t *)((char *)(p) - offsetof(t, m)))
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x,v) ((x) = (v))
#define nvkm_info(...) ((void)0)
#define nvkm_warn(...) ((void)0)
#define nvkm_error(...) ((void)0)
#define HZ 1000UL
#define time_after(a,b) ((long)((b) - (a)) < 0)
#define time_after_eq(a,b) ((long)((a) - (b)) >= 0)
#define msecs_to_jiffies(t) (t)
static unsigned long jiffies;
static void msleep(unsigned int t) { jiffies += t; }

static u16 get_unaligned_le16(const u8 *p) { return p[0] | p[1] << 8; }
static u32 get_unaligned_le24(const u8 *p) { return get_unaligned_le16(p) | p[2] << 16; }
static u32 get_unaligned_le32(const u8 *p) { return get_unaligned_le24(p) | (u32)p[3] << 24; }
static u64 get_unaligned_le64(const u8 *p)
{
	return get_unaligned_le32(p) | (u64)get_unaligned_le32(p + 4) << 32;
}
static void put_unaligned_le16(u16 v, u8 *p) { p[0] = v; p[1] = v >> 8; }
static void put_unaligned_le32(u32 v, u8 *p)
{
	put_unaligned_le16(v, p);
	put_unaligned_le16(v >> 16, p + 2);
}
static bool crc_mismatch;
static u32 crc32_le(u32 seed, const u8 *p, size_t size)
{
	assert(seed == ~0U && p && (size == 26 || size == 53));
	return ~(size == 26 ? MOCK_COOLER_CRC : MOCK_POLICY_CRC) ^ (u32)crc_mismatch;
}

struct nvkm_pmu;
struct nvkm_memory;
struct mutex { bool held; };
static void mutex_lock(struct mutex *m) { assert(!m->held); m->held = true; }
static void mutex_unlock(struct mutex *m) { assert(m->held); m->held = false; }
struct work_struct { void (*run)(struct work_struct *); };
struct delayed_work { struct work_struct work; bool pending; };
#define to_delayed_work(w) container_of(w, struct delayed_work, work)
#define INIT_DELAYED_WORK(w, fn) ((w)->work.run = (fn))
static void schedule_delayed_work(struct delayed_work *w, unsigned int delay)
{
	assert(w->work.run && !w->pending && delay);
	w->pending = true;
}
"""

MOCKS = r"""
struct nvkm_bios {
	struct { u8 major, chip, minor, micro, patch; } version;
	u8 data[256];
	u32 size;
};
struct bit_entry { u16 offset, length; u8 version; };
struct dcb_gpio_func { u8 line, log[2]; };
struct nvkm_memory { u8 bytes[0x13000]; bool mapped, dirty; };
struct nvkm_therm;
struct nvkm_ram { int dummy; };
struct nvkm_fb { struct nvkm_ram *ram; };
struct nvkm_device {
	struct nvkm_pmu *pmu;
	struct nvkm_therm *therm;
	struct nvkm_fb *fb;
	u16 chipset;
	u32 crystal;
	struct nvkm_bios *bios;
	void *gpio;
	const char *cfgopt;
	struct nvkm_memory *bar;
};
struct nvkm_pmu {
	struct { struct nvkm_device *device; } subdev;
	struct nvkm_pmu_fan *fan;
};
static struct gp102_fan fan;
static struct nvkm_pmu pmu;
static struct nvkm_bios bios;
static struct nvkm_device device;
static struct nvkm_memory mem;
static struct {
	unsigned int calls, loads, updates, policy_sets, fail_call, reply_ms;
	bool enabled, timeout, bad_task, missing_time, lost, lost_after_reply;
	u32 timestamp, rpm, pwm;
	int temp;
	u8 type;
} mock;

static int nvkm_therm_temp_get(struct nvkm_therm *therm)
{
	assert(therm == device.therm);
	return mock.temp;
}

static void cancel_delayed_work_sync(struct delayed_work *w)
{
	assert(!fan.lock.held && !fan.base.running);
	w->pending = false;
}
static bool nvkm_boolopt(const char *opt, const char *key, bool def)
{
	assert(!strcmp(key, "NvPmuFan"));
	return mock.enabled;
}
static int bit_entry(struct nvkm_bios *b, char id, struct bit_entry *entry)
{
	assert(id == 'P');
	*entry = (struct bit_entry){ .version = 2, .length = 0x60 };
	return 0;
}
static u32 nvbios_rd32(struct nvkm_bios *b, u32 off)
{
	assert(off + 4 <= b->size);
	return get_unaligned_le32(b->data + off);
}
static u8 *nvbios_pointer(struct nvkm_bios *b, u32 off)
{
	assert(off < b->size);
	return b->data + off;
}
enum { DCB_GPIO_FAN, DCB_GPIO_FAN_SENSE };
static int nvkm_gpio_find(void *gpio, int idx, int tag, int line, struct dcb_gpio_func *out)
{
	*out = (struct dcb_gpio_func){ .line = tag == DCB_GPIO_FAN ? 16 : 13, .log = {1, 0} };
	return 0;
}

static u32 nvkm_rd32(struct nvkm_device *dev, u32 addr)
{
	assert(dev == &device && addr == 0);
	return mock.lost ? ~0U : 0x134000a1;
}
static int fb_pause_depth;
static void nvkm_ram_fb_pause_lock(struct nvkm_ram *ram)
{
	(void)ram;
	assert(fb_pause_depth == 0);
	fb_pause_depth++;
}
static void nvkm_ram_fb_pause_unlock(struct nvkm_ram *ram)
{
	(void)ram;
	assert(fb_pause_depth == 1);
	fb_pause_depth--;
}
static void nvkm_kmap(struct nvkm_memory *m)
{
	assert(!mock.lost && !m->mapped && fb_pause_depth == 1);
	m->mapped = true;
}
static void nvkm_done(struct nvkm_memory *m) { assert(m->mapped); m->mapped = false; }
static void nvkm_wobj(struct nvkm_memory *m, u32 off, const u8 *src, u32 size)
{
	assert(m->mapped && off + size <= sizeof(m->bytes));
	memcpy(m->bytes + off, src, size);
	m->dirty = true;
}
static void nvkm_robj(struct nvkm_memory *m, u32 off, u8 *dst, u32 size)
{
	assert(m->mapped && off + size <= sizeof(m->bytes));
	memcpy(dst, m->bytes + off, size);
}
static void nvkm_bar_flush(struct nvkm_memory *m)
{
	assert(!m->mapped && fb_pause_depth == 1);
	m->dirty = false;
}

#define NV_PMU_UNIT_FAN 0x12
static int nvkm_pmu_rpc(struct nvkm_pmu *, u8, void *, u16);
"""

HWMON_MOCKS = r"""
enum { DRM_SWITCH_POWER_ON = 1, NVKM_THERM_ATTR_FAN_MODE, hwmon_pwm_input, hwmon_pwm_enable };
struct nvkm_therm_func { bool (*fan_degraded)(struct nvkm_therm *); };
struct nvkm_therm {
	struct { struct nvkm_device *device; } subdev;
	struct nvkm_therm_func *func;
	int (*attr_get)(struct nvkm_therm *, int);
	int (*attr_set)(struct nvkm_therm *, int, int);
	int (*fan_get)(struct nvkm_therm *);
	int (*fan_set)(struct nvkm_therm *, int);
};
struct nouveau_drm { struct nvkm_therm *therm; };
struct drm_device { int switch_power_state; struct nouveau_drm drm; };
struct device { struct drm_device dev; };
#define dev_get_drvdata(d) (&(d)->dev)
#define nouveau_drm(d) (&(d)->drm)
#define nvxx_therm(d) ((d)->therm)
static int legacy_get(struct nvkm_therm *t) { return 77; }
static int legacy_attr(struct nvkm_therm *t, int a) { return 0; }
static int legacy_set(struct nvkm_therm *t, int a, int v) { return -EINVAL; }
static bool legacy_degraded(struct nvkm_therm *t) { return false; }
"""

TACH_MOCKS = r"""
typedef unsigned short umode_t;
enum { hwmon_fan_input = 10 };
static int legacy_rpm;

static int nvkm_therm_fan_sense(struct nvkm_therm *therm)
{
	struct nvkm_pmu *owner = therm->subdev.device->pmu;

	if (owner && owner->fan)
		return gp100_therm_fan_sense(therm);
	return legacy_rpm;
}
"""

TESTS = r"""
static int nvkm_pmu_rpc(struct nvkm_pmu *owner, u8 unit, void *buf, u16 size)
{
	struct nv_pmu_rpc_hdr *hdr = buf;
	u8 *arg = (u8 *)buf + sizeof(*hdr);
	u8 *slot = mem.bytes + GP102_FAN_COOLER_GET + 16;

	assert(owner == &pmu && unit == NV_PMU_UNIT_FAN && hdr->unit_id == unit);
	assert(fan.lock.held && !mem.mapped && !mem.dirty && !fb_pause_depth && hdr->task_id == 0x1b);
	assert(size >= 20 && size <= 132);
	for (int i = 18; i < size; ++i)
		assert(!((u8 *)buf)[i]);
	mock.calls++;
	if (hdr->function == 1) {
		assert(size == 20 && arg[0] == 1 && !arg[1] && fan.loaded);
		assert(mock.calls == 3 && mock.policy_sets == 1 && !mock.loads);
		mock.loads++;
	} else if (arg[1] == 1) {
		assert(!hdr->function && size == 68 && arg[0] == 0x16 && mock.loads == 1);
		assert(slot[-16] == 1 && slot[-14] == 0x16 && slot[-8] == 1);
		memset(slot, 0, 48);
		slot[0] = mock.type;
		put_unaligned_le32(mock.timestamp, slot + 4);
		put_unaligned_le32(mock.rpm, slot + 12);
		put_unaligned_le32(mock.pwm, slot + 16);
		msleep(mock.reply_ms);
	} else if (arg[0] == 0x17) {
		assert(!hdr->function && !arg[1] && size == 132 && mock.calls == 2);
		assert(mem.bytes[GP102_FAN_POLICY_SET + 2] == 0x17);
		mock.policy_sets++;
	} else {
		assert(!hdr->function && !arg[1] && size == 100 && arg[0] == 0x16);
		assert(mem.bytes[GP102_FAN_COOLER_SET + 2] == 0x16);
		if (mock.calls != 1) {
			assert(mock.loads == 1 && mem.bytes[GP102_FAN_COOLER_SET + 6] == 2);
			mock.updates++;
		}
	}
	if (mock.calls == mock.fail_call) {
		if (mock.timeout)
			return -ETIMEDOUT;
		hdr->flcn_status = 1;
	}
	mock.lost = mock.lost_after_reply;
	hdr->task_id = mock.bad_task ? 0 : 0x0c;
	hdr->exec_time_pmu_ns = mock.missing_time ? 0 : 1;
	return 0;
}

static void fixture(void)
{
	u8 *c = bios.data + 0x84, *p = bios.data + 0xb5;

	memset(&fan, 0, sizeof(fan));
	memset(&mem, 0, sizeof(mem));
	bios = (struct nvkm_bios){
		.version = {0x86, 4, 0x60, 0, 0x73}, .size = sizeof(bios.data),
	};
	device = (struct nvkm_device){
		.bios = &bios, .gpio = &bios, .bar = &mem, .chipset = 0x134, .crystal = 27000,
	};
	pmu = (struct nvkm_pmu){ .subdev.device = &device };
	device.pmu = &pmu;
	mock = (typeof(mock)){
		.enabled = true, .timestamp = 1, .rpm = 840, .pwm = 16384, .temp = 45, .type = 2,
	};
	crc_mismatch = false;
	jiffies = 1;

	/* Synthetic P table. Use a nonzero board floor and exact quarter fractions. */
	put_unaligned_le32(0x80, bios.data + 0x58);
	put_unaligned_le32(0xb0, bios.data + 0x5c);
	memcpy(c - 4, (u8[]){0x10, 4, 26, 1}, 4);
	memcpy(p - 5, (u8[]){0x10, 5, 53, 1, 0}, 5);
	c[0] = 2;
	c[2] = 25;
	c[3] = 100;
	c[5] = 4;
	c[0x17] = 75;
	put_unaligned_le16(18000, c + 0x0b);
	put_unaligned_le16(320, c + 0x0e);
	put_unaligned_le16(3200, c + 0x10);
	put_unaligned_le16(1024, c + 0x14);
	p[0] = 1;
	put_unaligned_le16(250, p + 3);
	put_unaligned_le16(256, p + 0x0d);
	put_unaligned_le16(64, p + 0x0f);
	for (int i = 0; i < 3; ++i) {
		p[0x11 + i] = 25U << i;
		put_unaligned_le16((i + 1) * 32 * 32, p + 0x15 + 4 * i);
		put_unaligned_le16((u16[]){0, 1600, 3200}[i], p + 0x17 + 4 * i);
	}
}

static int start(void)
{
	int ret = gp102_fan_start(&fan, &pmu, &mem, 0x02525889);

	assert(!fan.lock.held && !mem.mapped);
	return ret;
}

static void test_encode(void)
{
	u8 policy[128];
	const u8 *cs = fan.cooler + 16, *ps = policy + 16;

	fixture();
	assert(!gp102_fan_config(&device, &fan, policy));
	assert(fan.stop_duty == 25 && fan.pivot_duty == 50);
	assert(fan.base.spin_temp == 37 && fan.base.pivot_temp == 64); /* 32 + 240 / 50, rounded up */
	assert(cs[0] == 2 && cs[6] && cs[7] == 4 && cs[8] == 13);
	assert(get_unaligned_le32(cs + 0x0c) == 320 && get_unaligned_le32(cs + 0x10) == 3200);
	assert(get_unaligned_le32(cs + 0x14) == 16384 && get_unaligned_le32(cs + 0x1c) == 1500);
	assert(get_unaligned_le32(cs + 0x24) == 49152 && get_unaligned_le32(cs + 0x28) == 1000000);
	assert(!cs[0x35] && !cs[0x40] && policy[12] == 1 && !ps[13]);
	assert(get_unaligned_le16(ps + 8) == 250);
	assert(get_unaligned_le32(ps + 0x28) == 64 * 256);
	assert(get_unaligned_le32(ps + 0x2c) == 32768 && get_unaligned_le32(ps + 0x30) == 1600);
	assert(get_unaligned_le32(ps + 0x34) == 512 * 256);
	assert(get_unaligned_le32(ps + 0x40) == 50 * 256);

	put_unaligned_le16(150, bios.data + 0xb5 + 3);
	assert(!gp102_fan_config(&device, &fan, policy));
	assert(fan.base.spin_temp == 40); /* 400 RPM at 150 ms */
	put_unaligned_le16(0, bios.data + 0xb5 + 3);
	assert(!start() && !mock.calls);
	fixture();
	put_unaligned_le16(239, bios.data + 0xb5 + 0x1b);
	assert(!start() && !mock.calls);
	fixture();
	crc_mismatch = true;
	assert(!start() && !mock.calls);
	crc_mismatch = false;
	put_unaligned_le16(0, bios.data + 0xb5 + 0x0d);
	assert(!start() && !mock.calls);
	fixture();
	put_unaligned_le16(32 * 32, bios.data + 0xb5 + 0x19);
	assert(!start() && !mock.calls);
	fixture();
	bios.size = 0xb5 + 52;
	assert(!start() && !mock.calls);
	fixture();
	mock.enabled = false;
	assert(!start() && !mock.calls && !pmu.fan);
}

static int control(bool mode, long value)
{
	int ret = pmu.fan->control(&pmu, mode, value);

	assert(!fan.lock.held && !mem.mapped);
	return ret;
}

static void test_lifecycle(void)
{
	u8 original[96], expected[96], policy[128];

	fixture();
	assert(!start() && mock.calls == 4 && pmu.fan == &fan.base && fan.work.pending);
	assert(!nvkm_pmu_fan_stale(pmu.fan) && !pmu.fan->manual && pmu.fan->rpm == 840);
	memcpy(original, mem.bytes + GP102_FAN_COOLER_SET, sizeof(original));
	memcpy(policy, mem.bytes + GP102_FAN_POLICY_SET, sizeof(policy));
	assert(start() == -EBUSY && mock.calls == 4);
	assert(control(false, 50) == -EBUSY);
	assert(control(true, 0) == -EINVAL && control(true, 3) == -EINVAL);
	assert(!control(true, 1) && pmu.fan->manual);
	assert(control(false, LONG_MIN) == -EINVAL && control(false, LONG_MAX) == -EINVAL);
	assert(control(false, -1) == -EINVAL && control(false, 101) == -EINVAL);
	assert(mock.calls == 4 && !pmu.fan->fault);

	/* All other bytes, including RPM settings and policy, must survive updates. */
	memcpy(expected, original, sizeof(expected));
	expected[6] = 2;
	for (int d = 100; d >= 0; --d) {
		assert(!control(false, d));
		put_unaligned_le32((max(25, d) * 65536 + 50) / 100, expected + 16 + 0x14);
		assert(!memcmp(expected, mem.bytes + GP102_FAN_COOLER_SET, sizeof(expected)));
		assert(!memcmp(policy, mem.bytes + GP102_FAN_POLICY_SET, sizeof(policy)));
		assert(!memcmp(fan.cooler, original, sizeof(original)));
	}
	assert(!control(false, 75));
	unsigned int updates = mock.updates;
	assert(!control(false, 75) && mock.updates == updates);
	assert(!control(true, 2) && !pmu.fan->manual);
	assert(!memcmp(expected, mem.bytes + GP102_FAN_COOLER_SET, sizeof(expected)));
	assert(mock.loads == 1 && mock.policy_sets == 1);

	unsigned int before = mock.calls;
	pmu.fan->stop(pmu.fan);
	gp102_fan_stop(&fan);
	assert(!fan.work.pending && nvkm_pmu_fan_stale(pmu.fan));
	assert(control(true, 1) == -EIO);
	fan.work.work.run(&fan.work.work);
	assert(!fan.work.pending && start() == -EBUSY && mock.calls == before);
	/* A fresh RTOS instance releases the one-shot LOAD latch. */
	fan.loaded = false;
	mock.calls = mock.loads = mock.policy_sets = 0;
	assert(!start() && mock.loads == 1 && !pmu.fan->manual);
	gp102_fan_stop(&fan);
}

static void poll_once(void)
{
	assert(fan.work.pending);
	fan.work.pending = false;
	fan.work.work.run(&fan.work.work);
}

static void test_delayed_feedback(void)
{
	unsigned long sampled;

	fixture();
	jiffies = ULONG_MAX - 900;
	assert(!start());
	jiffies += 50;
	mock.timestamp++;
	mock.reply_ms = 600;
	poll_once();
	assert(!pmu.fan->fault);
	jiffies += HZ - mock.reply_ms;
	assert(!nvkm_pmu_fan_stale(pmu.fan));
	jiffies++;
	assert(nvkm_pmu_fan_stale(pmu.fan) && control(true, 1) == -EIO);

	/* A timely new query can recover after a delayed worker. */
	mock.timestamp++;
	mock.reply_ms = 0;
	poll_once();
	assert(!nvkm_pmu_fan_stale(pmu.fan));
	sampled = pmu.fan->sampled;

	/* A newer PMU timestamp cannot redeem an expired reply. */
	mock.timestamp++;
	mock.reply_ms = 1001;
	poll_once();
	assert(nvkm_pmu_fan_stale(pmu.fan) && pmu.fan->sampled == sampled);
	assert(!pmu.fan->fault && fan.work.pending);
	mock.reply_ms = 0;
	mock.timestamp++;
	poll_once();
	assert(!nvkm_pmu_fan_stale(pmu.fan));

	/* Repeating a discarded sample must not make it fresh. */
	mock.timestamp++;
	mock.reply_ms = 1001;
	poll_once();
	mock.reply_ms = 0;
	poll_once();
	assert(pmu.fan->fault && !fan.work.pending);
	gp102_fan_stop(&fan);

	fixture();
	mock.reply_ms = 1001;
	assert(start() == -ETIMEDOUT && !pmu.fan && !fan.work.pending);
}

static void test_feedback(void)
{
	fixture();
	assert(!start());
	jiffies += 100;
	mock.timestamp++;
	mock.rpm = 1777;
	poll_once();
	assert(pmu.fan->rpm == 1777 && pmu.fan->sampled == jiffies);
	/* A duplicate PMU timestamp must not refresh the age or the RPM. */
	mock.rpm = 1;
	jiffies += HZ;
	poll_once();
	assert(!pmu.fan->fault && pmu.fan->rpm == 1777);
	jiffies++;
	assert(control(true, 1) == -EIO);
	poll_once();
	assert(pmu.fan->fault && !fan.work.pending);
	gp102_fan_stop(&fan);

	fixture();
	mock.timestamp = 17;
	assert(!start());
	mock.timestamp--;
	poll_once();
	assert(pmu.fan->fault && !fan.work.pending);
	gp102_fan_stop(&fan);

	for (int i = 0; i < 7; ++i) {
		fixture();
		assert(!start());
		mock.timestamp++;
		switch (i) {
		case 0: mock.timestamp = 0; break;
		case 1: mock.rpm = UINT_MAX; break;
		case 2: mock.pwm = BIT(16) + 1; break;
		case 3: mock.type = 1; break;
		case 4: mock.bad_task = true; break;
		case 5: mock.missing_time = true; break;
		case 6: mock.fail_call = mock.calls + 1; break;
		}
		poll_once();
		assert(pmu.fan->fault && !fan.work.pending && control(true, 1) == -EIO);
		gp102_fan_stop(&fan);
	}
}

static void test_tach_registration(void)
{
	struct nvkm_therm therm = { .subdev.device = &device, .attr_get = legacy_attr };
	struct device hw = { .dev = { DRM_SWITCH_POWER_ON, { .therm = &therm } } };
	long rpm = -1;

	fixture();
	legacy_rpm = -ENODEV;
	assert(!nouveau_fan_is_visible(&hw.dev, hwmon_fan_input, 0));
	device.pmu = NULL;
	assert(!nouveau_fan_is_visible(&hw.dev, hwmon_fan_input, 0));
	legacy_rpm = 0;
	assert(nouveau_fan_is_visible(&hw.dev, hwmon_fan_input, 0) == 0444);
	device.pmu = &pmu;

	/* Registration can run after the first reading expires. */
	assert(!start());
	jiffies += HZ + 1;
	assert(nouveau_fan_is_visible(&hw.dev, hwmon_fan_input, 0) == 0444);
	assert(!nouveau_fan_is_visible(&hw.dev, hwmon_pwm_input, 0));
	assert(nouveau_fan_read(&hw, hwmon_fan_input, 0, &rpm) == -EIO && rpm == -1);
	mock.timestamp++;
	poll_once();
	assert(!nouveau_fan_read(&hw, hwmon_fan_input, 0, &rpm) && rpm == mock.rpm);
	gp102_fan_stop(&fan);
	assert(nouveau_fan_read(&hw, hwmon_fan_input, 0, &rpm) == -EIO);
}

static void test_hwmon(void)
{
	struct nvkm_therm_func func = { .fan_degraded = legacy_degraded };
	struct nvkm_therm therm = {
		.subdev.device = &device, .func = &func, .fan_get = legacy_get,
		.attr_get = legacy_attr, .attr_set = legacy_set,
	};
	struct device hw = { .dev = { DRM_SWITCH_POWER_ON, { &therm } } };
	long val = -1;

	fixture();
	device.therm = &therm;
	assert(!nouveau_pwm_read(&hw, hwmon_pwm_input, 0, &val) && val == 77);
	/* Shift the synthetic RPM curve by 12 C. Keep its 50 RPM/C slope. */
	for (int i = 0; i < 3; i++)
		put_unaligned_le16((44 + 32 * i) * 32, bios.data + 0xb5 + 0x15 + i * 4);
	assert(!start());
	assert(pmu.fan->spin_temp == 49 && pmu.fan->pivot_temp == 76);
	assert(!nouveau_pwm_read(&hw, hwmon_pwm_enable, 0, &val) && val == 2);
	assert(!nouveau_pwm_read(&hw, hwmon_pwm_input, 0, &val) && val == 25);
	assert(gp100_therm_fan_sense(&therm) == 840);
	hw.dev.switch_power_state = 0;
	assert(nouveau_pwm_read(&hw, hwmon_pwm_input, 0, &val) == -EIO);
	assert(nouveau_pwm_write(&hw, hwmon_pwm_enable, 0, 1) == -EIO);
	hw.dev.switch_power_state = DRM_SWITCH_POWER_ON;
	assert(!nouveau_pwm_write(&hw, hwmon_pwm_enable, 0, 1));
	assert(!nouveau_pwm_write(&hw, hwmon_pwm_input, 0, 65));
	assert(!nouveau_pwm_read(&hw, hwmon_pwm_enable, 0, &val) && val == 1);
	mock.timestamp++;
	poll_once();
	assert(fan.below_floor && !pmu.fan->fault);
	mock.pwm = 42579; /* 64.97 percent */
	mock.timestamp++;
	jiffies += HZ;
	poll_once();
	assert(!fan.below_floor && !pmu.fan->fault);
	assert(!nouveau_pwm_read(&hw, hwmon_pwm_input, 0, &val) && val == 65);
	assert(!nouveau_pwm_write(&hw, hwmon_pwm_enable, 0, 2));
	mock.pwm = 23593; /* 36% in automatic, below the running pivot */
	mock.timestamp++;
	mock.rpm = 0;
	mock.temp = 48;
	poll_once();
	assert(gp100_therm_fan_sense(&therm) == 0 && !gp100_clk_therm_fault(&therm, 48, 83));
	/* Below pivot_temp, zero RPM gets a bounded spin-up window. */
	assert(!gp100_clk_therm_fault(&therm, 49, 83));
	assert(gp100_clk_therm_fault(&therm, 76, 83)); /* pivot_temp fails immediately */
	assert(gp100_clk_therm_fault(&therm, -ENODEV, 83));
	/* Cold-start warm-up crosses spin_temp: grace absorbs spin-up < 4 s, then latches stall. */
	mock.temp = 55;
	mock.timestamp++;
	poll_once();
	assert(fan.spin_waiting && !pmu.fan->spin_stalled && !gp100_clk_therm_fault(&therm, 55, 83));
	/* Sensor error during spin-up must not reset the timer. */
	mock.temp = -ENODEV;
	mock.timestamp++;
	jiffies += 2 * HZ;
	poll_once();
	assert(fan.spin_waiting && !pmu.fan->spin_stalled);
	/* Reaching 4 s continuous zero RPM at >= spin_temp latches stall. */
	mock.temp = 55;
	mock.timestamp++;
	jiffies += 2 * HZ;
	poll_once();
	assert(pmu.fan->spin_stalled && gp100_clk_therm_fault(&therm, 55, 83));
	/* Cooling below spin_temp keeps stall latched (prevents sawtooth) until rpm > 0. */
	mock.temp = 48;
	mock.timestamp++;
	jiffies += HZ / 5;
	poll_once();
	assert(pmu.fan->spin_stalled && gp100_clk_therm_fault(&therm, 48, 83));
	/* Observed rotation clears the latched stall cleanly. */
	mock.rpm = 600;
	mock.timestamp++;
	jiffies += HZ / 5;
	poll_once();
	assert(!pmu.fan->spin_stalled && !fan.spin_waiting && !gp100_clk_therm_fault(&therm, 48, 83));
	/* Return to cool zero-RPM idle for commanded-floor checks below. */
	mock.rpm = 0;
	mock.temp = 48;
	mock.timestamp++;
	jiffies += HZ / 5;
	poll_once();
	assert(!gp100_clk_therm_fault(&therm, 48, 83));
	assert(!control(true, 1));
	for (int i = 0; i <= 10; i++) {
		/* Automatic stop floor, above it, then above the running pivot. */
		assert(!control(false, i < 2 ? 25 + i : 85));
		assert(gp100_clk_therm_fault(&therm, 48, 83) == (i != 0));
		mock.pwm = i < 2 ? 23593 : 55706;
		mock.timestamp++;
		jiffies += HZ / 5;
		poll_once();
		assert(!pmu.fan->fault && !pmu.fan->rpm);
		assert(gp100_clk_therm_fault(&therm, 76, 83));
		assert(gp100_clk_therm_fault(&therm, 48, 83) == (i != 0));
	}
	assert(!control(true, 2));
	mock.timestamp++;
	poll_once();
	assert(gp100_clk_therm_fault(&therm, 48, 83));
	mock.rpm = 840;
	mock.timestamp++;
	poll_once();
	assert(!gp100_clk_therm_fault(&therm, 60, 83));
	jiffies += HZ + 1;
	assert(nouveau_pwm_read(&hw, hwmon_pwm_enable, 0, &val) == -EIO);
	assert(nouveau_pwm_read(&hw, hwmon_pwm_input, 0, &val) == -EIO);
	assert(gp100_therm_fan_sense(&therm) == -EIO && gp100_clk_therm_fault(&therm, 48, 83));
	gp102_fan_stop(&fan);

	/* Jiffies wraparound across ULONG_MAX during the 4 s spin-up grace window. */
	fixture();
	device.therm = &therm;
	jiffies = ULONG_MAX - 2 * HZ;
	assert(!start());
	mock.rpm = 0;
	mock.temp = 55;
	mock.timestamp++;
	poll_once();
	assert(fan.spin_waiting && !pmu.fan->spin_stalled);
	jiffies += 3 * HZ; /* wraps past 0, still < 4 s */
	mock.timestamp++;
	poll_once();
	assert(fan.spin_waiting && !pmu.fan->spin_stalled);
	jiffies += HZ; /* exactly 4 s across wrap */
	mock.timestamp++;
	poll_once();
	assert(pmu.fan->spin_stalled && gp100_clk_therm_fault(&therm, 55, 83));
	gp102_fan_stop(&fan);

	/* The controller acknowledges each write but duty stays at 25%. */
	fixture();
	device.therm = &therm;
	jiffies = ULONG_MAX - 900;
	assert(!start() && !control(true, 1) && !control(false, 85));
	for (int i = 0; i <= 5; i++) {
		assert(!control(false, 85 + (i & 1)));
		mock.timestamp++;
		poll_once();
		assert(gp100_clk_therm_fault(&therm, 48, 83) == (i == 5));
		jiffies += HZ / 5;
	}
	assert(pmu.fan->fault && !fan.work.pending);
	assert(nouveau_pwm_read(&hw, hwmon_pwm_input, 0, &val) == -EIO);
	assert(nouveau_pwm_read(&hw, hwmon_pwm_enable, 0, &val) == -EIO);
	assert(gp100_therm_fan_sense(&therm) == -EIO);
	gp102_fan_stop(&fan);
}

static void test_failures(void)
{
	for (int i = 0; i < 2; ++i) {
		fixture();
		assert(!start());
		mock.lost = i == 0;
		mock.lost_after_reply = i == 1;
		poll_once();
		assert(mock.calls == 4U + i && fan.base.fault && !fan.work.pending);
		pmu.fan->stop(pmu.fan);
	}
	for (unsigned int step = 1; step <= 4; ++step) {
		fixture();
		mock.fail_call = step;
		mock.timeout = step == 3;
		assert(start() == (mock.timeout ? -ETIMEDOUT : -EIO));
		assert(mock.calls == step && !pmu.fan && !fan.work.pending);
		if (step <= 2)
			assert(!mock.loads);
		else
			assert(start() == -EBUSY && mock.loads == 1 && mock.calls == step);
	}
	fixture();
	assert(!start() && !control(true, 1));
	mock.fail_call = mock.calls + 1;
	assert(control(false, 50) == -EIO);
	assert(fan.base.fault && control(true, 2) == -EIO && !fan.floor);
	gp102_fan_stop(&fan);
}

int main(void)
{
	test_encode();
	test_lifecycle();
	test_feedback();
	test_delayed_feedback();
	test_tach_registration();
	test_hwmon();
	test_failures();
	puts("PASS GP104 fan encoder, lifecycle, feedback and fault handling");
	return 0;
}
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path)
    parser.add_argument("--mutation", choices=MUTATIONS)
    args = parser.parse_args()
    compilers = [cc for cc in ("gcc", "clang") if shutil.which(cc)]
    if not compilers:
        parser.error("gcc or clang is required")

    def run(directory):
        text = source(args.mutation)
        src = directory / "gp104-fan.c"
        src.write_text(text)
        for cc in compilers:
            exe = directory / f"gp104-fan-{cc}"
            subprocess.run([cc, "-std=gnu11", "-Wall", "-Wextra", "-Werror",
                            "-Wno-unused-parameter", "-O2", "-fsanitize=address,undefined",
                            "-fno-omit-frame-pointer", str(src), "-o", str(exe)], check=True)
            result = subprocess.run([str(exe.resolve())])
            if result.returncode:
                return result.returncode
        return 0

    if args.out:
        args.out.mkdir(parents=True, exist_ok=True)
        return run(args.out)
    with tempfile.TemporaryDirectory(prefix="gp104-fan-") as tmp:
        return run(Path(tmp))


if __name__ == "__main__":
    raise SystemExit(main())
