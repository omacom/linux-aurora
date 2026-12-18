#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Host tests for Pascal (GP10x) VBIOS fan policy parsing, hysteresis curve,
and safe firmware/BIOS fallback (Clang + GCC, ASan + UBSan).
"""

import argparse
import pathlib
import shutil
import subprocess
import sys
import tempfile

ROOT = pathlib.Path(__file__).resolve().parents[2]
BIOS_FAN_C = ROOT / "drivers/gpu/drm/nouveau/nvkm/subdev/bios/fan.c"
THERM_BASE_C = ROOT / "drivers/gpu/drm/nouveau/nvkm/subdev/therm/base.c"
THERM_GP100_C = ROOT / "drivers/gpu/drm/nouveau/nvkm/subdev/therm/gp100.c"


def extract_block(text: str, start_marker: str, end_marker: str) -> str:
    s = text.find(start_marker)
    if s < 0:
        raise RuntimeError(f"start marker not found: {start_marker!r}")
    e = text.find(end_marker, s)
    if e < 0:
        raise RuntimeError(f"end marker not found: {end_marker!r}")
    return text[s:e]


def build_source(mutation: str | None) -> str:
    bios_fan_txt = BIOS_FAN_C.read_text()
    therm_base_txt = THERM_BASE_C.read_text()
    therm_gp100_txt = THERM_GP100_C.read_text()

    bios_fan_code = extract_block(
        bios_fan_txt,
        "static u32\nnvbios_fan_table(",
        "\n/* end */" if "\n/* end */" in bios_fan_txt else "\n\n\n",
    ) if "\n\n\n" in bios_fan_txt else bios_fan_txt[bios_fan_txt.find("static u32\nnvbios_fan_table("):]

    policy_eval_code = extract_block(
        therm_base_txt,
        "static int\nnvkm_therm_eval_policy_duty(",
        "static int\nnvkm_therm_update_linear(",
    )

    therm_h_txt = THERM_GP100_C.with_name("gp100.h").read_text()
    gp100_structs = (
        "#define gp100_therm(p) container_of((p), struct gp100_therm, base)\n"
        + therm_h_txt[therm_h_txt.index("#define GP102_CLKGATE_SYS_REGS"):
                      therm_h_txt.index("#endif")]
    )
    gp100_code = gp100_structs + extract_block(
        therm_gp100_txt,
        "#define GP100_PMU_FALCON_CPUCTL",
        "static int\ngp100_fan_pwm_clock(",
    )

    if mutation == "drop-hysteresis-deadband":
        old = "else if (temp <= *eff_temp - hyst)\n\t\t*eff_temp = temp;"
        new = "else if (temp <= *eff_temp - (hyst * 0))\n\t\t*eff_temp = temp;"
        assert old in policy_eval_code, "mutation target missing"
        policy_eval_code = policy_eval_code.replace(old, new, 1)
    elif mutation == "drop-sensor-err-failsafe":
        old = "if (temp < 0)\n\t\treturn bios->max_duty;"
        new = "if (temp < 0)\n\t\treturn bios->min_duty;"
        assert old in policy_eval_code, "mutation target missing"
        policy_eval_code = policy_eval_code.replace(old, new, 1)
    elif mutation == "drop-pmu-active-fallback":
        old = "else if (!(cpuctl & GP100_PMU_FALCON_CPUCTL_HALTED) &&\n\t\t   !nvkm_pmu_ls_ready(device->pmu)) {"
        new = "else if (0 && !(cpuctl & GP100_PMU_FALCON_CPUCTL_HALTED)) {"
        assert old in gp100_code, "mutation target missing"
        gp100_code = gp100_code.replace(old, new, 1)
    elif mutation == "ignore-missing-policy":
        old = "else if (!therm->fan->bios.policy.valid)"
        assert old in gp100_code
        gp100_code = gp100_code.replace(old, "else if (false)", 1)
    elif mutation == "reverse-probe":
        old = "inverted ? cur_duty - 1 : cur_duty + 1"
        assert old in gp100_code
        gp100_code = gp100_code.replace(old, "inverted ? cur_duty + 1 : cur_duty - 1", 1)
    elif mutation == "ignore-divider-rejection":
        old = "rb == 0xffffffff || (rb & GP100_FAN_PWM_MASK) != divs"
        assert old in gp100_code
        gp100_code = gp100_code.replace(old, "rb == 0xffffffff", 1)
    elif mutation is not None:
        raise ValueError(f"unknown mutation: {mutation}")

    harness = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uint8_t  u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int8_t   s8;
typedef int16_t  s16;
typedef int32_t  s32;

#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define BIT(nr) (1U << (nr))
#define DIV_ROUND_UP(n, d) (((n) + (d) - 1) / (d))
#define min(a, b) ((a) < (b) ? (a) : (b))
#define max_t(type, a, b) ((type)(a) > (type)(b) ? (type)(a) : (type)(b))
#define clamp_t(type, val, lo, hi) \
	((type)(val) < (type)(lo) ? (type)(lo) : \
	 ((type)(val) > (type)(hi) ? (type)(hi) : (type)(val)))
#define container_of(ptr, type, member) \
	((type *)((char *)(ptr) - offsetof(type, member)))

#define DCB_GPIO_FAN 0x09

struct bit_entry {
	u8 id[2];
	u8 version;
	u8 length;
	u16 offset;
};

struct nvkm_subdev {
	struct nvkm_device *device;
};

struct nvkm_bios {
	struct nvkm_subdev subdev;
	u8 *data;
	u32 size;
};

struct dcb_gpio_func {
	u8 func;
	u8 line;
	u8 log[2];
};

struct nvkm_gpio {
	bool has_fan;
	struct dcb_gpio_func fan_func;
};

struct mock_mmio {
	u32 reg_tsensor;
	u32 reg_cpuctl;
	u32 reg_pwm_div;
	u32 reg_pwm_duty;
	u32 reg_pwm_act_div;
	u32 reg_pwm_act_duty;
	bool pwm_write_locked;
	bool div_locked;
	bool lose_div_after_write;
	int div_writes;
	int pwm_writes;
	u32 first_duty;
};

struct nvkm_pmu;
struct nvkm_device {
	struct nvkm_bios *bios;
	struct nvkm_gpio *gpio;
	struct nvkm_pmu *pmu;
	struct mock_mmio mmio;
	u32 crystal;
};
static bool g_pmu_ls_ready;
static bool nvkm_pmu_ls_ready(struct nvkm_pmu *pmu)
{
	(void)pmu;
	return g_pmu_ls_ready;
}

enum nvbios_therm_fan_type {
	NVBIOS_THERM_FAN_UNK = 0,
	NVBIOS_THERM_FAN_TOGGLE = 1,
	NVBIOS_THERM_FAN_PWM = 2,
};

enum nvbios_therm_fan_mode {
	NVBIOS_THERM_FAN_TRIP = 0,
	NVBIOS_THERM_FAN_LINEAR = 1,
	NVBIOS_THERM_FAN_OTHER = 2,
};

struct nvbios_therm_fan_policy {
	bool valid;
	u16 sampling_ms;
	u8 pwm_min;
	u8 pwm_mid;
	u8 pwm_max;
	u8 temp_min;
	u8 temp_mid;
	u8 temp_max;
	u8 hysteresis;
};

struct nvbios_therm_fan {
	enum nvbios_therm_fan_type type;
	u32 pwm_freq;
	u8 min_duty;
	u8 max_duty;
	u16 bump_period;
	u16 slow_down_period;
	enum nvbios_therm_fan_mode fan_mode;
	u8 linear_min_temp;
	u8 linear_max_temp;
	struct nvbios_therm_fan_policy policy;
};

struct nvkm_fan {
	const char *type;
	struct nvbios_therm_fan bios;
};

struct nvkm_therm {
	struct nvkm_subdev subdev;
	struct nvkm_fan *fan;
};

#define nvkm_trace(subdev, fmt, ...) \
	do { (void)(subdev); if (0) printf(fmt, ##__VA_ARGS__); } while (0)
#define nvkm_info(subdev, fmt, ...) \
	do { (void)(subdev); if (0) printf(fmt, ##__VA_ARGS__); } while (0)
#define nvkm_warn(subdev, fmt, ...) \
	do { (void)(subdev); if (0) printf(fmt, ##__VA_ARGS__); } while (0)

static u8 nvbios_rd08(struct nvkm_bios *b, u32 off)
{
	assert(off < b->size);
	return b->data[off];
}

static u16 nvbios_rd16(struct nvkm_bios *b, u32 off)
{
	assert(off + 2 <= b->size);
	return (u16)b->data[off] | ((u16)b->data[off + 1] << 8);
}

static u32 nvbios_rd32(struct nvkm_bios *b, u32 off)
{
	assert(off + 4 <= b->size);
	return (u32)b->data[off] | ((u32)b->data[off + 1] << 8) |
	       ((u32)b->data[off + 2] << 16) | ((u32)b->data[off + 3] << 24);
}

static struct bit_entry g_bit_P;
static bool g_has_bit_P;

static int bit_entry(struct nvkm_bios *bios, u8 id, struct bit_entry *bit)
{
	(void)bios;
	if (id == 'P' && g_has_bit_P) {
		*bit = g_bit_P;
		return 0;
	}
	return -ENOENT;
}

static int nvkm_gpio_find(struct nvkm_gpio *gpio, int idx, u8 tag, u8 line,
			  struct dcb_gpio_func *func)
{
	(void)idx;
	(void)line;
	if (gpio && gpio->has_fan && tag == DCB_GPIO_FAN) {
		*func = gpio->fan_func;
		return 0;
	}
	return -ENOENT;
}

static u32 nvkm_rd32(struct nvkm_device *dev, u32 addr)
{
	switch (addr) {
	case 0x020460: return dev->mmio.reg_tsensor;
	case 0x10a100: return dev->mmio.reg_cpuctl;
	case 0x10eb10:
		if (dev->mmio.lose_div_after_write && dev->mmio.div_writes)
			return 0xffffffff;
		return dev->mmio.reg_pwm_div;
	case 0x10eb14: return dev->mmio.reg_pwm_duty;
	case 0x10eb20: return dev->mmio.reg_pwm_act_div;
	case 0x10eb24: return dev->mmio.reg_pwm_act_duty;
	default: return 0xffffffff;
	}
}

static void nvkm_wr32(struct nvkm_device *dev, u32 addr, u32 val)
{
	if (addr == 0x10eb10) {
		dev->mmio.div_writes++;
		if (!dev->mmio.pwm_write_locked && !dev->mmio.div_locked) {
			dev->mmio.reg_pwm_div = val;
			dev->mmio.reg_pwm_act_div = val & 0x1fff;
		}
	} else if (addr == 0x10eb14) {
		if (!dev->mmio.pwm_writes++)
			dev->mmio.first_duty = val & 0x1fff;
		if (!dev->mmio.pwm_write_locked) {
			dev->mmio.reg_pwm_duty = val & 0x1fff;
			dev->mmio.reg_pwm_act_duty = val & 0x1fff;
		}
	}
}

/* ==== EXACT KERNEL CODE UNDER TEST ==== */
""" + bios_fan_code + "\n" + policy_eval_code + "\n" + gp100_code + r"""
/* ==== TEST HARNESS ==== */

static void wr16(u8 *buf, u32 off, u16 v)
{
	buf[off] = v & 0xff;
	buf[off + 1] = (v >> 8) & 0xff;
}

static void wr32(u8 *buf, u32 off, u32 v)
{
	buf[off] = v & 0xff;
	buf[off + 1] = (v >> 8) & 0xff;
	buf[off + 2] = (v >> 16) & 0xff;
	buf[off + 3] = (v >> 24) & 0xff;
}

static void test_vbios_fan_and_policy_parse(void)
{
	/* Exact GALAX GTX 1080 GP104 VBIOS Fan Cooler (P+0x58) + Policy (P+0x5c) */
	static const u8 gtx1080_cooler[] = {
		0x10, 0x04, 0x1a, 0x01,
		0x02, 0x00, 0x00, 0x64, 0x3d, 0x02, 0x00, 0x10,
		0x00, 0x00, 0x09, 0x78, 0x69, 0x00, 0x00, 0x00,
		0x60, 0x09, 0x85, 0x0b, 0x88, 0x13, 0x00, 0x64,
		0x00, 0x00,
	};
	static const u8 gtx1080_policy[] = {
		0x10, 0x05, 0x35, 0x01, 0x00,
		0x01, 0x01, 0x00, 0xc8, 0x00, 0x42, 0x00, 0xbe,
		0xff, 0x23, 0x2b, 0x0a, 0x01, 0x00, 0x02, 0x80,
		0x00, 0x1e, 0x41, 0x64, 0x00, 0xa0, 0x05, 0x00,
		0x00, 0x60, 0x0a, 0x6c, 0x07, 0xe0, 0x0b, 0x60,
		0x09, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		0xff, 0x00, 0x00, 0x00, 0x00,
	};
	u8 rom[512];
	struct nvkm_bios bios = { .data = rom, .size = sizeof(rom) };
	struct nvbios_therm_fan fan;

	memset(rom, 0, sizeof(rom));
	memset(&fan, 0, sizeof(fan));
	g_has_bit_P = true;
	g_bit_P.version = 2;
	g_bit_P.length = 0x9c;
	g_bit_P.offset = 0x20;
	wr32(rom, g_bit_P.offset + 0x58, 0x100);
	wr32(rom, g_bit_P.offset + 0x5c, 0x140);
	memcpy(rom + 0x100, gtx1080_cooler, sizeof(gtx1080_cooler));
	memcpy(rom + 0x140, gtx1080_policy, sizeof(gtx1080_policy));

	assert(nvbios_fan_parse(&bios, &fan) != 0);
	assert(fan.type == NVBIOS_THERM_FAN_PWM);
	assert(fan.min_duty == 0 && fan.max_duty == 100);
	assert(fan.pwm_freq == 27000);
	assert(fan.policy.valid);
	assert(fan.policy.sampling_ms == 200);
	assert(fan.policy.temp_min == 45);
	assert(fan.policy.temp_mid == 83);
	assert(fan.policy.temp_max == 95);
	assert(fan.policy.pwm_min == 30);
	assert(fan.policy.pwm_mid == 65);
	assert(fan.policy.pwm_max == 100);
	assert(fan.policy.hysteresis == 2);

	/* Corrupt non-monotonic policy temps (t_mid <= t_min) must be rejected. */
	wr16(rom, 0x140 + 5 + 0x19, 40 << 5);
	memset(&fan, 0, sizeof(fan));
	assert(nvbios_fan_parse(&bios, &fan) != 0);
	assert(!fan.policy.valid);

	/* Truncated ROM must not out-of-bounds read. */
	bios.size = 0x142;
	memset(&fan, 0, sizeof(fan));
	assert(nvbios_fan_parse(&bios, &fan) != 0);
	assert(!fan.policy.valid);
}

static void test_dual_slope_curve_hysteresis_and_failsafe(void)
{
	struct nvbios_therm_fan bios;
	int eff = -1;

	memset(&bios, 0, sizeof(bios));
	bios.min_duty = 0;
	bios.max_duty = 100;
	bios.policy.valid = true;
	bios.policy.temp_min = 45;
	bios.policy.temp_mid = 83;
	bios.policy.temp_max = 95;
	bios.policy.pwm_min = 30;
	bios.policy.pwm_mid = 65;
	bios.policy.pwm_max = 100;
	bios.policy.hysteresis = 2;

	/* Below temp_min -> pwm_min */
	assert(nvkm_therm_eval_policy_duty(&bios, 35, 95, &eff) == 30);
	assert(eff == 35);
	/* Exact boundary points */
	assert(nvkm_therm_eval_policy_duty(&bios, 45, 95, &eff) == 30);
	assert(nvkm_therm_eval_policy_duty(&bios, 64, 95, &eff) == 48);
	assert(nvkm_therm_eval_policy_duty(&bios, 83, 95, &eff) == 65);
	assert(nvkm_therm_eval_policy_duty(&bios, 89, 95, &eff) == 83);
	assert(nvkm_therm_eval_policy_duty(&bios, 95, 95, &eff) == 100);

	/* Asymmetric hysteresis: immediate heating, 2 C cooling deadband */
	eff = -1;
	int d70 = nvkm_therm_eval_policy_duty(&bios, 70, 95, &eff);
	assert(eff == 70 && d70 == 54);
	/* Cooling by 1 C stays inside 2 C deadband (no fan hunting) */
	assert(nvkm_therm_eval_policy_duty(&bios, 69, 95, &eff) == d70);
	assert(eff == 70);
	/* Cooling by 2 C steps down cleanly */
	int d68 = nvkm_therm_eval_policy_duty(&bios, 68, 95, &eff);
	assert(eff == 68 && d68 < d70);
	/* Heating by +1 C spins up immediately with zero delay */
	int d69 = nvkm_therm_eval_policy_duty(&bios, 69, 95, &eff);
	assert(eff == 69 && d69 > d68);

	/* Failsafes: sensor error (-ENODEV) and critical temp -> max_duty */
	assert(nvkm_therm_eval_policy_duty(&bios, -ENODEV, 95, &eff) == 100);
	assert(nvkm_therm_eval_policy_duty(&bios, 92, 90, &eff) == 100);
}

static void init_mock_therm(struct gp100_therm *gt, struct nvkm_device *dev,
			    struct nvkm_gpio *gpio, struct nvkm_fan *fan,
			    u32 cpuctl, bool pwm_locked)
{
	memset(gt, 0, sizeof(*gt));
	memset(dev, 0, sizeof(*dev));
	memset(gpio, 0, sizeof(*gpio));
	memset(fan, 0, sizeof(*fan));

	gpio->has_fan = true;
	gpio->fan_func.func = DCB_GPIO_FAN;
	gpio->fan_func.line = 16;
	gpio->fan_func.log[0] = 1; /* inverted active-low */

	dev->gpio = gpio;
	dev->crystal = 27000;
	dev->mmio.reg_tsensor = 0x20003200; /* 50 C valid */
	dev->mmio.reg_cpuctl = cpuctl;
	dev->mmio.reg_pwm_div = 0x190003e8;
	dev->mmio.reg_pwm_duty = 0x000002b0;
	dev->mmio.reg_pwm_act_div = 0x000003e8;
	dev->mmio.reg_pwm_act_duty = 0x000002b0;
	dev->mmio.pwm_write_locked = pwm_locked;

	fan->type = "PWM";
	fan->bios.min_duty = 0;
	fan->bios.max_duty = 100;
	fan->bios.pwm_freq = 27000;
	fan->bios.policy.valid = true;

	gt->base.subdev.device = dev;
	gt->base.fan = fan;
	gt->hw_fan_ctrl = true;
}

static void test_ownership_probe_and_safe_fallback(void)
{
	struct gp100_therm gt;
	struct nvkm_device dev;
	struct nvkm_gpio gpio;
	struct nvkm_fan fan;

	/* Case A: PMU/PREOS active (HALTED=0) -> zero PWM writes, firmware fallback */
	init_mock_therm(&gt, &dev, &gpio, &fan, 0x00000020, false);
	fan.bios.policy.valid = false;
	assert(gp100_therm_fan_hw_controlled(&gt.base) == true);
	assert(gp100_therm_fan_degraded(&gt.base) == false);
	assert(dev.mmio.pwm_writes == 0);
	assert(!fan.bios.policy.valid); /* PREOS retains its own curve. */
	assert(gp100_fan_pwm_set(&gt.base, 16, 1000, 500) == -EACCES);
	assert(!dev.mmio.div_writes && !dev.mmio.pwm_writes);

	/* A missing policy cannot be replaced with a made-up host curve. */
	for (int ls = 0; ls < 2; ls++) {
		g_pmu_ls_ready = ls;
		init_mock_therm(&gt, &dev, &gpio, &fan, ls ? 0x20 : 0x10, false);
		fan.bios.policy.valid = false;
		assert(gp100_therm_fan_degraded(&gt.base));
		assert(!fan.bios.policy.valid);
		assert(gp100_fan_pwm_set(&gt.base, 16, 1000, 500) == -EACCES);
		assert(!dev.mmio.pwm_writes);
	}
	g_pmu_ls_ready = false;
	init_mock_therm(&gt, &dev, &gpio, &fan, 0xffffffff, false);
	assert(gp100_therm_fan_degraded(&gt.base));
	assert(!dev.mmio.pwm_writes);

	/* Case B: PMU halted (HALTED=1) + PLM-locked 0x10eb14 -> degraded safety flag */
	init_mock_therm(&gt, &dev, &gpio, &fan, 0x00000010, true);
	assert(gp100_therm_fan_hw_controlled(&gt.base) == true);
	assert(gp100_therm_fan_degraded(&gt.base) == true);
	assert(dev.mmio.pwm_writes == 2); /* test + restore */
	assert(dev.mmio.reg_pwm_duty == 0x2b0);
	assert(gp100_fan_pwm_set(&gt.base, 16, 1000, 500) == -EACCES);

	/* Case C: PMU halted + writable 0x10eb14 -> SW control active, then runtime lock */
	init_mock_therm(&gt, &dev, &gpio, &fan, 0x00000010, false);
	assert(gp100_temp_get(&gt.base) == 50);
	assert(gp100_fan_pwm_ctrl(&gt.base, 16, true) == 0);
	assert(gp100_therm_fan_hw_controlled(&gt.base) == false);
	assert(gp100_therm_fan_degraded(&gt.base) == false);
	assert(dev.mmio.reg_pwm_duty == 0x2b0); /* original restored after probe */
	assert(gp100_fan_pwm_set(&gt.base, 16, 1000, 1001) == -EINVAL);
	assert(dev.mmio.pwm_writes == 2);
	assert(gp100_fan_pwm_set(&gt.base, 16, 1000, 400) == 0);
	assert(dev.mmio.reg_pwm_duty == 400);
	assert(dev.mmio.reg_pwm_div == 0x190003e8); /* high bits preserved */
	{
		u32 d = 0, u = 0;

		assert(gp100_fan_pwm_get(&gt.base, 16, &d, &u) == 0);
		assert(d == 1000 && u == 400);
	}

	/* Runtime lock / firmware takeover triggers immediate safe fallback */
	dev.mmio.pwm_write_locked = true;
	assert(gp100_fan_pwm_set(&gt.base, 16, 1000, 300) == -EACCES);
	assert(gp100_therm_fan_hw_controlled(&gt.base) == true);
	assert(gp100_therm_fan_degraded(&gt.base) == true);

	/* Case D: host-booted PMU LS RTOS active (not PRE_OS) -> SW fan control active */
	g_pmu_ls_ready = true;
	init_mock_therm(&gt, &dev, &gpio, &fan, 0x00000020, false);
	assert(gp100_therm_fan_hw_controlled(&gt.base) == false);
	assert(gp100_therm_fan_degraded(&gt.base) == false);
	assert(gp100_fan_pwm_set(&gt.base, 16, 1000, 450) == 0);
	assert(dev.mmio.reg_pwm_duty == 450);
	g_pmu_ls_ready = false;

	/* Neither polarity may reduce cooling, including at the endpoint. */
	for (int inverted = 0; inverted < 2; inverted++) {
		init_mock_therm(&gt, &dev, &gpio, &fan, 0x10, false);
		gpio.fan_func.log[0] = inverted;
		dev.mmio.reg_pwm_div = 1000;
		dev.mmio.reg_pwm_duty = inverted ? 1 : 999;
		assert(!gp100_therm_fan_degraded(&gt.base));
		assert(dev.mmio.first_duty == (inverted ? 0 : 1000));
		assert(dev.mmio.reg_pwm_duty == (inverted ? 1 : 999));

		init_mock_therm(&gt, &dev, &gpio, &fan, 0x10, false);
		gpio.fan_func.log[0] = inverted;
		dev.mmio.reg_pwm_div = 1000;
		dev.mmio.reg_pwm_duty = inverted ? 0 : 1000;
		assert(gp100_therm_fan_degraded(&gt.base));
		assert(!dev.mmio.pwm_writes);
	}

	init_mock_therm(&gt, &dev, &gpio, &fan, 0x10, false);
	gpio.has_fan = false;
	assert(gp100_therm_fan_degraded(&gt.base));
	assert(!dev.mmio.pwm_writes);
	init_mock_therm(&gt, &dev, &gpio, &fan, 0x10, false);
	dev.mmio.reg_pwm_div = 0;
	assert(gp100_therm_fan_degraded(&gt.base));
	assert(!dev.mmio.pwm_writes);

	/* Lost GPU (0xffffffff) returns -ENODEV on temp and PWM reads */
	dev.mmio.reg_tsensor = 0xffffffff;
	assert(gp100_temp_get(&gt.base) == -ENODEV);
}

static void test_pwm_divider(void)
{
	struct gp100_therm gt;
	struct nvkm_device dev;
	struct nvkm_gpio gpio;
	struct nvkm_fan fan;
	int writes;

	/* A writable duty register alone cannot establish the requested ratio. */
	init_mock_therm(&gt, &dev, &gpio, &fan, BIT(4), false);
	assert(!gp100_therm_fan_hw_controlled(&gt.base));
	writes = dev.mmio.pwm_writes;
	dev.mmio.div_locked = true;
	assert(gp100_fan_pwm_set(&gt.base, 16, 1500, 900) == -EACCES);
	assert(dev.mmio.div_writes == 1 && dev.mmio.pwm_writes == writes);
	assert(gp100_therm_fan_degraded(&gt.base));
	assert(gp100_therm_fan_hw_controlled(&gt.base));
	assert(gp100_fan_pwm_set(&gt.base, 16, 1000, 400) == -EACCES);
	assert(dev.mmio.pwm_writes == writes);

	/* Preserve the high bits and reuse an already programmed divider. */
	init_mock_therm(&gt, &dev, &gpio, &fan, BIT(4), false);
	assert(gp100_fan_pwm_set(&gt.base, 16, 1500, 900) == 0);
	assert(dev.mmio.reg_pwm_div == 0x190005dc && dev.mmio.reg_pwm_duty == 900);
	assert(gp100_fan_pwm_set(&gt.base, 16, 1500, 750) == 0);
	assert(dev.mmio.div_writes == 1 && dev.mmio.reg_pwm_duty == 750);
	assert(!gp100_therm_fan_degraded(&gt.base));

	/* All ones must not look like a matching maximum divider. */
	writes = dev.mmio.pwm_writes;
	dev.mmio.reg_pwm_div = 0xffffffff;
	assert(gp100_fan_pwm_set(&gt.base, 16, GP100_FAN_PWM_MASK, 750) == -EACCES);
	assert(dev.mmio.div_writes == 1 && dev.mmio.pwm_writes == writes);
	assert(gp100_therm_fan_degraded(&gt.base));

	/* Losing readback after the write must fail under host PMU LS too. */
	g_pmu_ls_ready = true;
	init_mock_therm(&gt, &dev, &gpio, &fan, 0x20, false);
	assert(!gp100_therm_fan_hw_controlled(&gt.base));
	writes = dev.mmio.pwm_writes;
	dev.mmio.lose_div_after_write = true;
	assert(gp100_fan_pwm_set(&gt.base, 16, GP100_FAN_PWM_MASK, 750) == -EACCES);
	assert(dev.mmio.div_writes == 1 && dev.mmio.pwm_writes == writes);
	assert(gp100_therm_fan_degraded(&gt.base));
	g_pmu_ls_ready = false;
}

int main(void)
{
	test_vbios_fan_and_policy_parse();
	test_dual_slope_curve_hysteresis_and_failsafe();
	test_ownership_probe_and_safe_fallback();
	test_pwm_divider();
	printf("nouveau-gp10x-fan-tests: ALL PASSED\n");
	return 0;
}
"""
    return harness


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=None)
    ap.add_argument("--mutation", default=None)
    args = ap.parse_args()

    src = build_source(args.mutation)
    tmpdir = pathlib.Path(args.out) if args.out else pathlib.Path(tempfile.mkdtemp(prefix="gp10x-fan-"))
    tmpdir.mkdir(parents=True, exist_ok=True)
    c_path = tmpdir / "test_gp10x_fan.c"
    c_path.write_text(src)

    compilers = [c for c in ("clang", "gcc") if shutil.which(c)]
    if not compilers:
        print("no C compiler found", file=sys.stderr)
        return 2

    for cc in compilers:
        bin_path = tmpdir / f"test_gp10x_fan_{cc}"
        cmd = [
            cc, "-std=gnu11", "-O2", "-g",
            "-Wall", "-Wextra", "-Werror", "-Wno-sign-compare",
            "-Wno-unused-parameter",
            "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
            str(c_path), "-o", str(bin_path),
        ]
        res = subprocess.run(cmd, capture_output=True, text=True)
        if res.returncode != 0:
            print(f"{cc} compile failed:\n{res.stderr}", file=sys.stderr)
            return res.returncode
        run = subprocess.run([str(bin_path)], capture_output=True, text=True)
        if run.returncode != 0:
            sys.stdout.write(run.stdout)
            sys.stderr.write(run.stderr)
            return run.returncode
        print(f"[{cc}] {run.stdout.strip()}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
