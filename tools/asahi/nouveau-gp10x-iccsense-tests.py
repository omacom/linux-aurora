#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Host tests for Pascal (GP10x) VBIOS ICCSENSE v2.0 UFXP8.8 shunt parsing,
signed INA3221 shunt math, PMGR I2C PLM lock detection and hwmon power reads
(Clang + GCC, ASan + UBSan + negative mutations).
"""

import argparse
import pathlib
import shutil
import subprocess
import sys
import tempfile

ROOT = pathlib.Path(__file__).resolve().parents[2]
BIOS_ICCSENSE_C = ROOT / "drivers/gpu/drm/nouveau/nvkm/subdev/bios/iccsense.c"
HWMON_C = ROOT / "drivers/gpu/drm/nouveau/nouveau_hwmon.c"
ICCSENSE_BASE_C = ROOT / "drivers/gpu/drm/nouveau/nvkm/subdev/iccsense/base.c"


def extract_block(text: str, start_marker: str, end_marker: str) -> str:
    s = text.find(start_marker)
    if s < 0:
        raise RuntimeError(f"start marker not found: {start_marker!r}")
    e = text.find(end_marker, s)
    if e < 0:
        raise RuntimeError(f"end marker not found: {end_marker!r}")
    return text[s:e]


def build_source(mutation: str | None) -> str:
    bios_txt = BIOS_ICCSENSE_C.read_text()
    base_txt = ICCSENSE_BASE_C.read_text()

    bios_code = bios_txt[bios_txt.find("static u32\nnvbios_iccsense_table("):]
    poll_code = extract_block(
        base_txt,
        "static int\nnvkm_iccsense_poll_lane(",
        "static int\nnvkm_iccsense_ina2x9_read(",
    )
    plm_code = extract_block(
        base_txt,
        "static bool\nnvkm_iccsense_i2c_plm_locked(",
        "static void *\nnvkm_iccsense_dtor(",
    )

    power_code = extract_block(
        HWMON_C.read_text(),
        "static int\nnouveau_power_read(",
        "static int\nnouveau_temp_write(",
    )

    if mutation == "drop-fxp8-8":
        old = "use_fxp8_8 = !!(nvbios_rd32(bios, entry + 0x1) & BIT(8));"
        new = "use_fxp8_8 = false;"
        assert old in bios_code, "mutation target missing"
        bios_code = bios_code.replace(old, new, 1)
    elif mutation == "drop-signed-shunt":
        old = "sv = (s16)vshunt;\n\tbv = (s16)vbus;\n\tif (sv <= 0 || bv <= 0)\n\t\treturn 0;"
        new = "sv = vshunt & 0x7fff;\n\tbv = vbus & 0x7fff;"
        assert old in poll_code, "mutation target missing"
        poll_code = poll_code.replace(old, new, 1)
    elif mutation == "drop-pascal-plm-gate":
        old = "if (device->chipset < 0x130 || device->chipset > 0x13f ||"
        new = "if (device->chipset < 0x130 ||"
        assert old in plm_code, "mutation target missing"
        plm_code = plm_code.replace(old, new, 1)
    elif mutation == "ignore-missing-rails":
        old = "if (!iccsense->data_valid || list_empty(&iccsense->rails))"
        assert old in power_code, "mutation target missing"
        power_code = power_code.replace(old, "if (0)", 1)
    elif mutation == "swallow-power-error":
        old = "if (power < 0)"
        assert old in power_code, "mutation target missing"
        power_code = power_code.replace(old, "if (0)", 1)

    return f"""
#include <assert.h>
#include <errno.h>
#include <limits.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int16_t s16;

#define BIT(n) (1U << (n))
#define DIV_ROUND_CLOSEST_ULL(x, d) (((x) + ((d) / 2ULL)) / (d))
#define kfree free
#define kmalloc_objs(type, n) calloc((n), sizeof(type))

static inline u64 div_u64(u64 dividend, u32 divisor) {{ return dividend / divisor; }}

struct nvkm_subdev {{ struct nvkm_device *device; }};
struct nvkm_bios {{
	struct nvkm_subdev subdev;
	const u8 *data;
	size_t size;
}};
struct bit_entry {{ u8 version; u16 length; u16 offset; }};
enum nvbios_extdev_type {{
	NVBIOS_EXTDEV_INA209 = 0x4c,
	NVBIOS_EXTDEV_INA219 = 0x4d,
	NVBIOS_EXTDEV_INA3221 = 0x4e,
}};
struct nvbios_extdev_func {{ enum nvbios_extdev_type type; }};
struct pwr_rail_resistor_t {{ u32 uohm; bool enabled; }};
struct pwr_rail_t {{
	u8 mode;
	u8 extdev_id;
	u8 resistor_count;
	struct pwr_rail_resistor_t resistors[3];
	u16 config;
}};
struct nvbios_iccsense {{
	int nr_entry;
	struct pwr_rail_t *rail;
}};

struct i2c_adapter {{ int dummy; }};
struct nvkm_device {{
	u32 chipset;
	u32 plm_vals[10];
}};

#define NV_PMGR_I2C_PRIV_LEVEL_MASK(i) (0x0000d7a0U + ((i) * 4U))
#define NV_PMGR_I2C_PLM_WRITE_L0 BIT(4)
#define NV_PMGR_I2C_MAX_PORTS 10U
#define nvkm_error(s, fmt, ...) do {{ (void)(s); }} while (0)

static u8 nvbios_rd08(struct nvkm_bios *b, u32 o) {{ return b->data[o]; }}
static u16 nvbios_rd16(struct nvkm_bios *b, u32 o) {{
	return (u16)b->data[o] | ((u16)b->data[o + 1] << 8);
}}
static u32 nvbios_rd32(struct nvkm_bios *b, u32 o) {{
	return (u32)b->data[o] | ((u32)b->data[o + 1] << 8) |
	       ((u32)b->data[o + 2] << 16) | ((u32)b->data[o + 3] << 24);
}}

static int g_bit_p_off = 0x00;
static int bit_entry(struct nvkm_bios *b, u8 id, struct bit_entry *bit) {{
	(void)b;
	if (id != 'P')
		return -ENOENT;
	bit->version = 2;
	bit->length = 0x30;
	bit->offset = (u16)g_bit_p_off;
	return 0;
}}

static enum nvbios_extdev_type g_extdev_type = NVBIOS_EXTDEV_INA3221;
static int nvbios_extdev_parse(struct nvkm_bios *b, u8 id, struct nvbios_extdev_func *f) {{
	(void)b;
	if (id == 0xff)
		return -EINVAL;
	f->type = g_extdev_type;
	return 0;
}}

static int g_mock_shunt = 0;
static int g_mock_bus = 0;
static int nv_rd16i2cr(struct i2c_adapter *i2c, u8 addr, u8 reg) {{
	(void)i2c; (void)addr;
	return (reg & 1) ? g_mock_shunt : g_mock_bus;
}}

static u32 nvkm_rd32(struct nvkm_device *d, u32 reg) {{
	if (reg >= NV_PMGR_I2C_PRIV_LEVEL_MASK(0) &&
	    reg < NV_PMGR_I2C_PRIV_LEVEL_MASK(NV_PMGR_I2C_MAX_PORTS))
		return d->plm_vals[(reg - NV_PMGR_I2C_PRIV_LEVEL_MASK(0)) / 4];
	return 0;
}}

{bios_code}
{poll_code}
{plm_code}

enum {{ hwmon_power_input, hwmon_power_max, hwmon_power_crit }};
#define DRM_SWITCH_POWER_ON 1
struct nvkm_iccsense {{
	u32 power_w_max, power_w_crit;
	int sample, reads;
	bool data_valid;
	unsigned int rails;
}};
#define list_empty(head) (*(head) == 0)
struct nouveau_drm {{ struct nvkm_iccsense *icc; }};
struct drm_device {{ int switch_power_state; struct nouveau_drm drm; }};
struct device {{ struct drm_device *dev; }};
#define dev_get_drvdata(d) ((d)->dev)
#define nouveau_drm(d) (&(d)->drm)
#define nvxx_iccsense(d) ((d)->icc)

static int nvkm_iccsense_read_all(struct nvkm_iccsense *icc) {{
	icc->reads++;
	return icc->sample;
}}

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-parameter"
{power_code}
#pragma GCC diagnostic pop

static void test_power_read(void) {{
	struct nvkm_iccsense icc = {{
		.power_w_max = 150000, .power_w_crit = 180000,
		.data_valid = true, .rails = 1,
	}};
	struct drm_device drm = {{ .switch_power_state = DRM_SWITCH_POWER_ON, .drm.icc = &icc }};
	struct device dev = {{ .dev = &drm }};
	const int samples[] = {{ -EIO, -ETIMEDOUT, -ERANGE, 0, 45000000, INT_MAX }};
	long val;

	for (size_t i = 0; i < sizeof(samples) / sizeof(samples[0]); i++) {{
		icc.sample = samples[i];
		icc.reads = 0;
		val = LONG_MIN;
		int ret = nouveau_power_read(&dev, hwmon_power_input, 0, &val);
		assert(icc.reads == 1);
		if (icc.sample < 0) {{
			assert(ret == icc.sample);
			assert(val == LONG_MIN);
		}} else {{
			assert(ret == 0 && val == icc.sample);
		}}
	}}

	/* A registered input can lose its PMU rail over suspend. */
	icc.reads = 0;
	icc.sample = 0;
	icc.data_valid = false;
	icc.rails = 0;
	val = LONG_MIN;
	assert(nouveau_power_read(&dev, hwmon_power_input, 0, &val) == -ENODATA);
	icc.data_valid = true;
	assert(nouveau_power_read(&dev, hwmon_power_input, 0, &val) == -ENODATA);
	icc.data_valid = false;
	icc.rails = 1;
	assert(nouveau_power_read(&dev, hwmon_power_input, 0, &val) == -ENODATA);
	assert(val == LONG_MIN && icc.reads == 0);
	assert(!nouveau_power_read(&dev, hwmon_power_max, 0, &val) && val == 150000000);
	assert(!nouveau_power_read(&dev, hwmon_power_crit, 0, &val) && val == 180000000);
	icc.data_valid = true;
	assert(!nouveau_power_read(&dev, hwmon_power_input, 0, &val));
	assert(val == 0 && icc.reads == 1);

	icc.reads = 0;
	drm.switch_power_state = 0;
	assert(nouveau_power_read(&dev, hwmon_power_input, 0, &val) == -EINVAL);
	assert(!nouveau_power_read(&dev, hwmon_power_max, 0, &val) && val == 150000000);
	assert(!nouveau_power_read(&dev, hwmon_power_crit, 0, &val) && val == 180000000);
	drm.drm.icc = NULL;
	assert(nouveau_power_read(&dev, hwmon_power_input, 0, &val) == -EOPNOTSUPP);
	assert(icc.reads == 0);
}}

static void put32(u8 *b, size_t o, u32 v) {{
	b[o] = v & 0xff; b[o+1] = (v >> 8) & 0xff;
	b[o+2] = (v >> 16) & 0xff; b[o+3] = (v >> 24) & 0xff;
}}

static void test_pmu_coverage(void) {{
	struct pwr_rail_t rails[3] = {{0}};
	struct nvbios_iccsense table = {{ .nr_entry = 3, .rail = rails }};

	rails[0].mode = 1;
	rails[0].extdev_id = 4;
	rails[0].resistor_count = 3;
	rails[0].resistors[2].enabled = true;
	rails[0].resistors[2].uohm = 5000;
	rails[2] = rails[0];
	assert(nvkm_iccsense_pmu_covers(&table, 4));
	rails[2].extdev_id = 7;
	assert(!nvkm_iccsense_pmu_covers(&table, 4));
	assert(!nvkm_iccsense_pmu_covers(&table, 7));
	rails[2].mode = 0;
	assert(nvkm_iccsense_pmu_covers(&table, 4));
	rails[2].mode = 1;
	rails[2].resistors[2].enabled = false;
	assert(nvkm_iccsense_pmu_covers(&table, 4));
	rails[2].resistors[2].enabled = true;
	rails[2].resistors[2].uohm = 0;
	assert(nvkm_iccsense_pmu_covers(&table, 4));
}}

int main(void) {{
	test_power_read();
	/* 1. GTX 1080 VBIOS ICCSENSE v2.0 UFXP8.8 entry (5/5/2 mOhm, cfg 0x7407) */
	u8 rom[256] = {{0}};
	put32(rom, 0x28, 0x40); /* bit_P + 0x28 -> table at 0x40 */
	rom[0x40] = 0x20; rom[0x41] = 0x08; rom[0x42] = 0x15; rom[0x43] = 0x01;
	u8 gtx_entry[21] = {{
		0x01, 0x00, 0x01, 0x00, 0x00, /* mode=1, extdev=0, I2C_USE_FXP8_8=1 */
		0x00, 0x05, /* 5.0 mOhm */
		0x00, 0x05, /* 5.0 mOhm */
		0x00, 0x02, /* 2.0 mOhm */
		0x07, 0x74, /* config = 0x7407 (all 3 ch enabled) */
	}};
	memcpy(rom + 0x48, gtx_entry, sizeof(gtx_entry));

	struct nvkm_bios bios = {{ .data = rom, .size = sizeof(rom) }};
	struct nvbios_iccsense tbl = {{0}};
	assert(nvbios_iccsense_parse(&bios, &tbl) == 0);
	assert(tbl.nr_entry == 1);
	assert(tbl.rail[0].mode == 1 && tbl.rail[0].resistor_count == 3);
	assert(tbl.rail[0].resistors[0].uohm == 5000 && tbl.rail[0].resistors[0].enabled);
	assert(tbl.rail[0].resistors[1].uohm == 5000 && tbl.rail[0].resistors[1].enabled);
	assert(tbl.rail[0].resistors[2].uohm == 2000 && tbl.rail[0].resistors[2].enabled);
	free(tbl.rail);

	/* 2. Fractional 2.5 mOhm UFXP8.8 + ch2 disabled via config bit 12 */
	u8 frac_entry[21] = {{
		0x01, 0x00, 0x01, 0x00, 0x00,
		0x80, 0x02, /* 2.5 mOhm */
		0x00, 0x00, /* unused */
		0x00, 0x05, /* 5.0 mOhm but disabled in cfg 0x6407 */
		0x07, 0x64,
	}};
	memcpy(rom + 0x48, frac_entry, sizeof(frac_entry));
	memset(&tbl, 0, sizeof(tbl));
	assert(nvbios_iccsense_parse(&bios, &tbl) == 0);
	assert(tbl.rail[0].resistors[0].uohm == 2500 && tbl.rail[0].resistors[0].enabled);
	assert(tbl.rail[0].resistors[1].uohm == 0 && !tbl.rail[0].resistors[1].enabled);
	assert(tbl.rail[0].resistors[2].uohm == 5000 && !tbl.rail[0].resistors[2].enabled);
	free(tbl.rail);

	/* 3. Legacy Maxwell v2.0 (USE_FXP8_8 == 0) */
	u8 maxwell_entry[21] = {{
		0x01, 0x00, 0x00, 0x00, 0x00,
		0x05, 0x00,
		0x05, 0x40, /* bit 6 disabled */
		0x02, 0x00,
		0x07, 0x74,
	}};
	memcpy(rom + 0x48, maxwell_entry, sizeof(maxwell_entry));
	memset(&tbl, 0, sizeof(tbl));
	assert(nvbios_iccsense_parse(&bios, &tbl) == 0);
	assert(tbl.rail[0].resistors[0].uohm == 5000 && tbl.rail[0].resistors[0].enabled);
	assert(tbl.rail[0].resistors[1].uohm == 5000 && !tbl.rail[0].resistors[1].enabled);
	assert(tbl.rail[0].resistors[2].uohm == 2000 && tbl.rail[0].resistors[2].enabled);
	free(tbl.rail);

	/* 4. INA3221 signed shunt math & high-current overflow protection */
	struct i2c_adapter adap = {{0}};
	g_mock_shunt = 1250 << 3; g_mock_bus = 1500 << 3;
	assert(nvkm_iccsense_poll_lane(&adap, 0x40, 1, 3, 2, 3, 5000, 320) == 120000000);
	assert(nvkm_iccsense_poll_lane(&adap, 0x40, 1, 3, 2, 3, 2500, 320) == 240000000);
	/* Negative shunt noise (-1 LSB = 0xfff8) clamps cleanly to 0 */
	g_mock_shunt = 0xfff8; g_mock_bus = 1500 << 3;
	assert(nvkm_iccsense_poll_lane(&adap, 0x40, 1, 3, 2, 3, 2000, 320) == 0);
	/* High current 60A @ 12V on 2 mOhm = 720 W (no 32-bit overflow) */
	g_mock_shunt = 3000 << 3; g_mock_bus = 1500 << 3;
	assert(nvkm_iccsense_poll_lane(&adap, 0x40, 1, 3, 2, 3, 2000, 320) == 720000000);
	/* Zero shunt / I2C error */
	assert(nvkm_iccsense_poll_lane(&adap, 0x40, 1, 3, 2, 3, 0, 320) < 0);
	g_mock_shunt = -EIO;
	assert(nvkm_iccsense_poll_lane(&adap, 0x40, 1, 3, 2, 3, 2000, 320) < 0);

	/* 5. Pascal PMGR I2C PLM detection (0x130..0x13f only) */
	struct nvkm_device dev = {{ .chipset = 0x134 }};
	for (int i = 0; i < 10; i++)
		dev.plm_vals[i] = 0x000000ffU;
	dev.plm_vals[2] = 0x000000cfU; /* L0 write-locked */
	u32 plm_out = 0;
	assert(nvkm_iccsense_i2c_plm_locked(&dev, 2, &plm_out) && plm_out == 0xcfU);
	assert(!nvkm_iccsense_i2c_plm_locked(&dev, 1, &plm_out));
	assert(!nvkm_iccsense_i2c_plm_locked(&dev, 10, &plm_out));
	/* Gone GPU (0xffffffff) must not falsely report PLM lock */
	dev.plm_vals[2] = 0xffffffffU;
	assert(!nvkm_iccsense_i2c_plm_locked(&dev, 2, &plm_out));
	/* Non-Pascal (Maxwell 0x124, Volta 0x140, Turing 0x162) must not use GP10x PLM offset */
	dev.plm_vals[2] = 0x000000cfU;
	dev.chipset = 0x124;
	assert(!nvkm_iccsense_i2c_plm_locked(&dev, 2, &plm_out));
	dev.chipset = 0x140;
	assert(!nvkm_iccsense_i2c_plm_locked(&dev, 2, &plm_out));
	dev.chipset = 0x162;
	assert(!nvkm_iccsense_i2c_plm_locked(&dev, 2, &plm_out));

	/* A missing external device must not publish a partial table. */
	rom[0x49] = 0xff;
	memset(&tbl, 0, sizeof(tbl));
	assert(nvbios_iccsense_parse(&bios, &tbl) == -EINVAL);
	assert(!tbl.rail && !tbl.nr_entry);

	test_pmu_coverage();
	return 0;
}}
"""


def run_compiler(cc: str, src_path: pathlib.Path, bin_path: pathlib.Path) -> subprocess.CompletedProcess:
    cmd = [
        cc, "-std=gnu11", "-O2", "-Wall", "-Wextra", "-Werror",
        "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
        str(src_path), "-o", str(bin_path),
    ]
    subprocess.run(cmd, check=True)
    return subprocess.run([str(bin_path)], capture_output=True, text=True)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", help="optional output scratch directory")
    ap.add_argument("--mutation", choices=["drop-fxp8-8", "drop-signed-shunt", "drop-pascal-plm-gate",
                                          "swallow-power-error", "ignore-missing-rails"])
    args = ap.parse_args()

    compilers = [c for c in ("clang", "gcc") if shutil.which(c)]
    if not compilers:
        raise RuntimeError("no clang or gcc found")

    if args.out:
        out_dir = pathlib.Path(args.out)
        out_dir.mkdir(parents=True, exist_ok=True)
        td_ctx = None
        td = str(out_dir)
    else:
        td_ctx = tempfile.TemporaryDirectory()
        td = td_ctx.name

    try:
        src = pathlib.Path(td) / "test.c"
        src.write_text(build_source(args.mutation))
        for cc in compilers:
            bin_path = pathlib.Path(td) / f"test_{cc}"
            res = run_compiler(cc, src, bin_path)
            if res.returncode != 0:
                sys.stdout.write(res.stdout)
                sys.stderr.write(res.stderr)
                return res.returncode
            print(f"[{cc}] nouveau-gp10x-iccsense-tests: ALL PASSED")
    finally:
        if td_ctx is not None:
            td_ctx.cleanup()
    return 0


if __name__ == "__main__":
    sys.exit(main())
