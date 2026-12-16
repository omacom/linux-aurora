#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Host tests for Pascal (GP10x) VBIOS PRE_OS restart after ACR unload /
halted-PMU probe (Clang + GCC, ASan + UBSan).
"""

import argparse
import pathlib
import shutil
import subprocess
import sys
import tempfile

ROOT = pathlib.Path(__file__).resolve().parents[2]
GM200_DEVINIT_C = ROOT / "drivers/gpu/drm/nouveau/nvkm/subdev/devinit/gm200.c"
ACR_BASE_C = ROOT / "drivers/gpu/drm/nouveau/nvkm/subdev/acr/base.c"


def extract_block(text: str, start_marker: str, end_marker: str) -> str:
    s = text.find(start_marker)
    if s < 0:
        raise RuntimeError(f"start marker not found: {start_marker!r}")
    e = text.find(end_marker, s)
    if e < 0:
        raise RuntimeError(f"end marker not found: {end_marker!r}")
    return text[s:e]


def build_source(mutation: str | None) -> str:
    gm200_txt = GM200_DEVINIT_C.read_text()
    acr_txt = ACR_BASE_C.read_text()

    preos_restart = extract_block(
        gm200_txt,
        "#define GM200_PMU_FALCON_MAILBOX0",
        "int\ngm200_devinit_post(",
    )
    acr_unload = extract_block(
        acr_txt,
        "static void\nnvkm_acr_unload(",
        "static int\nnvkm_acr_load(",
    )

    if mutation == "drop-halted-check":
        old = "if (cpuctl == 0xffffffffU || !(cpuctl & GM200_PMU_FALCON_CPUCTL_HALTED))"
        new = "if (cpuctl == 0xffffffffU)"
        assert old in preos_restart, "mutation target missing"
        preos_restart = preos_restart.replace(old, new, 1)
    elif mutation == "drop-lost-gpu-guard":
        old = "if (nvkm_rd32(device, 0x000000) == 0xffffffffU)"
        new = "if (0 && nvkm_rd32(device, 0x000000) == 0xffffffffU)"
        assert old in preos_restart, "mutation target missing"
        preos_restart = preos_restart.replace(old, new, 1)
    elif mutation == "drop-pascal-chipset-gate":
        old = "if (device->chipset < 0x130 || device->chipset > 0x138)"
        new = "if (0 && (device->chipset < 0x130 || device->chipset > 0x138))"
        assert old in preos_restart, "mutation target missing"
        preos_restart = preos_restart.replace(old, new, 1)
    elif mutation == "drop-acr-unload-preos":
        old = "nvkm_devinit_preos(device->devinit);"
        new = "(void)device;"
        assert old in acr_unload, "mutation target missing"
        acr_unload = acr_unload.replace(old, new, 1)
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

#define BIT(nr) (1U << (nr))
#define container_of(ptr, type, member) \
	((type *)((char *)(ptr) - offsetof(type, member)))

enum nvkm_acr_hsf_id {
	NVKM_ACR_HSF_PMU = 0,
	NVKM_ACR_HSF_SEC2 = 1,
};

enum nvkm_acr_lsf_id {
	NVKM_ACR_LSF_PMU = 0,
};

struct nvkm_device;
struct nvkm_subdev { struct nvkm_device *device; };
struct nvkm_falcon { struct nvkm_subdev *owner; };
struct nvkm_pmu { struct nvkm_falcon falcon; bool ls_ready; };
struct nvkm_devinit { struct nvkm_subdev subdev; };
struct nv50_devinit { struct nvkm_devinit base; };

#define nv50_devinit(p) container_of((p), struct nv50_devinit, base)

struct nvkm_acr_hsfw {
	enum nvkm_acr_hsf_id falcon_id;
};

struct nvkm_acr_lsf {
	struct nvkm_falcon *falcon;
};

struct nvkm_acr {
	struct nvkm_subdev subdev;
	bool done;
	struct nvkm_acr_lsf *rtos;
	struct nvkm_acr_hsfw *unload_fw;
	int hsfw_boots;
};

struct nvkm_device {
	u32 chipset;
	struct nvkm_pmu *pmu;
	struct nvkm_devinit *devinit;
	bool pmu_managed;
	u32 pmc_boot0;
	u32 pmu_cpuctl;
	u32 pmu_mbox0;
	int pmu_load_calls;
	u8 last_pmu_type;
	bool last_pmu_post;
	int pmu_load_ret;
	int preos_calls;
	int rd_after_lost;
};

#define nvkm_info(s, fmt, ...) do { (void)(s); if (0) printf(fmt, ##__VA_ARGS__); } while (0)

static u32 nvkm_rd32(struct nvkm_device *dev, u32 addr)
{
	if (addr == 0x000000)
		return dev->pmc_boot0;
	if (dev->pmc_boot0 == 0xffffffffU)
		dev->rd_after_lost++;
	if (addr == 0x10a100)
		return dev->pmu_cpuctl;
	if (addr == 0x10a040)
		return dev->pmu_mbox0;
	return 0;
}

static bool nvkm_acr_managed_falcon(struct nvkm_device *dev, enum nvkm_acr_lsf_id id)
{
	(void)id;
	return dev->pmu_managed;
}

static int pmu_load(struct nv50_devinit *init, u8 type, bool post,
		    u32 *init_addr_pmu, u32 *args_addr_pmu)
{
	struct nvkm_device *dev = init->base.subdev.device;
	(void)init_addr_pmu;
	(void)args_addr_pmu;
	dev->pmu_load_calls++;
	dev->last_pmu_type = type;
	dev->last_pmu_post = post;
	if (!dev->pmu_load_ret)
		dev->pmu_cpuctl &= ~BIT(4);
	return dev->pmu_load_ret;
}

static struct nvkm_acr_hsfw *nvkm_acr_hsfw_find(struct nvkm_acr *acr, const char *name)
{
	if (strcmp(name, "unload") == 0)
		return acr->unload_fw;
	return NULL;
}

static void nvkm_subdev_unref(struct nvkm_subdev *s) { (void)s; }

static int nvkm_acr_hsfw_boot(struct nvkm_acr *acr, const char *name)
{
	struct nvkm_device *dev = acr->subdev.device;
	(void)name;
	acr->hsfw_boots++;
	if (acr->unload_fw && acr->unload_fw->falcon_id == NVKM_ACR_HSF_PMU &&
	    dev->pmc_boot0 != 0xffffffffU) {
		dev->pmu_cpuctl = 0x00000010;
		dev->pmu_mbox0 = 0x0000001d;
	}
	return 0;
}

static bool nvkm_pmu_ls_ready(struct nvkm_pmu *pmu)
{
	return pmu->ls_ready;
}

static int gm200_devinit_preos_handoff(struct nvkm_devinit *base);

static __attribute__((unused)) int nvkm_devinit_preos(struct nvkm_devinit *init)
{
	if (!init)
		return 0;
	init->subdev.device->preos_calls++;
	return gm200_devinit_preos_handoff(init);
}

/* ==== EXACT KERNEL CODE UNDER TEST ==== */
""" + preos_restart + "\n" + acr_unload + r"""
/* ==== TEST HARNESS ==== */

static void test_preos_restart_guards(void)
{
	struct nvkm_device dev;
	struct nvkm_pmu pmu;
	struct nv50_devinit dinit;

	memset(&dev, 0, sizeof(dev));
	memset(&pmu, 0, sizeof(pmu));
	memset(&dinit, 0, sizeof(dinit));
	dinit.base.subdev.device = &dev;
	dev.pmu = &pmu;
	dev.devinit = &dinit.base;

	/* 1. GP104 with PMU halted after ACR unload (mbox0=0x1d) -> restarts PRE_OS */
	dev.chipset = 0x134;
	dev.pmc_boot0 = 0x134000a1;
	dev.pmu_cpuctl = 0x00000010;
	dev.pmu_mbox0 = 0x0000001d;
	assert(gm200_devinit_preos_restart(&dinit.base) == 0);
	assert(dev.pmu_load_calls == 1);
	assert(dev.last_pmu_type == 0x01);
	assert(dev.last_pmu_post == true);
	assert((dev.pmu_cpuctl & BIT(4)) == 0);

	/* 2. Live PRE_OS already running -> must NOT disturb PMU */
	assert(gm200_devinit_preos_restart(&dinit.base) == 0);
	assert(dev.pmu_load_calls == 1);

	/* 3. Lost / surprise-removed GPU (0xffffffff) -> returns -ENODEV without touching PMU */
	dev.pmc_boot0 = 0xffffffffU;
	dev.pmu_cpuctl = 0x00000010;
	dev.rd_after_lost = 0;
	assert(gm200_devinit_preos_restart(&dinit.base) == -ENODEV);
	assert(dev.pmu_load_calls == 1);
	assert(dev.rd_after_lost == 0);

	/* 4. Non-discrete-Pascal chipsets (Maxwell, Tegra GP10B, Volta, Turing) -> untouched */
	dev.pmc_boot0 = 0x124000a1;
	dev.pmu_cpuctl = 0x00000010;
	u32 skip_chips[] = { 0x124, 0x13b, 0x140, 0x164 };
	for (size_t i = 0; i < sizeof(skip_chips) / sizeof(skip_chips[0]); i++) {
		dev.chipset = skip_chips[i];
		assert(gm200_devinit_preos_restart(&dinit.base) == 0);
		assert(dev.pmu_load_calls == 1);
	}

	/* 5. ACR-managed PMU RTOS -> untouched */
	dev.chipset = 0x134;
	dev.pmu_managed = true;
	assert(gm200_devinit_preos_restart(&dinit.base) == 0);
	assert(dev.pmu_load_calls == 1);
	pmu.ls_ready = true;
	assert(gm200_devinit_preos_handoff(&dinit.base) == 0);
	assert(dev.pmu_load_calls == 1);
	pmu.ls_ready = false;
	dev.pmu_managed = false;

	/* 6. Missing VBIOS PRE_OS entry propagates -EINVAL cleanly */
	dev.pmu_load_ret = -EINVAL;
	assert(gm200_devinit_preos_restart(&dinit.base) == -EINVAL);
	assert(dev.pmu_load_calls == 2);
}

static void test_acr_unload_restarts_preos(void)
{
	struct nvkm_device dev;
	struct nvkm_pmu pmu;
	struct nv50_devinit dinit;
	struct nvkm_acr acr;
	struct nvkm_acr_hsfw unload_pmu = { .falcon_id = NVKM_ACR_HSF_PMU };
	struct nvkm_acr_hsfw unload_sec2 = { .falcon_id = NVKM_ACR_HSF_SEC2 };

	memset(&dev, 0, sizeof(dev));
	memset(&pmu, 0, sizeof(pmu));
	memset(&dinit, 0, sizeof(dinit));
	memset(&acr, 0, sizeof(acr));
	dinit.base.subdev.device = &dev;
	acr.subdev.device = &dev;
	dev.chipset = 0x134;
	dev.pmc_boot0 = 0x134000a1;
	dev.pmu = &pmu;
	dev.devinit = &dinit.base;

	/* The management bit outlives the RTOS on an LS boot. */
	dev.pmu_managed = true;
	/* GP104 unload runs on PMU -> halts PMU with mbox0=0x1d -> immediately restarts PRE_OS */
	acr.done = true;
	acr.unload_fw = &unload_pmu;
	nvkm_acr_unload(&acr);
	assert(acr.done == false);
	assert(acr.hsfw_boots == 1);
	assert(dev.preos_calls == 1);
	assert(dev.pmu_load_calls == 1);
	assert((dev.pmu_cpuctl & BIT(4)) == 0);

	/* Unload on SEC2 does not touch PMU -> does not call devinit_preos */
	acr.done = true;
	acr.unload_fw = &unload_sec2;
	nvkm_acr_unload(&acr);
	assert(dev.preos_calls == 1);

	/* Surprise-removed GPU -> unload does not call devinit_preos */
	dev.pmc_boot0 = 0xffffffffU;
	acr.done = true;
	acr.unload_fw = &unload_pmu;
	nvkm_acr_unload(&acr);
	assert(dev.preos_calls == 1);
}

int main(void)
{
	test_preos_restart_guards();
	test_acr_unload_restarts_preos();
	printf("nouveau-gp10x-preos-tests: ALL PASSED\n");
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
    tmpdir = pathlib.Path(args.out) if args.out else pathlib.Path(tempfile.mkdtemp(prefix="gp10x-preos-"))
    tmpdir.mkdir(parents=True, exist_ok=True)
    c_path = tmpdir / "test_gp10x_preos.c"
    c_path.write_text(src)

    compilers = [c for c in ("clang", "gcc") if shutil.which(c)]
    if not compilers:
        print("no C compiler found", file=sys.stderr)
        return 2

    for cc in compilers:
        bin_path = tmpdir / f"test_gp10x_preos_{cc}"
        cmd = [
            cc, "-O1", "-g", "-Wall", "-Wextra", "-Werror",
            "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
            str(c_path), "-o", str(bin_path),
        ]
        r = subprocess.run(cmd, capture_output=True, text=True)
        if r.returncode != 0:
            print(f"{cc} compile failed:\n{r.stderr}", file=sys.stderr)
            return r.returncode
        r = subprocess.run([str(bin_path)], capture_output=True, text=True)
        if r.returncode != 0:
            print(f"{cc} run failed:\n{r.stdout}\n{r.stderr}", file=sys.stderr)
            return r.returncode
        print(f"[{cc}] {r.stdout.strip()}")

    return 0


if __name__ == "__main__":
    sys.exit(main())
