#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Host tests verifying nvkm_fb, nvkm_pmu, and nvkm_therm do not register
legacy subdev interrupt handlers when func->intr is NULL (preventing
unhandled IRQ_HANDLED storms on Pascal+ GPUs) (Clang + GCC, ASan + UBSan).
"""

import argparse
import pathlib
import shutil
import subprocess
import sys
import tempfile

ROOT = pathlib.Path(__file__).resolve().parents[2]
FB_BASE_C = ROOT / "drivers/gpu/drm/nouveau/nvkm/subdev/fb/base.c"
PMU_BASE_C = ROOT / "drivers/gpu/drm/nouveau/nvkm/subdev/pmu/base.c"
THERM_BASE_C = ROOT / "drivers/gpu/drm/nouveau/nvkm/subdev/therm/base.c"


def extract_block(text: str, start_marker: str, end_marker: str) -> str:
    s = text.find(start_marker)
    if s < 0:
        raise RuntimeError(f"start marker not found: {start_marker!r}")
    e = text.find(end_marker, s)
    if e < 0:
        raise RuntimeError(f"end marker not found: {end_marker!r}")
    return text[s:e]


def build_source(mutation: str | None) -> str:
    fb_txt = FB_BASE_C.read_text()
    pmu_txt = PMU_BASE_C.read_text()
    therm_txt = THERM_BASE_C.read_text()

    fb_block = extract_block(
        fb_txt,
        "static const struct nvkm_subdev_func\nnvkm_fb = {",
        "int\nnvkm_fb_new_(",
    )
    pmu_block = extract_block(
        pmu_txt,
        "static const struct nvkm_subdev_func\nnvkm_pmu = {",
        "int\nnvkm_pmu_new_(",
    )
    therm_block = extract_block(
        therm_txt,
        "static const struct nvkm_subdev_func\nnvkm_therm = {",
        "int\nnvkm_therm_new_(",
    )

    if mutation == "keep-fb-null-intr":
        old = "func->intr ? &nvkm_fb : &nvkm_fb_nointr"
        new = "&nvkm_fb"
        assert old in fb_block, "mutation target missing"
        fb_block = fb_block.replace(old, new, 1)
    elif mutation == "keep-pmu-null-intr":
        old = "nvkm_subdev_ctor(&nvkm_pmu_nointr, device, type, inst, &pmu->subdev);"
        new = "nvkm_subdev_ctor(&nvkm_pmu, device, type, inst, &pmu->subdev);"
        assert old in pmu_block, "mutation target missing"
        pmu_block = pmu_block.replace(old, new, 1)
    elif mutation == "keep-therm-null-intr":
        old = "func->intr ? &nvkm_therm : &nvkm_therm_nointr"
        new = "&nvkm_therm"
        assert old in therm_block, "mutation target missing"
        therm_block = therm_block.replace(old, new, 1)
    elif mutation is not None:
        raise ValueError(f"unknown mutation: {mutation}")

    harness = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uint32_t u32;
typedef uint64_t u64;

enum nvkm_subdev_type {
	NVKM_SUBDEV_FB = 1,
	NVKM_SUBDEV_PMU = 2,
	NVKM_SUBDEV_THERM = 3,
};

struct nvkm_device {
	const char *cfgopt;
};

struct nvkm_subdev;
struct nvkm_subdev_func {
	void *(*dtor)(struct nvkm_subdev *);
	void (*preinit)(struct nvkm_subdev *);
	int (*oneinit)(struct nvkm_subdev *);
	int (*init)(struct nvkm_subdev *);
	int (*fini)(struct nvkm_subdev *, bool);
	void (*intr)(struct nvkm_subdev *);
};

struct nvkm_subdev {
	const struct nvkm_subdev_func *func;
	struct nvkm_device *device;
	enum nvkm_subdev_type type;
	int inst;
	const char *name;
};

static void nvkm_subdev_ctor(const struct nvkm_subdev_func *func,
			     struct nvkm_device *device,
			     enum nvkm_subdev_type type, int inst,
			     struct nvkm_subdev *subdev)
{
	subdev->func = func;
	subdev->device = device;
	subdev->type = type;
	subdev->inst = inst;
	subdev->name = "mock";
}

#define IS_ERR(p) ((p) == NULL)
#define PTR_ERR(p) (-ENOENT)
#define mutex_init(m) ((void)(m))
#define spin_lock_init(l) ((void)(l))
#define INIT_WORK(w, fn) ((void)(w), (void)(fn))
#define init_waitqueue_head(w) ((void)(w))
#define init_completion(c) ((void)(c))
#define nvkm_alarm_init(a, fn) ((void)(a), (void)(fn))

static long nvkm_longopt(const char *opt, const char *name, long def)
{
	(void)opt;
	(void)name;
	return def;
}

static bool nvkm_boolopt(const char *opt, const char *name, bool def)
{
	(void)opt;
	(void)name;
	return def;
}

/* ---- Mock FB ---- */
struct nvkm_fb;
struct nvkm_fb_func {
	struct { int regions; } tile;
	int default_bigpage;
	void (*intr)(struct nvkm_fb *);
};

struct nvkm_fb {
	struct nvkm_subdev subdev;
	const struct nvkm_fb_func *func;
	struct { int regions; } tile;
	int page;
	struct { int mutex; } tags;
};

static void *nvkm_fb_dtor(struct nvkm_subdev *s) { return s; }
static void nvkm_fb_preinit(struct nvkm_subdev *s) { (void)s; }
static int nvkm_fb_oneinit(struct nvkm_subdev *s) { (void)s; return 0; }
static int nvkm_fb_init(struct nvkm_subdev *s) { (void)s; return 0; }
static void nvkm_fb_intr(struct nvkm_subdev *s) { (void)s; }

/* ---- Mock PMU ---- */
struct nvkm_pmu;
struct nvkm_pmu_func {
	const void *flcn;
	void (*intr)(struct nvkm_pmu *);
};
struct nvkm_pmu_fwif {
	int version;
	int (*load)(struct nvkm_pmu *, int, const struct nvkm_pmu_fwif *);
	const struct nvkm_pmu_func *func;
};
struct nvkm_pmu {
	struct nvkm_subdev subdev;
	const struct nvkm_pmu_func *func;
	struct { int mutex; } send;
	struct { int work; int wait; } recv;
	int falcon;
	int qmgr;
	int hpq;
	int lpq;
	int msgq;
	int wpr_ready;
};

static void *nvkm_pmu_dtor(struct nvkm_subdev *s) { return s; }
static int nvkm_pmu_oneinit(struct nvkm_subdev *s) { (void)s; return 0; }
static int nvkm_pmu_init(struct nvkm_subdev *s) { (void)s; return 0; }
static int nvkm_pmu_fini(struct nvkm_subdev *s, bool suspend) { (void)s; (void)suspend; return 0; }
static void nvkm_pmu_intr(struct nvkm_subdev *s) { (void)s; }
static void nvkm_pmu_recv(void) {}

static const struct nvkm_pmu_fwif *
nvkm_firmware_load(struct nvkm_subdev *s, const struct nvkm_pmu_fwif *fwif,
		   const char *name, struct nvkm_pmu *pmu)
{
	(void)s;
	(void)name;
	(void)pmu;
	return fwif;
}

static int nvkm_falcon_ctor(const void *flcn, struct nvkm_subdev *s,
			    const char *name, u32 addr, int *out)
{
	(void)flcn; (void)s; (void)name; (void)addr; *out = 1;
	return 0;
}
static int nvkm_falcon_qmgr_new(int *f, int *q) { (void)f; *q = 1; return 0; }
static int nvkm_falcon_cmdq_new(int q, const char *n, int *c) { (void)q; (void)n; *c = 1; return 0; }
static int nvkm_falcon_msgq_new(int q, const char *n, int *m) { (void)q; (void)n; *m = 1; return 0; }

/* ---- Mock THERM ---- */
struct nvkm_therm;
struct nvkm_therm_func {
	void (*intr)(struct nvkm_therm *);
};
struct nvkm_therm {
	struct nvkm_subdev subdev;
	const struct nvkm_therm_func *func;
	int alarm;
	int lock;
	struct { int alarm_program_lock; } sensor;
	void (*fan_get)(void);
	void (*fan_set)(void);
	void (*attr_get)(void);
	void (*attr_set)(void);
	int mode;
	int suspend;
	int last_eff_temp;
	bool clkgating_enabled;
};

static void *nvkm_therm_dtor(struct nvkm_subdev *s) { return s; }
static int nvkm_therm_oneinit(struct nvkm_subdev *s) { (void)s; return 0; }
static int nvkm_therm_init(struct nvkm_subdev *s) { (void)s; return 0; }
static int nvkm_therm_fini(struct nvkm_subdev *s, bool suspend) { (void)s; (void)suspend; return 0; }
static void nvkm_therm_intr(struct nvkm_subdev *s) { (void)s; }
static void nvkm_therm_alarm(void) {}
static void nvkm_therm_fan_user_get(void) {}
static void nvkm_therm_fan_user_set(void) {}
static void nvkm_therm_attr_get(void) {}
static void nvkm_therm_attr_set(void) {}

/* ---- Extracted kernel code under test ---- */
""" + fb_block + "\n" + pmu_block + "\n" + therm_block + r"""

/* ---- Simulate nvkm_intr_subdev_add_dev + storm-protection check ---- */
struct mock_mc_intr {
	u32 mask;
	u32 stat;
	struct nvkm_subdev *subdev;
	u32 subdev_mask;
	int calls;
};

static void sim_add_legacy(struct mock_mc_intr *mc, struct nvkm_subdev *sd, u32 bitmask)
{
	/* Matches drivers/gpu/drm/nouveau/nvkm/core/intr.c:nvkm_intr_subdev_add_dev */
	if (!sd || !sd->func->intr)
		return;
	mc->subdev = sd;
	mc->subdev_mask = bitmask;
	mc->mask |= bitmask;
}

static bool sim_irq_fire(struct mock_mc_intr *mc, u32 hw_pending)
{
	bool handled = false;

	mc->stat = hw_pending & mc->mask;
	if (!mc->stat)
		return false;

	if (mc->subdev && (mc->stat & mc->subdev_mask)) {
		mc->subdev->func->intr(mc->subdev);
		mc->calls++;
		/* Matches nvkm_intr_subdev(): unconditionally returns IRQ_HANDLED */
		handled = true;
	}

	if (!handled)
		mc->mask &= ~mc->stat;
	return handled;
}

static void dummy_fb_intr(struct nvkm_fb *fb) { (void)fb; }
static void dummy_pmu_intr(struct nvkm_pmu *pmu) { (void)pmu; }
static void dummy_therm_intr(struct nvkm_therm *therm) { (void)therm; }

int main(void)
{
	struct nvkm_device dev = { .cfgopt = "" };

	/* 1. FB: gp102_fb has func->intr == NULL; gf100_fb has func->intr != NULL */
	{
		struct nvkm_fb_func gp102_fb_func = { .intr = NULL };
		struct nvkm_fb_func gf100_fb_func = { .intr = dummy_fb_intr };
		struct nvkm_fb fb_pascal = { 0 }, fb_fermi = { 0 };
		struct mock_mc_intr mc = { 0 };

		assert(nvkm_fb_ctor(&gp102_fb_func, &dev, NVKM_SUBDEV_FB, 0, &fb_pascal) == 0);
		assert(fb_pascal.subdev.func->intr == NULL);
		sim_add_legacy(&mc, &fb_pascal.subdev, 0x08002000U);
		assert((mc.mask & 0x08002000U) == 0);
		/* Even if bit 13 (NV_PMC_INTR_PFB) is latched, no storm can occur. */
		assert(sim_irq_fire(&mc, 0x00002000U) == false);
		assert(mc.calls == 0);
		/* Even if debug=debug unmasked all bits, storm-blocker clears bit 13 on first IRQ. */
		mc.mask = 0xffffffffU;
		assert(sim_irq_fire(&mc, 0x00002000U) == false);
		assert((mc.mask & 0x00002000U) == 0);

		assert(nvkm_fb_ctor(&gf100_fb_func, &dev, NVKM_SUBDEV_FB, 0, &fb_fermi) == 0);
		assert(fb_fermi.subdev.func->intr == nvkm_fb_intr);
	}

	/* 2. PMU: gp102_pmu has func->intr == NULL; gm107_pmu has func->intr != NULL */
	{
		struct nvkm_pmu_func gp102_pmu_func = { .intr = NULL };
		struct nvkm_pmu_func gm107_pmu_func = { .intr = dummy_pmu_intr };
		struct nvkm_pmu_fwif fw_gp102 = { .version = -1, .func = &gp102_pmu_func };
		struct nvkm_pmu_fwif fw_gm107 = { .version = 0, .func = &gm107_pmu_func };
		struct nvkm_pmu pmu_pascal = { 0 }, pmu_maxwell = { 0 };
		struct mock_mc_intr mc = { 0 };

		assert(nvkm_pmu_ctor(&fw_gp102, &dev, NVKM_SUBDEV_PMU, 0, &pmu_pascal) == 0);
		assert(pmu_pascal.subdev.func->intr == NULL);
		sim_add_legacy(&mc, &pmu_pascal.subdev, 0x01000000U);
		assert((mc.mask & 0x01000000U) == 0);

		assert(nvkm_pmu_ctor(&fw_gm107, &dev, NVKM_SUBDEV_PMU, 0, &pmu_maxwell) == 0);
		assert(pmu_maxwell.subdev.func->intr == nvkm_pmu_intr);
	}

	/* 3. THERM: gp100_therm has func->intr == NULL; g84_therm has func->intr != NULL */
	{
		struct nvkm_therm_func gp100_therm_func = { .intr = NULL };
		struct nvkm_therm_func g84_therm_func = { .intr = dummy_therm_intr };
		struct nvkm_therm therm_pascal = { 0 }, therm_g84 = { 0 };
		struct mock_mc_intr mc = { 0 };

		nvkm_therm_ctor(&therm_pascal, &dev, NVKM_SUBDEV_THERM, 0, &gp100_therm_func);
		assert(therm_pascal.subdev.func->intr == NULL);
		sim_add_legacy(&mc, &therm_pascal.subdev, 0x00040000U);
		assert((mc.mask & 0x00040000U) == 0);

		nvkm_therm_ctor(&therm_g84, &dev, NVKM_SUBDEV_THERM, 0, &g84_therm_func);
		assert(therm_g84.subdev.func->intr == nvkm_therm_intr);
	}

	printf("PASS nouveau-gp10x-null-intr-tests (FB + PMU + THERM)\n");
	return 0;
}
"""
    return harness


def run_compiler(cc: str, src: pathlib.Path, out_bin: pathlib.Path) -> int:
    cmd = [
        cc,
        "-std=gnu11",
        "-O2",
        "-g",
        "-Wall",
        "-Wextra",
        "-Werror",
        "-Wno-unused-function",
        "-Wno-unused-const-variable",
        "-fsanitize=address,undefined",
        "-fno-omit-frame-pointer",
        str(src),
        "-o",
        str(out_bin),
    ]
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode != 0:
        print(f"{cc} compile failed:\n{r.stderr}", file=sys.stderr)
        return r.returncode
    r = subprocess.run([str(out_bin)], capture_output=True, text=True)
    if r.returncode != 0:
        print(f"{cc} run failed:\n{r.stdout}\n{r.stderr}", file=sys.stderr)
        return r.returncode
    print(f"[{cc}] {r.stdout.strip()}")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", help="Optional output directory for artifacts")
    ap.add_argument("--mutation", default=None)
    args = ap.parse_args()

    src_text = build_source(args.mutation)
    with tempfile.TemporaryDirectory(prefix="nvkm-null-intr-") as td:
        tdir = pathlib.Path(args.out) if args.out else pathlib.Path(td)
        tdir.mkdir(parents=True, exist_ok=True)
        src = tdir / "test_null_intr.c"
        src.write_text(src_text)

        compilers = [c for c in ("clang", "gcc") if shutil.which(c)]
        if not compilers:
            print("neither clang nor gcc found", file=sys.stderr)
            return 2
        for cc in compilers:
            rc = run_compiler(cc, src, tdir / f"test_null_intr_{cc}")
            if rc != 0:
                return rc
    return 0


if __name__ == "__main__":
    sys.exit(main())
