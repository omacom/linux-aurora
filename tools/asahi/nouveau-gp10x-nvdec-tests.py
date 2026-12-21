#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Host tests for GP102-GP108 NVDEC ACR LS boot, WPR in-image bootloader layout,
NVDEC context binding, and unprivileged NVDEC engine context mapping
(Clang + GCC, ASan + UBSan).
"""

import argparse
import pathlib
import shutil
import subprocess
import sys
import tempfile

ROOT = pathlib.Path(__file__).resolve().parents[2]
ACR_BASE_C = ROOT / "drivers/gpu/drm/nouveau/nvkm/subdev/acr/base.c"
ACR_GP102_C = ROOT / "drivers/gpu/drm/nouveau/nvkm/subdev/acr/gp102.c"
NVDEC_BASE_C = ROOT / "drivers/gpu/drm/nouveau/nvkm/engine/nvdec/base.c"
NVDEC_GP102_C = ROOT / "drivers/gpu/drm/nouveau/nvkm/engine/nvdec/gp102.c"
NVDEC_GM107_C = ROOT / "drivers/gpu/drm/nouveau/nvkm/engine/nvdec/gm107.c"
NVDEC_GA102_C = ROOT / "drivers/gpu/drm/nouveau/nvkm/engine/nvdec/ga102.c"
FIFO_GK104_C = ROOT / "drivers/gpu/drm/nouveau/nvkm/engine/fifo/gk104.c"
FIFO_CHAN_C = ROOT / "drivers/gpu/drm/nouveau/nvkm/engine/fifo/chan.c"


def extract_block(text: str, start_marker: str, end_marker: str) -> str:
    s = text.find(start_marker)
    if s < 0:
        raise RuntimeError(f"start marker not found: {start_marker!r}")
    e = text.find(end_marker, s)
    if e < 0:
        raise RuntimeError(f"end marker not found: {end_marker!r}")
    return text[s:e]


def check_static_invariants() -> None:
    """Verify sclass sentinel termination across nvdec engine implementations."""
    for path in (NVDEC_GM107_C, NVDEC_GA102_C, NVDEC_GP102_C):
        txt = path.read_text()
        if ".sclass = {" not in txt:
            raise AssertionError(f"{path.name}: missing .sclass table")
        block = extract_block(txt, ".sclass = {", "\t},")
        if "{}" not in block:
            raise AssertionError(f"{path.name}: .sclass table missing {{}} sentinel")


def build_source(mutation: str | None) -> str:
    acr_base_txt = ACR_BASE_C.read_text()
    acr_gp102_txt = ACR_GP102_C.read_text()
    nvdec_base_txt = NVDEC_BASE_C.read_text()
    nvdec_gp102_txt = NVDEC_GP102_C.read_text()
    fifo_gk104_txt = FIFO_GK104_C.read_text()
    fifo_chan_txt = FIFO_CHAN_C.read_text()

    acr_lsf_image_fn = extract_block(
        acr_base_txt,
        "u64\nnvkm_acr_lsf_image(",
        "bool\nnvkm_acr_managed_falcon(",
    )
    acr_wpr_patch_fn = extract_block(
        acr_gp102_txt,
        "#define GP102_ACR_MAX_LSF",
        "int\ngp102_acr_wpr_build_lsb(",
    )
    acr_wpr_layout_fn = extract_block(
        acr_gp102_txt,
        "u32\ngp102_acr_wpr_layout(",
        "int\ngp102_acr_wpr_parse(",
    )
    nvdec_cclass_fn = extract_block(
        nvdec_base_txt,
        "#define NVKM_NVDEC_CTX_SIZE",
        "static const struct nvkm_object_func",
    )
    nvdec_gp102_fns = extract_block(
        nvdec_gp102_txt,
        "#define GP102_NVDEC_BLD_SIZE",
        "static const struct nvkm_nvdec_fwif",
    )
    fifo_ectx_ctor_fn = extract_block(
        fifo_gk104_txt,
        "int\ngk104_ectx_ctor(",
        "/*TODO: clean this up */",
    )
    fifo_force_cgrp_fn = extract_block(
        fifo_chan_txt,
        "static bool\nnvkm_chan_force_cgrp(",
        "int\nnvkm_chan_new_(",
    )

    if mutation == "drop-pmu-ls-gate":
        old = "if (!nvkm_pmu_has_ls_fw(nvdec->engine.subdev.device->pmu))\n\t\treturn -ENOENT;"
        new = "if (0 && !nvkm_pmu_has_ls_fw(nvdec->engine.subdev.device->pmu))\n\t\treturn -ENOENT;"
        assert old in nvdec_gp102_fns, "mutation target missing"
        nvdec_gp102_fns = nvdec_gp102_fns.replace(old, new, 1)
    elif mutation == "drop-wpr-image-check":
        old = "if (!image) {"
        new = "if (0 && !image) {"
        assert old in nvdec_gp102_fns, "mutation target missing"
        nvdec_gp102_fns = nvdec_gp102_fns.replace(old, new, 1)
    elif mutation == "drop-dma-base-hi":
        old = "nvkm_falcon_wr32(falcon, 0x128, upper_32_bits(image >> 8));"
        new = "/* dropped high DMA base write */"
        assert old in nvdec_gp102_fns, "mutation target missing"
        nvdec_gp102_fns = nvdec_gp102_fns.replace(old, new, 1)
    elif mutation == "drop-dma-base-readback":
        old = "if (nvkm_falcon_rd32(falcon, 0x110) != base) {"
        new = "if (0 && nvkm_falcon_rd32(falcon, 0x110) != base) {"
        assert old in nvdec_gp102_fns, "mutation target missing"
        nvdec_gp102_fns = nvdec_gp102_fns.replace(old, new, 1)
    elif mutation == "drop-fini-owner-guard":
        old = "if (falcon->user != subdev)\n\t\treturn;"
        new = "if (0 && falcon->user != subdev)\n\t\treturn;"
        assert old in nvdec_gp102_fns, "mutation target missing"
        nvdec_gp102_fns = nvdec_gp102_fns.replace(old, new, 1)
    elif mutation == "drop-in-image-bld-tail":
        old = "lsfw->offset.bld = lsfw->offset.img + lsfw->img.size -\n\t\t\t\t\t   lsfw->func->bld_size;"
        new = "lsfw->offset.bld = lsfw->offset.img;"
        assert old in acr_wpr_layout_fn, "mutation target missing"
        acr_wpr_layout_fn = acr_wpr_layout_fn.replace(old, new, 1)
    elif mutation == "drop-in-image-bld-underflow-guard":
        old = "lsfw->img.size >= lsfw->func->bld_size"
        new = "1"
        assert old in acr_wpr_layout_fn, "mutation target missing"
        acr_wpr_layout_fn = acr_wpr_layout_fn.replace(old, new, 1)
    elif mutation == "drop-bld-patch-null-guard":
        old = "if (lsfw->func->bld_patch)\n\t\t\t\tlsfw->func->bld_patch(acr, lsb.tail.bl_data_off, adjust);"
        new = "assert(lsfw->func->bld_patch != NULL);\n\t\t\tlsfw->func->bld_patch(acr, lsb.tail.bl_data_off, adjust);"
        assert old in acr_wpr_patch_fn, "mutation target missing"
        acr_wpr_patch_fn = acr_wpr_patch_fn.replace(old, new, 1)
    elif mutation == "keep-nvdec-ctx-priv":
        old = ".priv = engn->engine->subdev.type != NVKM_ENGINE_NVDEC,"
        new = ".priv = true,"
        assert old in fifo_ectx_ctor_fn, "mutation target missing"
        fifo_ectx_ctor_fn = fifo_ectx_ctor_fn.replace(old, new, 1)
    elif mutation == "drop-falcon-rm":
        old = "nvkm_falcon_wr32(falcon, 0x084, nvkm_rd32(subdev->device, 0x000000));"
        new = "/* dropped FALCON_RM write */"
        assert old in nvdec_gp102_fns, "mutation target missing"
        nvdec_gp102_fns = nvdec_gp102_fns.replace(old, new, 1)
    elif mutation == "drop-cg-prod":
        old = "nvkm_falcon_wr32(falcon, 0x134, 0x00020008);"
        new = "/* dropped FALCON_CG2 prod write */"
        assert old in nvdec_gp102_fns, "mutation target missing"
        nvdec_gp102_fns = nvdec_gp102_fns.replace(old, new, 1)
    elif mutation == "keep-pascal-nvdec-tsg":
        old = "device->card_type == GP100"
        new = "0 && device->card_type == GP100"
        assert old in fifo_force_cgrp_fn, "mutation target missing"
        fifo_force_cgrp_fn = fifo_force_cgrp_fn.replace(old, new, 1)
    elif mutation is not None:
        raise ValueError(f"unknown mutation: {mutation}")

    harness = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int64_t s64;

#define BIT_ULL(nr) (1ULL << (nr))
#define ALIGN(x, a) (((x) + ((a) - 1)) & ~((a) - 1))
#define IS_ALIGNED(x, a) (((x) & ((a) - 1)) == 0)
#define nvkm_memory_size(mem) ((mem)->size)
#define lower_32_bits(n) ((u32)((n) & 0xffffffffU))
#define upper_32_bits(n) ((u32)(((n) >> 16) >> 16))
#define container_of(ptr, type, member) \
	((type *)((char *)(ptr) - offsetof(type, member)))

struct list_head {
	struct list_head *next, *prev;
};

static inline void INIT_LIST_HEAD(struct list_head *list)
{
	list->next = list;
	list->prev = list;
}

static inline void list_add_tail(struct list_head *entry, struct list_head *head)
{
	struct list_head *prev = head->prev;
	entry->next = head;
	entry->prev = prev;
	prev->next = entry;
	head->prev = entry;
}

#define list_for_each_entry(pos, head, member) \
	for (pos = container_of((head)->next, typeof(*pos), member); \
	     &pos->member != (head); \
	     pos = container_of(pos->member.next, typeof(*pos), member))

enum nvkm_subdev_type {
	NVKM_ENGINE_GR = 1,
	NVKM_ENGINE_CE = 2,
	NVKM_ENGINE_NVDEC = 3,
};

enum nvkm_acr_lsf_id {
	NVKM_ACR_LSF_PMU = 0,
	NVKM_ACR_LSF_SEC2 = 7,
	NVKM_ACR_LSF_NVDEC = 8,
};

#define NVKM_ACR_LSF_LOAD_CODE_AT_0 0x00000001
#define NVKM_ACR_LSF_DMACTL_REQ_CTX 0x00000004
#define NVC2B0_VIDEO_DECODER 0x0000c2b0
#define WPR_HEADER_V1_FALCON_ID_INVALID 0xffffffffU

struct nvkm_pmu {
	bool ls_fw;
};

enum nvkm_device_type {
	GM200 = 0x120,
	GP100 = 0x130,
	TU102 = 0x160,
};

struct nvkm_acr;
struct nvkm_device {
	enum nvkm_device_type card_type;
	u32 pmc_boot_0;
	struct nvkm_acr *acr;
	struct nvkm_pmu *pmu;
};

struct nvkm_subdev {
	struct nvkm_device *device;
	enum nvkm_subdev_type type;
};

struct nvkm_engine {
	struct nvkm_subdev subdev;
};

struct nvkm_falcon_func {
	int dummy;
};

static const struct nvkm_falcon_func gm107_nvdec_flcn;

struct nvkm_falcon {
	struct nvkm_subdev *user;
};

struct nvkm_sclass {
	int minver;
	int maxver;
	u32 oclass;
};

struct nvkm_nvdec;
struct nvkm_nvdec_func {
	const struct nvkm_falcon_func *flcn;
	int (*init)(struct nvkm_nvdec *);
	void (*fini)(struct nvkm_nvdec *);
	struct nvkm_sclass sclass[];
};

struct nvkm_acr_lsfw;
struct nvkm_acr_lsf_func {
	u32 flags;
	u32 bld_size;
	void (*bld_write)(struct nvkm_acr *, u32, struct nvkm_acr_lsfw *);
	void (*bld_patch)(struct nvkm_acr *, u32, s64);
};

struct nvkm_nvdec_fwif {
	int version;
	int (*load)(struct nvkm_nvdec *, int, const struct nvkm_nvdec_fwif *);
	const struct nvkm_nvdec_func *func;
	const struct nvkm_acr_lsf_func *acr;
};

struct nvkm_nvdec {
	struct nvkm_engine engine;
	struct nvkm_falcon falcon;
	const struct nvkm_nvdec_func *func;
};

struct nvkm_acr_lsfw {
	const struct nvkm_acr_lsf_func *func;
	enum nvkm_acr_lsf_id id;
	struct {
		u32 size;
	} img;
	struct {
		u32 lsb;
		u32 img;
		u32 bld;
	} offset;
	u32 bl_data_size;
	struct list_head head;
};

struct nvkm_acr_lsf {
	const struct nvkm_acr_lsf_func *func;
	struct nvkm_falcon *falcon;
	enum nvkm_acr_lsf_id id;
	u32 img;
	struct list_head head;
};

struct nvkm_memory {
	u8 *buf;
	u64 size;
};

struct nvkm_acr {
	struct nvkm_subdev subdev;
	struct nvkm_memory *wpr;
	u64 wpr_start;
	struct list_head lsfw;
	struct list_head lsf;
};

struct wpr_header_v1 {
	u32 falcon_id;
	u32 lsb_offset;
	u32 bootstrap_owner;
	u32 lazy_bootstrap;
	u32 bin_version;
	u32 status;
};

struct lsb_header_tail {
	u32 ucode_off;
	u32 ucode_size;
	u32 data_size;
	u32 bl_code_size;
	u32 bl_imem_off;
	u32 bl_data_off;
	u32 bl_data_size;
	u32 app_code_off;
	u32 app_code_size;
	u32 app_data_off;
	u32 app_data_size;
	u32 flags;
};

struct lsb_header_v1 {
	u8 signature[64];
	struct lsb_header_tail tail;
};

struct nvkm_gpuobj {
	u64 size;
};

struct nvkm_object {
	struct nvkm_engine *engine;
};

struct nvkm_vmm {
	int dummy;
};

struct nvkm_vma {
	u64 addr;
};

struct nvkm_vctx {
	struct nvkm_vmm *vmm;
	struct nvkm_vma *vma;
	struct nvkm_gpuobj *inst;
};

struct nvkm_engn {
	struct nvkm_engine *engine;
	struct list_head head;
};

struct nvkm_fifo_func {
	struct {
		bool force;
	} cgrp;
};

struct nvkm_fifo {
	const struct nvkm_fifo_func *func;
	struct nvkm_engine engine;
};

struct nvkm_runl {
	struct nvkm_fifo *fifo;
	struct list_head engns;
};

#define nvkm_runl_foreach_engn(engn, runl) \
	list_for_each_entry((engn), &(runl)->engns, head)

#define nvkm_runl_find_engn(engn, runl, cond) ({ \
	struct nvkm_engn *__found = NULL; \
	nvkm_runl_foreach_engn((engn), (runl)) { \
		if (cond) { \
			__found = (engn); \
			break; \
		} \
	} \
	__found; \
})

struct gf100_vmm_map_v0 {
	u8 priv;
};

/* Mock state */
static int g_falcon_get_ret;
static int g_falcon_get_calls;
static int g_falcon_put_calls;
static int g_falcon_start_calls;
static int g_bootstrap_ret;
static u64 g_bootstrap_mask;
static u32 g_reg_014;
static u32 g_reg_048;
static u32 g_reg_084;
static u32 g_reg_110;
static u32 g_reg_128;
static u32 g_reg_134;
static u32 g_reg_674;
static bool g_reg_084_written;
static bool g_reg_110_written;
static bool g_reg_128_written;
static bool g_reg_134_written;
static bool g_reg_674_written;
static bool g_reg_110_corrupt_readback;
static bool g_mmio_touched;
static int g_lsfw_load_calls;
static int g_lsfw_load_id;
static const char *g_lsfw_load_path;
static int g_bld_patch_calls;
static u32 g_bld_patch_off;
static s64 g_bld_patch_adj;
static u32 g_gpuobj_new_size;
static int g_gpuobj_new_align;
static bool g_gpuobj_new_zero;
static int g_vmm_map_calls;
static u8 g_vmm_map_priv;
static int g_err_count;

static void reset_mocks(void)
{
	g_falcon_get_ret = 0;
	g_falcon_get_calls = 0;
	g_falcon_put_calls = 0;
	g_falcon_start_calls = 0;
	g_bootstrap_ret = 0;
	g_bootstrap_mask = 0;
	g_reg_014 = 0;
	g_reg_048 = 0;
	g_reg_084 = 0;
	g_reg_110 = 0;
	g_reg_128 = 0;
	g_reg_134 = 0;
	g_reg_674 = 0xffffffffU;
	g_reg_084_written = false;
	g_reg_110_written = false;
	g_reg_128_written = false;
	g_reg_134_written = false;
	g_reg_674_written = false;
	g_reg_110_corrupt_readback = false;
	g_mmio_touched = false;
	g_lsfw_load_calls = 0;
	g_lsfw_load_id = -1;
	g_lsfw_load_path = NULL;
	g_bld_patch_calls = 0;
	g_bld_patch_off = 0;
	g_bld_patch_adj = 0;
	g_gpuobj_new_size = 0;
	g_gpuobj_new_align = 0;
	g_gpuobj_new_zero = false;
	g_vmm_map_calls = 0;
	g_vmm_map_priv = 0xff;
	g_err_count = 0;
}

#define nvkm_error(s, fmt, ...) do { (void)(s); g_err_count++; } while (0)
#define nvkm_debug(s, fmt, ...) do { (void)(s); } while (0)

static void wpr_header_v1_dump(struct nvkm_subdev *s, const struct wpr_header_v1 *h)
{
	(void)s; (void)h;
}

static void lsb_header_v1_dump(struct nvkm_subdev *s, const struct lsb_header_v1 *h)
{
	(void)s; (void)h;
}

static void nvkm_robj(struct nvkm_memory *mem, u64 off, void *data, u32 size)
{
	assert(off + size <= mem->size);
	memcpy(data, mem->buf + off, size);
}

static bool nvkm_pmu_has_ls_fw(struct nvkm_pmu *pmu)
{
	return pmu && pmu->ls_fw;
}

static int nvkm_falcon_get(struct nvkm_falcon *falcon, struct nvkm_subdev *subdev)
{
	g_falcon_get_calls++;
	if (g_falcon_get_ret)
		return g_falcon_get_ret;
	falcon->user = subdev;
	return 0;
}

static void nvkm_falcon_put(struct nvkm_falcon *falcon, struct nvkm_subdev *subdev)
{
	g_falcon_put_calls++;
	if (falcon->user == subdev)
		falcon->user = NULL;
}

static void nvkm_falcon_start(struct nvkm_falcon *falcon)
{
	(void)falcon;
	g_mmio_touched = true;
	g_falcon_start_calls++;
}

static u32 nvkm_falcon_rd32(struct nvkm_falcon *falcon, u32 addr)
{
	(void)falcon;
	g_mmio_touched = true;
	if (addr == 0x110)
		return g_reg_110_corrupt_readback ? (g_reg_110 ^ 0x1U) : g_reg_110;
	if (addr == 0x128)
		return g_reg_128;
	if (addr == 0x048)
		return g_reg_048;
	return 0;
}

static __attribute__((unused)) u32 nvkm_rd32(struct nvkm_device *device, u32 addr)
{
	if (addr == 0x000000)
		return device->pmc_boot_0;
	return 0;
}

static void nvkm_falcon_wr32(struct nvkm_falcon *falcon, u32 addr, u32 val)
{
	(void)falcon;
	g_mmio_touched = true;
	if (addr == 0x014)
		g_reg_014 = val;
	else if (addr == 0x048)
		g_reg_048 = val;
	else if (addr == 0x084) {
		g_reg_084 = val;
		g_reg_084_written = true;
	} else if (addr == 0x110) {
		g_reg_110 = val;
		g_reg_110_written = true;
	} else if (addr == 0x128) {
		g_reg_128 = val;
		g_reg_128_written = true;
	} else if (addr == 0x134) {
		g_reg_134 = val;
		g_reg_134_written = true;
	} else if (addr == 0x674) {
		g_reg_674 = val;
		g_reg_674_written = true;
	}
}

static void nvkm_falcon_mask(struct nvkm_falcon *falcon, u32 addr, u32 mask, u32 val)
{
	u32 cur = nvkm_falcon_rd32(falcon, addr);
	nvkm_falcon_wr32(falcon, addr, (cur & ~mask) | (val & mask));
}

static int nvkm_acr_bootstrap_falcons(struct nvkm_device *device, unsigned long mask)
{
	(void)device;
	g_bootstrap_mask = mask;
	return g_bootstrap_ret;
}

static int nvkm_acr_lsfw_load_sig_image_desc_v1(struct nvkm_subdev *subdev,
						struct nvkm_falcon *falcon,
						enum nvkm_acr_lsf_id id,
						const char *path, int ver,
						const struct nvkm_acr_lsf_func *func)
{
	(void)subdev; (void)falcon; (void)ver; (void)func;
	g_lsfw_load_calls++;
	g_lsfw_load_id = id;
	g_lsfw_load_path = path;
	return 0;
}

static int nvkm_gpuobj_new(struct nvkm_device *dev, u32 size, int align, bool zero,
			   struct nvkm_gpuobj *parent, struct nvkm_gpuobj **pgpuobj)
{
	static struct nvkm_gpuobj fake_obj;
	(void)dev; (void)parent;
	g_gpuobj_new_size = size;
	g_gpuobj_new_align = align;
	g_gpuobj_new_zero = zero;
	fake_obj.size = size;
	*pgpuobj = &fake_obj;
	return 0;
}

static int nvkm_vmm_get(struct nvkm_vmm *vmm, u8 page, u64 size, struct nvkm_vma **pvma)
{
	static struct nvkm_vma fake_vma;
	(void)vmm; (void)page; (void)size;
	fake_vma.addr = 0x100000ULL;
	*pvma = &fake_vma;
	return 0;
}

static int nvkm_memory_map(struct nvkm_gpuobj *inst, u64 off, struct nvkm_vmm *vmm,
			   struct nvkm_vma *vma, void *argv, u32 argc)
{
	struct gf100_vmm_map_v0 *args = argv;
	(void)inst; (void)off; (void)vmm; (void)vma;
	assert(argc == sizeof(*args));
	g_vmm_map_calls++;
	g_vmm_map_priv = args->priv;
	return 0;
}

/* Extracted kernel functions under test */
""" + acr_lsf_image_fn + "\n" + acr_wpr_patch_fn + "\n" + acr_wpr_layout_fn + "\n" + nvdec_cclass_fn + "\n" + nvdec_gp102_fns + "\n" + fifo_ectx_ctor_fn + "\n" + fifo_force_cgrp_fn + r"""

static void dummy_bld_write(struct nvkm_acr *acr, u32 off, struct nvkm_acr_lsfw *lsfw)
{
	(void)acr; (void)off; (void)lsfw;
}

static void mock_bld_patch(struct nvkm_acr *acr, u32 off, s64 adjust)
{
	(void)acr;
	g_bld_patch_calls++;
	g_bld_patch_off = off;
	g_bld_patch_adj = adjust;
}

static void test_acr_lsf_image_lookup(void)
{
	struct nvkm_device dev = { 0 };
	struct nvkm_acr acr = { 0 };
	struct nvkm_acr_lsf lsf_pmu = { .id = NVKM_ACR_LSF_PMU, .img = 0x1000 };
	struct nvkm_acr_lsf lsf_nvdec = { .id = NVKM_ACR_LSF_NVDEC, .img = 0x18000 };
	struct nvkm_acr_lsf lsf_zero = { .id = NVKM_ACR_LSF_SEC2, .img = 0 };

	/* No ACR attached */
	assert(nvkm_acr_lsf_image(&dev, NVKM_ACR_LSF_NVDEC) == 0);

	INIT_LIST_HEAD(&acr.lsf);
	acr.wpr_start = 0x1ff800000ULL;
	list_add_tail(&lsf_pmu.head, &acr.lsf);
	list_add_tail(&lsf_nvdec.head, &acr.lsf);
	list_add_tail(&lsf_zero.head, &acr.lsf);
	dev.acr = &acr;

	assert(nvkm_acr_lsf_image(&dev, NVKM_ACR_LSF_NVDEC) == 0x1ff818000ULL);
	assert(nvkm_acr_lsf_image(&dev, NVKM_ACR_LSF_PMU) == 0x1ff801000ULL);
	assert(nvkm_acr_lsf_image(&dev, NVKM_ACR_LSF_SEC2) == 0);
}

static void test_wpr_layout_in_image_and_external(void)
{
	struct nvkm_acr acr = { 0 };
	static const struct nvkm_acr_lsf_func ext_func = {
		.bld_size = 0x40,
		.bld_write = dummy_bld_write,
	};
	struct nvkm_acr_lsfw ext_lsfw = {
		.func = &ext_func,
		.id = NVKM_ACR_LSF_PMU,
		.img = { .size = 0x4000 },
	};
	struct nvkm_acr_lsfw nvdec_lsfw = {
		.func = &gp102_nvdec_acr,
		.id = NVKM_ACR_LSF_NVDEC,
		.img = { .size = 0x26b00 },
	};

	INIT_LIST_HEAD(&acr.lsfw);
	list_add_tail(&ext_lsfw.head, &acr.lsfw);
	list_add_tail(&nvdec_lsfw.head, &acr.lsfw);

	u32 end = gp102_acr_wpr_layout(&acr);

	/* External bootloader gets its own 256-aligned block after img */
	assert(ext_lsfw.offset.bld == ALIGN(ext_lsfw.offset.img + ext_lsfw.img.size, 256));
	assert(ext_lsfw.bl_data_size == 256);

	/* In-image bootloader points at the last 0x500 bytes of img and does not extend WPR */
	assert(nvdec_lsfw.offset.bld == nvdec_lsfw.offset.img + nvdec_lsfw.img.size - 0x500);
	assert(nvdec_lsfw.bl_data_size == 0x500);
	assert(end == nvdec_lsfw.offset.img + nvdec_lsfw.img.size);

	/* Underflow guard: image smaller than bld_size must not set offset.bld or underflow */
	struct nvkm_acr acr_short = { 0 };
	struct nvkm_acr_lsfw short_lsfw = {
		.func = &gp102_nvdec_acr,
		.id = NVKM_ACR_LSF_NVDEC,
		.img = { .size = 0x200 },
	};
	INIT_LIST_HEAD(&acr_short.lsfw);
	list_add_tail(&short_lsfw.head, &acr_short.lsfw);
	gp102_acr_wpr_layout(&acr_short);
	assert(short_lsfw.offset.bld == 0);
	assert(short_lsfw.bl_data_size == 0);
}

static void test_wpr_patch_null_bld_patch(void)
{
	reset_mocks();
	u8 wpr_buf[0x4000]; /* Writable shadow and protected half. */
	memset(wpr_buf, 0, sizeof(wpr_buf));
	struct nvkm_memory mem = { .buf = wpr_buf, .size = sizeof(wpr_buf) };
	struct nvkm_acr acr = { .wpr = &mem };
	INIT_LIST_HEAD(&acr.lsfw);

	static const struct nvkm_acr_lsf_func patched_func = {
		.bld_size = 0x100,
		.bld_patch = mock_bld_patch,
	};
	struct nvkm_acr_lsfw nvdec_lsfw = {
		.func = &gp102_nvdec_acr, /* bld_patch == NULL */
		.id = NVKM_ACR_LSF_NVDEC,
	};
	struct nvkm_acr_lsfw pmu_lsfw = {
		.func = &patched_func,
		.id = NVKM_ACR_LSF_PMU,
	};
	list_add_tail(&nvdec_lsfw.head, &acr.lsfw);
	list_add_tail(&pmu_lsfw.head, &acr.lsfw);

	struct wpr_header_v1 hdrs[3] = {
		{ .falcon_id = NVKM_ACR_LSF_NVDEC, .lsb_offset = 0x200 },
		{ .falcon_id = NVKM_ACR_LSF_PMU, .lsb_offset = 0x300 },
		{ .falcon_id = WPR_HEADER_V1_FALCON_ID_INVALID },
	};
	memcpy(wpr_buf, hdrs, sizeof(hdrs));

	struct lsb_header_v1 lsb_nvdec = {
		.tail = { .bl_data_off = 0x1000, .bl_data_size = gp102_nvdec_acr.bld_size }
	};
	struct lsb_header_v1 lsb_pmu = {
		.tail = { .bl_data_off = 0x900, .bl_data_size = patched_func.bld_size }
	};
	memcpy(wpr_buf + 0x200, &lsb_nvdec, sizeof(lsb_nvdec));
	memcpy(wpr_buf + 0x300, &lsb_pmu, sizeof(lsb_pmu));

	assert(gp102_acr_wpr_patch(&acr, 0x1000) == 0);
	assert(g_bld_patch_calls == 1);
	assert(g_bld_patch_off == 0x900);
	assert(g_bld_patch_adj == 0x1000);
	/* An in-image descriptor still has to fit inside the shadow. */
	lsb_nvdec.tail.bl_data_off = sizeof(wpr_buf) / 2 - lsb_nvdec.tail.bl_data_size + 4;
	memcpy(wpr_buf + 0x200, &lsb_nvdec, sizeof(lsb_nvdec));
	assert(gp102_acr_wpr_patch(&acr, 0x1000) == -EIO);
	assert(g_bld_patch_calls == 1);
}

static void test_nvdec_load_pmu_ls_gate(void)
{
	struct nvkm_pmu pmu = { .ls_fw = false };
	struct nvkm_device dev = { .pmu = &pmu };
	struct nvkm_nvdec nvdec = {
		.engine = { .subdev = { .device = &dev, .type = NVKM_ENGINE_NVDEC } },
	};
	struct nvkm_nvdec_fwif fwif = { .acr = &gp102_nvdec_acr };

	/* Default NvPmuLs=0: must return -ENOENT and never touch ACR loader */
	reset_mocks();
	assert(gp102_nvdec_load(&nvdec, 0, &fwif) == -ENOENT);
	assert(g_lsfw_load_calls == 0);

	/* NULL PMU pointer also safely returns -ENOENT */
	dev.pmu = NULL;
	assert(gp102_nvdec_load(&nvdec, 0, &fwif) == -ENOENT);
	assert(g_lsfw_load_calls == 0);

	/* With PMU LS active: loads nvdec/ LSF */
	dev.pmu = &pmu;
	pmu.ls_fw = true;
	assert(gp102_nvdec_load(&nvdec, 0, &fwif) == 0);
	assert(g_lsfw_load_calls == 1);
	assert(g_lsfw_load_id == NVKM_ACR_LSF_NVDEC);
	assert(strcmp(g_lsfw_load_path, "nvdec/") == 0);
}

static void test_nvdec_init_and_fini(void)
{
	assert(gp102_nvdec.init == gp102_nvdec_init);
	assert(gp102_nvdec.fini == gp102_nvdec_fini);
	assert(gp102_nvdec.sclass[0].oclass == NVC2B0_VIDEO_DECODER);
	assert(gp102_nvdec.sclass[1].oclass == 0);

	struct nvkm_acr acr = { 0 };
	struct nvkm_acr_lsf lsf_nvdec = { .id = NVKM_ACR_LSF_NVDEC, .img = 0x14000 };
	struct nvkm_device dev = { .pmc_boot_0 = 0x134000a1U, .acr = &acr };
	struct nvkm_nvdec nvdec = {
		.engine = { .subdev = { .device = &dev, .type = NVKM_ENGINE_NVDEC } },
	};

	INIT_LIST_HEAD(&acr.lsf);
	/* Use a >40-bit WPR address to verify upper_32_bits(image >> 8) in 0x128 */
	acr.wpr_start = 0x203ff800000ULL;
	list_add_tail(&lsf_nvdec.head, &acr.lsf);

	/* Happy path */
	reset_mocks();
	assert(gp102_nvdec_init(&nvdec) == 0);
	assert(g_falcon_get_calls == 1);
	assert(g_falcon_put_calls == 0);
	assert(g_bootstrap_mask == BIT_ULL(NVKM_ACR_LSF_NVDEC));
	u64 expected_img = acr.wpr_start + lsf_nvdec.img;
	assert(g_reg_110_written && g_reg_110 == lower_32_bits(expected_img >> 8));
	assert(g_reg_128_written && g_reg_128 == upper_32_bits(expected_img >> 8));
	assert(g_reg_128 == 0x2U);
	assert(g_reg_014 == 0xffffffffU);
	assert(g_reg_084_written && g_reg_084 == 0x134000a1U);
	assert(g_reg_134_written && g_reg_134 == 0x00020008U);
	assert(g_reg_674_written && g_reg_674 == 0x00000000U);
	assert(g_falcon_start_calls == 1);
	assert((g_reg_048 & 0x3U) == 0x3U);
	assert(nvdec.falcon.user == &nvdec.engine.subdev);

	/* Fini while owned clears ITFEN, masks IRQs, puts falcon */
	gp102_nvdec_fini(&nvdec);
	assert((g_reg_048 & 0x3U) == 0x0U);
	assert(g_reg_014 == 0xffffffffU);
	assert(g_falcon_put_calls == 1);
	assert(nvdec.falcon.user == NULL);

	/* Fini before init / when not owned must NOT touch MMIO */
	reset_mocks();
	gp102_nvdec_fini(&nvdec);
	assert(!g_mmio_touched);
	assert(g_falcon_put_calls == 0);

	/* Missing WPR image returns -EIO and puts falcon */
	reset_mocks();
	lsf_nvdec.img = 0;
	assert(gp102_nvdec_init(&nvdec) == -EIO);
	assert(g_falcon_put_calls == 1);
	assert(g_falcon_start_calls == 0);
	assert(!g_reg_110_written);

	/* DMA base readback mismatch returns -EIO and puts falcon */
	reset_mocks();
	lsf_nvdec.img = 0x14000;
	g_reg_110_corrupt_readback = true;
	assert(gp102_nvdec_init(&nvdec) == -EIO);
	assert(g_err_count > 0);
	assert(g_falcon_put_calls == 1);
	assert(g_falcon_start_calls == 0);
}

static void test_nvdec_cclass_and_ectx_priv(void)
{
	struct nvkm_device dev = { 0 };
	struct nvkm_engine eng_nvdec = { .subdev = { .device = &dev, .type = NVKM_ENGINE_NVDEC } };
	struct nvkm_engine eng_gr = { .subdev = { .device = &dev, .type = NVKM_ENGINE_GR } };
	struct nvkm_object obj = { .engine = &eng_nvdec };
	struct nvkm_gpuobj *gpuobj = NULL;

	/* Context object bind is 4 KiB zero-initialized */
	reset_mocks();
	assert(nvkm_nvdec_cclass_bind(&obj, NULL, 256, &gpuobj) == 0);
	assert(gpuobj != NULL);
	assert(g_gpuobj_new_size == 0x1000);
	assert(g_gpuobj_new_align == 256);
	assert(g_gpuobj_new_zero == true);

	/* NVDEC engine context mapped without privilege */
	struct nvkm_vmm vmm = { 0 };
	struct nvkm_vctx vctx = { .vmm = &vmm, .inst = gpuobj };
	struct nvkm_engn engn_nvdec = { .engine = &eng_nvdec };
	reset_mocks();
	assert(gk104_ectx_ctor(&engn_nvdec, &vctx) == 0);
	assert(g_vmm_map_calls == 1);
	assert(g_vmm_map_priv == 0);

	/* GR engine context remains privileged */
	struct nvkm_engn engn_gr = { .engine = &eng_gr };
	reset_mocks();
	assert(gk104_ectx_ctor(&engn_gr, &vctx) == 0);
	assert(g_vmm_map_calls == 1);
	assert(g_vmm_map_priv == 1);
}

static void test_pascal_nvdec_force_cgrp(void)
{
	const struct nvkm_fifo_func func_force = { .cgrp = { .force = true } };
	const struct nvkm_fifo_func func_noforce = { .cgrp = { .force = false } };
	struct nvkm_device dev = { .card_type = GP100 };
	struct nvkm_fifo fifo = {
		.func = &func_force,
		.engine = { .subdev = { .device = &dev } },
	};
	struct nvkm_engine eng_nvdec = { .subdev = { .device = &dev, .type = NVKM_ENGINE_NVDEC } };
	struct nvkm_engine eng_gr = { .subdev = { .device = &dev, .type = NVKM_ENGINE_GR } };
	struct nvkm_engn engn_nvdec = { .engine = &eng_nvdec };
	struct nvkm_engn engn_gr = { .engine = &eng_gr };
	struct nvkm_runl runl_nvdec = { .fifo = &fifo };
	struct nvkm_runl runl_gr = { .fifo = &fifo };

	INIT_LIST_HEAD(&runl_nvdec.engns);
	list_add_tail(&engn_nvdec.head, &runl_nvdec.engns);
	INIT_LIST_HEAD(&runl_gr.engns);
	list_add_tail(&engn_gr.head, &runl_gr.engns);

	/* Pascal NVDEC runlist must not force a TSG */
	assert(nvkm_chan_force_cgrp(&runl_nvdec) == false);
	/* Pascal GR runlist keeps forced TSG */
	assert(nvkm_chan_force_cgrp(&runl_gr) == true);
	/* Turing+ NVDEC keeps forced TSG */
	dev.card_type = TU102;
	assert(nvkm_chan_force_cgrp(&runl_nvdec) == true);
	/* Hardware without cgrp.force never forces a TSG */
	dev.card_type = GP100;
	fifo.func = &func_noforce;
	assert(nvkm_chan_force_cgrp(&runl_gr) == false);
}

int main(void)
{
	test_acr_lsf_image_lookup();
	test_wpr_layout_in_image_and_external();
	test_wpr_patch_null_bld_patch();
	test_nvdec_load_pmu_ls_gate();
	test_nvdec_init_and_fini();
	test_nvdec_cclass_and_ectx_priv();
	test_pascal_nvdec_force_cgrp();
	printf("gp10x-nvdec-tests: 7/7 suites passed\n");
	return 0;
}
"""
    return harness


def compile_and_run(cc: str, src: str, workdir: pathlib.Path, label: str) -> subprocess.CompletedProcess:
    cfile = workdir / f"{label}.c"
    exe = workdir / f"{label}.bin"
    cfile.write_text(src)
    cmd = [
        cc, "-std=gnu11", "-O2", "-Wall", "-Wextra", "-Wno-unused-parameter", "-Werror",
        "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
        str(cfile), "-o", str(exe),
    ]
    res = subprocess.run(cmd, capture_output=True, text=True)
    if res.returncode != 0:
        raise RuntimeError(f"{cc} compile failed ({label}):\n{res.stderr}")
    return subprocess.run([str(exe)], capture_output=True, text=True)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", type=pathlib.Path, default=None)
    ap.add_argument("--mutation", type=str, default=None)
    args = ap.parse_args()

    check_static_invariants()

    compilers = [c for c in ("clang", "gcc") if shutil.which(c)]
    if not compilers:
        print("FAIL: neither clang nor gcc found", file=sys.stderr)
        return 1

    mutations = [
        "drop-pmu-ls-gate",
        "drop-wpr-image-check",
        "drop-dma-base-hi",
        "drop-dma-base-readback",
        "drop-fini-owner-guard",
        "drop-in-image-bld-tail",
        "drop-in-image-bld-underflow-guard",
        "drop-bld-patch-null-guard",
        "keep-nvdec-ctx-priv",
        "drop-falcon-rm",
        "drop-cg-prod",
        "keep-pascal-nvdec-tsg",
    ]

    def run_in_dir(wd: pathlib.Path) -> int:
        if args.mutation is not None:
            msrc = build_source(args.mutation)
            res = compile_and_run(compilers[0], msrc, wd, f"mut-{args.mutation}")
            if res.stdout:
                sys.stdout.write(res.stdout)
            if res.stderr:
                sys.stderr.write(res.stderr)
            return res.returncode

        clean_src = build_source(None)
        for cc in compilers:
            res = compile_and_run(cc, clean_src, wd, f"clean-{cc}")
            if res.returncode != 0:
                print(f"FAIL ({cc}): {res.stdout}\n{res.stderr}", file=sys.stderr)
                return 1
            print(f"[{cc}] {res.stdout.strip()}")

        if args.out is None:
            cc0 = compilers[0]
            for mut in mutations:
                msrc = build_source(mut)
                res = compile_and_run(cc0, msrc, wd, f"mut-{mut}")
                if res.returncode == 0:
                    print(f"FAIL: mutation {mut} unexpectedly passed!", file=sys.stderr)
                    return 1
                print(f"[neg-ctrl:{mut}] caught (rc={res.returncode})")
            print(f"PASS: all GP10x NVDEC ACR LS host tests + {len(mutations)} negative-control mutations")
        return 0

    if args.out is not None:
        args.out.mkdir(parents=True, exist_ok=True)
        return run_in_dir(args.out)

    with tempfile.TemporaryDirectory(prefix="gp10x-nvdec-") as td:
        return run_in_dir(pathlib.Path(td))


if __name__ == "__main__":
    sys.exit(main())
