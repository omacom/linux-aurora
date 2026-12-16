#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Host tests for Pascal (GP10x) PMU LS FBQ RPC transport, SEC2 v2 pairing gate,
and LTC CBC backing-store / VMM compression enablement (Clang + GCC, ASan + UBSan).
"""

import argparse
import pathlib
import shutil
import subprocess
import sys
import tempfile

ROOT = pathlib.Path(__file__).resolve().parents[2]
NVFW_PMU_H = ROOT / "drivers/gpu/drm/nouveau/include/nvfw/pmu.h"
PMU_GP102_C = ROOT / "drivers/gpu/drm/nouveau/nvkm/subdev/pmu/gp102.c"
LTC_BASE_C = ROOT / "drivers/gpu/drm/nouveau/nvkm/subdev/ltc/base.c"
LTC_GP100_C = ROOT / "drivers/gpu/drm/nouveau/nvkm/subdev/ltc/gp100.c"
VMM_GP100_C = ROOT / "drivers/gpu/drm/nouveau/nvkm/subdev/mmu/vmmgp100.c"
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
    pmu_h_txt = NVFW_PMU_H.read_text()
    pmu_c_txt = PMU_GP102_C.read_text()
    ltc_base_txt = LTC_BASE_C.read_text()
    ltc_gp100_txt = LTC_GP100_C.read_text()
    vmm_gp100_txt = VMM_GP100_C.read_text()
    iccsense_txt = ICCSENSE_BASE_C.read_text()

    pmu_h_defs = extract_block(
        pmu_h_txt,
        "struct nv_flcn_mem_desc_v0 {",
        "struct nv_pmu_init_msg {",
    )
    recovery = extract_block(
        pmu_c_txt,
        "static bool\ngp102_pmu_device_lost(",
        "static void gp102_pmu_fini(",
    )
    pmu_rpc_fn = extract_block(
        iccsense_txt,
        "bool\nnvkm_iccsense_ina3221_valid(",
        "static int\nnvkm_iccsense_sensor_config(",
    ) + extract_block(
        pmu_c_txt,
        "static int\ngp102_pmu_rpc_q(",
        "static void\ngp102_pmu_dtor(",
    )
    pmu_detach_fn = extract_block(
        pmu_c_txt,
        "static bool\ngp102_pmu_detach_rtos(",
        "static void\ngp102_pmu_fini(",
    )
    pmu_load_fn = extract_block(
        pmu_c_txt,
        "static int\ngp102_pmu_load(",
        "MODULE_FIRMWARE(",
    )
    ltc_clear_fn = extract_block(
        ltc_base_txt,
        "#define NVKM_LTC_CBC_CLEAR_CHUNK",
        "int\nnvkm_ltc_zbc_color_get(",
    )
    ltc_gp100_fns = extract_block(
        ltc_gp100_txt,
        "#define GP100_LTC_CBC_BASE",
        "int\ngp100_ltc_oneinit(",
    )
    ltc_gp100_fns = ltc_gp100_fns.replace(
        extract_block(ltc_gp100_fns, "void\ngp100_ltc_intr(", "static int\ngp100_ltc_oneinit_tag_ram("),
        "",
    )
    vmm_cbc_fn = extract_block(
        vmm_gp100_txt,
        "static bool\ngp100_vmm_cbc_clear_mem(",
        "int\ngp100_vmm_valid(",
    )
    iccsense_pmu_fns = (
        "#define NVKM_ICCSENSE_PMU_MAX_MW 1000000U\n"
        + extract_block(
            iccsense_txt,
            "static int\nnvkm_iccsense_sensor_config(",
            "static bool\nnvkm_iccsense_i2c_plm_locked(",
        )
        + "\n"
        + extract_block(
            iccsense_txt,
            "static int\nnvkm_iccsense_init(",
            "static const struct nvkm_subdev_func\niccsense_func",
        )
    )

    if mutation == "drop-sec2-v2-gate":
        old = 'ret = nvkm_firmware_load_name(&pmu->subdev, "sec2/", "sig", 2, &fw);'
        new = "ret = 0; fw = NULL;"
        assert old in pmu_load_fn, "mutation target missing"
        pmu_load_fn = pmu_load_fn.replace(old, new, 1)
    elif mutation == "drop-acr-v1-gate":
        old = 'ret = nvkm_firmware_load_name(&pmu->subdev, "acr/", "ucode_load", 1, &fw);'
        new = "ret = 0; fw = NULL;"
        assert old in pmu_load_fn, "mutation target missing"
        pmu_load_fn = pmu_load_fn.replace(old, new, 1)
    elif mutation == "drop-cbc-readback":
        old = "if (rb != ltc->tag_base) {"
        new = "if (0 && rb != ltc->tag_base) {"
        assert old in ltc_gp100_fns, "mutation target missing"
        ltc_gp100_fns = ltc_gp100_fns.replace(old, new, 1)
    elif mutation == "drop-cbc-bounds":
        old = "if (!len || last >= ltc->num_tags)"
        new = "if (!len || (0 && last >= ltc->num_tags))"
        assert old in vmm_cbc_fn, "mutation target missing"
        vmm_cbc_fn = vmm_cbc_fn.replace(old, new, 1)
    elif mutation == "drop-once-clear":
        old = "if (!atomic_xchg(&map->memory->cbc_cleared, 1)) {"
        new = "if (1) {"
        assert old in vmm_cbc_fn, "mutation target missing"
        vmm_cbc_fn = vmm_cbc_fn.replace(old, new, 1)
    elif mutation == "drop-rpc-heap-check":
        old = "total_size > gp102->dmem_heap_size)"
        new = "0)"
        assert old in pmu_rpc_fn, "mutation target missing"
        pmu_rpc_fn = pmu_rpc_fn.replace(old, new, 1)
    elif mutation == "ignore-ina-mode":
        old = "u16 required = 0x7;"
        new = "u16 required = 0;"
        assert old in pmu_rpc_fn, "mutation target missing"
        pmu_rpc_fn = pmu_rpc_fn.replace(old, new, 1)
    elif mutation == "reverse-ina-channels":
        old = "required |= BIT(14 - r);"
        new = "required |= BIT(12 + r);"
        assert old in pmu_rpc_fn, "mutation target missing"
        pmu_rpc_fn = pmu_rpc_fn.replace(old, new, 1)
    elif mutation == "ignore-ina-reset":
        old = "(cfg & BIT(15)) || "
        new = ""
        assert old in pmu_rpc_fn, "mutation target missing"
        pmu_rpc_fn = pmu_rpc_fn.replace(old, new, 1)
    elif mutation == "ignore-host-mode":
        old = "sensor->type == NVBIOS_EXTDEV_INA3221 &&"
        assert old in iccsense_pmu_fns, "mutation target missing"
        iccsense_pmu_fns = iccsense_pmu_fns.replace(old, "false &&", 1)
    elif mutation == "ignore-host-write":
        old = "if (nvkm_iccsense_sensor_config(iccsense, sensor))"
        assert old in iccsense_pmu_fns, "mutation target missing"
        iccsense_pmu_fns = iccsense_pmu_fns.replace(
            old, "if (nvkm_iccsense_sensor_config(iccsense, sensor) && false)", 1)
    elif mutation == "drop-pmu-power-cap":
        old = "if (mw > NVKM_ICCSENSE_PMU_MAX_MW)"
        new = "if (0 && mw > NVKM_ICCSENSE_PMU_MAX_MW)"
        assert old in iccsense_pmu_fns, "mutation target missing"
        iccsense_pmu_fns = iccsense_pmu_fns.replace(old, new, 1)
    elif mutation == "drop-pmu-power-plm-gate":
        old = "if (iccsense->pmu_plm_locked && !iccsense->pmu_rail &&"
        new = "if (1 && !iccsense->pmu_rail &&"
        assert old in iccsense_pmu_fns, "mutation target missing"
        iccsense_pmu_fns = iccsense_pmu_fns.replace(old, new, 1)
    elif mutation == "drop-580-msgq-seq":
        old = "rseq = mraw[5] & 0xff;"
        new = "rseq = rmsg.hdr.seq_id;"
        assert old in pmu_rpc_fn, "mutation target missing"
        pmu_rpc_fn = pmu_rpc_fn.replace(old, new, 1)
    elif mutation == "drop-msgq-size":
        old = "rmsg.hdr.size != 0x18 || "
        assert old in pmu_rpc_fn, "mutation target missing"
        pmu_rpc_fn = pmu_rpc_fn.replace(old, "", 1)
    elif mutation == "drop-msgq-head":
        old = "mhead >= NV_PMU_FBQ_MSG_NUM_ELEMENTS ||"
        assert old in pmu_rpc_fn, "mutation target missing"
        pmu_rpc_fn = pmu_rpc_fn.replace(old, "", 1)
    elif mutation == "drop-detach-notification":
        old = "if (!detach || notified)"
        assert old in pmu_rpc_fn, "mutation target missing"
        pmu_rpc_fn = pmu_rpc_fn.replace(old, "if (!detach || notified || replied)", 1)
    elif mutation == "drop-detach-status":
        old = "drpc.hdr.flcn_status || "
        assert old in pmu_detach_fn, "mutation target missing"
        pmu_detach_fn = pmu_detach_fn.replace(old, "", 1)
    elif mutation == "ignore-detach-failure":
        old = "init_error && detached &&"
        assert old in pmu_detach_fn, "mutation target missing"
        pmu_detach_fn = pmu_detach_fn.replace(old, "init_error && (detached || init_error) &&", 1)
    elif mutation == "default-nvpmuls-true":
        old = 'nvkm_boolopt(device->cfgopt, "NvPmuLs", false)'
        new = 'nvkm_boolopt(device->cfgopt, "NvPmuLs", true)'
        assert old in pmu_load_fn, "mutation target missing"
        pmu_load_fn = pmu_load_fn.replace(old, new, 1)
    elif mutation == "drop-pmu-fb-pause-lock":
        old = "nvkm_ram_fb_pause_lock(ram);"
        assert old in pmu_rpc_fn, "mutation target missing"
        pmu_rpc_fn = pmu_rpc_fn.replace(old, "(void)ram;", 1).replace("nvkm_ram_fb_pause_unlock(ram);", "", 1)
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

typedef uint8_t  u8;
typedef uint16_t u16;
typedef int16_t s16;
typedef uint32_t u32;
typedef unsigned long long u64;
typedef int64_t  s64;

#define __packed __attribute__((packed))
#define BIT(nr) (1U << (nr))
#define BIT_ULL(nr) (1ULL << (nr))
#define ALIGN(x, a) (((x) + ((a) - 1)) & ~((a) - 1))
#define roundup(x, y) ((((x) + ((y) - 1)) / (y)) * (y))
#define DIV_ROUND_UP_ULL(ll, d) (((ll) + (d) - 1ULL) / (d))
#define min(a, b) ((a) < (b) ? (a) : (b))
#define min_t(type, a, b) ((type)(a) < (type)(b) ? (type)(a) : (type)(b))
#define container_of(ptr, type, member) \
	((type *)((char *)(ptr) - offsetof(type, member)))
#define BUG_ON(cond) assert(!(cond))
#define WARN_ON_ONCE(cond) ({ bool __c = !!(cond); assert(!__c); __c; })

typedef struct { int val; } atomic_t;
static __attribute__((unused)) int atomic_xchg(atomic_t *v, int newv)
{
	int old = v->val;
	v->val = newv;
	return old;
}

struct mutex { int locked; };
static inline void mutex_lock(struct mutex *m) { assert(!m->locked); m->locked = 1; }
static inline void mutex_unlock(struct mutex *m) { assert(m->locked); m->locked = 0; }

#define GP100 0x130
#define NVKM_RAM_MM_NORMAL 0
#define NVKM_RAM_MM_SHIFT 12

#define NVBIOS_EXTDEV_INA209  0x0c
#define NVBIOS_EXTDEV_INA219  0x4c
#define NVBIOS_EXTDEV_INA3221 0x4e
#define NV_PMU_UNIT_PERF 0x13

#define NV_PMU_APP_VERSION_GP10X_580 0x02525889U
#define NV_PMU_UNIT_CLK 0x0d
#define NV_PMU_UNIT_VOLT 0x0e

static inline u64 div_u64(u64 dividend, u32 divisor)
{
	return dividend / divisor;
}

enum nvkm_acr_lsf_id {
	NVKM_ACR_LSF_PMU = 0,
};

struct nvfw_falcon_cmd {
	u8 unit_id;
	u8 size;
	u8 ctrl_flags;
	u8 seq_id;
};

struct nvfw_falcon_msg {
	u8 unit_id;
	u8 size;
	u8 ctrl_flags;
	u8 seq_id;
};

""" + pmu_h_defs + r"""

static_assert(sizeof(struct nv_pmu_args_gp102) == 48, "args_gp102 must be 48B");

struct nvfw_ls_desc_v2 {
	u32 descriptor_size;
	u32 image_size;
	u32 tools_version;
	u32 app_version;
	char date[64];
	u32 secure_bootloader;
	u32 bootloader_start_offset;
	u32 bootloader_size;
	u32 bootloader_imem_offset;
	u32 bootloader_entry_point;
	u32 app_start_offset;
	u32 app_size;
	u32 app_imem_offset;
	u32 app_imem_entry;
	u32 app_dmem_offset;
	u32 app_resident_code_offset;
	u32 app_resident_code_size;
	u32 app_resident_data_offset;
	u32 app_resident_data_size;
	u32 nb_imem_overlays;
	u32 nb_dmem_overlays;
	struct {
		u32 start;
		u32 size;
	} load_ovl[64];
};

struct firmware {
	size_t size;
	const u8 *data;
};
struct nvkm_mm_node {
	u32 offset;
	u32 length;
	struct nvkm_mm_node *next;
};

struct nvkm_memory {
	u8 *buf;
	u64 addr;
	u64 size;
	atomic_t cbc_cleared;
	int kmap_depth;
};

struct nvkm_bar { int flushes; };
struct nvkm_device;
struct nvkm_subdev { struct nvkm_device *device; };
struct nvkm_falcon;
struct nvkm_falcon_func { int (*reset_eng)(struct nvkm_falcon *); };
struct nvkm_falcon {
	struct nvkm_subdev *owner;
	const struct nvkm_falcon_func *func;
};
struct nvkm_pmu {
	struct nvkm_subdev subdev;
	struct nvkm_falcon falcon;
	bool initmsg_received;
	struct { int work; } recv;
};
struct nvkm_pmu_fwif { const void *acr; };

struct gp102_nafll { int unused; };
static __attribute__((unused)) void gp102_nafll_fini(struct gp102_nafll *n)
{
	(void)n;
}

struct gp102_pmu {
	struct nvkm_pmu base;
	struct gp102_nafll nafll;
	struct nvkm_memory *ss_mem;
	struct mutex rpc_mutex;
	u32 ss_msgq_off;
	u32 ss_cmdq_off[NV_PMU_FBQ_CMD_COUNT];
	u32 app_version;
	u32 bl_entry;
	u32 dmem_heap_off;
	u16 dmem_heap_size;
	u8  cmdq_phy_id[NV_PMU_FBQ_CMD_COUNT];
	u8  msgq_phy_id;
	u8  rpc_seq;
	bool rtos_ready;
	bool falcon_held;
	bool ina_validated;
};
#define gp102_pmu_of(p) container_of((p), struct gp102_pmu, base)

struct nvkm_ram { u64 size; };
struct nvkm_fb { struct nvkm_ram *ram; };

static int g_fb_pause_depth;
static __attribute__((unused)) void nvkm_ram_fb_pause_lock(struct nvkm_ram *ram)
{
	(void)ram;
	assert(g_fb_pause_depth == 0);
	g_fb_pause_depth++;
}
static __attribute__((unused)) void nvkm_ram_fb_pause_unlock(struct nvkm_ram *ram)
{
	(void)ram;
	assert(g_fb_pause_depth == 1);
	g_fb_pause_depth--;
}

struct nvkm_ltc;
struct nvkm_ltc_func {
	void (*cbc_clear)(struct nvkm_ltc *, u32 start, u32 limit);
	void (*cbc_wait)(struct nvkm_ltc *);
};

struct nvkm_ltc {
	const struct nvkm_ltc_func *func;
	struct nvkm_subdev subdev;
	u32 ltc_nr;
	u32 lts_nr;
	struct mutex mutex;
	u32 num_tags;
	u32 tag_base;
	struct nvkm_memory *tag_ram;
	bool cbc_ready;
};

struct nvkm_vmm_map {
	struct nvkm_memory *memory;
	struct nvkm_mm_node *mem;
};

struct list_head { struct list_head *next, *prev; };
struct nvkm_iccsense_pmu_sensor {
	bool valid;
	u8 extdev_id;
	u8 type;
	u8 i2c_port;
	u8 addr;
	u16 config;
	u8 rail_mask;
	u32 uohm[3];
};

struct nvkm_iccsense;
struct nvkm_iccsense_sensor {
	struct list_head head;
	int i2c, addr, config;
	u8 type, rail_mask;
};
struct nvkm_iccsense_rail {
	struct list_head head;
	int (*read)(struct nvkm_iccsense *, struct nvkm_iccsense_rail *);
};
struct nvkm_iccsense {
	struct nvkm_subdev subdev;
	bool host_rails_valid, data_valid;
	bool pmu_plm_locked;
	struct nvkm_iccsense_rail *pmu_rail;
	struct nvkm_iccsense_pmu_sensor pmu_sensor;
	struct list_head sensors;
	struct list_head rails;
	u32 power_w_max;
	u32 power_w_crit;
};

struct nvkm_device {
	u32 card_type;
	u32 chipset;
	void *devinit;
	const char *cfgopt;
	struct nvkm_bar *bar;
	struct nvkm_fb *fb;
	struct nvkm_iccsense *iccsense;
	struct nvkm_ltc *ltc;
	struct nvkm_pmu *pmu;
};

/* Global mock state */
static u32 g_reg_cbc_base;
static u32 g_reg_cbc_param;
static u32 g_reg_cbc_param2;
static bool g_has_ls_fw;
static bool g_ls_ready;
static bool g_sec2_sig2_present;
static bool g_acr_v1_load_present;
static bool g_acr_v1_bl_present;
static bool g_pmu_lsfw_loaded;
static int g_nv_pmu_ls_opt = -1; /* -1=default, 0=false, 1=true */
static bool g_nv_ltc_cbc_opt = true;
static u64 g_ram_alloc_addr = 0x10000000ULL;
static int g_ram_alloc_fail;
static int g_write_cbc_base_ret;
static u32 g_write_cbc_base_val;
static bool g_write_cbc_base_updates_reg = true;
static int g_cbc_clear_calls;
static u32 g_cbc_clear_total_lines;
static u32 g_cbc_clear_max_chunk;

/* Falcon queue mocks */
static u32 g_flcn_cmdq_head[4];
static u32 g_flcn_msgq_head;
static u32 g_flcn_msgq_tail;
static int g_mock_rpc_mode; /* 0=ok, 1=async_then_ok, 2=rc_unhandled, 3=timeout, 4=580_msgq, 5=ina3221 */
static u8  g_mock_rpc_reply_status;
static u32 g_mock_rpc_reply_extra;
static u16 g_mock_ina_regs[256];
static bool g_fail_ina_config;
static unsigned int g_ina_config_reads;
static struct gp102_pmu *g_active_pmu;
static unsigned int g_reset_count, g_mask_count, g_put_count, g_preos_count;
static enum detach_order {
	REPLY_FIRST, NOTIFY_FIRST, REPLY_ONLY, NOTIFY_ONLY, WRONG_SEQUENCE,
	SHORT_REPLY, UNRELATED_REPLY, BAD_NOTIFY_SEQ, BAD_NOTIFY_FLAGS,
	MISSING_WRITEBACK, LOST_PLM, LOCKED_PLM, RESET_ERROR, LOST_AFTER_RESET,
} g_detach_order;
static enum rpc_loss {
	LINK_OK, BAD_HEAD, BAD_TAIL, LOST_QUEUE, LOST_BEFORE_MSG, LOST_BEFORE_REPLY,
} g_loss;
static bool g_no_mapping;

#define nvkm_warn(s, fmt, ...) ((void)(s))
#define nvkm_info(s, fmt, ...) do { (void)(s); if (0) printf(fmt, ##__VA_ARGS__); } while (0)
static inline void nvkm_debug(const void *s, const char *fmt, ...) {}
#define nvkm_error(s, fmt, ...) ((void)(s))

static bool nvkm_boolopt(const char *opt, const char *name, bool def)
{
	(void)opt;
	if (!strcmp(name, "NvPmuLs"))
		return g_nv_pmu_ls_opt < 0 ? def : (g_nv_pmu_ls_opt != 0);
	if (!strcmp(name, "NvLtcCbc"))
		return g_nv_ltc_cbc_opt;
	return def;
}

static bool g_gone;
static u32 g_boot0;
static int g_puts, g_resets;
static void nvkm_device_mark_gone(struct nvkm_device *d) { (void)d; g_gone = true; }
static void nvkm_devinit_preos(void *devinit)
{
	assert(!g_gone);
	if (devinit) {
		(*(int *)devinit)++;
	} else {
		assert(!g_active_pmu->falcon_held && g_put_count == 1);
		g_preos_count++;
	}
}
static int reset_eng(struct nvkm_falcon *f)
{
	(void)f;
	assert(!g_gone);
	g_resets++;
	return 0;
}
static void nvkm_falcon_put(struct nvkm_falcon *f, struct nvkm_subdev *sd)
{
	if (f->owner) {
		assert(f->owner == sd);
		f->owner = NULL;
		g_puts++;
	} else {
		assert(f == &g_active_pmu->base.falcon && sd == &g_active_pmu->base.subdev);
		assert(g_active_pmu->falcon_held && !g_active_pmu->base.recv.work);
		g_put_count++;
	}
}
static bool nvkm_device_is_gone(struct nvkm_device *d)
{
	(void)d;
	return g_gone;
}

static u32 nvkm_rd32(struct nvkm_device *d, u32 addr)
{
	assert(!g_gone);
	(void)d;
	if (!addr && g_detach_order == LOST_AFTER_RESET && g_reset_count)
		return ~0U;
	if (!addr && g_no_mapping && (g_loss == LOST_BEFORE_MSG || g_loss == LOST_BEFORE_REPLY))
		return ~0U;
	if (!addr)
		return g_boot0;
	if (addr == 0x17e278)
		return g_reg_cbc_base;
	if (addr == 0x17e280)
		return g_reg_cbc_param;
	if (addr == 0x17e3f4)
		return g_reg_cbc_param2;
	return 0;
}

static void nvkm_kmap(struct nvkm_memory *m)
{
	assert(!g_no_mapping && !m->kmap_depth && g_fb_pause_depth == 1);
	m->kmap_depth++;
}
static void nvkm_done(struct nvkm_memory *m) { assert(m->kmap_depth == 1); m->kmap_depth--; }
static void nvkm_fo64(struct nvkm_memory *m, u32 off, u64 val, u32 cnt)
{
	assert(m->kmap_depth == 0 && g_fb_pause_depth == 1); /* must not nest kmap */
	assert((u64)off + (u64)cnt * 8ULL <= m->size);
	for (u32 i = 0; i < cnt; i++)
		memcpy(m->buf + off + i * 8, &val, 8);
}
static void nvkm_wobj(struct nvkm_memory *m, u32 off, const void *p, u32 sz)
{
	assert(m->kmap_depth == 1);
	assert((u64)off + sz <= m->size);
	memcpy(m->buf + off, p, sz);
}
static void nvkm_robj(struct nvkm_memory *m, u32 off, void *p, u32 sz)
{
	assert(m->kmap_depth == 1);
	assert((u64)off + sz <= m->size);
	memcpy(p, m->buf + off, sz);
}
static u64 nvkm_memory_addr(struct nvkm_memory *m) { return m->addr; }
static __attribute__((unused)) u64 nvkm_memory_size(struct nvkm_memory *m) { return m->size; }
static void nvkm_memory_unref(struct nvkm_memory **pm)
{
	if (*pm) {
		free((*pm)->buf);
		free(*pm);
		*pm = NULL;
	}
}
static void nvkm_bar_flush(struct nvkm_bar *b)
{
	assert(g_fb_pause_depth == 1);
	if (b)
		b->flushes++;
	if (g_mock_rpc_mode == 6)
		g_gone = true;
}

static int nvkm_ram_get(struct nvkm_device *d, int type, u8 page, u8 align,
			u64 size, bool contig, bool back, struct nvkm_memory **pm)
{
	(void)d; (void)type; (void)page; (void)align; (void)contig; (void)back;
	if (g_ram_alloc_fail)
		return -ENOMEM;
	struct nvkm_memory *m = calloc(1, sizeof(*m));
	assert(m);
	m->addr = g_ram_alloc_addr;
	m->size = size;
	*pm = m;
	return 0;
}

static __attribute__((unused)) int nvkm_firmware_load_name(struct nvkm_subdev *s, const char *path,
				   const char *name, int ver,
				   const struct firmware **pfw)
{
	(void)s;
	static struct firmware dummy = { .size = 192 };
	static struct nvfw_ls_desc_v2 mock_desc = {
		.app_version = 0x02525889U,
		.bootloader_entry_point = 0x5e00U,
	};
	static struct firmware desc_fw = {
		.size = sizeof(mock_desc),
		.data = (const u8 *)&mock_desc,
	};
	if (!strcmp(path, "sec2/") && !strcmp(name, "sig") && ver == 2) {
		if (!g_sec2_sig2_present)
			return -ENOENT;
		*pfw = &dummy;
		return 0;
	}
	if (!strcmp(path, "acr/") && !strcmp(name, "ucode_load") && ver == 1) {
		if (!g_acr_v1_load_present)
			return -ENOENT;
		*pfw = &dummy;
		return 0;
	}
	if (!strcmp(path, "acr/") && !strcmp(name, "bl") && ver == 1) {
		if (!g_acr_v1_bl_present)
			return -ENOENT;
		*pfw = &dummy;
		return 0;
	}
	if (!strcmp(path, "pmu/") && !strcmp(name, "desc") && ver == 0) {
		*pfw = &desc_fw;
		return 0;
	}
	return -ENOENT;
}
static __attribute__((unused)) void nvkm_firmware_put(const struct firmware *fw) { (void)fw; }

static int nvkm_acr_lsfw_load_sig_image_desc_v2(struct nvkm_subdev *s,
						struct nvkm_falcon *f,
						enum nvkm_acr_lsf_id id,
						const char *path, int ver,
						const void *func)
{
	(void)s; (void)f; (void)id; (void)path; (void)ver; (void)func;
	g_pmu_lsfw_loaded = true;
	return 0;
}

static bool nvkm_pmu_has_ls_fw(struct nvkm_pmu *p) { (void)p; return g_has_ls_fw; }
static bool nvkm_pmu_ls_ready(struct nvkm_pmu *p) { (void)p; return g_ls_ready; }
static int nvkm_pmu_write_cbc_base(struct nvkm_pmu *p, u32 base)
{
	(void)p;
	g_write_cbc_base_val = base;
	if (g_write_cbc_base_ret)
		return g_write_cbc_base_ret;
	if (g_write_cbc_base_updates_reg)
		g_reg_cbc_base = base;
	return 0;
}

static u32 nvkm_falcon_rd32(struct nvkm_falcon *f, u32 addr)
{
	assert(!g_gone);
	(void)f;
	if (addr == 0x3c4 && g_detach_order == LOCKED_PLM)
		return 0;
	if (addr == 0x3c4)
		return g_detach_order == LOST_PLM ? ~0U : BIT(4);
	if (addr >= 0x4a0 && addr < 0x4b0)
		return g_flcn_cmdq_head[(addr - 0x4a0) / 4];
	if (addr == 0x4c8)
		return g_flcn_msgq_head;
	if (addr == 0x4cc)
		return g_flcn_msgq_tail;
	return 0;
}

static void mock_push_msg(u8 unit_id, u8 ctrl_flags, u8 seq_id)
{
	struct gp102_pmu *p = g_active_pmu;
	u32 off = p->ss_msgq_off + g_flcn_msgq_head * NV_PMU_FBQ_MSG_ELEMENT_SIZE;
	struct nv_pmu_rpc_msg rmsg = {
		.hdr = {
			.unit_id = unit_id,
			.size = sizeof(rmsg),
			.ctrl_flags = ctrl_flags,
			.seq_id = seq_id,
		},
		.msg_type = NV_PMU_RPC_MSG_ID,
	};
	memcpy(p->ss_mem->buf + off, &rmsg, sizeof(rmsg));
	g_flcn_msgq_head = (g_flcn_msgq_head + 1) % NV_PMU_FBQ_MSG_NUM_ELEMENTS;
}

static void gm200_flcn_tracepc(struct nvkm_falcon *f) { (void)f; }

static void mock_push_580(u8 seq, bool notify)
{
	struct gp102_pmu *p = g_active_pmu;
	u32 off = p->ss_msgq_off + g_flcn_msgq_head * NV_PMU_FBQ_MSG_ELEMENT_SIZE;
	/* DETACH notification has sequence zero. RPC completion carries it at +0x14. */
	u32 msg[8] = {
		0x0000180fU, 0x00040f00U, 0x00140000U, 0x00000001U, 0x12345678U, seq,
	};

	if (notify) {
		memset(msg, 0, sizeof(msg));
		msg[0] = 0x0000140fU;
		msg[1] = 0x00010f00U;
		if (g_detach_order == BAD_NOTIFY_SEQ)
			msg[0] |= BIT(24);
		if (g_detach_order == BAD_NOTIFY_FLAGS)
			msg[0] |= BIT(18);
	} else if (g_detach_order == SHORT_REPLY) {
		/* Leave a matching stale sequence beyond the end of this message. */
		msg[0] = 0x0000140fU;
	} else if (g_detach_order == UNRELATED_REPLY) {
		msg[1] = 0x00020f00U;
	}
	memcpy(p->ss_mem->buf + off, msg, sizeof(msg));
	g_flcn_msgq_head = (g_flcn_msgq_head + 1) % NV_PMU_FBQ_MSG_NUM_ELEMENTS;
}

static void nvkm_falcon_mask(struct nvkm_falcon *f, u32 addr, u32 mask, u32 val)
{
	assert(addr == 0x048 && mask == BIT(8) && val == BIT(8));
}

static void nvkm_falcon_wr32(struct nvkm_falcon *f, u32 addr, u32 val)
{
	assert(!g_gone);
	(void)f;
	if (addr == 0x014)
		g_mask_count++;
	if (addr >= 0x4a0 && addr < 0x4b0) {
		u32 idx = (addr - 0x4a0) / 4;
		u32 prev = g_flcn_cmdq_head[idx];
		g_flcn_cmdq_head[idx] = val;
		if (g_loss == BAD_HEAD || g_loss == BAD_TAIL || g_loss == LOST_QUEUE) {
			g_no_mapping = true;
			if (g_loss == BAD_HEAD)
				g_flcn_msgq_head = NV_PMU_FBQ_MSG_NUM_ELEMENTS;
			else if (g_loss == BAD_TAIL)
				g_flcn_msgq_tail = NV_PMU_FBQ_MSG_NUM_ELEMENTS;
			else
				g_flcn_msgq_head = g_flcn_msgq_tail = ~0U;
			return;
		}
		if (g_mock_rpc_mode == 3)
			return; /* timeout */
		struct gp102_pmu *p = g_active_pmu;
		assert(idx < NV_PMU_FBQ_CMD_COUNT && p->cmdq_phy_id[idx] == idx);
		u32 elem_off = p->ss_cmdq_off[idx] + prev * NV_PMU_FBQ_CMD_ELEMENT_SIZE;
		struct nv_pmu_rpc_cmd cmd;
		memcpy(&cmd, p->ss_mem->buf + elem_off + sizeof(struct nv_pmu_fbq_cmd_hdr), sizeof(cmd));
		/* Mutate RPC status + output inside CMDQ slot to simulate PMU DMA writeback */
		u32 rpc_off = elem_off + sizeof(struct nv_pmu_fbq_cmd_hdr) + sizeof(struct nv_pmu_rpc_cmd);
		struct nv_pmu_rpc_hdr rhdr;
		memcpy(&rhdr, p->ss_mem->buf + rpc_off, sizeof(rhdr));
		rhdr.flcn_status = g_mock_rpc_reply_status;
		rhdr.exec_time_pmu_ns = g_mock_rpc_reply_extra;
		memcpy(p->ss_mem->buf + rpc_off, &rhdr, sizeof(rhdr));
		if (cmd.hdr.unit_id == NV_PMU_UNIT_INIT_DGPU) {
			u8 seq = cmd.hdr.seq_id;

			assert(!idx && rhdr.unit_id == NV_PMU_UNIT_INIT_DGPU && rhdr.function == 1);
			if (g_detach_order == NOTIFY_FIRST)
				mock_push_580(0, true);
			if (g_detach_order != NOTIFY_ONLY)
				mock_push_580(seq + (g_detach_order == WRONG_SEQUENCE), false);
			if (g_detach_order != NOTIFY_FIRST && g_detach_order != REPLY_ONLY)
				mock_push_580(0, true);
			return;
		}
		if (g_mock_rpc_mode == 1)
			mock_push_msg(0x12, BIT(2), 0); /* async event first */
		if (g_mock_rpc_mode == 4) {
			mock_push_580(cmd.hdr.seq_id, false);
			g_no_mapping = g_loss == LOST_BEFORE_MSG;
			return;
		}
		if (g_mock_rpc_mode == 5 && cmd.hdr.unit_id == NV_PMU_UNIT_I2C) {
			struct nv_pmu_rpc_i2c_rx *irpc =
				(struct nv_pmu_rpc_i2c_rx *)(p->ss_mem->buf + elem_off +
					sizeof(struct nv_pmu_fbq_cmd_hdr) +
					sizeof(struct nv_pmu_rpc_cmd));
			u16 v = g_mock_ina_regs[irpc->index[0]];
			irpc->hdr.flcn_status = g_mock_rpc_reply_status;
			if (!irpc->index[0]) {
				g_ina_config_reads++;
				if (g_fail_ina_config)
					irpc->hdr.flcn_status = 1;
			}
			irpc->data[0] = (u8)(v >> 8);
			irpc->data[1] = (u8)(v & 0xff);
			mock_push_msg(cmd.hdr.unit_id, 0, cmd.hdr.seq_id);
			return;
		}
		if (g_mock_rpc_mode == 2)
			mock_push_msg(0x1f, 0, cmd.hdr.seq_id); /* RC unhandled */
		else
			mock_push_msg(cmd.hdr.unit_id, 0, cmd.hdr.seq_id);
		return;
	}
	if (addr == 0x4cc) {
		g_flcn_msgq_tail = val;
		g_no_mapping = g_loss == LOST_BEFORE_REPLY;
	}
	assert(addr != 0x0a4 || g_detach_order != LOST_PLM);
}

#define nvkm_msec(dev, ms, body) ({ \
	int __ret = -ETIMEDOUT; \
	for (int __i = 0; __i < 4; __i++) { \
		body; \
	} \
	if (g_flcn_msgq_head != g_flcn_msgq_tail) __ret = 0; \
	__ret; \
})

static void flush_work(int *work)
{
	assert(work == &g_active_pmu->base.recv.work);
	*work = 0;
}

""" + recovery + "\n" + pmu_rpc_fn + "\n" + pmu_detach_fn + "\n" + pmu_load_fn + "\n" + ltc_clear_fn + "\n" + ltc_gp100_fns + "\n" + vmm_cbc_fn + r"""

static inline void INIT_LIST_HEAD(struct list_head *h) { h->next = h; h->prev = h; }
static inline bool list_empty(const struct list_head *h) { return h->next == h; }
static inline void list_add_tail(struct list_head *n, struct list_head *h) {
	n->next = h; n->prev = h->prev; h->prev->next = n; h->prev = n;
}
static inline void list_del(struct list_head *e) {
	e->prev->next = e->next; e->next->prev = e->prev;
}
#define list_for_each_entry(pos, head, member) \
	for (pos = container_of((head)->next, typeof(*pos), member); \
	     &pos->member != (head); \
	     pos = container_of(pos->member.next, typeof(*pos), member))
#define kzalloc_obj(x) calloc(1, sizeof(x))
#define kfree(p) free(p)

enum nvkm_suspend_state { NVKM_SUSPEND_STATE_NONE = 0 };

#define nvkm_iccsense(p) container_of((p), struct nvkm_iccsense, subdev)
#define nvkm_trace(sd, ...) ((void)(sd))
static int failed, reads, writes;
static int expected_config = 7;
static int nv_wr16i2cr(int bus, int addr, int reg, int config)
{
	assert(bus == 1 && reg == 0 && (addr == 1 || addr == 2));
	assert(config == (addr == 1 ? expected_config : 7));
	writes++;
	return addr == failed ? -EIO : 0;
}

static int host_sample(struct nvkm_iccsense *icc, struct nvkm_iccsense_rail *rail)
{
	assert(icc && rail);
	reads++;
	return 50000000;
}

static int g_mock_pmu_power_ret = -ENODEV;
static u32 g_mock_pmu_power_mw = 0;

static int nvkm_pmu_power_mw(struct nvkm_pmu *pmu, u32 *mw) {
	(void)pmu;
	if (!g_ls_ready || g_mock_pmu_power_ret)
		return g_mock_pmu_power_ret ? g_mock_pmu_power_ret : -ENODEV;
	*mw = g_mock_pmu_power_mw;
	return 0;
}

""" + iccsense_pmu_fns + r"""

static void test_host_iccsense_resume(void)
{
	struct nvkm_device dev = {};
	struct nvkm_iccsense_sensor a = { .i2c = 1, .addr = 1, .config = 7 };
	struct nvkm_iccsense_sensor b = { .i2c = 1, .addr = 2, .config = 7 };
	struct nvkm_iccsense_rail x = { .read = host_sample }, y = { .read = host_sample };
	struct nvkm_iccsense icc = { .subdev.device = &dev, .host_rails_valid = true };

	INIT_LIST_HEAD(&icc.sensors);
	INIT_LIST_HEAD(&icc.rails);
	list_add_tail(&a.head, &icc.sensors);
	list_add_tail(&b.head, &icc.sensors);
	list_add_tail(&x.head, &icc.rails);
	list_add_tail(&y.head, &icc.rails);
	assert(!nvkm_iccsense_init(&icc.subdev));
	assert(icc.data_valid && writes == 2);
	assert(nvkm_iccsense_read_all(&icc) == 100000000);
	for (int i = 1; i <= 2; i++) {
		assert(!nvkm_iccsense_fini(&icc.subdev, NVKM_SUSPEND_STATE_NONE));
		failed = i;
		reads = writes = 0;
		assert(!nvkm_iccsense_init(&icc.subdev));
		assert(!icc.data_valid && writes == 2);
		assert(nvkm_iccsense_read_all(&icc) == -ENODATA && !reads);

		assert(!nvkm_iccsense_fini(&icc.subdev, NVKM_SUSPEND_STATE_NONE));
		failed = 0;
		assert(!nvkm_iccsense_init(&icc.subdev));
		assert(icc.data_valid && writes == 4);
		assert(nvkm_iccsense_read_all(&icc) == 100000000 && reads == 2);
	}

	/* Successful writes can still leave a wired channel stale. */
	a.type = NVBIOS_EXTDEV_INA3221;
	a.rail_mask = BIT(0) | BIT(2);
	const u16 invalid[] = { 0x5000, 0x5003, 0x5005, 0x5006, 0x4007, 0x1007, 0xd007 };

	for (size_t i = 0; i < sizeof(invalid) / sizeof(invalid[0]); i++) {
		expected_config = a.config = invalid[i];
		reads = writes = 0;
		assert(!nvkm_iccsense_init(&icc.subdev));
		assert(!icc.data_valid && writes == 2);
		assert(nvkm_iccsense_read_all(&icc) == -ENODATA && !reads);
	}
	expected_config = a.config = 0x5007;
	assert(!nvkm_iccsense_init(&icc.subdev));
	assert(icc.data_valid && nvkm_iccsense_read_all(&icc) == 100000000);

	/* A successful write cannot supply a missing monitor. */
	icc.host_rails_valid = false;
	assert(!nvkm_iccsense_init(&icc.subdev));
	assert(!icc.data_valid && nvkm_iccsense_read_all(&icc) == -ENODATA);
}

static void test_pmu_iccsense_power(void)
{
	struct nvkm_pmu pmu = {};
	struct nvkm_device dev = { .pmu = &pmu };
	struct nvkm_iccsense icc = {
		.subdev.device = &dev,
		.power_w_max = 180000,
		.power_w_crit = 216000,
	};
	INIT_LIST_HEAD(&icc.sensors);
	INIT_LIST_HEAD(&icc.rails);

	/* 1. Non-PLM-locked board must NOT attach PMU power rail */
	icc.pmu_plm_locked = false;
	g_ls_ready = true;
	g_mock_pmu_power_ret = 0;
	g_mock_pmu_power_mw = 15420;
	assert(nvkm_iccsense_init(&icc.subdev) == 0);
	assert(!icc.data_valid && list_empty(&icc.rails) && !icc.pmu_rail);

	/* 2. PLM-locked board without PMU LS ready stays disabled (zero regression) */
	icc.pmu_plm_locked = true;
	g_ls_ready = false;
	assert(nvkm_iccsense_init(&icc.subdev) == 0);
	assert(!icc.data_valid && list_empty(&icc.rails) && !icc.pmu_rail);

	/* 3. PLM-locked board WITH live PMU power enables hwmon + gp100_clk TDP */
	g_ls_ready = true;
	g_mock_pmu_power_ret = 0;
	g_mock_pmu_power_mw = 15420;
	assert(nvkm_iccsense_init(&icc.subdev) == 0);
	assert(icc.data_valid && !list_empty(&icc.rails) && icc.pmu_rail != NULL);
	assert(nvkm_iccsense_read_all(&icc) == 15420000);

	/* 4. Load reading scales accurately to uW */
	g_mock_pmu_power_mw = 182500;
	assert(nvkm_iccsense_read_all(&icc) == 182500000);

	/* 5. Out-of-range (> 1000 W) reading rejected before int overflow */
	g_mock_pmu_power_mw = 2500000;
	assert(nvkm_iccsense_read_all(&icc) == -ERANGE);

	/* 6. Clean fini + re-init produces no leak and no duplicate rail */
	g_mock_pmu_power_mw = 18000;
	assert(nvkm_iccsense_fini(&icc.subdev, NVKM_SUSPEND_STATE_NONE) == 0);
	assert(!icc.data_valid && list_empty(&icc.rails) && !icc.pmu_rail);
	assert(nvkm_iccsense_init(&icc.subdev) == 0);
	assert(icc.data_valid && icc.pmu_rail != NULL);
	assert(nvkm_iccsense_read_all(&icc) == 18000000);
	assert(nvkm_iccsense_fini(&icc.subdev, NVKM_SUSPEND_STATE_NONE) == 0);
}

static void mock_cbc_clear(struct nvkm_ltc *ltc, u32 start, u32 limit)
{
	(void)ltc;
	assert(start <= limit);
	u32 cnt = limit - start + 1;
	g_cbc_clear_calls++;
	g_cbc_clear_total_lines += cnt;
	if (cnt > g_cbc_clear_max_chunk)
		g_cbc_clear_max_chunk = cnt;
}
static void mock_cbc_wait(struct nvkm_ltc *ltc) { (void)ltc; }

static const struct nvkm_ltc_func mock_ltc_func = {
	.cbc_clear = mock_cbc_clear,
	.cbc_wait = mock_cbc_wait,
};

static void test_pmu_load_gates(void)
{
	struct nvkm_device dev = { .card_type = GP100, .chipset = 0x134 };
	struct gp102_pmu pmu = { .base.subdev.device = &dev };
	struct nvkm_pmu_fwif fwif = {};

	/* Default (NvPmuLs unset) MUST stay disabled (opt-in) even with full fw set */
	g_sec2_sig2_present = true;
	g_acr_v1_load_present = true;
	g_acr_v1_bl_present = true;
	g_pmu_lsfw_loaded = false;
	g_nv_pmu_ls_opt = -1;
	assert(gp102_pmu_load(&pmu.base, 0, &fwif) == -ENODEV);
	assert(!g_pmu_lsfw_loaded);

	/* Missing sec2/sig-2.bin MUST fail closed to prevent mbox 0x17 */
	g_sec2_sig2_present = false;
	g_acr_v1_load_present = true;
	g_acr_v1_bl_present = true;
	g_pmu_lsfw_loaded = false;
	g_nv_pmu_ls_opt = 1;
	assert(gp102_pmu_load(&pmu.base, 0, &fwif) == -ENODEV);
	assert(!g_pmu_lsfw_loaded);

	/* Missing acr/ucode_load-1.bin or acr/bl-1.bin MUST fail closed */
	g_sec2_sig2_present = true;
	g_acr_v1_load_present = false;
	assert(gp102_pmu_load(&pmu.base, 0, &fwif) == -ENODEV);
	assert(!g_pmu_lsfw_loaded);

	g_acr_v1_load_present = true;
	g_acr_v1_bl_present = false;
	assert(gp102_pmu_load(&pmu.base, 0, &fwif) == -ENODEV);
	assert(!g_pmu_lsfw_loaded);

	/* Complete set (sec2/sig-2 + acr v1) on GP104 with NvPmuLs=1 succeeds */
	g_acr_v1_bl_present = true;
	assert(gp102_pmu_load(&pmu.base, 0, &fwif) == 0);
	assert(g_pmu_lsfw_loaded);

	/* NvPmuLs=0 disables PMU LS cleanly */
	g_pmu_lsfw_loaded = false;
	g_nv_pmu_ls_opt = 0;
	assert(gp102_pmu_load(&pmu.base, 0, &fwif) == -ENODEV);
	assert(!g_pmu_lsfw_loaded);

	/* Non-Pascal chipset (TU102 = 0x162) rejected */
	g_nv_pmu_ls_opt = 1;
	dev.card_type = 0x160;
	dev.chipset = 0x162;
	assert(gp102_pmu_load(&pmu.base, 0, &fwif) == -ENODEV);
	assert(!g_pmu_lsfw_loaded);
}

static void test_pmu_fbq_rpc(void)
{
	struct nvkm_bar bar = {};
	struct nvkm_device dev = { .bar = &bar };
	struct nvkm_memory ss = { .size = 0x20000, .buf = calloc(1, 0x20000) };
	struct gp102_pmu pmu = {
		.base.subdev.device = &dev,
		.ss_mem = &ss,
		.ss_cmdq_off = { NV_PMU_SS_OFF_CMDQ(0), NV_PMU_SS_OFF_CMDQ(1) },
		.ss_msgq_off = NV_PMU_SS_OFF_MSGQ,
		.dmem_heap_off = 0x8000,
		.dmem_heap_size = 0x400,
		.cmdq_phy_id = { 0, 1 },
		.msgq_phy_id = 0,
		.rtos_ready = true,
	};
	g_active_pmu = &pmu;
	memset(g_flcn_cmdq_head, 0, sizeof(g_flcn_cmdq_head));
	g_flcn_msgq_head = g_flcn_msgq_tail = 0;

	/* 1. Happy path WRITE_CBC_BASE with async event skipped before reply */
	struct nv_pmu_rpc_acr_write_cbc_base rpc = {
		.hdr.unit_id = NV_PMU_UNIT_ACR,
		.hdr.function = NV_PMU_RPC_ID_ACR_WRITE_CBC_BASE,
		.cbc_base = 0x001234,
	};
	g_mock_rpc_mode = 1;
	g_mock_rpc_reply_status = 0;
	g_mock_rpc_reply_extra = 42000;
	g_gone = true;
	assert(gp102_pmu_rpc(&pmu.base, NV_PMU_UNIT_ACR, &rpc, sizeof(rpc)) == -ENODEV);
	assert(!pmu.rpc_mutex.locked && !bar.flushes);
	g_gone = false;
	assert(gp102_pmu_rpc(&pmu.base, NV_PMU_UNIT_ACR, &rpc, sizeof(rpc)) == 0);
	assert(rpc.hdr.flcn_status == 0);
	assert(rpc.hdr.exec_time_pmu_ns == 42000);
	assert(g_flcn_cmdq_head[1] == 1);
	assert(g_flcn_msgq_tail == g_flcn_msgq_head);
	assert(bar.flushes == 1);

	/* 2. RC unhandled cmd returns -EOPNOTSUPP */
	g_mock_rpc_mode = 2;
	assert(gp102_pmu_rpc(&pmu.base, NV_PMU_UNIT_PMGR, &rpc, sizeof(rpc)) == -EOPNOTSUPP);

	/* 3. Oversized RPC exceeding dmem_heap_size rejected before touching HW */
	u8 big[0x400];
	memset(big, 0, sizeof(big));
	g_mock_rpc_mode = 0;
	assert(gp102_pmu_rpc(&pmu.base, NV_PMU_UNIT_ACR, big, sizeof(big)) == -EINVAL);
	assert(g_flcn_cmdq_head[1] == 2); /* unchanged */

	/* 4. Timeout returns -ETIMEDOUT */
	g_mock_rpc_mode = 3;
	assert(gp102_pmu_rpc(&pmu.base, NV_PMU_UNIT_ACR, &rpc, sizeof(rpc)) == -ETIMEDOUT);

	/* 5. 580 dGPU MSGQ completion with hdr.seq_id=0 and cmd_seq at +0x14 */
	g_mock_rpc_mode = 4;
	g_mock_rpc_reply_status = 0;
	g_mock_rpc_reply_extra = 99000;
	assert(gp102_pmu_rpc(&pmu.base, NV_PMU_UNIT_ACR, &rpc, sizeof(rpc)) == 0);
	assert(rpc.hdr.exec_time_pmu_ns == 99000);
	assert(g_flcn_msgq_tail == g_flcn_msgq_head);

	/* A lost link must not cause another BAR mapping, even for diagnostics. */
	for (g_loss = BAD_HEAD; g_loss <= LOST_BEFORE_REPLY; ++g_loss) {
		int expected = g_loss == BAD_HEAD || g_loss == BAD_TAIL ? -EIO : -ENODEV;

		g_gone = false;
		g_flcn_msgq_head = g_flcn_msgq_tail = 0;
		assert(gp102_pmu_rpc(&pmu.base, NV_PMU_UNIT_ACR, &rpc, sizeof(rpc)) == expected);
		assert(g_no_mapping && !pmu.rpc_mutex.locked && !ss.kmap_depth);
		g_no_mapping = false;
	}
	g_loss = LINK_OK;
	g_gone = false;
	g_flcn_msgq_head = g_flcn_msgq_tail = 0;

	/* Loss detected by the BAR flush must prevent ringing the doorbell. */
	u32 head = g_flcn_cmdq_head[1];
	g_mock_rpc_mode = 6;
	assert(gp102_pmu_rpc(&pmu.base, NV_PMU_UNIT_ACR, &rpc, sizeof(rpc)) == -ENODEV);
	assert(!pmu.rpc_mutex.locked && g_gone && g_flcn_cmdq_head[1] == head);
	g_mock_rpc_mode = 0;

	/* Even if reset is unsafe, release software ownership exactly once. */
	const struct nvkm_falcon_func ops = { .reset_eng = reset_eng };
	int preos = 0;
	dev.devinit = &preos;
	pmu.base.falcon.func = &ops;
	for (int i = 0; i < 3; i++) {
		pmu.falcon_held = pmu.rtos_ready = true;
		pmu.base.falcon.owner = &pmu.base.subdev;
		g_gone = i == 0;
		g_boot0 = i == 1 ? ~0U : 0;
		gp102_pmu_restore_preos(&pmu);
		assert(!pmu.falcon_held && !pmu.rtos_ready && g_puts == i + 1);
		assert(g_gone == (i != 2));
		assert(preos == (i == 2) && g_resets == preos);
	}
	g_gone = false;
	g_boot0 = 0;
	free(ss.buf);
}

static int mock_reset_eng(struct nvkm_falcon *falcon)
{
	assert(falcon == &g_active_pmu->base.falcon);
	assert(g_flcn_msgq_tail == g_flcn_msgq_head);
	assert(!g_active_pmu->rtos_ready && !g_active_pmu->rpc_mutex.locked);
	g_reset_count++;
	return g_detach_order == RESET_ERROR ? -ETIMEDOUT : 0;
}

static void test_pmu_detach(void)
{
	static const struct nvkm_falcon_func func = { .reset_eng = mock_reset_eng };
	static const struct {
		enum detach_order order;
		u8 seq;
		u8 status;
		unsigned int resets;
	} cases[] = {
		{ REPLY_FIRST, 42, 0, 1 },
		{ NOTIFY_FIRST, 255, 0, 1 },
		{ NOTIFY_FIRST, 0, 0, 1 },
		{ REPLY_ONLY, 42, 0, 0 },
		{ NOTIFY_ONLY, 0, 0, 0 },
		{ WRONG_SEQUENCE, 0, 0, 0 },
		{ NOTIFY_FIRST, 42, 1, 0 },
		{ SHORT_REPLY, 0, 0, 0 },
		{ UNRELATED_REPLY, 0, 0, 0 },
		{ BAD_NOTIFY_SEQ, 0, 0, 0 },
		{ BAD_NOTIFY_FLAGS, 0, 0, 0 },
		{ MISSING_WRITEBACK, 0, 0, 0 },
		{ LOST_PLM, 42, 0, 0 },
		{ LOCKED_PLM, 42, 0, 0 },
		{ RESET_ERROR, 42, 0, 1 },
		{ LOST_AFTER_RESET, 42, 0, 1 },
	};
	struct nvkm_bar bar = {};
	struct nvkm_device dev = { .bar = &bar };
	struct nvkm_memory ss = { .size = 0x20000, .buf = calloc(1, 0x20000) };
	struct gp102_pmu pmu = {
		.base.subdev.device = &dev,
		.base.falcon.func = &func,
		.ss_mem = &ss,
		.ss_cmdq_off = { NV_PMU_SS_OFF_CMDQ(0), NV_PMU_SS_OFF_CMDQ(1) },
		.ss_msgq_off = NV_PMU_SS_OFF_MSGQ,
		.dmem_heap_size = 0x400,
		.cmdq_phy_id = { 0, 1 },
	};

	g_active_pmu = &pmu;
	g_mock_rpc_mode = 4;
	for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		g_gone = false;
		g_boot0 = 0;
		pmu.rtos_ready = pmu.falcon_held = pmu.base.initmsg_received = true;
		pmu.base.recv.work = 1;
		pmu.rpc_seq = cases[i].seq;
		g_reset_count = g_mask_count = g_put_count = g_preos_count = 0;
		g_mock_rpc_reply_status = cases[i].status;
		g_detach_order = cases[i].order;
		g_mock_rpc_reply_extra = g_detach_order == MISSING_WRITEBACK ? 0 : 11328;
		memset(g_flcn_cmdq_head, 0, sizeof(g_flcn_cmdq_head));
		g_flcn_msgq_head = g_flcn_msgq_tail = NV_PMU_FBQ_MSG_NUM_ELEMENTS - 1;
		gp102_pmu_shutdown(&pmu, -EIO);
		assert(g_flcn_cmdq_head[0] == 1 && g_flcn_cmdq_head[1] == 0);
		assert(g_flcn_msgq_head == g_flcn_msgq_tail);
		assert(!pmu.rtos_ready && !pmu.rpc_mutex.locked && !ss.kmap_depth);
		assert(!pmu.falcon_held && !pmu.base.initmsg_received && g_put_count == 1);
		assert(g_mask_count == cases[i].resets && g_reset_count == cases[i].resets);
		assert(g_preos_count == (cases[i].resets && g_detach_order != RESET_ERROR &&
					 g_detach_order != LOST_AFTER_RESET));
		/* Later fini cannot issue a second interrupt clear, reset or put. */
		gp102_pmu_shutdown(&pmu, 0);
		assert(g_mask_count == cases[i].resets && g_reset_count == cases[i].resets);
		assert(g_put_count == 1);
	}
	g_gone = false;
	g_boot0 = 0;
	g_detach_order = REPLY_FIRST;
	/* A failed first fan SET already established BOOT0 loss. */
	pmu.rtos_ready = pmu.falcon_held = pmu.base.initmsg_received = true;
	g_reset_count = g_mask_count = g_put_count = g_preos_count = 0;
	g_flcn_cmdq_head[0] = 0;
	gp102_pmu_shutdown(&pmu, -ENODEV);
	assert(!g_flcn_cmdq_head[0] && !g_mask_count && !g_reset_count && !g_preos_count);
	assert(!pmu.rtos_ready && !pmu.falcon_held && !pmu.base.initmsg_received && g_put_count == 1);
	g_mock_rpc_reply_status = 0;
	g_mock_rpc_mode = 0;
	g_gone = false;
	free(ss.buf);
}

static void test_ltc_cbc_and_vmm(void)
{
	struct nvkm_ram ram = { .size = 8ULL * 1024 * 1024 * 1024 }; /* 8 GiB GP104 */
	struct nvkm_fb fb = { .ram = &ram };
	struct nvkm_pmu pmu = {};
	struct nvkm_device dev = { .fb = &fb, .pmu = &pmu };
	struct nvkm_ltc ltc = {
		.func = &mock_ltc_func,
		.subdev.device = &dev,
		.ltc_nr = 8,
		.lts_nr = 4,
	};
	dev.ltc = &ltc;

	/* GP104 hardware values: CBC_PARAM slices=4 cl=512B, CBC_PARAM2 gobs=8 */
	g_reg_cbc_param = (4U << 28);
	g_reg_cbc_param2 = 0x221b0008U;
	g_has_ls_fw = true;
	g_ls_ready = true;
	g_nv_ltc_cbc_opt = true;
	g_ram_alloc_fail = 0;
	g_ram_alloc_addr = 0x1fc000000ULL;

	assert(gp100_ltc_oneinit_tag_ram(&ltc) == 0);
	assert(ltc.num_tags == 131073); /* 1 + 8GiB/64KiB */
	assert(ltc.tag_ram != NULL);
	/* tag_align = 8 << 11 = 0x4000; 0x1fc000000 / 0x4000 = 0x7f000 */
	assert(ltc.tag_base == 0x7f000);

	/* Readback mismatch must fail closed and leave cbc_ready == false */
	g_reg_cbc_base = 0;
	g_write_cbc_base_ret = 0;
	g_write_cbc_base_updates_reg = false;
	assert(gp100_ltc_init_cbc(&ltc) == -EIO);
	assert(!ltc.cbc_ready);
	assert(g_write_cbc_base_val == ltc.tag_base);

	/* Happy path: WRITE_CBC_BASE matches readback, chunked clear runs */
	g_write_cbc_base_updates_reg = true;
	g_cbc_clear_calls = 0;
	g_cbc_clear_total_lines = 0;
	g_cbc_clear_max_chunk = 0;
	assert(gp100_ltc_init_cbc(&ltc) == 0);
	assert(ltc.cbc_ready);
	assert(g_cbc_clear_total_lines == 131073);
	assert(g_cbc_clear_max_chunk <= 16384);
	assert(g_cbc_clear_calls == 9); /* ceil(131073 / 16384) */

	/* VMM once-per-nvkm_memory comptag clear + bounds guard */
	struct nvkm_mm_node n2 = { .offset = 0x20000, .length = 0x100, .next = NULL }; /* 512M + 1M */
	struct nvkm_mm_node n1 = { .offset = 0x10000, .length = 0x200, .next = &n2 }; /* 256M + 2M */
	struct nvkm_memory bo = {};
	struct nvkm_vmm_map map = { .memory = &bo, .mem = &n1 };

	g_cbc_clear_calls = 0;
	g_cbc_clear_total_lines = 0;
	assert(gp100_vmm_cbc_clear_mem(&dev, &map) == true);
	assert(g_cbc_clear_calls == 2);
	assert(g_cbc_clear_total_lines == 32 + 16); /* 2M/64K + 1M/64K */

	/* Second mapping of the SAME BO must NOT re-clear live compressed tags */
	assert(gp100_vmm_cbc_clear_mem(&dev, &map) == true);
	assert(g_cbc_clear_calls == 2);

	/* Out-of-bounds VRAM address must reject compression cleanly */
	struct nvkm_mm_node oob = { .offset = 0x200000, .length = 0x10, .next = NULL }; /* 8 GiB OOB */
	struct nvkm_memory bo_oob = {};
	struct nvkm_vmm_map map_oob = { .memory = &bo_oob, .mem = &oob };
	assert(gp100_vmm_cbc_clear_mem(&dev, &map_oob) == false);
	assert(g_cbc_clear_calls == 2);

	nvkm_memory_unref(&ltc.tag_ram);
}

static void test_pmu_i2c_ina3221_power(void)
{
	struct nvkm_bar bar = {};
	struct nvkm_iccsense icc = {
		.pmu_sensor = {
			.valid = true,
			.type = NVBIOS_EXTDEV_INA3221,
			.i2c_port = 2,
			.addr = 0x40,
			.rail_mask = 0x7,
			.uohm = { 5000, 5000, 5000 },
		},
	};
	struct nvkm_device dev = { .bar = &bar, .iccsense = &icc };
	u8 ss_buf[0x280000];
	struct nvkm_memory ss_mem = { .buf = ss_buf, .size = sizeof(ss_buf) };
	struct gp102_pmu pmu = {
		.base = { .subdev = { .device = &dev } },
		.ss_mem = &ss_mem,
		.ss_cmdq_off = { NV_PMU_SS_OFF_CMDQ(0), NV_PMU_SS_OFF_CMDQ(1) },
		.ss_msgq_off = NV_PMU_SS_OFF_MSGQ,
		.dmem_heap_size = 2048,
		.cmdq_phy_id = { 0, 1 },
		.rtos_ready = true,
	};
	u32 mw = 0;

	memset(ss_buf, 0, sizeof(ss_buf));
	memset(g_flcn_cmdq_head, 0, sizeof(g_flcn_cmdq_head));
	memset(g_mock_ina_regs, 0, sizeof(g_mock_ina_regs));
	g_flcn_msgq_head = 0;
	g_flcn_msgq_tail = 0;
	g_active_pmu = &pmu;
	g_mock_rpc_mode = 5;
	g_mock_rpc_reply_status = 0;

	/* Bad ID must fail closed */
	g_mock_ina_regs[0xfe] = 0x1234;
	g_mock_ina_regs[0xff] = 0x3220;
	assert(gp102_pmu_power_mw(&pmu.base, &mw) == -ENODEV);
	assert(!pmu.ina_validated);

	/* Valid TI INA3221: ch0 12.0V @ 5mV shunt (5 mOhm -> 1A = 12W = 12000mW),
	 * ch1 negative shunt (clamped to 0), ch2 12.0V @ 10mV shunt (2A = 24W = 24000mW) => 36000mW */
	g_mock_ina_regs[0xfe] = 0x5449;
	g_mock_ina_regs[0xff] = 0x3220;
	g_mock_ina_regs[0x00] = 0x7127;
	g_mock_ina_regs[0x01] = (u16)(125 << 3);  /* 125 * 40uV = 5000uV -> 1A */
	g_mock_ina_regs[0x02] = (u16)(1500 << 3); /* 1500 * 8mV = 12000mV */
	g_mock_ina_regs[0x03] = (u16)(-8);        /* negative shunt -> 0W */
	g_mock_ina_regs[0x04] = (u16)(1500 << 3);
	g_mock_ina_regs[0x05] = (u16)(250 << 3);  /* 250 * 40uV = 10000uV -> 2A */
	g_mock_ina_regs[0x06] = (u16)(1500 << 3);

	/* Stale data registers can still yield a plausible positive total. */
	mw = 123;
	g_fail_ina_config = true;
	assert(gp102_pmu_power_mw(&pmu.base, &mw) == -EIO);
	assert(!pmu.ina_validated && mw == 123);
	g_fail_ina_config = false;

	for (u16 mode = 0; mode < 7; mode++) {
		g_mock_ina_regs[0] = 0x7000 | mode;
		assert(gp102_pmu_power_mw(&pmu.base, &mw) == -ENODATA);
		assert(!pmu.ina_validated && mw == 123);
	}
	g_mock_ina_regs[0] = 0xffff;
	assert(gp102_pmu_power_mw(&pmu.base, &mw) == -ENODATA);
	assert(!pmu.ina_validated && mw == 123);

	/* Channel two is off. Accept only a board using channels one and three. */
	g_mock_ina_regs[0] = 0x5127;
	assert(gp102_pmu_power_mw(&pmu.base, &mw) == -ENODATA);
	assert(!pmu.ina_validated && mw == 123);
	icc.pmu_sensor.rail_mask = BIT(0) | BIT(2);
	assert(!gp102_pmu_power_mw(&pmu.base, &mw));
	assert(pmu.ina_validated && mw == 36000U);

	pmu.ina_validated = false;
	icc.pmu_sensor.rail_mask = BIT(0);
	g_mock_ina_regs[0] = 0x1127;
	assert(gp102_pmu_power_mw(&pmu.base, &mw) == -ENODATA);
	assert(!pmu.ina_validated && mw == 36000U);
	icc.pmu_sensor.rail_mask = 0x7;
	g_mock_ina_regs[0] = 0x7127;
	assert(gp102_pmu_power_mw(&pmu.base, &mw) == 0);
	assert(pmu.ina_validated);
	assert(mw == 36000U);
	g_ina_config_reads = 0;
	assert(!gp102_pmu_power_mw(&pmu.base, &mw));
	assert(!g_ina_config_reads && mw == 36000U);
	g_mock_rpc_mode = 0;
}

int main(void)
{
	test_pmu_load_gates();
	test_pmu_fbq_rpc();
	test_pmu_detach();
	test_pmu_i2c_ina3221_power();
	test_ltc_cbc_and_vmm();
	test_host_iccsense_resume();
	test_pmu_iccsense_power();
	printf("PASS: nouveau GP10x PMU LS + FBQ RPC + LTC CBC + PMU power host tests\n");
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

    compilers = [c for c in ("clang", "gcc") if shutil.which(c)]
    if not compilers:
        print("FAIL: neither clang nor gcc found", file=sys.stderr)
        return 1

    mutations = [
        "drop-sec2-v2-gate",
        "drop-acr-v1-gate",
        "drop-cbc-readback",
        "drop-cbc-bounds",
        "drop-once-clear",
        "drop-rpc-heap-check",
        "ignore-ina-mode",
        "reverse-ina-channels",
        "ignore-ina-reset",
        "ignore-host-write",
        "ignore-host-mode",
        "drop-pmu-power-cap",
        "drop-pmu-power-plm-gate",
        "drop-580-msgq-seq",
        "drop-msgq-size",
        "drop-msgq-head",
        "drop-detach-notification",
        "drop-detach-status",
        "ignore-detach-failure",
        "default-nvpmuls-true",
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
            print(f"PASS: all GP10x PMU LS + LTC CBC + PMU power host tests + {len(mutations)} negative-control mutations")
        return 0

    if args.out is not None:
        args.out.mkdir(parents=True, exist_ok=True)
        return run_in_dir(args.out)

    with tempfile.TemporaryDirectory(prefix="gp10x-pmu-cbc-") as td:
        return run_in_dir(pathlib.Path(td))


if __name__ == "__main__":
    sys.exit(main())
