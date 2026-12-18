#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Host tests for Pascal (GP10x) runtime idle MCLK park/unpark state machine,
active display scanout guard, and FB_PAUSE/self-refresh transitions
(Clang + GCC, ASan + UBSan).
"""

import argparse
import pathlib
import shutil
import subprocess
import sys
import tempfile

ROOT = pathlib.Path(__file__).resolve().parents[2]
RAM_GP100_C = ROOT / "drivers/gpu/drm/nouveau/nvkm/subdev/fb/ramgp100.c"
RAM_GP102_C = ROOT / "drivers/gpu/drm/nouveau/nvkm/subdev/fb/ramgp102.c"
FIFO_BASE_C = ROOT / "drivers/gpu/drm/nouveau/nvkm/engine/fifo/base.c"
FIFO_GF100_C = ROOT / "drivers/gpu/drm/nouveau/nvkm/engine/fifo/gf100.c"
FIFO_GK104_C = ROOT / "drivers/gpu/drm/nouveau/nvkm/engine/fifo/gk104.c"
FIFO_GK208_C = ROOT / "drivers/gpu/drm/nouveau/nvkm/engine/fifo/gk208.c"
FIFO_GP100_C = ROOT / "drivers/gpu/drm/nouveau/nvkm/engine/fifo/gp100.c"
FIFO_GV100_C = ROOT / "drivers/gpu/drm/nouveau/nvkm/engine/fifo/gv100.c"
DEVFREQ_C = ROOT / "drivers/gpu/drm/nouveau/nvkm/subdev/clk/gp100_devfreq.c"


def extract_block(text: str, start_marker: str, end_marker: str) -> str:
    s = text.find(start_marker)
    if s < 0:
        raise RuntimeError(f"start marker not found: {start_marker!r}")
    e = text.find(end_marker, s)
    if e < 0:
        raise RuntimeError(f"end marker not found: {end_marker!r}")
    return text[s:e]


def build_source(mutation: str | None) -> str:
    ram_txt = RAM_GP100_C.read_text()
    ram102_txt = RAM_GP102_C.read_text()
    fifo_base_txt = FIFO_BASE_C.read_text()
    fifo_gf100_txt = FIFO_GF100_C.read_text()
    fifo_gk104_txt = FIFO_GK104_C.read_text()
    fifo_gk208_txt = FIFO_GK208_C.read_text()
    fifo_gp100_txt = FIFO_GP100_C.read_text()
    fifo_gv100_txt = FIFO_GV100_C.read_text()
    df_txt = DEVFREQ_C.read_text()

    assert ".fb_active_get = gp100_ram_fb_active_get" in ram102_txt, \
        "gp102_ram missing .fb_active_get hook"
    assert ".fb_active_put = gp100_ram_fb_active_put" in ram102_txt, \
        "gp102_ram missing .fb_active_put hook"
    assert ".fb_pause_lock = gp100_ram_fb_pause_lock" in ram102_txt, \
        "gp102_ram missing .fb_pause_lock hook"
    assert ".fb_pause_unlock = gp100_ram_fb_pause_unlock" in ram102_txt, \
        "gp102_ram missing .fb_pause_unlock hook"
    assert ".sched_idle = gk104_fifo_sched_idle" in fifo_gp100_txt, \
        "gp100_fifo missing .sched_idle hook"
    assert ".busy = gk104_runq_busy" in fifo_gk104_txt, \
        "gk104_runq missing .busy hook"
    assert ".busy = gk104_runq_busy" in fifo_gk208_txt, \
        "gk208_runq missing .busy hook"
    assert ".busy = gk104_runq_busy" in fifo_gv100_txt, \
        "gv100_runq missing .busy hook"

    fifo_idle = extract_block(
        fifo_base_txt,
        "bool\nnvkm_fifo_idle(",
        "void\nnvkm_fifo_pause(",
    )
    engn_idle = extract_block(
        fifo_gk104_txt,
        "bool\ngk104_engn_idle(",
        "const struct nvkm_engn_func",
    )
    runq_idle_and_busy = extract_block(
        fifo_gk104_txt,
        "bool\ngk104_runq_idle(",
        "static const struct nvkm_bitfield",
    )
    runl_pending = extract_block(
        fifo_gk104_txt,
        "bool\ngk104_runl_pending(",
        "void\ngk104_runl_commit(",
    )
    sched_idle = extract_block(
        fifo_gk104_txt,
        "bool\ngk104_fifo_sched_idle(",
        "int\ngk104_fifo_chid_nr(",
    )
    preempt_pending = extract_block(
        fifo_gf100_txt,
        "bool\ngf100_runl_preempt_pending(",
        "static void",
    )
    fifo_helpers = "\n".join([
        engn_idle,
        runq_idle_and_busy,
        runl_pending,
        sched_idle,
        preempt_pending,
        fifo_idle,
    ])

    ram_counter = extract_block(
        ram_txt,
        "static bool\ngp100_ram_poll_mask(",
        "static void\ngp100_ram_fb_flush(",
    )
    ram_disp_and_park = extract_block(
        ram_txt,
        "bool\ngp100_ram_display_active(",
        "int\ngp100_ram_init(",
    )
    df_step = extract_block(
        df_txt,
        "enum gp100_mclk_idle_action {",
        "static struct gp100_devfreq *",
    )

    if mutation == "drop-disp-active-guard":
        old = "gp100_ram_display_active(device) ||"
        new = "(0 && gp100_ram_display_active(device)) ||"
        assert old in ram_disp_and_park, "mutation target missing"
        ram_disp_and_park = ram_disp_and_park.replace(old, new, 1)
    elif mutation == "reuse-idle-sample":
        old = "*sample_ms = 0;"
        assert old in df_step, "mutation target missing"
        df_step = df_step.replace(old, "", 1)
    elif mutation == "park-without-sample":
        old = "if (!parked && add &&"
        assert old in df_step, "mutation target missing"
        df_step = df_step.replace(old, "if (!parked &&", 1)
    elif mutation == "drop-idle-hysteresis":
        old = "if (!parked && add && *idle_ms >= GP100_MCLK_IDLE_PARK_MS)"
        new = "if (!parked && add)"
        assert old in df_step, "mutation target missing"
        df_step = df_step.replace(old, new, 1)
    elif mutation == "drop-unpark-on-pin":
        old = "if (pinned || disp_active || !at_min_freq ||"
        new = "if ((pinned && 0) || disp_active || !at_min_freq ||"
        assert old in df_step, "mutation target missing"
        df_step = df_step.replace(old, new, 1)
    elif mutation == "unpark-while-busy":
        old = "if (!gp100_ram_wait_engines_idle(device, 2000)) {"
        new = "if (0 && !gp100_ram_wait_engines_idle(device, 2000)) {"
        assert old in ram_disp_and_park, "mutation target missing"
        ram_disp_and_park = ram_disp_and_park.replace(old, new, 1)
    elif mutation == "drop-force-boot-mclk-lock":
        old = "\tif (ret != -EBUSY)\n\t\tWRITE_ONCE(gr->idle_park_ready, false);\n\tmutex_unlock(&gr->mclk_lock);"
        new = "\tmutex_unlock(&gr->mclk_lock);"
        assert old in ram_disp_and_park, "mutation target missing"
        ram_disp_and_park = ram_disp_and_park.replace(old, new, 1)
    elif mutation == "drop-force-boot-ebusy-retry":
        old = "\tif (ret != -EBUSY)\n\t\tWRITE_ONCE(gr->idle_park_ready, false);"
        new = "\tWRITE_ONCE(gr->idle_park_ready, false);"
        assert old in ram_disp_and_park, "mutation target missing"
        ram_disp_and_park = ram_disp_and_park.replace(old, new, 1)
    elif mutation == "drop-fb-active-guard":
        old = "atomic_read(&gr->fb_active_count) > 0 ||"
        new = "(0 && atomic_read(&gr->fb_active_count) > 0) ||"
        assert old in ram_disp_and_park, "mutation target missing"
        ram_disp_and_park = ram_disp_and_park.replace(old, new, 1)
    elif mutation == "drop-pfifo-chsw-guard":
        old = "!(stat & 0xe0008000U)"
        new = "!(stat & 0x80000000U)"
        assert old in fifo_helpers, "mutation target missing"
        fifo_helpers = fifo_helpers.replace(old, new, 1)
    elif mutation == "drop-runlist-pending-guard":
        old = "if (runl->func->pending && runl->func->pending(runl))"
        new = "if (0 && runl->func->pending && runl->func->pending(runl))"
        assert old in fifo_helpers, "mutation target missing"
        fifo_helpers = fifo_helpers.replace(old, new, 1)
    elif mutation == "drop-pbdma-status-busy-check":
        old = "return pbdma == 0xffffffffU || (pbdma & 0xeeeeeeeeU) != 0U;"
        new = "(void)pbdma; return false;"
        assert old in fifo_helpers, "mutation target missing"
        fifo_helpers = fifo_helpers.replace(old, new, 1)
    elif mutation == "narrow-pbdma-sem-mask":
        old = "(pbdma & 0xeeeeeeeeU) != 0U"
        new = "(pbdma & 0xe000eeeeU) != 0U"
        assert old in fifo_helpers, "mutation target missing"
        fifo_helpers = fifo_helpers.replace(old, new, 1)
    elif mutation == "drop-sched-runlist-fetch-guard":
        old = "!(stat & (BIT(1) | BIT(2)))"
        new = "!(stat & BIT(1))"
        assert old in fifo_helpers, "mutation target missing"
        fifo_helpers = fifo_helpers.replace(old, new, 1)
    elif mutation == "skip-bad0-engine-status":
        old = "return stat != 0xffffffffU && !(stat & 0xe0008000U);"
        new = ("return stat != 0xffffffffU && "
               "((stat & 0xfff00000U) == 0xbad00000U || !(stat & 0xe0008000U));")
        assert old in fifo_helpers, "mutation target missing"
        fifo_helpers = fifo_helpers.replace(old, new, 1)
    elif mutation == "drop-fb-pause-lock":
        old = "down_write(&gr->pause_lock);"
        assert old in ram_disp_and_park, "mutation target missing"
        ram_disp_and_park = ram_disp_and_park.replace(old, "").replace("up_write(&gr->pause_lock);", "")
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

#define U32_MAX UINT32_MAX
#define BIT(nr) (1U << (nr))
#define min_t(type, a, b) ((type)(a) < (type)(b) ? (type)(a) : (type)(b))
#define container_of(ptr, type, member) \
	((type *)((char *)(ptr) - offsetof(type, member)))

#define GP100_TRIM_FBPA_CNTR_CFG	0x132128
#define GP100_TRIM_FBPA_CNTR_CNT	0x13212c
#define GP100_DRAMPLL_REG		0x132000
#define GP100_TRIM_MCLK_ALT		0x137300
#define GP100_PPWR_OUTPUT_SET		0x10a7e0
#define GP100_PPWR_OUTPUT_CLR		0x10a7e4
#define GP100_PPWR_OUTPUT_STAT		0x10a7c4
#define GP100_PPWR_FB_PAUSE		BIT(2)
#define GP100_PFIFO_RUNLIST_STATUS(i)	(0x002284 + ((i) * 0x08))
#define GP100_PFIFO_RUNLIST_PENDING	BIT(20)
#define GP100_PFIFO_PREEMPT_STATUS	0x002634
#define GP100_PFIFO_PREEMPT_PENDING	BIT(20)
#define GP100_PFIFO_SCHED_STATUS	0x00263c
#define GP100_PFIFO_SCHED_CHSW		BIT(1)
#define GP100_PFIFO_ENGINE_STATUS(i)	(0x002640 + ((i) * 0x08))
#define GP100_PFIFO_ENGINE_BUSY		BIT(31)
#define GP100_PFIFO_ENGINE_ACTIVE	0xe0008000U
#define GP100_PFIFO_FB_IFACE		0x0026f0
#define GP100_PFIFO_PBDMA_STATUS(i)	(0x003080 + ((i) * 0x04))
#define GP100_PFIFO_PBDMA_CHSW		BIT(15)
#define GP100_PGRAPH_BUSY		0x40060c
#define GP100_PGRAPH_STATUS		0x400700
#define GP100_FBPA_TRAIN_CMD_STOP	0x000c0000U
#define GP100_FBPA_TRAIN_CMD_TRACK	0x250c0000U

#define GP100_PDISP_CAP			0x612004
#define GP100_PDISP_SOR_ARM(i)		(0x640200 + ((i) * 0x20))
#define GP100_PDISP_SOR_ASY(i)		(0x660200 + ((i) * 0x20))
#define GP100_PDISP_HEAD_ARM_CLK(h)	(0x640450 + ((h) * 0x300))
#define GP100_PDISP_HEAD_ASY_CLK(h)	(0x660450 + ((h) * 0x300))
#define GP100_MCLK_IDLE_QUIET_MS	2500U

static unsigned long mock_jiffies = 10000;
#define jiffies mock_jiffies
#define msecs_to_jiffies(ms) ((unsigned long)(ms))
#define time_is_after_jiffies(a) ((long)(jiffies) - (long)(a) < 0)
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define smp_mb() __sync_synchronize()
#define smp_mb__before_atomic() __sync_synchronize()
#define smp_mb__after_atomic() __sync_synchronize()
#define likely(x) (x)
#define WARN_ON_ONCE(x) assert(!(x))

typedef struct { int v; } atomic_t;
static int atomic_read(const atomic_t *a) { return a->v; }
static void atomic_inc(atomic_t *a) { a->v++; }
static int atomic_dec_return(atomic_t *a) { return --a->v; }

#define GP100_MCLK_IDLE_PARK_MS		3000U
#define GP100_MCLK_IDLE_NORM_MAX	50U
#define GP100_MCLK_WAKE_NORM_MIN	100U

struct mutex { int locked; };
static void mutex_lock(struct mutex *m) { assert(!m->locked); m->locked = 1; }
static void mutex_unlock(struct mutex *m) { assert(m->locked); m->locked = 0; }

static int g_fb_pause_writers;
struct rw_semaphore { int readers, writers; };
static __attribute__((unused)) void init_rwsem(struct rw_semaphore *s) { s->readers = s->writers = 0; }
static __attribute__((unused)) void down_read(struct rw_semaphore *s) { assert(!s->writers); s->readers++; }
static __attribute__((unused)) void up_read(struct rw_semaphore *s) { assert(s->readers > 0); s->readers--; }
static __attribute__((unused)) void down_write(struct rw_semaphore *s)
{
	assert(!s->writers && !s->readers);
	s->writers = 1;
	g_fb_pause_writers++;
}
static __attribute__((unused)) void up_write(struct rw_semaphore *s)
{
	assert(s->writers == 1);
	s->writers = 0;
	g_fb_pause_writers--;
}

static void udelay(unsigned int us) { (void)us; }
static void usleep_range(unsigned int a, unsigned int b) { (void)a; (void)b; }

struct nvkm_subdev { struct nvkm_device *device; };
struct nvkm_engine { struct nvkm_subdev subdev; };
struct nvkm_fb { struct nvkm_subdev subdev; };
struct nvkm_fifo;
struct nvkm_runl;
struct nvkm_engn;
struct nvkm_runq;

struct nvkm_engn_func {
	bool (*idle)(struct nvkm_engn *engn);
};
struct nvkm_engn {
	const struct nvkm_engn_func *func;
	struct nvkm_runl *runl;
	int id;
};
struct nvkm_runl_func {
	bool (*pending)(struct nvkm_runl *);
	bool (*preempt_pending)(struct nvkm_runl *);
};
struct nvkm_runl {
	const struct nvkm_runl_func *func;
	struct nvkm_fifo *fifo;
	int id;
	struct nvkm_engn *engns_arr[8];
	int engn_nr;
};
struct nvkm_runq_func {
	bool (*idle)(struct nvkm_runq *);
	bool (*busy)(struct nvkm_runq *);
};
struct nvkm_runq {
	const struct nvkm_runq_func *func;
	struct nvkm_fifo *fifo;
	int id;
};
struct nvkm_fifo_func {
	bool (*sched_idle)(struct nvkm_fifo *fifo);
};
struct nvkm_fifo {
	const struct nvkm_fifo_func *func;
	struct nvkm_engine engine;
	struct nvkm_runl *runls_arr[8];
	int runl_nr;
	struct nvkm_runq *runqs_arr[8];
	int runq_nr;
	u32 engn_mask;
	u32 runl_mask;
	u32 runq_mask;
};

#define nvkm_runl_foreach(r, f) \
	for (int _ri = 0; _ri < (f)->runl_nr && ((r) = (f)->runls_arr[_ri]); _ri++)
#define nvkm_runl_foreach_engn(e, r) \
	for (int _ei = 0; _ei < (r)->engn_nr && ((e) = (r)->engns_arr[_ei]); _ei++)
#define nvkm_runq_foreach(q, f) \
	for (int _qi = 0; _qi < (f)->runq_nr && ((q) = (f)->runqs_arr[_qi]); _qi++)

struct nvkm_ram;
struct nvkm_ram_func {
	void (*fb_active_get)(struct nvkm_ram *);
	void (*fb_active_put)(struct nvkm_ram *);
	void (*fb_pause_lock)(struct nvkm_ram *);
	void (*fb_pause_unlock)(struct nvkm_ram *);
};
struct gp100_ram_idle;
struct nvkm_ram {
	const struct nvkm_ram_func *func;
	struct nvkm_fb *fb;
	struct gp100_ram_idle *gp100_idle;
};

static inline void nvkm_ram_fb_active_get(struct nvkm_ram *ram)
{
	if (ram && ram->func && ram->func->fb_active_get)
		ram->func->fb_active_get(ram);
}

static inline void nvkm_ram_fb_active_put(struct nvkm_ram *ram)
{
	if (ram && ram->func && ram->func->fb_active_put)
		ram->func->fb_active_put(ram);
}

struct gp100_ram_vbios_cfg { u8 bank; bool is_qdr; };
struct gp100_refmpll_plan { u8 m, n, p; };
struct gp100_drampll_plan { u8 ref_m, ref_n, ref_p, dram_n, dram_p; };
struct gp100_ram_saved {
	u32 r200, coeff, ssd0, ssd1, drampll_reg, trim_alt;
};

struct gp100_ram_idle {
	struct mutex mclk_lock;
	struct rw_semaphore pause_lock;
	struct gp100_ram_saved saved;
	struct gp100_ram_vbios_cfg boot_cfg;
	struct gp100_ram_vbios_cfg high_cfg;
	struct gp100_refmpll_plan rplan;
	struct gp100_drampll_plan dplan;
	u32 fbpa_mask;
	u32 boot_mhz;
	u32 high_mhz;
	u32 high_200;
	unsigned long last_active_jiffies;
	atomic_t fb_active_count;
	bool use_drampll;
	bool idle_park_ready;
	bool parked;
	bool transitioning;
};

struct mock_hw {
	u32 pmc_boot0;
	u32 pmc_enable;
	u32 pgraph_busy;
	u32 engine_status[8];
	u32 runlist_status[8];
	u32 pbdma_status[8];
	u32 ppbdma_status[8];
	u32 preempt_status;
	u32 sched_status;
	int unimpl_reads;
	u32 pdisp_cap;
	u32 head_arm[4];
	u32 head_asy[4];
	u32 sor_arm[8];
	u32 sor_asy[8];
	u32 fb_pause_stat;
	u32 pfifo_fb_iface;
	int pfifo_disables;
	int train_stops;
	int fb_pause_sets;
	int fb_pause_clrs;
	int refmpll_switches;
	int drampll_switches;
	bool fail_next_switch;
	u32 mclk_mhz;
	u32 counter_cfg, reset_value, raw_count;
	int counter_writes, starts;
};

struct nvkm_device {
	void *disp;
	struct nvkm_fifo *fifo;
	struct mock_hw hw;
};

#define nvkm_debug(s, fmt, ...) do { (void)(s); if (0) printf(fmt, ##__VA_ARGS__); } while (0)
#define nvkm_info(s, fmt, ...)  do { (void)(s); if (0) printf(fmt, ##__VA_ARGS__); } while (0)
#define nvkm_warn(s, fmt, ...)  do { (void)(s); if (0) printf(fmt, ##__VA_ARGS__); } while (0)
#define nvkm_error(s, fmt, ...) do { (void)(s); if (0) printf(fmt, ##__VA_ARGS__); } while (0)

static u32 nvkm_rd32(struct nvkm_device *dev, u32 addr)
{
	int i;

	if (addr == GP100_TRIM_FBPA_CNTR_CFG)
		return dev->hw.counter_cfg;
	if (addr == GP100_TRIM_FBPA_CNTR_CNT) {
		if (dev->hw.counter_cfg == BIT(24))
			return dev->hw.reset_value;
		return dev->hw.raw_count ? dev->hw.raw_count : dev->hw.mclk_mhz * 25;
	}
	if (addr == 0x000000) return dev->hw.pmc_boot0;
	if (addr == 0x000200) return dev->hw.pmc_enable;
	if (addr == GP100_PGRAPH_STATUS) return 0;
	if (addr == GP100_PGRAPH_BUSY) return dev->hw.pgraph_busy;
	if (addr == GP100_PFIFO_PREEMPT_STATUS) return dev->hw.preempt_status;
	if (addr == GP100_PFIFO_SCHED_STATUS) return dev->hw.sched_status;
	for (i = 0; i < 8; i++) {
		if (addr == GP100_PFIFO_ENGINE_STATUS(i)) {
			if (!dev->fifo || !(dev->fifo->engn_mask & BIT(i)))
				dev->hw.unimpl_reads++;
			return dev->hw.engine_status[i];
		}
		if (addr == GP100_PFIFO_RUNLIST_STATUS(i)) {
			if (!dev->fifo || !(dev->fifo->runl_mask & BIT(i)))
				dev->hw.unimpl_reads++;
			return dev->hw.runlist_status[i];
		}
		if (addr == GP100_PFIFO_PBDMA_STATUS(i)) {
			if (!dev->fifo || !(dev->fifo->runq_mask & BIT(i)))
				dev->hw.unimpl_reads++;
			return dev->hw.pbdma_status[i];
		}
		if (addr == (u32)(0x040100 + (i * 0x2000))) {
			if (!dev->fifo || !(dev->fifo->runq_mask & BIT(i)))
				dev->hw.unimpl_reads++;
			return dev->hw.ppbdma_status[i];
		}
	}
	if (addr == GP100_PFIFO_FB_IFACE) return dev->hw.pfifo_fb_iface;
	if (addr == GP100_PDISP_CAP) return dev->hw.pdisp_cap;
	if (addr == GP100_PPWR_OUTPUT_STAT) return dev->hw.fb_pause_stat;
	for (i = 0; i < 4; i++) {
		if (addr == GP100_PDISP_HEAD_ARM_CLK(i)) return dev->hw.head_arm[i];
		if (addr == GP100_PDISP_HEAD_ASY_CLK(i)) return dev->hw.head_asy[i];
	}
	for (i = 0; i < 8; i++) {
		if (addr == GP100_PDISP_SOR_ARM(i)) return dev->hw.sor_arm[i];
		if (addr == GP100_PDISP_SOR_ASY(i)) return dev->hw.sor_asy[i];
	}
	return 0;
}

static void nvkm_wr32(struct nvkm_device *dev, u32 addr, u32 val)
{
	if (addr == GP100_TRIM_FBPA_CNTR_CFG) {
		dev->hw.counter_cfg = val;
		dev->hw.counter_writes++;
		if (val & BIT(20))
			dev->hw.starts++;
	}
	if (addr == GP100_PFIFO_FB_IFACE) {
		if ((dev->hw.pfifo_fb_iface & 1U) && !(val & 1U))
			dev->hw.pfifo_disables++;
		dev->hw.pfifo_fb_iface = val;
	} else if (addr == GP100_PPWR_OUTPUT_SET && (val & GP100_PPWR_FB_PAUSE)) {
		assert(g_fb_pause_writers == 1);
		dev->hw.fb_pause_stat |= GP100_PPWR_FB_PAUSE;
		dev->hw.fb_pause_sets++;
	} else if (addr == GP100_PPWR_OUTPUT_CLR && (val & GP100_PPWR_FB_PAUSE)) {
		assert(g_fb_pause_writers == 1);
		dev->hw.fb_pause_stat &= ~GP100_PPWR_FB_PAUSE;
		dev->hw.fb_pause_clrs++;
	}
}

static bool gp100_ram_train_partitions(struct nvkm_device *dev, u32 mask, u32 cmd)
{
	(void)mask;
	if (cmd == GP100_FBPA_TRAIN_CMD_STOP)
		dev->hw.train_stops++;
	return true;
}

static void gp100_ram_fb_flush(struct nvkm_device *dev) { (void)dev; }
static void gp100_ram_enter_self_refresh(struct nvkm_device *dev, u32 v200)
{
	(void)dev;
	(void)v200;
}

""" + ram_counter + r"""

static bool gp100_ram_switch_refmpll(struct nvkm_device *dev, u32 fbpa_mask,
				     const struct gp100_ram_vbios_cfg *cfg,
				     u32 coeff, u32 ssd0, u32 ssd1,
				     const struct gp100_ram_saved *s,
				     bool from_drampll, bool from_qdr,
				     bool drampll_active,
				     bool rollback, bool *pll_ok)
{
	(void)fbpa_mask; (void)cfg; (void)coeff; (void)ssd0; (void)ssd1;
	(void)s; (void)from_drampll; (void)from_qdr;
	(void)drampll_active; (void)rollback;
	dev->hw.refmpll_switches++;
	if (dev->hw.fail_next_switch) {
		dev->hw.fail_next_switch = false;
		*pll_ok = false;
		return false;
	}
	*pll_ok = true;
	dev->hw.mclk_mhz = 403;
	return true;
}

static bool gp100_ram_switch_drampll(struct nvkm_device *dev, u32 fbpa_mask,
				     const struct gp100_ram_vbios_cfg *cfg,
				     const struct gp100_drampll_plan *plan,
				     const struct gp100_ram_saved *s,
				     bool *pll_ok)
{
	(void)fbpa_mask; (void)cfg; (void)plan; (void)s;
	dev->hw.drampll_switches++;
	if (dev->hw.fail_next_switch) {
		dev->hw.fail_next_switch = false;
		*pll_ok = false;
		return false;
	}
	*pll_ok = true;
	dev->hw.mclk_mhz = 3337;
	return true;
}

/* ==== EXACT KERNEL CODE UNDER TEST ==== */
""" + fifo_helpers + "\n" + ram_disp_and_park + "\n" + df_step + r"""
/* ==== TEST HARNESS ==== */

static void test_ram_counter(void)
{
	struct nvkm_device dev = {};
	struct mock_hw *hw = &dev.hw;

	hw->counter_cfg = 7;
	hw->mclk_mhz = 403;
	assert(gp100_ram_measure_mclk_mhz(&dev) == 403);
	assert(hw->counter_cfg == 7 && hw->counter_writes == 4 && hw->starts == 1);

	/* A stuck counter must not yield its old reading. */
	hw->reset_value = 25 * 403;
	assert(!gp100_ram_measure_mclk_mhz(&dev));
	assert(hw->counter_cfg == 7 && hw->starts == 1);
	hw->reset_value = U32_MAX;
	assert(!gp100_ram_measure_mclk_mhz(&dev));
	assert(hw->counter_cfg == 7 && hw->starts == 1);

	hw->reset_value = 0;
	hw->raw_count = U32_MAX;
	assert(!gp100_ram_measure_mclk_mhz(&dev));
	assert(hw->counter_cfg == 7);
	hw->raw_count = 0x000fffff;
	assert(gp100_ram_measure_mclk_mhz(&dev) == 41943);

	hw->counter_cfg = U32_MAX;
	hw->counter_writes = 0;
	assert(!gp100_ram_measure_mclk_mhz(&dev));
	assert(!hw->counter_writes);

	/* On loss, leave the counter alone after the failed sample. */
	hw->counter_cfg = 7;
	hw->raw_count = U32_MAX;
	hw->pmc_boot0 = U32_MAX;
	assert(!gp100_ram_measure_mclk_mhz(&dev));
	assert(hw->counter_writes == 2);

	/* A zero timeout exercises the final poll directly. */
	hw->fb_pause_stat = U32_MAX;
	assert(!gp100_ram_poll_mask(&dev, GP100_PPWR_OUTPUT_STAT, BIT(2), BIT(2), 0));
	hw->fb_pause_stat = BIT(2);
	assert(gp100_ram_poll_mask(&dev, GP100_PPWR_OUTPUT_STAT, BIT(2), BIT(2), 0));
}

static void test_display_active_guard(void)
{
	struct nvkm_device dev;
	int dummy_disp = 1;

	memset(&dev, 0, sizeof(dev));
	dev.hw.pmc_boot0 = 0x134000a1;
	dev.hw.pdisp_cap = 0x00000f0f; /* 4 heads, 4 SORs */
	dev.disp = &dummy_disp;

	/* Headless: zero head clocks, zero SOR head attachments -> false */
	assert(gp100_ram_display_active(&dev) == false);

	/* Active armed head clock -> true */
	dev.hw.head_arm[1] = 148500000;
	assert(gp100_ram_display_active(&dev) == true);
	dev.hw.head_arm[1] = 0;

	/* Active assembly SOR head attachment -> true */
	dev.hw.sor_asy[2] = 0x00000102;
	assert(gp100_ram_display_active(&dev) == true);
	dev.hw.sor_asy[2] = 0;

	/* Lost GPU -> fail-safe true */
	dev.hw.pmc_boot0 = 0xffffffff;
	assert(gp100_ram_display_active(&dev) == true);
	dev.hw.pmc_boot0 = 0x134000a1;

	/* Headless compute GPU with no disp engine -> false */
	dev.disp = NULL;
	assert(gp100_ram_display_active(&dev) == false);
}

static void test_idle_mclk_state_machine(void)
{
	u32 idle_ms = 0, sample_ms;
	int i;

	/* Must accumulate full 3000 ms of <=5% idle before parking (dt capped at 500ms) */
	sample_ms = 5000;
	assert(gp100_devfreq_idle_mclk_step(&idle_ms, false, false, false, true, 0, &sample_ms)
	       == GP100_MCLK_IDLE_NONE);
	assert(idle_ms == 500);

	/* Repeated target requests cannot reuse a single idle sample. */
	for (i = 0; i < 30; i++)
		assert(gp100_devfreq_idle_mclk_step(&idle_ms, false, false, false, true, 0, &sample_ms)
		       == GP100_MCLK_IDLE_NONE);
	assert(idle_ms == 500);
	for (i = 0; i < 4; i++) {
		sample_ms = 500;
		assert(gp100_devfreq_idle_mclk_step(&idle_ms, false, false, false, true, 20, &sample_ms)
		       == GP100_MCLK_IDLE_NONE);
	}
	assert(idle_ms == 2500);
	/* 6th step hits 3000 ms -> PARK */
	sample_ms = 500;
	assert(gp100_devfreq_idle_mclk_step(&idle_ms, false, false, false, true, 50, &sample_ms)
	       == GP100_MCLK_IDLE_PARK);

	/* A deferred park still needs a fresh sample before retrying. */
	assert(gp100_devfreq_idle_mclk_step(&idle_ms, false, false, false, true, 50, &sample_ms)
	       == GP100_MCLK_IDLE_NONE);
	sample_ms = 100;
	assert(gp100_devfreq_idle_mclk_step(&idle_ms, false, false, false, true, 50, &sample_ms)
	       == GP100_MCLK_IDLE_PARK);

	/* Once parked, staying idle emits NONE */
	sample_ms = 100;
	assert(gp100_devfreq_idle_mclk_step(&idle_ms, true, false, false, true, 0, &sample_ms)
	       == GP100_MCLK_IDLE_NONE);

	/* Load spike (>=10% busy) unparks immediately and clears idle_ms */
	sample_ms = 100;
	assert(gp100_devfreq_idle_mclk_step(&idle_ms, true, false, false, true, 100, &sample_ms)
	       == GP100_MCLK_IDLE_UNPARK);
	assert(idle_ms == 0 && sample_ms == 0);

	/* A pin must still wake memory without a new sample. */
	idle_ms = 3000;
	assert(gp100_devfreq_idle_mclk_step(&idle_ms, true, true, false, true, 0, &sample_ms)
	       == GP100_MCLK_IDLE_UNPARK);
	assert(idle_ms == 0);

	/* Active display hotplug unparks immediately */
	idle_ms = 3000;
	sample_ms = 100;
	assert(gp100_devfreq_idle_mclk_step(&idle_ms, true, false, true, true, 0, &sample_ms)
	       == GP100_MCLK_IDLE_UNPARK);
	assert(idle_ms == 0);

	/* Non-min core frequency request unparks immediately */
	idle_ms = 3000;
	sample_ms = 100;
	assert(gp100_devfreq_idle_mclk_step(&idle_ms, true, false, false, false, 0, &sample_ms)
	       == GP100_MCLK_IDLE_UNPARK);
	assert(idle_ms == 0);
}

static void test_park_unpark_transitions(void)
{
	struct nvkm_device dev;
	struct nvkm_fifo fifo;
	struct nvkm_fifo_func fifo_func = { .sched_idle = gk104_fifo_sched_idle };
	struct nvkm_runl_func runl_func = {
		.pending = gk104_runl_pending,
		.preempt_pending = gf100_runl_preempt_pending,
	};
	struct nvkm_engn_func engn_func = { .idle = gk104_engn_idle };
	struct nvkm_engn_func sw_engn_func = { .idle = NULL };
	struct nvkm_runq_func runq_func = {
		.idle = gk104_runq_idle,
		.busy = gk104_runq_busy,
	};
	struct nvkm_runl runls[7];
	struct nvkm_engn engns[7];
	struct nvkm_runq runqs[4];
	struct nvkm_fb fb;
	struct nvkm_ram ram;
	struct nvkm_ram_func ram_func;
	struct gp100_ram_idle gr;
	int dummy_disp = 1;
	int i;

	memset(&dev, 0, sizeof(dev));
	memset(&fifo, 0, sizeof(fifo));
	memset(runls, 0, sizeof(runls));
	memset(engns, 0, sizeof(engns));
	memset(runqs, 0, sizeof(runqs));
	memset(&fb, 0, sizeof(fb));
	memset(&ram, 0, sizeof(ram));
	memset(&ram_func, 0, sizeof(ram_func));
	memset(&gr, 0, sizeof(gr));

	/* GP104 hardware topology: engines 0..5 (+ SW id 15), runlists 0..6, PBDMAs 0..3 */
	fifo.func = &fifo_func;
	fifo.engine.subdev.device = &dev;
	fifo.engn_mask = 0x3f;
	fifo.runl_mask = 0x7f;
	fifo.runq_mask = 0x0f;
	for (i = 0; i < 7; i++) {
		runls[i].func = &runl_func;
		runls[i].fifo = &fifo;
		runls[i].id = i;
		fifo.runls_arr[fifo.runl_nr++] = &runls[i];
	}
	for (i = 0; i < 6; i++) {
		engns[i].func = &engn_func;
		engns[i].runl = &runls[i];
		engns[i].id = i;
		runls[i].engns_arr[runls[i].engn_nr++] = &engns[i];
	}
	/* Synthetic SW engine (id=15, .idle=NULL) must be skipped */
	engns[6].func = &sw_engn_func;
	engns[6].runl = &runls[0];
	engns[6].id = 15;
	runls[0].engns_arr[runls[0].engn_nr++] = &engns[6];
	for (i = 0; i < 4; i++) {
		runqs[i].func = &runq_func;
		runqs[i].fifo = &fifo;
		runqs[i].id = i;
		fifo.runqs_arr[fifo.runq_nr++] = &runqs[i];
	}
	ram_func.fb_active_get = gp100_ram_fb_active_get;
	ram_func.fb_active_put = gp100_ram_fb_active_put;

	dev.disp = &dummy_disp;
	dev.fifo = &fifo;
	dev.hw.pmc_boot0 = 0x134000a1;
	dev.hw.pmc_enable = 0x00001000;
	dev.hw.pfifo_fb_iface = 0x00000001;
	dev.hw.pdisp_cap = 0x00000f0f;
	dev.hw.mclk_mhz = 3337;
	/* Unenumerated GP104 slots read 0xbad00200 on real hardware */
	dev.hw.runlist_status[7] = 0xbad00200U;
	dev.hw.pbdma_status[4] = 0xbad00200U;
	dev.hw.pbdma_status[5] = 0xbad00200U;
	dev.hw.pbdma_status[6] = 0xbad00200U;
	dev.hw.pbdma_status[7] = 0xbad00200U;
	fb.subdev.device = &dev;

	ram.func = &ram_func;
	ram.fb = &fb;
	ram.gp100_idle = &gr;
	gr.fbpa_mask = 0xff;
	gr.boot_mhz = 403;
	gr.high_mhz = 3337;
	gr.use_drampll = true;
	gr.idle_park_ready = true;
	gr.parked = false;
	gr.last_active_jiffies = mock_jiffies - 5000;

	assert(gp100_ram_idle_park_supported(&ram) == true);
	assert(gp100_ram_is_idle_parked(&ram) == false);

	/* Active display MUST refuse idle park with -EBUSY and zero FB_PAUSE writes */
	dev.hw.sor_arm[0] = 0x00000101;
	assert(gp100_ram_set_idle_park(&ram, true) == -EBUSY);
	assert(gr.parked == false);
	assert(dev.hw.fb_pause_sets == 0);
	dev.hw.sor_arm[0] = 0;

	/* Busy GR or PFIFO engine MUST refuse idle park with -EBUSY */
	dev.hw.pgraph_busy = 1;
	assert(gp100_ram_set_idle_park(&ram, true) == -EBUSY);
	assert(dev.hw.fb_pause_sets == 0);
	dev.hw.pgraph_busy = 0;

	dev.hw.engine_status[2] = GP100_PFIFO_ENGINE_BUSY;
	assert(gp100_ram_set_idle_park(&ram, true) == -EBUSY);
	assert(dev.hw.fb_pause_sets == 0);
	dev.hw.engine_status[2] = 0;

	/*
	 * PFIFO context-switch (CTXSW_IN_PROGRESS bit 15 / ENG_RELOAD bit 29),
	 * runlist pending, preempt pending, sched CHSW, or PBDMA CHSW MUST
	 * refuse park.
	 */
	dev.hw.engine_status[1] = 0x00008000U;
	assert(gp100_ram_set_idle_park(&ram, true) == -EBUSY);
	assert(dev.hw.fb_pause_sets == 0);
	dev.hw.engine_status[1] = 0x20000000U;
	assert(gp100_ram_set_idle_park(&ram, true) == -EBUSY);
	assert(dev.hw.fb_pause_sets == 0);
	/*
	 * A real active ENGINE_STATUS with ENGINE_BUSY | ENG_RELOAD |
	 * NEXT_ID_TYPE=TSG | NEXT_ID=0xad0 reads 0xbad0xxxx and MUST still
	 * block idle park (no 0xbad0xxxx heuristic skip).
	 */
	dev.hw.engine_status[1] = 0xbad08000U;
	assert(gp100_ram_set_idle_park(&ram, true) == -EBUSY);
	assert(dev.hw.fb_pause_sets == 0);
	dev.hw.engine_status[1] = 0;

	dev.hw.runlist_status[0] = GP100_PFIFO_RUNLIST_PENDING;
	assert(gp100_ram_set_idle_park(&ram, true) == -EBUSY);
	assert(dev.hw.fb_pause_sets == 0);
	dev.hw.runlist_status[0] = 0;

	dev.hw.preempt_status = GP100_PFIFO_PREEMPT_PENDING;
	assert(gp100_ram_set_idle_park(&ram, true) == -EBUSY);
	assert(dev.hw.fb_pause_sets == 0);
	dev.hw.preempt_status = 0;

	dev.hw.sched_status = GP100_PFIFO_SCHED_CHSW;
	assert(gp100_ram_set_idle_park(&ram, true) == -EBUSY);
	assert(dev.hw.fb_pause_sets == 0);
	dev.hw.sched_status = BIT(2); /* NV_PFIFO_SCHED_STATUS_RUNLIST_FETCH */
	assert(gp100_ram_set_idle_park(&ram, true) == -EBUSY);
	assert(dev.hw.fb_pause_sets == 0);
	dev.hw.sched_status = 0;

	/*
	 * PBDMA CHSW (bit 15), unknown CHAN_STATUS (bit 14), or a resident
	 * VALID channel (bit 13 = 0x2000) with any BLOCKED (2) / BUSY (8)
	 * NV_PPBDMA_STATUS stage MUST refuse park; a resident VALID channel
	 * whose NV_PPBDMA_STATUS is EMPTY (0) or SUSPENDED (0x10011111 on
	 * live idle GP104) MUST allow park.
	 */
	dev.hw.pbdma_status[0] = 0x00008000U;
	assert(gp100_ram_set_idle_park(&ram, true) == -EBUSY);
	assert(dev.hw.fb_pause_sets == 0);
	dev.hw.pbdma_status[0] = 0x00004000U;
	assert(gp100_ram_set_idle_park(&ram, true) == -EBUSY);
	assert(dev.hw.fb_pause_sets == 0);
	dev.hw.pbdma_status[0] = 0x10003000U; /* live GP104 resident VALID channel */
	dev.hw.ppbdma_status[0] = 0x10011112U; /* GPF_BLOCKED */
	assert(gp100_ram_set_idle_park(&ram, true) == -EBUSY);
	assert(dev.hw.fb_pause_sets == 0);
	dev.hw.ppbdma_status[0] = 0x10011118U; /* GPF_BUSY */
	assert(gp100_ram_set_idle_park(&ram, true) == -EBUSY);
	assert(dev.hw.fb_pause_sets == 0);
	dev.hw.ppbdma_status[0] = 0x10021111U; /* SEM_BLOCKED (nibble 4) */
	assert(gp100_ram_set_idle_park(&ram, true) == -EBUSY);
	assert(dev.hw.fb_pause_sets == 0);
	dev.hw.ppbdma_status[0] = 0x10081111U; /* SEM_BUSY (nibble 4) */
	assert(gp100_ram_set_idle_park(&ram, true) == -EBUSY);
	assert(dev.hw.fb_pause_sets == 0);
	dev.hw.ppbdma_status[0] = 0x80011111U; /* PBDMA_BUSY */
	assert(gp100_ram_set_idle_park(&ram, true) == -EBUSY);
	assert(dev.hw.fb_pause_sets == 0);
	dev.hw.ppbdma_status[0] = 0xffffffffU; /* lost GPU */
	assert(gp100_ram_set_idle_park(&ram, true) == -EBUSY);
	assert(dev.hw.fb_pause_sets == 0);
	dev.hw.ppbdma_status[0] = 0x10011111U; /* live idle GP104 SUSPENDED */
	dev.hw.pbdma_status[1] = 0x10021002U; /* idle GP104 PBDMA (CHAN_STATUS=INVALID) */

	/* Missing FIFO topology must conservatively block idle park */
	dev.fifo = NULL;
	assert(gp100_ram_set_idle_park(&ram, true) == -EBUSY);
	assert(dev.hw.fb_pause_sets == 0);
	dev.fifo = &fifo;

	/*
	 * Resident idle engine context (CTX_STATUS_VALID = 0x2000, bit 13)
	 * with ENGINE_IDLE and CTXSW=0 MUST still allow headless idle park,
	 * and unenumerated slots (runlist 7, PBDMAs 4..7) MUST never be read.
	 */
	dev.hw.engine_status[0] = 0x00002000U;

	/* Recent submission touch MUST refuse idle park until quiet window passes */
	gp100_ram_idle_touch(&ram);
	assert(gp100_ram_set_idle_park(&ram, true) == -EBUSY);
	assert(dev.hw.fb_pause_sets == 0);
	mock_jiffies += 3000;

	/* Headless park succeeds (3337 -> 403 MHz) */
	assert(gp100_ram_set_idle_park(&ram, true) == 0);
	assert(gp100_ram_is_idle_parked(&ram) == true);
	assert(dev.hw.mclk_mhz == 403);
	assert(dev.hw.fb_pause_sets == 1 && dev.hw.fb_pause_clrs == 1);
	assert(dev.hw.pfifo_disables == 1 && dev.hw.pfifo_fb_iface == 1);
	assert(dev.hw.train_stops == 1);
	assert(dev.hw.refmpll_switches == 1);

	/* Submission touch synchronously unparks (403 -> 3337 MHz) and resets quiet timer */
	gp100_ram_idle_touch(&ram);
	assert(gp100_ram_is_idle_parked(&ram) == false);
	assert(dev.hw.mclk_mhz == 3337);
	assert(dev.hw.drampll_switches == 1);
	assert(gp100_ram_set_idle_park(&ram, true) == -EBUSY);
	mock_jiffies += 3000;

	/* Explicit park + busy-engine refusal on unpark (must NOT touch FB/PLL) */
	assert(gp100_ram_set_idle_park(&ram, true) == 0);
	assert(gp100_ram_is_idle_parked(&ram) == true);
	dev.hw.engine_status[2] = GP100_PFIFO_ENGINE_BUSY;
	assert(gp100_ram_set_idle_park(&ram, false) == -EBUSY);
	assert(gp100_ram_is_idle_parked(&ram) == true);
	assert(dev.hw.mclk_mhz == 403);
	assert(dev.hw.fb_pause_sets == 3 && dev.hw.drampll_switches == 1);
	dev.hw.engine_status[2] = 0;

	/* Retry unpark once engines go idle -> succeeds */
	assert(gp100_ram_set_idle_park(&ram, false) == 0);
	assert(gr.parked == false);
	assert(dev.hw.mclk_mhz == 3337);
	assert(dev.hw.fb_pause_sets == 4 && dev.hw.fb_pause_clrs == 4);
	assert(dev.hw.drampll_switches == 2);

	/* Lockless mark_busy (kernel fence emit) extends quiet window */
	gp100_ram_idle_mark_busy(&ram);
	assert(gp100_ram_set_idle_park(&ram, true) == -EBUSY);
	mock_jiffies += 3000;

	/*
	 * Active fb_active pin (BAR1 VRAM mmap, FIFO runlist/preempt, VM_BIND,
	 * EXEC, BO move) MUST synchronously unpark and block idle park past
	 * the quiet window; releasing it re-arms the quiet window.
	 */
	assert(gp100_ram_set_idle_park(&ram, true) == 0);
	assert(gp100_ram_is_idle_parked(&ram) == true);
	nvkm_ram_fb_active_get(&ram);
	assert(gp100_ram_is_idle_parked(&ram) == false);
	assert(dev.hw.mclk_mhz == 3337);
	mock_jiffies += 10000;
	{
		int pauses_before = dev.hw.fb_pause_sets;

		assert(gp100_ram_set_idle_park(&ram, true) == -EBUSY);
		assert(dev.hw.fb_pause_sets == pauses_before);
		assert(gp100_ram_is_idle_parked(&ram) == false);
	}
	nvkm_ram_fb_active_put(&ram);
	assert(gp100_ram_set_idle_park(&ram, true) == -EBUSY);
	mock_jiffies += 3000;

	/* Verify unenumerated PRI slots were never probed */
	assert(dev.hw.unimpl_reads == 0);

	/* Unpark failure rolls back cleanly and disables future idle park */
	assert(gp100_ram_set_idle_park(&ram, true) == 0);
	dev.hw.fail_next_switch = true;
	assert(gp100_ram_set_idle_park(&ram, false) == -EIO);
	assert(gp100_ram_idle_park_supported(&ram) == false);
	assert(dev.hw.fb_pause_sets == dev.hw.fb_pause_clrs);

	/* Lost GPU returns -ENODEV */
	gr.idle_park_ready = true;
	dev.hw.pmc_boot0 = 0xffffffff;
	assert(gp100_ram_set_idle_park(&ram, false) == -ENODEV);
	assert(gp100_ram_idle_park_supported(&ram) == false);

	/*
	 * Thermal-safety force boot MCLK: if engines are busy (-EBUSY), keep
	 * idle_park_ready armed so the guard worker retries; once parked,
	 * permanently disable subsequent unparks.
	 */
	dev.hw.pmc_boot0 = 0x134000a1;
	dev.hw.mclk_mhz = 5001;
	gr.high_mhz = 5001;
	gr.high_cfg.is_qdr = true;
	gr.idle_park_ready = true;
	gr.parked = false;
	gr.last_active_jiffies = mock_jiffies;
	dev.hw.pgraph_busy = 1;
	assert(gp100_ram_force_boot_mclk(&ram) == -EBUSY);
	assert(gr.parked == false);
	assert(gp100_ram_idle_park_supported(&ram) == true);
	dev.hw.pgraph_busy = 0;
	assert(gp100_ram_force_boot_mclk(&ram) == 0);
	assert(gr.parked == true);
	assert(dev.hw.mclk_mhz == 403);
	assert(gp100_ram_idle_park_supported(&ram) == false);
	gp100_ram_idle_touch(&ram);
	assert(gr.parked == true);
	assert(dev.hw.mclk_mhz == 403);
}

int main(void)
{
	test_ram_counter();
	test_display_active_guard();
	test_idle_mclk_state_machine();
	test_park_unpark_transitions();
	printf("nouveau-gp10x-idle-mclk-tests: ALL PASSED\n");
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
    tmpdir = pathlib.Path(args.out) if args.out else pathlib.Path(tempfile.mkdtemp(prefix="gp10x-idle-"))
    tmpdir.mkdir(parents=True, exist_ok=True)
    c_path = tmpdir / "test_gp10x_idle_mclk.c"
    c_path.write_text(src)

    compilers = [c for c in ("clang", "gcc") if shutil.which(c)]
    if not compilers:
        print("no C compiler found", file=sys.stderr)
        return 2

    for cc in compilers:
        bin_path = tmpdir / f"test_gp10x_idle_{cc}"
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
