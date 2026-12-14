/*
 * Copyright 2016 Red Hat Inc.
 *
 * Permission is hereby granted, free of charge, to any person obtaining a
 * copy of this software and associated documentation files (the "Software"),
 * to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sublicense,
 * and/or sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.  IN NO EVENT SHALL
 * THE COPYRIGHT HOLDER(S) OR AUTHOR(S) BE LIABLE FOR ANY CLAIM, DAMAGES OR
 * OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE,
 * ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR
 * OTHER DEALINGS IN THE SOFTWARE.
 *
 * Authors: Ben Skeggs
 */
#include "priv.h"

#include <core/memory.h>
#include <core/option.h>
#include <subdev/fb.h>
#include <subdev/pmu.h>

#define GP100_LTC_CBC_BASE			0x17e278
#define GP100_LTC_CBC_BASE_ADDR_MASK		0x03ffffffU
#define GP100_LTC_CBC_BASE_ALIGN_SHIFT		11
#define GP100_LTC_CBC_PARAM			0x17e280
#define GP100_LTC_CBC_PARAM2			0x17e3f4
#define GP100_LTC_CBC_MAX_LINES			0x0003ffffU

void
gp100_ltc_intr(struct nvkm_ltc *ltc)
{
	struct nvkm_device *device = ltc->subdev.device;
	u32 mask;

	mask = nvkm_rd32(device, 0x0001c0);
	while (mask) {
		u32 s, c = __ffs(mask);
		for (s = 0; s < ltc->lts_nr; s++)
			gm107_ltc_intr_lts(ltc, c, s);
		mask &= ~(1 << c);
	}
}

static int
gp100_ltc_oneinit_tag_ram(struct nvkm_ltc *ltc)
{
	struct nvkm_subdev *subdev = &ltc->subdev;
	struct nvkm_device *device = subdev->device;
	struct nvkm_fb *fb = device->fb;
	struct nvkm_ram *ram = fb ? fb->ram : NULL;
	u32 cbc_param, cbc_param2, cacheline_size, gobs_per_line;
	u32 max_lines, tag_align;
	u64 per_slice, backing_size, alloc_size, tag_base;
	int ret;

	if (!ram || !ltc->ltc_nr || !ltc->lts_nr)
		return 0;

	if (!nvkm_pmu_has_ls_fw(device->pmu) ||
	    !nvkm_boolopt(device->cfgopt, "NvLtcCbc", true))
		return 0;

	cbc_param = nvkm_rd32(device, GP100_LTC_CBC_PARAM);
	cbc_param2 = nvkm_rd32(device, GP100_LTC_CBC_PARAM2);
	if (cbc_param == 0xffffffffU || cbc_param2 == 0xffffffffU)
		return 0;

	cacheline_size = 512U << ((cbc_param >> 24) & 0xfU);
	gobs_per_line = cbc_param2 & 0xffffU;
	if (!cacheline_size || !gobs_per_line)
		return 0;

	/* 1:1 VRAM-to-comptagline mapping (1 comptagline per 64 KiB, 1-based). */
	max_lines = min_t(u64, 1ULL + (ram->size >> 16), GP100_LTC_CBC_MAX_LINES);
	if (max_lines <= 1)
		return 0;

	per_slice = roundup((u64)max_lines * gobs_per_line, cacheline_size);
	backing_size = roundup(per_slice * ltc->lts_nr * ltc->ltc_nr, 65536ULL);
	tag_align = ltc->ltc_nr << GP100_LTC_CBC_BASE_ALIGN_SHIFT;
	alloc_size = roundup(backing_size + tag_align, 65536ULL);

	ret = nvkm_ram_get(device, NVKM_RAM_MM_NORMAL, 0x01, 16, alloc_size,
			   true, true, &ltc->tag_ram);
	if (ret) {
		nvkm_warn(subdev, "CBC tagram alloc (%llu KiB) failed (%d)\n",
			  alloc_size >> 10, ret);
		return 0;
	}

	tag_base = DIV_ROUND_UP_ULL(nvkm_memory_addr(ltc->tag_ram), tag_align);
	if (tag_base == 0 || tag_base > GP100_LTC_CBC_BASE_ADDR_MASK) {
		nvkm_warn(subdev, "CBC tag_base 0x%llx out of range\n", tag_base);
		nvkm_memory_unref(&ltc->tag_ram);
		return 0;
	}

	ltc->tag_base = (u32)tag_base;
	ltc->num_tags = max_lines;
	nvkm_debug(subdev,
		   "CBC tagram: %u tags, gobs=%u cl=%u, base=0x%06x (%llu KiB)\n",
		   ltc->num_tags, gobs_per_line, cacheline_size,
		   ltc->tag_base, alloc_size >> 10);
	return 0;
}

int
gp100_ltc_init_cbc(struct nvkm_ltc *ltc)
{
	struct nvkm_subdev *subdev = &ltc->subdev;
	struct nvkm_device *device = subdev->device;
	u32 rb;
	int ret;

	ltc->cbc_ready = false;

	if (!ltc->num_tags || !ltc->tag_ram || !ltc->tag_base)
		return 0;

	if (!nvkm_pmu_ls_ready(device->pmu))
		return -ENODEV;

	ret = nvkm_pmu_write_cbc_base(device->pmu, ltc->tag_base);
	if (ret)
		return ret;

	rb = nvkm_rd32(device, GP100_LTC_CBC_BASE) & GP100_LTC_CBC_BASE_ADDR_MASK;
	if (rb != ltc->tag_base) {
		nvkm_warn(subdev,
			  "CBC_BASE readback mismatch: got 0x%06x, want 0x%06x\n",
			  rb, ltc->tag_base);
		return -EIO;
	}

	nvkm_ltc_tags_clear(device, 0, ltc->num_tags);
	ltc->cbc_ready = true;
	nvkm_info(subdev, "CBC enabled: %u comptags, base=0x%06x (%llu MiB)\n",
		  ltc->num_tags, ltc->tag_base,
		  nvkm_memory_size(ltc->tag_ram) >> 20);
	return 0;
}

int
gp100_ltc_oneinit(struct nvkm_ltc *ltc)
{
	struct nvkm_device *device = ltc->subdev.device;

	ltc->ltc_nr = nvkm_rd32(device, 0x12006c);
	ltc->lts_nr = nvkm_rd32(device, GP100_LTC_CBC_PARAM) >> 28;
	return gp100_ltc_oneinit_tag_ram(ltc);
}

void
gp100_ltc_init(struct nvkm_ltc *ltc)
{
	/*
	 * CBC_BASE (0x17e278) requires PMU LS privilege; gp102_pmu_init()
	 * invokes gp100_ltc_init_cbc() once the PMU RTOS is ready.
	 */
	ltc->cbc_ready = false;
}

static const struct nvkm_ltc_func
gp100_ltc = {
	.oneinit = gp100_ltc_oneinit,
	.init = gp100_ltc_init,
	.intr = gp100_ltc_intr,
	.cbc_clear = gm107_ltc_cbc_clear,
	.cbc_wait = gm107_ltc_cbc_wait,
	.zbc_color = 16,
	.zbc_depth = 16,
	.zbc_clear_color = gm107_ltc_zbc_clear_color,
	.zbc_clear_depth = gm107_ltc_zbc_clear_depth,
	.invalidate = gf100_ltc_invalidate,
	.flush = gf100_ltc_flush,
};

int
gp100_ltc_new(struct nvkm_device *device, enum nvkm_subdev_type type, int inst,
	      struct nvkm_ltc **pltc)
{
	return nvkm_ltc_new_(&gp100_ltc, device, type, inst, pltc);
}
