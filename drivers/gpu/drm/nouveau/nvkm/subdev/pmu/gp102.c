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
 * Authors: Ben Skeggs <bskeggs@redhat.com>
 */
#include "priv.h"

#include <linux/math64.h>

#include <core/firmware.h>
#include <core/memory.h>
#include <core/option.h>
#include <subdev/acr.h>
#include <subdev/bar.h>
#include <subdev/bios/extdev.h>
#include <subdev/devinit.h>
#include <subdev/gsp.h>
#include <subdev/iccsense.h>
#include <subdev/ltc.h>
#include <subdev/mmu.h>
#include <subdev/timer.h>

#include <nvfw/flcn.h>
#include <nvfw/ls.h>
#include <nvfw/pmu.h>

#define GP102_PMU_VMM_BASE		0x04000000ULL
#define GP102_PMU_VMM_SIZE		0x04000000ULL
#define GP102_PMU_SS_SIZE		0x00280000U
#define GP102_PMU_DEFAULT_FREQ_HZ	540000000U

struct gp102_pmu {
	struct nvkm_pmu base;
	struct nvkm_memory *inst;
	struct nvkm_vmm *vmm;
	struct nvkm_memory *ss_mem;
	struct nvkm_vma *ss_vma;
	struct mutex rpc_mutex; /* serialises synchronous FBQ RPCs */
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

static_assert(sizeof(struct nv_pmu_args_gp102) == 48);
static_assert(sizeof(struct nv_pmu_rpc_hdr) == 16);

static void
gp102_pmu_acr_bld_patch(struct nvkm_acr *acr, u32 bld, s64 adjust)
{
	struct flcn_bl_dmem_desc_v2 hdr;

	nvkm_robj(acr->wpr, bld, &hdr, sizeof(hdr));
	hdr.code_dma_base += adjust;
	hdr.data_dma_base += adjust;
	nvkm_wobj(acr->wpr, bld, &hdr, sizeof(hdr));
	flcn_bl_dmem_desc_v2_dump(&acr->subdev, &hdr);
}

static void
gp102_pmu_acr_bld_write(struct nvkm_acr *acr, u32 bld,
			struct nvkm_acr_lsfw *lsfw)
{
	const struct flcn_bl_dmem_desc_v2 hdr = {
		.ctx_dma = NV_PMU_DMAIDX_UCODE,
		.code_dma_base = lsfw->offset.img + lsfw->app_start_offset,
		.non_sec_code_off = lsfw->app_resident_code_offset,
		.non_sec_code_size = lsfw->app_resident_code_size,
		.code_entry_point = lsfw->app_imem_entry,
		.data_dma_base = lsfw->offset.img + lsfw->app_start_offset +
				 lsfw->app_resident_data_offset,
		.data_size = lsfw->app_resident_data_size,
		.argc = 1,
		.argv = lsfw->falcon->data.limit - sizeof(struct nv_pmu_args_gp102),
	};

	nvkm_wobj(acr->wpr, bld, &hdr, sizeof(hdr));
}

static int gp102_pmu_rpc_q(struct nvkm_pmu *pmu, u8 q_idx, u8 unit_id, void *rpc, u16 rpc_size);
static int gp102_pmu_rpc(struct nvkm_pmu *pmu, u8 unit_id, void *rpc, u16 rpc_size);

static int
gp102_pmu_acr_init_wpr(struct nvkm_pmu *pmu)
{
	struct nv_pmu_rpc_acr_init_wpr_region rpc = {
		.hdr.unit_id = NV_PMU_UNIT_ACR,
		.hdr.function = NV_PMU_RPC_ID_ACR_INIT_WPR_REGION,
		.wpr_region_id = 1,
		.wpr_offset = 0,
	};
	int ret;

	ret = gp102_pmu_rpc(pmu, NV_PMU_UNIT_ACR, &rpc,
			    offsetof(struct nv_pmu_rpc_acr_init_wpr_region,
				     scratch));
	if (ret)
		return ret;

	if (rpc.hdr.flcn_status) {
		nvkm_error(&pmu->subdev,
			   "PMU ACR INIT_WPR_REGION failed: flcn_status=0x%02x\n",
			   rpc.hdr.flcn_status);
		return -EIO;
	}

	complete_all(&pmu->wpr_ready);
	return 0;
}

static int
gp102_pmu_acr_bootstrap_falcon(struct nvkm_falcon *falcon,
			       enum nvkm_acr_lsf_id id)
{
	struct nvkm_pmu *pmu = container_of(falcon, typeof(*pmu), falcon);
	struct nv_pmu_rpc_acr_bootstrap_falcon rpc = {
		.hdr.unit_id = NV_PMU_UNIT_ACR,
		.hdr.function = NV_PMU_RPC_ID_ACR_BOOTSTRAP_FALCON,
		.falcon_id = id,
		.flags = NV_PMU_ACR_BOOTSTRAP_FALCON_FLAGS_RESET_YES,
	};
	int ret;

	ret = gp102_pmu_rpc(pmu, NV_PMU_UNIT_ACR, &rpc,
			    offsetof(struct nv_pmu_rpc_acr_bootstrap_falcon,
				     scratch));
	if (ret)
		return ret;

	if (rpc.hdr.flcn_status) {
		nvkm_error(&pmu->subdev,
			   "PMU ACR BOOTSTRAP_FALCON(%s) failed: flcn_status=0x%02x\n",
			   nvkm_acr_lsf_id(id), rpc.hdr.flcn_status);
		return -EIO;
	}

	return 0;
}

static int
gp102_pmu_acr_bootstrap_multiple_falcons(struct nvkm_falcon *falcon, u32 mask)
{
	struct nvkm_pmu *pmu = container_of(falcon, typeof(*pmu), falcon);
	const u32 gr_mask = BIT(NVKM_ACR_LSF_FECS) | BIT(NVKM_ACR_LSF_GPCCS);
	unsigned long bits = mask;
	unsigned long id;
	int ret;

	if (mask && (mask & ~gr_mask) == 0) {
		struct nv_pmu_rpc_acr_bootstrap_gr_falcons rpc = {
			.hdr.unit_id = NV_PMU_UNIT_ACR,
			.hdr.function = NV_PMU_RPC_ID_ACR_BOOTSTRAP_GR_FALCONS,
			.falcon_id_mask = mask,
			.flags = NV_PMU_ACR_BOOTSTRAP_MULTIPLE_FALCONS_FLAGS_RESET_YES,
		};

		ret = gp102_pmu_rpc(pmu, NV_PMU_UNIT_ACR, &rpc,
				    offsetof(struct nv_pmu_rpc_acr_bootstrap_gr_falcons,
					     scratch));
		if (!ret && !rpc.hdr.flcn_status)
			return 0;

		nvkm_debug(&pmu->subdev,
			   "BOOTSTRAP_GR_FALCONS(0x%x) ret=%d st=0x%02x; falling back per-falcon\n",
			   mask, ret, rpc.hdr.flcn_status);
	}

	for_each_set_bit(id, &bits, NVKM_ACR_LSF_NUM) {
		ret = gp102_pmu_acr_bootstrap_falcon(falcon, id);
		if (ret)
			return ret;
	}

	return 0;
}

static const struct nvkm_acr_lsf_func
gp102_pmu_acr = {
	.flags = NVKM_ACR_LSF_DMACTL_REQ_CTX,
	.bld_size = sizeof(struct flcn_bl_dmem_desc_v2),
	.bld_write = gp102_pmu_acr_bld_write,
	.bld_patch = gp102_pmu_acr_bld_patch,
	.bootstrap_falcons = BIT_ULL(NVKM_ACR_LSF_PMU) |
			     BIT_ULL(NVKM_ACR_LSF_FECS) |
			     BIT_ULL(NVKM_ACR_LSF_GPCCS) |
			     BIT_ULL(NVKM_ACR_LSF_NVDEC) |
			     BIT_ULL(NVKM_ACR_LSF_SEC2),
	.bootstrap_falcon = gp102_pmu_acr_bootstrap_falcon,
	.bootstrap_multiple_falcons = gp102_pmu_acr_bootstrap_multiple_falcons,
};

static int
gp102_pmu_bind_inst(struct gp102_pmu *gp102)
{
	struct nvkm_subdev *subdev = &gp102->base.subdev;
	struct nvkm_device *device = subdev->device;
	struct nvkm_falcon *falcon = &gp102->base.falcon;
	u32 instblk, ctx_mid = 0, ctx_after = 0;
	int target;

	switch (nvkm_memory_target(gp102->inst)) {
	case NVKM_MEM_TARGET_VRAM:
		target = 0;
		break;
	case NVKM_MEM_TARGET_HOST:
		target = 2;
		break;
	case NVKM_MEM_TARGET_NCOH:
		target = 3;
		break;
	default:
		WARN_ON(1);
		return -EINVAL;
	}

	instblk = (1U << 30) | ((u32)target << 28) |
		  (u32)(nvkm_memory_addr(gp102->inst) >> 12);

	nvkm_debug(subdev,
		   "PMU pre-bind: itfen=0x%08x cur=0x%08x nxt=0x%08x dbg1=0x%08x ctx=0x%08x cpuctl=0x%08x bootvec=0x%08x dmactl=0x%08x sctl=0x%08x irqstat=0x%08x\n",
		   nvkm_falcon_rd32(falcon, 0x048),
		   nvkm_falcon_rd32(falcon, 0x050),
		   nvkm_falcon_rd32(falcon, 0x054),
		   nvkm_falcon_rd32(falcon, 0x090),
		   nvkm_falcon_rd32(falcon, 0x0dc),
		   nvkm_falcon_rd32(falcon, 0x100),
		   nvkm_falcon_rd32(falcon, 0x104),
		   nvkm_falcon_rd32(falcon, 0x10c),
		   nvkm_falcon_rd32(falcon, 0x240),
		   nvkm_falcon_rd32(falcon, 0x008));

	/*
	 * PMU is already in LS mode after ACR load, so ICD (0x200/0x20c) is
	 * privilege-locked. Enable CTXEN and CTXSW_MODE, latch NEW_INSTBLK,
	 * wait for CTXSW pending on 0x0dc, acknowledge NEW_CTX (0x058), and
	 * then configure the FBIF apertures.
	 */
	nvkm_falcon_mask(falcon, 0x048, 0x00000001, 0x00000001);
	nvkm_falcon_mask(falcon, 0x090, 0x00010000, 0x00010000);
	nvkm_falcon_wr32(falcon, 0x480, instblk);
	(void)nvkm_msec(device, 10,
		ctx_mid = nvkm_falcon_rd32(falcon, 0x0dc);
		if (((ctx_mid & 0x00007000) >> 12) == 5)
			break;
	);
	nvkm_falcon_wr32(falcon, 0x058, 0x00000002);
	(void)nvkm_msec(device, 10,
		ctx_after = nvkm_falcon_rd32(falcon, 0x0dc);
		if (((ctx_after & 0x00007000) >> 12) == 0)
			break;
	);
	nvkm_falcon_wr32(falcon, 0x004, 0x00000008);

	falcon->func->bind_inst(falcon, target, nvkm_memory_addr(gp102->inst));
	nvkm_falcon_wr32(falcon, 0x004, 0x00000008);

	nvkm_debug(subdev,
		   "PMU post-bind: instblk=0x%08x mid=0x%08x after=0x%08x final=0x%08x cur=0x%08x nxt=0x%08x\n",
		   instblk, ctx_mid, ctx_after,
		   nvkm_falcon_rd32(falcon, 0x0dc),
		   nvkm_falcon_rd32(falcon, 0x050),
		   nvkm_falcon_rd32(falcon, 0x054));
	return 0;
}

static int
gp102_pmu_oneinit(struct nvkm_pmu *pmu)
{
	struct gp102_pmu *gp102 = gp102_pmu_of(pmu);
	struct nvkm_subdev *subdev = &pmu->subdev;
	struct nvkm_device *device = subdev->device;
	int ret;

	ret = nvkm_memory_new(device, NVKM_MEM_TARGET_INST, 0x1000, 0, true,
			      &gp102->inst);
	if (ret)
		return ret;

	ret = nvkm_vmm_new(device, GP102_PMU_VMM_BASE, GP102_PMU_VMM_SIZE,
			   NULL, 0, NULL, "pmu", &gp102->vmm);
	if (ret)
		return ret;

	gp102->vmm->debug = subdev->debug;

	ret = nvkm_vmm_join(gp102->vmm, gp102->inst);
	if (ret)
		return ret;

	ret = nvkm_memory_new(device, NVKM_MEM_TARGET_INST, GP102_PMU_SS_SIZE,
			      0x1000, true, &gp102->ss_mem);
	if (ret)
		return ret;

	ret = nvkm_vmm_get(gp102->vmm, 12, nvkm_memory_size(gp102->ss_mem),
			   &gp102->ss_vma);
	if (ret)
		return ret;

	ret = nvkm_memory_map(gp102->ss_mem, 0, gp102->vmm, gp102->ss_vma,
			      NULL, 0);
	if (ret)
		return ret;

	nvkm_debug(subdev, "super-surface VA 0x%llx size 0x%llx\n",
		   gp102->ss_vma->addr, nvkm_memory_size(gp102->ss_mem));
	return 0;
}

static void
gp102_pmu_parse_init_msg(struct gp102_pmu *gp102)
{
	struct nvkm_subdev *subdev = &gp102->base.subdev;
	struct nvfw_falcon_msg hdr;
	u32 off = NV_PMU_SS_OFF_MSGQ;
	u32 raw[16], ssmd[16];
	u32 scan;

	nvkm_kmap(gp102->ss_mem);
	nvkm_robj(gp102->ss_mem, off, raw, sizeof(raw));
	nvkm_robj(gp102->ss_mem, NV_PMU_SS_OFF_HDR + 16, ssmd, sizeof(ssmd));
	nvkm_info(subdev,
		  "PMU INIT raw@0x%x: %08x %08x %08x %08x | %08x %08x %08x %08x | %08x %08x %08x %08x | %08x %08x %08x %08x\n",
		  off,
		  raw[0], raw[1], raw[2], raw[3],
		  raw[4], raw[5], raw[6], raw[7],
		  raw[8], raw[9], raw[10], raw[11],
		  raw[12], raw[13], raw[14], raw[15]);
	nvkm_info(subdev,
		  "PMU SS@0x%x: %08x %08x %08x %08x | %08x %08x %08x %08x\n",
		  NV_PMU_SS_OFF_HDR + 16,
		  ssmd[0], ssmd[1], ssmd[2], ssmd[3],
		  ssmd[4], ssmd[5], ssmd[6], ssmd[7]);
	memcpy(&hdr, &raw[0], sizeof(hdr));

	if (hdr.unit_id == 0 && hdr.size == 0) {
		for (scan = 0; scan < 0x40000; scan += 64) {
			u32 w0 = nvkm_ro32(gp102->ss_mem, scan);
			u8 uid = w0 & 0xff;
			u8 sz = (w0 >> 8) & 0xff;

			if ((uid == NV_PMU_UNIT_CMDMGMT ||
			     uid == NV_PMU_UNIT_INIT_DGPU ||
			     uid == NV_PMU_UNIT_INIT) &&
			    sz >= 16 && sz <= 64) {
				off = scan;
				nvkm_robj(gp102->ss_mem, off, raw, sizeof(raw));
				memcpy(&hdr, &raw[0], sizeof(hdr));
				nvkm_info(subdev,
					  "PMU FBQ MSGQ located at ss+0x%x (w0=%08x)\n",
					  off, w0);
				break;
			}
		}
	}

	gp102->ss_msgq_off = off;
	if (off >= NV_PMU_FBQ_CMD_COUNT * NV_PMU_FBQ_CMD_NUM_ELEMENTS *
		   NV_PMU_FBQ_CMD_ELEMENT_SIZE) {
		u32 cmdq_sz = NV_PMU_FBQ_CMD_NUM_ELEMENTS *
			      NV_PMU_FBQ_CMD_ELEMENT_SIZE;
		gp102->ss_cmdq_off[0] = off - 2 * cmdq_sz;
		gp102->ss_cmdq_off[1] = off - cmdq_sz;
	} else {
		gp102->ss_cmdq_off[0] = NV_PMU_SS_OFF_CMDQ(0);
		gp102->ss_cmdq_off[1] = NV_PMU_SS_OFF_CMDQ(1);
	}

	gp102->cmdq_phy_id[0] = 0;
	gp102->cmdq_phy_id[1] = 1;
	gp102->msgq_phy_id = 0;
	gp102->dmem_heap_off = raw[13];
	gp102->dmem_heap_size = (raw[8] >> 16) ? (u16)(raw[8] >> 16) :
				NV_PMU_FBQ_CMD_ELEMENT_SIZE;

	nvkm_info(subdev,
		  "PMU LS INIT: off=0x%x unit=0x%02x size=%u flags=0x%02x seq=%u cmdq=[0x%x,0x%x] heap=0x%08x+0x%04x\n",
		  off, hdr.unit_id, hdr.size, hdr.ctrl_flags, hdr.seq_id,
		  gp102->ss_cmdq_off[0], gp102->ss_cmdq_off[1],
		  gp102->dmem_heap_off, gp102->dmem_heap_size);

	nvkm_done(gp102->ss_mem);
}

static void
gp102_pmu_restore_preos(struct gp102_pmu *gp102)
{
	struct nvkm_subdev *subdev = &gp102->base.subdev;
	struct nvkm_device *device = subdev->device;
	struct nvkm_falcon *falcon = &gp102->base.falcon;

	gp102->rtos_ready = false;

	if (gp102->falcon_held) {
		u32 sctl_pre = nvkm_falcon_rd32(falcon, 0x240);
		u32 eng_pre = nvkm_falcon_rd32(falcon, 0x3c0);
		u32 sctl_post, cpuctl_post, eng_post;

		nvkm_falcon_wr32(falcon, 0x014, 0xffffffff);
		if (falcon->func->reset_eng)
			falcon->func->reset_eng(falcon);
		sctl_post = nvkm_falcon_rd32(falcon, 0x240);
		cpuctl_post = nvkm_falcon_rd32(falcon, 0x100);
		eng_post = nvkm_falcon_rd32(falcon, 0x3c0);
		nvkm_info(subdev,
			  "PMU reset_eng diag: sctl %08x->%08x eng %08x->%08x cpuctl=%08x\n",
			  sctl_pre, sctl_post, eng_pre, eng_post, cpuctl_post);
		nvkm_falcon_put(falcon, subdev);
		gp102->falcon_held = false;
	}

	if (nvkm_rd32(device, 0x000000) != 0xffffffffU)
		nvkm_devinit_preos(device->devinit);
}

static int
gp102_pmu_init(struct nvkm_pmu *pmu)
{
	struct gp102_pmu *gp102 = gp102_pmu_of(pmu);
	struct nvkm_subdev *subdev = &pmu->subdev;
	struct nvkm_device *device = subdev->device;
	struct nvkm_falcon *falcon = &pmu->falcon;
	struct nv_pmu_args_gp102 args = {};
	u32 addr_args, msgq_head = 0, cpuctl = 0;
	s64 elapsed;
	u64 ss_va;
	int ret;

	if (!nvkm_acr_managed_falcon(device, NVKM_ACR_LSF_PMU)) {
		nvkm_debug(subdev, "PMU not ACR-managed; leaving PRE_OS active\n");
		return 0;
	}

	if (!gp102->inst || !gp102->ss_mem || !gp102->ss_vma)
		return 0;

	ss_va = gp102->ss_vma->addr;
	nvkm_fo64(gp102->ss_mem, 0, 0, 0x20000 / 8);
	nvkm_kmap(gp102->ss_mem);
	nvkm_wo32(gp102->ss_mem, NV_PMU_SS_OFF_HDR + 0, lower_32_bits(ss_va));
	nvkm_wo32(gp102->ss_mem, NV_PMU_SS_OFF_HDR + 4, upper_32_bits(ss_va));
	nvkm_done(gp102->ss_mem);
	nvkm_bar_flush(device->bar);

	ret = nvkm_falcon_get(falcon, subdev);
	if (ret)
		return ret;
	gp102->falcon_held = true;

	/* Configure PMU IRQ routing and mask (MIT nvgpu gk20a_pmu_enable_irq). */
	nvkm_falcon_wr32(falcon, 0x014, 0xffffffff);
	nvkm_falcon_wr32(falcon, 0x004, 0xffffffff);
	nvkm_falcon_wr32(falcon, 0x040, 0);
	nvkm_falcon_wr32(falcon, 0x044, 0);
	nvkm_falcon_wr32(falcon, 0x01c, 0xff81ff52);
	nvkm_falcon_wr32(falcon, 0x010, 0x000000f3);

	ret = gp102_pmu_bind_inst(gp102);
	if (ret) {
		nvkm_warn(subdev, "PMU bind_inst failed (%d, ctx_stat=0x%08x); restoring PRE_OS\n",
			  ret, nvkm_falcon_rd32(falcon, 0x0dc));
		gp102_pmu_restore_preos(gp102);
		return ret;
	}

	args.cpu_freq_hz = GP102_PMU_DEFAULT_FREQ_HZ;
	args.super_surface.addr_lo = lower_32_bits(ss_va);
	args.super_surface.addr_hi = upper_32_bits(ss_va);
	args.super_surface.params =
		(GP102_PMU_SS_SIZE & NV_FLCN_MEM_DESC_PARAMS_SIZE_MASK) |
		((u32)NV_PMU_DMAIDX_VIRT << NV_FLCN_MEM_DESC_PARAMS_DMA_IDX_SHIFT);
	args.flags = NV_PMU_ARGS_GP102_FLAGS_FBQ;

	addr_args = falcon->data.limit - sizeof(args);
	ret = nvkm_falcon_pio_wr(falcon, (u8 *)&args, 0, 0, DMEM,
				 addr_args, sizeof(args), 0, false);
	if (ret) {
		nvkm_warn(subdev, "PMU args DMEM write failed (%d); restoring PRE_OS\n",
			  ret);
		gp102_pmu_restore_preos(gp102);
		return ret;
	}

	if (gp102->bl_entry)
		nvkm_falcon_wr32(falcon, 0x104, gp102->bl_entry);
	cpuctl = nvkm_falcon_rd32(falcon, 0x100);
	if (!(cpuctl & 0x00000010))
		nvkm_warn(subdev,
			  "PMU not halted before start (cpuctl=0x%08x bootvec=0x%08x)\n",
			  cpuctl, nvkm_falcon_rd32(falcon, 0x104));

	nvkm_falcon_start(falcon);
	if (gp102->app_version)
		nvkm_falcon_wr32(falcon, 0x080, gp102->app_version);

	elapsed = nvkm_msec(device, 2000,
		msgq_head = nvkm_falcon_rd32(falcon, 0x4c8);
		cpuctl = nvkm_falcon_rd32(falcon, 0x100);
		if (msgq_head != 0 ||
		    (nvkm_falcon_rd32(falcon, 0x008) & 0x00000040) ||
		    (cpuctl & 0x00000010))
			break;
	);
	if (elapsed < 0 ||
	    (msgq_head == 0 && !(nvkm_falcon_rd32(falcon, 0x008) & 0x00000040))) {
		nvkm_warn(subdev,
			  "PMU LS INIT timeout/halt: msgq=%u/%u cmdq1=%u cpuctl=0x%08x irqstat=0x%08x sctl=0x%08x mbox0=0x%08x mbox1=0x%08x exci=0x%08x; restoring PRE_OS\n",
			  msgq_head, nvkm_falcon_rd32(falcon, 0x4cc),
			  nvkm_falcon_rd32(falcon, 0x4a4), cpuctl,
			  nvkm_falcon_rd32(falcon, 0x008),
			  nvkm_falcon_rd32(falcon, 0x240),
			  nvkm_falcon_rd32(falcon, 0x040),
			  nvkm_falcon_rd32(falcon, 0x044),
			  nvkm_falcon_rd32(falcon, 0x0d0));
		nvkm_warn(subdev,
			  "PMU diag: mbox=[%08x %08x %08x %08x] dbg=[%08x %08x %08x %08x] bar0err=0x%08x exterr=0x%08x@0x%08x ctx=0x%08x cur=0x%08x nxt=0x%08x dmactl=0x%08x bootvec=0x%08x imask=0x%08x idest=0x%08x\n",
			  nvkm_falcon_rd32(falcon, 0x450),
			  nvkm_falcon_rd32(falcon, 0x454),
			  nvkm_falcon_rd32(falcon, 0x458),
			  nvkm_falcon_rd32(falcon, 0x45c),
			  nvkm_falcon_rd32(falcon, 0x5c0),
			  nvkm_falcon_rd32(falcon, 0x5c4),
			  nvkm_falcon_rd32(falcon, 0x5c8),
			  nvkm_falcon_rd32(falcon, 0x5cc),
			  nvkm_falcon_rd32(falcon, 0x7b0),
			  nvkm_falcon_rd32(falcon, 0x16c),
			  nvkm_falcon_rd32(falcon, 0x168),
			  nvkm_falcon_rd32(falcon, 0x0dc),
			  nvkm_falcon_rd32(falcon, 0x050),
			  nvkm_falcon_rd32(falcon, 0x054),
			  nvkm_falcon_rd32(falcon, 0x10c),
			  nvkm_falcon_rd32(falcon, 0x104),
			  nvkm_falcon_rd32(falcon, 0x018),
			  nvkm_falcon_rd32(falcon, 0x01c));
		gm200_flcn_tracepc(falcon);
		gp102_pmu_restore_preos(gp102);
		return -ETIMEDOUT;
	}

	gp102_pmu_parse_init_msg(gp102);
	nvkm_falcon_wr32(falcon, 0x4cc, msgq_head ? msgq_head : 1);
	nvkm_falcon_wr32(falcon, 0x004, 0x00000040);
	gp102->rtos_ready = true;
	pmu->initmsg_received = true;

	nvkm_info(subdev,
		  "PMU LS RTOS ready (sctl=0x%08x pwm_act=%u/%u temp=%uC dbg=[%08x %08x %08x %08x])\n",
		  nvkm_falcon_rd32(falcon, 0x240),
		  nvkm_rd32(device, 0x10eb24) & 0x1fff,
		  nvkm_rd32(device, 0x10eb20) & 0x1fff,
		  (nvkm_rd32(device, 0x020460) & 0x0001fff8) >> 8,
		  nvkm_falcon_rd32(falcon, 0x5c0),
		  nvkm_falcon_rd32(falcon, 0x5c4),
		  nvkm_falcon_rd32(falcon, 0x5c8),
		  nvkm_falcon_rd32(falcon, 0x5cc));

	ret = gp102_pmu_acr_init_wpr(pmu);
	if (ret) {
		nvkm_warn(subdev, "PMU ACR WPR init failed (%d); restoring PRE_OS\n",
			  ret);
		gp102_pmu_restore_preos(gp102);
		return ret;
	}

	if (device->ltc) {
		ret = gp100_ltc_init_cbc(device->ltc);
		if (ret)
			nvkm_warn(subdev, "LTC CBC setup failed (%d); continuing uncompressed\n",
				  ret);
	}

	return 0;
}

static void
gp102_pmu_detach_rtos(struct gp102_pmu *gp102)
{
	struct nvkm_pmu *pmu = &gp102->base;
	struct nvkm_subdev *subdev = &pmu->subdev;
	struct nvkm_falcon *falcon = &pmu->falcon;
	struct {
		struct nv_pmu_rpc_hdr hdr;
		u32 b_halt;
	} drpc = {
		.hdr.unit_id = NV_PMU_UNIT_INIT_DGPU,
		.hdr.function = 0x01,
		.b_halt = 0,
	};
	u32 plm_pre = nvkm_falcon_rd32(falcon, 0x3c4);
	u32 plm_post;
	int ret;

	ret = gp102_pmu_rpc_q(pmu, 0, NV_PMU_UNIT_INIT_DGPU,
			      &drpc, sizeof(drpc));
	plm_post = nvkm_falcon_rd32(falcon, 0x3c4);
	nvkm_debug(subdev,
		   "PMU DETACH HPQ ret=%d st=0x%02x ns=%u plm=0x%08x->0x%08x\n",
		   ret, drpc.hdr.flcn_status, drpc.hdr.exec_time_pmu_ns,
		   plm_pre, plm_post);

	if ((plm_post & 0x00000010U) != 0U) {
		nvkm_falcon_wr32(falcon, 0x0a4, 0x00000001);
		nvkm_falcon_wr32(falcon, 0x058, 0x00000001);
		nvkm_falcon_wr32(falcon, 0x004, 0x00000008);
		nvkm_falcon_wr32(falcon, 0x050, 0x00000000);
		nvkm_falcon_wr32(falcon, 0x014, 0xffffffff);
		nvkm_falcon_mask(falcon, 0x048, 0x00000100, 0x00000100);
		nvkm_falcon_wr32(falcon, 0x0a4, 0x00000002);
		if (falcon->func->reset_eng)
			falcon->func->reset_eng(falcon);
		nvkm_info(subdev,
			  "PMU DETACH reset_eng done: sctl=0x%08x cpuctl=0x%08x plm=0x%08x\n",
			  nvkm_falcon_rd32(falcon, 0x240),
			  nvkm_falcon_rd32(falcon, 0x100),
			  nvkm_falcon_rd32(falcon, 0x3c4));
	}
}

static void
gp102_pmu_fini(struct nvkm_pmu *pmu)
{
	struct gp102_pmu *gp102 = gp102_pmu_of(pmu);
	struct nvkm_subdev *subdev = &pmu->subdev;
	struct nvkm_falcon *falcon = &pmu->falcon;

	if (gp102->rtos_ready && gp102->falcon_held)
		gp102_pmu_detach_rtos(gp102);

	gp102->rtos_ready = false;
	gp102->ina_validated = false;
	pmu->initmsg_received = false;
	flush_work(&pmu->recv.work);

	if (gp102->falcon_held) {
		nvkm_falcon_wr32(falcon, 0x014, 0xffffffff);
		nvkm_falcon_put(falcon, subdev);
		gp102->falcon_held = false;
	}
}

static bool
gp102_pmu_has_ls_fw(struct nvkm_pmu *pmu)
{
	return true;
}

static bool
gp102_pmu_ls_ready(struct nvkm_pmu *pmu)
{
	struct gp102_pmu *gp102 = gp102_pmu_of(pmu);

	return gp102->rtos_ready;
}

static int
gp102_pmu_rpc_q(struct nvkm_pmu *pmu, u8 q_idx, u8 unit_id, void *rpc,
		u16 rpc_size)
{
	struct gp102_pmu *gp102 = gp102_pmu_of(pmu);
	struct nvkm_subdev *subdev = &pmu->subdev;
	struct nvkm_device *device = subdev->device;
	struct nvkm_falcon *falcon = &pmu->falcon;
	const u32 hdr_bytes = sizeof(struct nv_pmu_fbq_cmd_hdr) +
			      sizeof(struct nv_pmu_rpc_cmd);
	u32 total_size = ALIGN(hdr_bytes + rpc_size, 16);
	struct nv_pmu_fbq_cmd_hdr fhdr = {};
	struct nv_pmu_rpc_cmd cmd = {};
	struct nv_pmu_rpc_msg rmsg;
	u32 cmdq_reg, head, next_head, elem_off;
	u32 mhead, mtail, melem_off;
	u32 mraw[10];
	u8 phy_id, seq;
	int ret = 0;

	if (!gp102->rtos_ready || !gp102->ss_mem || !gp102->dmem_heap_size)
		return -ENODEV;

	if (q_idx >= NV_PMU_FBQ_CMD_COUNT)
		return -EINVAL;

	if (!rpc || rpc_size < sizeof(struct nv_pmu_rpc_hdr) ||
	    total_size >= NV_PMU_FBQ_CMD_ELEMENT_SIZE ||
	    total_size > gp102->dmem_heap_size)
		return -EINVAL;

	mutex_lock(&gp102->rpc_mutex);

	if (!gp102->rtos_ready) {
		ret = -ENODEV;
		goto out;
	}

	phy_id = gp102->cmdq_phy_id[q_idx];
	if (phy_id >= 4)
		phy_id = q_idx;
	cmdq_reg = 0x4a0 + phy_id * 4;

	head = nvkm_falcon_rd32(falcon, cmdq_reg);
	if (head >= NV_PMU_FBQ_CMD_NUM_ELEMENTS) {
		ret = -EIO;
		goto out;
	}

	seq = gp102->rpc_seq++;
	elem_off = gp102->ss_cmdq_off[q_idx] +
		   head * NV_PMU_FBQ_CMD_ELEMENT_SIZE;

	fhdr.element_index = head;
	fhdr.pad[0] = 0;
	fhdr.pad[1] = 0;
	fhdr.pad[2] = 0;
	fhdr.heap_size = total_size;
	fhdr.heap_offset = 0x0400;

	cmd.hdr.unit_id = unit_id;
	cmd.hdr.size = sizeof(cmd);
	cmd.hdr.ctrl_flags = BIT(0) | BIT(1); /* STATUS | INTR */
	cmd.hdr.seq_id = seq;
	cmd.cmd_type = NV_PMU_RPC_CMD_ID;
	cmd.flags = 0; /* SYNC */
	cmd.rpc_dmem_size = rpc_size;
	cmd.rpc_dmem_ptr = (u32)fhdr.heap_offset + hdr_bytes;

	nvkm_fo64(gp102->ss_mem, elem_off, 0,
		  NV_PMU_FBQ_CMD_ELEMENT_SIZE / 8);
	nvkm_kmap(gp102->ss_mem);
	nvkm_wobj(gp102->ss_mem, elem_off, &fhdr, sizeof(fhdr));
	nvkm_wobj(gp102->ss_mem, elem_off + sizeof(fhdr), &cmd, sizeof(cmd));
	nvkm_wobj(gp102->ss_mem, elem_off + hdr_bytes, rpc, rpc_size);
	nvkm_done(gp102->ss_mem);
	nvkm_bar_flush(device->bar);

	next_head = (head + 1) % NV_PMU_FBQ_CMD_NUM_ELEMENTS;
	nvkm_falcon_wr32(falcon, cmdq_reg, next_head);

	/* Drain MSGQ until our matching seq_id response arrives. */
	for (;;) {
		s64 elapsed;
		u8 rseq;

		elapsed = nvkm_msec(device, 1000,
			mhead = nvkm_falcon_rd32(falcon, 0x4c8);
			mtail = nvkm_falcon_rd32(falcon, 0x4cc);
			if (mhead != mtail ||
			    (nvkm_falcon_rd32(falcon, 0x100) & 0x00000010))
				break;
		);
		if (elapsed < 0 || mhead == mtail) {
			nvkm_warn(subdev,
				  "PMU RPC unit=0x%02x seq=%u timeout (cmdq=%u tail=%u msgq=%u/%u cpuctl=0x%08x exci=0x%08x mbox0=0x%08x mbox1=0x%08x bar0err=0x%08x fecs=%08x/%08x/%08x gpccs=%08x/%08x)\n",
				  unit_id, seq, next_head,
				  nvkm_falcon_rd32(falcon, 0x4b0 + phy_id * 4),
				  mhead, mtail,
				  nvkm_falcon_rd32(falcon, 0x100),
				  nvkm_falcon_rd32(falcon, 0x0d0),
				  nvkm_falcon_rd32(falcon, 0x040),
				  nvkm_falcon_rd32(falcon, 0x044),
				  nvkm_falcon_rd32(falcon, 0x7b0),
				  nvkm_rd32(device, 0x409100),
				  nvkm_rd32(device, 0x409240),
				  nvkm_rd32(device, 0x409104),
				  nvkm_rd32(device, 0x41a100),
				  nvkm_rd32(device, 0x41a240));
			nvkm_warn(subdev,
				  "PMU RPC diag: mbox=[%08x %08x %08x %08x] dbg=[%08x %08x %08x %08x] exterr=0x%08x@0x%08x irqstat=0x%08x dmactl=0x%08x\n",
				  nvkm_falcon_rd32(falcon, 0x450),
				  nvkm_falcon_rd32(falcon, 0x454),
				  nvkm_falcon_rd32(falcon, 0x458),
				  nvkm_falcon_rd32(falcon, 0x45c),
				  nvkm_falcon_rd32(falcon, 0x5c0),
				  nvkm_falcon_rd32(falcon, 0x5c4),
				  nvkm_falcon_rd32(falcon, 0x5c8),
				  nvkm_falcon_rd32(falcon, 0x5cc),
				  nvkm_falcon_rd32(falcon, 0x16c),
				  nvkm_falcon_rd32(falcon, 0x168),
				  nvkm_falcon_rd32(falcon, 0x008),
				  nvkm_falcon_rd32(falcon, 0x10c));
			nvkm_kmap(gp102->ss_mem);
			nvkm_robj(gp102->ss_mem, elem_off, mraw, sizeof(mraw));
			nvkm_done(gp102->ss_mem);
			nvkm_warn(subdev,
				  "PMU RPC CMDQ[%u]: %08x %08x %08x %08x | %08x %08x %08x %08x\n",
				  head, mraw[0], mraw[1], mraw[2], mraw[3],
				  mraw[4], mraw[5], mraw[6], mraw[7]);
			gm200_flcn_tracepc(falcon);
			ret = -ETIMEDOUT;
			goto out;
		}

		if (mtail >= NV_PMU_FBQ_MSG_NUM_ELEMENTS) {
			ret = -EIO;
			goto out;
		}

		melem_off = gp102->ss_msgq_off +
			    mtail * NV_PMU_FBQ_MSG_ELEMENT_SIZE;
		nvkm_kmap(gp102->ss_mem);
		nvkm_robj(gp102->ss_mem, melem_off, mraw, sizeof(mraw));
		nvkm_robj(gp102->ss_mem, melem_off, &rmsg, sizeof(rmsg));
		nvkm_done(gp102->ss_mem);

		nvkm_debug(subdev,
			   "PMU MSGQ[%u]: %08x %08x %08x %08x | %08x %08x %08x %08x\n",
			   mtail, mraw[0], mraw[1], mraw[2], mraw[3],
			   mraw[4], mraw[5], mraw[6], mraw[7]);

		mtail = (mtail + 1) % NV_PMU_FBQ_MSG_NUM_ELEMENTS;
		nvkm_falcon_wr32(falcon, 0x4cc, mtail);
		nvkm_falcon_wr32(falcon, 0x004, 0x00000040);

		/* Skip async events while waiting for our synchronous reply. */
		if (rmsg.hdr.ctrl_flags & BIT(2))
			continue;

		rseq = (rmsg.hdr.unit_id == NV_PMU_UNIT_INIT_DGPU &&
			(mraw[1] & 0x00ffffffU) == 0x00040f00U) ?
		       (u8)(mraw[5] & 0xffU) : rmsg.hdr.seq_id;
		if (rseq != seq) {
			nvkm_debug(subdev,
				   "PMU RPC skipping seq=%u (want %u) unit=0x%02x\n",
				   rseq, seq, rmsg.hdr.unit_id);
			continue;
		}

		if (rmsg.hdr.unit_id == 0x1f) { /* PMU_UNIT_RC unhandled cmd */
			nvkm_warn(subdev,
				  "PMU RPC unit=0x%02x rejected (RC unhandled)\n",
				  unit_id);
			ret = -EOPNOTSUPP;
			goto out;
		}

		/* Copy PMU's updated RPC struct back from the CMDQ slot. */
		nvkm_kmap(gp102->ss_mem);
		nvkm_robj(gp102->ss_mem, elem_off + hdr_bytes, rpc, rpc_size);
		nvkm_robj(gp102->ss_mem, elem_off, mraw, sizeof(mraw));
		nvkm_done(gp102->ss_mem);
		nvkm_debug(subdev,
			   "PMU RPC reply unit=0x%02x seq=%u: %08x %08x %08x %08x | %08x %08x %08x %08x | %08x %08x\n",
			   unit_id, seq, mraw[0], mraw[1], mraw[2], mraw[3],
			   mraw[4], mraw[5], mraw[6], mraw[7], mraw[8], mraw[9]);
		break;
	}

out:
	mutex_unlock(&gp102->rpc_mutex);
	return ret;
}

static int
gp102_pmu_rpc(struct nvkm_pmu *pmu, u8 unit_id, void *rpc, u16 rpc_size)
{
	return gp102_pmu_rpc_q(pmu, 1, unit_id, rpc, rpc_size);
}

static int
gp102_pmu_i2c_rd16(struct nvkm_pmu *pmu, u8 port, u8 addr_7bit, u8 reg,
		   u16 *val)
{
	struct nv_pmu_rpc_i2c_rx rpc = {
		.hdr.unit_id = NV_PMU_UNIT_I2C,
		.hdr.function = NV_PMU_RPC_ID_I2C_RX_QUEUE,
		.i2c_address = (u16)addr_7bit << 1,
		.size = 2,
		.flags = NV_PMU_I2C_FLAGS_START |
			 NV_PMU_I2C_FLAGS_RESTART |
			 NV_PMU_I2C_FLAGS_STOP |
			 NV_PMU_I2C_FLAGS_ADDR_7BIT |
			 NV_PMU_I2C_FLAGS_INDEX_LEN(1) |
			 NV_PMU_I2C_FLAGS_SPEED_400KHZ |
			 NV_PMU_I2C_FLAGS_PORT(port),
		.index = { reg, 0, 0, 0 },
	};
	int ret;

	if (!val || port > 15)
		return -EINVAL;

	ret = gp102_pmu_rpc(pmu, NV_PMU_UNIT_I2C, &rpc, sizeof(rpc));
	if (ret)
		return ret;
	if (rpc.hdr.flcn_status)
		return -EIO;

	*val = ((u16)rpc.data[0] << 8) | rpc.data[1];
	return 0;
}

static int
gp102_pmu_ina_lane_uw(struct nvkm_pmu *pmu, u8 port, u8 addr, u8 shunt_reg,
		      u8 shunt_shift, u8 bus_reg, u8 bus_shift, u32 uohm,
		      u16 lsb, u64 *uw_out)
{
	u16 raw_shunt = 0, raw_bus = 0;
	s16 sv, bv;
	int ret;

	if (!uohm)
		return -EINVAL;

	ret = gp102_pmu_i2c_rd16(pmu, port, addr, shunt_reg, &raw_shunt);
	if (ret)
		return ret;
	ret = gp102_pmu_i2c_rd16(pmu, port, addr, bus_reg, &raw_bus);
	if (ret)
		return ret;

	sv = (s16)raw_shunt;
	bv = (s16)raw_bus;
	if (sv <= 0 || bv <= 0) {
		*uw_out = 0;
		return 0;
	}

	sv >>= shunt_shift;
	bv >>= bus_shift;
	if (sv <= 0 || bv <= 0) {
		*uw_out = 0;
		return 0;
	}

	*uw_out = div_u64((u64)(u32)bv * (u64)(u32)sv * (u64)lsb * 1000ULL,
			  uohm);
	return 0;
}

static int
gp102_pmu_power_mw(struct nvkm_pmu *pmu, u32 *mw)
{
	struct gp102_pmu *gp102 = gp102_pmu_of(pmu);
	struct nvkm_subdev *subdev = &pmu->subdev;
	struct nvkm_device *device = subdev->device;
	struct nvkm_iccsense *icc = device->iccsense;
	const struct nvkm_iccsense_pmu_sensor *s;
	u64 total_uw = 0, total_mw;
	int ret;

	if (!gp102->rtos_ready || !icc || !icc->pmu_sensor.valid || !mw)
		return -ENODEV;

	s = &icc->pmu_sensor;
	if (!s->rail_mask)
		return -ENODEV;

	switch (s->type) {
	case NVBIOS_EXTDEV_INA3221: {
		int r;

		if (!gp102->ina_validated) {
			u16 mfg = 0, die = 0, cfg = 0;

			ret = gp102_pmu_i2c_rd16(pmu, s->i2c_port, s->addr,
						 0xfe, &mfg);
			if (ret)
				return ret;
			ret = gp102_pmu_i2c_rd16(pmu, s->i2c_port, s->addr,
						 0xff, &die);
			if (ret)
				return ret;
			if (mfg != 0x5449 || die != 0x3220) {
				nvkm_warn(subdev,
					  "PMU I2C INA3221 ID mismatch on port %u addr 0x%02x (mfg=0x%04x die=0x%04x)\n",
					  s->i2c_port, s->addr, mfg, die);
				return -ENODEV;
			}
			(void)gp102_pmu_i2c_rd16(pmu, s->i2c_port, s->addr,
						 0x00, &cfg);
			nvkm_info(subdev,
				  "PMU I2C INA3221 verified on port %u addr 0x%02x (mfg=0x%04x die=0x%04x cfg=0x%04x rails=0x%x)\n",
				  s->i2c_port, s->addr, mfg, die, cfg,
				  s->rail_mask);
			gp102->ina_validated = true;
		}

		for (r = 0; r < 3; r++) {
			u64 uw = 0;

			if (!(s->rail_mask & BIT(r)))
				continue;

			ret = gp102_pmu_ina_lane_uw(pmu, s->i2c_port, s->addr,
						    1 + r * 2, 3,
						    2 + r * 2, 3,
						    s->uohm[r], 40 * 8, &uw);
			if (ret)
				return ret;
			total_uw += uw;
		}
		break;
	}
	case NVBIOS_EXTDEV_INA209:
	case NVBIOS_EXTDEV_INA219: {
		u8 sreg = (s->type == NVBIOS_EXTDEV_INA209) ? 3 : 1;
		u8 breg = (s->type == NVBIOS_EXTDEV_INA209) ? 4 : 2;
		u64 uw = 0;

		ret = gp102_pmu_ina_lane_uw(pmu, s->i2c_port, s->addr,
					    sreg, 0, breg, 3,
					    s->uohm[0], 10 * 4, &uw);
		if (ret)
			return ret;
		total_uw = uw;
		break;
	}
	default:
		return -EOPNOTSUPP;
	}

	total_mw = div_u64(total_uw + 500ULL, 1000ULL);
	if (total_mw > 1000000ULL)
		return -ERANGE;

	*mw = (u32)total_mw;
	return 0;
}

static void
gp102_pmu_dtor(struct nvkm_pmu *pmu)
{
	struct gp102_pmu *gp102 = gp102_pmu_of(pmu);

	nvkm_vmm_put(gp102->vmm, &gp102->ss_vma);
	nvkm_memory_unref(&gp102->ss_mem);
	if (gp102->vmm && gp102->inst)
		nvkm_vmm_part(gp102->vmm, gp102->inst);
	nvkm_vmm_unref(&gp102->vmm);
	nvkm_memory_unref(&gp102->inst);
	mutex_destroy(&gp102->rpc_mutex);
}

static void
gp102_pmu_intr(struct nvkm_pmu *pmu)
{
	struct nvkm_falcon *falcon = &pmu->falcon;
	u32 disp = nvkm_falcon_rd32(falcon, 0x01c);
	u32 intr = nvkm_falcon_rd32(falcon, 0x008) & disp & ~(disp >> 16);

	if (intr & 0x00000040) {
		nvkm_falcon_wr32(falcon, 0x004, 0x00000040);
		intr &= ~0x00000040;
	}

	if (intr) {
		nvkm_debug(&pmu->subdev, "intr %08x\n", intr);
		nvkm_falcon_wr32(falcon, 0x004, intr);
	}
}

static const struct nvkm_falcon_func
gp102_pmu_flcn = {
	.disable = gm200_flcn_disable,
	.enable = gm200_flcn_enable,
	.reset_eng = gp102_flcn_reset_eng,
	.reset_wait_mem_scrubbing = gm200_flcn_reset_wait_mem_scrubbing,
	.debug = 0xc08,
	.bind_inst = gm200_pmu_flcn_bind_inst,
	.bind_stat = gm200_flcn_bind_stat,
	.imem_pio = &gm200_flcn_imem_pio,
	.dmem_pio = &gm200_flcn_dmem_pio,
	.start = nvkm_falcon_v1_start,
	.cmdq = { 0x4a0, 0x4b0, 4 },
	.msgq = { 0x4c8, 0x4cc, 0 },
};

static const struct nvkm_pmu_func
gp102_pmu_ls = {
	.flcn = &gp102_pmu_flcn,
	.oneinit = gp102_pmu_oneinit,
	.init = gp102_pmu_init,
	.fini = gp102_pmu_fini,
	.dtor = gp102_pmu_dtor,
	.intr = gp102_pmu_intr,
	.has_ls_fw = gp102_pmu_has_ls_fw,
	.ls_ready = gp102_pmu_ls_ready,
	.rpc = gp102_pmu_rpc,
	.power_mw = gp102_pmu_power_mw,
};

static const struct nvkm_pmu_func
gp102_pmu = {
	.flcn = &gp102_pmu_flcn,
};

static int
gp102_pmu_load(struct nvkm_pmu *pmu, int ver, const struct nvkm_pmu_fwif *fwif)
{
	struct nvkm_device *device = pmu->subdev.device;
	const struct firmware *fw;
	int ret;

	if (device->card_type != GP100 ||
	    device->chipset < 0x132 || device->chipset > 0x138)
		return -ENODEV;

	if (!nvkm_boolopt(device->cfgopt, "NvPmuLs", false))
		return -ENODEV;

	/*
	 * GP10x PMU LS requires both matching SEC2 v2 firmware (to satisfy
	 * ACR dependency-map checks) and ACR HS load v1 (which honours
	 * lazy_bootstrap == 0 for PMU rather than booting SEC2 only).
	 * Fail closed to stock SEC2 v1 + VBIOS PRE_OS if either is absent.
	 */
	ret = nvkm_firmware_load_name(&pmu->subdev, "sec2/", "sig", 2, &fw);
	if (ret)
		return -ENODEV;
	nvkm_firmware_put(fw);

	ret = nvkm_firmware_load_name(&pmu->subdev, "acr/", "ucode_load", 1, &fw);
	if (ret)
		return -ENODEV;
	nvkm_firmware_put(fw);

	ret = nvkm_firmware_load_name(&pmu->subdev, "acr/", "bl", 1, &fw);
	if (ret)
		return -ENODEV;
	nvkm_firmware_put(fw);

	ret = nvkm_firmware_load_name(&pmu->subdev, "pmu/", "desc", ver, &fw);
	if (ret)
		return ret;
	if (fw->size >= sizeof(struct nvfw_ls_desc_v2)) {
		const struct nvfw_ls_desc_v2 *desc = (const void *)fw->data;
		struct gp102_pmu *gp102 = gp102_pmu_of(pmu);

		gp102->app_version = desc->app_version;
		gp102->bl_entry = desc->bootloader_entry_point;
	}
	nvkm_firmware_put(fw);

	return nvkm_acr_lsfw_load_sig_image_desc_v2(&pmu->subdev, &pmu->falcon,
						    NVKM_ACR_LSF_PMU, "pmu/",
						    ver, fwif->acr);
}

MODULE_FIRMWARE("nvidia/gp102/pmu/desc.bin");
MODULE_FIRMWARE("nvidia/gp102/pmu/image.bin");
MODULE_FIRMWARE("nvidia/gp102/pmu/sig.bin");
MODULE_FIRMWARE("nvidia/gp104/pmu/desc.bin");
MODULE_FIRMWARE("nvidia/gp104/pmu/image.bin");
MODULE_FIRMWARE("nvidia/gp104/pmu/sig.bin");
MODULE_FIRMWARE("nvidia/gp106/pmu/desc.bin");
MODULE_FIRMWARE("nvidia/gp106/pmu/image.bin");
MODULE_FIRMWARE("nvidia/gp106/pmu/sig.bin");
MODULE_FIRMWARE("nvidia/gp107/pmu/desc.bin");
MODULE_FIRMWARE("nvidia/gp107/pmu/image.bin");
MODULE_FIRMWARE("nvidia/gp107/pmu/sig.bin");
MODULE_FIRMWARE("nvidia/gp108/pmu/desc.bin");
MODULE_FIRMWARE("nvidia/gp108/pmu/image.bin");
MODULE_FIRMWARE("nvidia/gp108/pmu/sig.bin");

static const struct nvkm_pmu_fwif
gp102_pmu_fwif[] = {
	{  0, gp102_pmu_load, &gp102_pmu_ls, &gp102_pmu_acr },
	{ -1, gm200_pmu_nofw, &gp102_pmu },
	{}
};

int
gp102_pmu_new(struct nvkm_device *device, enum nvkm_subdev_type type, int inst,
	      struct nvkm_pmu **ppmu)
{
	struct gp102_pmu *gp102;

	if (nvkm_gsp_rm(device->gsp))
		return -ENODEV;

	gp102 = kzalloc_obj(*gp102);
	if (!gp102)
		return -ENOMEM;

	mutex_init(&gp102->rpc_mutex);
	*ppmu = &gp102->base;
	return nvkm_pmu_ctor(gp102_pmu_fwif, device, type, inst, &gp102->base);
}
