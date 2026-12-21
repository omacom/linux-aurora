/*
 * Copyright 2013 Red Hat Inc.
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

#include <core/firmware.h>
#include <subdev/timer.h>
#include <nvfw/pmu.h>

bool
nvkm_pmu_fan_controlled(struct nvkm_device *device)
{
	struct nvkm_pmu *pmu = device->pmu;

	/* Internal PMU FW does not currently control fans in any way,
	 * allow SW control of fans instead.
	 */
	if (pmu && pmu->func->code.size)
		return false;

	/* Default (board-loaded, or VBIOS PMU/PREOS) PMU FW on Fermi
	 * and newer automatically control the fan speed, which would
	 * interfere with SW control.
	 */
	return (device->chipset >= 0xc0);
}

bool
nvkm_pmu_has_ls_fw(struct nvkm_pmu *pmu)
{
	if (!pmu || !pmu->func || !pmu->func->has_ls_fw)
		return false;
	return pmu->func->has_ls_fw(pmu);
}

bool
nvkm_pmu_ls_ready(struct nvkm_pmu *pmu)
{
	if (!pmu || !pmu->func || !pmu->func->ls_ready)
		return false;
	return pmu->func->ls_ready(pmu);
}

int
nvkm_pmu_rpc(struct nvkm_pmu *pmu, u8 unit_id, void *rpc, u16 rpc_size)
{
	if (!pmu || !pmu->func || !pmu->func->rpc)
		return -ENODEV;
	return pmu->func->rpc(pmu, unit_id, rpc, rpc_size);
}

int
nvkm_pmu_write_cbc_base(struct nvkm_pmu *pmu, u32 cbc_base)
{
	struct nv_pmu_rpc_acr_write_cbc_base rpc = {
		.hdr.unit_id = NV_PMU_UNIT_ACR,
		.hdr.function = NV_PMU_RPC_ID_ACR_WRITE_CBC_BASE,
		.cbc_base = cbc_base,
	};
	int ret;

	ret = nvkm_pmu_rpc(pmu, NV_PMU_UNIT_ACR, &rpc,
			   offsetof(struct nv_pmu_rpc_acr_write_cbc_base,
				    scratch));
	if (ret)
		return ret;

	if (rpc.hdr.flcn_status) {
		nvkm_error(&pmu->subdev,
			   "PMU WRITE_CBC_BASE(0x%08x) failed: flcn_status=0x%02x\n",
			   cbc_base, rpc.hdr.flcn_status);
		return -EIO;
	}

	return 0;
}

int
nvkm_pmu_power_mw(struct nvkm_pmu *pmu, u32 *mw)
{
	if (!pmu || !pmu->func || !pmu->func->power_mw || !mw)
		return -ENODEV;
	if (!nvkm_pmu_ls_ready(pmu))
		return -ENODEV;
	return pmu->func->power_mw(pmu, mw);
}

bool
nvkm_pmu_nafll_ready(struct nvkm_pmu *pmu)
{
	if (!pmu || !pmu->func || !pmu->func->nafll_ready)
		return false;
	return pmu->func->nafll_ready(pmu);
}

u32
nvkm_pmu_nafll_snap_khz(struct nvkm_pmu *pmu, u32 target_khz)
{
	if (!pmu || !pmu->func || !pmu->func->nafll_snap_khz)
		return 0;
	return pmu->func->nafll_snap_khz(pmu, target_khz);
}

u32
nvkm_pmu_nafll_step_khz(struct nvkm_pmu *pmu)
{
	if (!pmu || !pmu->func || !pmu->func->nafll_step_khz)
		return 0;
	return pmu->func->nafll_step_khz(pmu);
}

int
nvkm_pmu_nafll_set_khz(struct nvkm_pmu *pmu, u32 gpc2_khz)
{
	if (!pmu || !pmu->func || !pmu->func->nafll_set_khz)
		return -ENODEV;
	if (!nvkm_pmu_nafll_ready(pmu))
		return -ENODEV;
	return pmu->func->nafll_set_khz(pmu, gpc2_khz);
}

void
nvkm_pmu_pgob(struct nvkm_pmu *pmu, bool enable)
{
	if (pmu && pmu->func->pgob)
		pmu->func->pgob(pmu, enable);
}

static void
nvkm_pmu_recv(struct work_struct *work)
{
	struct nvkm_pmu *pmu = container_of(work, typeof(*pmu), recv.work);
	return pmu->func->recv(pmu);
}

int
nvkm_pmu_send(struct nvkm_pmu *pmu, u32 reply[2],
	      u32 process, u32 message, u32 data0, u32 data1)
{
	if (!pmu || !pmu->func->send)
		return -ENODEV;
	return pmu->func->send(pmu, reply, process, message, data0, data1);
}

static void
nvkm_pmu_intr(struct nvkm_subdev *subdev)
{
	struct nvkm_pmu *pmu = nvkm_pmu(subdev);
	if (!pmu->func->intr)
		return;
	pmu->func->intr(pmu);
}

static int
nvkm_pmu_fini(struct nvkm_subdev *subdev, enum nvkm_suspend_state suspend)
{
	struct nvkm_pmu *pmu = nvkm_pmu(subdev);

	if (!subdev->use.enabled)
		return 0;

	if (pmu->func->fini)
		pmu->func->fini(pmu);

	return 0;
}

static int
nvkm_pmu_oneinit(struct nvkm_subdev *subdev)
{
	struct nvkm_pmu *pmu = nvkm_pmu(subdev);

	if (!pmu->func->oneinit)
		return 0;

	return pmu->func->oneinit(pmu);
}

static int
nvkm_pmu_init(struct nvkm_subdev *subdev)
{
	struct nvkm_pmu *pmu = nvkm_pmu(subdev);

	if (!pmu->func->init)
		return 0;

	return pmu->func->init(pmu);
}

static void *
nvkm_pmu_dtor(struct nvkm_subdev *subdev)
{
	struct nvkm_pmu *pmu = nvkm_pmu(subdev);
	if (pmu->func && pmu->func->dtor)
		pmu->func->dtor(pmu);
	nvkm_falcon_msgq_del(&pmu->msgq);
	nvkm_falcon_cmdq_del(&pmu->lpq);
	nvkm_falcon_cmdq_del(&pmu->hpq);
	nvkm_falcon_qmgr_del(&pmu->qmgr);
	nvkm_falcon_dtor(&pmu->falcon);
	mutex_destroy(&pmu->send.mutex);
	return nvkm_pmu(subdev);
}

static const struct nvkm_subdev_func
nvkm_pmu = {
	.dtor = nvkm_pmu_dtor,
	.oneinit = nvkm_pmu_oneinit,
	.init = nvkm_pmu_init,
	.fini = nvkm_pmu_fini,
	.intr = nvkm_pmu_intr,
};

static const struct nvkm_subdev_func
nvkm_pmu_nointr = {
	.dtor = nvkm_pmu_dtor,
	.oneinit = nvkm_pmu_oneinit,
	.init = nvkm_pmu_init,
	.fini = nvkm_pmu_fini,
};

int
nvkm_pmu_ctor(const struct nvkm_pmu_fwif *fwif, struct nvkm_device *device,
	      enum nvkm_subdev_type type, int inst, struct nvkm_pmu *pmu)
{
	int ret;

	nvkm_subdev_ctor(&nvkm_pmu_nointr, device, type, inst, &pmu->subdev);

	mutex_init(&pmu->send.mutex);

	INIT_WORK(&pmu->recv.work, nvkm_pmu_recv);
	init_waitqueue_head(&pmu->recv.wait);

	fwif = nvkm_firmware_load(&pmu->subdev, fwif, "Pmu", pmu);
	if (IS_ERR(fwif))
		return PTR_ERR(fwif);

	pmu->func = fwif->func;
	if (pmu->func->intr)
		pmu->subdev.func = &nvkm_pmu;

	ret = nvkm_falcon_ctor(pmu->func->flcn, &pmu->subdev, pmu->subdev.name,
			       0x10a000, &pmu->falcon);
	if (ret)
		return ret;

	if ((ret = nvkm_falcon_qmgr_new(&pmu->falcon, &pmu->qmgr)) ||
	    (ret = nvkm_falcon_cmdq_new(pmu->qmgr, "hpq", &pmu->hpq)) ||
	    (ret = nvkm_falcon_cmdq_new(pmu->qmgr, "lpq", &pmu->lpq)) ||
	    (ret = nvkm_falcon_msgq_new(pmu->qmgr, "msgq", &pmu->msgq)))
		return ret;

	init_completion(&pmu->wpr_ready);
	return 0;
}

int
nvkm_pmu_new_(const struct nvkm_pmu_fwif *fwif, struct nvkm_device *device,
	      enum nvkm_subdev_type type, int inst, struct nvkm_pmu **ppmu)
{
	struct nvkm_pmu *pmu;
	if (!(pmu = *ppmu = kzalloc_obj(*pmu)))
		return -ENOMEM;
	return nvkm_pmu_ctor(fwif, device, type, inst, *ppmu);
}
