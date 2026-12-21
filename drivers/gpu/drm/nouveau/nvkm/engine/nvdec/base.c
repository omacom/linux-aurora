/*
 * Copyright (c) 2017, NVIDIA CORPORATION. All rights reserved.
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
 * THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING
 * FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER
 * DEALINGS IN THE SOFTWARE.
 */
#include "priv.h"
#include <core/firmware.h>
#include <core/gpuobj.h>
#include <core/object.h>

static void *
nvkm_nvdec_dtor(struct nvkm_engine *engine)
{
	struct nvkm_nvdec *nvdec = nvkm_nvdec(engine);
	nvkm_falcon_dtor(&nvdec->falcon);
	return nvdec;
}

static int
nvkm_nvdec_init(struct nvkm_engine *engine)
{
	struct nvkm_nvdec *nvdec = nvkm_nvdec(engine);

	if (nvdec->func->init)
		return nvdec->func->init(nvdec);
	return 0;
}

static int
nvkm_nvdec_fini(struct nvkm_engine *engine, enum nvkm_suspend_state suspend)
{
	struct nvkm_nvdec *nvdec = nvkm_nvdec(engine);

	if (nvdec->func->fini)
		nvdec->func->fini(nvdec);
	return 0;
}

static int
nvkm_nvdec_oclass_get(struct nvkm_oclass *oclass, int index)
{
	struct nvkm_nvdec *nvdec = nvkm_nvdec(oclass->engine);
	int c = 0;

	while (nvdec->func->sclass[c].oclass) {
		if (c == index) {
			oclass->base = nvdec->func->sclass[c];
			return index;
		}
		c++;
	}

	return c;
}

/* Same size as FLCN_CTX_ENG_BUFFER_SIZE_HW in open-gpu-kernel-modules. */
#define NVKM_NVDEC_CTX_SIZE 0x1000

static int
nvkm_nvdec_cclass_bind(struct nvkm_object *object, struct nvkm_gpuobj *parent,
		       int align, struct nvkm_gpuobj **pgpuobj)
{
	return nvkm_gpuobj_new(object->engine->subdev.device, NVKM_NVDEC_CTX_SIZE,
			       align, true, parent, pgpuobj);
}

static const struct nvkm_object_func
nvkm_nvdec_cclass = {
	.bind = nvkm_nvdec_cclass_bind,
};

static const struct nvkm_engine_func
nvkm_nvdec = {
	.dtor = nvkm_nvdec_dtor,
	.init = nvkm_nvdec_init,
	.fini = nvkm_nvdec_fini,
	.fifo.sclass = nvkm_nvdec_oclass_get,
	.cclass = &nvkm_nvdec_cclass,
};

int
nvkm_nvdec_new_(const struct nvkm_nvdec_fwif *fwif, struct nvkm_device *device,
		enum nvkm_subdev_type type, int inst, u32 addr, struct nvkm_nvdec **pnvdec)
{
	struct nvkm_nvdec *nvdec;
	int ret;

	if (!(nvdec = *pnvdec = kzalloc_obj(*nvdec)))
		return -ENOMEM;

	ret = nvkm_engine_ctor(&nvkm_nvdec, device, type, inst, true,
			       &nvdec->engine);
	if (ret)
		return ret;

	fwif = nvkm_firmware_load(&nvdec->engine.subdev, fwif, "Nvdec", nvdec);
	if (IS_ERR(fwif))
		return -ENODEV;

	nvdec->func = fwif->func;

	return nvkm_falcon_ctor(nvdec->func->flcn, &nvdec->engine.subdev,
				nvdec->engine.subdev.name, addr, &nvdec->falcon);
}
