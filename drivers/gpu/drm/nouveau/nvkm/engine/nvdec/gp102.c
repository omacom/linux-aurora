// SPDX-License-Identifier: MIT
/*
 * GP102-GP108 NVDEC as an ACR light-secure falcon.
 *
 * NVIDIA does not ship the NVDEC application ucode for these chips in
 * linux-firmware. When the user has installed it (nvidia/<chip>/nvdec/
 * {image,desc,sig}.bin, e.g. with aurora-platform's nvidia-fw-extract),
 * register it with the ACR so it is placed in WPR and the PMU ACR RTOS
 * can boot it. Without those files the engine stays the bare falcon it
 * is today.
 */
#include "priv.h"

#include <subdev/acr.h>
#include <subdev/pmu.h>

#include <nvif/class.h>

#include <nvfw/acr.h>

/*
 * The NVDEC bootloader reads its parameters from the last 0x500 bytes of the
 * signed image itself rather than an external driver-built descriptor. Leave
 * bld_write/bld_patch NULL so gp102_acr_wpr_layout() points bl_data_off at the
 * tail of the image inside the verified WPR payload.
 */
#define GP102_NVDEC_BLD_SIZE 0x500

static const struct nvkm_acr_lsf_func
gp102_nvdec_acr = {
	.flags = NVKM_ACR_LSF_LOAD_CODE_AT_0 | NVKM_ACR_LSF_DMACTL_REQ_CTX,
	.bld_size = GP102_NVDEC_BLD_SIZE,
};

static void
gp102_nvdec_fini(struct nvkm_nvdec *nvdec)
{
	struct nvkm_subdev *subdev = &nvdec->engine.subdev;
	struct nvkm_falcon *falcon = &nvdec->falcon;

	/* Also called before the first init, when the falcon has no address. */
	if (falcon->user != subdev)
		return;

	nvkm_falcon_mask(falcon, 0x048, 0x00000003, 0x00000000);
	nvkm_falcon_wr32(falcon, 0x014, 0xffffffff);
	nvkm_falcon_put(falcon, subdev);
}

static int
gp102_nvdec_init(struct nvkm_nvdec *nvdec)
{
	struct nvkm_subdev *subdev = &nvdec->engine.subdev;
	struct nvkm_falcon *falcon = &nvdec->falcon;
	u64 image;
	u32 base;
	int ret;

	/* Finds the falcon's address and takes it out of reset. */
	ret = nvkm_falcon_get(falcon, subdev);
	if (ret)
		goto fail;

	ret = nvkm_acr_bootstrap_falcons(subdev->device, BIT_ULL(NVKM_ACR_LSF_NVDEC));
	if (ret)
		goto fail;

	/*
	 * The falcon loads the rest of its image relative to its DMA base, but
	 * the ACR leaves that at the start of WPR rather than at the image.
	 */
	image = nvkm_acr_lsf_image(subdev->device, NVKM_ACR_LSF_NVDEC);
	if (!image) {
		nvkm_error(subdev, "missing NVDEC WPR image address\n");
		ret = -EIO;
		goto fail;
	}

	base = lower_32_bits(image >> 8);
	nvkm_falcon_wr32(falcon, 0x110, base);
	nvkm_falcon_wr32(falcon, 0x128, upper_32_bits(image >> 8));
	if (nvkm_falcon_rd32(falcon, 0x110) != base) {
		nvkm_error(subdev, "DMA base %08x, wanted %08x\n",
			   nvkm_falcon_rd32(falcon, 0x110), base);
		ret = -EIO;
		goto fail;
	}

	/*
	 * Match the Falcon/FBIF init state expected by the GP10x NVDEC ucode:
	 * program FALCON_RM with PMC_BOOT_0, apply SLCG/FBIF prod gating, then
	 * start the falcon and enable its host context/method interface.
	 */
	nvkm_falcon_wr32(falcon, 0x014, 0xffffffff);
	nvkm_falcon_wr32(falcon, 0x084, nvkm_rd32(subdev->device, 0x000000));
	nvkm_falcon_wr32(falcon, 0x134, 0x00020008);
	nvkm_falcon_wr32(falcon, 0x674, 0x00000000);
	nvkm_falcon_start(falcon);
	nvkm_falcon_mask(falcon, 0x048, 0x00000003, 0x00000003);
	nvkm_debug(subdev, "NVDEC LS booted\n");
	return 0;

fail:
	nvkm_error(subdev, "NVDEC LS boot failed: %d\n", ret);
	nvkm_falcon_put(falcon, subdev);
	return ret;
}

static const struct nvkm_nvdec_func
gp102_nvdec = {
	.flcn = &gm107_nvdec_flcn,
	.init = gp102_nvdec_init,
	.fini = gp102_nvdec_fini,
	.sclass = {
		{ -1, -1, NVC2B0_VIDEO_DECODER },
		{}
	},
};

static int
gp102_nvdec_load(struct nvkm_nvdec *nvdec, int ver,
		 const struct nvkm_nvdec_fwif *fwif)
{
	/*
	 * Only the PMU's LS firmware can start NVDEC without reloading the ACR,
	 * which would reset a running GR. Its firmware set also provides the
	 * SEC2 image whose dependency map accepts NVDEC.
	 */
	if (!nvkm_pmu_has_ls_fw(nvdec->engine.subdev.device->pmu))
		return -ENOENT;

	return nvkm_acr_lsfw_load_sig_image_desc_v1(&nvdec->engine.subdev,
						    &nvdec->falcon,
						    NVKM_ACR_LSF_NVDEC, "nvdec/",
						    ver, fwif->acr);
}

static const struct nvkm_nvdec_fwif
gp102_nvdec_fwif[] = {
	{  0, gp102_nvdec_load, &gp102_nvdec, &gp102_nvdec_acr },
	{ -1, gm107_nvdec_nofw, &gm107_nvdec },
	{}
};

int
gp102_nvdec_new(struct nvkm_device *device, enum nvkm_subdev_type type, int inst,
		struct nvkm_nvdec **pnvdec)
{
	return nvkm_nvdec_new_(gp102_nvdec_fwif, device, type, inst, 0, pnvdec);
}
