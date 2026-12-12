/*
 * Copyright 2015 Red Hat Inc.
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

#include <linux/delay.h>

static void
gp100_pci_msi_rearm(struct nvkm_pci *pci)
{
	nvkm_pci_wr32(pci, 0x0704, 0x00000000);
}

static int
gp100_pcie_version_supported(struct nvkm_pci *pci)
{
	u32 val = nvkm_rd32(pci->subdev.device, 0x8c1c0);

	if ((val & 0x00000004) || (val & 0x00030000) >= 0x00020000)
		return 2;
	return 1;
}

static int
gp100_pcie_init(struct nvkm_pci *pci)
{
	int ret = gk104_pcie_init(pci);

	if (!ret && pci->pcie.speed == -1) {
		pci->pcie.speed = NVKM_PCIE_SPEED_8_0;
		pci->pcie.width = 0;
	}
	return ret;
}

static int
gp100_pcie_set_link(struct nvkm_pci *pci, enum nvkm_pcie_speed speed, u8 width)
{
	struct nvkm_device *device = pci->subdev.device;
	enum nvkm_pcie_speed before = g84_pcie_cur_speed(pci);
	enum nvkm_pcie_speed after;
	int ret, i;

	ret = gk104_pcie_set_link(pci, speed, width);
	if (ret)
		return ret;

	for (i = 0; i < 100; i++) {
		if (!(nvkm_rd32(device, 0x8c040) & 0x00000011))
			break;
		usleep_range(500, 1000);
	}

	after = g84_pcie_cur_speed(pci);
	nvkm_info(&pci->subdev, "pcie: link speed %s -> %s\n",
		  before == NVKM_PCIE_SPEED_8_0 ? "8.0GT/s" :
		  before == NVKM_PCIE_SPEED_5_0 ? "5.0GT/s" : "2.5GT/s",
		  after == NVKM_PCIE_SPEED_8_0 ? "8.0GT/s" :
		  after == NVKM_PCIE_SPEED_5_0 ? "5.0GT/s" : "2.5GT/s");
	return 0;
}

static const struct nvkm_pci_func
gp100_pascal_pci_func = {
	.cfg = { .addr = 0x088000, .size = 0x1000 },

	.init = g84_pci_init,
	.msi_rearm = gp100_pci_msi_rearm,

	.pcie.init = gp100_pcie_init,
	.pcie.set_link = gp100_pcie_set_link,

	.pcie.max_speed = gk104_pcie_max_speed,
	.pcie.cur_speed = g84_pcie_cur_speed,

	.pcie.set_version = gf100_pcie_set_version,
	.pcie.version = gf100_pcie_version,
	.pcie.version_supported = gp100_pcie_version_supported,
};

static const struct nvkm_pci_func
gp100_pci_func = {
	.cfg = { .addr = 0x088000, .size = 0x1000 },
	.msi_rearm = gp100_pci_msi_rearm,
};

int
gp100_pci_new(struct nvkm_device *device, enum nvkm_subdev_type type, int inst,
	      struct nvkm_pci **ppci)
{
	const struct nvkm_pci_func *func =
		(device->chipset >= 0x130 && device->chipset < 0x140) ?
		&gp100_pascal_pci_func : &gp100_pci_func;

	return nvkm_pci_new_(func, device, type, inst, ppci);
}
