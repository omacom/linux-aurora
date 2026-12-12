/* SPDX-License-Identifier: MIT */
#ifndef __NVBIOS_VFE_H__
#define __NVBIOS_VFE_H__

int nvbios_vfe_gpc_max_khz(struct nvkm_bios *bios, u32 uv, s32 temp_c,
			   u32 *gpc2_khz);
int nvbios_vfe_gpc_min_uv(struct nvkm_bios *bios, u32 gpc2_khz, s32 temp_c,
			  u32 min_uv, u32 max_uv, u32 *req_uv);
int nvbios_vfe_rel_max_uv(struct nvkm_bios *bios, u8 rel_idx, s32 temp_c,
			  u32 *rel_uv);
int nvbios_vfe_temp_min_c(struct nvkm_bios *bios, s32 *temp_c);

#endif
