/* SPDX-License-Identifier: MIT */
#ifndef __NVBIOS_VFE_H__
#define __NVBIOS_VFE_H__

/* One register bit field, from the VBIOS VFIELD tables. */
struct nvbios_vfield {
	u8 id;
	u8 lo;
	u8 hi;
	u32 addr;
};

/* A VFE variable whose value is fused into the GPU. */
struct nvbios_vfe_fuse {
	u32 rmin;	/* f32 */
	u32 rmax;	/* f32 */
	struct nvbios_vfield val;
	struct nvbios_vfield ver;
	u8 expected_ver;
	bool use_default;
	bool is_signed;
	u32 def;
	u32 scale;	/* 1.0 == 0x1000 */
	s32 offset;
};

/* Maximum width of the final inverse search interval, in microvolts. */
#define NVBIOS_VFE_SEARCH_UV 6250U

int nvbios_vfe_gpc_max_khz(struct nvkm_bios *bios, u32 uv, s32 temp_c,
			   u32 *gpc2_khz);
int nvbios_vfe_gpc_min_uv(struct nvkm_bios *bios, u32 gpc2_khz, s32 temp_c,
			  u32 min_uv, u32 max_uv, u32 *req_uv);
int nvbios_vfe_rel_max_uv(struct nvkm_bios *bios, u8 rel_idx, s32 temp_c,
			  u32 *rel_uv);
int nvbios_vfe_temp_min_c(struct nvkm_bios *bios, s32 *temp_c);
int nvbios_vfe_fuse_parse(struct nvkm_bios *bios, u8 var_idx,
			  struct nvbios_vfe_fuse *fuse);
bool nvbios_vfe_fuse_valid(const struct nvbios_vfe_fuse *fuse, s32 val);
int nvbios_vfe_set_fuse_val(struct nvkm_bios *bios, u8 var_idx, s32 val);
void nvbios_vfe_clear_fuse_vals(struct nvkm_bios *bios);

#endif
