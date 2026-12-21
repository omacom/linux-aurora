/* SPDX-License-Identifier: MIT */
#ifndef __NVKM_PMU_H__
#define __NVKM_PMU_H__
#include <core/subdev.h>
#include <core/falcon.h>

struct nvkm_pmu_fan {
	int (*control)(struct nvkm_pmu *pmu, bool mode, long value);
	void (*stop)(struct nvkm_pmu_fan *fan);
	unsigned long sampled;
	u32 rpm;
	u8 duty; /* measured percent */
	u8 spin_temp; /* first whole degree requiring tach feedback */
	u8 pivot_temp; /* VBIOS policy pivot degree; zero RPM never tolerated here */
	bool spin_required;
	bool spin_stalled;
	bool running;
	bool manual;
	bool fault;
};

static inline bool
nvkm_pmu_fan_stale(struct nvkm_pmu_fan *fan)
{
	return !READ_ONCE(fan->running) || READ_ONCE(fan->fault) ||
	       time_after(jiffies, READ_ONCE(fan->sampled) + HZ);
}

struct nvkm_pmu {
	const struct nvkm_pmu_func *func;
	struct nvkm_subdev subdev;
	struct nvkm_falcon falcon;
	struct nvkm_pmu_fan *fan;

	struct nvkm_falcon_qmgr *qmgr;
	struct nvkm_falcon_cmdq *hpq;
	struct nvkm_falcon_cmdq *lpq;
	struct nvkm_falcon_msgq *msgq;
	bool initmsg_received;

	struct completion wpr_ready;

	struct {
		struct mutex mutex;
		u32 base;
		u32 size;
	} send;

	struct {
		u32 base;
		u32 size;

		struct work_struct work;
		wait_queue_head_t wait;
		u32 process;
		u32 message;
		u32 data[2];
	} recv;
};

int nvkm_pmu_send(struct nvkm_pmu *, u32 reply[2], u32 process,
		  u32 message, u32 data0, u32 data1);
void nvkm_pmu_pgob(struct nvkm_pmu *, bool enable);
bool nvkm_pmu_fan_controlled(struct nvkm_device *);
bool nvkm_pmu_has_ls_fw(struct nvkm_pmu *pmu);
bool nvkm_pmu_ls_ready(struct nvkm_pmu *pmu);
int nvkm_pmu_rpc(struct nvkm_pmu *pmu, u8 unit_id, void *rpc, u16 rpc_size);
int nvkm_pmu_write_cbc_base(struct nvkm_pmu *pmu, u32 cbc_base);
int nvkm_pmu_power_mw(struct nvkm_pmu *pmu, u32 *mw);
bool nvkm_pmu_nafll_ready(struct nvkm_pmu *pmu);
u32 nvkm_pmu_nafll_snap_khz(struct nvkm_pmu *pmu, u32 target_khz);
u32 nvkm_pmu_nafll_step_khz(struct nvkm_pmu *pmu);
int nvkm_pmu_nafll_set_khz(struct nvkm_pmu *pmu, u32 gpc2_khz);

int gt215_pmu_new(struct nvkm_device *, enum nvkm_subdev_type, int inst, struct nvkm_pmu **);
int gf100_pmu_new(struct nvkm_device *, enum nvkm_subdev_type, int inst, struct nvkm_pmu **);
int gf119_pmu_new(struct nvkm_device *, enum nvkm_subdev_type, int inst, struct nvkm_pmu **);
int gk104_pmu_new(struct nvkm_device *, enum nvkm_subdev_type, int inst, struct nvkm_pmu **);
int gk110_pmu_new(struct nvkm_device *, enum nvkm_subdev_type, int inst, struct nvkm_pmu **);
int gk208_pmu_new(struct nvkm_device *, enum nvkm_subdev_type, int inst, struct nvkm_pmu **);
int gk20a_pmu_new(struct nvkm_device *, enum nvkm_subdev_type, int inst, struct nvkm_pmu **);
int gm107_pmu_new(struct nvkm_device *, enum nvkm_subdev_type, int inst, struct nvkm_pmu **);
int gm200_pmu_new(struct nvkm_device *, enum nvkm_subdev_type, int inst, struct nvkm_pmu **);
int gm20b_pmu_new(struct nvkm_device *, enum nvkm_subdev_type, int inst, struct nvkm_pmu **);
int gp102_pmu_new(struct nvkm_device *, enum nvkm_subdev_type, int inst, struct nvkm_pmu **);
int gp10b_pmu_new(struct nvkm_device *, enum nvkm_subdev_type, int inst, struct nvkm_pmu **);

/* interface to MEMX process running on PMU */
struct nvkm_memx;
int  nvkm_memx_init(struct nvkm_pmu *, struct nvkm_memx **);
int  nvkm_memx_fini(struct nvkm_memx **, bool exec);
void nvkm_memx_wr32(struct nvkm_memx *, u32 addr, u32 data);
void nvkm_memx_wait(struct nvkm_memx *, u32 addr, u32 mask, u32 data, u32 nsec);
void nvkm_memx_nsec(struct nvkm_memx *, u32 nsec);
void nvkm_memx_wait_vblank(struct nvkm_memx *);
void nvkm_memx_train(struct nvkm_memx *);
int  nvkm_memx_train_result(struct nvkm_pmu *, u32 *, int);
void nvkm_memx_block(struct nvkm_memx *);
void nvkm_memx_unblock(struct nvkm_memx *);
#endif
