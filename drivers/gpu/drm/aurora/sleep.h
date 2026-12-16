/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef DRM_AURORA_SLEEP_H
#define DRM_AURORA_SLEEP_H

#include <linux/types.h>

struct apple_rtkit;
struct apple_mbox;

#define AURORA_SLEEP_F_CLASSIC			BIT(0)
#define AURORA_SLEEP_F_DUAL_ASC			BIT(1)
#define AURORA_SLEEP_F_FABRIC_BRIDGE		BIT(2)
#define AURORA_SLEEP_F_COMMIT_RAISES		BIT(3)
#define AURORA_SLEEP_F_STRICT_RAISE_POLL	BIT(4)
#define AURORA_SLEEP_F_BUSY_TOLERANT_LOWER	BIT(5)

struct aurora_sleep_peer {
	struct apple_rtkit *rtk;
	struct apple_mbox *mbox;
};

struct aurora_clpc_ctx;
struct device;

typedef ssize_t (*aurora_stage_a_show_fn)(void *ctx, char *buf, size_t cap);
typedef int (*aurora_stage_a_store_fn)(void *ctx, const char *buf, size_t len);

void aurora_shim_work_flush(void *work_ctx);
void aurora_shim_work_enable(void *work_ctx);
int aurora_shim_sleep_pd_init(struct device *dev);
int aurora_shim_sleep_pd_suspend_noirq_hold(struct device *dev, bool hold_firmware);
int aurora_shim_sleep_pd_resume_noirq_release(struct device *dev);
bool aurora_shim_pm_suspend_via_firmware(void);
bool aurora_shim_pm_resume_via_firmware(void);
bool aurora_shim_pm_dark_wake(void);
u64 aurora_shim_sleep_resume_count(void);
int aurora_shim_g16_tvm_enable(struct device *dev);
int aurora_shim_g16_hold_for_snapshot(struct device *dev);
int aurora_shim_sleep_power_lower(struct device *dev, u32 flags);
int aurora_shim_sleep_power_raise(struct device *dev, u32 saved, u32 flags);
int aurora_shim_sleep_power_auto_on(struct device *dev, u32 saved);
int aurora_shim_rtkit_sleep_return(struct apple_rtkit *rtk, void __iomem *cpu);
bool aurora_shim_stage_a_supported(struct device *dev, u32 flags,
				   const struct aurora_sleep_peer *peers);
void aurora_shim_clpc_quiesce(struct aurora_clpc_ctx *ctx);
void aurora_shim_stage_a_sysfs_unregister(struct device *dev);
int aurora_shim_sleep_pmp_restore(struct device *dev, bool required);
void *aurora_shim_sleep_commit_prepare(struct device *dev, u32 flags,
				       const struct aurora_sleep_peer *peers,
				       void __iomem *bridge, void __iomem *gating);
void *aurora_shim_sleep_stop_now(struct device *dev, u32 flags,
				 const struct aurora_sleep_peer *peers);
bool aurora_shim_sleep_commit_finish(void *ptr, u32 *saved, bool *ok_out);
int aurora_shim_rtkit_prepare_restart(struct apple_rtkit *rtk, void __iomem *cpu);
u64 aurora_shim_readq(const void __iomem *ptr);
void aurora_shim_writeq(u64 val, void __iomem *ptr);
int aurora_shim_stage_a_sysfs_register(struct device *dev, void *ctx,
				       aurora_stage_a_show_fn show,
				       aurora_stage_a_store_fn store);

#endif /* DRM_AURORA_SLEEP_H */
