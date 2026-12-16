/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef ASAHI_G17_SLEEP_H
#define ASAHI_G17_SLEEP_H
#include <linux/types.h>

struct apple_mbox;
struct apple_rtkit;
struct asahi_g17_commit;
struct device;
struct resource;

int asahi_g17_boot_l2(struct resource *res);

int asahi_g17_pmp_request(struct device *dev, bool enable);
struct asahi_g17_commit *asahi_g17_commit_prepare(struct device *dev,
						  struct apple_rtkit *primary_rtk,
						  struct apple_mbox *primary_mbox,
						  struct apple_rtkit *secondary_rtk,
						  struct apple_mbox *secondary_mbox, bool bridge);
struct asahi_g17_commit *asahi_g16_commit_prepare(struct device *dev, struct apple_rtkit *rtk);
struct asahi_g17_commit *asahi_g16_commit_prepare_ex(struct device *dev, struct apple_rtkit *rtk,
						     bool quiet, u64 sram_offset,
						     size_t save_len, size_t restore_len);
struct asahi_g17_commit *asahi_g16_stop_now(struct device *dev, struct apple_rtkit *rtk,
					    u64 sram_offset, size_t save_len, size_t restore_len);
int asahi_g16_sram_restore(void);
void asahi_g16_fabric_capture(struct device *dev);
bool asahi_g17_commit_finish(struct asahi_g17_commit *c, u32 *saved);
bool asahi_g17_commit_required(void);
bool asahi_g17_commit_stops_firmware(void);
int asahi_g17_power_auto_off(struct device *dev, u32 *saved);
int asahi_g17_power_lower(struct device *dev);
bool asahi_g17_power_off_after_stop(struct device *dev);
int asahi_g17_power_for_probe(struct device *dev);
int asahi_g17_power_raise(struct device *dev, u32 saved);
int asahi_g17_power_auto_on(struct device *dev, u32 saved);
int asahi_g16_register_pm_notify(struct device *dev,
				 void (*post_suspend)(struct device *dev));
#endif
