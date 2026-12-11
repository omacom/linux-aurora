/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _LINUX_BLK_BDEV_POLL_H
#define _LINUX_BLK_BDEV_POLL_H

#include <linux/ktime.h>
#include <linux/types.h>

struct block_device;
struct module;
struct task_struct;

struct blk_dm_poller_ops {
	struct module *owner;
	bool (*can_poll)(struct block_device *bdev);
	int (*poll_once)(struct block_device *bdev);
	void (*poll_wait)(struct block_device *bdev,
			  struct task_struct *const *waiter,
			  ktime_t deadline);
};

void blk_register_dm_poller(const struct blk_dm_poller_ops *ops);
void blk_unregister_dm_poller(const struct blk_dm_poller_ops *ops);
bool blk_bdev_can_poll_direct(struct block_device *bdev);
int blk_bdev_poll_once(struct block_device *bdev);
void blk_bdev_poll_wait(struct block_device *bdev,
			struct task_struct *const *waiter,
			ktime_t deadline);

#endif
