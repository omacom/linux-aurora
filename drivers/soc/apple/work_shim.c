// SPDX-License-Identifier: GPL-2.0-only OR MIT
#include <linux/build_bug.h>
#include <linux/stddef.h>
#include <linux/workqueue.h>

#include "shim.h"

bool sep_cancel_work_sync(void *work)
{
	return disable_work_sync(work);
}

bool sep_cancel_delayed_work_sync(void *work)
{
	BUILD_BUG_ON(offsetof(struct delayed_work, work) != 0);
	return disable_delayed_work_sync(work);
}
