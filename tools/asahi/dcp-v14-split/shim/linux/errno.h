/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/* glibc's <errno.h> includes <linux/errno.h>: resolve to the UAPI values. */
#ifndef _SHIM_LINUX_ERRNO_H
#define _SHIM_LINUX_ERRNO_H
#include <asm/errno.h>
#endif
