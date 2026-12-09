/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#include <linux/kernel.h>
#ifndef WARN_ON
#define WARN_ON(x) (!!(x))
#endif
#ifndef BUILD_BUG_ON
#define BUILD_BUG_ON(x) _Static_assert(!(x), #x)
#endif
