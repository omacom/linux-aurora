// SPDX-License-Identifier: GPL-2.0-only OR MIT
#include <linux/soc/apple/clpc.h>
#include "clpc.h"

int asahi_clpc_gpu_get(void *dev, struct apple_clpc_gpu **out)
{
	return apple_clpc_gpu_get(dev, out);
}
void asahi_clpc_gpu_set_active(struct apple_clpc_gpu *gpu, bool active)
{
	apple_clpc_gpu_set_active(gpu, active);
}

void asahi_clpc_gpu_set_busy(struct apple_clpc_gpu *gpu, unsigned int permille)
{
	apple_clpc_gpu_set_busy(gpu, permille);
}

void asahi_clpc_gpu_clear_busy(struct apple_clpc_gpu *gpu)
{
	apple_clpc_gpu_clear_busy(gpu);
}

void asahi_clpc_gpu_set_power_mw(struct apple_clpc_gpu *gpu, unsigned int power_mw)
{
	apple_clpc_gpu_set_power_mw(gpu, power_mw);
}

unsigned int asahi_clpc_gpu_power_cap(struct apple_clpc_gpu *gpu)
{
	return apple_clpc_gpu_power_cap(gpu);
}

unsigned int asahi_clpc_gpu_power_cap_level(struct apple_clpc_gpu *gpu,
					    unsigned int *max_level)
{
	return apple_clpc_gpu_power_cap_level(gpu, max_level);
}

bool asahi_clpc_gpu_low_power(struct apple_clpc_gpu *gpu)
{
	return apple_clpc_gpu_low_power(gpu);
}

void asahi_clpc_gpu_put(struct apple_clpc_gpu *gpu)
{
	apple_clpc_gpu_put(gpu);
}
