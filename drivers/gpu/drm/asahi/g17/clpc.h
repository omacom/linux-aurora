/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef _ASAHI_G17_CLPC_H
#define _ASAHI_G17_CLPC_H
struct device;
struct apple_clpc_gpu;
int asahi_clpc_gpu_get(void *dev, struct apple_clpc_gpu **out);
void asahi_clpc_gpu_set_active(struct apple_clpc_gpu *gpu, bool active);
void asahi_clpc_gpu_set_busy(struct apple_clpc_gpu *gpu, unsigned int permille);
void asahi_clpc_gpu_clear_busy(struct apple_clpc_gpu *gpu);
void asahi_clpc_gpu_set_power_mw(struct apple_clpc_gpu *gpu, unsigned int power_mw);
unsigned int asahi_clpc_gpu_power_cap(struct apple_clpc_gpu *gpu);
unsigned int asahi_clpc_gpu_power_cap_level(struct apple_clpc_gpu *gpu,
					    unsigned int *max_level);
bool asahi_clpc_gpu_low_power(struct apple_clpc_gpu *gpu);
void asahi_clpc_gpu_put(struct apple_clpc_gpu *gpu);
#endif
