/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef _LINUX_SOC_APPLE_ANE_H
#define _LINUX_SOC_APPLE_ANE_H

#include <linux/device.h>
#include <linux/errno.h>
#include <linux/scatterlist.h>
#include <linux/types.h>

/*
 * A coprocessor whose firmware runs networks on the Neural Engine itself
 * (the ISP's MLVNR). Both firmwares exchange messages on two rings the peer
 * owns: the engine writes tx and the peer reads it, the peer writes rx. Each
 * side rings the other's doorbell. The engine's firmware names the peer's
 * surfaces by the IDs the peer's firmware got for them; get_surface returns
 * the pages, which stay valid until put_surface or detach.
 */
struct apple_ane_peer_ops {
	int (*get_surface)(void *ctx, u32 id, struct sg_table **sgt, size_t *size);
	void (*put_surface)(void *ctx, u32 id);
};

struct apple_ane_peer {
	const struct apple_ane_peer_ops *ops;
	void *ctx;
	struct sg_table *tx;
	struct sg_table *rx;
	size_t ring_size;
	/* The peer's doorbell (physical) and the value that rings it. */
	phys_addr_t doorbell;
	u32 doorbell_value;
	/*
	 * The peer's networks file (the ISP's AFPP), loaded into the engine's
	 * firmware before the endpoint: networks_size bytes at the start of
	 * networks, which covers whole 16 KiB pages. NULL for none.
	 */
	struct sg_table *networks;
	size_t networks_size;
};

struct apple_ane;

#if IS_REACHABLE(CONFIG_DRM_ACCEL_ANE)
/*
 * The Neural Engine of the "apple,ane" phandle of dev, once its firmware
 * serves requests: NULL without the phandle or with the engine disabled,
 * -EAGAIN while it is not up yet.
 */
struct apple_ane *apple_ane_get(struct device *dev);
void apple_ane_put(struct apple_ane *ane);
/*
 * Keep the engine up and give its firmware the peer's endpoint. Returns the
 * engine's doorbell and value for the peer's firmware.
 */
int apple_ane_peer_attach(struct apple_ane *ane, const struct apple_ane_peer *peer,
			  phys_addr_t *doorbell, u32 *doorbell_value);
/* Unset the endpoint, unmap every peer surface and let the engine idle. */
void apple_ane_peer_detach(struct apple_ane *ane);
#else
static inline struct apple_ane *apple_ane_get(struct device *dev)
{
	return NULL;
}

static inline void apple_ane_put(struct apple_ane *ane) {}

static inline int apple_ane_peer_attach(struct apple_ane *ane,
					const struct apple_ane_peer *peer,
					phys_addr_t *doorbell, u32 *doorbell_value)
{
	return -ENODEV;
}

static inline void apple_ane_peer_detach(struct apple_ane *ane) {}
#endif
#endif
