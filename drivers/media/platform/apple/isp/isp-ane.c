// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * The ANE peer endpoint. The ISP firmware runs MLVNR, its ML noise
 * reduction, on the Neural Engine itself: macOS powers the ANE when the ISP
 * firmware starts, gives the ANE firmware the ISP's two message rings and
 * the ISP's doorbell, then gives the ISP firmware the same rings and the
 * ANE's doorbell (CISP_CMD_IPC_ENDPOINT_SET2). The ANE firmware then asks
 * for the ISP's surfaces by the IDs the ISP firmware got for them at
 * SHAREDMALLOC. Without the endpoint, MLVNR is never configured.
 */
#include <linux/err.h>
#include <linux/firmware.h>
#include <linux/highmem.h>
#include <linux/of.h>
#include <linux/sizes.h>
#include <linux/soc/apple/ane.h>

#include "isp-ane.h"
#include "isp-cmd.h"
#include "isp-iommu.h"

/* Each ring, as macOS allocates them. */
#define ISP_ANE_RING_SIZE SZ_16K

/*
 * The networks the ANE firmware loads for the ISP before the endpoint. macOS
 * keeps one file per board (/System/Library/Isp/afpp/<board>/ispane.afpp,
 * read by the camera daemon at boot); here it is apple/ispane-<board>.afpp,
 * taken from the Mac's own install like the setfiles, with the board from
 * the root compatible ("apple,j616s"). Without it the ANE firmware asserts
 * on the endpoint, so the ISP runs without one.
 */
static void isp_ane_networks_name(char *name, size_t size)
{
	const char *model = NULL, *board;

	of_property_read_string_index(of_root, "compatible", 0, &model);
	board = model ? strchr(model, ',') : NULL;
	snprintf(name, size, "apple/ispane-%s.afpp", board ? board + 1 : model ?: "unknown");
}

/* A live surface the firmware has, by ID; caller holds gc_lock. */
static struct isp_surf *isp_ane_find(struct apple_isp *isp, struct list_head *list, u32 id)
{
	struct isp_surf *surf;

	if (!id)
		return NULL;

	list_for_each_entry(surf, list, head)
		if (surf->id == id)
			return surf;
	return NULL;
}

/*
 * The ANE maps the surface until put_surface: the reference keeps it from
 * being freed with the stream's released surfaces (isp_free_released_surfaces()).
 */
static int isp_ane_get_surface(void *ctx, u32 id, struct sg_table **sgt, size_t *size)
{
	struct apple_isp *isp = ctx;
	struct isp_surf *surf;

	guard(mutex)(&isp->gc_lock);
	/*
	 * The map request comes asynchronously: a stream that stopped meanwhile
	 * released the surface, which is not freed while the reference holds it.
	 */
	surf = isp_ane_find(isp, &isp->gc, id) ?: isp_ane_find(isp, &isp->gc_released, id);
	if (!surf)
		return -ENOENT;
	refcount_inc(&surf->refcount);
	*sgt = &surf->sgt;
	*size = surf->size;
	return 0;
}

static void isp_ane_put_surface(void *ctx, u32 id)
{
	struct apple_isp *isp = ctx;
	struct isp_surf *surf;

	guard(mutex)(&isp->gc_lock);
	surf = isp_ane_find(isp, &isp->gc, id) ?: isp_ane_find(isp, &isp->gc_released, id);
	if (!surf || refcount_read(&surf->refcount) <= 1) {
		dev_warn_ratelimited(isp->dev,
				     "ANE put_surface for unmapped surface id %u\n",
				     id);
		return;
	}
	refcount_dec(&surf->refcount);
}

static const struct apple_ane_peer_ops isp_ane_ops = {
	.get_surface = isp_ane_get_surface,
	.put_surface = isp_ane_put_surface,
};

static void isp_ane_free_networks(struct apple_isp *isp)
{
	if (!isp->ane_net_pages)
		return;
	sg_free_table(&isp->ane_net_sgt);
	for (unsigned int i = 0; i < isp->ane_net_npages; i++)
		if (isp->ane_net_pages[i])
			__free_page(isp->ane_net_pages[i]);
	kvfree(isp->ane_net_pages);
	isp->ane_net_pages = NULL;
	isp->ane_net_npages = 0;
}

/*
 * Read the networks once, into whole pages the ANE maps: they stay for the
 * driver's lifetime, as macOS keeps them from boot.
 */
static int isp_ane_read_networks(struct apple_isp *isp)
{
	const struct firmware *fw;
	char name[64];
	unsigned int n;
	int err;

	if (isp->ane_net_pages)
		return 0;
	/* Looked for at each firmware start: it may be installed later. */
	isp_ane_networks_name(name, sizeof(name));
	err = firmware_request_nowarn(&fw, name, isp->dev);
	if (err) {
		if (!isp->ane_net_missing)
			dev_info(isp->dev, "no %s (%d): no ANE endpoint, no MLVNR\n",
				 name, err);
		isp->ane_net_missing = true;
		return err;
	}
	err = -EINVAL;
	if (!fw->size)
		goto release;
	n = DIV_ROUND_UP(ALIGN(fw->size, SZ_16K), PAGE_SIZE);
	err = -ENOMEM;
	isp->ane_net_pages = kvcalloc(n, sizeof(*isp->ane_net_pages), GFP_KERNEL);
	if (!isp->ane_net_pages)
		goto release;
	isp->ane_net_npages = n;
	for (unsigned int i = 0; i < n; i++) {
		size_t off = (size_t)i * PAGE_SIZE;

		isp->ane_net_pages[i] = alloc_page(GFP_KERNEL | __GFP_ZERO);
		if (!isp->ane_net_pages[i])
			goto release;
		if (off < fw->size)
			memcpy_to_page(isp->ane_net_pages[i], 0, fw->data + off,
				       min_t(size_t, PAGE_SIZE, fw->size - off));
	}
	err = sg_alloc_table_from_pages(&isp->ane_net_sgt, isp->ane_net_pages, n, 0,
					(size_t)n * PAGE_SIZE, GFP_KERNEL);
	if (err)
		goto release;
	isp->ane_net_size = fw->size;
	release_firmware(fw);
	return 0;
release:
	release_firmware(fw);
	isp_ane_free_networks(isp);
	return err;
}

static void isp_ane_free_rings(struct apple_isp *isp)
{
	for (unsigned int i = 0; i < ARRAY_SIZE(isp->ane_rings); i++) {
		if (isp->ane_rings[i])
			isp_free_surface(isp, isp->ane_rings[i]);
		isp->ane_rings[i] = NULL;
	}
}

/*
 * After START, before the first channel command, as macOS does. Without the
 * ANE (not described, disabled or not up yet) the firmware runs without
 * MLVNR, as it always has.
 */
void isp_ane_attach(struct apple_isp *isp)
{
	struct apple_ane_peer peer;
	phys_addr_t doorbell;
	u32 value;
	int err;

	if (!isp->hw->peer_doorbell || isp->ane_failed)
		return;
	if (!isp->ane) {
		struct apple_ane *ane = apple_ane_get(isp->dev);

		if (IS_ERR_OR_NULL(ane)) {
			if (ane)
				dev_info(isp->dev, "ANE not up yet: no MLVNR this time\n");
			else
				dev_warn_once(isp->dev,
					      "DT missing apple,ane; ANE-accelerated MLVNR disabled\n");
			return;
		}
		WRITE_ONCE(isp->ane, ane);
	}
	if (isp_ane_read_networks(isp))
		return;

	for (unsigned int i = 0; i < ARRAY_SIZE(isp->ane_rings); i++) {
		isp->ane_rings[i] = isp_alloc_surface(isp, ISP_ANE_RING_SIZE);
		if (!isp->ane_rings[i]) {
			isp_ane_free_rings(isp);
			return;
		}
	}
	peer = (struct apple_ane_peer) {
		.ops = &isp_ane_ops,
		.ctx = isp,
		/* The ANE writes the ring the ISP reads. */
		.tx = &isp->ane_rings[0]->sgt,
		.rx = &isp->ane_rings[1]->sgt,
		.ring_size = ISP_ANE_RING_SIZE,
		.doorbell = isp->hw->peer_doorbell,
		.doorbell_value = isp->hw->peer_doorbell_value,
		.networks = &isp->ane_net_sgt,
		.networks_size = isp->ane_net_size,
	};
	err = apple_ane_peer_attach(isp->ane, &peer, &doorbell, &value);
	if (err) {
		dev_warn(isp->dev, "ANE endpoint refused: %d, no MLVNR\n", err);
		isp_ane_free_rings(isp);
		return;
	}
	isp->ane_attached = true;
	isp->ane_doorbell = doorbell;
	isp->ane_doorbell_value = value;

	err = isp_cmd_ipc_endpoint_set2(isp, true, isp->ane_rings[0]->iova,
					isp->ane_rings[1]->iova, ISP_ANE_RING_SIZE,
					doorbell, value);
	if (err) {
		dev_warn(isp->dev, "firmware refused the ANE endpoint: %d\n", err);
		/* Nothing will use it: let the engine idle now, not at the halt. */
		isp_ane_detach(isp);
		return;
	}
	isp->ane_set = true;
	isp->ane_untested = true;
	dev_info(isp->dev, "ANE endpoint set\n");
}

/*
 * The camera must work without MLVNR: a stream that fails to start with the
 * endpoint set (the firmware's ANE client asserting) stops the endpoint for
 * every later stream, until the driver is loaded again.
 */
void isp_ane_stream_failed(struct apple_isp *isp)
{
	/* The firmware may already have stopped, with the endpoint. */
	if (!isp->ane_untested || isp->ane_failed)
		return;
	isp->ane_failed = true;
	dev_warn(isp->dev, "stream failed with the ANE endpoint set: no ANE endpoint (MLVNR) until the driver reloads\n");
}

void isp_ane_stream_started(struct apple_isp *isp)
{
	isp->ane_untested = false;
}

/*
 * MLVNR runs only on a working endpoint. A failed one may still be set in
 * firmware that keeps running between streams: no MLVNR on it.
 */
bool isp_ane_mlvnr_usable(struct apple_isp *isp)
{
	return isp->ane_set && !isp->ane_failed;
}

/*
 * A firmware that had to be stopped by force with the endpoint set (its ANE
 * client asserted mid-stream) likewise ends the endpoint until reload.
 */
void isp_ane_firmware_failed(struct apple_isp *isp)
{
	if (!isp->ane_attached || isp->ane_failed)
		return;
	isp->ane_failed = true;
	dev_warn(isp->dev, "firmware failed with the ANE endpoint set: no ANE endpoint (MLVNR) until the driver reloads\n");
}

/* Before the firmware stops: it lets go of the endpoint first, as on macOS. */
void isp_ane_unset(struct apple_isp *isp)
{
	int err;

	if (!isp->ane_set)
		return;
	isp->ane_set = false;
	err = isp_cmd_ipc_endpoint_set2(isp, false, isp->ane_rings[0]->iova,
					isp->ane_rings[1]->iova, ISP_ANE_RING_SIZE,
					isp->ane_doorbell, isp->ane_doorbell_value);
	if (err)
		dev_warn(isp->dev, "firmware did not unset the ANE endpoint: %d\n", err);
}

/*
 * With the coprocessor stopped but still powered, before its surfaces are
 * freed: the ANE unsets the endpoint and unmaps every surface it had, then
 * the rings go.
 */
void isp_ane_detach(struct apple_isp *isp)
{
	isp->ane_set = false;
	if (isp->ane_attached)
		apple_ane_peer_detach(isp->ane);
	isp->ane_attached = false;
	isp_ane_free_rings(isp);
}

/* At remove, after the last firmware stop. */
void isp_ane_put(struct apple_isp *isp)
{
	apple_ane_put(isp->ane);
	WRITE_ONCE(isp->ane, NULL);
	isp_ane_free_networks(isp);
}

#if IS_ENABLED(CONFIG_VIDEO_APPLE_ISP_KUNIT_TEST)
#include "isp-ane-test.c"
#endif
