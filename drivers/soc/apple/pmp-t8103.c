// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple T8103 PMPv1 RTKit coprocessor driver
 *
 * Brings up PMP firmware on Apple T8103, supplies its shared aperture table
 * and bootloader DRAM energy-model configuration, and coordinates RTKit
 * commit-time shutdown, PMS SRAM backup/restore, and warm restart across deep
 * system sleep.
 */

#include <linux/completion.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/iommu.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/mm.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pm_domain.h>
#include <linux/property.h>
#include <linux/soc/apple/rtkit.h>
#include <linux/soc/apple/sleep.h>
#include <linux/suspend.h>
#include <linux/unaligned.h>

#define ASC_CPU_CONTROL			0x44
#define ASC_CPU_CONTROL_RUN		BIT(4)
#define ASC_CPU_STATUS			0x48
#define ASC_CPU_STATUS_STOPPED		BIT(1)
#define ASC_CPU_STATUS_IDLE		BIT(5)
#define ASC_CPU_STATUS_DOWN		(ASC_CPU_STATUS_STOPPED | ASC_CPU_STATUS_IDLE)

#define PMP_ASC_CTRL_SIZE		0x4000
#define PMP_EP				0x20
#define PMP_MSG_SHIFT			44
#define PMP_MSG_PAYLOAD_MASK		GENMASK_ULL(43, 0)

#define PMP_OPC_INIT_REQ		0x00ULL
#define PMP_OPC_INIT_SHMEM		0x10ULL
#define PMP_OPC_CAPS			0x20ULL
#define PMP_OPC_CAPS_ACK		0x200ULL
#define PMP_OPC_MAP			0x201ULL
#define PMP_OPC_MAP_ACK			0x202ULL
#define PMP_OPC_READY			0x203ULL
#define PMP_OPC_EVENT			0x110ULL
#define PMP_OPC_QUERY_TX		0x208ULL
#define PMP_OPC_QUERY_RX		0x209ULL

#define PMP_SHARED_SIZE			0x10000
#define PMP_DRAM_CFG_OFF		0x2000
#define PMP_DRAM_CFG_MAX		0x2000
#define PMP_APERTURE_OFF		0xe000
#define PMP_APERTURE_SLOTS		41
#define PMP_DT_APERTURE_BASE		3

#define PMP_SRAM_SIZE			0x80000U
/* RTKit firmware header word holding the SRAM offset of the __DATA segment. */
#define PMP_SRAM_HDR_DATA_START		0x234U
#define PMP_SRAM_DATA_PAGE_MASK		0xfffU

#define PMP_BOOT_TIMEOUT_MS		2000
#define PMP_QUERY_TIMEOUT_MS		1000
#define PMP_SLEEP_IDLE_US		50000

struct t8103_pmp_aperture {
	u8 slot;
	u64 iova;
};

/*
 * Mapping from DT reg[3..36] to PMPv1 DART IOVA and descriptor slot index.
 * Slots without an aperture remain zero in the 41-entry shared descriptor
 * table expected by the T8103 PMP firmware.
 */
static const struct t8103_pmp_aperture t8103_pmp_apertures[] = {
	{  0, 0xc0000000ULL },
	{  1, 0xc0004000ULL },
	{  2, 0xc0008000ULL },
	{  3, 0xc000c000ULL },
	{  4, 0xc0010000ULL },
	{  5, 0xc0014000ULL },
	{  6, 0xc0018000ULL },
	{  7, 0xc001c000ULL },
	{  8, 0xc0020000ULL },
	{ 14, 0xc1000000ULL },
	{ 15, 0xc2000000ULL },
	{ 16, 0xc2004000ULL },
	{ 17, 0xc2008000ULL },
	{ 18, 0xc200c000ULL },
	{ 19, 0xc2010000ULL },
	{ 20, 0xc2070000ULL },
	{ 21, 0xc3000000ULL },
	{ 22, 0xc3004000ULL },
	{ 23, 0xc3008000ULL },
	{ 24, 0xc300c000ULL },
	{ 25, 0xc3010000ULL },
	{ 26, 0xc3070000ULL },
	{ 27, 0xc4000000ULL },
	{ 28, 0xc4014000ULL },
	{ 29, 0xc4044000ULL },
	{ 30, 0xc5000000ULL },
	{ 32, 0xc0024000ULL },
	{ 34, 0xc6000000ULL },
	{ 35, 0xc1004000ULL },
	{ 36, 0xc3074000ULL },
	{ 37, 0xc307c000ULL },
	{ 38, 0xc3084000ULL },
	{ 39, 0xc2074000ULL },
	{ 40, 0xc1008000ULL },
};

struct t8103_pmp {
	struct device *dev;
	void __iomem *asc;
	void __iomem *sram;
	struct apple_rtkit *rtk;
	struct iommu_domain *domain;
	void *shared;
	dma_addr_t shared_dma;
	size_t mapped_sizes[ARRAY_SIZE(t8103_pmp_apertures)];
	unsigned int mapped_count;

	struct dev_pm_domain_list *domains;
	struct notifier_block sram_notifier;
	u32 *sram_buf;
	u32 sram_off;
	unsigned int sram_words;
	bool hold_sram;
	bool sram_saved;

	struct completion ready;
	struct completion reply;
	u64 expected;
	int error;

	bool sleep_registered;
	bool rx_held;
};

static int t8103_pmp_send_init(struct t8103_pmp *p, u64 message)
{
	int ret = apple_rtkit_send_message(p->rtk, PMP_EP, message, NULL, false);

	if (ret) {
		WRITE_ONCE(p->error, ret);
		complete(&p->ready);
		complete(&p->reply);
	}
	return ret;
}

static void t8103_pmp_recv(void *cookie, u8 ep, u64 message)
{
	struct t8103_pmp *p = cookie;
	u64 opc = message >> PMP_MSG_SHIFT;
	/* Pair with t8103_pmp_awake_queries() publishing the expected reply. */
	u64 expected = smp_load_acquire(&p->expected);

	if (ep != PMP_EP)
		return;

	if (expected && message == expected) {
		WRITE_ONCE(p->expected, 0);
		complete(&p->reply);
		return;
	}

	switch (opc) {
	case PMP_OPC_INIT_REQ:
		/* Make shared memory descriptors visible before handing over the IOVA. */
		dma_wmb();
		t8103_pmp_send_init(p, (PMP_OPC_INIT_SHMEM << PMP_MSG_SHIFT) |
					p->shared_dma);
		break;
	case PMP_OPC_CAPS:
		t8103_pmp_send_init(p, (PMP_OPC_CAPS_ACK << PMP_MSG_SHIFT) |
					0x10003ULL);
		break;
	case PMP_OPC_MAP:
		t8103_pmp_send_init(p, (PMP_OPC_MAP_ACK << PMP_MSG_SHIFT) |
					0x10000ULL);
		break;
	case PMP_OPC_READY:
		complete(&p->ready);
		break;
	case PMP_OPC_EVENT:
		break;
	default:
		dev_dbg(p->dev, "unhandled PMP opcode %#llx (msg %#llx)\n",
			opc, message);
		break;
	}
}

static void t8103_pmp_crashed(void *cookie, const void *crashlog, size_t len)
{
	struct t8103_pmp *p = cookie;

	WRITE_ONCE(p->error, -EIO);
	apple_sleep_coproc_crashed(p->dev);
	dev_err(p->dev, "PMP firmware crashed (%zu bytes)\n", len);
	complete(&p->ready);
	complete(&p->reply);
}

static const struct apple_rtkit_ops t8103_pmp_rtkit_ops = {
	.recv_message = t8103_pmp_recv,
	.crashed = t8103_pmp_crashed,
};

static int t8103_pmp_awake_queries(struct t8103_pmp *p)
{
	static const u64 payloads[] = { 0x680000, 0x630000, 0x680000 };
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(payloads); i++) {
		reinit_completion(&p->reply);
		/* Publish expected reply before sending so IRQ/worker sees it. */
		smp_store_release(&p->expected,
				  (PMP_OPC_QUERY_RX << PMP_MSG_SHIFT) | payloads[i]);
		ret = t8103_pmp_send_init(p,
					  (PMP_OPC_QUERY_TX << PMP_MSG_SHIFT) | payloads[i]);
		if (ret) {
			WRITE_ONCE(p->expected, 0);
			return ret;
		}
		if (!wait_for_completion_timeout(&p->reply,
						 msecs_to_jiffies(PMP_QUERY_TIMEOUT_MS))) {
			WRITE_ONCE(p->expected, 0);
			return -ETIMEDOUT;
		}
		ret = READ_ONCE(p->error);
		if (ret)
			return ret;
	}

	return 0;
}

static void t8103_pmp_unmap_apertures(void *data)
{
	struct t8103_pmp *p = data;

	while (p->mapped_count) {
		p->mapped_count--;
		iommu_unmap(p->domain,
			    t8103_pmp_apertures[p->mapped_count].iova,
			    p->mapped_sizes[p->mapped_count]);
	}
}

static int t8103_pmp_setup_shared(struct platform_device *pdev, struct t8103_pmp *p)
{
	struct device *dev = &pdev->dev;
	unsigned int i;
	int bytes, ret;

	p->domain = iommu_get_domain_for_dev(dev);
	if (!p->domain)
		return dev_err_probe(dev, -ENODEV, "no IOMMU domain for PMP\n");

	BUILD_BUG_ON(PMP_DT_APERTURE_BASE + ARRAY_SIZE(t8103_pmp_apertures) > 37);
	BUILD_BUG_ON(PMP_APERTURE_SLOTS * 16 > PMP_SHARED_SIZE - PMP_APERTURE_OFF);

	bytes = device_property_count_u8(dev, "apple,tunable-energy-model-dram-configs");
	if (bytes <= 0 || bytes > PMP_DRAM_CFG_MAX)
		return dev_err_probe(dev, -ENODEV,
				     "invalid or missing energy-model-dram-configs (%d)\n",
				     bytes);

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	p->shared = dmam_alloc_coherent(dev, PMP_SHARED_SIZE, &p->shared_dma, GFP_KERNEL);
	if (!p->shared)
		return -ENOMEM;
	if ((u64)p->shared_dma & ~PMP_MSG_PAYLOAD_MASK)
		return -ERANGE;

	memset(p->shared, 0, PMP_SHARED_SIZE);
	ret = device_property_read_u8_array(dev, "apple,tunable-energy-model-dram-configs",
					    p->shared + PMP_DRAM_CFG_OFF, bytes);
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(dev, t8103_pmp_unmap_apertures, p);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(t8103_pmp_apertures); i++) {
		const struct t8103_pmp_aperture *a = &t8103_pmp_apertures[i];
		struct resource *res;
		size_t size;

		res = platform_get_resource(pdev, IORESOURCE_MEM, PMP_DT_APERTURE_BASE + i);
		if (!res || !resource_size(res))
			return dev_err_probe(dev, -EINVAL, "missing aperture reg[%u]\n",
					     PMP_DT_APERTURE_BASE + i);

		size = resource_size(res);
		ret = iommu_map(p->domain, a->iova, res->start, size,
				IOMMU_READ | IOMMU_WRITE | IOMMU_MMIO, GFP_KERNEL);
		if (ret)
			return dev_err_probe(dev, ret, "failed to map aperture slot %u\n",
					     a->slot);

		p->mapped_sizes[i] = size;
		p->mapped_count++;
		put_unaligned_le64(a->iova, p->shared + PMP_APERTURE_OFF + a->slot * 16);
		put_unaligned_le64(size, p->shared + PMP_APERTURE_OFF + a->slot * 16 + 8);
	}

	return 0;
}

static int t8103_pmp_sram_notify(struct notifier_block *nb, unsigned long event, void *unused)
{
	struct t8103_pmp *p = container_of(nb, struct t8103_pmp, sram_notifier);

	if (event != GENPD_NOTIFY_PRE_OFF)
		return NOTIFY_DONE;

	/* Keep pms_sram powered across device/noirq suspend until commit stop. */
	if (READ_ONCE(p->hold_sram))
		return notifier_from_errno(-EBUSY);

	return NOTIFY_OK;
}

static void t8103_pmp_unmap_sram(void *data)
{
	iounmap((void __iomem *)data);
}

static void t8103_pmp_free_sram_buf(void *data)
{
	kvfree(data);
}

static void t8103_pmp_remove_sram_notifier(void *data)
{
	struct t8103_pmp *p = data;

	WRITE_ONCE(p->hold_sram, false);
	dev_pm_genpd_remove_notifier(p->domains->pd_devs[1]);
}

static int t8103_pmp_sram_range_validate(u64 off, u64 size, u32 sram_size,
					 u32 align_mask, u32 *out_off, u32 *out_size)
{
	if (!size || (off & align_mask) || (size & (sizeof(u32) - 1)))
		return -EINVAL;
	if (off >= sram_size || size > sram_size - off)
		return -EINVAL;

	*out_off = (u32)off;
	*out_size = (u32)size;
	return 0;
}

static int t8103_pmp_resolve_sram_range(struct device *dev, void __iomem *sram,
					u32 sram_size, u32 *out_off, u32 *out_size)
{
	u32 keep[2];
	u32 data_off;
	int ret;

	if (device_property_present(dev, "apple,sram-keep")) {
		ret = device_property_count_u32(dev, "apple,sram-keep");
		if (ret != ARRAY_SIZE(keep))
			return dev_err_probe(dev, ret < 0 ? ret : -EINVAL,
					     "invalid apple,sram-keep property\n");
		ret = device_property_read_u32_array(dev, "apple,sram-keep", keep,
						     ARRAY_SIZE(keep));
		if (ret)
			return dev_err_probe(dev, ret,
					     "invalid apple,sram-keep property\n");
		ret = t8103_pmp_sram_range_validate(keep[0], keep[1], sram_size,
						    sizeof(u32) - 1, out_off, out_size);
		if (ret)
			return dev_err_probe(dev, ret,
					     "invalid apple,sram-keep range %#x+%#x (SRAM %#x)\n",
					     keep[0], keep[1], sram_size);
		return 0;
	}

	/*
	 * RTKit header word 0x234 is a 32-bit SRAM offset (matching pmp.rs and
	 * pmp-telemetry.c); word 0x238 is an adjacent 32-bit field (e.g. 0x40
	 * on OS firmware 27.2).
	 */
	data_off = readl_relaxed(sram + PMP_SRAM_HDR_DATA_START);
	if (!data_off)
		return dev_err_probe(dev, -EINVAL,
				     "missing PMP firmware data segment offset in SRAM header\n");

	ret = t8103_pmp_sram_range_validate(data_off,
					    data_off < sram_size ? sram_size - data_off : 0,
					    sram_size, PMP_SRAM_DATA_PAGE_MASK,
					    out_off, out_size);
	if (ret)
		return dev_err_probe(dev, ret,
				     "invalid PMP firmware data segment offset %#x (SRAM %#x)\n",
				     data_off, sram_size);

	return 0;
}

static int t8103_pmp_setup_sram(struct platform_device *pdev, struct t8103_pmp *p)
{
	static const struct dev_pm_domain_attach_data attach = {
		.pd_flags = PD_FLAG_DEV_LINK_ON | PD_FLAG_ATTACH_POWER_ON,
	};
	struct device *dev = &pdev->dev;
	struct resource *r;
	u32 sram_keep_off, sram_keep_size;
	int ret;

	ret = devm_pm_domain_attach_list(dev, &attach, &p->domains);
	if (ret < 0)
		return ret;
	if (!p->domains || p->domains->num_pds < 2)
		return dev_err_probe(dev, -EINVAL, "expected PMP and PMS SRAM power domains\n");

	p->sram_notifier.notifier_call = t8103_pmp_sram_notify;
	ret = dev_pm_genpd_add_notifier(p->domains->pd_devs[1], &p->sram_notifier);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, t8103_pmp_remove_sram_notifier, p);
	if (ret)
		return ret;

	r = platform_get_resource(pdev, IORESOURCE_MEM, 2);
	if (!r || resource_size(r) < PMP_SRAM_SIZE)
		return dev_err_probe(dev, -EINVAL, "invalid PMS SRAM resource\n");

	p->sram = ioremap_np(r->start, PMP_SRAM_SIZE);
	if (!p->sram)
		return -ENOMEM;
	ret = devm_add_action_or_reset(dev, t8103_pmp_unmap_sram, (void __force *)p->sram);
	if (ret)
		return ret;

	BUILD_BUG_ON(PMP_SRAM_HDR_DATA_START + sizeof(u64) > PMP_SRAM_SIZE);
	ret = t8103_pmp_resolve_sram_range(dev, p->sram, PMP_SRAM_SIZE,
					   &sram_keep_off, &sram_keep_size);
	if (ret)
		return ret;

	p->sram_off = sram_keep_off;
	p->sram_words = sram_keep_size / sizeof(u32);
	p->sram_buf = kvzalloc(sram_keep_size, GFP_KERNEL);
	if (!p->sram_buf)
		return -ENOMEM;

	return devm_add_action_or_reset(dev, t8103_pmp_free_sram_buf, p->sram_buf);
}

static unsigned int t8103_pmp_sram_count_diffs(void __iomem *sram, const u32 *buf,
					       unsigned int words)
{
	unsigned int diffs = 0, k;

	for (k = 0; k < words; k++) {
		if (readl_relaxed(sram + k * sizeof(u32)) != buf[k])
			diffs++;
	}

	return diffs;
}

static unsigned int t8103_pmp_sram_restore_range(void __iomem *sram, const u32 *buf,
						 unsigned int words)
{
	unsigned int k;

	for (k = 0; k < words; k++)
		writel_relaxed(buf[k], sram + k * sizeof(u32));
	(void)readl_relaxed(sram);

	return t8103_pmp_sram_count_diffs(sram, buf, words);
}

static void t8103_pmp_sram_save(struct t8103_pmp *p)
{
	void __iomem *sram_data = p->sram + p->sram_off;
	unsigned int k;

	for (k = 0; k < p->sram_words; k++)
		p->sram_buf[k] = readl_relaxed(sram_data + k * sizeof(u32));
	p->sram_saved = true;
}

/*
 * The S2R engine reloads the read-only __TEXT segment (0..sram_off) from DRAM
 * on wake and locks it against AP writes; only the writable __DATA region
 * starting at sram_off loses power and must be restored before warm restart.
 */
static int t8103_pmp_sram_restore(struct t8103_pmp *p)
{
	void __iomem *sram_data = p->sram + p->sram_off;
	unsigned int diffs, rem = 0;

	diffs = t8103_pmp_sram_count_diffs(sram_data, p->sram_buf, p->sram_words);
	if (diffs)
		rem = t8103_pmp_sram_restore_range(sram_data, p->sram_buf, p->sram_words);

	return rem ? -EIO : 0;
}

static int t8103_pmp_sleep_error(struct t8103_pmp *p)
{
	int err = READ_ONCE(p->error);

	if (err)
		return err;
	return apple_rtkit_is_running(p->rtk) ? 0 : -EIO;
}

/* Before tasks freeze, the PM core can still choose s2idle for this attempt. */
static bool t8103_pmp_deep_vetoed(struct device *dev)
{
	return t8103_pmp_sleep_error(dev_get_drvdata(dev)) != 0;
}

static int t8103_pmp_commit_stop(void *data)
{
	static const struct {
		u64 tx;
		u64 reply;
		u8 ep;
	} sleep_seq[] = {
		{ 0x20e00000540001ULL, 0, PMP_EP },
		{ 0x20e00000550001ULL, 0, PMP_EP },
		{ 0x20e00000540000ULL, 0, PMP_EP },
		{ 0x20e00000550000ULL, 0, PMP_EP },
		{ 0x20800000630000ULL, 0x20900000630000ULL, PMP_EP },
		{ 0x20f00000000000ULL, 0, PMP_EP },
		{ 0x20f00c00000000ULL, 0, PMP_EP },
		{ 0x20f10000000000ULL, 0, PMP_EP },
		{ 0x20f10c00000000ULL, 0, PMP_EP },
		{ 0xb0000000000201ULL, 0xb0000000000201ULL, 0 },
		{ 0x60000000000201ULL, 0x70000000000201ULL, 0 },
	};
	struct t8103_pmp *p = data;
	unsigned int i;
	u32 status;
	int ret;

	if (!p->rx_held)
		return -EINVAL;
	ret = t8103_pmp_sleep_error(p);
	if (ret)
		return ret;

	apple_rtkit_polled_begin(p->rtk);
	for (i = 0; i < ARRAY_SIZE(sleep_seq); i++) {
		if (sleep_seq[i].reply) {
			ret = apple_rtkit_polled_exchange(p->rtk, sleep_seq[i].ep,
							  sleep_seq[i].tx, U64_MAX,
							  sleep_seq[i].reply);
		} else {
			ret = apple_rtkit_polled_send(p->rtk, sleep_seq[i].ep, sleep_seq[i].tx);
			if (!ret) {
				ret = apple_rtkit_poll(p->rtk);
				if (ret > 0)
					ret = 0;
			}
			if (!ret)
				ret = READ_ONCE(p->error);
		}
		if (ret)
			break;
	}
	apple_rtkit_polled_end(p->rtk);
	if (ret) {
		WRITE_ONCE(p->error, ret);
		return ret;
	}

	ret = readl_poll_timeout_atomic(p->asc + ASC_CPU_STATUS, status,
					(status & ASC_CPU_STATUS_DOWN) == ASC_CPU_STATUS_DOWN,
					1, PMP_SLEEP_IDLE_US);
	if (ret) {
		WRITE_ONCE(p->error, ret);
		return ret;
	}

	t8103_pmp_sram_save(p);

	return 0;
}

static void t8103_pmp_stop_cpu(void *data)
{
	struct t8103_pmp *p = data;

	WRITE_ONCE(p->hold_sram, false);
	writel(readl(p->asc + ASC_CPU_CONTROL) & ~ASC_CPU_CONTROL_RUN,
	       p->asc + ASC_CPU_CONTROL);
	(void)readl(p->asc + ASC_CPU_CONTROL);
}

static void t8103_pmp_sleep_unregister(void *data)
{
	struct t8103_pmp *p = data;

	if (p->sleep_registered)
		apple_sleep_coproc_unregister(p->dev);
}

static int t8103_pmp_suspend_late(struct device *dev)
{
	struct t8103_pmp *p = dev_get_drvdata(dev);
	int err;

	if (!pm_suspend_via_firmware() || !p->sleep_registered)
		return 0;

	/* Recheck after the veto, including a second entry after a dark wake. */
	err = t8103_pmp_sleep_error(p);
	if (err) {
		dev_err(dev,
			"refusing firmware suspend: PMP unhealthy (error=%d, running=%d)\n",
			err, apple_rtkit_is_running(p->rtk));
		return -EIO;
	}

	apple_rtkit_hold_rx(p->rtk);
	apple_rtkit_flush_rx(p->rtk);
	err = t8103_pmp_sleep_error(p);
	if (err) {
		apple_rtkit_resume_rx(p->rtk);
		dev_err(dev,
			"refusing firmware suspend: PMP failed during RX flush (error=%d, running=%d)\n",
			err, apple_rtkit_is_running(p->rtk));
		return -EIO;
	}
	p->rx_held = true;
	apple_sleep_coproc_set_ready(dev, true);

	return 0;
}

static int t8103_pmp_resume_early(struct device *dev)
{
	struct t8103_pmp *p = dev_get_drvdata(dev);
	bool stopped;
	int ret;

	if (!p->sleep_registered)
		return 0;

	/* Read stopped state before clearing ready, which resets stopped. */
	stopped = apple_sleep_coproc_stopped(dev);
	apple_sleep_coproc_set_ready(dev, false);

	if (!p->rx_held)
		return 0;

	if (!stopped) {
		p->sram_saved = false;
		p->rx_held = false;
		apple_rtkit_resume_rx(p->rtk);
		return 0;
	}

	if (!pm_resume_via_firmware() || !p->sram_saved) {
		WRITE_ONCE(p->error, -EPROTO);
		p->sram_saved = false;
		p->rx_held = false;
		apple_rtkit_resume_rx(p->rtk);
		return -EPROTO;
	}

	ret = t8103_pmp_sram_restore(p);
	p->sram_saved = false;
	if (ret) {
		WRITE_ONCE(p->error, ret);
		p->rx_held = false;
		apple_rtkit_resume_rx(p->rtk);
		dev_err(dev, "failed to restore PMS SRAM across wake: %d\n", ret);
		return ret;
	}

	p->rx_held = false;
	ret = apple_rtkit_sleep_return(p->rtk, p->asc + ASC_CPU_CONTROL);
	if (ret) {
		WRITE_ONCE(p->error, ret);
		dev_err(dev, "RTKit warm sleep return failed: %d\n", ret);
		return ret;
	}

	ret = t8103_pmp_awake_queries(p);
	if (ret) {
		WRITE_ONCE(p->error, ret);
		dev_err(dev, "post-wake PMP health query failed: %d\n", ret);
		return ret;
	}

	WRITE_ONCE(p->error, 0);
	return 0;
}

static const struct dev_pm_ops t8103_pmp_pm_ops = {
	LATE_SYSTEM_SLEEP_PM_OPS(t8103_pmp_suspend_late, t8103_pmp_resume_early)
};

static int t8103_pmp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct resource *r, ctrl_res;
	struct t8103_pmp *p;
	u32 ctl;
	int ret;

	p = devm_kzalloc(dev, sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;

	p->dev = dev;
	init_completion(&p->ready);
	init_completion(&p->reply);
	platform_set_drvdata(pdev, p);

	r = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!r || resource_size(r) < PMP_ASC_CTRL_SIZE)
		return -EINVAL;
	ctrl_res = *r;
	ctrl_res.end = ctrl_res.start + PMP_ASC_CTRL_SIZE - 1;
	p->asc = devm_ioremap_resource(dev, &ctrl_res);
	if (IS_ERR(p->asc))
		return PTR_ERR(p->asc);

	ret = t8103_pmp_setup_sram(pdev, p);
	if (ret)
		return ret;

	ctl = readl(p->asc + ASC_CPU_CONTROL);
	if (ctl & ASC_CPU_CONTROL_RUN)
		return dev_err_probe(dev, -EBUSY, "PMP CPU already running (ctl=%#x)\n", ctl);

	ret = t8103_pmp_setup_shared(pdev, p);
	if (ret)
		return ret;

	p->rtk = devm_apple_rtkit_init(dev, p, NULL, 0, &t8103_pmp_rtkit_ops);
	if (IS_ERR(p->rtk))
		return dev_err_probe(dev, PTR_ERR(p->rtk), "failed to initialize RTKit\n");
	apple_rtkit_set_handshake_timeout(p->rtk, PMP_BOOT_TIMEOUT_MS);

	writel(ctl | ASC_CPU_CONTROL_RUN, p->asc + ASC_CPU_CONTROL);
	ret = devm_add_action_or_reset(dev, t8103_pmp_stop_cpu, p);
	if (ret)
		return ret;

	ret = apple_rtkit_boot_or_wake(p->rtk, 20);
	if (ret)
		return dev_err_probe(dev, ret, "T8103 PMP startup failed\n");

	ret = apple_rtkit_start_ep(p->rtk, PMP_EP);
	if (ret)
		return dev_err_probe(dev, ret, "T8103 PMP startup failed\n");

	if (!wait_for_completion_timeout(&p->ready, msecs_to_jiffies(PMP_BOOT_TIMEOUT_MS)))
		return dev_err_probe(dev, -ETIMEDOUT, "T8103 PMP startup timed out\n");

	ret = READ_ONCE(p->error);
	if (ret)
		return dev_err_probe(dev, ret, "T8103 PMP startup failed\n");

	ret = t8103_pmp_awake_queries(p);
	if (ret)
		return dev_err_probe(dev, ret, "T8103 PMP startup failed\n");

	ret = apple_sleep_coproc_register(dev, p->asc, false, t8103_pmp_commit_stop, p);
	if (ret) {
		dev_warn(dev, "sleep coprocessor registration failed: %d\n", ret);
	} else {
		p->sleep_registered = true;
		ret = devm_add_action_or_reset(dev, t8103_pmp_sleep_unregister, p);
		if (ret)
			return ret;
		ret = devm_apple_sleep_deep_veto(dev, t8103_pmp_deep_vetoed);
		if (ret)
			return ret;
		WRITE_ONCE(p->hold_sram, true);
	}

	dev_info(dev, "T8103 PMP firmware initialized (%u apertures, SRAM data %#x+%#x)\n",
		 p->mapped_count, p->sram_off, p->sram_words * (unsigned int)sizeof(u32));
	return 0;
}

static const struct of_device_id t8103_pmp_of_match[] = {
	{ .compatible = "apple,t8103-pmp" },
	{}
};
MODULE_DEVICE_TABLE(of, t8103_pmp_of_match);

static struct platform_driver t8103_pmp_driver = {
	.probe = t8103_pmp_probe,
	.driver = {
		.name = "apple-pmp-t8103",
		.of_match_table = t8103_pmp_of_match,
		.pm = pm_sleep_ptr(&t8103_pmp_pm_ops),
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(t8103_pmp_driver);

MODULE_DESCRIPTION("Apple T8103 PMPv1 RTKit coprocessor driver");
MODULE_LICENSE("Dual MIT/GPL");
