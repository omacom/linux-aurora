// SPDX-License-Identifier: GPL-2.0-only
/*
 * One powered-probe snapshot of the T6000 SIO AES readiness and disable bits.
 * No engine initialization, reset, interrupt, FIFO, DMA or key operations.
 */

#include <linux/debugfs.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/iommu.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/seq_file.h>
#include <linux/slab.h>

#define APPLE_AES_READINESS_OFFSET	0x0c
#define APPLE_AES_V3_READY_MASK		0x3f80
#define APPLE_AES_DISABLE_MASK		0x07

enum apple_aes_readiness {
	APPLE_AES_READY,
	APPLE_AES_NOT_READY,
	APPLE_AES_ALL_ONES,
};

struct apple_aes_snapshot {
	u32 readiness;
	enum apple_aes_readiness readiness_state;
	u32 disable;
	bool disable_valid;
};

/*
 * Revision 3 requires every readiness bit, not just a nonzero word. An
 * all-ones read is told apart: it is what an unpowered or absent block
 * returns, not a block that is merely not ready yet.
 */
static enum apple_aes_readiness apple_aes_snapshot_readiness(u32 readiness)
{
	if (readiness == ~0U)
		return APPLE_AES_ALL_ONES;
	if ((readiness & APPLE_AES_V3_READY_MASK) != APPLE_AES_V3_READY_MASK)
		return APPLE_AES_NOT_READY;
	return APPLE_AES_READY;
}

/* Records the disable word unless it reads all-ones. */
static void apple_aes_snapshot_record_disable(struct apple_aes_snapshot *snapshot,
					      u32 value)
{
	if (value == ~0U)
		return;
	snapshot->disable = value & APPLE_AES_DISABLE_MASK;
	snapshot->disable_valid = true;
}

static const char *const apple_aes_readiness_names[] = {
	[APPLE_AES_READY] = "ready",
	[APPLE_AES_NOT_READY] = "not-ready",
	[APPLE_AES_ALL_ONES] = "all-ones",
};

static int apple_aes_snapshot_show(struct seq_file *s, void *unused)
{
	const struct apple_aes_snapshot *snapshot = s->private;

	seq_puts(s, "phase: powered-probe\n");
	seq_printf(s, "readiness_raw: %#010x\n", snapshot->readiness);
	seq_printf(s, "readiness_required_mask: %#010x\n",
		   APPLE_AES_V3_READY_MASK);
	seq_printf(s, "readiness_state: %s\n",
		   apple_aes_readiness_names[snapshot->readiness_state]);
	if (!snapshot->disable_valid) {
		seq_puts(s, "disable_state: unavailable\n");
		seq_puts(s, "uid1_disable_bit: unavailable\n");
		seq_puts(s, "gid0_disable_bit: unavailable\n");
		seq_puts(s, "gid1_disable_bit: unavailable\n");
		return 0;
	}

	seq_puts(s, "disable_state: sampled\n");
	seq_printf(s, "uid1_disable_bit: %s\n",
		   snapshot->disable & 0x01 ? "set" : "clear");
	seq_printf(s, "gid0_disable_bit: %s\n",
		   snapshot->disable & 0x02 ? "set" : "clear");
	seq_printf(s, "gid1_disable_bit: %s\n",
		   snapshot->disable & 0x04 ? "set" : "clear");
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(apple_aes_snapshot);

static void apple_aes_snapshot_remove_debugfs(void *directory)
{
	debugfs_remove_recursive(directory);
}

/*
 * The engine bank is this device's own and is claimed. The key-disable bank is
 * shared by the SoC's key-disable controls, and this driver reads one word of
 * it, so it is mapped without claiming the region: a later driver for that
 * bank must not get -EBUSY because of a diagnostic.
 */
static void __iomem *apple_aes_snapshot_map(struct platform_device *pdev,
					    unsigned int index, const char *name,
					    resource_size_t expected_size,
					    bool shared)
{
	struct resource *resource, *named;
	void __iomem *base;

	resource = platform_get_resource(pdev, IORESOURCE_MEM, index);
	named = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);
	if (!resource || resource != named ||
	    resource_size(resource) != expected_size)
		return IOMEM_ERR_PTR(-EINVAL);

	if (!shared)
		return devm_ioremap_resource(&pdev->dev, resource);
	base = devm_ioremap(&pdev->dev, resource->start,
			    resource_size(resource));
	return base ? base : IOMEM_ERR_PTR(-ENOMEM);
}

static int apple_aes_snapshot_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct apple_aes_snapshot *snapshot;
	struct dentry *directory, *state;
	void __iomem *engine, *disable;
	char *name;
	int ret;

	/* The ordinary platform/PM/IOMMU paths own power and both SIO DARTs. */
	if (!dev->pm_domain ||
	    of_count_phandle_with_args(dev->of_node, "power-domains",
				       "#power-domain-cells") != 1)
		return dev_err_probe(dev, -EINVAL, "Missing AES power domain\n");
	if (of_count_phandle_with_args(dev->of_node, "iommus",
				       "#iommu-cells") != 2 ||
	    !iommu_get_domain_for_dev(dev))
		return dev_err_probe(dev, -ENODEV, "Missing paired SIO DART domain\n");
	if (platform_get_resource(pdev, IORESOURCE_MEM, 2))
		return dev_err_probe(dev, -EINVAL, "Unexpected register bank\n");

	engine = apple_aes_snapshot_map(pdev, 0, "engine", 0x4000, false);
	if (IS_ERR(engine))
		return dev_err_probe(dev, PTR_ERR(engine), "Invalid engine bank\n");
	disable = apple_aes_snapshot_map(pdev, 1, "key-disable", 0x8000, true);
	if (IS_ERR(disable))
		return dev_err_probe(dev, PTR_ERR(disable), "Invalid disable bank\n");

	snapshot = devm_kzalloc(dev, sizeof(*snapshot), GFP_KERNEL);
	if (!snapshot)
		return -ENOMEM;

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;
	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		return dev_err_probe(dev, ret, "Failed to power AES for snapshot\n");

	/*
	 * At most two AES register reads; no polling or register writes.
	 * Readiness is sampled once, as soon as the domain is up: a block that
	 * is merely slow reads as not-ready, which the state file names, and
	 * a rebind samples it again. See the admin guide.
	 */
	snapshot->readiness = readl(engine + APPLE_AES_READINESS_OFFSET);
	snapshot->readiness_state =
		apple_aes_snapshot_readiness(snapshot->readiness);
	if (snapshot->readiness_state == APPLE_AES_READY)
		apple_aes_snapshot_record_disable(snapshot, readl(disable));

	/*
	 * The snapshot is taken. A refused suspend (for example with
	 * power/control set to "on") leaves the domain powered, nothing else.
	 */
	ret = pm_runtime_put_sync_suspend(dev);
	if (ret < 0)
		dev_warn(dev, "AES power not released (%d)\n", ret);

	name = devm_kasprintf(dev, GFP_KERNEL, "apple-sio-aes-snapshot-%s",
			      dev_name(dev));
	if (!name)
		return -ENOMEM;
	/* As usual for debugfs, a failure here does not fail the probe. */
	directory = debugfs_create_dir(name, NULL);
	ret = devm_add_action_or_reset(dev, apple_aes_snapshot_remove_debugfs,
				       directory);
	if (ret)
		return ret;
	state = debugfs_create_file("state", 0400, directory, snapshot,
				    &apple_aes_snapshot_fops);
	if (IS_ERR(state))
		dev_warn(dev, "no debugfs state file (%ld)\n", PTR_ERR(state));
	return 0;
}

/*
 * No revision check in probe: by the time probe runs, the platform core has
 * already attached the power domain and IOMMU, which is the state change the
 * review is about. The device tree decides instead: the node is disabled in
 * the SoC dtsi and enabled only on boards whose block was verified as
 * revision 3 (J314c). Within probe, the readiness check above still refuses
 * to read the disable bank unless every revision-3 readiness bit is set.
 * See Documentation/admin-guide/apple-sio-aes-snapshot.rst.
 */
static const struct of_device_id apple_aes_snapshot_match[] = {
	{ .compatible = "apple,t6000-aes" },
	{ }
};
MODULE_DEVICE_TABLE(of, apple_aes_snapshot_match);

static struct platform_driver apple_aes_snapshot_driver = {
	.probe = apple_aes_snapshot_probe,
	.driver = {
		.name = "apple-sio-aes-snapshot",
		.of_match_table = apple_aes_snapshot_match,
	},
};
module_platform_driver(apple_aes_snapshot_driver);

MODULE_DESCRIPTION("Apple T6000 AES powered-probe status snapshot");
MODULE_LICENSE("GPL");

#if IS_ENABLED(CONFIG_APPLE_SIO_AES_SNAPSHOT_KUNIT_TEST)
#include "apple-sio-aes-snapshot-test.c"
#endif
