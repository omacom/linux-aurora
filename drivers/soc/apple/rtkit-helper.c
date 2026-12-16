// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple Generic RTKit helper coprocessor
 * Copyright The Asahi Linux Contributors
 */

#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/soc/apple/rtkit.h>
#include <linux/soc/apple/rtkit-helper.h>
#include <linux/soc/apple/sleep.h>
#include <linux/soc/apple/t8132.h>
#include <linux/string.h>
#include <linux/suspend.h>

#if IS_ENABLED(CONFIG_APPLE_RTKIT_HELPER_KUNIT_TEST)
#include <kunit/static_stub.h>
#endif

#define APPLE_ASC_CPU_CONTROL		0x44
#define APPLE_ASC_CPU_CONTROL_RUN	BIT(4)

/* A running MTP session described by the boot stage that started it. */
#define APPLE_RTKIT_HELPER_HANDOFF	"mtp-live-v1"
#define APPLE_RTKIT_HELPER_MAX_BUFFERS	4
#define APPLE_RTKIT_HELPER_BUFFER_CELLS	5

struct apple_rtkit_helper {
	struct device *dev;
	struct apple_rtkit *rtk;
	/* Inherited from the boot stage; it cannot be restarted. */
	bool adopted;
	/* The producer already began the J713 DockChannel input session. */
	bool preserved;
	/*
	 * The adopted session has a buffer inventory: requests for buffers
	 * it does not list must not replace storage the firmware still owns.
	 */
	bool strict_buffers;
	/* Adopted buffers include reserved DRAM regions outside on-chip SRAM. */
	bool dram_buffers;
	/* The AP idle notice waits for .suspend_late, after the HID host's packets */
	bool idle_late;
	/* The firmware was told the AP is going to sleep. */
	bool ap_idle;
	/* It was told, gave no answer, and wasn't told otherwise. */
	bool idle_unanswered;
	/* An idle notice that still had no answer when its sleep ended. */
	bool idle_pending;
	/* Ends a sleep whose .prepare failed, which gets no .complete. */
	struct notifier_block pm_nb;
	bool pm_registered;
	/* Boot kernel of a resume from disk: RX held for the image. */
	bool rx_held;
	/* This restore took over the session the boot kernel started. */
	bool readopted;
	/* This restore found the co-processor of our own session halted. */
	bool halted_underneath;

	void __iomem *asc_base;

	struct resource *sram;
	void __iomem *sram_base;
};

bool apple_rtkit_helper_preserves_input(struct device *dev)
{
	struct apple_rtkit_helper *helper = dev_get_drvdata(dev);

	return helper && helper->preserved;
}
EXPORT_SYMBOL_GPL(apple_rtkit_helper_preserves_input);

bool apple_rtkit_helper_readopted(struct device *dev)
{
	struct apple_rtkit_helper *helper = dev_get_drvdata(dev);

	return helper && helper->readopted;
}
EXPORT_SYMBOL_GPL(apple_rtkit_helper_readopted);

bool apple_rtkit_helper_halted_underneath(struct device *dev)
{
	struct apple_rtkit_helper *helper = dev_get_drvdata(dev);

	return helper && helper->halted_underneath;
}
EXPORT_SYMBOL_GPL(apple_rtkit_helper_halted_underneath);

static int apple_rtkit_helper_shmem_setup(void *cookie, struct apple_rtkit_shmem *bfr)
{
	struct apple_rtkit_helper *helper = cookie;
	struct resource res = {
		.start = bfr->iova,
		.end = bfr->iova + bfr->size - 1,
		.name = "rtkit_map",
	};

	/*
	 * An adopted session must keep the buffers negotiated by its first host.
	 * Exact repeats are handled by RTKit before reaching this callback. A new
	 * allocation, or an unrecorded request from a legacy producer, does not
	 * authorize replacing storage the firmware may still use.
	 */
	if (helper->adopted && helper->strict_buffers)
		return -ENODATA;

	if (!bfr->iova) {
		bfr->buffer = dma_alloc_coherent(helper->dev, bfr->size,
						    &bfr->iova, GFP_KERNEL);
		if (!bfr->buffer)
			return -ENOMEM;
		return 0;
	}

	if (!helper->sram) {
		dev_err(helper->dev,
			"RTKit buffer request with no SRAM region: %pR\n", &res);
		return -EFAULT;
	}

	res.flags = helper->sram->flags;

	if (res.end < res.start || !resource_contains(helper->sram, &res)) {
		dev_err(helper->dev,
			"RTKit buffer request outside SRAM region: %pR\n", &res);
		return -EFAULT;
	}

	bfr->iomem = helper->sram_base + (res.start - helper->sram->start);
	bfr->is_mapped = true;

	return 0;
}

static void apple_rtkit_helper_shmem_destroy(void *cookie, struct apple_rtkit_shmem *bfr)
{
	// no-op
}

static bool apple_rtkit_helper_ctx_is(const char *ctx, const char *file)
{
	size_t len = strlen(file);
	const char *p;

	if (strncmp(ctx, file, len) || ctx[len] != ':' || !ctx[len + 1])
		return false;
	for (p = ctx + len + 1; *p; p++) {
		if (*p < '0' || *p > '9')
			return false;
	}
	return true;
}

static bool apple_rtkit_helper_contains_ci(const char *haystack,
					   const char *needle)
{
	size_t nlen = strlen(needle);
	const char *p;

	for (p = haystack; *p; p++) {
		size_t i;

		for (i = 0; i < nlen && p[i]; i++) {
			char c = p[i];

			if (c >= 'A' && c <= 'Z')
				c += 'a' - 'A';
			if (c != needle[i])
				break;
		}
		if (i == nlen)
			return true;
	}
	return false;
}

static bool apple_rtkit_helper_no_fault(const char *msg)
{
	return !apple_rtkit_helper_contains_ci(msg, "fail") &&
	       !apple_rtkit_helper_contains_ci(msg, "error") &&
	       !apple_rtkit_helper_contains_ci(msg, "timeout") &&
	       !apple_rtkit_helper_contains_ci(msg, "timed out") &&
	       !apple_rtkit_helper_contains_ci(msg, "fault") &&
	       !apple_rtkit_helper_contains_ci(msg, "panic") &&
	       !apple_rtkit_helper_contains_ci(msg, "abort") &&
	       !apple_rtkit_helper_contains_ci(msg, "assert") &&
	       !apple_rtkit_helper_contains_ci(msg, "warn") &&
	       !apple_rtkit_helper_contains_ci(msg, "bug") &&
	       !apple_rtkit_helper_contains_ci(msg, "unable") &&
	       !apple_rtkit_helper_contains_ci(msg, "cannot");
}

/*
 * Routine MTP startup syslog records emitted on every cold boot (all current
 * apple,rtk-helper-asc4 DT users are MTP coprocessors). Non-zero return/status
 * codes, errors, and unrecognized contexts stay at info.
 */
static bool apple_rtkit_helper_syslog_is_debug(void *cookie, const char *context,
					       const char *message)
{
	if (apple_rtkit_helper_ctx_is(context, "main.c"))
		return !strcmp(message, "MTP Says Hello") ||
		       (apple_rtkit_helper_no_fault(message) &&
			(str_has_prefix(message, "Version: ") ||
			 str_has_prefix(message, "Personality: ") ||
			 str_has_prefix(message, "SDK: ") ||
			 str_has_prefix(message, "Built on: ")));

	if (apple_rtkit_helper_ctx_is(context, "kb_transport.c"))
		return !strcmp(message, "IPD HIDSPI attached");

	if (apple_rtkit_helper_ctx_is(context, "touch_pwr_mgr.c"))
		return !strcmp(message,
			       "[TPM] Mac Power Manager State Machine Initialized ret(0) status(0)");

	if (apple_rtkit_helper_ctx_is(context, "act_mgr.c"))
		return !strcmp(message, "Called act_mgr_init()");

	if (apple_rtkit_helper_ctx_is(context, "comm.c"))
		return apple_rtkit_helper_no_fault(message) &&
		       str_has_prefix(message, "Initializing comm interface <");

	if (apple_rtkit_helper_ctx_is(context, "stm.c"))
		return !strcmp(message, "ST IF complete enumeration: SENT (0x0)");

	if (apple_rtkit_helper_ctx_is(context, "touch_iface.c"))
		return !strcmp(message, "Grape interface initializing") ||
		       !strcmp(message, "Grape interface initialized") ||
		       !strcmp(message, "Grape interface configuration completed");

	if (apple_rtkit_helper_ctx_is(context, "touch_mgr.c"))
		return !strcmp(message, "Touch IF complete enumeration: SENT");

	if (apple_rtkit_helper_ctx_is(context, "keyboard.c"))
		return !strcmp(message, "Keyboard initialized") ||
		       !strcmp(message, "Keyboard ready");

	if (apple_rtkit_helper_ctx_is(context, "keyboard_cr.c"))
		return !strcmp(message, "Keyboard interface configuration completed");

	if (apple_rtkit_helper_ctx_is(context, "actuator_cr.c"))
		return !strcmp(message, "Actuator interface configuration completed") ||
		       !strcmp(message, "Intercepted 0x21 click handoff: 00");

	if (apple_rtkit_helper_ctx_is(context, "actuator.c"))
		return !strcmp(message, "Actuator ready");

	return false;
}

static const struct apple_rtkit_ops apple_rtkit_helper_ops = {
	.shmem_setup = apple_rtkit_helper_shmem_setup,
	.shmem_destroy = apple_rtkit_helper_shmem_destroy,
	.syslog_is_debug = apple_rtkit_helper_syslog_is_debug,
};

/* Whether the coprocessor's CPU runs: halted, nothing answers on its mailbox. */
static bool apple_rtkit_helper_cpu_running(struct apple_rtkit_helper *helper)
{
	return readl_relaxed(helper->asc_base + APPLE_ASC_CPU_CONTROL) &
	       APPLE_ASC_CPU_CONTROL_RUN;
}

static struct apple_rtkit *
apple_rtkit_helper_init_adopted(struct device *dev,
				struct apple_rtkit_helper *helper,
				const struct apple_rtkit_inherited_buffer *buffers,
				size_t count)
{
#if IS_ENABLED(CONFIG_APPLE_RTKIT_HELPER_KUNIT_TEST)
	KUNIT_STATIC_STUB_REDIRECT(apple_rtkit_helper_init_adopted, dev, helper,
				   buffers, count);
#endif
	return apple_rtkit_init_adopted_with_buffers(dev, helper, NULL, 0,
						     &apple_rtkit_helper_ops,
						     buffers, count);
}

static void apple_rtkit_helper_free_retaining(struct apple_rtkit *rtk)
{
#if IS_ENABLED(CONFIG_APPLE_RTKIT_HELPER_KUNIT_TEST)
	KUNIT_STATIC_STUB_REDIRECT(apple_rtkit_helper_free_retaining, rtk);
#endif
	apple_rtkit_free_retaining_buffers(rtk);
}

static void apple_rtkit_helper_release(void *data)
{
	struct apple_rtkit_helper *helper = data;

	/* The current session object: a hibernation restore may have replaced or cleared it. */
	if (helper->rtk) {
		apple_rtkit_helper_free_retaining(helper->rtk);
		helper->rtk = NULL;
	}
}

static void apple_rtkit_helper_release_slp_ddr(void *unused)
{
	apple_sleep_coproc_slp_ddr(false);
}

/*
 * MTP firmware cannot always be restarted once it has been taken to QUIESCED
 * or SLEEP, so a boot stage that used it hands the session over running. It
 * reserves the buffers the firmware holds and maps them 1:1 through the
 * DART. Only adopt a session it described whose CPU still runs.
 */
static int apple_rtkit_helper_live(struct apple_rtkit_helper *helper)
{
	const char *handoff;
	int ret;

	if (!of_property_present(helper->dev->of_node, "apple,rtkit-handoff"))
		return 0;
	ret = of_property_read_string(helper->dev->of_node, "apple,rtkit-handoff",
				      &handoff);
	if (ret)
		return ret;

	if (strcmp(handoff, APPLE_RTKIT_HELPER_HANDOFF)) {
		dev_warn(helper->dev, "unknown RTKit handoff \"%s\"\n", handoff);
		return -EINVAL;
	}

	if (!apple_rtkit_helper_cpu_running(helper)) {
		dev_warn(helper->dev, "RTKit handoff without a running CPU\n");
		return -ENODEV;
	}

	return 1;
}

static bool apple_rtkit_helper_reserved(struct device_node *np,
					const struct resource *buffer)
{
	struct device_node *mem;
	int i, count;

	count = of_count_phandle_with_args(np, "memory-region", NULL);
	for (i = 0; i < count; i++) {
		struct reserved_mem *rmem;
		bool contains = false;

		mem = of_parse_phandle(np, "memory-region", i);
		if (!mem)
			return false;
		rmem = of_reserved_mem_lookup(mem);
		if (rmem && of_property_present(mem, "no-map") && rmem->size &&
		    buffer->start >= rmem->base &&
		    resource_size(buffer) <= rmem->size &&
		    buffer->start - rmem->base <= rmem->size - resource_size(buffer))
			contains = true;
		of_node_put(mem);
		if (contains)
			return true;
	}
	return false;
}

/*
 * The MTPs whose live handoff uses the retained form: the boot loader always
 * publishes the buffer inventory with the session, and no buffer may be
 * allocated after adoption. That form belongs to the MTP firmware, so it is
 * keyed on the MTP's compatible: every T8132 MTP and every T6040/T6041 MTP
 * (both use apple,t6041-mtp), whichever board it sits in. The boot loader
 * picks the form by the same compatibles.
 */
static bool apple_rtkit_helper_retained_mtp(struct device_node *np)
{
	return of_device_is_compatible(np, "apple,t8132-mtp") ||
	       of_device_is_compatible(np, "apple,t6041-mtp");
}

static void __iomem *apple_rtkit_helper_map_dram(struct apple_rtkit_helper *helper,
						 const struct resource *res)
{
#if IS_ENABLED(CONFIG_APPLE_RTKIT_HELPER_KUNIT_TEST)
	KUNIT_STATIC_STUB_REDIRECT(apple_rtkit_helper_map_dram, helper, res);
#endif
	/* DVA == PA is part of this retained-bypass handoff contract. */
	if (!apple_rtkit_helper_reserved(helper->dev->of_node, res))
		return IOMEM_ERR_PTR(-EINVAL);
	return devm_ioremap(helper->dev, res->start, resource_size(res)) ?: IOMEM_ERR_PTR(-ENOMEM);
}

static int apple_rtkit_helper_inherit_buffers(
	struct apple_rtkit_helper *helper,
	struct apple_rtkit_inherited_buffer *buffers)
{
	struct device_node *np = helper->dev->of_node;
	struct property *inventory;
	u32 cells[APPLE_RTKIT_HELPER_MAX_BUFFERS * APPLE_RTKIT_HELPER_BUFFER_CELLS];
	int count, i, length, ret;
	bool has_dram = false;

	/* T8140 producers predating the buffer inventory remain compatible. */
	inventory = of_find_property(np, "apple,rtkit-buffers", &length);
	if (!inventory) {
		if (apple_rtkit_helper_retained_mtp(np))
			return -EINVAL;
		return 0;
	}
	if (!length) {
		helper->dram_buffers = false;
		return 0;
	}
	count = of_property_count_u32_elems(np, "apple,rtkit-buffers");
	if (count < 0 || count > ARRAY_SIZE(cells) ||
	    count % APPLE_RTKIT_HELPER_BUFFER_CELLS)
		return -EINVAL;
	if (!count)
		return 0;
	ret = of_property_read_u32_array(np, "apple,rtkit-buffers", cells, count);
	if (ret)
		return ret;

	count /= APPLE_RTKIT_HELPER_BUFFER_CELLS;
	for (i = 0; i < count; i++) {
		u32 *tuple = &cells[i * APPLE_RTKIT_HELPER_BUFFER_CELLS];
		struct apple_rtkit_shmem *b = &buffers[i].shmem;
		struct resource res = { .flags = IORESOURCE_MEM };

		/* These are the system endpoints with shared buffers in RTKit. */
		if ((tuple[0] != 1 && tuple[0] != 2 && tuple[0] != 4 && tuple[0] != 8) ||
		    !tuple[3] || tuple[4] > 1)
			return -EINVAL;
		buffers[i].endpoint = tuple[0];
		b->iova = ((u64)tuple[1] << 32) | tuple[2];
		b->size = tuple[3];
		b->is_mapped = tuple[4];
		res.start = b->iova;
		res.end = res.start + b->size - 1;
		if (res.end < res.start || res.end > DMA_BIT_MASK(44))
			return -EINVAL;

		if (helper->sram && resource_contains(helper->sram, &res)) {
			b->iomem = helper->sram_base + res.start - helper->sram->start;
		} else {
			b->iomem = apple_rtkit_helper_map_dram(helper, &res);
			if (IS_ERR(b->iomem))
				return PTR_ERR(b->iomem);
			has_dram = true;
		}
	}
	helper->dram_buffers = has_dram;
	return count;
}

/*
 * Whether an adopted session refuses buffers its inventory does not list. With
 * an inventory, and on T8132 and the J614s without one, no new allocation is
 * safe: the firmware still uses what it negotiated with its first host.
 * Producers that predate the inventory (T8140) keep mapping IOVAs inside the
 * SRAM region. Probe and the restore after a hibernation adopt by this rule.
 */
static int apple_rtkit_helper_pm_register(struct apple_rtkit_helper *helper);
static void apple_rtkit_helper_pm_unregister(void *data);
static void apple_rtkit_helper_stop_own(struct apple_rtkit_helper *helper);

/*
 * Parse the loader's preserved-input flag ("linux-enablement-mac,rtkit-inherited"):
 * absent -> 0, empty or 1 -> 1, explicit 0 -> 0, anything else -> -EINVAL.
 */
static int apple_rtkit_helper_inherited_input(struct device_node *np)
{
	struct property *prop;
	u32 inherited;
	int len, ret;

	prop = of_find_property(np, "linux-enablement-mac,rtkit-inherited", &len);
	if (!prop)
		return 0;
	if (!len)
		return 1;
	if (len != sizeof(inherited))
		return -EINVAL;
	ret = of_property_read_u32(np, "linux-enablement-mac,rtkit-inherited",
				   &inherited);
	if (ret || inherited > 1)
		return -EINVAL;
	return inherited;
}

static int apple_rtkit_helper_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct apple_rtkit_helper *helper;
	struct apple_rtkit_inherited_buffer buffers[APPLE_RTKIT_HELPER_MAX_BUFFERS] = {};
	int count = 0, live, ret;

	/* 44 bits for addresses in standard RTKit requests */
	ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(44));
	if (ret)
		return ret;

	helper = devm_kzalloc(dev, sizeof(*helper), GFP_KERNEL);
	if (!helper)
		return -ENOMEM;

	helper->dev = dev;
	/* Give DockChannel HID time to finish before idling MTP. */
	helper->idle_late = of_device_is_compatible(helper->dev->of_node, "apple,t6050-mtp") ||
			    of_device_is_compatible(helper->dev->of_node, "apple,t6030-mtp") ||
			    of_device_is_compatible(helper->dev->of_node, "apple,t6031-mtp") ||
			    of_device_is_compatible(helper->dev->of_node, "apple,t8122-mtp");
	platform_set_drvdata(pdev, helper);

	helper->asc_base = devm_platform_ioremap_resource_byname(pdev, "asc");
	if (IS_ERR(helper->asc_base))
		return PTR_ERR(helper->asc_base);

	helper->sram = platform_get_resource_byname(pdev, IORESOURCE_MEM, "sram");
	if (helper->sram) {
		helper->sram_base = devm_ioremap_resource(dev, helper->sram);
		if (IS_ERR(helper->sram_base))
			return dev_err_probe(dev, PTR_ERR(helper->sram_base),
					"Failed to map SRAM region\n");
	}

	/* Reject an unknown retained-session contract instead of cold-starting it. */
	live = apple_rtkit_helper_live(helper);
	if (live < 0)
		return dev_err_probe(dev, live, "Invalid live RTKit handoff\n");
	if (live) {
		int inherited;

		count = apple_rtkit_helper_inherit_buffers(helper, buffers);
		if (count < 0)
			return dev_err_probe(dev, count, "Invalid inherited RTKit buffers\n");
		inherited = apple_rtkit_helper_inherited_input(dev->of_node);
		if (inherited < 0)
			return dev_err_probe(dev, inherited,
					     "Invalid inherited helper state\n");
		if (inherited ||
		    (apple_t8132_live_mtp() &&
		     of_device_is_compatible(dev->of_node, "apple,t8132-mtp")) ||
		    of_device_is_compatible(dev->of_node, "apple,t6041-mtp") ||
		    of_device_is_compatible(dev->of_node, "apple,t8142-mtp"))
			helper->preserved = true;
	}

	if (!live && apple_t8132_live_mtp()) {
		int inherited = apple_rtkit_helper_inherited_input(dev->of_node);

		if (inherited < 0)
			return dev_err_probe(dev, inherited,
					     "Invalid inherited helper state\n");
		if (inherited) {
			if (!(readl(helper->asc_base + APPLE_ASC_CPU_CONTROL) &
			      APPLE_ASC_CPU_CONTROL_RUN))
				return dev_err_probe(dev, -ENODEV,
					"Inherited helper is stopped\n");
			helper->preserved = true;
			live = 1;
			dev_warn(dev,
				 "Legacy MTP handoff: servicing notifications without a buffer inventory\n");
		}
	}

	if (live) {
		/* Set before RX starts, which may bring a buffer request. */
		helper->adopted = true;
		helper->strict_buffers = count > 0 ||
			apple_rtkit_helper_retained_mtp(dev->of_node);
		helper->rtk = apple_rtkit_init_adopted_with_buffers(
			dev, helper, NULL, 0, &apple_rtkit_helper_ops, buffers, count);
		if (IS_ERR(helper->rtk))
			return dev_err_probe(dev, PTR_ERR(helper->rtk),
					     "Failed to adopt RTKit\n");
		if (of_device_is_compatible(dev->of_node, "apple,t6030-mtp") ||
		    of_device_is_compatible(dev->of_node, "apple,t6031-mtp"))
			apple_rtkit_set_oslog_echo(helper->rtk, true);

		ret = devm_add_action_or_reset(dev, apple_rtkit_helper_release,
					       helper);
		if (ret)
			return ret;
		ret = apple_rtkit_helper_pm_register(helper);
		if (ret)
			return ret;
		if (helper->dram_buffers) {
			apple_sleep_coproc_slp_ddr(true);
			ret = devm_add_action_or_reset(dev,
						       apple_rtkit_helper_release_slp_ddr,
						       NULL);
			if (ret)
				return ret;
		}

		/* There is no safe module-unload boundary for the retained session. */
		__module_get(THIS_MODULE);
		dev_info(dev, "adopted the running RTKit session (%d retained buffers)\n", count);
		return 0;
	}

	helper->rtk =
		devm_apple_rtkit_init(dev, helper, NULL, 0, &apple_rtkit_helper_ops);
	if (IS_ERR(helper->rtk))
		return dev_err_probe(dev, PTR_ERR(helper->rtk),
				     "Failed to initialize RTKit\n");
	if (of_device_is_compatible(dev->of_node, "apple,t6030-mtp") ||
	    of_device_is_compatible(dev->of_node, "apple,t6031-mtp"))
		apple_rtkit_set_oslog_echo(helper->rtk, true);

	writel_relaxed(APPLE_ASC_CPU_CONTROL_RUN,
		       helper->asc_base + APPLE_ASC_CPU_CONTROL);

	/* Works for both wake and boot */
	if (of_device_is_compatible(dev->of_node, "apple,t8142-mtp"))
		ret = apple_rtkit_wake_early_ap(helper->rtk);
	else
		ret = apple_rtkit_wake(helper->rtk);
	if (ret != 0) {
		writel_relaxed(0, helper->asc_base + APPLE_ASC_CPU_CONTROL);
		return dev_err_probe(dev, ret, "Failed to wake up coprocessor\n");
	}

	ret = apple_rtkit_helper_pm_register(helper);
	if (ret) {
		apple_rtkit_helper_stop_own(helper);
		return ret;
	}
	device_enable_async_suspend(dev);
	return 0;
}

/* The RTKit quiesce call itself: the KUnit test replaces it with a static stub. */
static int apple_rtkit_helper_quiesce(struct apple_rtkit_helper *helper)
{
#if IS_ENABLED(CONFIG_APPLE_RTKIT_HELPER_KUNIT_TEST)
	KUNIT_STATIC_STUB_REDIRECT(apple_rtkit_helper_quiesce, helper);
#endif
	return apple_rtkit_quiesce(helper->rtk);
}

static void apple_rtkit_helper_stop_own(struct apple_rtkit_helper *helper)
{
	/*
	 * After a resume from disk the boot loader left the coprocessor halted
	 * with fresh firmware loaded, while the restored host session still
	 * believes it runs: nothing would answer the quiesce. Drop the session
	 * without a handshake so that the next probe starts the CPU again.
	 */
	if (!apple_rtkit_helper_cpu_running(helper)) {
		dev_dbg(helper->dev, "co-processor halted underneath (resume from disk): removed without quiesce\n");
		return;
	}

	if (apple_rtkit_is_running(helper->rtk))
		apple_rtkit_helper_quiesce(helper);

	writel_relaxed(0, helper->asc_base + APPLE_ASC_CPU_CONTROL);
}

static void apple_rtkit_helper_teardown(struct apple_rtkit_helper *helper)
{
	/*
	 * Stop PM_POST_SUSPEND notifications before quiescing or halting the
	 * coprocessor: devres runs after .remove(), so leaving pm_nb registered
	 * lets a late PM_POST_SUSPEND see !apple_rtkit_is_running() and send
	 * AP-on to a quiesced, halted coprocessor.
	 */
	apple_rtkit_helper_pm_unregister(helper);

	/* An inherited session would not come back from QUIESCED. */
	if (helper->adopted || helper->preserved)
		return;

	apple_rtkit_helper_stop_own(helper);
}

static void apple_rtkit_helper_remove(struct platform_device *pdev)
{
	apple_rtkit_helper_teardown(platform_get_drvdata(pdev));
}

/* The AP power notice itself: the KUnit test replaces it with a static stub. */
static int apple_rtkit_helper_send_ap_power(struct apple_rtkit_helper *helper, bool on)
{
#if IS_ENABLED(CONFIG_APPLE_RTKIT_HELPER_KUNIT_TEST)
	KUNIT_STATIC_STUB_REDIRECT(apple_rtkit_helper_send_ap_power, helper, on);
#endif
	if (!helper->rtk)
		return -ENODEV;
	return apple_rtkit_ap_power(helper->rtk, on);
}

static int apple_rtkit_helper_ap_power(struct apple_rtkit_helper *helper, bool on)
{
	int ret = apple_rtkit_helper_send_ap_power(helper, on);

	if (ret)
		dev_err(helper->dev, "AP power notice (%s) not answered: %d\n",
			on ? "on" : "idle", ret);
	/*
	 * Nothing is sent to undo an unanswered idle notice, which macOS never does:
	 * the end of the sleep looks whether a late answer came, and only then sends AP on.
	 */
	if (ret && !on)
		helper->idle_unanswered = true;
	return ret;
}

static int apple_rtkit_helper_ap_idle(struct apple_rtkit_helper *helper)
{
	int ret;

	if (helper->ap_idle)
		return 0;
	if (!helper->rtk)
		return -ENODEV;
	/*
	 * A firmware that never answered the last idle notice still holds it: T8142's MTP
	 * asserts on a second ("Invalid AP power") and takes the keyboard and trackpad with
	 * it. Refuse this sleep instead, unless the answer has come since; then the AP on
	 * the last sleep's end skipped goes first.
	 */
	if (helper->idle_pending) {
		if (apple_rtkit_is_running(helper->rtk)) {
			dev_err(helper->dev, "the last AP idle notice is still unanswered: no sleep\n");
			return -EBUSY;
		}
		helper->idle_pending = false;
		dev_info(helper->dev, "the last AP idle notice was answered late, sending AP on first\n");
		if (apple_rtkit_helper_send_ap_power(helper, true)) {
			dev_err(helper->dev, "AP on after the late answer not answered: no sleep\n");
			helper->idle_pending = true;
			return -EBUSY;
		}
	}
	ret = apple_rtkit_helper_ap_power(helper, false);
	if (ret)
		return ret;
	helper->ap_idle = true;
	dev_dbg(helper->dev, "AP idle notice answered for a sleep\n");
	return 0;
}

static void apple_rtkit_helper_ap_on(struct apple_rtkit_helper *helper)
{
	if (!helper->ap_idle)
		return;
	helper->ap_idle = false;
	if (!apple_rtkit_helper_ap_power(helper, true))
		dev_dbg(helper->dev, "AP on notice answered after a sleep\n");
}

/*
 * macOS tells this coprocessor first of all. Told before any driver stops its own,
 * an unanswered notice refuses a sleep that has stopped nothing yet.
 */
static int __maybe_unused apple_rtkit_helper_prepare(struct device *dev)
{
	struct apple_rtkit_helper *helper = dev_get_drvdata(dev);

	if (!pm_suspend_via_firmware() || helper->idle_late)
		return 0;
	return apple_rtkit_helper_ap_idle(helper);
}

static int __maybe_unused apple_rtkit_helper_suspend_late(struct device *dev)
{
	struct apple_rtkit_helper *helper = dev_get_drvdata(dev);

	if (!pm_suspend_via_firmware() || !helper->idle_late)
		return 0;
	return apple_rtkit_helper_ap_idle(helper);
}

static void apple_rtkit_helper_sleep_end(struct apple_rtkit_helper *helper)
{
	if (!helper->rtk) {
		helper->idle_unanswered = false;
		helper->idle_pending = false;
		helper->ap_idle = false;
		return;
	}
	if (helper->idle_unanswered) {
		bool late = !apple_rtkit_is_running(helper->rtk);

		helper->idle_unanswered = false;
		dev_info(helper->dev, "after the unanswered idle notice: %s\n",
			 late ? "its answer came late, sending AP on" :
				"still no answer, nothing sent");
		helper->ap_idle = late;
		/* Its answer may still come: the next sleep looks again before sending another. */
		helper->idle_pending = !late;
	}
	apple_rtkit_helper_ap_on(helper);
}

/* A sleep refused before this device's .suspend never calls its .resume. */
static void __maybe_unused apple_rtkit_helper_complete(struct device *dev)
{
	apple_rtkit_helper_sleep_end(dev_get_drvdata(dev));
}

/* The PM core calls no .complete after a failed .prepare: end that sleep here. */
static int apple_rtkit_helper_pm_notify(struct notifier_block *nb, unsigned long action,
					void *data)
{
	struct apple_rtkit_helper *helper = container_of(nb, struct apple_rtkit_helper, pm_nb);

	if (action == PM_POST_SUSPEND && helper->idle_unanswered)
		apple_rtkit_helper_sleep_end(helper);
	return NOTIFY_DONE;
}

static void apple_rtkit_helper_pm_unregister(void *data)
{
	struct apple_rtkit_helper *helper = data;

	if (!helper->pm_registered)
		return;
	helper->pm_registered = false;
	unregister_pm_notifier(&helper->pm_nb);
}

static int apple_rtkit_helper_pm_register(struct apple_rtkit_helper *helper)
{
	int ret;

	helper->pm_nb.notifier_call = apple_rtkit_helper_pm_notify;
	ret = register_pm_notifier(&helper->pm_nb);
	if (ret)
		return ret;
	helper->pm_registered = true;
	return devm_add_action_or_reset(helper->dev, apple_rtkit_helper_pm_unregister, helper);
}

static int __maybe_unused apple_rtkit_helper_suspend(struct device *dev)
{
	struct apple_rtkit_helper *helper = dev_get_drvdata(dev);

	/*
	 * A firmware-driven suspend keeps this coprocessor running. It hears the
	 * AP's power state and nothing else, so an adopted session stays live.
	 * That is measured on T8140 and unverified on other SoCs.
	 */
	if (pm_suspend_via_firmware())
		return apple_rtkit_helper_ap_idle(helper);

	if (helper->adopted && pm_suspend_target_state != PM_SUSPEND_TO_IDLE)
		return -EBUSY;
	/*
	 * An adopted session (apple,rtkit-handoff) was handed over running
	 * because it cannot be restarted, whatever the board.
	 */
	if (!helper->adopted)
		return 0;
	if (!helper->rtk)
		return -ENODEV;
	if (!(readl(helper->asc_base + APPLE_ASC_CPU_CONTROL) & APPLE_ASC_CPU_CONTROL_RUN))
		return -EHOSTDOWN;
	/* mtp-live-v1 cannot be restarted: keep its ASC suppliers awake. */
	device_set_awake_path(dev);
	dev_dbg(dev, "adopted MTP s2idle: retaining ASC RUN and firmware session\n");
	return 0;
}

static int __maybe_unused apple_rtkit_helper_resume(struct device *dev)
{
	struct apple_rtkit_helper *helper = dev_get_drvdata(dev);

	/* After a firmware-driven suspend's idle notice; nothing otherwise. */
	apple_rtkit_helper_ap_on(helper);
	if (!helper->adopted)
		return 0;
	if (!helper->rtk)
		return -ENODEV;
	if (!(readl(helper->asc_base + APPLE_ASC_CPU_CONTROL) & APPLE_ASC_CPU_CONTROL_RUN)) {
		dev_err(dev, "adopted MTP lost ASC RUN; refusing firmware restart\n");
		return -EHOSTDOWN;
	}
	dev_dbg(dev, "adopted MTP s2idle: ASC RUN retained, no INIT\n");
	return 0;
}

/*
 * What the boot kernel of a resume from disk leaves for the restored kernel
 * about a session it started itself: the shared buffers the firmware holds.
 */
struct apple_rtkit_helper_hib {
	u32 count;
	u32 reserved;
	struct apple_rtkit_buffer_desc buf[APPLE_RTKIT_BUF_COUNT];
};

static_assert(sizeof(struct apple_rtkit_helper_hib) <= APPLE_RTKIT_HIB_HANDOFF_MAX);

static void apple_rtkit_helper_hib_tag(struct device *dev, char *tag, size_t len)
{
	snprintf(tag, len, "rtkh:%s", dev_name(dev));
}

/*
 * Hibernation of an adopted session. The image is written while the firmware
 * keeps running; its buffers live in SRAM or in no-map reserved RAM, so they
 * are not part of the image and the host side has nothing to quiesce. The
 * restore re-adopts the instance the boot loader started for the resume boot,
 * exactly as probe adopted the first one.
 *
 * A session this driver started itself is left running as well: the MTP
 * firmware does not come back from QUIESCED (it does not answer the endpoint
 * discovery of the next start). When this is the boot kernel of a resume from
 * disk (it started MTP so that the disk passphrase can be typed), it hands
 * the running firmware to the image: mailbox RX is held, so that what the
 * firmware sends now stays queued for the restored kernel, the messages
 * already received are handled, and the shared buffers are described for the
 * restored kernel, which can only take the session over if its own buffers
 * sit at the same IOVAs (the firmware keeps writing to the IOVAs it was
 * given, and after the restore the DART translates them through the image's
 * page tables).
 */
static int apple_rtkit_helper_freeze(struct device *dev)
{
	struct apple_rtkit_helper *helper = dev_get_drvdata(dev);
	struct apple_rtkit_helper_hib rec = {};
	char tag[32];
	int n, ret;

	helper->readopted = false;
	helper->halted_underneath = false;
	if (helper->adopted || !apple_rtkit_hib_restoring())
		return 0;
	if (!apple_rtkit_helper_cpu_running(helper) ||
	    !apple_rtkit_is_running(helper->rtk))
		return 0;

	apple_rtkit_hold_rx(helper->rtk);
	apple_rtkit_flush_rx(helper->rtk);
	helper->rx_held = true;

	n = apple_rtkit_describe_buffers(helper->rtk, rec.buf, ARRAY_SIZE(rec.buf));
	if (n < 0) {
		dev_warn(dev, "resume from disk: cannot describe the RTKit buffers: %d\n", n);
		return 0;
	}
	rec.count = n;
	apple_rtkit_helper_hib_tag(dev, tag, sizeof(tag));
	ret = apple_rtkit_hib_handoff_put(tag, &rec, sizeof(rec));
	if (ret)
		dev_warn(dev, "resume from disk: no hand-off record for the image: %d\n", ret);
	else
		dev_dbg(dev, "resume from disk: RTKit session left running for the image (%d buffers)\n",
			n);
	return 0;
}

static int apple_rtkit_helper_thaw(struct device *dev)
{
	struct apple_rtkit_helper *helper = dev_get_drvdata(dev);
	char tag[32];

	/* The jump into the image failed: this kernel keeps the session. */
	if (helper->rx_held) {
		helper->rx_held = false;
		apple_rtkit_helper_hib_tag(dev, tag, sizeof(tag));
		apple_rtkit_hib_handoff_drop(tag);
		apple_rtkit_resume_rx(helper->rtk);
	}
	return 0;
}

/*
 * A session this driver started itself, after a resume from disk. Taken over
 * in place when the boot kernel left it running and its buffers match ours;
 * otherwise left as before (stale until the driver is reloaded).
 */
static int apple_rtkit_helper_restore_own(struct apple_rtkit_helper *helper)
{
	struct device *dev = helper->dev;
	struct apple_rtkit_helper_hib rec = {}, own = {};
	char tag[32];
	int i, n, ret;

	apple_rtkit_helper_hib_tag(dev, tag, sizeof(tag));
	ret = apple_rtkit_hib_handoff_take(tag, &rec, sizeof(rec));
	if (ret < 0) {
		if (apple_rtkit_helper_cpu_running(helper)) {
			dev_warn(dev, "resume from disk: co-processor runs without a hand-off from the boot kernel (%d): not taken over\n",
				 ret);
		} else {
			helper->halted_underneath = true;
			dev_dbg(dev, "resume from disk: self-started RTKit session left for a reload\n");
		}
		return 0;
	}
	if (!apple_rtkit_helper_cpu_running(helper)) {
		helper->halted_underneath = true;
		dev_warn(dev, "resume from disk: hand-off present but the co-processor is halted: not taken over\n");
		return 0;
	}

	n = apple_rtkit_describe_buffers(helper->rtk, own.buf, ARRAY_SIZE(own.buf));
	own.count = n < 0 ? 0 : n;
	if (n < 0 || rec.count > ARRAY_SIZE(rec.buf) || own.count != rec.count ||
	    memcmp(own.buf, rec.buf, rec.count * sizeof(rec.buf[0]))) {
		dev_err(dev, "resume from disk: RTKit buffers of the boot kernel differ from the image's: not taken over\n");
		for (i = 0; i < min_t(u32, rec.count, ARRAY_SIZE(rec.buf)); i++)
			dev_err(dev, "  boot  kind %u iova %#llx size %#llx\n",
				rec.buf[i].kind, rec.buf[i].iova, rec.buf[i].size);
		for (i = 0; i < own.count; i++)
			dev_err(dev, "  image kind %u iova %#llx size %#llx\n",
				own.buf[i].kind, own.buf[i].iova, own.buf[i].size);
		return 0;
	}

	ret = apple_rtkit_readopt(helper->rtk);
	if (ret) {
		dev_err(dev, "resume from disk: RTKit session not taken over: %d\n", ret);
		return 0;
	}
	helper->readopted = true;
	dev_dbg(dev, "resume from disk: took over the RTKit session the boot kernel started (%d buffers at the same IOVAs)\n",
		n);
	return 0;
}

static int apple_rtkit_helper_restore(struct device *dev)
{
	struct apple_rtkit_helper *helper = dev_get_drvdata(dev);
	struct apple_rtkit_inherited_buffer buffers[APPLE_RTKIT_HELPER_MAX_BUFFERS] = {};
	struct apple_rtkit *old, *rtk;
	int count, live;

	if (!helper->adopted)
		return apple_rtkit_helper_restore_own(helper);

	/*
	 * The restored tree still carries the handoff the image's boot stage
	 * wrote. The resume boot's loader hands the same firmware over at the
	 * same SRAM and no-map addresses (the inventory comes from the firmware
	 * carveouts, not from the kernel allocator), so re-read it and check
	 * that a CPU is running behind it.
	 */
	live = apple_rtkit_helper_live(helper);
	if (live < 0) {
		dev_err(dev, "hibernation restore: invalid live RTKit handoff: %d\n", live);
		return live;
	}
	if (!live) {
		dev_err(dev, "hibernation restore: no live RTKit session to re-adopt\n");
		return -ENODEV;
	}
	count = apple_rtkit_helper_inherit_buffers(helper, buffers);
	if (count < 0) {
		dev_err(dev, "hibernation restore: invalid inherited RTKit buffers: %d\n", count);
		return count;
	}

	/* As at probe, before the new session's RX starts. */
	helper->strict_buffers = count > 0 ||
		apple_rtkit_helper_retained_mtp(dev->of_node);

	/*
	 * Discard PM idle-notice state from the pre-hibernation session and
	 * release its RTKit instance before re-adopting so the mailbox RX
	 * handler and cookie are free for the new session.
	 */
	helper->ap_idle = false;
	helper->idle_unanswered = false;
	helper->idle_pending = false;
	if (helper->rtk) {
		old = helper->rtk;
		helper->rtk = NULL;
		apple_rtkit_helper_free_retaining(old);
	}

	rtk = apple_rtkit_helper_init_adopted(dev, helper, buffers, count);
	if (IS_ERR(rtk)) {
		dev_err(dev, "hibernation restore: failed to re-adopt RTKit: %pe\n", rtk);
		return PTR_ERR(rtk);
	}

	helper->rtk = rtk;
	dev_dbg(dev, "re-adopted the running RTKit session after hibernation (%d retained buffers)\n",
		count);
	return 0;
}

static const struct dev_pm_ops apple_rtkit_helper_pm_ops = {
	.prepare = pm_sleep_ptr(apple_rtkit_helper_prepare),
	.suspend_late = pm_sleep_ptr(apple_rtkit_helper_suspend_late),
	.complete = pm_sleep_ptr(apple_rtkit_helper_complete),
	.suspend = pm_sleep_ptr(apple_rtkit_helper_suspend),
	.resume = pm_sleep_ptr(apple_rtkit_helper_resume),
	.freeze = pm_sleep_ptr(apple_rtkit_helper_freeze),
	.poweroff = pm_sleep_ptr(apple_rtkit_helper_freeze),
	.thaw = pm_sleep_ptr(apple_rtkit_helper_thaw),
	.restore = pm_sleep_ptr(apple_rtkit_helper_restore),
};

static const struct of_device_id apple_rtkit_helper_of_match[] = {
	{ .compatible = "apple,rtk-helper-asc4" },
	/* J613/J615 25G83 DTs omit the generic fallback (see t8122-j613-25g83.dts). */
	{ .compatible = "apple,t8122-rtk-helper-asc4" },
	{},
};
MODULE_DEVICE_TABLE(of, apple_rtkit_helper_of_match);

static struct platform_driver apple_rtkit_helper_driver = {
	.driver = {
		.name = "rtkit-helper",
		.of_match_table = apple_rtkit_helper_of_match,
		/* The live MTP input session is announced only once per boot. */
		.suppress_bind_attrs = true,
		.pm = pm_sleep_ptr(&apple_rtkit_helper_pm_ops),
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe = apple_rtkit_helper_probe,
	.remove = apple_rtkit_helper_remove,
};
module_platform_driver(apple_rtkit_helper_driver);

MODULE_AUTHOR("Hector Martin <marcan@marcan.st>");
MODULE_LICENSE("Dual MIT/GPL");
MODULE_DESCRIPTION("Apple RTKit helper driver");

#if IS_ENABLED(CONFIG_APPLE_RTKIT_HELPER_KUNIT_TEST)
#include "rtkit-helper-test.c"
#endif
