// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * The GPU's power state word across a system sleep. The domain is always on as far
 * as genpd knows, so nothing else lowers it. The word and its parent come from the
 * device tree.
 */
#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/mm.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_reserved_mem.h>
#include <linux/regmap.h>
#include <linux/reset.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/soc/apple/dcp-v27-sleep.h>
#include <linux/soc/apple/mailbox.h>
#include <linux/soc/apple/pmgr-pwrstate.h>
#include <linux/soc/apple/pmp-report.h>
#include <linux/soc/apple/rtkit.h>
#include <linux/soc/apple/sleep.h>
#include <linux/suspend.h>

#include "fabric_sleep.h"
#include "sleep.h"

#define PS_AUTO_ENABLE		BIT(28)
#define PS_AUTO			GENMASK(27, 24)
#define PS_MIN			GENMASK(19, 16)
#define PS_BUSY			BIT(11)
#define PS_FLAGS		GENMASK(9, 8)
#define PS_ACTUAL		GENMASK(7, 4)
#define PS_TARGET		GENMASK(3, 0)
#define PS_ACTIVE		0xf
#define PS_POLL_US		100
#define PS_TIMEOUT_US		50000

/* In the "sgx" range, as regs.rs has them. */
#define SGX_GATING		0xd06030
#define SGX_GATING_HOLD		BIT(2)
#define SGX_BRIDGE		0x1000104
#define SGX_BRIDGE_WORDS	2
#define SGX_BRIDGE_ENABLE	BIT(0)

#define ASC_CPU_STATUS		0x4
/* Where the ASC's own registers hold the CPU's control: G16. */
#define ASC_CPU_CONTROL		0x44
#define ASC_CPU_CONTROL_RUN	BIT(4)

/* Only the M5 boards with a deep sleep need a wrapped provider translation here: those whose
 * device tree describes it. Other G17 clients retain their established direct-domain methods
 * below.
 */
static bool asahi_g17_m5_provider(struct device *dev)
{
	return apple_t6050_sleep_described() &&
	       (of_device_is_compatible(dev->of_node, "apple,agx-g17s") ||
		of_device_is_compatible(dev->of_node, "apple,agx-t6050"));
}

static bool asahi_g17_m5_zero_cells(struct device_node *np)
{
	u32 cells;

	return of_device_is_available(np) &&
	       of_property_count_u32_elems(np, "#power-domain-cells") == 1 &&
	       !of_property_read_u32(np, "#power-domain-cells", &cells) && !cells;
}

static int asahi_g17_m5_dependency(struct device_node *np, struct device_node **out)
{
	struct of_phandle_args args;
	int ret;

	if (of_count_phandle_with_args(np, "power-domains", "#power-domain-cells") != 1)
		return -EINVAL;
	ret = of_parse_phandle_with_args(np, "power-domains", "#power-domain-cells", 0, &args);
	if (ret)
		return ret;
	if (args.args_count || !asahi_g17_m5_zero_cells(args.np)) {
		of_node_put(args.np);
		return -EINVAL;
	}
	*out = args.np;
	return 0;
}

/* Report reg is an entry identity. Its ONLY dependency supplies the power word. */
static int asahi_g17_m5_report_power(struct device_node *np, struct device_node **power)
{
	struct device_node *parent;
	u32 id;
	int ret = -EINVAL;

	if (!of_device_is_compatible(np, "apple,t6050-pmp-v2-report-entry") ||
	    !asahi_g17_m5_zero_cells(np) ||
	    of_property_count_u32_elems(np, "reg") != 1 ||
	    of_property_read_u32(np, "reg", &id) || id >= 64)
		return -EINVAL;
	parent = of_get_parent(np);
	if (parent && of_device_is_available(parent) &&
	    of_device_is_compatible(parent, "apple,t6050-pmp-v2-report"))
		ret = asahi_g17_m5_dependency(np, power);
	of_node_put(parent);
	return ret;
}

/* Referenced output nodes; metadata only, no request or power transition. */
static int asahi_g17_m5_nodes(struct device *dev, struct device_node **power,
			    struct device_node **request, u32 *offset)
{
	struct device_node *np = NULL, *report = NULL, *parent = NULL;
	struct device_node *explicit = NULL, *dep = NULL;
	struct resource res;
	u32 reg[2];
	int ret;

	*power = *request = NULL;
	ret = asahi_g17_m5_dependency(dev->of_node, &np);
	if (ret)
		return ret;
	if (of_device_is_compatible(np, "apple,t6050-pmp-v2-report-entry")) {
		report = np;
		np = NULL;
		ret = asahi_g17_m5_report_power(report, &np);
		if (ret)
			goto out;
	}
	ret = -EINVAL;
	if (!of_device_is_compatible(np, "apple,t6050-pmgr-pwrstate") ||
	    !asahi_g17_m5_zero_cells(np) ||
	    of_property_count_u32_elems(np, "reg") != 2 ||
	    of_property_read_u32_array(np, "reg", reg, 2) ||
	    reg[1] != sizeof(u32) || (reg[0] & 3))
		goto out;
	parent = of_get_parent(np);
	if (!parent || !of_device_is_available(parent) ||
	    !of_device_is_compatible(parent, "apple,t6050-pmgr") ||
	    !of_device_is_compatible(parent, "syscon") ||
	    of_address_to_resource(parent, 0, &res) || !(res.flags & IORESOURCE_MEM) ||
	    res.end < res.start || resource_size(&res) < sizeof(u32) ||
	    reg[0] > resource_size(&res) - sizeof(u32))
		goto out;
	if (of_property_present(dev->of_node, "apple,pmp-report-entry")) {
		if (of_property_count_u32_elems(dev->of_node, "apple,pmp-report-entry") != 1)
			goto out;
		explicit = of_parse_phandle(dev->of_node, "apple,pmp-report-entry", 0);
		if (!explicit || (report && explicit != report))
			goto out;
		ret = asahi_g17_m5_report_power(explicit, &dep);
		if (ret)
			goto out;
		ret = -EINVAL;
		if (dep != np)
			goto out;
		if (!report)
			report = of_node_get(explicit);
	}
	*offset = reg[0];
	*power = np;
	*request = report;
	np = report = NULL;
	ret = 0;
out:
	of_node_put(np);
	of_node_put(report);
	of_node_put(parent);
	of_node_put(explicit);
	of_node_put(dep);
	return ret;
}

/* The PMP's request for the GPU, where the device tree names one. */
int asahi_g17_pmp_request(struct device *dev, bool enable)
{
	struct device_node *np;
	int ret;

	if (asahi_g17_m5_provider(dev)) {
		struct device_node *power;
		u32 offset;

		ret = asahi_g17_m5_nodes(dev, &power, &np, &offset);
		if (ret)
			return ret;
		of_node_put(power);
	} else {
		np = of_parse_phandle(dev->of_node, "apple,pmp-report-entry", 0);
	}
	if (!np)
		return 0;
	ret = apple_pmp_report_entry_request(np, enable);
	of_node_put(np);

	return ret;
}

/*
 * The node of the GPU's power state word. Where the GPU's first power domain is its PMP
 * report entry (a small index for a reg, under the PMP), as in the J616C device tree the
 * bring-up runs, the word is that entry's own domain.
 */
static struct device_node *asahi_g17_ps_node(struct device *dev)
{
	struct device_node *np, *next;

	np = of_parse_phandle(dev->of_node, "power-domains", 0);
	if (np && of_device_is_compatible(np, "apple,t6000-pmp-v2-report-entry")) {
		next = of_parse_phandle(np, "power-domains", 0);
		of_node_put(np);
		np = next;
	}
	return np;
}

static int asahi_g17_power_node(struct device *dev, struct device_node **np, u32 *offset)
{
	int ret;

	if (asahi_g17_m5_provider(dev)) {
		struct device_node *request;

		ret = asahi_g17_m5_nodes(dev, np, &request, offset);
		if (!ret)
			of_node_put(request);
		return ret;
	}
	*np = asahi_g17_ps_node(dev);
	if (!*np)
		return -EINVAL;
	ret = of_property_read_u32(*np, "reg", offset);
	if (ret) {
		of_node_put(*np);
		*np = NULL;
	}
	return ret;
}

static int asahi_g17_ps_map(struct device *dev, struct device_node **np,
			    struct regmap **regmap, u32 *offset)
{
	int ret;

	ret = asahi_g17_power_node(dev, np, offset);
	if (ret)
		return ret;
	*regmap = (*np)->parent ? syscon_node_to_regmap((*np)->parent) : ERR_PTR(-EINVAL);
	return PTR_ERR_OR_ZERO(*regmap);
}

static int asahi_g17_ps(struct device *dev, struct regmap **regmap, u32 *offset)
{
	struct device_node *np __free(device_node) = NULL;

	return asahi_g17_ps_map(dev, &np, regmap, offset);
}

/* Automatic power management off. Returns the word as it was in @saved. */
int asahi_g17_power_auto_off(struct device *dev, u32 *saved)
{
	struct regmap *regmap;
	u32 offset;
	int ret;

	ret = asahi_g17_ps(dev, &regmap, &offset);
	if (ret)
		return ret;
	ret = regmap_read(regmap, offset, saved);
	if (ret)
		return ret;

	return regmap_write(regmap, offset, *saved & ~(PS_AUTO_ENABLE | PS_BUSY | PS_FLAGS));
}

/* The target off, then wait for the domain to finish going off. */
int asahi_g17_power_lower(struct device *dev)
{
	struct regmap *regmap;
	u32 offset, val, cur;
	int ret;

	ret = asahi_g17_ps(dev, &regmap, &offset);
	if (ret)
		return ret;
	ret = regmap_read(regmap, offset, &val);
	if (ret)
		return ret;

	ret = regmap_write(regmap, offset,
			   (val & ~(PS_AUTO_ENABLE | PS_BUSY | PS_FLAGS | PS_TARGET)) | PS_FLAGS);
	if (ret)
		return ret;

	ret = regmap_read_poll_timeout(regmap, offset, cur,
				       !(cur & (PS_ACTUAL | PS_TARGET | PS_BUSY | PS_AUTO_ENABLE)),
				       PS_POLL_US, PS_TIMEOUT_US);
	dev_dbg(dev, "GPU domain %#x, now %#x\n", val, cur);

	return ret;
}

/*
 * The automatic state to raise with: apple,sleep-ps-auto if the DT has it, else the saved one.
 *
 * The floor (bits 19:16) as well, from apple,sleep-ps-min if the DT has it. The sleep
 * controller's wake replay writes the GFX word whole, with a zero floor, so restore the
 * saved floor. The boot's word has floor 4, and the domain idles at state 4
 * between jobs. With floor 0 it goes fully off between jobs after every wake instead, and a
 * long-lived client's compute kick then occasionally never starts.
 */
static u32 asahi_g17_ps_on(struct device *dev, u32 val, u32 saved)
{
	u32 ps_auto, ps_min;

	val &= ~(PS_AUTO_ENABLE | PS_AUTO | PS_BUSY | PS_FLAGS | PS_ACTUAL | PS_TARGET);
	if (!of_property_read_u32(dev->of_node, "apple,sleep-ps-min", &ps_min))
		val = (val & ~PS_MIN) | FIELD_PREP(PS_MIN, ps_min & 0xf);
	else
		val = (val & ~PS_MIN) | (saved & PS_MIN);

	if (!of_property_read_u32(dev->of_node, "apple,sleep-ps-auto", &ps_auto))
		return val | FIELD_PREP(PS_AUTO, ps_auto) | FIELD_PREP(PS_TARGET, PS_ACTIVE);
	return val | (saved & PS_AUTO) | FIELD_PREP(PS_TARGET, PS_ACTIVE);
}

/* An auto-idled domain can answer SGX accesses without a forced raise. */
static bool asahi_g17_power_live(u32 word)
{
	return !(word & PS_BUSY) && FIELD_GET(PS_TARGET, word) == PS_ACTIVE &&
	       (FIELD_GET(PS_ACTUAL, word) == PS_ACTIVE || (word & PS_AUTO_ENABLE));
}

/*
 * The firmware can rebuild its root while the shared L2 still names the
 * previous driver's leaves. Some DTs reserve it outside memory-region.
 */
int asahi_g17_boot_l2(struct resource *res)
{
	struct device_node *np __free(device_node) = NULL;
	struct reserved_mem *mem;
	phys_addr_t offset;

	np = of_find_node_by_path("/reserved-memory/uat-l2-pagetables");
	if (!np)
		return 0;
	if (!of_device_is_available(np) || of_property_read_bool(np, "reusable") ||
	    of_property_count_u32_elems(np, "reg") != of_n_addr_cells(np) + of_n_size_cells(np))
		return -EINVAL;
	mem = of_reserved_mem_lookup(np);
	if (!mem || !mem->base || !IS_ALIGNED(mem->base, SZ_16K) || mem->size != SZ_16K)
		return -EINVAL;

	/* The linear-map UAT walker needs struct pages for this reservation. */
	if (!of_property_read_bool(np, "no-map")) {
		if (!IS_ALIGNED(mem->base, PAGE_SIZE) || !IS_ALIGNED(mem->size, PAGE_SIZE))
			return -EINVAL;
		for (offset = 0; offset < mem->size; offset += PAGE_SIZE) {
			unsigned long pfn = PHYS_PFN(mem->base + offset);

			if (!pfn_valid(pfn) || !page_is_ram(pfn) ||
			    !PageReserved(pfn_to_page(pfn)))
				return -EINVAL;
		}
	}

	*res = DEFINE_RES_MEM(mem->base, mem->size);
	return 1;
}

/* Return one for a domain this probe raised, zero for a live handoff. */
int asahi_g17_power_for_probe(struct device *dev)
{
	struct device_node *np __free(device_node) = NULL;
	struct regmap *regmap;
	u32 offset, word, saved;
	bool live;
	int ret;

	ret = asahi_g17_ps_map(dev, &np, &regmap, &offset);
	if (ret)
		return ret;
	ret = regmap_read(regmap, offset, &word);
	if (ret)
		return ret;
	dev_info(dev, "GPU domain at probe: %#x\n", word);
	live = asahi_g17_power_live(word);
	/* Only a deliberately lowered domain is ours to bring back. */
	if (!live && (word & (PS_BUSY | PS_TARGET | PS_ACTUAL | PS_AUTO_ENABLE)))
		return -EIO;

	ret = apple_pmgr_ps_handoff(np, live ? word : 0, &saved);
	if (ret)
		return dev_err_probe(dev, ret, "GPU power handoff unavailable\n");
	if (live)
		return 0;

	ret = asahi_g17_power_raise(dev, saved);
	if (!ret)
		ret = regmap_read(regmap, offset, &word);
	if (!ret) {
		dev_info(dev, "GPU domain raised: %#x\n", word);
		ret = asahi_g17_power_auto_on(dev, saved);
	}
	if (!ret)
		ret = asahi_g17_pmp_request(dev, true);
	if (!ret)
		ret = regmap_read(regmap, offset, &word);
	if (!ret && !asahi_g17_power_live(word))
		ret = -EIO;
	if (ret) {
		/* Even a timed-out raise may have changed the target. */
		asahi_g17_power_off_after_stop(dev);
		apple_pmgr_ps_invalidate_handoff(np);
		return dev_err_probe(dev, ret, "GPU domain restore failed\n");
	}
	dev_info(dev, "GPU domain restored: %#x (saved %#x)\n", word, saved);
	return 1;
}

/*
 * Reset the coprocessor behind the GPU's mailbox. Its processors stopped, but a
 * stopped processor resumes where it stopped: only a reset makes the next start
 * boot the firmware from its vector. A mailbox without a reset has none to give.
 */
static int asahi_g17_asc_reset(struct device *dev)
{
	struct reset_control *reset;
	struct device_node *np;
	int ret;

	np = of_parse_phandle(dev->of_node, "mboxes", 0);
	if (!np)
		return -ENODEV;
	reset = of_reset_control_get_optional_exclusive(np, NULL);
	if (IS_ERR(reset)) {
		of_node_put(np);
		return PTR_ERR(reset);
	}
	if (!reset) {
		of_node_put(np);
		return -EOPNOTSUPP;
	}
	ret = reset_control_reset(reset);
	reset_control_put(reset);
	of_node_put(np);
	return ret;
}

/* Both ASCs have stopped. Only reset or a confirmed power-off makes their RAM reusable. */
bool asahi_g17_power_off_after_stop(struct device *dev)
{
	int reset, request, automatic, lower;
	u32 saved;

	reset = asahi_g17_asc_reset(dev);
	request = asahi_g17_pmp_request(dev, false);
	/* The PMP may still access GPU counters until withdrawal succeeds. */
	automatic = request ? -ECANCELED : asahi_g17_power_auto_off(dev, &saved);
	lower = automatic ? -ECANCELED : asahi_g17_power_lower(dev);
	dev_info(dev, "GPU domain at stop: reset=%d PMP=%d auto=%d lower=%d\n",
		 reset, request, automatic, lower);
	if (lower) {
		struct device_node *np;
		u32 offset;

		/* Never accept a partially stopped device as a live boot handoff. */
		if (!asahi_g17_power_node(dev, &np, &offset)) {
			apple_pmgr_ps_invalidate_handoff(np);
			of_node_put(np);
		}
		dev_err(dev, "GPU power-off failed (%d), reload unsafe\n", lower);
	}
	return !reset || !lower;
}

static void asahi_g16_fabric_restore(struct device *dev);

/* The target on, and wait for it. */
int asahi_g17_power_raise(struct device *dev, u32 saved)
{
	struct regmap *regmap;
	u32 offset, val, cur;
	int ret;

	ret = asahi_g17_ps(dev, &regmap, &offset);
	if (ret)
		return ret;
	ret = regmap_read(regmap, offset, &val);
	if (ret)
		return ret;
	dev_dbg(dev, "GPU domain before raising it: %#x\n", val);

	ret = regmap_write(regmap, offset, asahi_g17_ps_on(dev, val, saved));
	if (ret)
		return ret;

	ret = regmap_read_poll_timeout(regmap, offset, cur,
				       FIELD_GET(PS_ACTUAL, cur) == PS_ACTIVE,
				       PS_POLL_US, PS_TIMEOUT_US);
	if (!ret)
		asahi_g16_fabric_restore(dev);
	return ret;
}

/* Automatic power management as it was. */
int asahi_g17_power_auto_on(struct device *dev, u32 saved)
{
	struct regmap *regmap;
	u32 offset, val;
	int ret;

	ret = asahi_g17_ps(dev, &regmap, &offset);
	if (ret)
		return ret;
	ret = regmap_read(regmap, offset, &val);
	if (ret)
		return ret;

	ret = regmap_write(regmap, offset,
			   asahi_g17_ps_on(dev, val, saved) | (saved & PS_AUTO_ENABLE));
	/* The word as the wake leaves it, its floor included (bits 19:16). */
	if (!ret && !regmap_read(regmap, offset, &val))
		dev_info(dev, "GPU domain after the wake: %#x (floor %lu, saved %#x)\n", val,
			 FIELD_GET(PS_MIN, val), saved);
	return ret;
}

/*
 * What the sleep's commit needs to stop the GPU with interrupts off, taken in .prepare, and
 * what it saw, for the log after the sleep.
 */
struct asahi_g17_commit {
	struct device *dev;
	unsigned int count;
	struct apple_rtkit *rtk[2];
	struct apple_mbox *mbox[2];
	void __iomem *cpu[2];
	void __iomem *gating;
	void __iomem *bridge;
	void __iomem *ps;
	struct device_node *request;

	bool ran, request_owned;
	bool g16_sram_saved;
	int idle[2];
	unsigned int idle_us[2];
	u32 status[2];
	u32 words[SGX_BRIDGE_WORDS + 1];
	int request_ret;
	u32 saved;
	u32 lowered;
	int lower_ret;
	/* The domain at the start of the stop, and the raise to full power before any ASC access */
	u32 entry;
	int raise_ret;
	/* Whether the stop raises the domain first (asahi_g17_commit_raises()) */
	bool raise;
	/* Whether .prepare disabled AUTO_ENABLE and raised ps_gfx (restored on unwind) */
	bool auto_disabled;
};

/*
 * Whether .prepare clears PS_AUTO_ENABLE and raises ps_gfx to PS_ACTIVE with
 * interrupts enabled before suspend_noirq / commit_stop touches ASC/RTKit/bridge
 * MMIO. Applies whenever the GPU DT specifies a non-zero sleep floor
 * (apple,sleep-ps-min) on non-M5 G17 SoCs where hardware AUTO_PM can auto-gate
 * ps_gfx below PS_ACTIVE before commit_stop runs.
 */
static bool asahi_g17_prepare_disables_auto(struct device *dev)
{
	return !asahi_g17_m5_provider(dev) &&
	       of_property_present(dev->of_node, "apple,sleep-ps-min");
}

/*
 * Whether the commit's stop raises the GPU's domain before it touches the coprocessor: on the
 * SoCs the raise was made for, the T8142 (J815: the GPU gates itself between frames and its
 * registers may not answer below full power). Elsewhere the stop goes straight
 * to the idle poll, as before the raise. On the T8140 (J700) the domain reads its target on
 * and nothing powered under automatic power at the commit (0x1000230f); a raise from there
 * times out with BUSY latched, the PMP's AP IDLE then goes unanswered, the sleep takes the
 * deep path and the PMP and GPU firmware don't come back from it.
 */
static bool asahi_g17_commit_raises(struct device *dev)
{
	return of_device_is_compatible(dev->of_node, "apple,agx-t8142");
}

/*
 * down() at the commit, every refusal behind it: both instances idled by polling, mailboxes
 * and run bits off, the gating hold, the PMP request withdrawn while the PMP still runs, then
 * the bridge and the domain. Told to idle, the firmware can't carry on, so the sleep goes on
 * whatever it answers.
 */
static int asahi_g17_commit_stop(void *data)
{
	struct asahi_g17_commit *c = data;
	unsigned int i;
	u32 val;

	c->ran = true;
	apple_sleep_note_sub(1);
	/*
	 * The GPU gates itself between frames (~95 times a second on J815), and at the commit its
	 * domain read 0x244 (actual 4, J815 boot 12505746): its coprocessor's and mailbox's
	 * registers may not answer there, and with interrupts off a stalled read ends at WD2 (J815
	 * boot 3c93d5a2: PMU note 0x44, the first commit stop). Bring it to full power first, as
	 * asahi_g17_power_raise() does, and keep the word from before for the resume. Only where
	 * asahi_g17_commit_raises() says so.
	 */
	if (c->raise) {
		c->entry = readl(c->ps);
		c->saved = c->entry;
		if (FIELD_GET(PS_ACTUAL, c->entry) != PS_ACTIVE) {
			writel(asahi_g17_ps_on(c->dev, c->entry, c->entry), c->ps);
			c->raise_ret = readl_poll_timeout_atomic(c->ps, val,
								 FIELD_GET(PS_ACTUAL, val) ==
								 PS_ACTIVE, 10, PS_TIMEOUT_US);
		}
	}
	apple_sleep_note_sub(2);
	if (c->raise_ret) {
		/* Its registers can't be trusted to answer: lower the domain only. */
		c->idle[0] = c->raise_ret;
		goto lower;
	}
	for (i = 0; i < c->count; i++)
		c->idle[i] = apple_rtkit_sleep_idle_polled(c->rtk[i], c->cpu[i], &c->idle_us[i]);
	apple_sleep_note_sub(3);
	for (i = 0; i < c->count; i++) {
		c->status[i] = readl(c->cpu[i] + ASC_CPU_STATUS);
		apple_rtkit_mailbox_recv_off(c->rtk[i]);
		if (c->mbox[i])
			apple_mbox_ascwrap_v6_stop_cpu_atomic(c->mbox[i]);
		else
			writel(readl(c->cpu[i]) & ~ASC_CPU_CONTROL_RUN, c->cpu[i]);
		if (!i && c->bridge)
			writel(readl(c->gating) | SGX_GATING_HOLD, c->gating);
	}
	apple_sleep_note_sub(4);
	c->request_ret = c->request ? apple_pmp_report_entry_withdraw_polled(c->request) : 0;
	apple_sleep_note_sub(5);

	/*
	 * Off automatic management, for the bridge (still at full power after a raise). Without
	 * the raise, the word for the resume is the one found here, after the idle.
	 */
	val = readl(c->ps);
	if (!c->raise && !c->auto_disabled)
		c->saved = val;
	writel(val & ~(PS_AUTO_ENABLE | PS_BUSY | PS_FLAGS), c->ps);
	if (c->bridge) {
		for (i = 0; i < SGX_BRIDGE_WORDS; i++)
			c->words[i] = readl(c->bridge + 4 * i);
		c->words[i] = readl(c->gating);
		for (i = 0; i < SGX_BRIDGE_WORDS; i++)
			writel(c->words[i] & ~SGX_BRIDGE_ENABLE, c->bridge + 4 * i);
	}
	apple_sleep_note_sub(6);
lower:
	val = readl(c->ps);
	writel((val & ~(PS_AUTO_ENABLE | PS_BUSY | PS_FLAGS | PS_TARGET)) | PS_FLAGS, c->ps);
	c->lower_ret = readl_poll_timeout_atomic(c->ps, c->lowered,
						 !FIELD_GET(PS_ACTUAL, c->lowered) &&
						 !(c->lowered & PS_BUSY),
						 10, PS_TIMEOUT_US);
	apple_sleep_note_sub(7);

	return (c->idle[0] || c->idle[1] || c->request_ret || c->lower_ret) ? 1 : 0;
}

/*
 * The M5 Pro's stop, made in the sleep's last steps, before the commit, and nothing else. GFX
 * then GFX1, each whole: AP IDLE, IOP IDLE and its ack, receiving off, the CPU's run bit off.
 * Then GFX's power word down. No PMP request, gating or bridge write.
 *
 * After a first sleep the domain runs under automatic power as it does under macOS: between
 * jobs its word has its target on, automatic power enabled and nothing powered, where the
 * boot's word never reads that low. That is an idle GPU whose firmware still runs, not a stopped
 * one: a stop that sends it no IDLE leaves firmware the wake cannot restart. macOS stops a
 * domain that is up, so the domain is taken out of automatic power and waited on first, and
 * the stop is the same from there.
 */
static int asahi_g17_m5_commit_stop(void *data)
{
	struct asahi_g17_commit *c = data;
	unsigned int i;
	u32 val, automatic;

	c->ran = true;
	/*
	 * With its domain off the first mailbox read here takes a synchronous external abort.
	 * With GFX off there is nothing to idle: report it and only lower the word.
	 */
	c->saved = readl(c->ps);
	dev_info(c->dev, "commit stop: GFX %#x\n", c->saved);
	automatic = c->saved & PS_AUTO_ENABLE;
	if (!FIELD_GET(PS_ACTUAL, c->saved) && automatic && FIELD_GET(PS_TARGET, c->saved)) {
		int ret;

		writel((c->saved & ~(PS_AUTO_ENABLE | PS_AUTO | PS_BUSY | PS_FLAGS | PS_ACTUAL |
				     PS_TARGET)) |
		       FIELD_PREP(PS_AUTO, PS_ACTIVE) | FIELD_PREP(PS_TARGET, PS_ACTIVE), c->ps);
		ret = readl_poll_timeout_atomic(c->ps, val,
						FIELD_GET(PS_ACTUAL, val) == PS_ACTIVE,
						10, PS_TIMEOUT_US);
		dev_info(c->dev, "commit stop: GFX idle under automatic power, raised for the stop: %#x (%d)\n",
			 val, ret);
		c->saved = val;
	}
	if (FIELD_GET(PS_ACTUAL, c->saved) != PS_ACTIVE &&
	    (!FIELD_GET(PS_ACTUAL, c->saved) || !automatic)) {
		/* Off, or not raised: its mailboxes can't be read. The wake will not restart it. */
		dev_warn(c->dev, "commit stop: GFX off (%#x), no idle sent: the GPU's firmware is not stopped for this sleep\n",
			 c->saved);
		c->idle[0] = c->idle[1] = -ENODEV;
	} else {
		for (i = 0; i < c->count; i++) {
			c->idle[i] = apple_rtkit_sleep_idle_polled(c->rtk[i], c->cpu[i],
								   &c->idle_us[i]);
			c->status[i] = readl(c->cpu[i] + ASC_CPU_STATUS);
			apple_rtkit_mailbox_recv_off(c->rtk[i]);
			apple_mbox_ascwrap_v6_stop_cpu_atomic(c->mbox[i]);
		}
		c->saved = readl(c->ps);
	}
	/* The wake puts automatic power back as the stop found it. */
	c->saved = (c->saved & ~PS_AUTO_ENABLE) | automatic;
	/*
	 * The GPU's PMP request (AGX, PTD request bit 15) goes before GFX does, as in the Neo's stop
	 * above: before the sleep the only PTD request left is ANS's. Left on here, the PMP's
	 * firmware crashes before its own stop (AP IDLE never echoed, a crashlog message instead).
	 */
	c->request_ret = c->request ? apple_pmp_report_entry_withdraw_polled(c->request) : 0;
	dev_info(c->dev, "commit stop: PMP request withdrawn: %d\n", c->request_ret);
	writel(c->saved & ~(PS_AUTO_ENABLE | PS_BUSY | PS_FLAGS), c->ps);
	val = readl(c->ps);
	writel((val & ~(PS_AUTO_ENABLE | PS_BUSY | PS_FLAGS | PS_TARGET)) | PS_FLAGS, c->ps);
	c->lower_ret = readl_poll_timeout_atomic(c->ps, c->lowered,
						 !FIELD_GET(PS_ACTUAL, c->lowered) &&
						 !(c->lowered & PS_BUSY),
						 10, PS_TIMEOUT_US);

	return (c->idle[0] || c->idle[1] || c->request_ret || c->lower_ret) ? 1 : 0;
}

static void __iomem *asahi_g17_map(struct device_node *np, const char *name, int index,
				   u32 offset, u32 size)
{
	struct resource res;

	if (name)
		index = of_property_match_string(np, "reg-names", name);
	if (index < 0 || of_address_to_resource(np, index, &res) ||
	    offset + size > resource_size(&res))
		return NULL;

	/* A posted write to a nonposted-mmio bus is not acknowledged as the bus requires. */
	if (res.flags & IORESOURCE_MEM_NONPOSTED)
		return ioremap_np(res.start + offset, size);
	return ioremap(res.start + offset, size);
}

static size_t asahi_g16_sram_restore_len;
static int asahi_g16_sram_save(struct device *dev, u64 offset, size_t save_len, size_t restore_len);

static DEFINE_MUTEX(asahi_g16_fabric_lock);
static struct {
	struct device *dev;
	void __iomem *io;
	struct asahi_g16_fabric_snapshot snap;
} asahi_g16_fabric;

static void asahi_g16_fabric_release(void *data)
{
	struct device *dev = data;

	mutex_lock(&asahi_g16_fabric_lock);
	if (asahi_g16_fabric.dev == dev) {
		if (asahi_g16_fabric.io)
			iounmap(asahi_g16_fabric.io);
		memset(&asahi_g16_fabric, 0, sizeof(asahi_g16_fabric));
	}
	mutex_unlock(&asahi_g16_fabric_lock);
}

/*
 * Capture the boot-programmed AGX fabric (GFXCAXI2AF) tunables once while
 * ps_gfx is held active with auto-PM disabled. No-op when the GPU's "sgx"
 * window does not cover SGX_AGX_FABRIC (e.g. 16 MiB windows).
 */
static void asahi_g16_fabric_save(struct device *dev, void __iomem *ps)
{
	u32 orig, cur;
	bool held = false;
	int ret;

	mutex_lock(&asahi_g16_fabric_lock);
	if (asahi_g16_fabric.snap.valid && asahi_g16_fabric.dev == dev)
		goto out_unlock;

	if (asahi_g16_fabric.dev && asahi_g16_fabric.dev != dev) {
		if (asahi_g16_fabric.io)
			iounmap(asahi_g16_fabric.io);
		memset(&asahi_g16_fabric, 0, sizeof(asahi_g16_fabric));
	}

	if (!asahi_g16_fabric.io) {
		void __iomem *io = asahi_g17_map(dev->of_node, "sgx", 0,
						 SGX_AGX_FABRIC,
						 SGX_AGX_FABRIC_SIZE);
		if (!io)
			goto out_unlock;
		ret = devm_add_action(dev, asahi_g16_fabric_release, dev);
		if (ret) {
			iounmap(io);
			goto out_unlock;
		}
		asahi_g16_fabric.io = io;
		asahi_g16_fabric.dev = dev;
	}

	orig = readl(ps);
	if (FIELD_GET(PS_TARGET, orig) != PS_ACTIVE)
		goto out_unlock;

	if ((orig & PS_AUTO_ENABLE) || FIELD_GET(PS_ACTUAL, orig) != PS_ACTIVE) {
		writel(asahi_g17_ps_on(dev, orig, orig), ps);
		ret = readl_poll_timeout(ps, cur,
					 FIELD_GET(PS_ACTUAL, cur) == PS_ACTIVE &&
					 !(cur & PS_BUSY),
					 PS_POLL_US, PS_TIMEOUT_US);
		if (ret) {
			dev_warn(dev, "AGX fabric save skipped: GFX domain %#x -> %#x (%d)\n",
				 orig, cur, ret);
			if (orig & PS_AUTO_ENABLE)
				writel(asahi_g17_ps_on(dev, cur, orig) | PS_AUTO_ENABLE, ps);
			goto out_unlock;
		}
		held = true;
	}

	asahi_g16_fabric_snapshot_capture(&asahi_g16_fabric.snap, asahi_g16_fabric.io);

	if (held) {
		cur = readl(ps);
		writel(asahi_g17_ps_on(dev, cur, orig) | (orig & PS_AUTO_ENABLE), ps);
	}
	dev_dbg(dev, "AGX fabric tunables saved (%zu words)\n",
		ARRAY_SIZE(asahi_g16_fabric_offs));
out_unlock:
	mutex_unlock(&asahi_g16_fabric_lock);
}

/*
 * Cold-boot entry point: snapshot AGX fabric tunables while ps_gfx is already
 * powered on with auto-PM disabled (before firmware enables idle gating, so
 * platforms whose PMGR cannot raise an auto-gated domain directly in .prepare
 * still capture their clean boot tunables without touching ps_gfx).
 */
void asahi_g16_fabric_capture(struct device *dev)
{
	struct device_node *np;
	void __iomem *ps = NULL;
	u32 offset;

	np = asahi_g17_ps_node(dev);
	if (np && !of_property_read_u32(np, "reg", &offset) && np->parent)
		ps = asahi_g17_map(np->parent, NULL, 0, offset, 4);
	of_node_put(np);
	if (!ps)
		return;

	asahi_g16_fabric_save(dev, ps);
	iounmap(ps);
}

static void asahi_g16_fabric_restore(struct device *dev)
{
	unsigned int restored;

	mutex_lock(&asahi_g16_fabric_lock);
	if (!asahi_g16_fabric.snap.valid || asahi_g16_fabric.dev != dev || !asahi_g16_fabric.io)
		goto out_unlock;

	restored = asahi_g16_fabric_snapshot_restore(&asahi_g16_fabric.snap, asahi_g16_fabric.io);
	if (restored)
		dev_info(dev, "AGX fabric tunables restored (%u/%zu words)\n",
			 restored, ARRAY_SIZE(asahi_g16_fabric_offs));
out_unlock:
	mutex_unlock(&asahi_g16_fabric_lock);
}

static void asahi_g17_commit_free(struct asahi_g17_commit *c)
{
	if (c->auto_disabled && !c->ran && c->ps) {
		u32 val = readl(c->ps);

		writel(asahi_g17_ps_on(c->dev, val, c->saved) |
		       (c->saved & PS_AUTO_ENABLE), c->ps);
	}
	if (c->g16_sram_saved && !c->ran)
		asahi_g16_sram_restore_len = 0;
	if (c->request) {
		if (c->request_owned)
			apple_pmp_report_entry_commit_owned(c->request, false);
		of_node_put(c->request);
	}
	/* The mapping is only this structure's on G16: G17's belongs to its mailbox. */
	if (!c->mbox[0] && c->cpu[0])
		iounmap(c->cpu[0]);
	if (c->ps)
		iounmap(c->ps);
	if (c->bridge)
		iounmap(c->bridge);
	if (c->gating)
		iounmap(c->gating);
	kfree(c);
}

/*
 * Leaves the GPU's whole stop to the sleep's commit: maps what the stop touches, keeps the
 * PMP request for it, and registers it with the sleep driver, ready. Nothing is stopped
 * here. @secondary_rtk is NULL on a single instance, and @bridge false on a target that runs
 * without the bridge.
 */
struct asahi_g17_commit *asahi_g17_commit_prepare(struct device *dev,
						  struct apple_rtkit *primary_rtk,
						  struct apple_mbox *primary_mbox,
						  struct apple_rtkit *secondary_rtk,
						  struct apple_mbox *secondary_mbox, bool bridge)
{
	struct asahi_g17_commit *c;
	struct device_node *np;
	unsigned int i;
	u32 offset;
	int ret;

	c = kzalloc_obj(*c);
	if (!c)
		return ERR_PTR(-ENOMEM);
	c->dev = dev;
	c->rtk[0] = primary_rtk;
	c->mbox[0] = primary_mbox;
	c->rtk[1] = secondary_rtk;
	c->mbox[1] = secondary_mbox;
	c->count = secondary_rtk ? 2 : 1;
	c->raise = asahi_g17_commit_raises(dev);

	ret = -EOPNOTSUPP;
	for (i = 0; i < c->count; i++) {
		c->cpu[i] = apple_mbox_ascwrap_v6_cpu_control(c->mbox[i]);
		if (!c->rtk[i] || !c->cpu[i])
			goto err;
	}

	ret = -ENODEV;
	if (asahi_g17_m5_provider(dev)) {
		struct device_node *parent;

		ret = asahi_g17_m5_nodes(dev, &np, &c->request, &offset);
		if (ret)
			goto err;
		/* A failed mapping must remain an error, not ERR_PTR(0). */
		ret = -ENODEV;
		parent = of_get_parent(np);
		if (parent)
			c->ps = asahi_g17_map(parent, NULL, 0, offset, 4);
		of_node_put(parent);
		of_node_put(np);
	} else {
		np = asahi_g17_ps_node(dev);
		if (!np)
			goto err;
		if (!of_property_read_u32(np, "reg", &offset) && np->parent)
			c->ps = asahi_g17_map(np->parent, NULL, 0, offset, 4);
		of_node_put(np);
	}
	c->gating = asahi_g17_map(dev->of_node, "sgx", 0, SGX_GATING, 4);
	if (bridge)
		c->bridge = asahi_g17_map(dev->of_node, "sgx", 0, SGX_BRIDGE,
					  4 * SGX_BRIDGE_WORDS);
	if (!c->ps || !c->gating || (bridge && !c->bridge))
		goto err;

	if (asahi_g17_prepare_disables_auto(dev)) {
		u32 val = readl(c->ps), cur;

		c->entry = val;
		c->saved = val;
		if ((val & PS_AUTO_ENABLE) || FIELD_GET(PS_ACTUAL, val) != PS_ACTIVE) {
			writel(asahi_g17_ps_on(dev, val, val), c->ps);
			ret = readl_poll_timeout(c->ps, cur,
						 FIELD_GET(PS_ACTUAL, cur) == PS_ACTIVE &&
						 !(cur & PS_BUSY),
						 PS_POLL_US, PS_TIMEOUT_US);
			if (ret) {
				dev_err(dev,
					"GPU domain %#x did not reach active in prepare (%#x): %d\n",
					val, cur, ret);
				if (val & PS_AUTO_ENABLE)
					writel(asahi_g17_ps_on(dev, cur, val) | PS_AUTO_ENABLE,
					       c->ps);
				goto err;
			}
			c->auto_disabled = true;
		}
	}

	if (!asahi_g17_m5_provider(dev))
		c->request = of_parse_phandle(dev->of_node, "apple,pmp-report-entry", 0);
	if (c->request) {
		ret = apple_pmp_report_entry_commit_owned(c->request, true);
		if (ret && asahi_g17_m5_provider(dev))
			goto err;
		/* Legacy release semantics are retained, even for its ignored error. */
		c->request_owned = true;
	}

	ret = apple_sleep_coproc_register_first(dev, asahi_g17_m5_provider(dev) ?
						asahi_g17_m5_commit_stop : asahi_g17_commit_stop, c);
	if (ret)
		goto err;
	apple_sleep_coproc_set_ready(dev, true);

	return c;

err:
	asahi_g17_commit_free(c);
	return ERR_PTR(ret);
}

/* The M5 Pro: its GPU firmware is stopped by the sleep's last steps, not by .suspend. */
bool asahi_g17_commit_stops_firmware(void)
{
	return apple_sleep_v27_late();
}

/* Whether only the sleep's commit may stop the GPU: then nothing else may. */
bool asahi_g17_commit_required(void)
{
	return apple_sleep_commit_stops_coprocs();
}

/*
 * What a G16 stop touches: one firmware instance, whose control registers are the ASC's own,
 * no bridge, and the GFX word.
 */
static struct asahi_g17_commit *asahi_g16_commit_alloc(struct device *dev,
						       struct apple_rtkit *rtk)
{
	struct asahi_g17_commit *c;
	struct device_node *np;
	u32 offset;

	c = kzalloc_obj(*c);
	if (!c)
		return ERR_PTR(-ENOMEM);
	c->dev = dev;
	c->rtk[0] = rtk;
	c->count = 1;
	c->raise = asahi_g17_commit_raises(dev);

	c->cpu[0] = asahi_g17_map(dev->of_node, "asc", 0, ASC_CPU_CONTROL, 8);
	np = of_parse_phandle(dev->of_node, "power-domains", 0);
	if (np && !of_property_read_u32(np, "reg", &offset) && np->parent)
		c->ps = asahi_g17_map(np->parent, NULL, 0, offset, 4);
	of_node_put(np);
	if (!c->cpu[0] || !c->ps) {
		asahi_g17_commit_free(c);
		return ERR_PTR(-ENODEV);
	}

	return c;
}

/*
 * G15S's stop at the commit, as far as Linux can make it (J516s, pm_test=devices): AP IDLE and
 * IOP IDLE, the mailbox's receive off, the PMP request withdrawn. After the idle the ASC's own
 * page doesn't answer, and every AP write taking GFX out of automatic power reset the SoC, so
 * neither is touched; the sleep controller takes AFR, GFX's parent, down. An idled G15S
 * firmware answers neither IOP INIT nor IOP ON without a reset, so only the commit, which
 * only a real wake follows, may idle it.
 */
static int asahi_g16_commit_stop_quiet(void *data)
{
	struct asahi_g17_commit *c = data;

	c->ran = true;
	c->entry = readl(c->ps);
	c->saved = c->entry;
	c->idle[0] = apple_rtkit_sleep_idle_polled(c->rtk[0], NULL, &c->idle_us[0]);
	apple_rtkit_mailbox_recv_off(c->rtk[0]);
	c->words[0] = apple_rtkit_mailbox_status(c->rtk[0]);
	c->request_ret = c->request ? apple_pmp_report_entry_withdraw_polled(c->request) : 0;
	c->lowered = readl(c->ps);

	/* Return which of the idle exchange and PMP request failed. */
	return (c->idle[0] ? 1 : 0) | (c->request_ret ? 2 : 0);
}

/* The mailbox +0x0 bit set after the receive goes off (0x2c -> 0x2e). */
#define G16_MBOX_STOPPED	BIT(1)

/*
 * J516c firmware will not respond to a warm restart after a refused sleep.
 * Hold the single GFX domain across noirq and verify manual full power
 * before the last reversible check. A partial or automatic vote does not
 * establish that ASC or the SRAM window will answer.
 */
static bool asahi_g15c_gfx_on(u32 v)
{
	/* PMGR reset, automatic power, nonzero floor, domain reset, busy or disabled. */
	u32 invalid = BIT(31) | PS_AUTO_ENABLE | PS_MIN | GENMASK(12, 10);

	return !(v & invalid) && (v & (PS_ACTUAL | PS_TARGET)) == (PS_ACTUAL | PS_TARGET);
}

static int asahi_g15c_commit_check(void *data)
{
	struct asahi_g17_commit *c = data;
	u32 v;

	return readl_poll_timeout_atomic(c->ps, v, asahi_g15c_gfx_on(v), 1, PS_TIMEOUT_US);
}

/*
 * Keep the G15C control sequence that returned on J516c. Unlike a stop in
 * prepare, this runs with interrupts off, after all returning checks. Use
 * the polled mailbox path, never flush work or take a second RX IRQ hold.
 * G15S must not touch the ASC page after idle.
 */
static int asahi_g15c_commit_stop(void *data)
{
	struct asahi_g17_commit *c = data;
	u32 v;
	int ret;

	c->entry = readl(c->ps);
	if (!asahi_g15c_gfx_on(c->entry))
		return -EBUSY;
	c->saved = c->entry;
	c->ran = true;
	c->idle[0] = apple_rtkit_sleep_idle_polled(c->rtk[0], NULL, &c->idle_us[0]);
	if (c->idle[0])
		return c->idle[0];
	apple_rtkit_mailbox_recv_off(c->rtk[0]);
	ret = read_poll_timeout_atomic(apple_rtkit_mailbox_status, c->words[0],
				       c->words[0] & G16_MBOX_STOPPED, 10, 10000, false,
				       c->rtk[0]);
	/* A failed read also has the stopped bit set. Do not touch the ASC. */
	if (!ret && c->words[0] == U32_MAX)
		ret = -EIO;
	if (ret) {
		c->idle[0] = ret;
		return ret;
	}

	v = readl(c->ps);
	if (!asahi_g15c_gfx_on(v))
		return -EIO;
	c->status[0] = readl(c->cpu[0]);
	if (c->status[0] == U32_MAX)
		return -EIO;
	writel(0, c->cpu[0]);
	if (readl(c->cpu[0]) == U32_MAX)
		return -EIO;
	writel(0, c->cpu[0]);
	if (c->request)
		c->request_ret = apple_pmp_report_entry_withdraw_polled(c->request);
	if (c->request_ret)
		return c->request_ret;
	v = readl(c->ps);
	if (!asahi_g15c_gfx_on(v))
		return -EIO;
	writel(v & ~(PS_AUTO_ENABLE | PS_BUSY | PS_FLAGS), c->ps);
	c->words[1] = readl(c->ps);
	if (!asahi_g15c_gfx_on(c->words[1]))
		return -EIO;
	writel((c->words[1] & ~PS_TARGET) | PS_FLAGS, c->ps);
	c->lower_ret = readl_poll_timeout_atomic(c->ps, c->lowered,
						 !(c->lowered & (PS_ACTUAL | PS_TARGET |
								 PS_BUSY | PS_AUTO_ENABLE)),
						 10, PS_TIMEOUT_US);
	return c->lower_ret;
}

/*
 * A full stop with SRAM uses the G15C control sequence. A quiet stop must
 * avoid the ASC page and GFX after idle. The mailbox IRQ stays live until commit, which turns its
 * receive off (J516s: masked from .prepare instead, the firmware's messages went unanswered
 * through the suspend and its stop failed at the commit, PMU +4 0xff).
 */
struct asahi_g17_commit *asahi_g16_commit_prepare_ex(struct device *dev, struct apple_rtkit *rtk,
						     bool quiet, u64 sram_offset,
						     size_t save_len, size_t restore_len)
{
	bool full_sram_stop = !quiet && save_len;
	struct asahi_g17_commit *c;
	int (*stop)(void *data);
	int ret;

	if (full_sram_stop && (!restore_len || !apple_sleep_commit_stops_coprocs()))
		return ERR_PTR(-EOPNOTSUPP);

	c = asahi_g16_commit_alloc(dev, rtk);
	if (IS_ERR(c))
		return c;
	if (full_sram_stop) {
		ret = asahi_g15c_commit_check(c);
		if (ret)
			goto err;
	}
	if (!quiet)
		asahi_g16_fabric_save(dev, c->ps);
	if (save_len) {
		ret = asahi_g16_sram_save(dev, sram_offset, save_len, restore_len);
		if (ret)
			goto err;
		c->g16_sram_saved = true;
	}
	/* The default stop leaves the PMP vote held. */
	if (quiet || save_len)
		c->request = of_parse_phandle(dev->of_node, "apple,pmp-report-entry", 0);
	if (c->request) {
		ret = apple_pmp_report_entry_commit_owned(c->request, true);
		if (ret)
			goto err;
		c->request_owned = true;
	}

	stop = quiet ? asahi_g16_commit_stop_quiet : asahi_g17_commit_stop;
	if (full_sram_stop)
		stop = asahi_g15c_commit_stop;
	ret = apple_sleep_coproc_register_first(dev, stop, c);
	if (ret)
		goto err;
	if (full_sram_stop) {
		ret = apple_sleep_coproc_set_last_check(dev, asahi_g15c_commit_check);
		if (ret) {
			apple_sleep_coproc_unregister(dev);
			goto err;
		}
	}
	apple_sleep_coproc_set_ready(dev, true);

	return c;

err:
	asahi_g17_commit_free(c);
	return ERR_PTR(ret);
}

struct asahi_g17_commit *asahi_g16_commit_prepare(struct device *dev, struct apple_rtkit *rtk)
{
	return asahi_g16_commit_prepare_ex(dev, rtk, false, 0, 0, 0);
}

/*
 * The SRAM a G15S stop saves while its firmware still runs and its restart writes back before the
 * run bit, as macOS does (lane A, mac-gpustop-1): one buffer, the GPU being one device.
 */
static u64 *asahi_g16_sram;
static void __iomem *asahi_g16_sram_io;
static size_t asahi_g16_sram_save_len;

static int asahi_g16_sram_save(struct device *dev, u64 offset, size_t save_len, size_t restore_len)
{
	size_t i;

	if (!save_len || restore_len > save_len || (save_len | restore_len | offset) & 7)
		return -EINVAL;
	if (!asahi_g16_sram) {
		asahi_g16_sram = kvmalloc(save_len, GFP_KERNEL);
		asahi_g16_sram_io = asahi_g17_map(dev->of_node, "sgx", 0, offset, save_len);
		if (!asahi_g16_sram || !asahi_g16_sram_io) {
			kvfree(asahi_g16_sram);
			if (asahi_g16_sram_io)
				iounmap(asahi_g16_sram_io);
			asahi_g16_sram = NULL;
			asahi_g16_sram_io = NULL;
			return -ENOMEM;
		}
		asahi_g16_sram_save_len = save_len;
	}
	if (save_len != asahi_g16_sram_save_len)
		return -EINVAL;
	/* In order, 64 bits at a time, as macOS reads it */
	for (i = 0; i < save_len / 8; i++)
		asahi_g16_sram[i] = readq(asahi_g16_sram_io + 8 * i);
	asahi_g16_sram_restore_len = restore_len;
	return 0;
}

/* The restart's write-back, with GFX on and before the run bit: the first @restore_len only. */
int asahi_g16_sram_restore(void)
{
	size_t i;

	if (!asahi_g16_sram || !asahi_g16_sram_restore_len)
		return -ENODATA;
	for (i = 0; i < asahi_g16_sram_restore_len / 8; i++)
		writeq(asahi_g16_sram[i], asahi_g16_sram_io + 8 * i);
	asahi_g16_sram_restore_len = 0;
	return 0;
}

/*
 * The G15S stop as macOS 27.2 makes it on J516s, in its device sleep before any display request
 * goes, about 4.2 s before the commit (lane A's mac-gpustop-1 with the ASC page and sgx hooked,
 * s2r-trace ref/t6030-macos-gpu-stop-asc-sgx.tsv; ms before the commit):
 *  1. -4398 to -4240: the SRAM in sgx reg[1] read in order, 64 bits at a time (@save_len at
 *     @sram_offset in "sgx"), with the firmware running;
 *  2. -4239.87: AP IDLE (0x201), echoed; IOP IDLE, acknowledged at -4239.58;
 *  3. -4239.56: the mailbox's receive interrupt off (I2A control 0x22201 -> 0x22200), then its
 *     +0x0 polled until bit 1 (0x2c -> 0x2e, 1.26 ms);
 *  4. -4238.29: ASC CPU_CONTROL read (0x10), written 0, read, written 0; CPU_STATUS is never read;
 *  5. -4238.27: the PMP's AGX request (PTD request bit 4) withdrawn;
 *  6. -4238.04: the GFX word out of automatic power with its target on (0x0f0000ff), then its
 *     target off (0x0f0003f0); it reads 0x0f000100.
 * The restart is the reverse (asahi_g16_sram_restore() and the driver's warm restart): GFX on,
 * automatic power, the AGX request, the SRAM's first @restore_len written back, the receive on, the
 * run bit, and the firmware's own HELLO.
 */
struct asahi_g17_commit *asahi_g16_stop_now(struct device *dev, struct apple_rtkit *rtk,
					    u64 sram_offset, size_t save_len, size_t restore_len)
{
	struct asahi_g17_commit *c;
	unsigned int i;
	u32 val;

	c = asahi_g16_commit_alloc(dev, rtk);
	if (IS_ERR(c))
		return c;

	asahi_g16_fabric_save(dev, c->ps);
	c->ran = true;

	c->request = of_parse_phandle(dev->of_node, "apple,pmp-report-entry", 0);
	c->raise_ret = save_len ? asahi_g16_sram_save(dev, sram_offset, save_len, restore_len) : 0;

	c->entry = readl(c->ps);
	c->saved = c->entry;
	c->idle[0] = apple_rtkit_sleep_idle_polled(c->rtk[0], NULL, &c->idle_us[0]);

	apple_rtkit_mailbox_recv_off(c->rtk[0]);
	for (i = 0; i < 1000; i++) {
		c->words[0] = apple_rtkit_mailbox_status(c->rtk[0]);
		if (c->words[0] & G16_MBOX_STOPPED)
			break;
		usleep_range(10, 20);
	}
	apple_rtkit_hold_rx(c->rtk[0]);

	c->status[0] = readl(c->cpu[0]);
	writel(0, c->cpu[0]);
	readl(c->cpu[0]);
	writel(0, c->cpu[0]);

	c->request_ret = c->request ? apple_pmp_report_entry_request(c->request, false) : 0;

	val = readl(c->ps);
	writel(val & ~(PS_AUTO_ENABLE | PS_BUSY | PS_FLAGS), c->ps);
	val = readl(c->ps);
	c->words[1] = val;

	writel((val & ~(PS_AUTO_ENABLE | PS_BUSY | PS_FLAGS | PS_TARGET)) | PS_FLAGS, c->ps);

	c->lower_ret = readl_poll_timeout(c->ps, c->lowered,
					  !FIELD_GET(PS_ACTUAL, c->lowered) &&
					  !(c->lowered & PS_BUSY),
					  10, PS_TIMEOUT_US);

	dev_info(dev, "GPU stopped for the sleep: SRAM %d, idle %d in %u us, mailbox %#x, control %#x, PMP request %d, GFX %#x, %#x then %#x (%d)\n",
		 c->raise_ret, c->idle[0], c->idle_us[0], c->words[0], c->status[0],
		 c->request_ret, c->entry, c->words[1], c->lowered, c->lower_ret);

	return c;
}

/*
 * After the sleep, refused or not: whether the commit stopped the GPU, and in @saved the
 * domain's word from before, if it did. Frees @c.
 */
bool asahi_g17_commit_finish(struct asahi_g17_commit *c, u32 *saved)
{
	bool stopped = apple_sleep_coproc_stopped(c->dev) || c->ran;

	apple_sleep_coproc_unregister(c->dev);
	if (c->ran) {
		if (c->idle[0] || c->idle[1] || c->request_ret || c->lower_ret)
			dev_warn(c->dev, "GPU stop at the commit: idle %d %d, PMP request %d, domain %#x (%d)\n",
				 c->idle[0], c->idle[1], c->request_ret, c->lowered, c->lower_ret);
		dev_dbg(c->dev, "GPU stopped at the commit: idle in %u %u us, status %#x %#x\n",
			c->idle_us[0], c->idle_us[1], c->status[0], c->status[1]);
		dev_dbg(c->dev, "GPU at the commit: bridge %#x %#x gating %#x, domain %#x now %#x\n",
			c->words[0], c->words[1], c->words[2], c->saved, c->lowered);
		if (c->raise)
			dev_info(c->dev, "GPU domain at the commit stop: %#x, raise to full %d\n",
				 c->entry, c->raise_ret);
		*saved = c->saved;
	}
	asahi_g17_commit_free(c);

	return stopped;
}

struct asahi_g16_pm_notify {
	struct notifier_block nb;
	struct device *dev;
	void (*post_suspend)(struct device *dev);
};

static int asahi_g16_pm_notify_cb(struct notifier_block *nb,
				  unsigned long action, void *data)
{
	struct asahi_g16_pm_notify *n =
		container_of(nb, struct asahi_g16_pm_notify, nb);

	if (action == PM_POST_SUSPEND)
		n->post_suspend(n->dev);
	return NOTIFY_DONE;
}

static void asahi_g16_pm_unregister(void *data)
{
	struct asahi_g16_pm_notify *n = data;

	unregister_pm_notifier(&n->nb);
}

int asahi_g16_register_pm_notify(struct device *dev,
				 void (*post_suspend)(struct device *dev))
{
	struct asahi_g16_pm_notify *n;
	int ret;

	n = devm_kzalloc(dev, sizeof(*n), GFP_KERNEL);
	if (!n)
		return -ENOMEM;
	n->dev = dev;
	n->post_suspend = post_suspend;
	n->nb.notifier_call = asahi_g16_pm_notify_cb;
	ret = register_pm_notifier(&n->nb);
	if (ret)
		return ret;
	return devm_add_action_or_reset(dev, asahi_g16_pm_unregister, n);
}
