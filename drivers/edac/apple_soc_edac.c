// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple SoC platform error reporting
 *
 * Copyright The Aurora Silicon Contributors
 */

#if IS_ENABLED(CONFIG_EDAC_APPLE_SOC_KUNIT_TEST)
#include <kunit/static_stub.h>
#endif
#include <linux/bitops.h>
#include <linux/edac.h>
#include <linux/io.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/workqueue.h>

#include "edac_module.h"

#include "apple_soc_edac-internal.h"

#if IS_ENABLED(CONFIG_EDAC_APPLE_SOC_KUNIT_TEST)
#include <kunit/visibility.h>
#else
#define VISIBLE_IF_KUNIT static
#define EXPORT_SYMBOL_IF_KUNIT(symbol)
#endif

/*
 * DCS IRQs drive a separate thermal loop and are intentionally omitted.
 * NSC/NSI errors are fatal on the reference implementation; no returning
 * acknowledge path is established for them, so leave those lines unclaimed.
 * The AMCC lines stay unclaimed too: they are asserted from boot on the
 * J616s, and a read of the AMCC status apertures from the AP resets it.
 */
static const struct apple_soc_edac_range t6041_error_ranges[] = {
	{ 0, 9, "sep" },
	{ 9, 1, "pmgr" },
	{ 26, 3, "sram" },
	{ 45, 3, "ni0" },
	{ 48, 4, "ni1" },
	{ 52, 4, "ni2" },
	{ 56, 8, "ni3" },
	{ 64, 2, "ni4" },
	{ 66, 2, "ni5" },
	{ 68, 2, "ni6" },
};

/*
 * T6000 follows the T6041 policy: the AMCC, DCS, NSC and NSI lines stay
 * unclaimed. PMGR has no interrupt line on this SoC.
 */
static const struct apple_soc_edac_range t6000_error_ranges[] = {
	{ 0, 8, "sep" },
	{ 12, 4, "ioa" },
	{ 32, 4, "ni0" },
	{ 36, 3, "ni1" },
	{ 39, 3, "ni2" },
	{ 42, 2, "ni3" },
	{ 44, 2, "ni4" },
	{ 46, 4, "ni5" },
	{ 50, 4, "ni6" },
	{ 54, 4, "ni7" },
	{ 58, 4, "ni8" },
	{ 72, 4, "nsr" },
};

/*
 * T8103: one AMCC aggregate line (0), two SEP lines (1-2) and eight DCS
 * lines (3-10, four channels plus their calibration partners). AMCC and
 * DCS stay unclaimed, as on T6000, T6041 and T8112.
 */
static const struct apple_soc_edac_range t8103_error_ranges[] = {
	{ 1, 2, "sep" },
};

/*
 * T8112: one AMCC aggregate line (0), two SEP lines (1-2) and sixteen DCS
 * lines (3-18, eight channels plus their calibration partners). AMCC and
 * DCS stay unclaimed, as on T6000 and T6041.
 */
static const struct apple_soc_edac_range t8112_error_ranges[] = {
	{ 1, 2, "sep" },
};

/*
 * T6030: eight SEP lines (0-7, indices 3 and 4 share AIC IRQ 373),
 * two AMCC lines (8-9), four IOA lines (10-13), twenty-four DCS lines
 * (14-37), thirteen NI lines (38-50) and three NSC/NSI lines (51-53).
 * PMGR has no interrupt line on this SoC. AMCC, DCS, NSC and NSI stay
 * unclaimed, matching the T6000 and T6041 policy.
 */
static const struct apple_soc_edac_range t6030_error_ranges[] = {
	{ 0, 8, "sep" },
	{ 10, 4, "ioa" },
	{ 38, 1, "ni0" },
	{ 39, 1, "ni1" },
	{ 40, 1, "ni2" },
	{ 41, 1, "ni3" },
	{ 42, 1, "ni4" },
	{ 43, 1, "ni5" },
	{ 44, 1, "ni6" },
	{ 45, 1, "ni7" },
	{ 46, 1, "ni8" },
	{ 47, 1, "ni9" },
	{ 48, 1, "ni10" },
	{ 49, 1, "ni11" },
	{ 50, 1, "ni12" },
};

/*
 * T8122: eight SEP lines (0-7, indices 3 and 4 share AIC IRQ 325),
 * two AMCC lines (8-9), two IOA lines (10-11), sixteen DCS lines (12-27),
 * nine NI lines (28-36) and two NSC/NSI lines (37-38). PMGR has no
 * interrupt line on this SoC. AMCC, DCS, NSC and NSI stay unclaimed,
 * matching the T6000 and T6041 policy.
 */
static const struct apple_soc_edac_range t8122_error_ranges[] = {
	{ 0, 8, "sep" },
	{ 10, 2, "ioa" },
	{ 28, 1, "ni0" },
	{ 29, 1, "ni1" },
	{ 30, 1, "ni2" },
	{ 31, 1, "ni3" },
	{ 32, 1, "ni4" },
	{ 33, 1, "ni5" },
	{ 34, 1, "ni6" },
	{ 35, 1, "ni7" },
	{ 36, 1, "ni8" },
};

/*
 * T8132: nine SEP lines (0-8), one PMGR line (9), two AMCC lines (10-11),
 * eight DCS lines (12-19), ten NI lines (20-29) and four NSI lines (30-33).
 * AMCC, DCS and NSI stay unclaimed, matching the T6041 policy.
 */
static const struct apple_soc_edac_range t8132_error_ranges[] = {
	{ 0, 9, "sep" },
	{ 9, 1, "pmgr" },
	{ 20, 1, "ni0" },
	{ 21, 1, "ni1" },
	{ 22, 1, "ni2" },
	{ 23, 1, "ni3" },
	{ 24, 1, "ni4" },
	{ 25, 1, "ni5" },
	{ 26, 1, "ni6" },
	{ 27, 1, "ni7" },
	{ 28, 1, "ni8" },
	{ 29, 1, "ni9" },
};

/* From the ADT's niN-metadata and macOS's T8132 NI decoder tables */
static const struct apple_soc_edac_ni t8132_ni[] = {
	{ 20,  9, 0x0e00, 0x1ffdfff },	/* ni0 */
	{ 21, 10, 0x0e00, 0x1ffdfff },	/* ni1 */
	{ 22, 11, 0x1700, 0x1ffdfff },	/* ni2 */
	{ 23, 12, 0x1700, 0x1ffdfff },	/* ni3 */
	{ 24, 13, 0x1400, 0x1ffdfff },	/* ni4 */
	{ 25, 14, 0x0d00, 0x1ffdfff },	/* ni5 */
	{ 26, 15, 0x1700, 0x1ffdfff },	/* ni6 */
	{ 27, 16, 0x0d00, 0x1ffdfff },	/* ni7 */
	{ 28, 17, 0x4158, 0x1 },	/* ni8 */
	{ 29, 18, 0x4084, 0x1 },	/* ni9 */
};

static const struct apple_soc_edac_range t8140_error_ranges[] = {
	{ 4, 1, "pmgr" },
	{ 5, 9, "sep" },
	{ 18, 1, "ni0" },
	{ 19, 1, "ni1" },
	{ 20, 1, "ni2" },
	{ 21, 1, "ni3" },
	{ 22, 1, "ni4" },
	{ 23, 1, "ni5" },
	{ 24, 1, "nsi" },
	{ 25, 1, "pio" },
};

/*
 * T8142: three SEP lines (0-2), one PMGR line (3), four AMCC lines (4-7),
 * eight DCS lines (8-15), ten NI lines (16-25: six SoC NIs, two AFI MCC NIs,
 * one AFC MCC NI and one GFX NI), and trailing NSI/CLLT/PIO lines (26-30).
 * AMCC, DCS and the trailing blocks stay unclaimed, matching the T6041,
 * T8132 and T8152 policy.
 */
static const struct apple_soc_edac_range t8142_error_ranges[] = {
	{ 0, 3, "sep" },
	{ 3, 1, "pmgr" },
	{ 16, 1, "ni0" },
	{ 17, 1, "ni1" },
	{ 18, 1, "ni2" },
	{ 19, 1, "ni3" },
	{ 20, 1, "ni4" },
	{ 21, 1, "ni5" },
	{ 22, 1, "ni6" },
	{ 23, 1, "ni7" },
	{ 24, 1, "ni8" },
	{ 25, 1, "ni9" },
};

/*
 * T8152: three SEP lines (0-2), two PMGR lines (3-4), four AMCC lines (5-8),
 * eight DCS lines (9-16), ten NI lines (17-26: six SoC NIs, two AFI MCC NIs,
 * one AFC MCC NI and one GFX NI), and trailing NSI/CLLT/PIO/PSD/GPCE/IPCE/
 * MBX-buserr/AXI2AF lines (27-95). AMCC, DCS and the trailing blocks stay
 * unclaimed, matching the T6041 and T8132 policy.
 */
static const struct apple_soc_edac_range t8152_error_ranges[] = {
	{ 0, 3, "sep" },
	{ 3, 2, "pmgr" },
	{ 17, 1, "ni0" },
	{ 18, 1, "ni1" },
	{ 19, 1, "ni2" },
	{ 20, 1, "ni3" },
	{ 21, 1, "ni4" },
	{ 22, 1, "ni5" },
	{ 23, 1, "ni6" },
	{ 24, 1, "ni7" },
	{ 25, 1, "ni8" },
	{ 26, 1, "ni9" },
};

/* From the ADT's niN-metadata and macOS's NI decoder tables */
static const struct apple_soc_edac_ni t8140_ni[] = {
	{ 18,  9, 0x1900, 0x1ffd7ff },	/* SoC NI 0 */
	{ 19, 10, 0x1b00, 0x1ffd7ff },	/* SoC NI 1 */
	{ 20, 11, 0x1500, 0x1ffd7ff },	/* SoC NI 2 */
	{ 21, 12, 0x2500, 0x1ffd7ff },	/* MCC NI */
	{ 22, 13, 0x2100, 0x7fefff },	/* AFC MCC NI */
	{ 23, 14, 0x1d00, 0x3ff7ff },	/* GFX NI */
};

static const struct apple_soc_edac_hw t6000_error_hw = {
	.ranges = t6000_error_ranges,
	.nranges = ARRAY_SIZE(t6000_error_ranges),
	.num_irqs = 76,
};

static const struct apple_soc_edac_hw t6030_error_hw = {
	.ranges = t6030_error_ranges,
	.nranges = ARRAY_SIZE(t6030_error_ranges),
	.num_irqs = 54,
};

static const struct apple_soc_edac_hw t6041_error_hw = {
	.ranges = t6041_error_ranges,
	.nranges = ARRAY_SIZE(t6041_error_ranges),
	.num_irqs = 89,
	.num_status_regs = T6041_NI_REGS,
};

static const struct apple_soc_edac_hw t8103_error_hw = {
	.ranges = t8103_error_ranges,
	.nranges = ARRAY_SIZE(t8103_error_ranges),
	.num_irqs = 11,
};

static const struct apple_soc_edac_hw t8112_error_hw = {
	.ranges = t8112_error_ranges,
	.nranges = ARRAY_SIZE(t8112_error_ranges),
	.num_irqs = 19,
};

static const struct apple_soc_edac_hw t8122_error_hw = {
	.ranges = t8122_error_ranges,
	.nranges = ARRAY_SIZE(t8122_error_ranges),
	.num_irqs = 39,
};

static const struct apple_soc_edac_hw t8132_error_hw = {
	.ranges = t8132_error_ranges,
	.nranges = ARRAY_SIZE(t8132_error_ranges),
	.ni = t8132_ni,
	.nni = ARRAY_SIZE(t8132_ni),
	.num_irqs = 34,
};

static const struct apple_soc_edac_hw t8140_error_hw = {
	.ranges = t8140_error_ranges,
	.nranges = ARRAY_SIZE(t8140_error_ranges),
	.ni = t8140_ni,
	.nni = ARRAY_SIZE(t8140_ni),
	.num_irqs = 26,
};

static const struct apple_soc_edac_hw t8142_error_hw = {
	.ranges = t8142_error_ranges,
	.nranges = ARRAY_SIZE(t8142_error_ranges),
	.num_irqs = 31,
};

static const struct apple_soc_edac_hw t8152_error_hw = {
	.ranges = t8152_error_ranges,
	.nranges = ARRAY_SIZE(t8152_error_ranges),
	.num_irqs = 96,
};

static const struct apple_soc_edac_hw t6000_event_hw = {
	.num_irqs = 28,
	.event_log = true,
};

static const struct apple_soc_edac_hw t6030_event_hw = {
	.num_irqs = 26,
	.event_log = true,
};

static const struct apple_soc_edac_hw t6031_event_hw = {
	.num_irqs = 26,
	.event_log = true,
};

static const struct apple_soc_edac_hw t8112_event_hw = {
	.num_irqs = 16,
	.event_log = true,
};

static const struct apple_soc_edac_hw t8122_event_hw = {
	.num_irqs = 13,
	.event_log = true,
};

static const struct apple_soc_edac_hw t8132_event_hw = {
	.num_irqs = 12,
	.event_log = true,
};

static const struct apple_soc_edac_hw t8142_event_hw = {
	.num_irqs = 13,
	.event_log = true,
};

static const struct apple_soc_edac_hw t8152_event_hw = {
	.num_irqs = 9,
	.event_log = true,
};

static const struct apple_soc_edac_hw t6041_event_hw = {
	.num_irqs = 21,
	.event_log = true,
};

static const struct apple_soc_edac_hw t8140_event_hw = {
	.num_irqs = 9,
	.event_log = true,
};

VISIBLE_IF_KUNIT const char *
apple_soc_edac_source(const struct apple_soc_edac_hw *hw, unsigned int index)
{
	size_t i;

	if (hw->event_log)
		return "event-log";

	for (i = 0; i < hw->nranges; i++) {
		const struct apple_soc_edac_range *range = &hw->ranges[i];

		if (index >= range->first && index < range->first + range->count)
			return range->name;
	}

	return NULL;
}
EXPORT_SYMBOL_IF_KUNIT(apple_soc_edac_source);

VISIBLE_IF_KUNIT bool apple_soc_edac_has_irq(const struct apple_soc_edac *edac,
					     unsigned int count, int irq)
{
	unsigned int i;

	for (i = 0; i < count; i++)
		if (edac->irqs[i].source && edac->irqs[i].irq == irq)
			return true;

	return false;
}
EXPORT_SYMBOL_IF_KUNIT(apple_soc_edac_has_irq);

/* Status register accessors; KUnit redirects them to a fake register block. */
VISIBLE_IF_KUNIT u32 apple_soc_edac_read(void __iomem *reg)
{
#if IS_ENABLED(CONFIG_EDAC_APPLE_SOC_KUNIT_TEST)
	KUNIT_STATIC_STUB_REDIRECT(apple_soc_edac_read, reg);
#endif
	return readl(reg);
}
EXPORT_SYMBOL_IF_KUNIT(apple_soc_edac_read);

VISIBLE_IF_KUNIT void apple_soc_edac_write(void __iomem *reg, u32 val)
{
#if IS_ENABLED(CONFIG_EDAC_APPLE_SOC_KUNIT_TEST)
	KUNIT_STATIC_STUB_REDIRECT(apple_soc_edac_write, reg, val);
#endif
	writel(val, reg);
}
EXPORT_SYMBOL_IF_KUNIT(apple_soc_edac_write);

/*
 * Read and acknowledge a T6041 NI status word. Returns whether it was set;
 * @error says whether a bit in the platform error policy was set and
 * @cleared whether the word reads back clear after the acknowledge.
 */
VISIBLE_IF_KUNIT bool apple_soc_edac_t6041_status(struct apple_soc_edac_irq *irq_data,
					bool *error, bool *cleared)
{
	struct apple_soc_edac *edac = irq_data->edac;
	u32 status, left;

	*error = false;
	*cleared = true;

	if (irq_data->index >= 45 && irq_data->index < 70) {
		void __iomem *reg = edac->status_regs[irq_data->index - 45] +
				    T6041_NI_STATUS;

		status = apple_soc_edac_read(reg);
		if (!status)
			return false;

		/* Bit 3 is not part of the platform error policy. */
		*error = status & 0xf7;
		apple_soc_edac_write(reg, status);
		left = apple_soc_edac_read(reg);
		if (left) {
			*cleared = false;
			dev_info_ratelimited(edac->dev,
					     "%s source %u: status %#x, %#x after the acknowledge\n",
					     irq_data->source, irq_data->index,
					     status, left);
		}
		return true;
	}

	return false;
}
EXPORT_SYMBOL_IF_KUNIT(apple_soc_edac_t6041_status);

/*
 * Log and acknowledge an NI's set status words. Returns whether any was set;
 * @cleared says whether all of them read back clear.
 */
VISIBLE_IF_KUNIT bool apple_soc_edac_ni_status(struct apple_soc_edac_irq *irq_data,
				     bool *cleared)
{
	const struct apple_soc_edac_ni *ni = irq_data->ni;
	unsigned long words = ni->words;
	unsigned int bit, offset;
	bool found = false;
	u32 status, left;

	*cleared = true;
	for_each_set_bit(bit, &words, 32) {
		offset = ni->status + 4 * bit;
		status = apple_soc_edac_read(irq_data->ni_base + offset);
		if (!status)
			continue;
		apple_soc_edac_write(irq_data->ni_base + offset, status);
		left = apple_soc_edac_read(irq_data->ni_base + offset);
		dev_err_ratelimited(irq_data->edac->dev,
				    "%s: status %#x at %#x, %#x after the acknowledge\n",
				    irq_data->source, status, offset, left);
		found = true;
		if (left)
			*cleared = false;
	}

	return found;
}
EXPORT_SYMBOL_IF_KUNIT(apple_soc_edac_ni_status);

/*
 * Log and acknowledge an event-log source's status words. Returns whether any
 * was set; @cleared says whether all set words read back clear. When @expected
 * is true (a wake-latched source inside its post-wake window), log at debug.
 */
VISIBLE_IF_KUNIT bool
apple_soc_edac_event_log_status(struct apple_soc_edac_irq *irq_data,
				bool expected, bool *cleared)
{
	struct apple_soc_edac *edac = irq_data->edac;
	bool found = false;
	unsigned int i;

	*cleared = true;
	for (i = 0; i < irq_data->nevent_logs; i++) {
		const struct apple_soc_edac_event_log *log =
			&irq_data->event_logs[i];
		void __iomem *reg = log->base + log->offset;
		u32 status, left;

		status = apple_soc_edac_read(reg);
		if (!status)
			continue;
		apple_soc_edac_write(reg, status);
		left = apple_soc_edac_read(reg);
		if (expected)
			dev_dbg(edac->dev,
				"%s source %u: status %#x at reg %u +%#x, %#x after the acknowledge\n",
				irq_data->source, irq_data->index,
				status, log->reg, log->offset, left);
		else
			dev_err_ratelimited(edac->dev,
					    "%s source %u: status %#x at reg %u +%#x, %#x after the acknowledge\n",
					    irq_data->source, irq_data->index,
					    status, log->reg, log->offset, left);
		found = true;
		if (left)
			*cleared = false;
	}

	return found;
}
EXPORT_SYMBOL_IF_KUNIT(apple_soc_edac_event_log_status);

static void apple_soc_edac_irq_enable(struct apple_soc_edac_irq *irq_data)
{
	mutex_lock(&irq_data->irq_lock);
	if (!irq_data->irq_enabled) {
		irq_data->irq_enabled = true;
		enable_irq(irq_data->irq);
	}
	mutex_unlock(&irq_data->irq_lock);
}

static void apple_soc_edac_irq_disable_nosync(struct apple_soc_edac_irq *irq_data)
{
	mutex_lock(&irq_data->irq_lock);
	if (irq_data->irq_enabled) {
		irq_data->irq_enabled = false;
		disable_irq_nosync(irq_data->irq);
	}
	mutex_unlock(&irq_data->irq_lock);
}

VISIBLE_IF_KUNIT void apple_soc_edac_rearm(struct work_struct *work)
{
	struct apple_soc_edac_irq *irq_data =
		container_of(to_delayed_work(work), struct apple_soc_edac_irq,
			     rearm);

	WRITE_ONCE(irq_data->armed_jiffies, jiffies);
	apple_soc_edac_irq_enable(irq_data);
}
EXPORT_SYMBOL_IF_KUNIT(apple_soc_edac_rearm);

/*
 * A wake from system sleep latches some sources (the DT's apple,wake-latched-sources): the line
 * is raised once by the wake and stays asserted until the next sleep. Each wake opens a window
 * for them in which that assertion is expected and counted, not reported. The window closes once
 * the line has stayed quiet for a minute, timed from the wake: the last unmask may have been long
 * before the sleep. Cancel any stale rearm work, reset the backoff state, and re-enable lines
 * masked during a previous wake so errors after the next sleep are not permanently silenced.
 */
VISIBLE_IF_KUNIT void apple_soc_edac_open_wake_windows(struct apple_soc_edac *edac)
{
	unsigned int i;

	for (i = 0; i < edac->hw->num_irqs; i++) {
		struct apple_soc_edac_irq *irq_data = &edac->irqs[i];

		if (!irq_data->source || !irq_data->wake_latched)
			continue;
		cancel_delayed_work_sync(&irq_data->rearm);
		irq_data->retries = 0;
		irq_data->backoff_ms = APPLE_SOC_EDAC_BACKOFF_MS;
		WRITE_ONCE(irq_data->armed_jiffies, jiffies);
		WRITE_ONCE(irq_data->wake_window, true);
		apple_soc_edac_irq_enable(irq_data);
	}
}
EXPORT_SYMBOL_IF_KUNIT(apple_soc_edac_open_wake_windows);

VISIBLE_IF_KUNIT irqreturn_t apple_soc_edac_irq_thread(int irq, void *data)
{
	struct apple_soc_edac_irq *irq_data = data;
	struct apple_soc_edac *edac = irq_data->edac;
	bool error, cleared, expected, reported = false;
	char msg[64];

	snprintf(msg, sizeof(msg), "%s source %u", irq_data->source,
		 irq_data->index);

	/*
	 * A wake-latched line inside its window is the wake's own assertion. One that had stayed
	 * quiet for a minute after its last unmask had cleared, so this is a new event: the
	 * window closes and it reports.
	 */
	expected = READ_ONCE(irq_data->wake_window);
	if (expected && time_after(jiffies, READ_ONCE(irq_data->armed_jiffies) +
					   msecs_to_jiffies(APPLE_SOC_EDAC_BACKOFF_MAX_MS))) {
		WRITE_ONCE(irq_data->wake_window, false);
		expected = false;
	}

	if (edac->hw->num_status_regs &&
	    apple_soc_edac_t6041_status(irq_data, &error, &cleared)) {
		if (error) {
			edac_device_handle_ue(edac->dci, 0, 0, msg);
			dev_err_ratelimited(edac->dev,
					    "hardware error: %s (IRQ %d)\n",
					    msg, irq);
		}
		if (cleared)
			return IRQ_HANDLED;
		/*
		 * The acknowledge did not take, so the level line would
		 * fire again at once: mask it and back off instead.
		 */
	}

	if (irq_data->ni) {
		if (apple_soc_edac_ni_status(irq_data, &cleared)) {
			edac_device_handle_ue(edac->dci, 0, 0, msg);
			dev_err_ratelimited(edac->dev, "hardware error: %s (IRQ %d)\n",
					    msg, irq);
			if (cleared)
				return IRQ_HANDLED;
		} else {
			dev_err_ratelimited(edac->dev, "%s asserted with no status set\n",
					    msg);
		}
	}

	if (irq_data->nevent_logs) {
		if (apple_soc_edac_event_log_status(irq_data, expected, &cleared)) {
			if (expected) {
				irq_data->wake_events++;
				dev_dbg(edac->dev,
					"%s asserted since the wake (%u), not reported\n",
					msg, irq_data->wake_events);
			} else {
				edac_device_handle_ue(edac->dci, 0, 0, msg);
				dev_err_ratelimited(edac->dev,
						    "hardware error: %s (IRQ %d)\n",
						    msg, irq);
			}
			if (cleared) {
				if (expected)
					WRITE_ONCE(irq_data->wake_window, false);
				return IRQ_HANDLED;
			}
			reported = true;
		} else if (!expected) {
			dev_err_ratelimited(edac->dev, "%s asserted with no status set\n",
					    msg);
		}
	}

	/* No status was pending, or this source has no clear contract. */
	apple_soc_edac_irq_disable_nosync(irq_data);

	if (expected) {
		if (!reported) {
			irq_data->wake_events++;
			dev_dbg(edac->dev, "%s asserted since the wake (%u), not reported\n", msg,
				irq_data->wake_events);
		}
	} else if (!reported && !irq_data->ni && !irq_data->nevent_logs &&
		   (!edac->hw->num_status_regs || irq_data->index < 45)) {
		edac_device_handle_ue(edac->dci, 0, 0, msg);
		dev_err_ratelimited(edac->dev,
				    "hardware error: %s (IRQ %d)\n", msg, irq);
	}

	/*
	 * A line that stayed quiet for a minute after its last unmask had
	 * cleared: start the backoff again. One that fires straight after the
	 * unmask is still asserted and keeps counting towards the limit.
	 */
	if (time_after(jiffies, READ_ONCE(irq_data->armed_jiffies) +
				msecs_to_jiffies(APPLE_SOC_EDAC_BACKOFF_MAX_MS))) {
		irq_data->retries = 0;
		irq_data->backoff_ms = APPLE_SOC_EDAC_BACKOFF_MS;
	}

	if (irq_data->retries++ >= APPLE_SOC_EDAC_MAX_RETRIES) {
		dev_info(edac->dev, "%s stays asserted, leaving IRQ %d masked\n",
			 msg, irq);
		return IRQ_HANDLED;
	}

	schedule_delayed_work(&irq_data->rearm,
			      msecs_to_jiffies(irq_data->backoff_ms));
	irq_data->backoff_ms = min(irq_data->backoff_ms * 2,
				   APPLE_SOC_EDAC_BACKOFF_MAX_MS);

	return IRQ_HANDLED;
}
EXPORT_SYMBOL_IF_KUNIT(apple_soc_edac_irq_thread);

static void apple_soc_edac_iounmap(void *base)
{
	iounmap((void __iomem *)base);
}

/*
 * Event-log reg windows span shared SoC blocks (PMGR, clock muxes, watchdogs,
 * resets) whose sub-ranges are claimed by other drivers, so map them without
 * requesting an exclusive memory region while still honoring nonposted-mmio.
 */
static void __iomem *apple_soc_edac_map_shared_reg(struct platform_device *pdev,
						   unsigned int index)
{
	struct resource *res;
	void __iomem *base;
	int ret;

	res = platform_get_resource(pdev, IORESOURCE_MEM, index);
	if (!res)
		return IOMEM_ERR_PTR(-EINVAL);

	if (res->flags & IORESOURCE_MEM_NONPOSTED)
		base = ioremap_np(res->start, resource_size(res));
	else
		base = ioremap(res->start, resource_size(res));
	if (!base)
		return IOMEM_ERR_PTR(-ENOMEM);

	ret = devm_add_action_or_reset(&pdev->dev, apple_soc_edac_iounmap,
				       (__force void *)base);
	if (ret)
		return IOMEM_ERR_PTR(ret);

	return base;
}

static int apple_soc_edac_parse_event_logs(struct platform_device *pdev,
					   struct apple_soc_edac *edac)
{
	struct device_node *np = pdev->dev.of_node;
	void __iomem **mapped = NULL;
	unsigned int *counts = NULL;
	unsigned int *filled = NULL;
	unsigned int max_reg = 0;
	unsigned int i, nentries;
	int n, ret = 0;

	n = of_property_count_u32_elems(np, "apple,event-logs");
	if (n == -EINVAL || n == -ENODATA || n == 0)
		return 0;
	if (n < 0)
		return n;
	if (n % 3)
		return dev_err_probe(&pdev->dev, -EINVAL,
				     "apple,event-logs length %d is not a multiple of 3\n",
				     n);

	nentries = n / 3;
	counts = kcalloc(edac->hw->num_irqs, sizeof(*counts), GFP_KERNEL);
	filled = kcalloc(edac->hw->num_irqs, sizeof(*filled), GFP_KERNEL);
	if (!counts || !filled) {
		ret = -ENOMEM;
		goto out;
	}

	for (i = 0; i < nentries; i++) {
		struct resource *res;
		resource_size_t res_size;
		u32 idx, reg_idx, offset;

		if (of_property_read_u32_index(np, "apple,event-logs", 3 * i, &idx) ||
		    of_property_read_u32_index(np, "apple,event-logs", 3 * i + 1, &reg_idx) ||
		    of_property_read_u32_index(np, "apple,event-logs", 3 * i + 2, &offset)) {
			ret = -EINVAL;
			goto out;
		}
		if (idx >= edac->hw->num_irqs) {
			ret = dev_err_probe(&pdev->dev, -EINVAL,
					    "apple,event-logs entry %u: line %u out of range\n",
					    i, idx);
			goto out;
		}
		if (!edac->irqs[idx].source)
			continue;
		if (offset & 3) {
			ret = dev_err_probe(&pdev->dev, -EINVAL,
					    "apple,event-logs entry %u: unaligned offset %#x\n",
					    i, offset);
			goto out;
		}
		res = platform_get_resource(pdev, IORESOURCE_MEM, reg_idx);
		if (!res) {
			ret = dev_err_probe(&pdev->dev, -EINVAL,
					    "apple,event-logs entry %u: reg %u out of range\n",
					    i, reg_idx);
			goto out;
		}
		res_size = resource_size(res);
		if (res_size < sizeof(u32) || offset > res_size - sizeof(u32)) {
			ret = dev_err_probe(&pdev->dev, -EINVAL,
					    "apple,event-logs entry %u: offset %#x past reg %u size %pa\n",
					    i, offset, reg_idx, &res_size);
			goto out;
		}
		counts[idx]++;
		if (reg_idx >= max_reg)
			max_reg = reg_idx + 1;
	}

	if (!max_reg)
		goto out;

	mapped = kcalloc(max_reg, sizeof(*mapped), GFP_KERNEL);
	if (!mapped) {
		ret = -ENOMEM;
		goto out;
	}

	for (i = 0; i < edac->hw->num_irqs; i++) {
		if (!counts[i])
			continue;
		edac->irqs[i].event_logs = devm_kcalloc(&pdev->dev, counts[i],
							sizeof(*edac->irqs[i].event_logs),
							GFP_KERNEL);
		if (!edac->irqs[i].event_logs) {
			ret = -ENOMEM;
			goto out;
		}
	}

	for (i = 0; i < nentries; i++) {
		struct apple_soc_edac_irq *irq_data;
		u32 idx, reg_idx, offset;

		of_property_read_u32_index(np, "apple,event-logs", 3 * i, &idx);
		of_property_read_u32_index(np, "apple,event-logs", 3 * i + 1, &reg_idx);
		of_property_read_u32_index(np, "apple,event-logs", 3 * i + 2, &offset);
		irq_data = &edac->irqs[idx];
		if (!irq_data->source)
			continue;

		if (!mapped[reg_idx]) {
			void __iomem *base = apple_soc_edac_map_shared_reg(pdev, reg_idx);
			if (IS_ERR(base)) {
				ret = dev_err_probe(&pdev->dev, PTR_ERR(base),
						    "failed to map event-log reg %u\n",
						    reg_idx);
				goto out;
			}
			mapped[reg_idx] = base;
		}

		irq_data->event_logs[filled[idx]] = (struct apple_soc_edac_event_log){
			.base = mapped[reg_idx],
			.reg = reg_idx,
			.offset = offset,
		};
		filled[idx]++;
	}

	for (i = 0; i < edac->hw->num_irqs; i++)
		edac->irqs[i].nevent_logs = filled[i];

out:
	kfree(mapped);
	kfree(filled);
	kfree(counts);
	return ret;
}

static int apple_soc_edac_map_ni(struct platform_device *pdev,
				 struct apple_soc_edac_irq *irq_data)
{
	const struct apple_soc_edac_hw *hw = irq_data->edac->hw;
	size_t i;

	for (i = 0; i < hw->nni; i++) {
		if (hw->ni[i].index != irq_data->index)
			continue;
		irq_data->ni_base = devm_platform_ioremap_resource(pdev, hw->ni[i].reg);
		if (IS_ERR(irq_data->ni_base))
			return PTR_ERR(irq_data->ni_base);
		irq_data->ni = &hw->ni[i];
	}

	return 0;
}

static int apple_soc_edac_probe(struct platform_device *pdev)
{
	const struct apple_soc_edac_hw *hw;
	struct apple_soc_edac *edac;
	unsigned int requested = 0;
	unsigned int i;
	int ret, n;

	hw = device_get_match_data(&pdev->dev);
	if (!hw)
		return -EINVAL;

	if (platform_irq_count(pdev) != hw->num_irqs)
		return dev_err_probe(&pdev->dev, -EINVAL,
				     "expected %u interrupts\n", hw->num_irqs);

	edac = devm_kzalloc(&pdev->dev, sizeof(*edac), GFP_KERNEL);
	if (!edac)
		return -ENOMEM;

	edac->irqs = devm_kcalloc(&pdev->dev, hw->num_irqs,
				   sizeof(*edac->irqs), GFP_KERNEL);
	if (!edac->irqs)
		return -ENOMEM;

	edac->dev = &pdev->dev;
	edac->hw = hw;
	if (hw->num_status_regs) {
		edac->status_regs = devm_kcalloc(&pdev->dev, hw->num_status_regs,
						 sizeof(*edac->status_regs),
						 GFP_KERNEL);
		if (!edac->status_regs)
			return -ENOMEM;

		for (i = 0; i < hw->num_status_regs; i++) {
			edac->status_regs[i] = devm_platform_ioremap_resource(pdev, i);
			if (IS_ERR(edac->status_regs[i]))
				return PTR_ERR(edac->status_regs[i]);
		}
	}
	edac->dci = edac_device_alloc_ctl_info(0, (char *)dev_name(&pdev->dev), 1,
					       "platform", 1, 0,
					       edac_device_alloc_index());
	if (!edac->dci)
		return -ENOMEM;

	edac->dci->dev = &pdev->dev;
	edac->dci->mod_name = KBUILD_MODNAME;
	edac->dci->ctl_name = APPLE_SOC_EDAC_NAME;
	edac->dci->dev_name = dev_name(&pdev->dev);
	platform_set_drvdata(pdev, edac);

	ret = edac_device_add_device(edac->dci);
	if (ret)
		goto err_free_dci;

	for (i = 0; i < hw->num_irqs; i++) {
		struct apple_soc_edac_irq *irq_data = &edac->irqs[i];
		const char *source = apple_soc_edac_source(hw, i);
		int irq;

		if (!source)
			continue;

		irq = platform_get_irq(pdev, i);
		if (irq < 0) {
			ret = irq;
			goto err_del_device;
		}

		/*
		 * Some Apple DTs repeat an AIC IRQ across two indices of the
		 * same source (for example SEP indices 3 and 4 on T8122 and
		 * T6030). Claim each Linux IRQ once so request_irq does not
		 * fail with -EBUSY.
		 */
		if (apple_soc_edac_has_irq(edac, i, irq)) {
			dev_dbg(&pdev->dev,
				"skipping duplicate %s IRQ %d at index %u\n",
				source, irq, i);
			continue;
		}

		irq_data->edac = edac;
		irq_data->source = source;
		irq_data->index = i;
		irq_data->irq = irq;
		irq_data->backoff_ms = APPLE_SOC_EDAC_BACKOFF_MS;
		irq_data->armed_jiffies = jiffies;
		ret = apple_soc_edac_map_ni(pdev, irq_data);
		if (ret)
			goto err_del_device;
		ret = devm_mutex_init(&pdev->dev, &irq_data->irq_lock);
		if (ret)
			goto err_del_device;
		INIT_DELAYED_WORK(&irq_data->rearm, apple_soc_edac_rearm);
	}

	ret = apple_soc_edac_parse_event_logs(pdev, edac);
	if (ret)
		goto err_del_device;

	n = of_property_count_u32_elems(pdev->dev.of_node, "apple,wake-latched-sources");
	for (i = 0; n > 0 && i < n; i++) {
		u32 idx;

		if (of_property_read_u32_index(pdev->dev.of_node, "apple,wake-latched-sources",
					       i, &idx) || idx >= hw->num_irqs ||
		    !edac->irqs[idx].source)
			continue;
		edac->irqs[idx].wake_latched = true;
	}

	for (i = 0; i < hw->num_irqs; i++) {
		struct apple_soc_edac_irq *irq_data = &edac->irqs[i];

		if (!irq_data->source)
			continue;

		ret = devm_request_threaded_irq(&pdev->dev, irq_data->irq, NULL,
						apple_soc_edac_irq_thread,
						IRQF_ONESHOT | IRQF_NO_AUTOEN,
						dev_name(&pdev->dev), irq_data);
		if (ret)
			goto err_del_device;

		requested++;
	}

	for (i = 0; i < hw->num_irqs; i++) {
		if (edac->irqs[i].source)
			apple_soc_edac_irq_enable(&edac->irqs[i]);
	}

	device_enable_async_suspend(&pdev->dev);
	dev_info(&pdev->dev, "monitoring %u error sources\n", requested);

	return 0;

err_del_device:
	edac_device_del_device(&pdev->dev);
err_free_dci:
	edac_device_free_ctl_info(edac->dci);

	return ret;
}

VISIBLE_IF_KUNIT void apple_soc_edac_irq_teardown(struct apple_soc_edac_irq *irq_data)
{
	/* Permanently prevent any in-flight handler from scheduling rearm. */
	disable_delayed_work_sync(&irq_data->rearm);
	/*
	 * Mask the line together with irq_enabled under irq_lock so a racing
	 * threaded handler cannot observe irq_enabled == false while
	 * desc->depth is still 0 and unmask a sticky level line on return.
	 * Synchronize outside irq_lock so an in-flight threaded handler
	 * waiting on irq_lock can finish before remove() frees edac->dci.
	 */
	apple_soc_edac_irq_disable_nosync(irq_data);
	synchronize_irq(irq_data->irq);
}
EXPORT_SYMBOL_IF_KUNIT(apple_soc_edac_irq_teardown);

static void apple_soc_edac_remove(struct platform_device *pdev)
{
	struct apple_soc_edac *edac = platform_get_drvdata(pdev);
	unsigned int i;

	for (i = 0; i < edac->hw->num_irqs; i++) {
		if (!edac->irqs[i].source)
			continue;
		apple_soc_edac_irq_teardown(&edac->irqs[i]);
	}

	edac_device_del_device(&pdev->dev);
	edac_device_free_ctl_info(edac->dci);
}

VISIBLE_IF_KUNIT const struct of_device_id apple_soc_edac_of_match[] = {
	{ .compatible = "apple,t6000-error-handler", .data = &t6000_error_hw },
	{ .compatible = "apple,t6030-error-handler", .data = &t6030_error_hw },
	{ .compatible = "apple,t6041-error-handler", .data = &t6041_error_hw },
	{ .compatible = "apple,t8103-error-handler", .data = &t8103_error_hw },
	{ .compatible = "apple,t8112-error-handler", .data = &t8112_error_hw },
	{ .compatible = "apple,t8122-error-handler", .data = &t8122_error_hw },
	{ .compatible = "apple,t8132-error-handler", .data = &t8132_error_hw },
	{ .compatible = "apple,t8140-error-handler", .data = &t8140_error_hw },
	{ .compatible = "apple,t8142-error-handler", .data = &t8142_error_hw },
	{ .compatible = "apple,t8152-error-handler", .data = &t8152_error_hw },
	{ .compatible = "apple,t6000-event-log", .data = &t6000_event_hw },
	{ .compatible = "apple,t6030-event-log", .data = &t6030_event_hw },
	{ .compatible = "apple,t6031-event-log", .data = &t6031_event_hw },
	{ .compatible = "apple,t6041-event-log", .data = &t6041_event_hw },
	{ .compatible = "apple,t8112-event-log", .data = &t8112_event_hw },
	{ .compatible = "apple,t8122-event-log", .data = &t8122_event_hw },
	{ .compatible = "apple,t8132-event-log", .data = &t8132_event_hw },
	{ .compatible = "apple,t8140-event-log", .data = &t8140_event_hw },
	{ .compatible = "apple,t8142-event-log", .data = &t8142_event_hw },
	{ .compatible = "apple,t8152-event-log", .data = &t8152_event_hw },
	{ }
};
EXPORT_SYMBOL_IF_KUNIT(apple_soc_edac_of_match);
MODULE_DEVICE_TABLE(of, apple_soc_edac_of_match);

/* Before the lines are unmasked again at the wake, so the wake's own assertion lands inside. */
static int apple_soc_edac_resume_noirq(struct device *dev)
{
	apple_soc_edac_open_wake_windows(dev_get_drvdata(dev));
	return 0;
}

static const struct dev_pm_ops apple_soc_edac_pm_ops = {
	NOIRQ_SYSTEM_SLEEP_PM_OPS(NULL, apple_soc_edac_resume_noirq)
};

static struct platform_driver apple_soc_edac_driver = {
	.probe = apple_soc_edac_probe,
	.remove = apple_soc_edac_remove,
	.driver = {
		.name = APPLE_SOC_EDAC_NAME,
		.pm = pm_sleep_ptr(&apple_soc_edac_pm_ops),
		.of_match_table = apple_soc_edac_of_match,
	},
};
module_platform_driver(apple_soc_edac_driver);

MODULE_AUTHOR("The Aurora Silicon Contributors");
MODULE_DESCRIPTION("Apple SoC platform error reporting driver");
MODULE_LICENSE("GPL");
