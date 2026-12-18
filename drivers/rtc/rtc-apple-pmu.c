// SPDX-License-Identifier: GPL-2.0-only
/* Apple PMU clock and retained-power alarm. */

#include <linux/bitops.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeirq.h>
#include <linux/regmap.h>
#include <linux/rtc.h>
#include <linux/slab.h>
#include <linux/suspend.h>
#include <linux/unaligned.h>

#define APPLE_PMU_RTC_ARM		BIT(6)
#define APPLE_PMU_RTC_ALARM		BIT(0)
#define APPLE_PMU_RTC_HZ_SHIFT	16
/* The suspend-to-idle limit, where the alarm is all that wakes the system. */
#define APPLE_PMU_RTC_MAX_DELAY	3600
/*
 * Firmware leaves unscheduled comparators near the end of 32-bit time, either
 * at the top of the 32-bit raw comparator or near 2^32 - 1 day in wall-clock
 * seconds (early 2106, e.g. 0xfffeae80 = 2^32 - 86400 on Baku/J700). Cap
 * validation to APPLE_PMU_RTC_MAX_DELAY inside either window on PMUs with a
 * wider max_delay so probe disarms boot sentinels and set_alarm() and
 * alarm_enable() enforce the exact same reserved ranges.
 */
#define APPLE_PMU_RTC_SENTINEL_MIN	(U32_MAX - APPLE_PMU_RTC_MAX_DELAY)
#define APPLE_PMU_RTC_WALL_SENTINEL_MIN	((s64)U32_MAX - 86400 - APPLE_PMU_RTC_MAX_DELAY)
#define APPLE_PMU_RTC_WALL_SENTINEL_MAX	((s64)U32_MAX + APPLE_PMU_RTC_MAX_DELAY)

/*
 * Register offsets within the PMIC's SPMI RTC block, plus the historical
 * default block base for devicetrees that omit apple,rtc-base. The counter
 * is six bytes at 65536 Hz; the comparator is four bytes of whole counter
 * seconds.
 */
struct apple_pmu_rtc_hw {
	u16 base;
	u16 control;
	u16 counter;
	u16 compare;
	u16 mask;
	u16 event;
	u8 event_bit;
	u8 control_event_bit;
	u8 monitor_bit;
	bool offset_in_seconds;
	/* How far ahead an alarm may be, in seconds */
	u32 max_delay;
};

static const struct apple_pmu_rtc_hw apple_pmu_rtc_baku = {
	.base = 0xf800,
	.control = 0x00,
	.counter = 0x02,
	.compare = 0x08,
	.mask = 0x0e,
	.event = 0x0c,
	.event_bit = BIT(0),
	.offset_in_seconds = true,
	/* As far as the comparator reaches: macOS's own deep-sleep wakes use it. */
	.max_delay = U32_MAX,
};

static const struct apple_pmu_rtc_hw apple_pmu_rtc_abbey = {
	.base = 0x2000,
	.control = 0x00,
	.counter = 0x02,
	.compare = 0x08,
	.mask = 0x0e,
	.event = 0x00,
	.event_bit = BIT(1),
	.monitor_bit = BIT(0),
	/* As far as the comparator reaches: macOS's own deep-sleep wakes use it. */
	.max_delay = U32_MAX,
};

/*
 * M2 (t8112, Stowe at 0xf800) and compatible blocks at a DT-specified base
 * such as M1 (t8103, Sera at 0xd000): Baku's layout with the offset in
 * 1/32768 s.
 */
static const struct apple_pmu_rtc_hw apple_pmu_rtc_stowe = {
	.base = 0xf800,
	.control = 0x00,
	.counter = 0x02,
	.compare = 0x08,
	.mask = 0x0e,
	.event = 0x0c,
	.event_bit = BIT(0),
	.monitor_bit = BIT(0),
	.max_delay = APPLE_PMU_RTC_MAX_DELAY,
};

/* M1 Pro, Max and Ultra (t600x), offset in 1/32768 s */
static const struct apple_pmu_rtc_hw apple_pmu_rtc_maverick = {
	.base = 0x1400,
	.control = 0x01,
	.counter = 0x06,
	.compare = 0x0c,
	.mask = 0xc2,
	.event = 0xc0,
	.event_bit = BIT(0),
	.control_event_bit = BIT(1),
	.monitor_bit = BIT(0),
	.max_delay = APPLE_PMU_RTC_MAX_DELAY,
};

struct apple_pmu_rtc {
	const struct apple_pmu_rtc_hw *hw;
	u16 base;
	struct regmap *map;
	struct nvmem_cell *offset;
	struct rtc_device *clock;
	/* Serialize comparator updates and interrupt acknowledgment. */
	struct mutex transaction;
	int interrupt;
	bool io_failed;
};

static u16 apple_pmu_rtc_reg(const struct apple_pmu_rtc *rtc, u16 offset)
{
	return rtc->base + offset;
}

static int apple_pmu_rtc_counter(struct apple_pmu_rtc *rtc, u64 *ticks)
{
	u8 count[8] = {};
	int error;

	error = regmap_bulk_read(rtc->map, apple_pmu_rtc_reg(rtc, rtc->hw->counter),
				 count, 6);
	if (error)
		return error;
	*ticks = get_unaligned_le64(count);
	return 0;
}

/* Return the offset in 1/65536 second units, matching the PMU counter. */
static int apple_pmu_rtc_offset(struct apple_pmu_rtc *rtc, s64 *ticks)
{
	__le64 raw = 0;
	u64 offset;
	size_t bytes;
	void *value;

	/* The SMC RTC can update this cell, so do not cache it at probe. */
	value = nvmem_cell_read(rtc->offset, &bytes);
	if (IS_ERR(value))
		return PTR_ERR(value);
	if (bytes != (rtc->hw->offset_in_seconds ? 8 : 6)) {
		kfree(value);
		return -EINVAL;
	}
	memcpy(&raw, value, bytes);
	kfree(value);
	offset = le64_to_cpu(raw);
	if (rtc->hw->offset_in_seconds) {
		if (offset > RTC_TIMESTAMP_END_9999 - U32_MAX)
			return -ERANGE;
		*ticks = offset << APPLE_PMU_RTC_HZ_SHIFT;
	} else {
		/* Abbey stores a signed 48-bit offset in 1/32768 seconds. */
		*ticks = sign_extend64(offset, 47) * 2;
	}
	return 0;
}

static int apple_pmu_rtc_read_time(struct device *dev, struct rtc_time *time)
{
	struct apple_pmu_rtc *rtc = dev_get_drvdata(dev);
	u64 counter;
	s64 epoch;
	int error;

	guard(mutex)(&rtc->transaction);
	error = apple_pmu_rtc_offset(rtc, &epoch);
	if (error)
		return error;
	error = apple_pmu_rtc_counter(rtc, &counter);
	if (error)
		return error;
	rtc_time64_to_tm(((s64)counter + epoch) >> APPLE_PMU_RTC_HZ_SHIFT, time);
	return 0;
}

/*
 * Baku's offset is in whole seconds, and this sets it as the SMC RTC does: the
 * counter rounded to the nearest second, so the clock is at most half a second off.
 */
static int apple_pmu_rtc_set_time(struct device *dev, struct rtc_time *time)
{
	struct apple_pmu_rtc *rtc = dev_get_drvdata(dev);
	__le64 value;
	u64 counter;
	s64 offset;
	int error;

	guard(mutex)(&rtc->transaction);
	error = apple_pmu_rtc_counter(rtc, &counter);
	if (error)
		return error;
	offset = rtc_tm_to_time64(time) -
		 (s64)((counter + BIT(APPLE_PMU_RTC_HZ_SHIFT - 1)) >> APPLE_PMU_RTC_HZ_SHIFT);
	if (offset < 0 || offset > RTC_TIMESTAMP_END_9999 - U32_MAX)
		return -ERANGE;
	value = cpu_to_le64(offset);
	error = nvmem_cell_write(rtc->offset, &value, sizeof(value));
	return error < 0 ? error : 0;
}

/* All comparator/control accesses are serialized with the IRQ thread. */
static int apple_pmu_rtc_ack_alarm(struct apple_pmu_rtc *rtc)
{
	unsigned int control = 0;
	int error;

	/*
	 * The event is W1C. Abbey shares the byte with ARM and MONITOR;
	 * the other PMUs have a dedicated event register. Preserve the control bits
	 * when acknowledging, rather than writing only the event bit.
	 */
	if (rtc->hw->event == rtc->hw->control) {
		error = regmap_read(rtc->map, apple_pmu_rtc_reg(rtc, rtc->hw->event), &control);
		if (error)
			return error;
	}
	return regmap_write(rtc->map, apple_pmu_rtc_reg(rtc, rtc->hw->event), control | rtc->hw->event_bit);
}

static int apple_pmu_rtc_arm(struct apple_pmu_rtc *rtc, bool enable)
{
	unsigned int control;
	int error;

	error = regmap_read(rtc->map, apple_pmu_rtc_reg(rtc, rtc->hw->control), &control);
	if (error)
		return error;
	/* Do not acknowledge a shared W1C event as a side effect of RMW. */
	if (rtc->hw->event == rtc->hw->control)
		control &= ~rtc->hw->event_bit;
	/* Maverick clears its additional fired latch when this bit is zero. */
	control &= ~rtc->hw->control_event_bit;
	control &= ~APPLE_PMU_RTC_ARM;
	if (enable)
		control |= APPLE_PMU_RTC_ARM;
	control |= rtc->hw->monitor_bit;
	return regmap_write(rtc->map, apple_pmu_rtc_reg(rtc, rtc->hw->control), control);
}

static int apple_pmu_rtc_stop_alarm(struct apple_pmu_rtc *rtc)
{
	int error;

	error = regmap_update_bits(rtc->map, apple_pmu_rtc_reg(rtc, rtc->hw->mask),
				   APPLE_PMU_RTC_ALARM, APPLE_PMU_RTC_ALARM);
	if (error)
		return error;
	error = apple_pmu_rtc_arm(rtc, false);
	if (error)
		return error;
	return apple_pmu_rtc_ack_alarm(rtc);
}

static int apple_pmu_rtc_start_alarm(struct apple_pmu_rtc *rtc)
{
	int error;

	error = apple_pmu_rtc_ack_alarm(rtc);
	if (!error)
		error = regmap_update_bits(rtc->map, apple_pmu_rtc_reg(rtc, rtc->hw->mask),
					   APPLE_PMU_RTC_ALARM, 0);
	if (!error)
		error = apple_pmu_rtc_arm(rtc, true);
	if (error)
		apple_pmu_rtc_stop_alarm(rtc);
	return error;
}

static int apple_pmu_rtc_validate_alarm(struct apple_pmu_rtc *rtc, u64 comparator,
					const s64 *epoch)
{
	u64 counter, delta;
	s64 off = 0, now, alarm_sec = 0;
	u32 max_delay = rtc->hw->max_delay;
	bool have_off = false;
	int error;

	error = apple_pmu_rtc_counter(rtc, &counter);
	if (error)
		return error;
	if (comparator <= (counter >> APPLE_PMU_RTC_HZ_SHIFT))
		return -ETIME;
	delta = comparator - (counter >> APPLE_PMU_RTC_HZ_SHIFT);
	if (delta <= max_delay && delta <= (u32)APPLE_PMU_RTC_MAX_DELAY)
		return 0;
	if (max_delay > APPLE_PMU_RTC_MAX_DELAY) {
		if (comparator >= APPLE_PMU_RTC_SENTINEL_MIN) {
			max_delay = APPLE_PMU_RTC_MAX_DELAY;
		} else {
			if (epoch) {
				off = *epoch;
			} else {
				error = apple_pmu_rtc_offset(rtc, &off);
				if (error)
					return error;
			}
			have_off = true;
			alarm_sec = (s64)comparator + (off >> APPLE_PMU_RTC_HZ_SHIFT);
			if (alarm_sec >= APPLE_PMU_RTC_WALL_SENTINEL_MIN &&
			    alarm_sec <= APPLE_PMU_RTC_WALL_SENTINEL_MAX)
				max_delay = APPLE_PMU_RTC_MAX_DELAY;
		}
	}
	if (delta <= max_delay)
		return 0;
	/*
	 * Fractional counter+offset carry shifts read_time() up by at most one
	 * second relative to (counter >> 16) + (offset >> 16), so only a
	 * comparator at max_delay + 1 on a sub-second-offset PMU needs the
	 * offset to check against read_time() + max_delay.
	 */
	if (rtc->hw->offset_in_seconds || delta > (u64)max_delay + 1)
		return -ERANGE;
	if (!have_off) {
		if (epoch) {
			off = *epoch;
		} else {
			error = apple_pmu_rtc_offset(rtc, &off);
			if (error)
				return error;
		}
		alarm_sec = (s64)comparator + (off >> APPLE_PMU_RTC_HZ_SHIFT);
	}
	now = ((s64)counter + off) >> APPLE_PMU_RTC_HZ_SHIFT;
	if (alarm_sec - now > max_delay)
		return -ERANGE;
	return 0;
}

static int apple_pmu_rtc_read_alarm(struct device *dev, struct rtc_wkalrm *alarm)
{
	struct apple_pmu_rtc *rtc = dev_get_drvdata(dev);
	unsigned int control, event, mask;
	__le32 comparator;
	s64 epoch;
	int error;

	guard(mutex)(&rtc->transaction);
	error = apple_pmu_rtc_offset(rtc, &epoch);
	if (error)
		return error;
	error = regmap_bulk_read(rtc->map, apple_pmu_rtc_reg(rtc, rtc->hw->compare),
				 &comparator, sizeof(comparator));
	if (!error)
		error = regmap_read(rtc->map, apple_pmu_rtc_reg(rtc, rtc->hw->control), &control);
	if (!error)
		error = regmap_read(rtc->map, apple_pmu_rtc_reg(rtc, rtc->hw->event), &event);
	if (!error)
		error = regmap_read(rtc->map, apple_pmu_rtc_reg(rtc, rtc->hw->mask), &mask);
	if (error)
		return error;
	rtc_time64_to_tm((epoch >> APPLE_PMU_RTC_HZ_SHIFT) +
			le32_to_cpu(comparator), &alarm->time);
	alarm->enabled = (control & APPLE_PMU_RTC_ARM) && !(mask & APPLE_PMU_RTC_ALARM);
	alarm->pending = !!(event & rtc->hw->event_bit);
	return 0;
}

static int apple_pmu_rtc_set_alarm(struct device *dev, struct rtc_wkalrm *alarm)
{
	struct apple_pmu_rtc *rtc = dev_get_drvdata(dev);
	__le32 comparator, readback;
	s64 epoch, deadline;
	int error;

	guard(mutex)(&rtc->transaction);
	if (rtc->io_failed)
		return -EIO;
	error = apple_pmu_rtc_offset(rtc, &epoch);
	if (error)
		return error;
	/* Rounding the offset down lets fractional offsets fire up to 1 s late. */
	deadline = rtc_tm_to_time64(&alarm->time) - (epoch >> APPLE_PMU_RTC_HZ_SHIFT);
	if (deadline < 0 || deadline > U32_MAX)
		return -ERANGE;
	error = apple_pmu_rtc_validate_alarm(rtc, deadline, &epoch);
	if (error)
		return error;
	error = apple_pmu_rtc_stop_alarm(rtc);
	if (error)
		return error;
	comparator = cpu_to_le32(deadline);
	error = regmap_bulk_write(rtc->map, apple_pmu_rtc_reg(rtc, rtc->hw->compare),
				  &comparator, sizeof(comparator));
	if (error)
		return error;
	error = regmap_bulk_read(rtc->map, apple_pmu_rtc_reg(rtc, rtc->hw->compare),
				 &readback, sizeof(readback));
	if (error)
		return error;
	if (readback != comparator)
		return -EIO;
	if (alarm->enabled)
		return apple_pmu_rtc_start_alarm(rtc);
	return 0;
}

static int apple_pmu_rtc_alarm_enable(struct device *dev, unsigned int enable)
{
	struct apple_pmu_rtc *rtc = dev_get_drvdata(dev);
	__le32 comparator;
	int error;

	guard(mutex)(&rtc->transaction);
	if (!enable)
		return apple_pmu_rtc_stop_alarm(rtc);
	if (rtc->io_failed)
		return -EIO;
	error = regmap_bulk_read(rtc->map, apple_pmu_rtc_reg(rtc, rtc->hw->compare),
				 &comparator, sizeof(comparator));
	if (error)
		return error;
	error = apple_pmu_rtc_validate_alarm(rtc, le32_to_cpu(comparator), NULL);
	return error ?: apple_pmu_rtc_start_alarm(rtc);
}

static irqreturn_t apple_pmu_rtc_interrupt(int irq, void *context)
{
	struct device *dev = context;
	struct apple_pmu_rtc *rtc = dev_get_drvdata(dev);
	unsigned int event;
	int error;

	mutex_lock(&rtc->transaction);
	error = regmap_read(rtc->map, apple_pmu_rtc_reg(rtc, rtc->hw->event), &event);
	if (!error && (event & rtc->hw->event_bit))
		error = apple_pmu_rtc_stop_alarm(rtc);
	if (error) {
		rtc->io_failed = true;
		disable_irq_nosync(irq);
	}
	mutex_unlock(&rtc->transaction);
	if (error) {
		dev_err(dev, "cannot acknowledge RTC interrupt: %d\n", error);
		pm_wakeup_dev_event(dev, 0, true);
		return IRQ_HANDLED;
	}
	if (!(event & rtc->hw->event_bit))
		return IRQ_NONE;
	if (device_may_wakeup(dev))
		pm_wakeup_dev_event(dev, 0, true);
	rtc_update_irq(rtc->clock, 1, RTC_IRQF | RTC_AF);
	return IRQ_HANDLED;
}

/*
 * Firmware leaves the alarm armed even when it has no wake scheduled, with
 * the comparator set close to the end of 32-bit time. Keep an alarm that is
 * still pending within the supported range, so that the RTC core picks it
 * up at registration, and disarm anything else.
 */
static int apple_pmu_rtc_init_alarm(struct apple_pmu_rtc *rtc)
{
	unsigned int control, mask;
	__le32 comparator;
	int error;

	error = regmap_read(rtc->map, apple_pmu_rtc_reg(rtc, rtc->hw->control), &control);
	if (!error)
		error = regmap_read(rtc->map, apple_pmu_rtc_reg(rtc, rtc->hw->mask), &mask);
	if (!error)
		error = regmap_bulk_read(rtc->map, apple_pmu_rtc_reg(rtc, rtc->hw->compare),
					 &comparator, sizeof(comparator));
	if (error)
		return error;
	if ((control & APPLE_PMU_RTC_ARM) && !(mask & APPLE_PMU_RTC_ALARM)) {
		error = apple_pmu_rtc_validate_alarm(rtc, le32_to_cpu(comparator), NULL);
		if (!error)
			return 0;
		if (error != -ETIME && error != -ERANGE)
			return error;
	}
	return apple_pmu_rtc_stop_alarm(rtc);
}

/* The others' offsets are set through the SMC RTC. */
static const struct rtc_class_ops apple_pmu_rtc_ops = {
	.read_time = apple_pmu_rtc_read_time,
	.read_alarm = apple_pmu_rtc_read_alarm,
	.set_alarm = apple_pmu_rtc_set_alarm,
	.alarm_irq_enable = apple_pmu_rtc_alarm_enable,
};

static const struct rtc_class_ops apple_pmu_rtc_seconds_ops = {
	.read_time = apple_pmu_rtc_read_time,
	.set_time = apple_pmu_rtc_set_time,
	.read_alarm = apple_pmu_rtc_read_alarm,
	.set_alarm = apple_pmu_rtc_set_alarm,
	.alarm_irq_enable = apple_pmu_rtc_alarm_enable,
};

static int apple_pmu_rtc_prepare(struct device *dev)
{
	struct apple_pmu_rtc *rtc = dev_get_drvdata(dev);

	if (rtc->io_failed)
		return -EBUSY;
	/*
	 * A firmware-driven suspend programs the wake sources itself, and the
	 * alarm stays armed in the PMU, which stays powered. Only a sleep state
	 * without either has no way to bring the alarm back. Hibernation has no
	 * suspend target: the machine wakes from it by a cold boot, which needs
	 * nothing from the alarm.
	 */
	if (pm_suspend_target_state != PM_SUSPEND_ON &&
	    pm_suspend_target_state != PM_SUSPEND_TO_IDLE && !pm_suspend_via_firmware())
		return -EBUSY;
	return 0;
}

static const struct dev_pm_ops apple_pmu_rtc_pm = {
	.prepare = apple_pmu_rtc_prepare,
};

static void apple_pmu_rtc_release(void *context)
{
	struct device *dev = context;
	struct apple_pmu_rtc *rtc = dev_get_drvdata(dev);

	if (rtc->interrupt > 0) {
		disable_irq(rtc->interrupt);
		dev_pm_clear_wake_irq(dev);
	}
	mutex_lock(&rtc->transaction);
	if (apple_pmu_rtc_stop_alarm(rtc))
		dev_err(dev, "cannot disable RTC alarm on removal\n");
	mutex_unlock(&rtc->transaction);
	device_init_wakeup(dev, false);
}

static u16 apple_pmu_rtc_span(const struct apple_pmu_rtc_hw *hw)
{
	u16 end = hw->control + 1;

	end = max_t(u16, end, hw->counter + 6);
	end = max_t(u16, end, hw->compare + 4);
	end = max_t(u16, end, hw->mask + 1);
	end = max_t(u16, end, hw->event + 1);
	return end;
}

static int apple_pmu_rtc_parse_base(struct device *dev, struct apple_pmu_rtc *rtc)
{
	u32 base;
	u16 span = apple_pmu_rtc_span(rtc->hw);
	int error;

	error = of_property_read_u32(dev->of_node, "apple,rtc-base", &base);
	if (!error) {
		if (base > 0xffff || (u64)base + span > 0x10000)
			return dev_err_probe(dev, -EINVAL,
					     "invalid apple,rtc-base %#x (span %#x)\n",
					     base, span);
		rtc->base = base;
		return 0;
	}
	if (error == -EINVAL) {
		rtc->base = rtc->hw->base;
		return 0;
	}
	return dev_err_probe(dev, error, "failed to read apple,rtc-base\n");
}

static int apple_pmu_rtc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct apple_pmu_rtc *rtc;
	int error;

	rtc = devm_kzalloc(dev, sizeof(*rtc), GFP_KERNEL);
	if (!rtc)
		return -ENOMEM;
	rtc->hw = of_device_get_match_data(dev);
	if (!rtc->hw)
		return -EINVAL;
	error = apple_pmu_rtc_parse_base(dev, rtc);
	if (error)
		return error;
	rtc->map = dev_get_regmap(dev->parent, NULL);
	if (!rtc->map)
		return dev_err_probe(dev, -EPROBE_DEFER, "PMIC regmap unavailable\n");
	rtc->offset = devm_nvmem_cell_get(dev, "rtc_offset");
	if (IS_ERR(rtc->offset))
		return dev_err_probe(dev, PTR_ERR(rtc->offset), "RTC offset unavailable\n");
	/*
	 * Optional. T6050's PMU has the alarm interrupt, but its generation 4 SPMI controller
	 * cannot be described as an interrupt controller yet, so the device tree does not name
	 * it. The host is then not told of an alarm while it runs; the armed alarm still wakes
	 * the SoC from a sleep.
	 */
	rtc->interrupt = platform_get_irq_optional(pdev, 0);
	if (rtc->interrupt < 0 && rtc->interrupt != -ENXIO)
		return rtc->interrupt;
	mutex_init(&rtc->transaction);
	platform_set_drvdata(pdev, rtc);
	rtc->clock = devm_rtc_allocate_device(dev);
	if (IS_ERR(rtc->clock))
		return PTR_ERR(rtc->clock);
	rtc->clock->ops = rtc->hw->offset_in_seconds ? &apple_pmu_rtc_seconds_ops :
						       &apple_pmu_rtc_ops;
	rtc->clock->range_min = 0;
	rtc->clock->range_max = RTC_TIMESTAMP_END_9999;
	rtc->clock->alarm_offset_max = rtc->hw->max_delay;
	clear_bit(RTC_FEATURE_UPDATE_INTERRUPT, rtc->clock->features);
	error = device_init_wakeup(dev, true);
	if (error)
		return error;
	/*
	 * Let the IRQ core wake the system before the thread acknowledges the
	 * alarm over the parent PMIC's SPMI regmap. Off-domain wake routing is
	 * still supplied by the platform sleep implementation.
	 */
	if (rtc->interrupt > 0) {
		error = devm_request_threaded_irq(dev, rtc->interrupt, NULL,
						  apple_pmu_rtc_interrupt,
						  IRQF_NO_AUTOEN | IRQF_ONESHOT,
						  dev_name(dev), dev);
		if (error)
			goto disable_wakeup;
		error = dev_pm_set_wake_irq(dev, rtc->interrupt);
		if (error)
			goto disable_wakeup;
	}
	error = apple_pmu_rtc_init_alarm(rtc);
	if (error)
		goto disable_wakeup;
	error = devm_rtc_register_device(rtc->clock);
	if (error)
		goto disable_wakeup;
	error = devm_add_action_or_reset(dev, apple_pmu_rtc_release, dev);
	if (error)
		return error;
	if (rtc->interrupt > 0)
		enable_irq(rtc->interrupt);
	return 0;

disable_wakeup:
	dev_pm_clear_wake_irq(dev);
	device_init_wakeup(dev, false);
	return error;
}

static const struct of_device_id apple_pmu_rtc_match[] = {
	{ .compatible = "apple,j700-pmu-rtc", .data = &apple_pmu_rtc_baku },
	{ .compatible = "apple,t6041-pmu-rtc", .data = &apple_pmu_rtc_abbey },
	{ .compatible = "apple,t8112-pmu-rtc", .data = &apple_pmu_rtc_stowe },
	{ .compatible = "apple,t6000-pmu-rtc", .data = &apple_pmu_rtc_maverick },
	{ }
};
MODULE_DEVICE_TABLE(of, apple_pmu_rtc_match);

static struct platform_driver apple_pmu_rtc_driver = {
	.probe = apple_pmu_rtc_probe,
	.driver = {
		.name = "apple-pmu-rtc",
		.of_match_table = apple_pmu_rtc_match,
		.pm = &apple_pmu_rtc_pm,
	},
};
module_platform_driver(apple_pmu_rtc_driver);

MODULE_AUTHOR("Eryk Wieliczko <github@wieliczko.ninja>");
MODULE_DESCRIPTION("Apple PMU RTC alarm with retained-power s2idle");
MODULE_LICENSE("GPL");
