// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple mailbox driver
 *
 * Copyright The Asahi Linux Contributors
 *
 * This driver adds support for two mailbox variants (called ASC and M3 by
 * Apple) found in Apple SoCs such as the M1. It consists of two FIFOs used to
 * exchange 64+32 bit messages between the main CPU and a co-processor.
 * Various coprocessors implement different IPC protocols based on these simple
 * messages and shared memory buffers.
 *
 * Both the main CPU and the co-processor see the same set of registers but
 * the first FIFO (A2I) is always used to transfer messages from the application
 * processor (us) to the I/O processor and the second one (I2A) for the
 * other direction.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/ktime.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/sched.h>
#include <linux/soc/apple/mailbox.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <uapi/linux/sched/types.h>

#define APPLE_ASC_MBOX_CONTROL_FULL BIT(16)
#define APPLE_ASC_MBOX_CONTROL_EMPTY BIT(17)

#define APPLE_ASC_MBOX_A2I_CONTROL 0x110
/*
 * The co-processor's inbox enable. The J314s (T6000) ADT gives SEP's ASC v4
 * mailbox inbox-ctrl-offset 0x8110 (A2I_CONTROL of the block at 0x8000) with
 * inbox-ctrl-enable-mask 0x1. Not known for the other layouts.
 */
#define APPLE_ASC_MBOX_A2I_CONTROL_ENABLE BIT(0)
#define APPLE_ASC_MBOX_A2I_SEND0 0x800
#define APPLE_ASC_MBOX_A2I_SEND1 0x808
#define APPLE_ASC_MBOX_A2I_RECV0 0x810
#define APPLE_ASC_MBOX_A2I_RECV1 0x818

#define APPLE_ASC_MBOX_I2A_CONTROL 0x114
#define APPLE_ASC_MBOX_CONTROL_RECV_ENABLE BIT(0)
#define APPLE_ASC_MBOX_I2A_SEND0 0x820
#define APPLE_ASC_MBOX_I2A_SEND1 0x828
#define APPLE_ASC_MBOX_I2A_RECV0 0x830
#define APPLE_ASC_MBOX_I2A_RECV1 0x838

/* ASCWrap v6 embeds the unchanged ASC mailbox block at this offset. */
#define APPLE_ASCWRAP_V6_MBOX_OFFSET 0x8000
#define APPLE_ASCWRAP_V6_WRAPPER_SIZE 0x88000
#define APPLE_ASCWRAP_V6_IOP_VBAR_SIZE 0x8
#define APPLE_ASCWRAP_V6_CPU_CONTROL 0x44
#define APPLE_ASCWRAP_V6_CPU_STATUS 0x48
#define APPLE_ASCWRAP_V6_CPU_RUN BIT(4)
#define APPLE_ASCWRAP_V6_CPU_STOP_SECOND_CLEAR BIT(5)

#define APPLE_T8140_GFX_WRAPPER_BASE 0x482600000ULL
#define APPLE_T8140_GFX_IOP_VBAR_BASE 0x482050000ULL
#define APPLE_T8140_GFX1_WRAPPER_BASE 0x482e00000ULL
#define APPLE_T8140_GFX1_IOP_VBAR_BASE 0x482850000ULL
#define APPLE_T6040_GFX_WRAPPER_BASE 0x28a600000ULL
#define APPLE_T6040_GFX_IOP_VBAR_BASE 0x28a050000ULL
/* T8142 (M5) moves T8140's 0x4... GPU ASC bank to 0x5.... */
#define APPLE_T8142_ASCWRAP_BASE_DELTA 0x100000000ULL

/*
 * T8152 (J873) GPU ASCWrap v8 providers. The ADT gfx-asc/gfx1-asc nodes are
 * iop,ascwrap-v8 with reg[0] = wrapper (0x74000), reg[1] = iop-vbar (8) and
 * reg[2] = the post-office bank 0x316020000/0x10000, which is shared with
 * PMP, DCP, DCPEXT0/1 and SCALER0. Only the GFX/GFX1 0x80-byte windows of
 * that bank are claimed: offset (2 * msgbox-mailbox-num + !postoffice) *
 * 0x80 with msgbox-using-alias=1 (m1n1 asc.c) gives 0x316020100 (mailbox 1)
 * and 0x316020200 (mailbox 2). Each window is a counted FIFO: RX at +0,
 * TX at +0x10 and a status word at +0x20 that holds the RX occupancy and the
 * free TX slots.
 *
 * The wrapper is only touched through the lifecycle helpers, and every one
 * of those accesses is preceded by a read of the block's PMGR2 PSD service
 * (implicit services 81/82 at 0x303a15100/0x303a15200: state +0x80, ack
 * +0xbc). The provider never writes PSD registers.
 *
 * ASCWrap v8 has no mailbox-level interrupt control (has_irq_controls is
 * false): like the other ASC mailboxes, its level interrupts are masked at
 * the AIC. Every post-office receive is preceded by the same PSD check as
 * the wrapper accesses.
 */
#define APPLE_ASCWRAP_V8_WRAPPER_SIZE 0x74000
#define APPLE_ASCWRAP_V8_IOP_VBAR_SIZE 0x8
#define APPLE_ASCWRAP_V8_MBOX_SIZE 0x80
#define APPLE_ASCWRAP_V8_PSD_SIZE 0x100
/* m1n1 asc.c starts a v8 CPU with reg[0] + 0x44 bit 4. */
#define APPLE_ASCWRAP_V8_CPU_CONTROL 0x44
#define APPLE_ASCWRAP_V8_CPU_STATUS 0x48
#define APPLE_ASCWRAP_V8_CPU_RUN BIT(4)
#define APPLE_PSD_STATE 0x80
#define APPLE_PSD_ACK 0xbc
#define APPLE_PSD_STATE_MASK GENMASK(2, 0)
#define APPLE_T8152_GPU_ASC_PSD_ACTIVE 2
/* apple_mbox_ascwrap_v6_lifecycle.missing bit: CPU control not enabled. */
#define APPLE_ASCWRAP_V8_MISSING_CPU_CONTROL_APPROVAL BIT(0)

#define APPLE_T8152_GFX_WRAPPER_BASE 0x582600000ULL
#define APPLE_T8152_GFX_IOP_VBAR_BASE 0x582050000ULL
#define APPLE_T8152_GFX_MBOX_BASE 0x316020100ULL
#define APPLE_T8152_GFX_PSD_BASE 0x303a15100ULL
#define APPLE_T8152_GFX1_WRAPPER_BASE 0x582e00000ULL
#define APPLE_T8152_GFX1_IOP_VBAR_BASE 0x582850000ULL
#define APPLE_T8152_GFX1_MBOX_BASE 0x316020200ULL
#define APPLE_T8152_GFX1_PSD_BASE 0x303a15200ULL

/*
 * Allow starting or stopping the ASC CPU of a T8152 GPU wrapper by default
 * once the loader has enabled the GFX/GFX1 mailbox nodes; the provider still
 * verifies the role's PSD block is powered before touching wrapper MMIO.
 * Set ascwrap_v8_cpu_control=0 to refuse v8 CPU start/stop writes (-EPERM);
 * lifecycle reads are always allowed.
 */
static bool ascwrap_v8_cpu_control = true;
module_param(ascwrap_v8_cpu_control, bool, 0444);
MODULE_PARM_DESC(ascwrap_v8_cpu_control,
		 "Allow T8152 GPU ASCWrap v8 CPU start/stop writes (default: allow)");

/* Physical T6050 GPU windows, shared by J775D and J716c. */
#define APPLE_J775D_GFX_WRAPPER_BASE 0x2302600000ULL
#define APPLE_J775D_GFX_IOP_VBAR_BASE 0x2302050000ULL
#define APPLE_J775D_GFX1_WRAPPER_BASE 0x2302e00000ULL
#define APPLE_J775D_GFX1_IOP_VBAR_BASE 0x2302850000ULL

static_assert(APPLE_ASCWRAP_V6_MBOX_OFFSET + APPLE_ASC_MBOX_A2I_CONTROL ==
	      0x8110);
static_assert(APPLE_ASCWRAP_V6_MBOX_OFFSET + APPLE_ASC_MBOX_I2A_CONTROL ==
	      0x8114);
static_assert(APPLE_ASCWRAP_V6_MBOX_OFFSET + APPLE_ASC_MBOX_A2I_SEND0 ==
	      0x8800);
static_assert(APPLE_ASCWRAP_V6_MBOX_OFFSET + APPLE_ASC_MBOX_I2A_RECV0 ==
	      0x8830);

/*
 * The T8140 AOP "setup port": a second, smaller mailbox the AOP firmware
 * uses during its boot.
 */
#define APPLE_T8140_AOP_SETUP_A2I_CONTROL 0x000
#define APPLE_T8140_AOP_SETUP_I2A_CONTROL 0x004
#define APPLE_T8140_AOP_SETUP_A2I_SEND0   0x180
#define APPLE_T8140_AOP_SETUP_A2I_SEND1   0x188
#define APPLE_T8140_AOP_SETUP_I2A_RECV0   0x1b0
#define APPLE_T8140_AOP_SETUP_I2A_RECV1   0x1b8

#define APPLE_T8015_MBOX_A2I_CONTROL	0x108
#define APPLE_T8015_MBOX_I2A_CONTROL	0x10c

#define APPLE_M3_MBOX_CONTROL_FULL BIT(16)
#define APPLE_M3_MBOX_CONTROL_EMPTY BIT(17)

#define APPLE_M3_MBOX_A2I_CONTROL 0x50
#define APPLE_M3_MBOX_A2I_SEND0 0x60
#define APPLE_M3_MBOX_A2I_SEND1 0x68
#define APPLE_M3_MBOX_A2I_RECV0 0x70
#define APPLE_M3_MBOX_A2I_RECV1 0x78

#define APPLE_M3_MBOX_I2A_CONTROL 0x80
#define APPLE_M3_MBOX_I2A_SEND0 0x90
#define APPLE_M3_MBOX_I2A_SEND1 0x98
#define APPLE_M3_MBOX_I2A_RECV0 0xa0
#define APPLE_M3_MBOX_I2A_RECV1 0xa8

#define APPLE_M3_MBOX_IRQ_ENABLE 0x48
#define APPLE_M3_MBOX_IRQ_ACK 0x4c
#define APPLE_M3_MBOX_IRQ_A2I_EMPTY BIT(0)
#define APPLE_M3_MBOX_IRQ_A2I_NOT_EMPTY BIT(1)
#define APPLE_M3_MBOX_IRQ_I2A_EMPTY BIT(2)
#define APPLE_M3_MBOX_IRQ_I2A_NOT_EMPTY BIT(3)

#define APPLE_MBOX_MSG1_OUTCNT GENMASK(56, 52)
#define APPLE_MBOX_MSG1_INCNT GENMASK(51, 48)
#define APPLE_MBOX_MSG1_OUTPTR GENMASK(47, 44)
#define APPLE_MBOX_MSG1_INPTR GENMASK(43, 40)
#define APPLE_MBOX_MSG1_MSG GENMASK(31, 0)

#define APPLE_MBOX_TX_TIMEOUT 500
/*
 * The send-empty interrupt reports an empty FIFO, not free space. A sender
 * that waits for it also checks the FIFO this often.
 */
#define APPLE_MBOX_TX_RECHECK_MS 2
#define APPLE_G17_MBOX_RX_BUDGET 64
#define APPLE_G17_MBOX_ATOMIC_TX_US 1000

/* One firmware role of an ASCWrap v6 provider, at its fixed CPU-physical windows. */
struct apple_mbox_ascwrap_v6_role_desc {
	const char *name;
	enum apple_mbox_ascwrap_v6_role role;
	resource_size_t wrapper_base;
	resource_size_t iop_vbar_base;
};

struct apple_mbox_hw {
	unsigned int reg_offset;
	bool is_ascwrap_v6;
	const struct apple_mbox_ascwrap_v6_role_desc *ascwrap_v6_roles;
	unsigned int num_ascwrap_v6_roles;
	/* T8152 GPU ASCWrap v8: wrapper + iop-vbar + post-office window + PSD. */
	bool is_ascwrap_v8;
	/* Status word counts RX occupancy and free TX slots; paired transfers. */
	bool counted_fifo;
	bool ap_initializes_mailboxes;
	/* No interrupts: the consumer calls apple_mbox_poll() while it expects traffic. */
	bool polled;

	unsigned int control_full;
	unsigned int control_empty;

	unsigned int a2i_control;
	/* The inbox enable bit in a2i_control where it is known, else 0. */
	unsigned int a2i_enable;
	unsigned int a2i_send0;
	unsigned int a2i_send1;

	unsigned int i2a_control;
	unsigned int i2a_recv0;
	unsigned int i2a_recv1;

	bool has_irq_controls;
	unsigned int irq_enable;
	unsigned int irq_ack;
	unsigned int irq_bit_recv_not_empty;
	unsigned int irq_bit_send_empty;
};

/*
 * Provider-private state kept outside the consumer-visible struct apple_mbox.
 * Every provider is allocated as one of these; apple_mbox_get() hands out a
 * pointer to the embedded mailbox.
 */
struct apple_mbox_priv {
	struct apple_mbox mbox;
	/* ASCWrap v8 only: the provider's PMGR2 PSD service block (read-only). */
	void __iomem *psd_regs;
	/* rx_lock: an unpowered-PSD receive skip was logged this activation. */
	bool rx_psd_skip_logged;
};

static struct apple_mbox_priv *apple_mbox_to_priv(struct apple_mbox *mbox)
{
	return container_of(mbox, struct apple_mbox_priv, mbox);
}

/* Both ASCWrap generations share the consumer lifecycle API below. */
static bool apple_mbox_has_cpu_lifecycle(const struct apple_mbox *mbox)
{
	return mbox->hw->is_ascwrap_v6 || mbox->hw->is_ascwrap_v8;
}

/*
 * Read-only check that a v8 ASC block is powered before any wrapper MMIO.
 * The T8152 GFX/GFX1 services are active in state 2. Reading STATE clears
 * the transition ACK, so ACK is sampled first and not required to remain
 * set for steady-state access. The cold state 6 is rejected. Never writes
 * the PSD request register.
 */
static int apple_mbox_ascwrap_v8_psd_powered(struct apple_mbox *mbox,
					     u32 *state, u32 *ack)
{
	void __iomem *psd = apple_mbox_to_priv(mbox)->psd_regs;

	*state = 0;
	*ack = 0;
	if (!mbox->hw->is_ascwrap_v8 || !psd)
		return -ENODEV;

	*ack = readl(psd + APPLE_PSD_ACK);
	*state = readl(psd + APPLE_PSD_STATE);
	if (FIELD_GET(APPLE_PSD_STATE_MASK, *state) != APPLE_T8152_GPU_ASC_PSD_ACTIVE)
		return -EHOSTDOWN;

	return 0;
}

int apple_mbox_ascwrap_v6_get_lifecycle(
	struct apple_mbox *mbox,
	struct apple_mbox_ascwrap_v6_lifecycle *lifecycle)
{
	if (!mbox || !lifecycle)
		return -EINVAL;
	if (READ_ONCE(mbox->removing))
		return -ENODEV;
	if (!apple_mbox_has_cpu_lifecycle(mbox))
		return -EOPNOTSUPP;

	*lifecycle = mbox->ascwrap_v6;
	return 0;
}
EXPORT_SYMBOL_GPL(apple_mbox_ascwrap_v6_get_lifecycle);

int apple_mbox_ascwrap_v6_require_safe_cpu_lifecycle(struct apple_mbox *mbox)
{
	if (!mbox || !apple_mbox_has_cpu_lifecycle(mbox))
		return -EOPNOTSUPP;
	if (READ_ONCE(mbox->removing))
		return -ENODEV;

	/* Future provider revisions may report additional lifecycle work. */
	if (mbox->ascwrap_v6.missing)
		return -EOPNOTSUPP;

	return 0;
}
EXPORT_SYMBOL_GPL(apple_mbox_ascwrap_v6_require_safe_cpu_lifecycle);

static void apple_mbox_ascwrap_v6_run_off(struct apple_mbox *mbox)
{
	void __iomem *cpu_control;
	u32 val;

	if (mbox->hw->is_ascwrap_v8) {
		u32 state, ack;

		/*
		 * Reached only after an allowed v8 start. As m1n1
		 * asc_cpu_stop(): clear RUN at +0x44. An unpowered block cannot
		 * be running, and touching its wrapper would fault, so skip the
		 * write then.
		 */
		cpu_control = (u8 __iomem *)mbox->wrapper_regs +
			      APPLE_ASCWRAP_V8_CPU_CONTROL;
		if (apple_mbox_ascwrap_v8_psd_powered(mbox, &state, &ack)) {
			dev_warn(mbox->dev,
				 "ASCWrap v8 PSD state=%#x ack=%#x is not powered; CPU stop write skipped\n",
				 state, ack);
		} else {
			val = readl(cpu_control);
			writel(val & ~APPLE_ASCWRAP_V8_CPU_RUN, cpu_control);
		}
	} else {
		cpu_control = (u8 __iomem *)mbox->wrapper_regs +
			      APPLE_ASCWRAP_V6_CPU_CONTROL;

		/* Stop: clear RUN, reread, clear bit 5. */
		val = readl(cpu_control);
		writel(val & ~APPLE_ASCWRAP_V6_CPU_RUN, cpu_control);
		val = readl(cpu_control);
		writel(val & ~APPLE_ASCWRAP_V6_CPU_STOP_SECOND_CLEAR, cpu_control);
	}
}

static void apple_mbox_ascwrap_v6_stopped_locked(struct apple_mbox *mbox)
{
	mbox->ascwrap_v6_cpu_running = false;
	pm_runtime_mark_last_busy(mbox->dev);
	pm_runtime_put_autosuspend(mbox->dev);
}

static void apple_mbox_ascwrap_v6_stop_cpu_locked(struct apple_mbox *mbox)
{
	if (!mbox->ascwrap_v6_cpu_running)
		return;

	apple_mbox_ascwrap_v6_run_off(mbox);
	apple_mbox_ascwrap_v6_stopped_locked(mbox);
}

/*
 * A failed resume leaves the runtime PM error set, and runtime PM then fails
 * every later resume with -EINVAL without retrying the power domain.  The
 * provider keeps no state across a failed resume, so mark it suspended again
 * and let the next start retry the domain.
 */
static void apple_mbox_clear_resume_error(struct apple_mbox *mbox)
{
	if (mbox->dev->power.runtime_error)
		pm_runtime_set_suspended(mbox->dev);
}

int apple_mbox_ascwrap_v6_start_cpu(struct apple_mbox *mbox)
{
	void __iomem *cpu_control;
	u32 val;
	int ret = 0;

	if (!mbox || !apple_mbox_has_cpu_lifecycle(mbox) || !mbox->wrapper_regs)
		return -EOPNOTSUPP;
	/* See the ascwrap_v8_cpu_control parameter. */
	if (mbox->hw->is_ascwrap_v8 && !ascwrap_v8_cpu_control)
		return -EPERM;

	mutex_lock(&mbox->lifecycle_lock);
	if (mbox->removing) {
		ret = -ENODEV;
		goto out_unlock;
	}
	if (mbox->ascwrap_v6.missing) {
		ret = -EOPNOTSUPP;
		goto out_unlock;
	}
	if (mbox->ascwrap_v6_cpu_running) {
		ret = -EBUSY;
		goto out_unlock;
	}
	if (mbox->hw->is_ascwrap_v8) {
		u32 state, ack;

		ret = apple_mbox_ascwrap_v8_psd_powered(mbox, &state, &ack);
		if (ret) {
			dev_err(mbox->dev,
				"ASCWrap v8 PSD state=%#x ack=%#x is not powered; CPU start refused\n",
				state, ack);
			goto out_unlock;
		}
	}

	ret = pm_runtime_resume_and_get(mbox->dev);
	if (ret) {
		dev_err(mbox->dev, "ASC CPU start: runtime resume failed: %d\n", ret);
		apple_mbox_clear_resume_error(mbox);
		goto out_unlock;
	}

	if (mbox->hw->is_ascwrap_v8) {
		/* As m1n1 asc_cpu_start(): set RUN at reg[0] + 0x44 if not already set. */
		cpu_control = (u8 __iomem *)mbox->wrapper_regs +
			      APPLE_ASCWRAP_V8_CPU_CONTROL;
		val = readl(cpu_control);
		if (!(val & APPLE_ASCWRAP_V8_CPU_RUN))
			writel(val | APPLE_ASCWRAP_V8_CPU_RUN, cpu_control);
	} else {
		cpu_control = (u8 __iomem *)mbox->wrapper_regs +
			      APPLE_ASCWRAP_V6_CPU_CONTROL;

		/* Start: read, set RUN, write. */
		val = readl(cpu_control);
		writel(val | APPLE_ASCWRAP_V6_CPU_RUN, cpu_control);
	}
	mbox->ascwrap_v6_cpu_running = true;

out_unlock:
	mutex_unlock(&mbox->lifecycle_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_mbox_ascwrap_v6_start_cpu);

int apple_mbox_ascwrap_v6_stop_cpu(struct apple_mbox *mbox)
{
	int ret = 0;

	if (!mbox || !apple_mbox_has_cpu_lifecycle(mbox) || !mbox->wrapper_regs)
		return -EOPNOTSUPP;
	/* See the ascwrap_v8_cpu_control parameter. */
	if (mbox->hw->is_ascwrap_v8 && !ascwrap_v8_cpu_control)
		return -EPERM;

	mutex_lock(&mbox->lifecycle_lock);
	if (mbox->removing) {
		ret = -ENODEV;
		goto out_unlock;
	}

	/* A no-op unless this provider started the CPU itself. */
	apple_mbox_ascwrap_v6_stop_cpu_locked(mbox);

out_unlock:
	mutex_unlock(&mbox->lifecycle_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_mbox_ascwrap_v6_stop_cpu);

void __iomem *apple_mbox_ascwrap_v6_cpu_control(struct apple_mbox *mbox)
{
	if (!mbox || !apple_mbox_has_cpu_lifecycle(mbox) || !mbox->wrapper_regs)
		return NULL;

	if (mbox->hw->is_ascwrap_v8)
		return (u8 __iomem *)mbox->wrapper_regs + APPLE_ASCWRAP_V8_CPU_CONTROL;
	return (u8 __iomem *)mbox->wrapper_regs + APPLE_ASCWRAP_V6_CPU_CONTROL;
}
EXPORT_SYMBOL_GPL(apple_mbox_ascwrap_v6_cpu_control);

/* No lock and no runtime PM: the registers alone, as apple_mbox_ascwrap_v6_stop_cpu() has them. */
void apple_mbox_ascwrap_v6_stop_cpu_atomic(struct apple_mbox *mbox)
{
	if (!mbox || !apple_mbox_has_cpu_lifecycle(mbox) || !mbox->wrapper_regs)
		return;
	if (!mbox->hw->is_ascwrap_v8 && !READ_ONCE(mbox->ascwrap_v6_cpu_running))
		return;

	apple_mbox_ascwrap_v6_run_off(mbox);
}
EXPORT_SYMBOL_GPL(apple_mbox_ascwrap_v6_stop_cpu_atomic);

int apple_mbox_ascwrap_v6_cpu_stopped(struct apple_mbox *mbox)
{
	int ret = 0;

	if (!mbox || !apple_mbox_has_cpu_lifecycle(mbox) || !mbox->wrapper_regs)
		return -EOPNOTSUPP;

	mutex_lock(&mbox->lifecycle_lock);
	if (mbox->removing)
		ret = -ENODEV;
	else if (mbox->ascwrap_v6_cpu_running)
		apple_mbox_ascwrap_v6_stopped_locked(mbox);
	mutex_unlock(&mbox->lifecycle_lock);

	return ret;
}
EXPORT_SYMBOL_GPL(apple_mbox_ascwrap_v6_cpu_stopped);

static bool apple_mbox_is_g17(const struct apple_mbox *mbox)
{
	return (!mbox->hw || !mbox->hw->is_ascwrap_v8) &&
	       (mbox->ascwrap_v6.role == APPLE_MBOX_ASCWRAP_V6_ROLE_GFX ||
		mbox->ascwrap_v6.role == APPLE_MBOX_ASCWRAP_V6_ROLE_GFX1);
}
int apple_mbox_ascwrap_v6_get_cpu_state(struct apple_mbox *mbox,
				     u32 *control, u32 *status)
{
	int ret = 0;

	if (!mbox || !control || !status || !apple_mbox_has_cpu_lifecycle(mbox) ||
	    !mbox->wrapper_regs)
		return -EOPNOTSUPP;
	mutex_lock(&mbox->lifecycle_lock);
	if (mbox->removing) {
		ret = -ENODEV;
	} else if (mbox->hw->is_ascwrap_v8) {
		u32 state, ack;

		/* PSD check first; an unpowered wrapper read would SError. */
		*control = 0;
		*status = 0;
		ret = apple_mbox_ascwrap_v8_psd_powered(mbox, &state, &ack);
		if (ret) {
			dev_info_ratelimited(mbox->dev,
					     "ASCWrap v8 PSD state=%#x ack=%#x is not powered; CPU_CONTROL/STATUS reads skipped\n",
					     state, ack);
		} else {
			*control = readl((u8 __iomem *)mbox->wrapper_regs +
					 APPLE_ASCWRAP_V8_CPU_CONTROL);
			*status = readl((u8 __iomem *)mbox->wrapper_regs +
					APPLE_ASCWRAP_V8_CPU_STATUS);
			dev_dbg(mbox->dev,
				"ASCWrap v8 PSD state=%#x ack=%#x CPU_CONTROL=%#x CPU_STATUS=%#x\n",
				state, ack, *control, *status);
		}
	} else {
		*control = readl(mbox->wrapper_regs + APPLE_ASCWRAP_V6_CPU_CONTROL);
		*status = readl(mbox->wrapper_regs + APPLE_ASCWRAP_V6_CPU_STATUS);
	}
	mutex_unlock(&mbox->lifecycle_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_mbox_ascwrap_v6_get_cpu_state);

static bool apple_mbox_tx_full(struct apple_mbox *mbox, u32 status)
{
	if (mbox->hw->counted_fifo)
		return !(status & mbox->hw->control_full);
	return status & mbox->hw->control_full;
}

static bool apple_mbox_rx_empty(struct apple_mbox *mbox, u32 status)
{
	if (mbox->hw->counted_fifo)
		return !(status & mbox->hw->control_empty);
	return status & mbox->hw->control_empty;
}

/*
 * A counted FIFO transfers each message with one paired access. Its status
 * word holds the RX occupancy and the free TX slots, not full/empty flags.
 * Keep the two words of a message together.
 */
static void apple_mbox_write_msg(struct apple_mbox *mbox,
				 struct apple_mbox_msg msg)
{
	u64 high = FIELD_PREP(APPLE_MBOX_MSG1_MSG, msg.msg1);

#ifdef CONFIG_ARM64
	if (mbox->hw->counted_fifo) {
		u64 low = (__force u64)cpu_to_le64(msg.msg0);

		high = (__force u64)cpu_to_le64(high);
		wmb();
		asm volatile("stp %0, %1, [%2]"
			     : : "r" (low), "r" (high),
				 "r" (mbox->regs + mbox->hw->a2i_send0)
			     : "memory");
	} else
#endif
	{
		writeq_relaxed(msg.msg0, mbox->regs + mbox->hw->a2i_send0);
		writeq_relaxed(high, mbox->regs + mbox->hw->a2i_send1);
	}
}

static struct apple_mbox_msg apple_mbox_read_msg(struct apple_mbox *mbox)
{
	struct apple_mbox_msg msg;
	u64 low, high;

#ifdef CONFIG_ARM64
	if (mbox->hw->counted_fifo) {
		asm volatile("ldp %0, %1, [%2]"
			     : "=&r" (low), "=&r" (high)
			     : "r" (mbox->regs + mbox->hw->i2a_recv0)
			     : "memory");
		rmb();
		low = le64_to_cpu((__force __le64)low);
		high = le64_to_cpu((__force __le64)high);
	} else
#endif
	{
		low = readq_relaxed(mbox->regs + mbox->hw->i2a_recv0);
		high = readq_relaxed(mbox->regs + mbox->hw->i2a_recv1);
	}
	msg.msg0 = low;
	msg.msg1 = FIELD_GET(APPLE_MBOX_MSG1_MSG, high);
	return msg;
}

static bool apple_mbox_pop_fifo(struct apple_mbox *mbox,
				struct apple_mbox_msg *msg)
{
	u32 mbox_ctrl = readl_relaxed(mbox->regs + mbox->hw->i2a_control);

	if (apple_mbox_rx_empty(mbox, mbox_ctrl))
		return false;

	*msg = apple_mbox_read_msg(mbox);
	return true;
}

static bool apple_mbox_pop_hw_locked(struct apple_mbox *mbox,
				     struct apple_mbox_msg *msg)
{
	if (mbox->rx_deferred_valid) {
		*msg = mbox->rx_deferred;
		mbox->rx_deferred_valid = false;
		return true;
	}
	return apple_mbox_pop_fifo(mbox, msg);
}

/*
 * Ordinary non-threaded mailboxes without mailbox-level IRQ controls
 * (including ASC v4) never register apple_mbox_recv_hardirq() and never
 * populate rx_deferred_valid. Every RX reader, poller, callback swap, and
 * teardown already holds rx_lock, so per-pop rx_hw_lock pairs are redundant.
 */
static bool apple_mbox_rx_uses_outer_lock(const struct apple_mbox *mbox)
{
	return !mbox->rx_threaded && !apple_mbox_is_g17(mbox) &&
	       !mbox->hw->has_irq_controls;
}

/* Opt-in primitives: do not inherit the normal sender/poller's wait budgets. */
int apple_mbox_send_nowait(struct apple_mbox *mbox, struct apple_mbox_msg msg)
{
	unsigned long flags;
	int ret = 0;

	local_irq_save(flags);
	if (!spin_trylock(&mbox->tx_lock)) {
		local_irq_restore(flags);
		return -EBUSY;
	}
	if (READ_ONCE(mbox->removing) || !READ_ONCE(mbox->active))
		ret = -ENODEV;
	else if (mbox->hw->is_ascwrap_v8)
		ret = -EOPNOTSUPP;
	else if (apple_mbox_tx_full(mbox,
		 readl_relaxed(mbox->regs + mbox->hw->a2i_control)))
		ret = -EAGAIN;
	else
		apple_mbox_write_msg(mbox, msg);
	spin_unlock_irqrestore(&mbox->tx_lock, flags);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_mbox_send_nowait);

int apple_mbox_recv_nowait(struct apple_mbox *mbox, struct apple_mbox_msg *msg)
{
	unsigned long flags;
	int ret = 0;

	local_irq_save(flags);
	if (!spin_trylock(&mbox->rx_lock)) {
		local_irq_restore(flags);
		return -EBUSY;
	}
	if (READ_ONCE(mbox->removing) || !READ_ONCE(mbox->active) || !mbox->rx)
		ret = -ENODEV;
	else if (mbox->hw->is_ascwrap_v8)
		ret = -EOPNOTSUPP;
	else if (apple_mbox_rx_uses_outer_lock(mbox)) {
		if (apple_mbox_pop_fifo(mbox, msg))
			ret = 1;
	} else {
		unsigned long hw_flags;

		raw_spin_lock_irqsave(&mbox->rx_hw_lock, hw_flags);
		if (apple_mbox_pop_hw_locked(mbox, msg))
			ret = 1;
		if (mbox->hw->has_irq_controls)
			writel_relaxed(mbox->hw->irq_bit_recv_not_empty,
				       mbox->regs + mbox->hw->irq_ack);
		raw_spin_unlock_irqrestore(&mbox->rx_hw_lock, hw_flags);
	}
	spin_unlock_irqrestore(&mbox->rx_lock, flags);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_mbox_recv_nowait);

int apple_mbox_send(struct apple_mbox *mbox, const struct apple_mbox_msg msg,
		    bool atomic)
{
	unsigned long flags, remaining, now;
	unsigned long deadline = jiffies + msecs_to_jiffies(APPLE_MBOX_TX_TIMEOUT);
	int ret;
	u32 mbox_ctrl;
	long t;

	spin_lock_irqsave(&mbox->tx_lock, flags);
	if (unlikely(READ_ONCE(mbox->removing))) {
		spin_unlock_irqrestore(&mbox->tx_lock, flags);
		return -ENODEV;
	}
	mbox_ctrl = readl_relaxed(mbox->regs + mbox->hw->a2i_control);

	while (apple_mbox_tx_full(mbox, mbox_ctrl)) {
		now = jiffies;
		if (time_after_eq(now, deadline)) {
			u32 i2a = readl_relaxed(mbox->regs + mbox->hw->i2a_control);

			spin_unlock_irqrestore(&mbox->tx_lock, flags);
			if (mbox->irq_send_empty >= 0)
				dev_err(mbox->dev,
					"TX wait failed a2i=%#x i2a=%#x full=%#x send_irq=%d recv_irq=%d msg=%#llx/%#x\n",
					mbox_ctrl, i2a, mbox->hw->control_full,
					mbox->irq_send_empty,
					mbox->irq_recv_not_empty,
					msg.msg0, msg.msg1);
			return -ETIMEDOUT;
		}
		remaining = deadline - now;
		if (apple_mbox_is_g17(mbox) && !atomic && mbox->irq_send_empty < 0) {
			/* The GPU has no send-empty IRQ. Do not busy wait with IRQs
			 * off while dead firmware keeps its FIFO full. Recheck both
			 * the removal fence and the one absolute deadline on retry.
			 */
			spin_unlock_irqrestore(&mbox->tx_lock, flags);
			usleep_range(1000, 2000);
			spin_lock_irqsave(&mbox->tx_lock, flags);
			if (unlikely(READ_ONCE(mbox->removing))) {
				spin_unlock_irqrestore(&mbox->tx_lock, flags);
				return -ENODEV;
			}
			mbox_ctrl = readl_relaxed(mbox->regs + mbox->hw->a2i_control);
			continue;
		}
		if (atomic || mbox->irq_send_empty < 0) {
			ret = readl_poll_timeout_atomic(
				mbox->regs + mbox->hw->a2i_control, mbox_ctrl,
				!apple_mbox_tx_full(mbox, mbox_ctrl), 100,
				apple_mbox_is_g17(mbox) ? APPLE_G17_MBOX_ATOMIC_TX_US :
				APPLE_MBOX_TX_TIMEOUT * 1000);

			if (ret) {
				spin_unlock_irqrestore(&mbox->tx_lock, flags);
				return ret;
			}

			break;
		}
		/*
		 * The interrupt is level triggered and will keep firing as long as the
		 * FIFO is empty. It will also keep firing if the FIFO was empty
		 * at any point in the past until it has been acknowledged at the
		 * mailbox level. By acknowledging it here we can ensure that we will
		 * only get the interrupt once the FIFO has been cleared again.
		 * If the FIFO is already empty before the ack it will fire again
		 * immediately after the ack.
		 */
		if (mbox->hw->has_irq_controls) {
			writel_relaxed(mbox->hw->irq_bit_send_empty,
				       mbox->regs + mbox->hw->irq_ack);
		}
		reinit_completion(&mbox->tx_empty);
		if (!mbox->tx_irq_unmasked) {
			mbox->tx_irq_unmasked = true;
			enable_irq(mbox->irq_send_empty);
		}
		spin_unlock_irqrestore(&mbox->tx_lock, flags);

		/*
		 * The firmware can take messages without emptying the FIFO,
		 * which raises no interrupt, so check it again after a short
		 * wait; the deadline above ends the loop. Other senders may be
		 * waiting on the same interrupt: a sender that gives up leaves
		 * it unmasked for them. The handler masks it when it fires,
		 * and removal masks it otherwise.
		 */
		/* Not for the freezer's signal: a message half sent can break a handshake. */
		t = wait_for_completion_killable_timeout(
			&mbox->tx_empty,
			min(remaining, msecs_to_jiffies(APPLE_MBOX_TX_RECHECK_MS)));
		if (t < 0)
			return t;

		spin_lock_irqsave(&mbox->tx_lock, flags);
		if (unlikely(READ_ONCE(mbox->removing))) {
			spin_unlock_irqrestore(&mbox->tx_lock, flags);
			return -ENODEV;
		}
		mbox_ctrl = readl_relaxed(mbox->regs + mbox->hw->a2i_control);
	}

	apple_mbox_write_msg(mbox, msg);

	spin_unlock_irqrestore(&mbox->tx_lock, flags);

	return 0;
}
EXPORT_SYMBOL(apple_mbox_send);

static irqreturn_t apple_mbox_send_empty_irq(int irq, void *data)
{
	struct apple_mbox *mbox = data;

	/*
	 * We don't need to acknowledge the interrupt at the mailbox level
	 * here even if supported by the hardware. It will keep firing but that
	 * doesn't matter since it's disabled at the main interrupt controller.
	 * apple_mbox_send will acknowledge it before enabling
	 * it at the main controller again.
	 */
	spin_lock(&mbox->tx_lock);
	if (mbox->tx_irq_unmasked) {
		disable_irq_nosync(mbox->irq_send_empty);
		mbox->tx_irq_unmasked = false;
	}
	/*
	 * Wake every waiting sender, not just one. The interrupt is now
	 * masked, so a sender left asleep would only wake at its timeout,
	 * with room in the FIFO. A woken sender that still finds the FIFO
	 * full rearms the interrupt before it waits again.
	 */
	complete_all(&mbox->tx_empty);
	spin_unlock(&mbox->tx_lock);

	return IRQ_HANDLED;
}

static int apple_mbox_poll_locked(struct apple_mbox *mbox)
{
	struct apple_mbox_msg msg;
	int ret = 0;
	u32 budget = apple_mbox_is_g17(mbox) ? APPLE_G17_MBOX_RX_BUDGET : U32_MAX;
	bool outer_only = apple_mbox_rx_uses_outer_lock(mbox);

	lockdep_assert_held(&mbox->rx_lock);

	/* A stopped receiver may still have firmware traffic in its FIFO. */
	if (!mbox->rx)
		return 0;
	if (mbox->hw->is_ascwrap_v8) {
		struct apple_mbox_priv *priv = apple_mbox_to_priv(mbox);
		u32 state, ack;

		/* PSD check before the post-office status read. */
		ret = apple_mbox_ascwrap_v8_psd_powered(mbox, &state, &ack);
		if (ret) {
			if (!priv->rx_psd_skip_logged)
				dev_info(mbox->dev,
					 "ASCWrap v8 PSD state=%#x ack=%#x is not powered; receive skipped\n",
					 state, ack);
			priv->rx_psd_skip_logged = true;
			return ret;
		}
	}
	if (outer_only) {
		while (budget-- && apple_mbox_pop_fifo(mbox, &msg)) {
			mbox->rx(mbox, msg, mbox->cookie);
			ret++;
		}
		return ret;
	}
	while (budget--) {
		unsigned long hw_flags;
		bool got;

		raw_spin_lock_irqsave(&mbox->rx_hw_lock, hw_flags);
		got = apple_mbox_pop_hw_locked(mbox, &msg);
		raw_spin_unlock_irqrestore(&mbox->rx_hw_lock, hw_flags);
		if (!got)
			break;

		mbox->rx(mbox, msg, mbox->cookie);
		ret++;
	}

	/*
	 * The interrupt will keep firing even if there are no more messages
	 * unless we also acknowledge it at the mailbox level here.
	 * There's no race if a message comes in between the check in the while
	 * loop above and the ack below: If a new messages arrives inbetween
	 * those two the interrupt will just fire again immediately after the
	 * ack since it's level triggered.
	 */
	if (mbox->hw->has_irq_controls) {
		unsigned long hw_flags;

		raw_spin_lock_irqsave(&mbox->rx_hw_lock, hw_flags);
		writel_relaxed(mbox->hw->irq_bit_recv_not_empty,
			       mbox->regs + mbox->hw->irq_ack);
		raw_spin_unlock_irqrestore(&mbox->rx_hw_lock, hw_flags);
	}

	return ret;
}

/*
 * Threaded receive handler only: apply the consumer's minimum utilization to
 * this thread. As an RT thread it otherwise runs with the RT default, which
 * makes schedutil raise its CPU cluster to the top frequency on every message.
 */
static void apple_mbox_apply_rx_util_min(struct apple_mbox *mbox)
{
	int util_min = READ_ONCE(mbox->rx_util_min);
	struct sched_attr attr = {
		.sched_policy = current->policy,
		.sched_priority = current->rt_priority,
		.sched_flags = SCHED_FLAG_KEEP_ALL | SCHED_FLAG_UTIL_CLAMP_MIN,
	};

	if (util_min == mbox->rx_util_min_applied)
		return;
	/* -1 resets the clamp to the default, which follows the RT sysctl. */
	attr.sched_util_min = util_min;
	if (!sched_setattr_nocheck(current, &attr))
		mbox->rx_util_min_applied = util_min;
}

int apple_mbox_set_rx_util_min(struct apple_mbox *mbox, int util_min)
{
	if (!IS_ENABLED(CONFIG_UCLAMP_TASK) || !mbox->rx_threaded)
		return -EOPNOTSUPP;
	if (util_min < -1 || util_min > SCHED_CAPACITY_SCALE)
		return -EINVAL;
	WRITE_ONCE(mbox->rx_util_min, util_min);
	return 0;
}
EXPORT_SYMBOL_GPL(apple_mbox_set_rx_util_min);

static irqreturn_t apple_mbox_recv_hardirq(int irq, void *data)
{
	struct apple_mbox *mbox = data;
	struct apple_mbox_msg msg;
	unsigned long flags;
	u32 mbox_ctrl;
	u32 budget = APPLE_G17_MBOX_RX_BUDGET;
	int consumed = 0;
	bool need_thread = false;

	if (READ_ONCE(mbox->rx_util_min) != mbox->rx_util_min_applied)
		return IRQ_WAKE_THREAD;

	raw_spin_lock_irqsave(&mbox->rx_hw_lock, flags);
	if (unlikely(READ_ONCE(mbox->removing)) || !mbox->rx_fast ||
	    mbox->rx_deferred_valid || mbox->rx_flooded) {
		raw_spin_unlock_irqrestore(&mbox->rx_hw_lock, flags);
		return IRQ_WAKE_THREAD;
	}

	mbox_ctrl = readl_relaxed(mbox->regs + mbox->hw->i2a_control);
	while (!apple_mbox_rx_empty(mbox, mbox_ctrl) && budget--) {
		msg = apple_mbox_read_msg(mbox);
		if (!mbox->rx_fast(mbox, msg, mbox->cookie)) {
			mbox->rx_deferred = msg;
			mbox->rx_deferred_valid = true;
			need_thread = true;
			break;
		}
		consumed++;
		mbox_ctrl = readl_relaxed(mbox->regs + mbox->hw->i2a_control);
	}

	if (need_thread) {
		raw_spin_unlock_irqrestore(&mbox->rx_hw_lock, flags);
		return IRQ_WAKE_THREAD;
	}

	if (consumed == APPLE_G17_MBOX_RX_BUDGET) {
		mbox->rx_flooded = true;
		raw_spin_unlock_irqrestore(&mbox->rx_hw_lock, flags);
		return IRQ_WAKE_THREAD;
	}

	if (mbox->hw->has_irq_controls)
		writel_relaxed(mbox->hw->irq_bit_recv_not_empty,
			       mbox->regs + mbox->hw->irq_ack);
	raw_spin_unlock_irqrestore(&mbox->rx_hw_lock, flags);

	if ((mbox->hw->is_ascwrap_v8 || mbox->hw->is_ascwrap_v6) &&
	    !mbox->hw->has_irq_controls && consumed <= 0)
		return IRQ_NONE;

	return IRQ_HANDLED;
}

static irqreturn_t apple_mbox_recv_irq(int irq, void *data)
{
	struct apple_mbox *mbox = data;
	unsigned long flags;
	int consumed = 0;
	bool flooded = false;
	bool applied = false;

	/* Only the G17 receive handler is threaded (see apple_mbox_probe()). */
	if (mbox->rx_threaded) {
		if (READ_ONCE(mbox->rx_util_min) != mbox->rx_util_min_applied) {
			apple_mbox_apply_rx_util_min(mbox);
			applied = true;
		}
		raw_spin_lock_irqsave(&mbox->rx_hw_lock, flags);
		if (mbox->rx_flooded && !mbox->rx_deferred_valid) {
			mbox->rx_flooded = false;
			flooded = true;
		}
		raw_spin_unlock_irqrestore(&mbox->rx_hw_lock, flags);
		if (flooded) {
			/*
			 * The primary handler already drained a full budget:
			 * back off immediately so the per-cycle flood bound is
			 * not doubled. The level IRQ stays masked during sleep.
			 */
			usleep_range(1000, 2000);
			return IRQ_HANDLED;
		}
	}

	spin_lock_irqsave(&mbox->rx_lock, flags);
	if (likely(!READ_ONCE(mbox->removing)))
		consumed = apple_mbox_poll_locked(mbox);
	spin_unlock_irqrestore(&mbox->rx_lock, flags);

	/* G17 uses a oneshot threaded IRQ. Leave it masked during this sleep
	 * so a firmware flood cannot monopolize a CPU at IRQ-thread priority.
	 * The level condition retriggers after return; no message is discarded.
	 */
	if (apple_mbox_is_g17(mbox) && consumed == APPLE_G17_MBOX_RX_BUDGET)
		usleep_range(1000, 2000);

	/*
	 * An ASCWrap mailbox without IRQ controls cannot acknowledge a
	 * receive at the mailbox, so a level line that fires with nothing
	 * read (PSD not powered, or an empty FIFO) fires again at once.
	 * Report it unhandled, so that the IRQ core disables a line that
	 * keeps doing that.
	 */
	if ((mbox->hw->is_ascwrap_v8 || mbox->hw->is_ascwrap_v6) &&
	    !mbox->hw->has_irq_controls && consumed <= 0 && !applied)
		return IRQ_NONE;

	return IRQ_HANDLED;
}

bool apple_mbox_send_ready(struct apple_mbox *mbox)
{
	return !apple_mbox_tx_full(mbox, readl_relaxed(mbox->regs + mbox->hw->a2i_control));
}
EXPORT_SYMBOL(apple_mbox_send_ready);

int apple_mbox_poll(struct apple_mbox *mbox)
{
	unsigned long flags;
	int ret;

	spin_lock_irqsave(&mbox->rx_lock, flags);
	if (unlikely(READ_ONCE(mbox->removing)))
		ret = -ENODEV;
	else
		ret = apple_mbox_poll_locked(mbox);
	spin_unlock_irqrestore(&mbox->rx_lock, flags);

	return ret;
}
EXPORT_SYMBOL(apple_mbox_poll);

/* RAM-only capability check, before a client sends an irreversible request. */
bool apple_mbox_poll_one_supported(struct apple_mbox *mbox)
{
	return !mbox->hw->is_ascwrap_v8 && !mbox->hw->has_irq_controls;
}
EXPORT_SYMBOL_GPL(apple_mbox_poll_one_supported);

/*
 * One message with the receive IRQ held. No MMIO follows its callback, including
 * a status reread or IRQ ACK. 0 means empty, 1 consumed, <0 error. This narrow
 * primitive is not a receive protocol for ACK/PSD-based transports.
 */
int apple_mbox_poll_one(struct apple_mbox *mbox)
{
	struct apple_mbox_msg msg;
	unsigned long flags;
	bool got;
	int ret = 0;

	spin_lock_irqsave(&mbox->rx_lock, flags);
	if (unlikely(READ_ONCE(mbox->removing))) {
		ret = -ENODEV;
		goto out;
	}
	if (!apple_mbox_poll_one_supported(mbox)) {
		ret = -EOPNOTSUPP;
		goto out;
	}
	if (!mbox->rx)
		goto out;
	if (apple_mbox_rx_uses_outer_lock(mbox)) {
		got = apple_mbox_pop_fifo(mbox, &msg);
	} else {
		unsigned long hw_flags;

		raw_spin_lock_irqsave(&mbox->rx_hw_lock, hw_flags);
		got = apple_mbox_pop_hw_locked(mbox, &msg);
		raw_spin_unlock_irqrestore(&mbox->rx_hw_lock, hw_flags);
	}
	if (got) {
		mbox->rx(mbox, msg, mbox->cookie);
		ret = 1;
	}
out:
	spin_unlock_irqrestore(&mbox->rx_lock, flags);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_mbox_poll_one);

/* The mailbox-level enables, which the mailbox's power domain does not keep. */
static void apple_mbox_enable_hw(struct apple_mbox *mbox)
{
	u32 control;

	if (mbox->hw->ap_initializes_mailboxes) {
		/* The primary T8140 outbox requires its enable bit before use. */
		control = readl(mbox->regs + mbox->hw->i2a_control);
		writel(control | BIT(0), mbox->regs + mbox->hw->i2a_control);
	}

	/*
	 * Only some variants of this mailbox HW provide interrupt control
	 * at the mailbox level. We therefore need to handle enabling/disabling
	 * interrupts at the main interrupt controller anyway for hardware that
	 * doesn't. Just always keep the interrupts we care about enabled at
	 * the mailbox level so that both hardware revisions behave almost
	 * the same.
	 */
	if (mbox->hw->has_irq_controls) {
		writel_relaxed(mbox->hw->irq_bit_recv_not_empty |
				       mbox->hw->irq_bit_send_empty,
			       mbox->regs + mbox->hw->irq_enable);
	}
}

int apple_mbox_start(struct apple_mbox *mbox)
{
	int ret = 0;

	mutex_lock(&mbox->lifecycle_lock);
	if (mbox->removing) {
		ret = -ENODEV;
		goto out_unlock;
	}
	if (mbox->active)
		goto out_unlock;

	ret = pm_runtime_resume_and_get(mbox->dev);
	if (ret) {
		dev_err(mbox->dev, "mailbox start: runtime resume failed: %d\n", ret);
		apple_mbox_clear_resume_error(mbox);
		goto out_unlock;
	}

	apple_mbox_enable_hw(mbox);

	if (mbox->hw->is_ascwrap_v8) {
		unsigned long flags;

		/* Log one unpowered-PSD receive skip per activation. */
		spin_lock_irqsave(&mbox->rx_lock, flags);
		apple_mbox_to_priv(mbox)->rx_psd_skip_logged = false;
		spin_unlock_irqrestore(&mbox->rx_lock, flags);
	}

	if (mbox->irq_recv_not_empty >= 0)
		enable_irq(mbox->irq_recv_not_empty);
	WRITE_ONCE(mbox->active, true);

out_unlock:
	mutex_unlock(&mbox->lifecycle_lock);
	return ret;
}
EXPORT_SYMBOL(apple_mbox_start);

static void apple_mbox_stop_locked(struct apple_mbox *mbox)
{
	if (!mbox->active)
		return;

	WRITE_ONCE(mbox->active, false);
	if (mbox->irq_recv_not_empty >= 0)
		disable_irq(mbox->irq_recv_not_empty);
	pm_runtime_mark_last_busy(mbox->dev);
	pm_runtime_put_autosuspend(mbox->dev);
}

void apple_mbox_stop(struct apple_mbox *mbox)
{
	mutex_lock(&mbox->lifecycle_lock);
	apple_mbox_stop_locked(mbox);
	mutex_unlock(&mbox->lifecycle_lock);
}
EXPORT_SYMBOL(apple_mbox_stop);

/*
 * Bit 0 of the receive control word, read and written back. A client whose
 * firmware powers itself down clears it when the firmware has answered, and sets
 * it before starting the firmware again. That it gates receiving is inferred.
 */
void apple_mbox_set_recv_enabled(struct apple_mbox *mbox, bool enabled)
{
	unsigned long flags;
	u32 val;

	if (mbox->hw->counted_fifo)
		return;

	spin_lock_irqsave(&mbox->rx_lock, flags);
	val = readl_relaxed(mbox->regs + mbox->hw->i2a_control);
	val = enabled ? val | APPLE_ASC_MBOX_CONTROL_RECV_ENABLE :
			val & ~APPLE_ASC_MBOX_CONTROL_RECV_ENABLE;
	writel_relaxed(val, mbox->regs + mbox->hw->i2a_control);
	spin_unlock_irqrestore(&mbox->rx_lock, flags);
}
EXPORT_SYMBOL_GPL(apple_mbox_set_recv_enabled);

bool apple_mbox_is_counted_fifo(const struct apple_mbox *mbox)
{
	return mbox->hw->counted_fifo;
}
EXPORT_SYMBOL_GPL(apple_mbox_is_counted_fifo);

/**
 * apple_mbox_set_send_enabled() - Set or clear the inbox enable in the send control word
 * @mbox: the mailbox
 * @enabled: whether the co-processor's inbox is enabled
 *
 * A client whose co-processor lost its power, and the mailbox's control words
 * with it, sets the enable again before the co-processor starts, as macOS does
 * when it starts the processor. The word is written only if the bit reads
 * otherwise, under the send lock, as the send path reads the same word.
 *
 * Context: Any context. Takes the send lock with interrupts saved.
 * Return: 0, or -EOPNOTSUPP on a mailbox layout where the bit is not known.
 */
int apple_mbox_set_send_enabled(struct apple_mbox *mbox, bool enabled)
{
	u32 bit = mbox->hw->a2i_enable;
	unsigned long flags;
	u32 val;

	if (!bit)
		return -EOPNOTSUPP;

	spin_lock_irqsave(&mbox->tx_lock, flags);
	val = readl_relaxed(mbox->regs + mbox->hw->a2i_control);
	if (!!(val & bit) != enabled)
		writel_relaxed(enabled ? val | bit : val & ~bit,
			       mbox->regs + mbox->hw->a2i_control);
	spin_unlock_irqrestore(&mbox->tx_lock, flags);

	return 0;
}
EXPORT_SYMBOL_GPL(apple_mbox_set_send_enabled);

int apple_mbox_ans_idle_status(struct apple_mbox *mbox, u32 *status)
{
	if (!of_device_is_compatible(mbox->dev->of_node, "apple,t6050-asc-mailbox"))
		return -EOPNOTSUPP;
	*status = readl(mbox->regs);
	return 0;
}
EXPORT_SYMBOL_GPL(apple_mbox_ans_idle_status);

u32 apple_mbox_read_status(struct apple_mbox *mbox)
{
	return readl(mbox->regs);
}
EXPORT_SYMBOL_GPL(apple_mbox_read_status);

/*
 * The mailbox's power domain was off while it stayed started (its consumer
 * powered its co-processor down and up again around it): set the
 * mailbox-level enables again before the co-processor runs.
 */
int apple_mbox_restore(struct apple_mbox *mbox)
{
	int ret = 0;

	mutex_lock(&mbox->lifecycle_lock);
	if (mbox->removing || !mbox->active)
		ret = -ENODEV;
	else
		apple_mbox_enable_hw(mbox);
	mutex_unlock(&mbox->lifecycle_lock);
	return ret;
}
EXPORT_SYMBOL(apple_mbox_restore);

void apple_mbox_hold_rx(struct apple_mbox *mbox)
{
	if (mbox->irq_recv_not_empty >= 0)
		disable_irq(mbox->irq_recv_not_empty);
}
EXPORT_SYMBOL(apple_mbox_hold_rx);

void apple_mbox_release_rx(struct apple_mbox *mbox)
{
	if (mbox->irq_recv_not_empty >= 0)
		enable_irq(mbox->irq_recv_not_empty);
}
EXPORT_SYMBOL(apple_mbox_release_rx);

/*
 * Stop the provider-owned CPU, then quiesce every transport edge before
 * devres releases IRQs or MMIO mappings. Device links order consumer removal
 * first; the callback clear and waiter wake also cover future consumers that
 * violate that ownership rule.
 */
static void apple_mbox_quiesce(void *data)
{
	struct apple_mbox *mbox = data;
	unsigned long flags;
	bool had_rx;
	bool was_active;

	mutex_lock(&mbox->lifecycle_lock);
	if (mbox->removing) {
		mutex_unlock(&mbox->lifecycle_lock);
		return;
	}
	apple_mbox_ascwrap_v6_stop_cpu_locked(mbox);

	/* Serialize the removal fence with every MMIO send critical section. */
	spin_lock_irqsave(&mbox->tx_lock, flags);
	WRITE_ONCE(mbox->removing, true);
	spin_unlock_irqrestore(&mbox->tx_lock, flags);

	/*
	 * Publish the inactive state under the lifecycle lock, then drop it
	 * before disable_irq() waits for a callback. A callback is allowed to
	 * finish a send or stop request without an rx_lock -> lifecycle_lock
	 * inversion. The removal fence prevents any matching restart.
	 */
	was_active = mbox->active;
	WRITE_ONCE(mbox->active, false);
	mutex_unlock(&mbox->lifecycle_lock);
	if (was_active) {
		if (mbox->irq_recv_not_empty >= 0)
			disable_irq(mbox->irq_recv_not_empty);
		pm_runtime_mark_last_busy(mbox->dev);
		pm_runtime_put_autosuspend(mbox->dev);
	}

	/* Serialize once-only masking with the IRQ and send-error paths. */
	spin_lock_irqsave(&mbox->tx_lock, flags);
	if (mbox->tx_irq_unmasked) {
		disable_irq_nosync(mbox->irq_send_empty);
		mbox->tx_irq_unmasked = false;
	}
	spin_unlock_irqrestore(&mbox->tx_lock, flags);
	/* The handler takes tx_lock, so drain it after releasing the lock. */
	if (mbox->irq_send_empty >= 0)
		synchronize_irq(mbox->irq_send_empty);
	complete_all(&mbox->tx_empty);
	if (mbox->irq_recv_not_empty >= 0)
		synchronize_irq(mbox->irq_recv_not_empty);

	spin_lock_irqsave(&mbox->rx_lock, flags);
	{
		unsigned long hw_flags;

		raw_spin_lock_irqsave(&mbox->rx_hw_lock, hw_flags);
		had_rx = mbox->rx;
		mbox->rx = NULL;
		mbox->rx_fast = NULL;
		mbox->rx_deferred_valid = false;
		mbox->rx_flooded = false;
		mbox->cookie = NULL;
		raw_spin_unlock_irqrestore(&mbox->rx_hw_lock, hw_flags);
	}
	spin_unlock_irqrestore(&mbox->rx_lock, flags);

	if (WARN_ON_ONCE(had_rx))
		dev_warn(mbox->dev,
			 "consumer callback survived provider remove ordering\n");

	pm_runtime_barrier(mbox->dev);
}

struct apple_mbox *apple_mbox_get_prop(struct device *dev, const char *prop, int index)
{
	struct of_phandle_args args;
	struct platform_device *pdev;
	struct apple_mbox *mbox;
	int ret;

	ret = of_parse_phandle_with_args(dev->of_node, prop, "#mbox-cells",
					 index, &args);
	if (ret || !args.np)
		return ERR_PTR(ret);

	pdev = of_find_device_by_node(args.np);
	of_node_put(args.np);

	if (!pdev)
		return ERR_PTR(-EPROBE_DEFER);

	mbox = platform_get_drvdata(pdev);
	if (!mbox) {
		mbox = ERR_PTR(-EPROBE_DEFER);
		goto out_put_pdev;
	}

	if (!device_link_add(dev, &pdev->dev, DL_FLAG_AUTOREMOVE_CONSUMER)) {
		mbox = ERR_PTR(-ENODEV);
		goto out_put_pdev;
	}

out_put_pdev:
	put_device(&pdev->dev);

	return mbox;
}
EXPORT_SYMBOL(apple_mbox_get_prop);

struct apple_mbox *apple_mbox_get(struct device *dev, int index)
{
	return apple_mbox_get_prop(dev, "mboxes", index);
}
EXPORT_SYMBOL(apple_mbox_get);

struct apple_mbox *apple_mbox_get_byname(struct device *dev, const char *name)
{
	int index;

	index = of_property_match_string(dev->of_node, "mbox-names", name);
	if (index < 0)
		return ERR_PTR(index);

	return apple_mbox_get(dev, index);
}
EXPORT_SYMBOL(apple_mbox_get_byname);

static void apple_mbox_iounmap(void *addr)
{
	iounmap((__force void __iomem *)addr);
}

/*
 * Validate and map one T8152 GPU ASCWrap v8 provider. Nothing here reads or
 * writes device registers: the four windows are only mapped. The wrapper,
 * iop-vbar and post-office window are requested exclusively; the PSD block
 * is mapped without a request so that a GPU power owner may also map the
 * same service block (the provider itself only ever reads it).
 */
static int apple_mbox_probe_ascwrap_v8(struct platform_device *pdev,
				       struct apple_mbox *mbox)
{
	struct device *dev = &pdev->dev;
	struct apple_mbox_priv *priv = apple_mbox_to_priv(mbox);
	struct resource *wrapper, *iop_vbar, *window, *psd;
	u64 wrapper_base, iop_vbar_base, window_base, psd_base;
	const char *firmware_role;
	int ret;

	wrapper = platform_get_resource_byname(pdev, IORESOURCE_MEM, "wrapper");
	iop_vbar = platform_get_resource_byname(pdev, IORESOURCE_MEM, "iop-vbar");
	window = platform_get_resource_byname(pdev, IORESOURCE_MEM, "mailbox");
	psd = platform_get_resource_byname(pdev, IORESOURCE_MEM, "psd");
	if (!wrapper || !iop_vbar || !window || !psd ||
	    resource_size(wrapper) != APPLE_ASCWRAP_V8_WRAPPER_SIZE ||
	    resource_size(iop_vbar) != APPLE_ASCWRAP_V8_IOP_VBAR_SIZE ||
	    resource_size(window) != APPLE_ASCWRAP_V8_MBOX_SIZE ||
	    resource_size(psd) != APPLE_ASCWRAP_V8_PSD_SIZE)
		return dev_err_probe(dev, -EINVAL,
				     "invalid ASCWrap v8 provider resources\n");

	ret = of_property_read_string(dev->of_node, "apple,firmware-role",
				      &firmware_role);
	if (ret)
		return dev_err_probe(dev, ret,
				     "missing ASCWrap v8 firmware role\n");

	if (!strcmp(firmware_role, "GFX")) {
		mbox->ascwrap_v6.role = APPLE_MBOX_ASCWRAP_V6_ROLE_GFX;
		wrapper_base = APPLE_T8152_GFX_WRAPPER_BASE;
		iop_vbar_base = APPLE_T8152_GFX_IOP_VBAR_BASE;
		window_base = APPLE_T8152_GFX_MBOX_BASE;
		psd_base = APPLE_T8152_GFX_PSD_BASE;
	} else if (!strcmp(firmware_role, "GFX1")) {
		mbox->ascwrap_v6.role = APPLE_MBOX_ASCWRAP_V6_ROLE_GFX1;
		wrapper_base = APPLE_T8152_GFX1_WRAPPER_BASE;
		iop_vbar_base = APPLE_T8152_GFX1_IOP_VBAR_BASE;
		window_base = APPLE_T8152_GFX1_MBOX_BASE;
		psd_base = APPLE_T8152_GFX1_PSD_BASE;
	} else {
		return dev_err_probe(dev, -EINVAL,
				     "invalid ASCWrap v8 firmware role\n");
	}

	/*
	 * Fixed per-SoC CPU-physical windows. In particular the post-office
	 * window must be exactly this role's 0x80 bytes: the rest of the bank
	 * belongs to PMP, DCP, DCPEXT and SCALER0.
	 */
	if (wrapper->start != wrapper_base || iop_vbar->start != iop_vbar_base ||
	    window->start != window_base || psd->start != psd_base)
		return dev_err_probe(dev, -EINVAL,
				     "%s ASCWrap v8 resources do not match the T8152 profile\n",
				     firmware_role);

	mbox->ascwrap_v6.wrapper_start = wrapper->start;
	mbox->ascwrap_v6.wrapper_size = resource_size(wrapper);
	mbox->ascwrap_v6.iop_vbar_start = iop_vbar->start;
	mbox->ascwrap_v6.iop_vbar_size = resource_size(iop_vbar);
	mbox->ascwrap_v6.missing = ascwrap_v8_cpu_control ?
		0 : APPLE_ASCWRAP_V8_MISSING_CPU_CONTROL_APPROVAL;

	mbox->wrapper_regs = devm_platform_ioremap_resource_byname(pdev, "wrapper");
	if (IS_ERR(mbox->wrapper_regs))
		return PTR_ERR(mbox->wrapper_regs);

	mbox->iop_vbar_regs =
		devm_platform_ioremap_resource_byname(pdev, "iop-vbar");
	if (IS_ERR(mbox->iop_vbar_regs))
		return PTR_ERR(mbox->iop_vbar_regs);

	mbox->regs = devm_platform_ioremap_resource_byname(pdev, "mailbox");
	if (IS_ERR(mbox->regs))
		return PTR_ERR(mbox->regs);

	/*
	 * Same posted/non-posted choice devm_ioremap_resource() makes, but
	 * without claiming the region. Released after apple_mbox_quiesce(),
	 * which is registered later and may still read the PSD state.
	 */
	if (psd->flags & IORESOURCE_MEM_NONPOSTED)
		priv->psd_regs = ioremap_np(psd->start, resource_size(psd));
	else
		priv->psd_regs = ioremap(psd->start, resource_size(psd));
	if (!priv->psd_regs)
		return -ENOMEM;
	ret = devm_add_action_or_reset(dev, apple_mbox_iounmap,
				       (__force void *)priv->psd_regs);
	if (ret)
		return ret;

	dev_info(dev,
		 "%s ASCWrap v8 provider: wrapper %pR, post-office window %pR, PSD %pR; CPU control %s\n",
		 firmware_role, wrapper, window, psd,
		 ascwrap_v8_cpu_control ? "allowed (default)" : "refused");
	return 0;
}

static int apple_mbox_probe(struct platform_device *pdev)
{
	int ret;
	char *irqname;
	const char *firmware_role;
	const struct apple_mbox_ascwrap_v6_role_desc *role;
	unsigned int i;
	struct apple_mbox_priv *priv;
	struct apple_mbox *mbox;
	struct device *dev = &pdev->dev;
	struct resource *res, *iop_vbar_res;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;
	mbox = &priv->mbox;

	mbox->dev = &pdev->dev;
	mbox->hold_rx_in_sleep = of_property_read_bool(dev->of_node, "apple,hold-rx-in-sleep");
	mbox->hw = of_device_get_match_data(dev);
	if (!mbox->hw)
		return -EINVAL;
	if (mbox->hw->counted_fifo && !IS_ENABLED(CONFIG_ARM64))
		return -EOPNOTSUPP;

	if (mbox->hw->is_ascwrap_v6) {
		/*
		 * Validate the entire provider identity before mapping either
		 * resource.  These are fixed per-SoC CPU-physical windows and role
		 * assignments, not generic consumer-provided aliases.
		 */
		res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "wrapper");
		iop_vbar_res = platform_get_resource_byname(pdev, IORESOURCE_MEM,
							    "iop-vbar");
		if (!res || !iop_vbar_res ||
		    resource_size(res) != APPLE_ASCWRAP_V6_WRAPPER_SIZE ||
		    resource_size(iop_vbar_res) != APPLE_ASCWRAP_V6_IOP_VBAR_SIZE)
			return dev_err_probe(dev, -EINVAL,
					     "invalid ASCWrap v6 provider resources\n");

		ret = of_property_read_string(dev->of_node, "apple,firmware-role",
					      &firmware_role);
		if (ret)
			return dev_err_probe(dev, ret,
					     "missing ASCWrap v6 firmware role\n");

		for (i = 0; i < mbox->hw->num_ascwrap_v6_roles; i++) {
			role = &mbox->hw->ascwrap_v6_roles[i];
			if (!strcmp(firmware_role, role->name))
				break;
		}
		if (i == mbox->hw->num_ascwrap_v6_roles)
			return dev_err_probe(dev, -EINVAL,
					     "invalid ASCWrap v6 firmware role\n");
		if (res->start != role->wrapper_base ||
		    iop_vbar_res->start != role->iop_vbar_base)
			return dev_err_probe(dev, -EINVAL,
					     "%s ASCWrap v6 resources do not match the SoC\n",
					     role->name);
		mbox->ascwrap_v6.role = role->role;

		mbox->ascwrap_v6.wrapper_start = res->start;
		mbox->ascwrap_v6.wrapper_size = resource_size(res);
		mbox->ascwrap_v6.iop_vbar_start = iop_vbar_res->start;
		mbox->ascwrap_v6.iop_vbar_size = resource_size(iop_vbar_res);
		/* T8140, T8142 and T6040 implement both the CPU start and stop. */
		mbox->ascwrap_v6.missing = 0;

		mbox->wrapper_regs =
			devm_platform_ioremap_resource_byname(pdev, "wrapper");
		if (IS_ERR(mbox->wrapper_regs))
			return PTR_ERR(mbox->wrapper_regs);

		mbox->iop_vbar_regs =
			devm_platform_ioremap_resource_byname(pdev, "iop-vbar");
		if (IS_ERR(mbox->iop_vbar_regs))
			return PTR_ERR(mbox->iop_vbar_regs);

		mbox->regs = (u8 __iomem *)mbox->wrapper_regs +
			     mbox->hw->reg_offset;
	} else if (mbox->hw->is_ascwrap_v8) {
		ret = apple_mbox_probe_ascwrap_v8(pdev, mbox);
		if (ret)
			return ret;
	} else {
		res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
		if (!res || resource_size(res) < mbox->hw->reg_offset +
						mbox->hw->i2a_recv1 + sizeof(u64))
			return dev_err_probe(dev, -EINVAL,
					     "mailbox register window is too small\n");

		mbox->regs = devm_platform_ioremap_resource(pdev, 0);
		if (IS_ERR(mbox->regs))
			return PTR_ERR(mbox->regs);
		mbox->regs = (u8 __iomem *)mbox->regs + mbox->hw->reg_offset;
	}

	if (mbox->hw->polled) {
		mbox->irq_recv_not_empty = -ENXIO;
		mbox->irq_send_empty = -ENXIO;
	} else {
		mbox->irq_recv_not_empty =
			platform_get_irq_byname(pdev, "recv-not-empty");
		if (mbox->irq_recv_not_empty < 0)
			return mbox->irq_recv_not_empty;

		/*
		 * Some coprocessors (e.g. the T6021 ANE ASC) have no send-empty line.
		 * apple_mbox_send then polls the A2I control register instead.
		 */
		mbox->irq_send_empty =
			platform_get_irq_byname_optional(pdev, "send-empty");
		if (mbox->irq_send_empty < 0 && mbox->irq_send_empty != -ENXIO)
			return mbox->irq_send_empty;
	}

	mbox->rx_util_min = -1;
	mbox->rx_util_min_applied = -1;
	spin_lock_init(&mbox->rx_lock);
	raw_spin_lock_init(&mbox->rx_hw_lock);
	spin_lock_init(&mbox->tx_lock);
	mutex_init(&mbox->lifecycle_lock);
	init_completion(&mbox->tx_empty);

	if (mbox->irq_recv_not_empty >= 0) {
		irqname = devm_kasprintf(dev, GFP_KERNEL, "%s-recv", dev_name(dev));
		if (!irqname)
			return -ENOMEM;

		/*
		 * The G17 GPU coprocessors can flood the receive FIFO; their
		 * receive handler runs in a oneshot IRQ thread and sleeps after
		 * a saturated batch (see apple_mbox_recv_irq()), the thread a
		 * clamp applies to.
		 */
		mbox->rx_threaded = apple_mbox_is_g17(mbox);
		if (mbox->rx_threaded) {
			ret = devm_request_threaded_irq(dev, mbox->irq_recv_not_empty,
							apple_mbox_recv_hardirq,
							apple_mbox_recv_irq,
							IRQF_ONESHOT | IRQF_NO_AUTOEN |
							IRQF_NO_SUSPEND,
							irqname, mbox);
		} else {
			/*
			 * T8152 GPU ASCWrap v8 mailboxes are not wake sources
			 * and must be masked across s2idle so idle firmware
			 * telemetry does not wake the CPUs.
			 */
			unsigned long irqflags = IRQF_NO_AUTOEN |
				(mbox->hw->is_ascwrap_v8 ? 0 : IRQF_NO_SUSPEND);

			ret = devm_request_irq(dev, mbox->irq_recv_not_empty,
					       apple_mbox_recv_irq,
					       irqflags, irqname, mbox);
		}
		if (ret)
			return ret;
	}

	if (mbox->irq_send_empty >= 0) {
		irqname = devm_kasprintf(dev, GFP_KERNEL, "%s-send",
					 dev_name(dev));
		if (!irqname)
			return -ENOMEM;

		ret = devm_request_irq(dev, mbox->irq_send_empty,
				       apple_mbox_send_empty_irq,
				       IRQF_NO_AUTOEN | IRQF_NO_SUSPEND,
				       irqname, mbox);
		if (ret)
			return ret;
	}

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, apple_mbox_quiesce, mbox);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, mbox);
	device_enable_async_suspend(dev);
	return 0;
}

static void apple_mbox_remove(struct platform_device *pdev)
{
	struct apple_mbox *mbox = platform_get_drvdata(pdev);

	/* Block new phandle lookups before quiescing the provider. */
	platform_set_drvdata(pdev, NULL);
	apple_mbox_quiesce(mbox);
}

static const struct apple_mbox_hw apple_mbox_t8015_hw = {
	.control_full = APPLE_ASC_MBOX_CONTROL_FULL,
	.control_empty = APPLE_ASC_MBOX_CONTROL_EMPTY,

	.a2i_control = APPLE_T8015_MBOX_A2I_CONTROL,
	.a2i_send0 = APPLE_ASC_MBOX_A2I_SEND0,
	.a2i_send1 = APPLE_ASC_MBOX_A2I_SEND1,

	.i2a_control = APPLE_T8015_MBOX_I2A_CONTROL,
	.i2a_recv0 = APPLE_ASC_MBOX_I2A_RECV0,
	.i2a_recv1 = APPLE_ASC_MBOX_I2A_RECV1,

	.has_irq_controls = false,
};

static const struct apple_mbox_hw apple_mbox_asc_hw = {
	.control_full = APPLE_ASC_MBOX_CONTROL_FULL,
	.control_empty = APPLE_ASC_MBOX_CONTROL_EMPTY,

	.a2i_control = APPLE_ASC_MBOX_A2I_CONTROL,
	.a2i_enable = APPLE_ASC_MBOX_A2I_CONTROL_ENABLE,
	.a2i_send0 = APPLE_ASC_MBOX_A2I_SEND0,
	.a2i_send1 = APPLE_ASC_MBOX_A2I_SEND1,

	.i2a_control = APPLE_ASC_MBOX_I2A_CONTROL,
	.i2a_recv0 = APPLE_ASC_MBOX_I2A_RECV0,
	.i2a_recv1 = APPLE_ASC_MBOX_I2A_RECV1,

	.has_irq_controls = false,
};

static const struct apple_mbox_hw apple_mbox_t8140_asc_hw = {
	.ap_initializes_mailboxes = true,

	.control_full = APPLE_ASC_MBOX_CONTROL_FULL,
	.control_empty = APPLE_ASC_MBOX_CONTROL_EMPTY,

	.a2i_control = APPLE_ASC_MBOX_A2I_CONTROL,
	.a2i_send0 = APPLE_ASC_MBOX_A2I_SEND0,
	.a2i_send1 = APPLE_ASC_MBOX_A2I_SEND1,

	.i2a_control = APPLE_ASC_MBOX_I2A_CONTROL,
	.i2a_recv0 = APPLE_ASC_MBOX_I2A_RECV0,
	.i2a_recv1 = APPLE_ASC_MBOX_I2A_RECV1,

	.has_irq_controls = false,
};

static const struct apple_mbox_ascwrap_v6_role_desc apple_mbox_t8140_ascwrap_v6_roles[] = {
	{ "GFX", APPLE_MBOX_ASCWRAP_V6_ROLE_GFX,
	  APPLE_T8140_GFX_WRAPPER_BASE, APPLE_T8140_GFX_IOP_VBAR_BASE },
	{ "GFX1", APPLE_MBOX_ASCWRAP_V6_ROLE_GFX1,
	  APPLE_T8140_GFX1_WRAPPER_BASE, APPLE_T8140_GFX1_IOP_VBAR_BASE },
};

static const struct apple_mbox_ascwrap_v6_role_desc apple_mbox_t8142_ascwrap_v6_roles[] = {
	{ "GFX", APPLE_MBOX_ASCWRAP_V6_ROLE_GFX,
	  APPLE_T8140_GFX_WRAPPER_BASE + APPLE_T8142_ASCWRAP_BASE_DELTA,
	  APPLE_T8140_GFX_IOP_VBAR_BASE + APPLE_T8142_ASCWRAP_BASE_DELTA },
	{ "GFX1", APPLE_MBOX_ASCWRAP_V6_ROLE_GFX1,
	  APPLE_T8140_GFX1_WRAPPER_BASE + APPLE_T8142_ASCWRAP_BASE_DELTA,
	  APPLE_T8140_GFX1_IOP_VBAR_BASE + APPLE_T8142_ASCWRAP_BASE_DELTA },
};

/* The T6040 runs a single GPU firmware instance. */
static const struct apple_mbox_ascwrap_v6_role_desc apple_mbox_t6040_ascwrap_v6_roles[] = {
	{ "GFX", APPLE_MBOX_ASCWRAP_V6_ROLE_GFX,
	  APPLE_T6040_GFX_WRAPPER_BASE, APPLE_T6040_GFX_IOP_VBAR_BASE },
};

static const struct apple_mbox_hw apple_mbox_t8140_ascwrap_v6_hw = {
	.reg_offset = APPLE_ASCWRAP_V6_MBOX_OFFSET,
	.is_ascwrap_v6 = true,
	.ascwrap_v6_roles = apple_mbox_t8140_ascwrap_v6_roles,
	.num_ascwrap_v6_roles = ARRAY_SIZE(apple_mbox_t8140_ascwrap_v6_roles),

	.control_full = APPLE_ASC_MBOX_CONTROL_FULL,
	.control_empty = APPLE_ASC_MBOX_CONTROL_EMPTY,

	.a2i_control = APPLE_ASC_MBOX_A2I_CONTROL,
	.a2i_send0 = APPLE_ASC_MBOX_A2I_SEND0,
	.a2i_send1 = APPLE_ASC_MBOX_A2I_SEND1,

	.i2a_control = APPLE_ASC_MBOX_I2A_CONTROL,
	.i2a_recv0 = APPLE_ASC_MBOX_I2A_RECV0,
	.i2a_recv1 = APPLE_ASC_MBOX_I2A_RECV1,

	.has_irq_controls = false,
};

/* T8142 (M5): T8140's two GPU firmware CPUs at the 0x5... bank. */
static const struct apple_mbox_hw apple_mbox_t8142_ascwrap_v6_hw = {
	.reg_offset = APPLE_ASCWRAP_V6_MBOX_OFFSET,
	.is_ascwrap_v6 = true,
	.ascwrap_v6_roles = apple_mbox_t8142_ascwrap_v6_roles,
	.num_ascwrap_v6_roles = ARRAY_SIZE(apple_mbox_t8142_ascwrap_v6_roles),

	.control_full = APPLE_ASC_MBOX_CONTROL_FULL,
	.control_empty = APPLE_ASC_MBOX_CONTROL_EMPTY,

	.a2i_control = APPLE_ASC_MBOX_A2I_CONTROL,
	.a2i_send0 = APPLE_ASC_MBOX_A2I_SEND0,
	.a2i_send1 = APPLE_ASC_MBOX_A2I_SEND1,

	.i2a_control = APPLE_ASC_MBOX_I2A_CONTROL,
	.i2a_recv0 = APPLE_ASC_MBOX_I2A_RECV0,
	.i2a_recv1 = APPLE_ASC_MBOX_I2A_RECV1,

	.has_irq_controls = false,
};

static const struct apple_mbox_hw apple_mbox_t6040_ascwrap_v6_hw = {
	.reg_offset = APPLE_ASCWRAP_V6_MBOX_OFFSET,
	.is_ascwrap_v6 = true,
	.ascwrap_v6_roles = apple_mbox_t6040_ascwrap_v6_roles,
	.num_ascwrap_v6_roles = ARRAY_SIZE(apple_mbox_t6040_ascwrap_v6_roles),

	.control_full = APPLE_ASC_MBOX_CONTROL_FULL,
	.control_empty = APPLE_ASC_MBOX_CONTROL_EMPTY,

	.a2i_control = APPLE_ASC_MBOX_A2I_CONTROL,
	.a2i_send0 = APPLE_ASC_MBOX_A2I_SEND0,
	.a2i_send1 = APPLE_ASC_MBOX_A2I_SEND1,

	.i2a_control = APPLE_ASC_MBOX_I2A_CONTROL,
	.i2a_recv0 = APPLE_ASC_MBOX_I2A_RECV0,
	.i2a_recv1 = APPLE_ASC_MBOX_I2A_RECV1,

	.has_irq_controls = false,
};

static const struct apple_mbox_hw apple_mbox_t8140_aop_setup_hw = {
	.control_full = APPLE_ASC_MBOX_CONTROL_FULL,
	.control_empty = APPLE_ASC_MBOX_CONTROL_EMPTY,

	.a2i_control = APPLE_T8140_AOP_SETUP_A2I_CONTROL,
	.a2i_send0 = APPLE_T8140_AOP_SETUP_A2I_SEND0,
	.a2i_send1 = APPLE_T8140_AOP_SETUP_A2I_SEND1,

	.i2a_control = APPLE_T8140_AOP_SETUP_I2A_CONTROL,
	.i2a_recv0 = APPLE_T8140_AOP_SETUP_I2A_RECV0,
	.i2a_recv1 = APPLE_T8140_AOP_SETUP_I2A_RECV1,

	.has_irq_controls = false,
};

/* The kind of port the secure RTBuddy proxy has, with the AOP setup port's registers. */
static const struct apple_mbox_hw apple_mbox_secure_rtbuddy_hw = {
	.polled = true,

	.control_full = APPLE_ASC_MBOX_CONTROL_FULL,
	.control_empty = APPLE_ASC_MBOX_CONTROL_EMPTY,

	.a2i_control = APPLE_T8140_AOP_SETUP_A2I_CONTROL,
	.a2i_send0 = APPLE_T8140_AOP_SETUP_A2I_SEND0,
	.a2i_send1 = APPLE_T8140_AOP_SETUP_A2I_SEND1,

	.i2a_control = APPLE_T8140_AOP_SETUP_I2A_CONTROL,
	.i2a_recv0 = APPLE_T8140_AOP_SETUP_I2A_RECV0,
	.i2a_recv1 = APPLE_T8140_AOP_SETUP_I2A_RECV1,

	.has_irq_controls = false,
};

static const struct apple_mbox_hw apple_mbox_m3_hw = {
	.control_full = APPLE_M3_MBOX_CONTROL_FULL,
	.control_empty = APPLE_M3_MBOX_CONTROL_EMPTY,

	.a2i_control = APPLE_M3_MBOX_A2I_CONTROL,
	.a2i_send0 = APPLE_M3_MBOX_A2I_SEND0,
	.a2i_send1 = APPLE_M3_MBOX_A2I_SEND1,

	.i2a_control = APPLE_M3_MBOX_I2A_CONTROL,
	.i2a_recv0 = APPLE_M3_MBOX_I2A_RECV0,
	.i2a_recv1 = APPLE_M3_MBOX_I2A_RECV1,

	.has_irq_controls = true,
	.irq_enable = APPLE_M3_MBOX_IRQ_ENABLE,
	.irq_ack = APPLE_M3_MBOX_IRQ_ACK,
	.irq_bit_recv_not_empty = APPLE_M3_MBOX_IRQ_I2A_NOT_EMPTY,
	.irq_bit_send_empty = APPLE_M3_MBOX_IRQ_A2I_EMPTY,
};

/*
 * T8152/J873 GPU GFX/GFX1 ASCWrap v8: a counted FIFO at the role's
 * post-office window (reg "mailbox"), plus wrapper lifecycle reads gated on
 * the role's PSD service.
 */
static const struct apple_mbox_hw apple_mbox_t8152_gfx_ascwrap_v8_hw = {
	.is_ascwrap_v8 = true,
	.counted_fifo = true,
	.control_full = GENMASK(11, 8), /* free TX slots */
	.control_empty = GENMASK(3, 0), /* RX occupancy */
	.a2i_control = 0x20,
	.a2i_send0 = 0x10,
	.a2i_send1 = 0x18,
	.i2a_control = 0x20,
	.i2a_recv0 = 0x00,
	.i2a_recv1 = 0x08,
	.has_irq_controls = false,
};

static_assert(0x20 + sizeof(u32) <= APPLE_ASCWRAP_V8_MBOX_SIZE);

/*
 * T6050 at its physical addresses, with both roles in the GPU aperture at
 * 0x2300000000 on die 0.
 */
static const struct apple_mbox_ascwrap_v6_role_desc apple_mbox_t6050_j775d_ascwrap_v6_roles[] = {
	{ "GFX", APPLE_MBOX_ASCWRAP_V6_ROLE_GFX,
	  APPLE_J775D_GFX_WRAPPER_BASE, APPLE_J775D_GFX_IOP_VBAR_BASE },
	{ "GFX1", APPLE_MBOX_ASCWRAP_V6_ROLE_GFX1,
	  APPLE_J775D_GFX1_WRAPPER_BASE, APPLE_J775D_GFX1_IOP_VBAR_BASE },
};

static const struct apple_mbox_hw apple_mbox_t6050_j775d_ascwrap_v6_hw = {
	.reg_offset = APPLE_ASCWRAP_V6_MBOX_OFFSET,
	.is_ascwrap_v6 = true,
	.ascwrap_v6_roles = apple_mbox_t6050_j775d_ascwrap_v6_roles,
	.num_ascwrap_v6_roles = ARRAY_SIZE(apple_mbox_t6050_j775d_ascwrap_v6_roles),
	.control_full = APPLE_ASC_MBOX_CONTROL_FULL,
	.control_empty = APPLE_ASC_MBOX_CONTROL_EMPTY,
	.a2i_control = APPLE_ASC_MBOX_A2I_CONTROL,
	.a2i_send0 = APPLE_ASC_MBOX_A2I_SEND0,
	.a2i_send1 = APPLE_ASC_MBOX_A2I_SEND1,
	.i2a_control = APPLE_ASC_MBOX_I2A_CONTROL,
	.i2a_recv0 = APPLE_ASC_MBOX_I2A_RECV0,
	.i2a_recv1 = APPLE_ASC_MBOX_I2A_RECV1,
	.has_irq_controls = false,
};

/*
 * T8152 SMC post-office mailbox: counted FIFOs share the status register.
 * Interrupt masking is provided by the interrupt controller, not the mailbox.
 */
static const struct apple_mbox_hw apple_mbox_t8152_smc_hw = {
	.counted_fifo = true,
	.control_full = GENMASK(11, 8), /* free TX slots */
	.control_empty = GENMASK(3, 0), /* RX occupancy */
	.a2i_control = 0x20,
	.a2i_send0 = 0x10,
	.a2i_send1 = 0x18,
	.i2a_control = 0x20,
	.i2a_recv0 = 0x00,
	.i2a_recv1 = 0x08,
	.has_irq_controls = false,
};

static const struct of_device_id apple_mbox_of_match[] = {
	{ .compatible = "apple,t8152-smc-mailbox", .data = &apple_mbox_t8152_smc_hw },
	/* The AOP's ASC wrapper mailbox has the SMC mailbox's counted FIFOs. */
	{ .compatible = "apple,t8152-ascwrap-v8-mailbox", .data = &apple_mbox_t8152_smc_hw },
	{ .compatible = "apple,t6031-agx-asc-mailbox", .data = &apple_mbox_asc_hw },
	{ .compatible = "apple,t8122-agx-asc-mailbox", .data = &apple_mbox_asc_hw },
	{ .compatible = "apple,t8152-gfx-ascwrap-v8", .data = &apple_mbox_t8152_gfx_ascwrap_v8_hw },
	{ .compatible = "apple,t6040-ascwrap-v6", .data = &apple_mbox_t6040_ascwrap_v6_hw },
	{ .compatible = "apple,t8140-ascwrap-v6", .data = &apple_mbox_t8140_ascwrap_v6_hw },
	{ .compatible = "apple,t8142-ascwrap-v6", .data = &apple_mbox_t8142_ascwrap_v6_hw },
	{ .compatible = "apple,t6050-j775d-ascwrap-v6",
	  .data = &apple_mbox_t6050_j775d_ascwrap_v6_hw },
	{ .compatible = "apple,t8140-asc-mailbox", .data = &apple_mbox_t8140_asc_hw },
	{ .compatible = "apple,secure-rtbuddy-proxy", .data = &apple_mbox_secure_rtbuddy_hw },
	{ .compatible = "apple,t8140-aop-setup-mailbox", .data = &apple_mbox_t8140_aop_setup_hw },
	/*
	 * t6030 gfx-asc mailbox in the boot.bin DTB: it carries no asc-mailbox-v4 fallback so that
	 * kernels without M3 GPU support leave it unbound.
	 */
	{ .compatible = "apple,t6030-agx-asc-mailbox", .data = &apple_mbox_asc_hw },
	{ .compatible = "apple,asc-mailbox-v4", .data = &apple_mbox_asc_hw },
	{ .compatible = "apple,t8015-asc-mailbox", .data = &apple_mbox_t8015_hw },
	{ .compatible = "apple,m3-mailbox-v2", .data = &apple_mbox_m3_hw },
	{}
};
MODULE_DEVICE_TABLE(of, apple_mbox_of_match);

/*
 * The receive IRQ is IRQF_NO_SUSPEND, so each message wakes a CPU out of
 * suspend-to-idle. A coprocessor whose messages need not wake the system
 * keeps them in the FIFO until resume. The mailbox is a supplier of its
 * consumer, so this runs after the consumer suspended and before it resumes.
 */
static int apple_mbox_suspend_noirq(struct device *dev)
{
	struct apple_mbox *mbox = dev_get_drvdata(dev);

	if (mbox && mbox->hold_rx_in_sleep)
		apple_mbox_hold_rx(mbox);
	return 0;
}

static int apple_mbox_resume_noirq(struct device *dev)
{
	struct apple_mbox *mbox = dev_get_drvdata(dev);

	if (mbox && mbox->hold_rx_in_sleep)
		apple_mbox_release_rx(mbox);
	return 0;
}

static const struct dev_pm_ops apple_mbox_pm_ops = {
	NOIRQ_SYSTEM_SLEEP_PM_OPS(apple_mbox_suspend_noirq, apple_mbox_resume_noirq)
};

static struct platform_driver apple_mbox_driver = {
	.driver = {
		.name = "apple-mailbox",
		.of_match_table = apple_mbox_of_match,
		.pm = pm_sleep_ptr(&apple_mbox_pm_ops),
	},
	.probe = apple_mbox_probe,
	.remove = apple_mbox_remove,
};
module_platform_driver(apple_mbox_driver);

MODULE_LICENSE("Dual MIT/GPL");
MODULE_AUTHOR("Sven Peter <sven@svenpeter.dev>");
MODULE_DESCRIPTION("Apple Mailbox driver");

#if IS_REACHABLE(CONFIG_KUNIT)
#include "mailbox-g17-test.h"
#endif
