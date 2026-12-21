// SPDX-License-Identifier: GPL-2.0
/*
 * Apple ANS NVM Express device driver
 * Copyright The Asahi Linux Contributors
 *
 * Based on the pci.c NVM Express device driver
 * Copyright (c) 2011-2014, Intel Corporation.
 * and on the rdma.c NVMe over Fabrics RDMA host code.
 * Copyright (c) 2015-2016 HGST, a Western Digital Company.
 */

#include <linux/async.h>
#include <linux/blk-crypto.h>
#include <linux/blk-crypto-profile.h>
#include <linux/blkdev.h>
#include <linux/part_stat.h>
#include <linux/blk-mq.h>
#include <linux/crash_dump.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/hrtimer.h>
#include <linux/device.h>
#include <linux/fault-inject.h>
#include <linux/dma-mapping.h>
#include <linux/dmapool.h>
#include <linux/interrupt.h>
#include <linux/io-64-nonatomic-lo-hi.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/kref.h>
#include <linux/ktime.h>
#include <linux/mempool.h>
#include <linux/mm.h>
#include <linux/string.h>
#include <linux/overflow.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm_runtime.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/once.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/soc/apple/rtkit.h>
#include <linux/soc/apple/sart.h>
#include <linux/soc/apple/sleep.h>
#include <linux/suspend.h>
#include <linux/reset.h>
#include <linux/time64.h>

#include "nvme.h"
#include "apple-m5-policy.h"
#include <linux/soc/apple/sleep-ans.h>
#include <linux/panic_notifier.h>

#define APPLE_ANS_BOOT_TIMEOUT	  USEC_PER_SEC
/* RTKit handshake timeout for ANS, see apple_nvme_alloc() */
#define APPLE_NVME_HANDSHAKE_TIMEOUT_MS 10000

#define APPLE_ANS_COPROC_CPU_CONTROL	 0x44
#define APPLE_ANS_COPROC_CPU_CONTROL_RUN BIT(4)
#define APPLE_ANS_COPROC_CPU_STATUS	 0x48
/*
 * A word of the NVMe block that gates its SART (measured on M1). The boot loader leaves 1
 * here, and a firmware sleep, which takes ANS's power, leaves 0: put back before ANS runs again.
 */
#define APPLE_ANS_SART_POWER		0x13e8

#define APPLE_ANS_ACQ_DB  0x1004
#define APPLE_ANS_IOCQ_DB 0x100c

#define APPLE_ANS_IOSQ_REGISTER      0x1200
#define APPLE_ANS_IOCQ_REGISTER      0x1208
#define APPLE_ANS_MAX_PEND_CMDS_CTRL 0x1210

#define APPLE_ANS_BOOT_STATUS	 0x1300
#define APPLE_ANS_BOOT_STATUS_OK 0xde71ce55

#define APPLE_ANS_LINEAR_SQ_CTRL 0x24908
#define APPLE_ANS_LINEAR_SQ_EN	 BIT(0)

#define APPLE_ANS_LINEAR_ASQ_DB	 0x2490c
#define APPLE_ANS_LINEAR_IOSQ_DB 0x24910

/*
 * ADT nvme-secure-reg-layout (T8152, macOS AppleANS2NVMeController with its
 * 0x92a flag set): AQA/ASQ/ACQ and the I/O queue registers move up by
 * 0x4000 and LINEAR_SQ_CTRL moves into the NVMMU block. CC/CSTS, the
 * doorbells and the NVMMU TCB registers stay where they are.
 */
#define APPLE_ANS_SECURE_QREG_SHIFT	 0x4000
#define APPLE_ANS_SECURE_LINEAR_SQ_CTRL	 0x2813c

#define APPLE_NVMMU_NUM_TCBS	  0x28100
#define APPLE_NVMMU_ASQ_TCB_BASE  0x28108
#define APPLE_NVMMU_IOSQ_TCB_BASE 0x28110
#define APPLE_NVMMU_TCB_INVAL	  0x28118
#define APPLE_NVMMU_TCB_STAT	  0x28120

/*
 * This controller is a bit weird in the way command tags works: Both the
 * admin and the IO queue share the same tag space. Additionally, tags
 * cannot be higher than 0x40 which effectively limits the combined
 * queue depth to 0x40. Instead of wasting half of that on the admin queue
 * which gets much less traffic we instead reduce its size here.
 * The controller also doesn't support async event such that no space must
 * be reserved for NVME_NR_AEN_COMMANDS.
 */
#define APPLE_NVME_AQ_DEPTH	   2
#define APPLE_NVME_AQ_MQ_TAG_DEPTH (APPLE_NVME_AQ_DEPTH - 1)

#define APPLE_NVME_IOSQES	7

/*
 * These can be higher, but we need to ensure that any command doesn't
 * require an sg allocation that needs more than a page of data.
 */
#define NVME_MAX_KB_SZ 4096
#define NVME_MAX_SEGS  127

/*
 * This controller comes with an embedded IOMMU known as NVMMU.
 * The NVMMU is pointed to an array of TCBs indexed by the command tag.
 * Each command must be configured inside this structure before it's allowed
 * to execute, including commands that don't require DMA transfers.
 *
 * An exception to this are Apple's vendor-specific commands (opcode 0xD8 on the
 * admin queue): Those commands must still be added to the NVMMU but the DMA
 * buffers cannot be represented as PRPs and must instead be allowed using SART.
 *
 * Programming the PRPs to the same values as those in the submission queue
 * looks rather silly at first. This hardware is however designed for a kernel
 * that runs the NVMMU code in a higher exception level than the NVMe driver.
 * In that setting the NVMe driver first programs the submission queue entry
 * and then executes a hypercall to the code that is allowed to program the
 * NVMMU. The NVMMU driver then creates a shadow copy of the PRPs while
 * verifying that they don't point to kernel text, data, pagetables, or similar
 * protected areas before programming the TCB to point to this shadow copy.
 * Since Linux doesn't do any of that we may as well just point both the queue
 * and the TCB PRP pointer to the same memory.
 */
struct apple_nvmmu_tcb {
	u8 opcode;

#define APPLE_ANS_TCB_DMA_FROM_DEVICE BIT(0)
#define APPLE_ANS_TCB_DMA_TO_DEVICE   BIT(1)
#define APPLE_ANS_TCB_AES             BIT(2)
	u8 dma_flags;

	u8 command_id;
	u8 _unk0;
	__le16 length;
	u8 _unk1[18];
	__le64 prp1;
	__le64 prp2;
	u8 _unk2[16];
	u8 aes_iv[8];
	u8 _aes_unk[64];
};

/* Packed CQ consumer cursor: low 16 bits = cq_head, bit 16 = cq_phase. */
#define APPLE_NVME_CQ_HEAD_MASK		GENMASK(15, 0)
#define APPLE_NVME_CQ_PHASE_SHIFT	16

/*
 * The Apple NVMe controller only supports a single admin and a single IO queue
 * which are both limited to 64 entries and share a single interrupt.
 *
 * The completion queue works as usual. The submission "queue" instead is
 * an array indexed by the command tag on this hardware. Commands must also be
 * present in the NVMMU's tcb array. They are triggered by writing their tag to
 * a MMIO register.
 */
struct apple_nvme_queue {
	struct nvme_command *sqes;
	struct nvme_completion *cqes;
	struct apple_nvmmu_tcb *tcbs;

	dma_addr_t sq_dma_addr;
	dma_addr_t cq_dma_addr;
	dma_addr_t tcb_dma_addr;

	u32 __iomem *sq_db;
	u32 __iomem *cq_db;

	u16 sq_tail;
	u32 cq_state;

	bool is_adminq;
	bool enabled;
};

static inline u32 apple_nvme_cq_state(u16 head, u8 phase)
{
	return head | ((u32)(phase & 1) << APPLE_NVME_CQ_PHASE_SHIFT);
}

static inline u16 apple_nvme_cq_head(u32 state)
{
	return state & APPLE_NVME_CQ_HEAD_MASK;
}

static inline u8 apple_nvme_cq_phase(u32 state)
{
	return (state >> APPLE_NVME_CQ_PHASE_SHIFT) & 1;
}

static inline bool apple_nvme_queue_enabled(struct apple_nvme_queue *q)
{
	/* Pair with apple_nvme_enable_queue(). */
	return smp_load_acquire(&q->enabled);
}

static inline void apple_nvme_enable_queue(struct apple_nvme_queue *q)
{
	/* Publish queue initialization before setting q->enabled. */
	smp_store_release(&q->enabled, true);
}

/*
 * The apple_nvme_iod describes the data in an I/O.
 *
 * The sg pointer contains the list of PRP chunk allocations in addition
 * to the actual struct scatterlist.
 */
struct apple_nvme_iod {
	struct nvme_request req;
	struct nvme_command cmd;
	struct apple_nvme_queue *q;
	int npages; /* In the PRP list. 0 means small pool in use */
	int nents; /* Used in scatterlist */
	dma_addr_t first_dma;
	unsigned int dma_len; /* length of single DMA segment mapping */
	struct scatterlist *sg;
	bool irq_counted;
	bool admin_counted;
	/*
	 * The TCB of this request holds an AES key and IV, to be scrubbed when
	 * the request is unmapped. Kept here so that a completion does not
	 * have to read the TCB from coherent memory to find out.
	 */
	bool tcb_aes;
	/*
	 * The NVMMU reported that this request's TCB was not invalidated: the
	 * TCB may still authorize DMA to its buffers and PRP lists. The request
	 * stays in flight, never completed, until a controller stop is counted
	 * after tcb_stale_stops.
	 */
	bool tcb_stale;
	unsigned int tcb_stale_stops;
};

struct apple_nvme_hw {
	const struct apple_nvme_m5_policy *m5_sleep;
	bool has_lsq_nvmmu;
	bool has_queue_count;
	blk_features_t ns_features;
	bool has_separate_nvmmu;
	/*
	 * T6040: the linear submission queue doorbells are in the NVMMU block
	 * (the "nvme" block ends at 0x10000), and LINEAR_SQ_CTRL is left as the
	 * firmware set it.
	 */
	bool lsq_in_nvmmu;
	bool needs_ioq_registers;
	/* T8132 needs a PMGR reset when starting a stopped coprocessor. */
	bool cold_reset;
	/* Firmware-driven suspend has been traced on this controller. */
	bool sleep_traced;
	/* ... or derived and never run: only with nvme_apple.sleep_untested */
	bool sleep_untested;
	/* The last endpoint map reply from that trace */
	u32 sleep_epmap_last_mask;
	/* Higher namespaces are the firmware's, and a Flush to one faults the controller. */
	u32 sleep_flush_max_nsid;
	/* CC.SHN for a sleep, as read back from the OS the sleep was traced on. */
	u32 sleep_shn;
	/* The ANS is never reset through PMGR here, so no reset is named. */
	bool reset_optional;
	/* Pre-M4 controller that warm-idles and warm-restarts across deep sleep. */
	bool warm_sleep;
	bool secure_reg_layout;
	/* Also send the NVMe shutdown notification (CC.SHN) on removal. */
	bool shutdown_notify;
	/* A reset with the controller enabled wedges ANS: disable it at a panic. */
	bool panic_quiesce;
	u32 max_queue_depth;
	unsigned long quirks;
};

#if IS_ENABLED(CONFIG_NVME_APPLE_KUNIT_TEST)
struct apple_nvme;

struct apple_nvme_late_cqe_ops {
	ktime_t (*now)(struct apple_nvme *anv);
	void (*delay)(struct apple_nvme *anv);
	void (*before_relock)(struct apple_nvme *anv);
	void (*arm_timer)(struct apple_nvme *anv, ktime_t delay);
	unsigned int wait_iters;
	unsigned int lock_roundtrips;
};
#endif

struct apple_nvme {
	struct device *dev;
	struct apple_nvme_m5_sleep m5;
	struct kref ref;
	/* Serializes the post-M4 controller disable with reset and teardown. */
	struct mutex disable_lock;
	/* Protects reset_ready against RTKit crash callbacks. */
	spinlock_t event_lock;
	bool reset_ready;
	bool handoff_disabled;
	struct list_head quarantine_node;
	resource_size_t controller_start;
	/* The linear SQ doorbells are in the NVMMU block. */
	bool lsq_in_nvmmu;
	bool quarantined;
	bool detached;
	bool removing;
	bool abort_reset;
	bool recover_to_live;
	bool suspended;
	bool final_shutdown;
	/* This suspend is firmware-driven: ANS will lose power at its end. */
	bool sleep_stop;
	bool s2idle_power_off;
	bool sleep_idled;
	u32 sleep_csts;
	/* ANS came back across a sleep, or failed to. reset_work picks these up. */
	bool sleep_restarted;
	/* A firmware sleep took ANS's power: its next start is from that power-on */
	bool fw_sleep_restart;
	/* This suspend idled ANS for a firmware sleep, whether or not the sleep happened */
	bool fw_sleep_idled;
	/* The SART power word as it was before that sleep */
	u32 sart_power;
	bool sleep_failed;
	/* Run bit set after a sleep, and not yet reported on. */
	bool sleep_restarting;
	ktime_t sleep_run_time;
	bool sleep_registered;
	bool t8122_warm_sleep;
	/* A refused warm sleep: the session's buffers are still mapped in the SART. */
	bool t8122_warm_refused;
	/*
	 * After a refused warm sleep ANS comes back on its old session's buffers and
	 * asks for none: they are kept, allocated and in the SART, until ANS has been
	 * shut down cleanly (apple_nvme_rtkit_shutdown()).
	 */
	bool shmem_defer;
	struct list_head kept_shmem;
	/* Disables the controller at a panic, as the final shutdown does (panic_quiesce). */
	struct notifier_block panic_nb;
	unsigned long recovery_flags;

	void __iomem *mmio_coproc;
	void __iomem *mmio_nvme;
	void __iomem *mmio_nvmmu;
	const struct apple_nvme_hw *hw;

	struct device **pd_dev;
	struct device_link **pd_link;
	int pd_count;

	struct apple_sart *sart;
	struct apple_rtkit *rtk;
	struct reset_control *reset;
	bool owns_rtkit;
	bool inherited_rtkit;

	struct dma_pool *prp_page_pool;
	struct dma_pool *prp_small_pool;
	mempool_t *iod_mempool;

	struct nvme_ctrl ctrl;
	struct work_struct remove_work;
	struct work_struct recovery_work;

	struct apple_nvme_queue adminq;
	struct apple_nvme_queue ioq;

	struct blk_mq_tag_set admin_tagset;
	struct blk_mq_tag_set tagset;

	int irq;
	spinlock_t lock;
	/* Non-polled (admin + interrupt I/O) requests submitted to hardware. */
	unsigned int irq_inflight;
	/* Admin requests submitted to hardware (subset of irq_inflight). */
	unsigned int admin_inflight;
	/* Deferred fallback timer for late I/O CQEs when a poller claimed the IRQ. */
	struct hrtimer late_cqe_timer;
	/*
	 * Controller stops that completed: a cleared CC.EN the controller
	 * acknowledged, or, pre-M4, ANS held in reset.
	 */
	atomic_t stops;
	/* A poller consumed completions the CQ interrupt was raised for. */
	bool polled_cqes;
#if IS_ENABLED(CONFIG_NVME_APPLE_KUNIT_TEST)
	struct apple_nvme_late_cqe_ops *late_cqe_ops;
#endif

	/*
	 * Delayed cache flush handling state
	 */
	struct nvme_ns *flush_ns;
	unsigned long flush_interval;
	unsigned long last_flush;
	struct delayed_work flush_dwork;
	struct blk_crypto_profile crypto_profile;
};

/* Bit in recovery_flags: recovery_work owns the next controller stop. */
#define APPLE_NVME_RECOVERY_PENDING 0

/*
 * Controllers that failed to stop. Unknown DMA ownership survives driver
 * unbind; never admit the same controller again until the platform has
 * reset. Entries retain their owner.
 */
static DEFINE_MUTEX(apple_nvme_quarantine_lock);
static LIST_HEAD(apple_nvme_quarantines);

/* Only the M5 Pro's firmware sleep is fenced; s2idle is unchanged. */
static bool apple_nvme_m5_retained(struct apple_nvme *anv)
{
	return READ_ONCE(anv->quarantined) || READ_ONCE(anv->m5.rebuild_aborted);
}

static bool apple_nvme_m5_fenced(struct apple_nvme *anv)
{
	enum apple_nvme_m5_phase phase = READ_ONCE(anv->m5.phase);

	return READ_ONCE(anv->m5.rebuild_aborted) || phase == APPLE_M5_ANS_PREPARED || phase == APPLE_M5_ANS_FINAL ||
	       phase == APPLE_M5_ANS_STARTING || phase == APPLE_M5_ANS_FAILED;
}

static void apple_nvme_m5_fail_locked(struct apple_nvme *anv, int error);

static inline void apple_nvme_writeq(struct apple_nvme *anv, u64 value,
				     void __iomem *addr)
{
	/*
	 * Post-M4 ANS consumes the queue and NVMMU TCB base addresses as paired
	 * 32-bit registers. Match the access sequence used by Apple firmware,
	 * m1n1, and U-Boot; older ANS generations retain their native 64-bit
	 * access.
	 */
	if (anv->hw->needs_ioq_registers)
		lo_hi_writeq(value, addr);
	else
		writeq(value, addr);
}

/*
 * A non-zero grace period completes a flush that arrives within it at once,
 * before the data reaches the drive, and sends one flush when the period
 * ends. A power loss in between loses data the filesystem was told is safe,
 * so every flush goes to the drive unless the user opts in.
 */
static unsigned int flush_interval;
module_param(flush_interval, uint, 0644);
MODULE_PARM_DESC(flush_interval,
		 "Grace period in msecs between flushes; a non-zero value acknowledges flushes before they reach the drive (default 0, read when the controller probes, ignored on post-M4 ANS)");

/*
 * Stop ANS for a deep sleep on a controller whose sleep path was never run. Off by default:
 * the root disk stays up through a sleep the SoC refuses.
 */
static bool sleep_untested;
module_param(sleep_untested, bool, 0444);
MODULE_PARM_DESC(sleep_untested,
		 "Stop ANS for a deep sleep where that path is untested (default 0)");

static bool s2idle_power_off = true;
module_param(s2idle_power_off, bool, 0644);
MODULE_PARM_DESC(s2idle_power_off,
		 "Post-M4: full ANS + APCIe power-off during s2idle after CC.SHN (default Y; 0644 opt-out)");

static_assert(sizeof(struct nvme_command) == 64);
static_assert(sizeof(struct apple_nvmmu_tcb) == 128);

#define APPLE_NVME_CRYPTO_KEY_SIZE 64
#define APPLE_NVME_CRYPTO_DATA_UNIT_SIZE 4096

static inline struct apple_nvme *ctrl_to_apple_nvme(struct nvme_ctrl *ctrl)
{
	return container_of(ctrl, struct apple_nvme, ctrl);
}

/*
 * The controller's character device can outlive platform-driver unbind.
 * Keep the container until both devres and the last NVMe reference are gone.
 */
static void apple_nvme_release(struct kref *ref)
{
	struct apple_nvme *anv = container_of(ref, struct apple_nvme, ref);

	put_device(anv->dev);
	kfree(anv);
}

static void apple_nvme_put_resource_owner(void *data)
{
	struct apple_nvme *anv = data;

	WRITE_ONCE(anv->detached, true);
	hrtimer_cancel(&anv->late_cqe_timer);
	if (!apple_nvme_m5_retained(anv))
		kref_put(&anv->ref, apple_nvme_release);
}

static bool apple_nvme_can_adopt_rtkit(struct apple_nvme *anv)
{
	u32 cc, csts;

	if (!anv->hw->needs_ioq_registers ||
	    !(readl(anv->mmio_coproc + APPLE_ANS_COPROC_CPU_CONTROL) &
	      APPLE_ANS_COPROC_CPU_CONTROL_RUN) ||
	    readl(anv->mmio_nvme + APPLE_ANS_BOOT_STATUS) != APPLE_ANS_BOOT_STATUS_OK)
		return false;
	cc = readl(anv->mmio_nvme + NVME_REG_CC);
	csts = readl(anv->mmio_nvme + NVME_REG_CSTS);
	if (csts & NVME_CSTS_CFS)
		return false;

	/*
	 * CPU_RUN and BOOT_STATUS alone survive inactive sessions. A disabled
	 * controller requires the producer's explicit live-session contract.
	 * Borrowed buffers still require reserved RAM and protected SART ranges.
	 */
	if (anv->handoff_disabled)
		return !(cc & NVME_CC_ENABLE) && !(csts & NVME_CSTS_RDY);
	return (cc & NVME_CC_ENABLE) && (csts & NVME_CSTS_RDY);
}

static int apple_nvme_read_handoff(struct apple_nvme *anv)
{
	const char *handoff;
	int ret;

	ret = of_property_read_string(anv->dev->of_node, "apple,rtkit-handoff",
				      &handoff);
	if (ret == -EINVAL)
		return 0;
	if (ret || !anv->hw->needs_ioq_registers ||
	    strcmp(handoff, "nvme-disabled-v1"))
		return -EINVAL;
	anv->handoff_disabled = true;
	return apple_nvme_can_adopt_rtkit(anv) ? 0 : -EIO;
}

static u32 apple_nvme_qreg(const struct apple_nvme *anv, u32 reg)
{
	return anv->hw->secure_reg_layout ? reg + APPLE_ANS_SECURE_QREG_SHIFT : reg;
}

static u32 apple_nvme_lsq_ctrl(const struct apple_nvme *anv)
{
	return anv->hw->secure_reg_layout ? APPLE_ANS_SECURE_LINEAR_SQ_CTRL :
					     APPLE_ANS_LINEAR_SQ_CTRL;
}

static inline struct apple_nvme *queue_to_apple_nvme(struct apple_nvme_queue *q)
{
	if (q->is_adminq)
		return container_of(q, struct apple_nvme, adminq);

	return container_of(q, struct apple_nvme, ioq);
}

static inline void apple_nvme_disable_queue(struct apple_nvme_queue *q)
{
	struct apple_nvme *anv = queue_to_apple_nvme(q);
	unsigned long flags;

	spin_lock_irqsave(&anv->lock, flags);
	WRITE_ONCE(q->enabled, false);
	spin_unlock_irqrestore(&anv->lock, flags);
}

static inline void apple_nvme_account_irq_submit(struct apple_nvme_queue *q,
						 struct request *req)
{
	struct apple_nvme *anv = queue_to_apple_nvme(q);
	struct apple_nvme_iod *iod = blk_mq_rq_to_pdu(req);

	lockdep_assert_held(&anv->lock);
	if (q->is_adminq || !(req->cmd_flags & REQ_POLLED)) {
		iod->irq_counted = true;
		WRITE_ONCE(anv->irq_inflight, anv->irq_inflight + 1);
		if (q->is_adminq) {
			iod->admin_counted = true;
			WRITE_ONCE(anv->admin_inflight,
				   anv->admin_inflight + 1);
		}
	}
}

static inline void apple_nvme_account_irq_done(struct apple_nvme *anv,
					       struct request *req)
{
	struct apple_nvme_iod *iod = blk_mq_rq_to_pdu(req);

	lockdep_assert_held(&anv->lock);
	if (iod->irq_counted) {
		iod->irq_counted = false;
		WRITE_ONCE(anv->irq_inflight, anv->irq_inflight - 1);
	}
	if (iod->admin_counted) {
		iod->admin_counted = false;
		WRITE_ONCE(anv->admin_inflight, anv->admin_inflight - 1);
	}
}

static unsigned int apple_nvme_queue_depth(struct apple_nvme_queue *q)
{
	struct apple_nvme *anv = queue_to_apple_nvme(q);

	if (q->is_adminq)
		return APPLE_NVME_AQ_DEPTH;

	return anv->hw->max_queue_depth;
}

static void apple_nvme_set_reset_ready(struct apple_nvme *anv, bool ready)
{
	unsigned long flags;

	spin_lock_irqsave(&anv->event_lock, flags);
	anv->reset_ready = ready;
	spin_unlock_irqrestore(&anv->event_lock, flags);
}

static void apple_nvme_rtkit_crashed(void *cookie, const void *crashlog, size_t crashlog_size)
{
	struct apple_nvme *anv = cookie;
	unsigned long flags;

	if (apple_nvme_m5_retained(anv) || READ_ONCE(anv->removing))
		return;
	dev_warn(anv->dev, "RTKit crashed; unable to recover without a reboot");
	/*
	 * RX may run inside RTKit initialization, before ctrl/admin_q exist.
	 * Probe's initial reset observes RTKit's latched crash state. Serialize
	 * callback scheduling with closing this gate before work cancellation.
	 */
	spin_lock_irqsave(&anv->event_lock, flags);
	if (anv->reset_ready && !apple_nvme_m5_retained(anv) &&
	    !READ_ONCE(anv->removing))
		nvme_reset_ctrl(&anv->ctrl);
	spin_unlock_irqrestore(&anv->event_lock, flags);
}

static bool apple_nvme_in_inherited_rtkit_range(struct apple_nvme *anv,
						struct apple_rtkit_shmem *bfr)
{
	phys_addr_t last;
	unsigned long pfn, last_pfn;

	if (!anv->inherited_rtkit || !bfr->size ||
	    check_add_overflow((phys_addr_t)bfr->iova,
			       (phys_addr_t)bfr->size - 1, &last) ||
	    !IS_ALIGNED(bfr->iova, dma_get_cache_alignment()) ||
	    !IS_ALIGNED(bfr->size, dma_get_cache_alignment()) ||
	    !apple_sart_is_inherited_region(anv->sart, bfr->iova, bfr->size))
		return false;

	/*
	 * A range property or a partial System RAM intersection does not prove
	 * ownership. Every page must be reserved and present in the linear map,
	 * as the bootloader leaves the buffers it hands over.
	 */
	if (region_intersects(bfr->iova, bfr->size, IORESOURCE_SYSTEM_RAM,
			      IORES_DESC_NONE) != REGION_INTERSECTS)
		return false;
	last_pfn = PHYS_PFN(last);
	for (pfn = PHYS_PFN(bfr->iova); pfn <= last_pfn; pfn++) {
		struct page *page;

		if (!pfn_valid(pfn))
			return false;
		page = pfn_to_page(pfn);
		if (!PageReserved(page) || PageHighMem(page) ||
		    !virt_addr_valid(page_to_virt(page)))
			return false;
	}
	return true;
}

/* A retained DMA mapping must also retain its device context. */
struct apple_nvme_rtkit_mapping {
	struct device *dev;
};

static int apple_nvme_sart_dma_setup(void *cookie,
				     struct apple_rtkit_shmem *bfr)
{
	struct apple_nvme *anv = cookie;
	int ret;

	if (apple_nvme_m5_retained(anv) || READ_ONCE(anv->removing))
		return -ESHUTDOWN;
	if (!bfr->size)
		return -EINVAL;
	if (bfr->iova) {
		struct apple_nvme_rtkit_mapping *mapping;
		dma_addr_t dma;
		void *buffer;

		if (!apple_nvme_in_inherited_rtkit_range(anv, bfr))
			return -EINVAL;
		mapping = kzalloc_obj(*mapping);
		if (!mapping)
			return -ENOMEM;
		buffer = memremap(bfr->iova, bfr->size, MEMREMAP_WB);
		if (!buffer) {
			kfree(mapping);
			return -ENOMEM;
		}

		/*
		 * Firmware keeps the old identity IOVA. A bounce/remapped address
		 * cannot replace it. Skip synchronization until that is verified,
		 * and never copy a rejected bounce buffer over the live data.
		 */
		dma = dma_map_single_attrs(anv->dev, buffer, bfr->size,
					   DMA_FROM_DEVICE, DMA_ATTR_SKIP_CPU_SYNC);
		if (dma_mapping_error(anv->dev, dma)) {
			ret = -ENOMEM;
			goto unmap_buffer;
		}
		if (dma != bfr->iova) {
			dma_unmap_single_attrs(anv->dev, dma, bfr->size,
					       DMA_FROM_DEVICE, DMA_ATTR_SKIP_CPU_SYNC);
			ret = -EINVAL;
			goto unmap_buffer;
		}
		dma_sync_single_for_device(anv->dev, dma, bfr->size, DMA_FROM_DEVICE);
		mapping->dev = get_device(anv->dev);
		bfr->buffer = buffer;
		bfr->is_mapped = true;
		bfr->needs_dma_sync = true;
		bfr->private = mapping;
		return 0;

unmap_buffer:
		memunmap(buffer);
		kfree(mapping);
		return ret;
	}

	bfr->buffer =
		dma_alloc_coherent(anv->dev, bfr->size, &bfr->iova, GFP_KERNEL);
	if (!bfr->buffer)
		return -ENOMEM;

	ret = apple_sart_add_allowed_region(anv->sart, bfr->iova, bfr->size);
	if (ret) {
		dma_free_coherent(anv->dev, bfr->size, bfr->buffer, bfr->iova);
		bfr->buffer = NULL;
		return -ENOMEM;
	}
	return 0;
}

struct apple_nvme_kept_shmem {
	struct list_head node;
	struct apple_rtkit_shmem bfr;
};

static void apple_nvme_shmem_free(struct apple_nvme *anv,
				  struct apple_rtkit_shmem *bfr)
{
	struct apple_nvme_rtkit_mapping *mapping = bfr->private;

	if (mapping) {
		dma_unmap_single(mapping->dev, bfr->iova, bfr->size, DMA_FROM_DEVICE);
		memunmap(bfr->buffer);
		put_device(mapping->dev);
		kfree(mapping);
		return;
	}
	apple_sart_remove_allowed_region(anv->sart, bfr->iova, bfr->size);
	dma_free_coherent(anv->dev, bfr->size, bfr->buffer, bfr->iova);
}

static void apple_nvme_sart_dma_destroy(void *cookie,
					struct apple_rtkit_shmem *bfr)
{
	struct apple_nvme *anv = cookie;

	struct apple_nvme_kept_shmem *kept;

	if (!anv->shmem_defer) {
		apple_nvme_shmem_free(anv, bfr);
		return;
	}
	/* Small, and a kept buffer must stay tracked. */
	kept = kmalloc(sizeof(*kept), GFP_KERNEL | __GFP_NOFAIL);
	kept->bfr = *bfr;
	list_add(&kept->node, &anv->kept_shmem);
	dev_dbg(anv->dev, "keeping RTKit buffer %pad+%#zx while ANS uses it\n",
		&bfr->iova, bfr->size);
}

/*
 * Shut ANS down and free the buffers kept for it: once it acknowledges the shutdown it
 * no longer uses them, the same point at which its session's own buffers are freed.
 */
static int apple_nvme_rtkit_shutdown(struct apple_nvme *anv)
{
	struct apple_nvme_kept_shmem *kept, *tmp;
	int ret;

	ret = apple_rtkit_shutdown(anv->rtk);
	if (ret)
		return ret;
	list_for_each_entry_safe(kept, tmp, &anv->kept_shmem, node) {
		list_del(&kept->node);
		apple_nvme_shmem_free(anv, &kept->bfr);
		kfree(kept);
	}
	return 0;
}

static bool apple_nvme_rtkit_ctx_is(const char *ctx, const char *file)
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

static bool apple_nvme_rtkit_contains_ci(const char *haystack,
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

static bool apple_nvme_rtkit_syslog_is_debug(void *cookie, const char *context,
					     const char *message)
{
	if (apple_nvme_rtkit_contains_ci(message, "fail") ||
	    apple_nvme_rtkit_contains_ci(message, "error") ||
	    apple_nvme_rtkit_contains_ci(message, "timeout") ||
	    apple_nvme_rtkit_contains_ci(message, "timed out") ||
	    apple_nvme_rtkit_contains_ci(message, "fault") ||
	    apple_nvme_rtkit_contains_ci(message, "panic") ||
	    apple_nvme_rtkit_contains_ci(message, "abort") ||
	    apple_nvme_rtkit_contains_ci(message, "assert") ||
	    apple_nvme_rtkit_contains_ci(message, "warn") ||
	    apple_nvme_rtkit_contains_ci(message, "bug") ||
	    apple_nvme_rtkit_contains_ci(message, "unable") ||
	    apple_nvme_rtkit_contains_ci(message, "cannot"))
		return false;

	if (apple_nvme_rtkit_ctx_is(context, "cmd.c"))
		return !strcmp(message, " boot mode normal") ||
		       str_has_prefix(message, "NVMe shutdown start seg->lba: ") ||
		       (str_has_prefix(message, "seg->lba ") &&
			strstr(message, " saveCtx "));

	if (apple_nvme_rtkit_ctx_is(context, "gc_search_bm.c"))
		return !strcmp(message, "Finished rebuilding GC Search BM") ||
		       str_has_prefix(message, "Restarting rebuild from lba ");

	if (apple_nvme_rtkit_ctx_is(context, "blog.c"))
		return str_has_prefix(message, "New BlogBuf low ");

	return false;
}

static const struct apple_rtkit_ops apple_nvme_rtkit_ops = {
	.crashed = apple_nvme_rtkit_crashed,
	.shmem_setup = apple_nvme_sart_dma_setup,
	.shmem_destroy = apple_nvme_sart_dma_destroy,
	.syslog_is_debug = apple_nvme_rtkit_syslog_is_debug,
};

#ifdef CONFIG_FAULT_INJECTION_DEBUG_FS
/*
 * debugfs fail_nvme_apple_nvmmu_inval: report invalidations as failed, to
 * exercise the handling of a TCB the NVMMU did not invalidate.
 */
static DECLARE_FAULT_ATTR(apple_nvme_fail_inval);
static struct dentry *apple_nvme_fail_inval_dir;

static bool apple_nvme_should_fail_inval(void)
{
	return should_fail(&apple_nvme_fail_inval, 1);
}

static void apple_nvme_fault_init(void)
{
	struct dentry *dir;

	dir = fault_create_debugfs_attr("fail_nvme_apple_nvmmu_inval", NULL,
					&apple_nvme_fail_inval);
	if (!IS_ERR(dir))
		apple_nvme_fail_inval_dir = dir;
}

static void apple_nvme_fault_exit(void)
{
	debugfs_remove_recursive(apple_nvme_fail_inval_dir);
}
#else
static bool apple_nvme_should_fail_inval(void)
{
	return false;
}

static void apple_nvme_fault_init(void)
{
}

static void apple_nvme_fault_exit(void)
{
}
#endif

/* Returns -EIO if the NVMMU reports that the TCB was not invalidated. */
static int apple_nvmmu_inval(struct apple_nvme_queue *q, unsigned int tag)
{
	struct apple_nvme *anv = queue_to_apple_nvme(q);

	writel(tag, anv->mmio_nvmmu + APPLE_NVMMU_TCB_INVAL);
	if (readl(anv->mmio_nvmmu + APPLE_NVMMU_TCB_STAT) ||
	    apple_nvme_should_fail_inval())
		return -EIO;
	return 0;
}

static void apple_nvme_count_stop(struct apple_nvme *anv)
{
	atomic_inc(&anv->stops);
}

/*
 * A request whose TCB failed to invalidate is released only once a controller
 * stop has completed since the failure. Until then its buffers, PRP lists and
 * tag stay with it.
 */
static bool apple_nvme_tcb_stale_held(struct apple_nvme *anv,
				      struct apple_nvme_iod *iod)
{
	return iod->tcb_stale &&
	       (unsigned int)atomic_read(&anv->stops) == iod->tcb_stale_stops;
}

/*
 * nvme_cancel_request(), except that a request no stop has fenced stays in
 * flight. Completed, it would be waited for: nothing cancels a completed
 * request again, and blk_mq_tagset_wait_completed_request() would not return.
 */
static bool apple_nvme_cancel_request(struct request *req, void *data)
{
	struct apple_nvme *anv = data;

	if (apple_nvme_tcb_stale_held(anv, blk_mq_rq_to_pdu(req)))
		return true;
	return nvme_cancel_request(req, &anv->ctrl);
}

static void apple_nvme_cancel_tagsets(struct apple_nvme *anv)
{
	struct blk_mq_tag_set *sets[] = {
		anv->ctrl.tagset, anv->ctrl.admin_tagset,
	};
	int i;

	for (i = 0; i < ARRAY_SIZE(sets); i++) {
		if (!sets[i])
			continue;
		blk_mq_tagset_busy_iter(sets[i], apple_nvme_cancel_request, anv);
		blk_mq_tagset_wait_completed_request(sets[i]);
	}
}

struct apple_nvme_stale_iter {
	struct apple_nvme *anv;
	bool found;
};

static bool apple_nvme_find_stale(struct request *req, void *data)
{
	struct apple_nvme_stale_iter *iter = data;

	iter->found = apple_nvme_tcb_stale_held(iter->anv, blk_mq_rq_to_pdu(req));
	return !iter->found;
}

/* Whether a request still waits for a stop to fence its stale TCB. */
static bool apple_nvme_has_stale(struct apple_nvme *anv)
{
	struct apple_nvme_stale_iter iter = { .anv = anv };

	if (anv->ctrl.tagset)
		blk_mq_tagset_busy_iter(anv->ctrl.tagset, apple_nvme_find_stale,
					&iter);
	if (!iter.found && anv->ctrl.admin_tagset)
		blk_mq_tagset_busy_iter(anv->ctrl.admin_tagset,
					apple_nvme_find_stale, &iter);
	return iter.found;
}

/*
 * The linear submission queue has a TCB and a queue entry per tag, so filling
 * them needs no lock. The command is issued by apple_nvme_ring_locked().
 */
static void apple_nvme_fill_tcb(struct apple_nvme_queue *q,
				struct request *req)
{
	struct apple_nvme_iod *iod = blk_mq_rq_to_pdu(req);
	struct nvme_command *cmd = &iod->cmd;
	u32 tag = nvme_tag_from_cid(cmd->common.command_id);
	struct apple_nvmmu_tcb *tcb = &q->tcbs[tag];

	tcb->opcode = 0;
	tcb->prp1 = cmd->common.dptr.prp1;
	tcb->prp2 = cmd->common.dptr.prp2;
	tcb->length = cmd->rw.length;
	tcb->command_id = tag;

	if (!cmd->common.dptr.prp1)
		tcb->dma_flags = 0;
	else if (nvme_is_write(cmd))
		tcb->dma_flags = APPLE_ANS_TCB_DMA_TO_DEVICE;
	else
		tcb->dma_flags = APPLE_ANS_TCB_DMA_FROM_DEVICE;

	if (unlikely(req->crypt_ctx)) {
		const u8 *key = req->crypt_ctx->bc_key->bytes;
		__le64 dun_le = cpu_to_le64(req->crypt_ctx->bc_dun[0]);

		tcb->dma_flags |= APPLE_ANS_TCB_AES;
		iod->tcb_aes = true;
		memcpy(tcb->aes_iv, &dun_le, sizeof(dun_le));
		memset(tcb->_aes_unk, 0, sizeof(tcb->_aes_unk));
		memcpy(tcb->_aes_unk, key, 4);
		memcpy(tcb->_aes_unk + 16, key + 16, 48);
	}
	memcpy(&q->sqes[tag], cmd, sizeof(*cmd));
}

/*
 * The doorbell is written under anv->lock. On the linear submission queue the
 * lock looks unneeded at first glance, but removing it results in occasional
 * missed completion interrupts even though the commands still appear on the
 * CQ. It's unclear why this happens but our best guess is that there is a bug
 * in the firmware triggered when a new command is issued while we're inside
 * the irq handler between the NVMMU invalidation (and making the tag
 * available again) and the final CQ update.
 */
static void apple_nvme_ring_locked(struct apple_nvme_queue *q,
				   struct request *req)
{
	struct apple_nvme *anv = queue_to_apple_nvme(q);
	struct apple_nvme_iod *iod = blk_mq_rq_to_pdu(req);
	struct nvme_command *cmd = &iod->cmd;

	lockdep_assert_held(&anv->lock);

	if (anv->hw->has_lsq_nvmmu) {
		apple_nvme_account_irq_submit(q, req);
		writel(nvme_tag_from_cid(cmd->common.command_id), q->sq_db);
		return;
	}

	if (q->is_adminq)
		memcpy(&q->sqes[q->sq_tail], cmd, sizeof(*cmd));
	else
		memcpy((void *)q->sqes + (q->sq_tail << APPLE_NVME_IOSQES),
		       cmd, sizeof(*cmd));

	if (++q->sq_tail == apple_nvme_queue_depth(q))
		q->sq_tail = 0;

	apple_nvme_account_irq_submit(q, req);
	writel(q->sq_tail, q->sq_db);
}

static void apple_nvme_submit_cmd(struct apple_nvme_queue *q,
				  struct request *req)
{
	struct apple_nvme *anv = queue_to_apple_nvme(q);

	if (anv->hw->has_lsq_nvmmu)
		apple_nvme_fill_tcb(q, req);

	spin_lock_irq(&anv->lock);
	apple_nvme_ring_locked(q, req);
	spin_unlock_irq(&anv->lock);
}

/*
 * From pci.c:
 * Will slightly overestimate the number of pages needed.  This is OK
 * as it only leads to a small amount of wasted memory for the lifetime of
 * the I/O.  The last entry of each PRP list page links to the next one.
 */
static inline size_t apple_nvme_iod_alloc_size(void)
{
	const unsigned int nprps = DIV_ROUND_UP(
		NVME_MAX_KB_SZ * SZ_1K + NVME_CTRL_PAGE_SIZE, NVME_CTRL_PAGE_SIZE);
	const int npages = DIV_ROUND_UP(sizeof(__le64) * nprps,
					NVME_CTRL_PAGE_SIZE - sizeof(__le64));
	const size_t alloc_size = sizeof(__le64 *) * npages +
				  sizeof(struct scatterlist) * NVME_MAX_SEGS;

	return alloc_size;
}

static void **apple_nvme_iod_list(struct request *req)
{
	struct apple_nvme_iod *iod = blk_mq_rq_to_pdu(req);

	return (void **)(iod->sg + blk_rq_nr_phys_segments(req));
}

static void apple_nvme_free_prps(struct apple_nvme *anv, struct request *req)
{
	const int last_prp = NVME_CTRL_PAGE_SIZE / sizeof(__le64) - 1;
	struct apple_nvme_iod *iod = blk_mq_rq_to_pdu(req);
	dma_addr_t dma_addr = iod->first_dma;
	int i;

	for (i = 0; i < iod->npages; i++) {
		__le64 *prp_list = apple_nvme_iod_list(req)[i];
		dma_addr_t next_dma_addr = le64_to_cpu(prp_list[last_prp]);

		dma_pool_free(anv->prp_page_pool, prp_list, dma_addr);
		dma_addr = next_dma_addr;
	}
}

static void apple_nvme_unmap_data(struct apple_nvme *anv, struct request *req)
{
	struct apple_nvme_iod *iod = blk_mq_rq_to_pdu(req);

	if (iod->dma_len) {
		dma_unmap_page(anv->dev, iod->first_dma, iod->dma_len,
			       rq_dma_dir(req));
		return;
	}

	WARN_ON_ONCE(!iod->nents);

	dma_unmap_sg(anv->dev, iod->sg, iod->nents, rq_dma_dir(req));
	if (iod->npages == 0)
		dma_pool_free(anv->prp_small_pool, apple_nvme_iod_list(req)[0],
			      iod->first_dma);
	else
		apple_nvme_free_prps(anv, req);
	mempool_free(iod->sg, anv->iod_mempool);
}

static void apple_nvme_print_sgl(struct scatterlist *sgl, int nents)
{
	int i;
	struct scatterlist *sg;

	for_each_sg(sgl, sg, nents, i) {
		dma_addr_t phys = sg_phys(sg);

		pr_warn("sg[%d] phys_addr:%pad offset:%d length:%d dma_address:%pad dma_length:%d\n",
			i, &phys, sg->offset, sg->length, &sg_dma_address(sg),
			sg_dma_len(sg));
	}
}

static blk_status_t apple_nvme_setup_prps(struct apple_nvme *anv,
					  struct request *req,
					  struct nvme_rw_command *cmnd)
{
	struct apple_nvme_iod *iod = blk_mq_rq_to_pdu(req);
	struct dma_pool *pool;
	int length = blk_rq_payload_bytes(req);
	struct scatterlist *sg = iod->sg;
	int dma_len = sg_dma_len(sg);
	u64 dma_addr = sg_dma_address(sg);
	int offset = dma_addr & (NVME_CTRL_PAGE_SIZE - 1);
	__le64 *prp_list;
	void **list = apple_nvme_iod_list(req);
	dma_addr_t prp_dma;
	int nprps, i;

	length -= (NVME_CTRL_PAGE_SIZE - offset);
	if (length <= 0) {
		iod->first_dma = 0;
		goto done;
	}

	dma_len -= (NVME_CTRL_PAGE_SIZE - offset);
	if (dma_len) {
		dma_addr += (NVME_CTRL_PAGE_SIZE - offset);
	} else {
		sg = sg_next(sg);
		dma_addr = sg_dma_address(sg);
		dma_len = sg_dma_len(sg);
	}

	if (length <= NVME_CTRL_PAGE_SIZE) {
		iod->first_dma = dma_addr;
		goto done;
	}

	nprps = DIV_ROUND_UP(length, NVME_CTRL_PAGE_SIZE);
	if (nprps <= (256 / 8)) {
		pool = anv->prp_small_pool;
		iod->npages = 0;
	} else {
		pool = anv->prp_page_pool;
		iod->npages = 1;
	}

	prp_list = dma_pool_alloc(pool, GFP_ATOMIC, &prp_dma);
	if (!prp_list) {
		iod->first_dma = dma_addr;
		iod->npages = -1;
		return BLK_STS_RESOURCE;
	}
	list[0] = prp_list;
	iod->first_dma = prp_dma;
	i = 0;
	for (;;) {
		if (i == NVME_CTRL_PAGE_SIZE >> 3) {
			__le64 *old_prp_list = prp_list;

			prp_list = dma_pool_alloc(pool, GFP_ATOMIC, &prp_dma);
			if (!prp_list)
				goto free_prps;
			list[iod->npages++] = prp_list;
			prp_list[0] = old_prp_list[i - 1];
			old_prp_list[i - 1] = cpu_to_le64(prp_dma);
			i = 1;
		}
		prp_list[i++] = cpu_to_le64(dma_addr);
		dma_len -= NVME_CTRL_PAGE_SIZE;
		dma_addr += NVME_CTRL_PAGE_SIZE;
		length -= NVME_CTRL_PAGE_SIZE;
		if (length <= 0)
			break;
		if (dma_len > 0)
			continue;
		if (unlikely(dma_len < 0))
			goto bad_sgl;
		sg = sg_next(sg);
		dma_addr = sg_dma_address(sg);
		dma_len = sg_dma_len(sg);
	}
done:
	cmnd->dptr.prp1 = cpu_to_le64(sg_dma_address(iod->sg));
	cmnd->dptr.prp2 = cpu_to_le64(iod->first_dma);
	return BLK_STS_OK;
free_prps:
	apple_nvme_free_prps(anv, req);
	return BLK_STS_RESOURCE;
bad_sgl:
	WARN(DO_ONCE(apple_nvme_print_sgl, iod->sg, iod->nents),
	     "Invalid SGL for payload:%d nents:%d\n", blk_rq_payload_bytes(req),
	     iod->nents);
	if (iod->npages == 0)
		dma_pool_free(anv->prp_small_pool, list[0], iod->first_dma);
	else if (iod->npages > 0)
		apple_nvme_free_prps(anv, req);
	iod->npages = -1;
	return BLK_STS_IOERR;
}

/*
 * Map a single segment as at most two PRP entries. The PRP geometry follows
 * the mapped DMA address, which an IOMMU may place at a different offset
 * within a controller page than the CPU address: -EAGAIN (after unmapping)
 * if it needs more than two entries, so the caller takes the PRP list path.
 */
static int apple_nvme_setup_prp_simple(struct apple_nvme *anv,
				       struct request *req,
				       struct nvme_rw_command *cmnd,
				       struct bio_vec *bv)
{
	struct apple_nvme_iod *iod = blk_mq_rq_to_pdu(req);
	unsigned int offset, first_prp_len;
	dma_addr_t dma_addr;

	dma_addr = dma_map_bvec(anv->dev, bv, rq_dma_dir(req), 0);
	if (dma_mapping_error(anv->dev, dma_addr))
		return -ENOMEM;

	offset = dma_addr & (NVME_CTRL_PAGE_SIZE - 1);
	if (unlikely(offset + bv->bv_len > NVME_CTRL_PAGE_SIZE * 2)) {
		dma_unmap_page(anv->dev, dma_addr, bv->bv_len,
			       rq_dma_dir(req));
		return -EAGAIN;
	}

	first_prp_len = NVME_CTRL_PAGE_SIZE - offset;
	iod->first_dma = dma_addr;
	iod->dma_len = bv->bv_len;

	cmnd->dptr.prp1 = cpu_to_le64(dma_addr);
	cmnd->dptr.prp2 = 0;
	if (bv->bv_len > first_prp_len)
		cmnd->dptr.prp2 = cpu_to_le64(dma_addr + first_prp_len);
	return 0;
}

static blk_status_t apple_nvme_map_data(struct apple_nvme *anv,
					struct request *req,
					struct nvme_command *cmnd)
{
	struct apple_nvme_iod *iod = blk_mq_rq_to_pdu(req);
	blk_status_t ret = BLK_STS_RESOURCE;
	int nr_mapped;

	if (blk_rq_nr_phys_segments(req) == 1) {
		struct bio_vec bv = req_bvec(req);
		unsigned int offset = bv.bv_offset & (NVME_CTRL_PAGE_SIZE - 1);

		if (!is_zone_device_page(bv.bv_page) &&
		    blk_rq_payload_bytes(req) == bv.bv_len &&
		    offset + bv.bv_len <= NVME_CTRL_PAGE_SIZE * 2) {
			int rc = apple_nvme_setup_prp_simple(anv, req,
							     &cmnd->rw, &bv);

			if (!rc)
				return BLK_STS_OK;
			if (rc != -EAGAIN)
				return BLK_STS_RESOURCE;
		}
	}

	iod->dma_len = 0;
	iod->sg = mempool_alloc(anv->iod_mempool, GFP_ATOMIC);
	if (!iod->sg)
		return BLK_STS_RESOURCE;
	sg_init_table(iod->sg, blk_rq_nr_phys_segments(req));
	iod->nents = blk_rq_map_sg(req, iod->sg);
	if (!iod->nents)
		goto out_free_sg;

	nr_mapped = dma_map_sg_attrs(anv->dev, iod->sg, iod->nents,
				     rq_dma_dir(req), DMA_ATTR_NO_WARN);
	if (!nr_mapped)
		goto out_free_sg;

	ret = apple_nvme_setup_prps(anv, req, &cmnd->rw);
	if (ret != BLK_STS_OK)
		goto out_unmap_sg;
	return BLK_STS_OK;

out_unmap_sg:
	dma_unmap_sg(anv->dev, iod->sg, iod->nents, rq_dma_dir(req));
out_free_sg:
	mempool_free(iod->sg, anv->iod_mempool);
	return ret;
}

static __always_inline void apple_nvme_unmap_rq(struct request *req)
{
	struct apple_nvme_iod *iod = blk_mq_rq_to_pdu(req);
	struct apple_nvme *anv = queue_to_apple_nvme(iod->q);
	struct apple_nvmmu_tcb *tcb;
	u32 tag;

	if (blk_rq_nr_phys_segments(req))
		apple_nvme_unmap_data(anv, req);
	if (likely(!iod->tcb_aes))
		return;

	tag = nvme_tag_from_cid(iod->cmd.common.command_id);
	tcb = &iod->q->tcbs[tag];
	memzero_explicit(tcb->aes_iv, sizeof(tcb->aes_iv));
	memzero_explicit(tcb->_aes_unk, sizeof(tcb->_aes_unk));
	tcb->dma_flags &= ~APPLE_ANS_TCB_AES;
	iod->tcb_aes = false;
}

static void apple_nvme_complete_rq(struct request *req)
{
	struct apple_nvme_iod *iod = blk_mq_rq_to_pdu(req);
	struct apple_nvme *anv = queue_to_apple_nvme(iod->q);

	/*
	 * Not reached: the CQ handler, the cancels and the timeout handler
	 * leave a request no stop has fenced in flight. Keep its buffers.
	 */
	if (WARN_ON_ONCE(apple_nvme_tcb_stale_held(anv, iod)))
		return;
	apple_nvme_unmap_rq(req);
	nvme_complete_rq(req);
}

static void apple_nvme_complete_batch(struct io_comp_batch *iob)
{
	nvme_complete_batch(iob, apple_nvme_unmap_rq);
}

static void apple_nvme_complete_direct(struct rq_list *list)
{
	struct request *req;

	while ((req = rq_list_pop(list)) != NULL)
		apple_nvme_complete_rq(req);
}

static void apple_nvme_finish_completions(struct io_comp_batch *iob,
					  struct rq_list *direct)
{
	if (!rq_list_empty(&iob->req_list))
		apple_nvme_complete_batch(iob);
	apple_nvme_complete_direct(direct);
}

static inline bool apple_nvme_cqe_pending(struct apple_nvme_queue *q)
{
	u32 state = READ_ONCE(q->cq_state);
	struct nvme_completion *hcqe = &q->cqes[apple_nvme_cq_head(state)];

	return (le16_to_cpu(READ_ONCE(hcqe->status)) & 1) ==
	       apple_nvme_cq_phase(state);
}

static inline struct blk_mq_tags *
apple_nvme_queue_tagset(struct apple_nvme *anv, struct apple_nvme_queue *q)
{
	if (q->is_adminq)
		return anv->admin_tagset.tags[0];
	else
		return anv->tagset.tags[0];
}

static inline bool apple_nvme_try_complete_req(struct request *req,
					       __le16 status,
					       union nvme_result result,
					       bool from_poll)
{
	if (!from_poll)
		return nvme_try_complete_req(req, status, result);

	return nvme_try_complete_req_local(req, status, result);
}

static inline void apple_nvme_handle_cqe(struct apple_nvme_queue *q,
					 struct io_comp_batch *iob,
					 struct rq_list *direct, u16 idx,
					 bool from_poll)
{
	struct apple_nvme *anv = queue_to_apple_nvme(q);
	struct nvme_completion *cqe = &q->cqes[idx];
	__u16 command_id = READ_ONCE(cqe->command_id);
	struct apple_nvme_iod *iod;
	bool inval_failed = false;
	struct request *req;

	if (anv->hw->has_lsq_nvmmu)
		inval_failed = apple_nvmmu_inval(q, command_id);

	req = nvme_find_rq(apple_nvme_queue_tagset(anv, q), command_id);
	if (unlikely(!req)) {
		dev_warn(anv->dev, "invalid id %d completed", command_id);
		return;
	}

	apple_nvme_account_irq_done(anv, req);

	iod = blk_mq_rq_to_pdu(req);
	/* Another completion for a request already held changes nothing. */
	if (unlikely(iod->tcb_stale))
		return;
	if (unlikely(inval_failed)) {
		/*
		 * The TCB may still authorize DMA to this request's buffers:
		 * leave the request in flight, with its mappings and tag, and
		 * let the timeout handler stop and reset the controller now.
		 * The request is released only after that stop completes.
		 */
		dev_err_ratelimited(anv->dev,
				    "NVMMU TCB invalidation failed for tag %d; holding it until the controller stops\n",
				    req->tag);
		iod->tcb_stale = true;
		iod->tcb_stale_stops = atomic_read(&anv->stops);
		blk_abort_request(req);
		return;
	}

	if (!apple_nvme_try_complete_req(req, cqe->status, cqe->result,
					 from_poll) &&
	    !blk_mq_add_to_batch(req, iob,
				 nvme_req(req)->status != NVME_SC_SUCCESS,
				 apple_nvme_complete_batch))
		rq_list_add_tail(direct, req);
}

static inline void apple_nvme_update_cq_head(struct apple_nvme_queue *q)
{
	u32 state = q->cq_state;
	u32 head = apple_nvme_cq_head(state) + 1;
	u8 phase = apple_nvme_cq_phase(state);

	if (head == apple_nvme_queue_depth(q)) {
		head = 0;
		phase ^= 1;
	}
	WRITE_ONCE(q->cq_state, apple_nvme_cq_state(head, phase));
}

static bool apple_nvme_poll_cq(struct apple_nvme_queue *q,
			       struct io_comp_batch *iob,
			       struct rq_list *direct, bool from_poll)
{
	bool found = false;

	while (apple_nvme_cqe_pending(q)) {
		found = true;

		/*
		 * load-load control dependency between phase and the rest of
		 * the cqe requires a full read memory barrier
		 */
		dma_rmb();
		apple_nvme_handle_cqe(q, iob, direct,
				      apple_nvme_cq_head(q->cq_state),
				      from_poll);
		apple_nvme_update_cq_head(q);
	}

	if (found)
		writel(apple_nvme_cq_head(q->cq_state), q->cq_db);

	return found;
}

static bool apple_nvme_drain_cq(struct apple_nvme_queue *q, bool force,
				struct io_comp_batch *iob,
				struct rq_list *direct, bool from_poll)
{
	if (!apple_nvme_queue_enabled(q) && !force)
		return false;

	return apple_nvme_poll_cq(q, iob, direct, from_poll);
}

static inline void apple_nvme_mark_polled_cqes(struct apple_nvme *anv)
{
	/*
	 * Publish irq_inflight updates from reaped completions before
	 * signaling polled_cqes to a lockless waiter.
	 */
	smp_store_release(&anv->polled_cqes, true);
}

static inline bool apple_nvme_polled_cqes_pending(struct apple_nvme *anv)
{
	/* Pair with apple_nvme_mark_polled_cqes(). */
	return smp_load_acquire(&anv->polled_cqes);
}

static bool apple_nvme_handle_cq(struct apple_nvme_queue *q, bool force)
{
	struct apple_nvme *anv = queue_to_apple_nvme(q);
	DEFINE_IO_COMP_BATCH(iob);
	struct rq_list direct = {};
	unsigned long flags;
	bool found;

	spin_lock_irqsave(&anv->lock, flags);
	found = apple_nvme_drain_cq(q, force, &iob, &direct, false);
	/* Let a completion interrupt waiting for these entries claim them. */
	if (found && !force)
		apple_nvme_mark_polled_cqes(anv);
	spin_unlock_irqrestore(&anv->lock, flags);

	apple_nvme_finish_completions(&iob, &direct);
	return found;
}

static bool apple_nvme_handle_queues(struct apple_nvme *anv,
				     struct io_comp_batch *iob,
				     struct rq_list *direct)
{
	bool found = apple_nvme_drain_cq(&anv->ioq, false, iob, direct, false);

	found |= apple_nvme_drain_cq(&anv->adminq, false, iob, direct, false);
	return found;
}

/*
 * ANS raises one completion interrupt per posted entry, and the interrupt can
 * reach the CPU before the entry is visible in the completion queue. On T6040
 * the entry showed up 2-16 us after an interrupt that found both queues
 * empty. No second interrupt follows, so returning at that point leaves the
 * command waiting for the I/O timeout. Give a late entry time to land.
 */
#define APPLE_NVME_LATE_CQE_US	100

static inline ktime_t apple_nvme_late_cqe_now(struct apple_nvme *anv)
{
#if IS_ENABLED(CONFIG_NVME_APPLE_KUNIT_TEST)
	if (anv->late_cqe_ops && anv->late_cqe_ops->now)
		return anv->late_cqe_ops->now(anv);
#endif
	return ktime_get();
}

static inline void apple_nvme_late_cqe_delay(struct apple_nvme *anv)
{
#if IS_ENABLED(CONFIG_NVME_APPLE_KUNIT_TEST)
	if (anv->late_cqe_ops) {
		anv->late_cqe_ops->wait_iters++;
		if (anv->late_cqe_ops->delay) {
			anv->late_cqe_ops->delay(anv);
			return;
		}
	}
#endif
	udelay(1);
}

static inline void apple_nvme_late_cqe_before_relock(struct apple_nvme *anv)
{
#if IS_ENABLED(CONFIG_NVME_APPLE_KUNIT_TEST)
	if (anv->late_cqe_ops) {
		anv->late_cqe_ops->lock_roundtrips++;
		if (anv->late_cqe_ops->before_relock)
			anv->late_cqe_ops->before_relock(anv);
	}
#endif
}

static bool apple_nvme_wait_late_cqe(struct apple_nvme *anv,
				     struct io_comp_batch *iob,
				     struct rq_list *direct)
	__must_hold(&anv->lock)
{
	bool claimed = false;
	ktime_t end;

	lockdep_assert_held(&anv->lock);
	if (apple_nvme_m5_fenced(anv) ||
	    (!apple_nvme_queue_enabled(&anv->ioq) &&
	     !apple_nvme_queue_enabled(&anv->adminq)))
		return false;

	end = ktime_add_us(apple_nvme_late_cqe_now(anv), APPLE_NVME_LATE_CQE_US);
	do {
		/*
		 * Nothing has been reaped yet, so drop anv->lock once and
		 * peek locklessly while the late entry lands. Interrupts stay
		 * disabled. Only re-acquire anv->lock when a completion
		 * appears, the controller or queues stop, a poller drains the
		 * remaining in-flight IRQ work, or the deadline expires.
		 */
		spin_unlock(&anv->lock);
		do {
			bool ioq_en, adminq_en;

			apple_nvme_late_cqe_delay(anv);

			if (apple_nvme_m5_fenced(anv))
				break;

			ioq_en = apple_nvme_queue_enabled(&anv->ioq);
			adminq_en = apple_nvme_queue_enabled(&anv->adminq);
			if (!ioq_en && !adminq_en)
				break;

			if ((ioq_en && apple_nvme_cqe_pending(&anv->ioq)) ||
			    (adminq_en && apple_nvme_cqe_pending(&anv->adminq)))
				break;

			if ((claimed || apple_nvme_polled_cqes_pending(anv)) &&
			    !READ_ONCE(anv->irq_inflight))
				break;
		} while (ktime_before(apple_nvme_late_cqe_now(anv), end));
		apple_nvme_late_cqe_before_relock(anv);
		spin_lock(&anv->lock);

		if (apple_nvme_m5_fenced(anv) ||
		    (!apple_nvme_queue_enabled(&anv->ioq) &&
		     !apple_nvme_queue_enabled(&anv->adminq))) {
			if (READ_ONCE(anv->polled_cqes)) {
				WRITE_ONCE(anv->polled_cqes, false);
				claimed = true;
			}
			return claimed;
		}
		if (apple_nvme_handle_queues(anv, iob, direct))
			return true;
		/*
		 * A poller or a timeout reap may have taken an entry this
		 * interrupt was raised for. Claim the interrupt, but keep
		 * waiting while an interrupt-driven or admin command is in
		 * flight: its entry may be the one still landing.
		 */
		if (READ_ONCE(anv->polled_cqes)) {
			WRITE_ONCE(anv->polled_cqes, false);
			claimed = true;
		}
		if (claimed && !anv->irq_inflight)
			return true;
	} while (ktime_before(apple_nvme_late_cqe_now(anv), end));

	return claimed;
}

static enum hrtimer_restart apple_nvme_late_cqe_timer(struct hrtimer *timer)
{
	struct apple_nvme *anv = container_of(timer, struct apple_nvme,
					      late_cqe_timer);
	DEFINE_IO_COMP_BATCH(iob);
	struct rq_list direct = {};
	unsigned long flags;
	bool found = false;

	if (apple_nvme_m5_fenced(anv) || READ_ONCE(anv->detached))
		return HRTIMER_NORESTART;

	spin_lock_irqsave(&anv->lock, flags);
	if (!apple_nvme_m5_retained(anv) && !READ_ONCE(anv->detached) &&
	    !apple_nvme_m5_fenced(anv)) {
		found = apple_nvme_handle_queues(anv, &iob, &direct);
		if (found)
			apple_nvme_mark_polled_cqes(anv);
	}
	spin_unlock_irqrestore(&anv->lock, flags);

	if (found)
		apple_nvme_finish_completions(&iob, &direct);
	return HRTIMER_NORESTART;
}

static void apple_nvme_arm_late_cqe_timer(struct apple_nvme *anv)
{
	ktime_t delay = ns_to_ktime(APPLE_NVME_LATE_CQE_US * NSEC_PER_USEC);

#if IS_ENABLED(CONFIG_NVME_APPLE_KUNIT_TEST)
	if (anv->late_cqe_ops && anv->late_cqe_ops->arm_timer) {
		anv->late_cqe_ops->arm_timer(anv, delay);
		return;
	}
#endif
	hrtimer_start(&anv->late_cqe_timer, delay, HRTIMER_MODE_REL);
}

static irqreturn_t apple_nvme_irq(int irq, void *data)
{
	struct apple_nvme *anv = data;
	DEFINE_IO_COMP_BATCH(iob);
	struct rq_list direct = {};
	unsigned long flags;
	bool handled, polled;

	if (apple_nvme_m5_fenced(anv))
		return IRQ_NONE;
	spin_lock_irqsave(&anv->lock, flags);
	handled = apple_nvme_handle_queues(anv, &iob, &direct);
	polled = READ_ONCE(anv->polled_cqes);
	WRITE_ONCE(anv->polled_cqes, false);
	/*
	 * The CQ keeps its interrupt when the queue is also polled, and a
	 * poller usually reaps the entry before this handler runs. Wait
	 * synchronously when no poller reaped entries or when an admin command
	 * is in flight. If a poller reaped entries and only non-admin I/O is
	 * in flight, claim the IRQ immediately and arm late_cqe_timer as a
	 * bounded fallback so a coalesced late I/O CQE can never stall.
	 */
	if (!handled && (!polled || anv->admin_inflight))
		handled = apple_nvme_wait_late_cqe(anv, &iob, &direct);
	if (!handled && polled) {
		if (anv->irq_inflight && apple_nvme_queue_enabled(&anv->ioq))
			apple_nvme_arm_late_cqe_timer(anv);
		handled = true;
	}
	spin_unlock_irqrestore(&anv->lock, flags);

	apple_nvme_finish_completions(&iob, &direct);
	return handled ? IRQ_HANDLED : IRQ_NONE;
}

static int apple_nvme_create_cq(struct apple_nvme *anv)
{
	struct nvme_command c = {};

	/*
	 * Note: we (ab)use the fact that the prp fields survive if no data
	 * is attached to the request.
	 */
	c.create_cq.opcode = nvme_admin_create_cq;
	c.create_cq.prp1 = cpu_to_le64(anv->ioq.cq_dma_addr);
	c.create_cq.cqid = cpu_to_le16(1);
	c.create_cq.qsize = cpu_to_le16(anv->hw->max_queue_depth - 1);
	c.create_cq.cq_flags = cpu_to_le16(NVME_QUEUE_PHYS_CONTIG | NVME_CQ_IRQ_ENABLED);
	c.create_cq.irq_vector = cpu_to_le16(0);

	return nvme_submit_sync_cmd(anv->ctrl.admin_q, &c, NULL, 0);
}

static int apple_nvme_remove_cq(struct apple_nvme *anv)
{
	struct nvme_command c = {};

	c.delete_queue.opcode = nvme_admin_delete_cq;
	c.delete_queue.qid = cpu_to_le16(1);

	return nvme_submit_sync_cmd(anv->ctrl.admin_q, &c, NULL, 0);
}

static int apple_nvme_create_sq(struct apple_nvme *anv)
{
	struct nvme_command c = {};

	/*
	 * Note: we (ab)use the fact that the prp fields survive if no data
	 * is attached to the request.
	 */
	c.create_sq.opcode = nvme_admin_create_sq;
	c.create_sq.prp1 = cpu_to_le64(anv->ioq.sq_dma_addr);
	c.create_sq.sqid = cpu_to_le16(1);
	c.create_sq.qsize = cpu_to_le16(anv->hw->max_queue_depth - 1);
	c.create_sq.sq_flags = cpu_to_le16(NVME_QUEUE_PHYS_CONTIG);
	c.create_sq.cqid = cpu_to_le16(1);

	return nvme_submit_sync_cmd(anv->ctrl.admin_q, &c, NULL, 0);
}

static int apple_nvme_remove_sq(struct apple_nvme *anv)
{
	struct nvme_command c = {};

	c.delete_queue.opcode = nvme_admin_delete_sq;
	c.delete_queue.qid = cpu_to_le16(1);

	return nvme_submit_sync_cmd(anv->ctrl.admin_q, &c, NULL, 0);
}

static bool apple_nvme_delayed_flush(struct apple_nvme *anv, struct nvme_ns *ns,
				     struct request *req)
{
	/*
	 * A flush completion is a persistence boundary for the filesystem.
	 * Post-M4 internal-root storage must submit it to the controller and
	 * wait for its completion, even when the legacy grace period is set.
	 */
	if (anv->hw->needs_ioq_registers ||
	    !anv->flush_interval || req_op(req) != REQ_OP_FLUSH)
		return false;
	if (delayed_work_pending(&anv->flush_dwork))
		return true;
	if (time_before(jiffies, anv->last_flush + anv->flush_interval)) {
		kblockd_mod_delayed_work_on(WORK_CPU_UNBOUND, &anv->flush_dwork,
						anv->flush_interval);
		if (WARN_ON_ONCE(anv->flush_ns && anv->flush_ns != ns))
			goto out;
		anv->flush_ns = ns;
		return true;
	}
out:
	anv->last_flush = jiffies;
	return false;
}

/*
 * Sets up the command of req, maps its data and starts it. The caller issues
 * it with apple_nvme_submit_cmd(), or apple_nvme_fill_tcb() and
 * apple_nvme_ring_locked(), unless apple_nvme_delayed_flush() completes it.
 */
static blk_status_t apple_nvme_prep_rq(struct apple_nvme *anv,
				       struct request *req)
{
	struct apple_nvme_iod *iod = blk_mq_rq_to_pdu(req);
	struct nvme_command *cmnd = &iod->cmd;
	blk_status_t ret;

	iod->npages = -1;
	iod->nents = 0;
	iod->irq_counted = false;
	iod->admin_counted = false;
	iod->tcb_aes = false;
	iod->tcb_stale = false;

	ret = nvme_setup_cmd(req->q->queuedata, req);
	if (ret)
		return ret;
	if (unlikely(req->crypt_ctx)) {
		const struct blk_crypto_key *key = req->crypt_ctx->bc_key;

		if (WARN_ON_ONCE(key->size != APPLE_NVME_CRYPTO_KEY_SIZE ||
				 key->crypto_cfg.crypto_mode !=
					 BLK_ENCRYPTION_MODE_AES_256_XTS ||
				 key->crypto_cfg.key_type !=
					 BLK_CRYPTO_KEY_TYPE_HW_WRAPPED ||
				 key->crypto_cfg.data_unit_size !=
					 APPLE_NVME_CRYPTO_DATA_UNIT_SIZE)) {
			ret = BLK_STS_NOTSUPP;
			goto out_free_cmd;
		}
	}

	if (blk_rq_nr_phys_segments(req)) {
		ret = apple_nvme_map_data(anv, req, cmnd);
		if (ret)
			goto out_free_cmd;
	}

	if (anv->hw->m5_sleep)
		atomic64_inc(&anv->m5.submissions);
	nvme_start_request(req);
	return BLK_STS_OK;

out_free_cmd:
	nvme_cleanup_cmd(req);
	return ret;
}

static blk_status_t apple_nvme_queue_rq(struct blk_mq_hw_ctx *hctx,
					const struct blk_mq_queue_data *bd)
{
	struct nvme_ns *ns = hctx->queue->queuedata;
	struct apple_nvme_queue *q = hctx->driver_data;
	struct apple_nvme *anv = queue_to_apple_nvme(q);
	struct request *req = bd->rq;
	blk_status_t ret;

	/* nvme_start_ctrl() may unquiesce internally. Only the PM owner may
	 * publish I/O after the complete rebuild, and terminal admin is fenced.
	 */
	if (apple_nvme_m5_fenced(anv))
		return BLK_STS_IOERR;
	if (!q->is_adminq && READ_ONCE(anv->m5.rebuild_active))
		return BLK_STS_RESOURCE;

	/*
	 * We should not need to do this, but we're still using this to
	 * ensure we can drain requests on a dying queue.
	 */
	if (unlikely(!apple_nvme_queue_enabled(q)))
		return BLK_STS_IOERR;

	if (!nvme_check_ready(&anv->ctrl, req, true))
		return nvme_fail_nonready_command(&anv->ctrl, req);

	ret = apple_nvme_prep_rq(anv, req);
	if (ret)
		return ret;

	if (apple_nvme_delayed_flush(anv, ns, req)) {
		blk_mq_complete_request(req);
		return BLK_STS_OK;
	}

	apple_nvme_submit_cmd(q, req);
	return BLK_STS_OK;
}

/*
 * Each command still gets its own doorbell write; a batch only takes
 * anv->lock once for all of them.
 */
static void apple_nvme_submit_cmds(struct apple_nvme_queue *q,
				   struct rq_list *rqlist)
{
	struct apple_nvme *anv = queue_to_apple_nvme(q);
	struct request *req;

	if (rq_list_empty(rqlist))
		return;

	spin_lock_irq(&anv->lock);
	while ((req = rq_list_pop(rqlist)))
		apple_nvme_ring_locked(q, req);
	spin_unlock_irq(&anv->lock);
}

/*
 * Returns false for a request that apple_nvme_queue_rq() has to handle on its
 * own: it fails or defers it, as it would without a batch.
 */
static bool apple_nvme_prep_rq_batch(struct apple_nvme_queue *q,
				     struct request *req)
{
	struct apple_nvme *anv = queue_to_apple_nvme(q);

	if (apple_nvme_m5_fenced(anv) ||
	    (!q->is_adminq && READ_ONCE(anv->m5.rebuild_active)))
		return false;
	if (unlikely(!apple_nvme_queue_enabled(q)))
		return false;
	if (!nvme_check_ready(&anv->ctrl, req, true))
		return false;

	return apple_nvme_prep_rq(anv, req) == BLK_STS_OK;
}

static void apple_nvme_queue_rqs(struct rq_list *rqlist)
{
	struct rq_list submit_list = { };
	struct rq_list requeue_list = { };
	struct apple_nvme_queue *q = NULL;
	struct request *req;

	while ((req = rq_list_pop(rqlist))) {
		struct apple_nvme *anv;

		if (q && q != req->mq_hctx->driver_data)
			apple_nvme_submit_cmds(q, &submit_list);
		q = req->mq_hctx->driver_data;
		anv = queue_to_apple_nvme(q);

		if (!apple_nvme_prep_rq_batch(q, req)) {
			rq_list_add_tail(&requeue_list, req);
			continue;
		}
		if (apple_nvme_delayed_flush(anv, req->q->queuedata, req)) {
			blk_mq_complete_request(req);
			continue;
		}
		if (anv->hw->has_lsq_nvmmu)
			apple_nvme_fill_tcb(q, req);
		rq_list_add_tail(&submit_list, req);
	}

	if (q)
		apple_nvme_submit_cmds(q, &submit_list);
	*rqlist = requeue_list;
}

static int apple_nvme_init_hctx(struct blk_mq_hw_ctx *hctx, void *data,
				unsigned int hctx_idx)
{
	hctx->driver_data = data;
	return 0;
}

static int apple_nvme_init_request(struct blk_mq_tag_set *set,
				   struct request *req, unsigned int hctx_idx,
				   int numa_node)
{
	struct apple_nvme_queue *q = set->driver_data;
	struct apple_nvme *anv = queue_to_apple_nvme(q);
	struct apple_nvme_iod *iod = blk_mq_rq_to_pdu(req);
	struct nvme_request *nreq = nvme_req(req);

	iod->q = q;
	nreq->ctrl = &anv->ctrl;
	nreq->cmd = &iod->cmd;

	return 0;
}

/*
 * The end of a disable: the last chance to complete requests, then the
 * cancel. A stop is counted only after the last poll, so that a TCB that
 * fails to invalidate in it is fenced by this stop: the controller has
 * already stopped. Without a stop, such a request stays in flight.
 */
static void apple_nvme_reap_and_cancel(struct apple_nvme *anv, bool stopped)
{
	apple_nvme_handle_cq(&anv->ioq, true);
	apple_nvme_handle_cq(&anv->adminq, true);
	if (stopped)
		apple_nvme_count_stop(anv);
	apple_nvme_cancel_tagsets(anv);
}

/*
 * Pre-M4: ANS is held in reset and can no longer DMA. That is the stop for
 * the requests a disable left in flight because it could not stop the
 * controller; the NVMMU is programmed afresh when ANS comes back.
 */
static void apple_nvme_reset_fenced(struct apple_nvme *anv)
{
	apple_nvme_count_stop(anv);
	apple_nvme_cancel_tagsets(anv);
}

static void apple_nvme_disable_legacy(struct apple_nvme *anv, bool shutdown)
{
	enum nvme_ctrl_state state = nvme_ctrl_state(&anv->ctrl);
	u32 csts = readl(anv->mmio_nvme + NVME_REG_CSTS);
	bool dead = false, freeze = false, stopped = false;
	unsigned long flags;

	if (apple_rtkit_is_crashed(anv->rtk))
		dead = true;
	if (!(csts & NVME_CSTS_RDY))
		dead = true;
	if (csts & NVME_CSTS_CFS)
		dead = true;

	if (state == NVME_CTRL_LIVE ||
	    state == NVME_CTRL_RESETTING) {
		freeze = true;
		nvme_start_freeze(&anv->ctrl);
	}

	/*
	 * Give the controller a chance to complete all entered requests if
	 * doing a safe shutdown.
	 */
	if (!dead && shutdown && freeze)
		nvme_wait_freeze_timeout(&anv->ctrl);

	nvme_quiesce_io_queues(&anv->ctrl);

	if (!dead) {
		if (apple_nvme_queue_enabled(&anv->ioq)) {
			apple_nvme_remove_sq(anv);
			apple_nvme_remove_cq(anv);
		}

		/*
		 * Always disable the NVMe controller after shutdown.
		 * We need to do this to bring it back up later anyway, and we
		 * can't do it while the firmware is not running (e.g. in the
		 * resume reset path before RTKit is initialized), so for Apple
		 * controllers it makes sense to unconditionally do it here.
		 * Additionally, this sequence of events is reliable, while
		 * others (like disabling after bringing back the firmware on
		 * resume) seem to run into trouble under some circumstances.
		 *
		 * Both U-Boot and m1n1 also use this convention (i.e. an ANS
		 * NVMe controller is handed off with firmware shut down, in an
		 * NVMe disabled state, after a clean shutdown).
		 */
		if (shutdown)
			nvme_disable_ctrl(&anv->ctrl, shutdown);
		stopped = !nvme_disable_ctrl(&anv->ctrl, false);
	}

	apple_nvme_disable_queue(&anv->ioq);
	apple_nvme_disable_queue(&anv->adminq);
	mb(); /* ensure that nvme_queue_rq() sees that enabled is cleared */
	nvme_quiesce_admin_queue(&anv->ctrl);

	apple_nvme_reap_and_cancel(anv, stopped);

	spin_lock_irqsave(&anv->lock, flags);
	WRITE_ONCE(anv->irq_inflight, 0);
	WRITE_ONCE(anv->admin_inflight, 0);
	WRITE_ONCE(anv->polled_cqes, false);
	spin_unlock_irqrestore(&anv->lock, flags);
	hrtimer_cancel(&anv->late_cqe_timer);

	/*
	 * The driver will not be starting up queues again if shutting down so
	 * must flush all entered requests to their failed completion to avoid
	 * deadlocking blk-mq hot-cpu notifier.
	 */
	if (shutdown) {
		nvme_unquiesce_io_queues(&anv->ctrl);
		nvme_unquiesce_admin_queue(&anv->ctrl);
	}
}

static void apple_nvme_quarantine(struct apple_nvme *anv, int error)
{
	int i;

	/* Called under disable_lock after both dispatch queues are quiesced. */
	WRITE_ONCE(anv->quarantined, true);
	/*
	 * The retained requests keep blk-mq timeouts and completions pointing
	 * into this module until reboot.
	 */
	if (!anv->m5.rebuild_pinned)
		__module_get(THIS_MODULE);
	apple_nvme_set_reset_ready(anv, false);
	disable_irq(anv->irq);
	hrtimer_cancel(&anv->late_cqe_timer);
	if (anv->pd_count > 1 && !anv->m5.rebuild_pinned) {
		for (i = 0; i < anv->pd_count; i++)
			pm_runtime_get_noresume(anv->pd_dev[i]);
	}
	mutex_lock(&apple_nvme_quarantine_lock);
	if (list_empty(&anv->quarantine_node))
		list_add_tail(&anv->quarantine_node, &apple_nvme_quarantines);
	mutex_unlock(&apple_nvme_quarantine_lock);
	nvme_change_ctrl_state(&anv->ctrl, NVME_CTRL_DELETING);
	nvme_mark_namespaces_dead(&anv->ctrl);
	dev_crit(anv->dev,
		 "controller did not stop (%d); retaining DMA and requests until platform reset\n",
		 error);
}

/*
 * Pre-M4 has requests in flight that no stop has fenced, and none is coming:
 * waiting for them would hang a reset or removal. Keep them and the
 * controller, as a post-M4 controller that did not stop is kept.
 */
static void apple_nvme_quarantine_legacy(struct apple_nvme *anv)
{
	guard(mutex)(&anv->disable_lock);
	if (apple_nvme_m5_retained(anv))
		return;
	nvme_quiesce_io_queues(&anv->ctrl);
	nvme_quiesce_admin_queue(&anv->ctrl);
	apple_nvme_disable_queue(&anv->ioq);
	apple_nvme_disable_queue(&anv->adminq);
	apple_nvme_quarantine(anv, -EIO);
}

static int apple_nvme_disable_locked(struct apple_nvme *anv, bool shutdown)
{
	enum nvme_ctrl_state state;
	unsigned long flags;
	int ret;

	lockdep_assert_held(&anv->disable_lock);
	if (apple_nvme_m5_retained(anv) || apple_nvme_m5_fenced(anv))
		return -EIO;

	state = nvme_ctrl_state(&anv->ctrl);
	if ((state == NVME_CTRL_LIVE || state == NVME_CTRL_RESETTING) &&
	    !test_bit(NVME_CTRL_FROZEN, &anv->ctrl.flags))
		nvme_start_freeze(&anv->ctrl);
	if (shutdown && test_bit(NVME_CTRL_FROZEN, &anv->ctrl.flags) &&
	    !apple_rtkit_is_crashed(anv->rtk))
		nvme_wait_freeze_timeout(&anv->ctrl);

	/* Quiescing dispatch does not stop already submitted DMA. */
	nvme_quiesce_io_queues(&anv->ctrl);
	nvme_quiesce_admin_queue(&anv->ctrl);
	apple_nvme_disable_queue(&anv->ioq);
	apple_nvme_disable_queue(&anv->adminq);

	/*
	 * CFS and firmware crashes are not DMA fences. Post-M4 does not use
	 * Delete SQ/CQ, SHN or RTKit sleep; only a completed CC.EN clear makes
	 * the queue and request mappings eligible for release.
	 *
	 * The final system shutdown is the exception for SHN: without it the
	 * controller counts every Linux shutdown as unsafe (SMART
	 * unsafe_shutdowns) and recovers on the next start, which slows the
	 * loader and the first seconds of I/O. Where the firmware handles it,
	 * removal sends it too. A failed SHN changes nothing: the CC.EN clear
	 * below still runs.
	 */
	if ((READ_ONCE(anv->final_shutdown) ||
	     (shutdown && anv->hw->shutdown_notify && READ_ONCE(anv->removing))) &&
	    !apple_rtkit_is_crashed(anv->rtk)) {
		ret = nvme_disable_ctrl(&anv->ctrl, true);
		if (ret)
			dev_warn(anv->dev, "shutdown notification failed: %d\n", ret);
	}
	ret = nvme_disable_ctrl(&anv->ctrl, false);
	if (ret) {
		apple_nvme_quarantine(anv, ret);
		return ret;
	}
	/*
	 * If a refused M5 sleep issued CC.SHN through the separate NVMMU window,
	 * verify the disable cleared that aperture too (or clear it explicitly if
	 * the windows do not alias) before reprogramming queues. Bound any poll
	 * to the rebuild owner's remaining deadline and honor owner fence abort.
	 */
	if (anv->m5.shn_issued) {
		if (READ_ONCE(anv->m5.rebuild_aborted) || apple_nvme_m5_retained(anv))
			return -EIO;
		if (anv->mmio_nvmmu != anv->mmio_nvme) {
			u32 cc = readl(anv->mmio_nvmmu + NVME_REG_CC);
			u32 csts = readl(anv->mmio_nvmmu + NVME_REG_CSTS);

			if ((cc & (NVME_CC_ENABLE | NVME_CC_SHN_MASK)) ||
			    (csts & (NVME_CSTS_RDY | NVME_CSTS_SHST_MASK))) {
				u64 timeout_us = APPLE_ANS_BOOT_TIMEOUT;

				if (READ_ONCE(anv->m5.rebuild_active)) {
					s64 left_us = ktime_us_delta(
						READ_ONCE(anv->m5.rebuild_deadline),
						ktime_get());
					if (left_us <= 0)
						return -ETIMEDOUT;
					timeout_us = (u64)left_us;
				}
				writel(cc & ~(NVME_CC_ENABLE | NVME_CC_SHN_MASK),
				       anv->mmio_nvmmu + NVME_REG_CC);
				ret = readl_poll_timeout(anv->mmio_nvmmu + NVME_REG_CSTS, csts,
					!(csts & (NVME_CSTS_RDY | NVME_CSTS_SHST_MASK)) ||
					READ_ONCE(anv->m5.rebuild_aborted) ||
					apple_nvme_m5_retained(anv),
					USEC_PER_MSEC, timeout_us);
				if (READ_ONCE(anv->m5.rebuild_aborted) ||
				    apple_nvme_m5_retained(anv))
					return -EIO;
				cc = readl(anv->mmio_nvmmu + NVME_REG_CC);
				if (ret || (cc & (NVME_CC_ENABLE | NVME_CC_SHN_MASK))) {
					dev_err(anv->dev,
						"NVMMU shutdown did not clear on reset: %d, CC %#x CSTS %#x\n",
						ret, cc, csts);
					apple_nvme_quarantine(anv, ret ?: -EIO);
					return ret ?: -EIO;
				}
			}
		}
		anv->m5.shn_issued = false;
		anv->m5.shn_done = false;
	}
	if (READ_ONCE(anv->m5.rebuild_aborted) || apple_nvme_m5_retained(anv))
		return -EIO;

	apple_nvme_reap_and_cancel(anv, true);
	spin_lock_irqsave(&anv->lock, flags);
	WRITE_ONCE(anv->irq_inflight, 0);
	WRITE_ONCE(anv->admin_inflight, 0);
	WRITE_ONCE(anv->polled_cqes, false);
	spin_unlock_irqrestore(&anv->lock, flags);
	hrtimer_cancel(&anv->late_cqe_timer);
	if (shutdown) {
		nvme_unquiesce_io_queues(&anv->ctrl);
		nvme_unquiesce_admin_queue(&anv->ctrl);
	}
	return 0;
}

static int apple_nvme_disable(struct apple_nvme *anv, bool shutdown)
{
	if (!anv->hw->needs_ioq_registers) {
		/* A quarantined controller keeps everything, as post-M4. */
		if (apple_nvme_m5_retained(anv))
			return -EIO;
		apple_nvme_disable_legacy(anv, shutdown);
		return 0;
	}
	guard(mutex)(&anv->disable_lock);
	return apple_nvme_disable_locked(anv, shutdown);
}

/*
 * All of a sleep's stop that can be taken back. Nothing is in flight or can start, and
 * the controller and its firmware keep running for a refused sleep to come back to.
 */
static int apple_nvme_sleep_quiesce(struct apple_nvme *anv)
{
	guard(mutex)(&anv->disable_lock);
	if (apple_nvme_m5_retained(anv))
		return -EIO;

	if (!test_bit(NVME_CTRL_FROZEN, &anv->ctrl.flags))
		nvme_start_freeze(&anv->ctrl);
	if (!nvme_wait_freeze_timeout(&anv->ctrl)) {
		/* A reset cancels what's still in flight. Don't sleep on that. */
		dev_warn(anv->dev, "requests still in flight after the timeout\n");
		return -EBUSY;
	}
	nvme_quiesce_io_queues(&anv->ctrl);
	nvme_quiesce_admin_queue(&anv->ctrl);
	apple_nvme_disable_queue(&anv->ioq);
	apple_nvme_disable_queue(&anv->adminq);
	hrtimer_cancel(&anv->late_cqe_timer);

	return 0;
}

static void apple_nvme_recovery_work(struct work_struct *work)
{
	struct apple_nvme *anv = container_of(work, struct apple_nvme, recovery_work);
	bool restart = anv->recover_to_live;
	int ret;

	/*
	 * The timeout callback must return before cancellation waits for the
	 * block layer's reference to that request. This worker owns the stop.
	 */
	if (apple_nvme_m5_retained(anv) || READ_ONCE(anv->removing) ||
	    apple_nvme_m5_fenced(anv))
		goto done;
	mutex_lock(&anv->disable_lock);
	ret = apple_nvme_disable_locked(anv, false);
	/*
	 * Without restart, this stop aborts an initialization, and no reset
	 * follows. The requests it cancelled have been requeued; let them
	 * reach the stopped queues and fail, so that reset_work does not wait
	 * for them forever.
	 */
	if (!ret && !restart) {
		nvme_unquiesce_io_queues(&anv->ctrl);
		nvme_unquiesce_admin_queue(&anv->ctrl);
	}
	mutex_unlock(&anv->disable_lock);
	if (ret)
		goto done;
	clear_bit(APPLE_NVME_RECOVERY_PENDING, &anv->recovery_flags);
	if (restart && !READ_ONCE(anv->removing) && !READ_ONCE(anv->suspended))
		nvme_try_sched_reset(&anv->ctrl);
	return;
done:
	clear_bit(APPLE_NVME_RECOVERY_PENDING, &anv->recovery_flags);
}

static enum blk_eh_timer_return apple_nvme_timeout(struct request *req)
{
	struct apple_nvme_iod *iod = blk_mq_rq_to_pdu(req);
	struct apple_nvme_queue *q = iod->q;
	struct apple_nvme *anv = queue_to_apple_nvme(q);
	u32 cq_state = READ_ONCE(q->cq_state);
	struct nvme_completion *cqe = &q->cqes[apple_nvme_cq_head(cq_state)];
	enum nvme_ctrl_state state = nvme_ctrl_state(&anv->ctrl);
	u32 cc, csts;

	if (blk_mq_request_completed(req))
		return BLK_EH_DONE;
	if (apple_nvme_m5_retained(anv) || apple_nvme_m5_fenced(anv))
		return BLK_EH_RESET_TIMER;
	cc = readl(anv->mmio_nvme + NVME_REG_CC);
	csts = readl(anv->mmio_nvme + NVME_REG_CSTS);

	/*
	 * The first Identify runs while the controller is CONNECTING.  Poll the
	 * completion queue before applying the non-live fast-fail rule so a lost
	 * interrupt cannot turn a completed initialization command into a reset.
	 */
	if (!apple_rtkit_is_crashed(anv->rtk) && !(csts & NVME_CSTS_CFS)) {
		apple_nvme_handle_cq(q, false);
		if (blk_mq_request_completed(req)) {
			dev_warn(anv->dev,
				 "I/O %d(aq:%d) timeout in state %d: completion polled\n",
				 req->tag, q->is_adminq, state);
			return BLK_EH_DONE;
		}
	}

	if (anv->hw->needs_ioq_registers) {
		/*
		 * remove() drains the namespaces through the live controller and
		 * stops it afterwards. A request that times out meanwhile stops
		 * the controller here, as pci.c does for a deleting controller.
		 */
		if ((state == NVME_CTRL_DELETING ||
		     state == NVME_CTRL_DELETING_NOIO) &&
		    READ_ONCE(anv->removing)) {
			nvme_req(req)->flags |= NVME_REQ_CANCELLED;
			if (apple_nvme_disable(anv, true))
				return BLK_EH_RESET_TIMER;
			return BLK_EH_DONE;
		}
		/*
		 * An existing reset/removal owns the stop of its old requests.
		 * CONNECTING is different: reset_work may be waiting for this
		 * very admin command and needs the separate recovery worker.
		 */
		if (state != NVME_CTRL_LIVE && state != NVME_CTRL_CONNECTING)
			return BLK_EH_RESET_TIMER;
		if (!READ_ONCE(anv->removing) &&
		    !test_and_set_bit(APPLE_NVME_RECOVERY_PENDING, &anv->recovery_flags)) {
			/*
			 * Reserve RESETTING before scheduling recovery. An existing
			 * initialization instead receives an abort indication; its
			 * synchronous command is cancelled only after DMA stops.
			 */
			anv->recover_to_live =
				nvme_change_ctrl_state(&anv->ctrl, NVME_CTRL_RESETTING);
			if (!anv->recover_to_live) {
				if (nvme_ctrl_state(&anv->ctrl) != NVME_CTRL_CONNECTING) {
					clear_bit(APPLE_NVME_RECOVERY_PENDING,
						  &anv->recovery_flags);
					return BLK_EH_RESET_TIMER;
				}
				WRITE_ONCE(anv->abort_reset, true);
			}
			queue_work(system_dfl_wq, &anv->recovery_work);
		}
		return BLK_EH_RESET_TIMER;
	}

	if (state != NVME_CTRL_LIVE) {
		/*
		 * From rdma.c:
		 * If we are resetting, connecting or deleting we should
		 * complete immediately because we may block controller
		 * teardown or setup sequence
		 * - ctrl disable/shutdown fabrics requests
		 * - connect requests
		 * - initialization admin requests
		 * - I/O requests that entered after unquiescing and
		 *   the controller stopped responding
		 *
		 * All other requests should be cancelled by the error
		 * recovery work, so it's fine that we fail it here.
		 */
		dev_warn(anv->dev,
			 "I/O %d(aq:%d) timeout in state %d CC=0x%08x CSTS=0x%08x CQ=%u/%u status=0x%04x cid=%u\n",
			 req->tag, q->is_adminq, state, cc, csts,
			 apple_nvme_cq_head(cq_state),
			 apple_nvme_cq_phase(cq_state),
			 le16_to_cpu(READ_ONCE(cqe->status)),
			 READ_ONCE(cqe->command_id));
		if (blk_mq_request_started(req) &&
		    !blk_mq_request_completed(req)) {
			unsigned long flags;

			/*
			 * A request with a stale TCB is released only after a
			 * stop. Try one; without it, keep the request and the
			 * controller.
			 */
			if (iod->tcb_stale && !nvme_disable_ctrl(&anv->ctrl, false))
				apple_nvme_count_stop(anv);
			if (apple_nvme_tcb_stale_held(anv, iod)) {
				apple_nvme_quarantine_legacy(anv);
				return BLK_EH_RESET_TIMER;
			}
			spin_lock_irqsave(&anv->lock, flags);
			apple_nvme_account_irq_done(anv, req);
			spin_unlock_irqrestore(&anv->lock, flags);
			nvme_req(req)->status = NVME_SC_HOST_ABORTED_CMD;
			nvme_req(req)->flags |= NVME_REQ_CANCELLED;
			blk_mq_complete_request(req);
		}
		return BLK_EH_DONE;
	}

	/*
	 * aborting commands isn't supported which leaves a full reset as our
	 * only option here
	 */
	dev_warn(anv->dev,
		 "I/O %d(aq:%d) timeout: resetting controller CC=0x%08x CSTS=0x%08x CQ=%u/%u status=0x%04x cid=%u\n",
		 req->tag, q->is_adminq, cc, csts, apple_nvme_cq_head(cq_state),
		 apple_nvme_cq_phase(cq_state),
		 le16_to_cpu(READ_ONCE(cqe->status)),
		 READ_ONCE(cqe->command_id));
	nvme_req(req)->flags |= NVME_REQ_CANCELLED;
	apple_nvme_disable(anv, false);
	nvme_reset_ctrl(&anv->ctrl);
	return BLK_EH_DONE;
}

static int apple_nvme_poll(struct blk_mq_hw_ctx *hctx,
			   struct io_comp_batch *iob)
{
	struct apple_nvme_queue *q = hctx->driver_data;
	struct apple_nvme *anv = queue_to_apple_nvme(q);
	struct rq_list direct = {};
	bool found = false;
	unsigned long flags;

	/*
	 * Peek locklessly before taking the shared controller lock so an empty
	 * poll loop does not contend with submissions or IRQ completions.
	 * apple_nvme_queue_enabled() uses acquire semantics pairing with
	 * apple_nvme_enable_queue(), and cq_state packs head and phase atomically.
	 */
	if (apple_nvme_m5_retained(anv) || READ_ONCE(anv->detached) ||
	    apple_nvme_m5_fenced(anv) || !apple_nvme_queue_enabled(q) ||
	    !apple_nvme_cqe_pending(q))
		return 0;

	spin_lock_irqsave(&anv->lock, flags);
	if (!apple_nvme_m5_retained(anv) && !READ_ONCE(anv->detached) &&
	    !apple_nvme_m5_fenced(anv)) {
		found = apple_nvme_drain_cq(q, false, iob, &direct, true);
		if (found)
			apple_nvme_mark_polled_cqes(anv);
	}
	spin_unlock_irqrestore(&anv->lock, flags);

	apple_nvme_complete_direct(&direct);
	return found;
}

/*
 * There is one I/O queue. Map a second hardware context (HCTX_TYPE_POLL) onto
 * it with shared tags so polled I/O (io_uring IOPOLL, RWF_HIPRI) works while
 * keeping tags unique across both contexts as the NVMMU requires.
 */
static void apple_nvme_map_queues(struct blk_mq_tag_set *set)
{
	set->map[HCTX_TYPE_DEFAULT].nr_queues = 1;
	set->map[HCTX_TYPE_DEFAULT].queue_offset = 0;
	blk_mq_map_queues(&set->map[HCTX_TYPE_DEFAULT]);
	if (set->nr_maps <= HCTX_TYPE_POLL)
		return;
	set->map[HCTX_TYPE_READ].nr_queues = 0;
	set->map[HCTX_TYPE_POLL].nr_queues = 1;
	set->map[HCTX_TYPE_POLL].queue_offset = 1;
	blk_mq_map_queues(&set->map[HCTX_TYPE_POLL]);
}

static const struct blk_mq_ops apple_nvme_mq_admin_ops = {
	.queue_rq = apple_nvme_queue_rq,
	.complete = apple_nvme_complete_rq,
	.init_hctx = apple_nvme_init_hctx,
	.init_request = apple_nvme_init_request,
	.timeout = apple_nvme_timeout,
};

static const struct blk_mq_ops apple_nvme_mq_ops = {
	.queue_rq = apple_nvme_queue_rq,
	.queue_rqs = apple_nvme_queue_rqs,
	.complete = apple_nvme_complete_rq,
	.init_hctx = apple_nvme_init_hctx,
	.init_request = apple_nvme_init_request,
	.timeout = apple_nvme_timeout,
	.poll = apple_nvme_poll,
	.map_queues = apple_nvme_map_queues,
};

static void apple_nvme_init_queue(struct apple_nvme_queue *q)
{
	unsigned int depth = apple_nvme_queue_depth(q);
	struct apple_nvme *anv = queue_to_apple_nvme(q);

	q->sq_tail = 0;
	WRITE_ONCE(q->cq_state, apple_nvme_cq_state(0, 1));
	if (anv->hw->has_lsq_nvmmu)
		memset(q->tcbs, 0, anv->hw->max_queue_depth
			* sizeof(struct apple_nvmmu_tcb));
	memset(q->cqes, 0, depth * sizeof(struct nvme_completion));
	apple_nvme_enable_queue(q);
}

/*
 * Wait for the requests that entered before a post-M4 reset. Give up once
 * the reset has been aborted, whose failure path stops the controller, or
 * the controller has been quarantined, which keeps its requests.
 */
static void apple_nvme_wait_freeze(struct apple_nvme *anv)
{
	while (!nvme_wait_freeze_timeout(&anv->ctrl)) {
		if (READ_ONCE(anv->abort_reset) || apple_nvme_m5_retained(anv))
			return;
	}
}

/*
 * Stop the pre-M4 ANS session a crashed kernel left running, so that the
 * reset path restarts the coprocessor from scratch. Each step is best effort:
 * if the old session does not answer, the PMGR reset still stops it.
 */
static void apple_nvme_stop_crashed_session(struct apple_nvme *anv)
{
	int ret;

	anv->ctrl.cap = readq(anv->mmio_nvme + NVME_REG_CAP);
	anv->ctrl.ctrl_config = readl(anv->mmio_nvme + NVME_REG_CC);
	dev_info(anv->dev,
		 "crash kernel: ANS still running (CC=%#x CSTS=%#x), restarting it\n",
		 anv->ctrl.ctrl_config, readl(anv->mmio_nvme + NVME_REG_CSTS));

	ret = apple_rtkit_adopt_running(anv->rtk);
	if (!ret && (anv->ctrl.ctrl_config & NVME_CC_ENABLE))
		ret = nvme_disable_ctrl(&anv->ctrl, false);
	if (!ret)
		ret = apple_rtkit_shutdown(anv->rtk);
	if (ret) {
		dev_warn(anv->dev,
			 "crash kernel: old ANS session did not stop (%d), resetting it\n",
			 ret);
		/* Forget the old session; the reset below discards it. */
		apple_rtkit_reinit(anv->rtk);
	}

	writel(0, anv->mmio_coproc + APPLE_ANS_COPROC_CPU_CONTROL);
	anv->ctrl.ctrl_config = 0;
}

static bool apple_nvme_sleep_wait_on(struct apple_nvme *anv);

static void apple_nvme_reset_work_impl(struct work_struct *work)
{
	unsigned int nr_io_queues = 1;
	bool phase_locked = false;
	int ret;
	u32 boot_status, aqa, ioqa, ioqa_depth;
	struct apple_nvme *anv =
		container_of(work, struct apple_nvme, ctrl.reset_work);
	enum nvme_ctrl_state state = nvme_ctrl_state(&anv->ctrl);
	bool inherited = !anv->owns_rtkit;
	bool fw_sleep;
	bool warm_restarted = false;

	if (anv->hw->needs_ioq_registers) {
		mutex_lock(&anv->disable_lock);
		phase_locked = true;
	}
	if (apple_nvme_m5_retained(anv) || READ_ONCE(anv->removing)) {
		if (phase_locked)
			mutex_unlock(&anv->disable_lock);
		return;
	}
	if (apple_nvme_m5_fenced(anv) ||
	    READ_ONCE(anv->m5.phase) == APPLE_M5_ANS_PREPARING) {
		if (phase_locked)
			mutex_unlock(&anv->disable_lock);
		return;
	}
	WRITE_ONCE(anv->abort_reset, false);
	if (READ_ONCE(anv->sleep_restarting) && !apple_nvme_sleep_wait_on(anv))
		WRITE_ONCE(anv->sleep_failed, true);
	if (READ_ONCE(anv->sleep_failed)) {
		/*
		 * Starting it some other way can only reset it, which faults, and failing the
		 * controller fails every held write. Leave the queues quiesced and frozen.
		 */
		if (phase_locked)
			mutex_unlock(&anv->disable_lock);
		return;
	}
	if (state != NVME_CTRL_RESETTING) {
		dev_warn(anv->dev, "ctrl state %d is not RESETTING\n", state);
		ret = -ENODEV;
		goto out;
	}

	/* there's unfortunately no known way to recover if RTKit crashed :( */
	if (apple_rtkit_is_crashed(anv->rtk)) {
		dev_err(anv->dev,
			"RTKit has crashed without any way to recover.");
		ret = -EIO;
		goto out;
	}

	/*
	 * Post-M4 firmware can be handed over live, but cannot renegotiate HELLO
	 * and EPMAP across boot stages. Adopt the first healthy inherited session;
	 * subsequent post-M4 controller resets retain the owned RTKit session.
	 */
	if (!anv->owns_rtkit && apple_nvme_can_adopt_rtkit(anv)) {
		ret = apple_rtkit_adopt_running(anv->rtk);
		if (ret)
			goto out;
		dev_dbg(anv->dev, "adopted inherited post-M4 RTKit session\n");

		/*
		 * U-Boot keeps the controller enabled until the mailbox session has
		 * an owner. Disable it only after adoption, so that the admin queue
		 * and NVMMU pointers below are replaced while CC.EN is clear. The
		 * I/O queue registers are written after Create SQ, as on a cold
		 * start.
		 */
		anv->ctrl.cap = readq(anv->mmio_nvme + NVME_REG_CAP);
		anv->ctrl.ctrl_config =
			readl(anv->mmio_nvme + NVME_REG_CC);
		if (anv->ctrl.ctrl_config & NVME_CC_ENABLE) {
			ret = nvme_disable_ctrl(&anv->ctrl, false);
			if (ret)
				goto out;
			dev_dbg(anv->dev,
				"disabled inherited post-M4 controller after RTKit adoption\n");
		}
		goto rtkit_ready;
	}

	/*
	 * A crashed kernel never stops ANS, so on pre-M4 the crash kernel finds
	 * the coprocessor still running the old kernel's RTKit session. That
	 * session does not repeat HELLO and EPMAP, so a wake cannot work. Take
	 * the session over, stop it and restart ANS through the cold path below.
	 */
	if (inherited && !anv->hw->needs_ioq_registers && is_kdump_kernel() &&
	    (readl(anv->mmio_coproc + APPLE_ANS_COPROC_CPU_CONTROL) &
	     APPLE_ANS_COPROC_CPU_CONTROL_RUN))
		apple_nvme_stop_crashed_session(anv);

	/*
	 * RTKit must be shut down cleanly for the (soft)-reset to work, except
	 * on post-M4: that firmware stays live and only its queue DMA is
	 * stopped and drained, under the register-programming lock.
	 */
	if (apple_rtkit_is_running(anv->rtk)) {
		if (anv->hw->needs_ioq_registers) {
			if (!anv->owns_rtkit) {
				ret = -EIO;
				goto out;
			}
			/* A real sleep took the controller's state with its power. */
			if (READ_ONCE(anv->sleep_restarted)) {
				WRITE_ONCE(anv->sleep_restarted, false);
				if (!(readl(anv->mmio_nvme + NVME_REG_CC) & NVME_CC_ENABLE))
					goto rtkit_ready;
			}
			ret = apple_nvme_disable_locked(anv, false);
			if (ret)
				goto out;
			goto rtkit_ready;
		}
		if (READ_ONCE(anv->sleep_restarted)) {
			WRITE_ONCE(anv->sleep_restarted, false);
			warm_restarted = true;
			goto rtkit_ready;
		}
		/* reset the controller if it is enabled */
		if (anv->ctrl.ctrl_config & NVME_CC_ENABLE)
			apple_nvme_disable_legacy(anv, false);
		dev_dbg(anv->dev, "Trying to shut down RTKit before reset.");
		ret = apple_nvme_rtkit_shutdown(anv);
		if (ret)
			goto out;

		writel(0, anv->mmio_coproc + APPLE_ANS_COPROC_CPU_CONTROL);
	}

	/*
	 * Only do the soft-reset if the CPU is not running, which means either we
	 * or the previous stage shut it down cleanly.
	 */
	if (!(readl(anv->mmio_coproc + APPLE_ANS_COPROC_CPU_CONTROL) &
		APPLE_ANS_COPROC_CPU_CONTROL_RUN)) {

		if (anv->hw->needs_ioq_registers && !anv->hw->cold_reset) {
			/*
			 * Post-M4 ANS cannot be reset through PMGR: the reset
			 * assert raises an SError. A previous boot stage that
			 * stopped the coprocessor cleanly leaves its firmware
			 * resident, so set RUN and run a fresh RTKit boot
			 * handshake.
			 */
			dev_dbg(anv->dev,
				"post-M4 firmware handoff: restarting stopped ANS without reset\n");
			writel(APPLE_ANS_COPROC_CPU_CONTROL_RUN,
			       anv->mmio_coproc + APPLE_ANS_COPROC_CPU_CONTROL);
			ret = apple_rtkit_boot(anv->rtk);
			goto booted;
		}

		fw_sleep = READ_ONCE(anv->fw_sleep_restart);
		WRITE_ONCE(anv->fw_sleep_restart, false);

		/*
		 * A refused warm sleep idled ANS but kept its session. ANS comes back
		 * from this start on that session's buffers and asks for none, so they
		 * stay allocated and in the SART (shmem_defer). Freeing them here would
		 * also read the SART in the reset below: T8122 shares ANS's reset.
		 */
		if (xchg(&anv->t8122_warm_refused, false))
			anv->shmem_defer = true;

		ret = reset_control_assert(anv->reset);
		if (ret)
			goto out;
		if (!anv->hw->needs_ioq_registers)
			apple_nvme_reset_fenced(anv);

		/*
		 * ANS was idled for the sleep, not shut down, and comes back with the
		 * buffers it had: it logs to its syslog buffer without asking again.
		 */
		if (fw_sleep)
			ret = apple_rtkit_reinit_retaining_buffers(anv->rtk);
		else
			ret = apple_rtkit_reinit(anv->rtk);
		if (ret)
			goto out;

		ret = reset_control_deassert(anv->reset);
		if (ret)
			goto out;

		/*
		 * After a firmware sleep, out of reset and before the run bit: the SART's
		 * power word, and the mailbox's enables, which went with ANS's power.
		 * On T8122 (which shares the ANS reset with SART), replay saved SART
		 * entries before starting ANS (no-op on cold boot when replay_valid is false).
		 */
		if (fw_sleep) {
			if (readl(anv->mmio_nvme + APPLE_ANS_SART_POWER) != anv->sart_power)
				writel(anv->sart_power, anv->mmio_nvme + APPLE_ANS_SART_POWER);
			/* Only after a sleep that didn't happen: the wake wrote them already. */
			if (anv->sart)
				apple_sart_restore_early(anv->sart);
			ret = apple_rtkit_mbox_restore(anv->rtk);
			if (ret)
				goto out;
		} else if (anv->sart) {
			apple_sart_replay(anv->sart);
		}

		writel(APPLE_ANS_COPROC_CPU_CONTROL_RUN,
		       anv->mmio_coproc + APPLE_ANS_COPROC_CPU_CONTROL);

		ret = apple_rtkit_boot(anv->rtk);
		if (fw_sleep && !ret)
			dev_info(anv->dev, "ANS: on after the sleep\n");
	} else {
		ret = apple_rtkit_wake(anv->rtk);
	}

booted:
	if (ret) {
		dev_err(anv->dev, "ANS did not boot");
		goto out;
	}

rtkit_ready:
	if (anv->hw->needs_ioq_registers &&
	    (READ_ONCE(anv->removing) || READ_ONCE(anv->abort_reset) ||
	     READ_ONCE(anv->m5.rebuild_aborted) || apple_nvme_m5_retained(anv))) {
		ret = -ECANCELED;
		goto out;
	}
	if (anv->m5.shn_issued) {
		dev_err(anv->dev, "refusing queue setup with unresolved M5 shutdown\n");
		apple_nvme_quarantine(anv, -EIO);
		ret = -EIO;
		goto out;
	}
	anv->owns_rtkit = true;

	ret = readl_poll_timeout(anv->mmio_nvme + APPLE_ANS_BOOT_STATUS,
				 boot_status,
				 boot_status == APPLE_ANS_BOOT_STATUS_OK ||
				 READ_ONCE(anv->m5.rebuild_aborted) ||
				 apple_nvme_m5_retained(anv),
				 USEC_PER_MSEC, APPLE_ANS_BOOT_TIMEOUT);
	if (anv->hw->needs_ioq_registers &&
	    (READ_ONCE(anv->m5.rebuild_aborted) || apple_nvme_m5_retained(anv))) {
		ret = -ECANCELED;
		goto out;
	}
	if (ret) {
		dev_err(anv->dev, "ANS did not initialize");
		goto out;
	}

	dev_dbg(anv->dev, "ANS booted successfully.");

	anv->shmem_defer = false;

	/*
	 * Pre-M4 ANS keeps running across a kexec, and a crashed kernel hands
	 * it to the crash kernel with the controller still enabled on its own
	 * queues. Woken this way, it would ignore the queue registers below,
	 * which may only change while CC.EN is clear. Disable it first.
	 */
	if ((inherited || warm_restarted) && !anv->hw->needs_ioq_registers) {
		anv->ctrl.cap = readq(anv->mmio_nvme + NVME_REG_CAP);
		anv->ctrl.ctrl_config = readl(anv->mmio_nvme + NVME_REG_CC);
		if (anv->ctrl.ctrl_config & NVME_CC_ENABLE) {
			dev_info(anv->dev,
				 "controller %s enabled, disabling it\n",
				 warm_restarted ? "retained after warm restart" :
						  "handed over");
			ret = nvme_disable_ctrl(&anv->ctrl, false);
			if (ret)
				goto out;
		}
	}

	/*
	 * Limit the max command size to prevent iod->sg allocations going
	 * over a single page.
	 */
	anv->ctrl.max_hw_sectors = min_t(u32, NVME_MAX_KB_SZ << 1,
					 dma_max_mapping_size(anv->dev) >> 9);
	anv->ctrl.max_segments = NVME_MAX_SEGS;

	dma_set_max_seg_size(anv->dev, 0xffffffff);

	if (anv->hw->has_lsq_nvmmu) {
		/*
		 * Enable NVMMU and linear submission queues which is required
		 * since T6000. Where the linear SQ registers live in the NVMMU
		 * block, the firmware has already enabled them.
		 */
		if (!anv->lsq_in_nvmmu) {
			writel(APPLE_ANS_LINEAR_SQ_EN,
			       anv->mmio_nvme + apple_nvme_lsq_ctrl(anv));
			if (anv->hw->needs_ioq_registers) {
				u32 lsq_ctrl = readl(anv->mmio_nvme +
						     apple_nvme_lsq_ctrl(anv));

				if (!(lsq_ctrl & APPLE_ANS_LINEAR_SQ_EN)) {
					dev_err(anv->dev,
						"failed to enable linear submission queues: LSQ_CTRL=0x%08x\n",
						lsq_ctrl);
					ret = -EIO;
					goto out;
				}
			}
		}

		/*
		 * The legacy register takes queue entry counts. On post-M4
		 * controllers the same offset is IOQA and both fields contain the
		 * zero-based queue size, like NVMe AQA. Programming 64 for a
		 * 64-entry queue makes ANS treat it as 65 entries and reject CQ head
		 * 63 once the host wraps through the queue.
		 */
		ioqa_depth = anv->hw->max_queue_depth;
		if (anv->hw->needs_ioq_registers)
			ioqa_depth--;
		ioqa = ioqa_depth | (ioqa_depth << 16);
		writel(ioqa, anv->mmio_nvme +
			     apple_nvme_qreg(anv, APPLE_ANS_MAX_PEND_CMDS_CTRL));
		if (anv->hw->needs_ioq_registers &&
		    readl(anv->mmio_nvme +
			  apple_nvme_qreg(anv, APPLE_ANS_MAX_PEND_CMDS_CTRL)) != ioqa) {
			dev_err(anv->dev, "failed to program I/O queue aperture\n");
			ret = -EIO;
			goto out;
		}

		/* Setup the NVMMU for the maximum admin and IO queue depth */
		writel(anv->hw->max_queue_depth - 1,
			anv->mmio_nvmmu + APPLE_NVMMU_NUM_TCBS);
	}

	/* Setup the admin queue */
	aqa = APPLE_NVME_AQ_DEPTH - 1;
	aqa |= aqa << 16;
	writel(aqa, anv->mmio_nvme + apple_nvme_qreg(anv, NVME_REG_AQA));
	apple_nvme_writeq(anv, anv->adminq.sq_dma_addr,
			  anv->mmio_nvme + apple_nvme_qreg(anv, NVME_REG_ASQ));
	apple_nvme_writeq(anv, anv->adminq.cq_dma_addr,
			  anv->mmio_nvme + apple_nvme_qreg(anv, NVME_REG_ACQ));

	if (anv->hw->has_lsq_nvmmu) {
		/* Setup NVMMU for both queues */
		apple_nvme_writeq(anv, anv->adminq.tcb_dma_addr,
				  anv->mmio_nvmmu + APPLE_NVMMU_ASQ_TCB_BASE);
		apple_nvme_writeq(anv, anv->ioq.tcb_dma_addr,
				  anv->mmio_nvmmu + APPLE_NVMMU_IOSQ_TCB_BASE);
	}

	anv->ctrl.sqsize =
		anv->hw->max_queue_depth - 1; /* 0's based queue depth */
	anv->ctrl.cap = readq(anv->mmio_nvme + NVME_REG_CAP);

	dev_dbg(anv->dev, "Enabling controller now");
	ret = nvme_enable_ctrl(&anv->ctrl);
	if (ret)
		goto out;

	dev_dbg(anv->dev, "Starting admin queue");
	apple_nvme_init_queue(&anv->adminq);
	nvme_unquiesce_admin_queue(&anv->ctrl);

	if (!nvme_change_ctrl_state(&anv->ctrl, NVME_CTRL_CONNECTING)) {
		dev_warn(anv->ctrl.device,
			 "failed to mark controller CONNECTING\n");
		ret = -ENODEV;
		goto out;
	}

	/*
	 * Admin commands may need the recovery worker to cancel them. Never
	 * hold disable_lock while waiting for their completions.
	 */
	if (phase_locked) {
		mutex_unlock(&anv->disable_lock);
		phase_locked = false;
	}
	ret = nvme_init_ctrl_finish(&anv->ctrl, false);
	if (ret)
		goto out;

	/* A late Identify completion cannot revive an expired owner. */
	if (apple_nvme_m5_fenced(anv)) {
		ret = -ECANCELED;
		goto out;
	}
	dev_dbg(anv->dev, "Creating IOCQ");
	ret = apple_nvme_create_cq(anv);
	if (ret)
		goto out;
	dev_dbg(anv->dev, "Creating IOSQ");
	ret = apple_nvme_create_sq(anv);
	if (ret)
		goto out_remove_cq;

	if (anv->hw->needs_ioq_registers) {
		mutex_lock(&anv->disable_lock);
		phase_locked = true;
		if (apple_nvme_m5_retained(anv) || READ_ONCE(anv->removing) ||
		    READ_ONCE(anv->abort_reset)) {
			ret = -ECANCELED;
			goto out;
		}
	}
	apple_nvme_init_queue(&anv->ioq);
	if (anv->hw->needs_ioq_registers) {
		/*
		 * Post-M4 firmware also takes the I/O queue addresses through
		 * dedicated registers. Without them it crashes and its crash log
		 * reports null I/O SQ and CQ addresses.
		 */
		apple_nvme_writeq(anv, anv->ioq.cq_dma_addr, anv->mmio_nvme +
				  apple_nvme_qreg(anv, APPLE_ANS_IOCQ_REGISTER));
		apple_nvme_writeq(anv, anv->ioq.sq_dma_addr, anv->mmio_nvme +
				  apple_nvme_qreg(anv, APPLE_ANS_IOSQ_REGISTER));
	}
	nr_io_queues = 1;
	if (anv->hw->has_queue_count) {
		ret = nvme_set_queue_count(&anv->ctrl, &nr_io_queues);
		if (ret)
			goto out_remove_sq;
		if (nr_io_queues != 1) {
			ret = -ENXIO;
			goto out_remove_sq;
		}
	}

	anv->ctrl.queue_count = nr_io_queues + 1;

	if (!READ_ONCE(anv->m5.rebuild_active))
		nvme_unquiesce_io_queues(&anv->ctrl);
	if (phase_locked) {
		/*
		 * Do not hold disable_lock while waiting for the requests that
		 * entered before the reset: if one of them times out, stopping
		 * the controller needs the lock. That stop fails the requests,
		 * unless it quarantines the controller, which
		 * apple_nvme_wait_freeze() gives up on.
		 */
		mutex_unlock(&anv->disable_lock);
		apple_nvme_wait_freeze(anv);
		mutex_lock(&anv->disable_lock);
		if (apple_nvme_m5_retained(anv) || READ_ONCE(anv->removing) ||
		    READ_ONCE(anv->abort_reset)) {
			if (!READ_ONCE(anv->m5.rebuild_active))
				nvme_unfreeze(&anv->ctrl);
			ret = -ECANCELED;
			goto out;
		}
	} else {
		/*
		 * A request no stop has fenced keeps its queue reference, and
		 * this restart did not reset ANS: fail rather than wait.
		 */
		if (apple_nvme_has_stale(anv)) {
			ret = -EIO;
			goto out_remove_sq;
		}
		nvme_wait_freeze(&anv->ctrl);
	}
	blk_mq_update_nr_hw_queues(&anv->tagset, anv->tagset.nr_hw_queues);
	if (!READ_ONCE(anv->m5.rebuild_active)) {
		nvme_unfreeze(&anv->ctrl);
		if (anv->hw->m5_sleep)
			anv->m5.frozen = false;
	}

	if (READ_ONCE(anv->m5.rebuild_active) && anv->m5.rebuild_after_wake) {
		ret = apple_rtkit_ans_check(anv->rtk);
		if (ret)
			goto out;
	}

	if (!nvme_change_ctrl_state(&anv->ctrl, NVME_CTRL_LIVE)) {
		dev_warn(anv->ctrl.device,
			 "failed to mark controller live state\n");
		ret = -ENODEV;
		goto out_remove_sq;
	}

	/* M5 remains REBUILDING even if nvme_start_ctrl unquiesces. The
	 * bounded PM owner, not this worker, releases admission and retention.
	 */

	/*
	 * nvme_start_ctrl() sends Set Features if the controller reports
	 * asynchronous events. If that times out, the controller is live and
	 * recovery_work needs disable_lock to stop it. As in pci.c, a stop
	 * that lands before nvme_start_ctrl() unquiesces the I/O queues loses
	 * its quiesce, and requests then fail on the stopped queues until the
	 * next reset instead of waiting for it.
	 */
	if (phase_locked)
		mutex_unlock(&anv->disable_lock);
	nvme_start_ctrl(&anv->ctrl);

	dev_dbg(anv->dev, "ANS boot and NVMe init completed.");
	return;

out_remove_sq:
	if (!anv->hw->needs_ioq_registers)
		apple_nvme_remove_sq(anv);
out_remove_cq:
	if (!anv->hw->needs_ioq_registers)
		apple_nvme_remove_cq(anv);
out:
	if (READ_ONCE(anv->m5.rebuild_active)) {
		if (!phase_locked)
			mutex_lock(&anv->disable_lock);
		WRITE_ONCE(anv->m5.rebuild_result, ret);
		apple_nvme_m5_fail_locked(anv, ret);
		mutex_unlock(&anv->disable_lock);
		return;
	}
	if (phase_locked)
		mutex_unlock(&anv->disable_lock);
	/* ANS's state is unknown: buffers kept for it stay kept (see kept_shmem). */
	anv->shmem_defer = false;
	dev_warn(anv->ctrl.device, "Reset failure status: %d\n", ret);
	nvme_change_ctrl_state(&anv->ctrl, NVME_CTRL_DELETING);
	if (apple_nvme_disable(anv, false))
		return;
	/* Pre-M4 could not stop it: removal would wait for those requests. */
	if (!anv->hw->needs_ioq_registers && apple_nvme_has_stale(anv)) {
		apple_nvme_quarantine_legacy(anv);
		return;
	}
	if (READ_ONCE(anv->removing))
		return;
	nvme_get_ctrl(&anv->ctrl);
	nvme_mark_namespaces_dead(&anv->ctrl);
	if (!queue_work(nvme_wq, &anv->remove_work))
		nvme_put_ctrl(&anv->ctrl);
}

/* Completion reports a worker result; it never publishes the M5 owner. */
static void apple_nvme_reset_work(struct work_struct *work)
{
	struct apple_nvme *anv = container_of(work, struct apple_nvme, ctrl.reset_work);

	apple_nvme_reset_work_impl(work);
	if (!READ_ONCE(anv->m5.rebuild_active))
		return;
	mutex_lock(&anv->disable_lock);
	if (apple_nvme_m5_retained(anv) || READ_ONCE(anv->abort_reset) ||
	    READ_ONCE(anv->removing) || nvme_ctrl_state(&anv->ctrl) != NVME_CTRL_LIVE) {
		if (anv->m5.rebuild_result == -EINPROGRESS)
			anv->m5.rebuild_result = -EIO;
	} else {
		anv->m5.rebuild_result = 0;
	}
	mutex_unlock(&anv->disable_lock);
	complete(&anv->m5.rebuild_done);
}

static void apple_nvme_remove_dead_ctrl_work(struct work_struct *work)
{
	struct apple_nvme *anv =
		container_of(work, struct apple_nvme, remove_work);

	nvme_put_ctrl(&anv->ctrl);
	device_release_driver(anv->dev);
}

static int apple_nvme_reg_read32(struct nvme_ctrl *ctrl, u32 off, u32 *val)
{
	struct apple_nvme *anv = ctrl_to_apple_nvme(ctrl);

	if (apple_nvme_m5_retained(anv) || READ_ONCE(anv->detached) ||
	    apple_nvme_m5_fenced(anv))
		return -ENODEV;
	*val = readl(anv->mmio_nvme + off);
	return 0;
}

static int apple_nvme_reg_write32(struct nvme_ctrl *ctrl, u32 off, u32 val)
{
	struct apple_nvme *anv = ctrl_to_apple_nvme(ctrl);

	if (apple_nvme_m5_retained(anv) || READ_ONCE(anv->detached) ||
	    apple_nvme_m5_fenced(anv))
		return -ENODEV;
	writel(val, anv->mmio_nvme + off);
	return 0;
}

static int apple_nvme_reg_read64(struct nvme_ctrl *ctrl, u32 off, u64 *val)
{
	struct apple_nvme *anv = ctrl_to_apple_nvme(ctrl);

	if (apple_nvme_m5_retained(anv) || READ_ONCE(anv->detached) ||
	    apple_nvme_m5_fenced(anv))
		return -ENODEV;
	*val = readq(anv->mmio_nvme + off);
	return 0;
}

static int apple_nvme_get_address(struct nvme_ctrl *ctrl, char *buf, int size)
{
	struct device *dev = ctrl_to_apple_nvme(ctrl)->dev;

	return snprintf(buf, size, "%s\n", dev_name(dev));
}

static void apple_nvme_free_ctrl(struct nvme_ctrl *ctrl)
{
	struct apple_nvme *anv = ctrl_to_apple_nvme(ctrl);

	kref_put(&anv->ref, apple_nvme_release);
}

static const struct nvme_ctrl_ops nvme_ctrl_ops = {
	.name = "apple-nvme",
	.module = THIS_MODULE,
	.flags = 0,
	.reg_read32 = apple_nvme_reg_read32,
	.reg_write32 = apple_nvme_reg_write32,
	.reg_read64 = apple_nvme_reg_read64,
	.free_ctrl = apple_nvme_free_ctrl,
	.get_address = apple_nvme_get_address,
	.get_virt_boundary = nvme_get_virt_boundary,
};

static void apple_nvme_async_probe(void *data, async_cookie_t cookie)
{
	struct apple_nvme *anv = data;

	flush_work(&anv->ctrl.reset_work);
	flush_work(&anv->ctrl.scan_work);
	nvme_put_ctrl(&anv->ctrl);
}

static void devm_apple_nvme_put_tag_set(void *data)
{
	struct blk_mq_tag_set *set = data;
	struct apple_nvme *anv = queue_to_apple_nvme(set->driver_data);

	if (!apple_nvme_m5_retained(anv))
		blk_mq_free_tag_set(set);
}

static int apple_nvme_alloc_tagsets(struct apple_nvme *anv)
{
	int ret;

	anv->admin_tagset.ops = &apple_nvme_mq_admin_ops;
	anv->admin_tagset.nr_hw_queues = 1;
	anv->admin_tagset.queue_depth = APPLE_NVME_AQ_MQ_TAG_DEPTH;
	anv->admin_tagset.timeout = NVME_ADMIN_TIMEOUT;
	anv->admin_tagset.numa_node = NUMA_NO_NODE;
	anv->admin_tagset.cmd_size = sizeof(struct apple_nvme_iod);
	anv->admin_tagset.driver_data = &anv->adminq;

	ret = blk_mq_alloc_tag_set(&anv->admin_tagset);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(anv->dev, devm_apple_nvme_put_tag_set,
				       &anv->admin_tagset);
	if (ret)
		return ret;

	anv->tagset.ops = &apple_nvme_mq_ops;
	anv->tagset.nr_hw_queues = 2;
	anv->tagset.nr_maps = HCTX_MAX_TYPES;
	/*
	 * Tags are used as an index to the NVMMU and must be unique across
	 * both queues. The admin queue gets the first APPLE_NVME_AQ_DEPTH which
	 * must be marked as reserved in the IO queue.
	 */
	anv->tagset.reserved_tags = APPLE_NVME_AQ_DEPTH;
	anv->tagset.queue_depth = anv->hw->max_queue_depth - 1;
	anv->tagset.timeout = NVME_IO_TIMEOUT;
	anv->tagset.numa_node = NUMA_NO_NODE;
	anv->tagset.cmd_size = sizeof(struct apple_nvme_iod);
	anv->tagset.driver_data = &anv->ioq;
	/*
	 * ANS has one I/O queue, so the block layer would default it to
	 * mq-deadline like any single-queue device. With a scheduler attached,
	 * every unplugged request (O_DIRECT sync reads, for instance) is
	 * dispatched from a kblockd worker instead of the submitting task,
	 * which adds a context switch to each I/O. Start without a scheduler,
	 * as PCIe NVMe controllers do; one can still be selected through sysfs.
	 * Share tags across the default and poll hardware contexts so every
	 * tag maps to a unique NVMMU TCB slot.
	 */
	anv->tagset.flags = BLK_MQ_F_TAG_HCTX_SHARED |
			    BLK_MQ_F_NO_SCHED_BY_DEFAULT |
			    BLK_MQ_F_SHARED_POLL_CQ;

	ret = blk_mq_alloc_tag_set(&anv->tagset);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(anv->dev, devm_apple_nvme_put_tag_set,
					&anv->tagset);
	if (ret)
		return ret;

	anv->ctrl.admin_tagset = &anv->admin_tagset;
	anv->ctrl.tagset = &anv->tagset;

	return 0;
}

static void apple_nvme_free_queue(void *data)
{
	struct apple_nvme_queue *q = data;
	struct apple_nvme *anv = queue_to_apple_nvme(q);
	unsigned int depth = apple_nvme_queue_depth(q);
	size_t sq_size = anv->hw->has_lsq_nvmmu ?
		depth * sizeof(struct nvme_command) : depth << APPLE_NVME_IOSQES;

	if (apple_nvme_m5_retained(anv))
		return;
	if (q->tcbs)
		dma_free_coherent(anv->dev,
				  anv->hw->max_queue_depth * sizeof(struct apple_nvmmu_tcb),
				  q->tcbs, q->tcb_dma_addr);
	if (q->sqes)
		dma_free_coherent(anv->dev, sq_size, q->sqes, q->sq_dma_addr);
	if (q->cqes)
		dma_free_coherent(anv->dev, depth * sizeof(struct nvme_completion),
				  q->cqes, q->cq_dma_addr);
}

static int apple_nvme_queue_alloc(struct apple_nvme *anv,
				  struct apple_nvme_queue *q)
{
	unsigned int depth = apple_nvme_queue_depth(q);
	size_t iosq_size;
	int ret;

	ret = devm_add_action_or_reset(anv->dev, apple_nvme_free_queue, q);
	if (ret)
		return ret;
	q->cqes = dma_alloc_coherent(anv->dev,
				     depth * sizeof(struct nvme_completion),
				     &q->cq_dma_addr, GFP_KERNEL);
	if (!q->cqes)
		return -ENOMEM;

	if (anv->hw->has_lsq_nvmmu)
		iosq_size = depth * sizeof(struct nvme_command);
	else
		iosq_size = depth << APPLE_NVME_IOSQES;

	q->sqes = dma_alloc_coherent(anv->dev, iosq_size,
				     &q->sq_dma_addr, GFP_KERNEL);
	if (!q->sqes)
		return -ENOMEM;

	if (anv->hw->has_lsq_nvmmu) {
		/*
		 * We need the maximum queue depth here because the NVMMU only
		 * has a single depth configuration shared between both queues.
		 */
		q->tcbs = dma_alloc_coherent(anv->dev,
					     anv->hw->max_queue_depth *
					     sizeof(struct apple_nvmmu_tcb),
					     &q->tcb_dma_addr, GFP_KERNEL);
		if (!q->tcbs)
			return -ENOMEM;
	}

	/*
	 * initialize phase to make sure the allocated and empty memory
	 * doesn't look like a full cq already.
	 */
	WRITE_ONCE(q->cq_state, apple_nvme_cq_state(0, 1));
	return 0;
}

static void apple_nvme_detach_genpd(struct apple_nvme *anv)
{
	int i;

	if (anv->pd_count <= 1 || apple_nvme_m5_retained(anv))
		return;

	for (i = anv->pd_count - 1; i >= 0; i--) {
		if (anv->pd_link[i])
			device_link_del(anv->pd_link[i]);
		if (!IS_ERR_OR_NULL(anv->pd_dev[i]))
			dev_pm_domain_detach(anv->pd_dev[i], true);
	}
}

static int apple_nvme_attach_genpd(struct apple_nvme *anv)
{
	struct device *dev = anv->dev;
	int i;

	anv->pd_count = of_count_phandle_with_args(
		dev->of_node, "power-domains", "#power-domain-cells");
	if (anv->pd_count <= 1)
		return 0;

	anv->pd_dev = devm_kcalloc(dev, anv->pd_count, sizeof(*anv->pd_dev),
				   GFP_KERNEL);
	if (!anv->pd_dev)
		return -ENOMEM;

	anv->pd_link = devm_kcalloc(dev, anv->pd_count, sizeof(*anv->pd_link),
				    GFP_KERNEL);
	if (!anv->pd_link)
		return -ENOMEM;

	for (i = 0; i < anv->pd_count; i++) {
		anv->pd_dev[i] = dev_pm_domain_attach_by_id(dev, i);
		if (IS_ERR(anv->pd_dev[i])) {
			apple_nvme_detach_genpd(anv);
			return PTR_ERR(anv->pd_dev[i]);
		}

		anv->pd_link[i] = device_link_add(dev, anv->pd_dev[i],
						  DL_FLAG_STATELESS |
						  DL_FLAG_PM_RUNTIME |
						  DL_FLAG_RPM_ACTIVE);
		if (!anv->pd_link[i]) {
			apple_nvme_detach_genpd(anv);
			return -EINVAL;
		}
	}

	return 0;
}

static void apple_nvme_free_pools(void *data)
{
	struct apple_nvme *anv = data;

	if (apple_nvme_m5_retained(anv))
		return;
	mempool_destroy(anv->iod_mempool);
	dma_pool_destroy(anv->prp_small_pool);
	dma_pool_destroy(anv->prp_page_pool);
}

static void apple_nvme_free_rtkit(void *data)
{
	struct apple_nvme *anv = data;

	apple_nvme_set_reset_ready(anv, false);
	/* A timed-out reset may still be using the RTKit object itself. */
	if (apple_nvme_m5_retained(anv))
		return;
	guard(mutex)(&anv->disable_lock);
	/* A failed hibernation restore leaves no session behind. */
	if (!anv->rtk)
		return;
	if (anv->hw->needs_ioq_registers)
		apple_rtkit_free_retaining_buffers(anv->rtk);
	else
		apple_rtkit_free(anv->rtk);
	anv->rtk = NULL;
}

static void apple_nvme_flush_work(struct work_struct *work)
{
	struct nvme_command c = { };
	struct apple_nvme *anv;
	struct nvme_ns *ns;
	int err;

	anv = container_of(work, struct apple_nvme, flush_dwork.work);
	ns = anv->flush_ns;
	if (WARN_ON_ONCE(!ns))
		return;

	c.common.opcode = nvme_cmd_flush;
	c.common.nsid = cpu_to_le32(anv->flush_ns->head->ns_id);
	err = nvme_submit_sync_cmd(ns->queue, &c, NULL, 0);
	if (err) {
		dev_err(anv->dev, "Deferred flush failed: %d\n", err);
	} else {
		anv->last_flush = jiffies;
	}
}

static struct apple_nvme *apple_nvme_alloc(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct resource *resource;
	struct apple_nvme *anv, *held;
	bool inherited_rtkit;
	int ret;

	resource = platform_get_resource_byname(pdev, IORESOURCE_MEM, "nvme");
	if (!resource)
		return ERR_PTR(-EINVAL);
	mutex_lock(&apple_nvme_quarantine_lock);
	list_for_each_entry(held, &apple_nvme_quarantines, quarantine_node) {
		if (held->controller_start == resource->start) {
			mutex_unlock(&apple_nvme_quarantine_lock);
			return ERR_PTR(dev_err_probe(dev, -EBUSY,
				"DMA ownership is uncertain until platform reset\n"));
		}
	}
	mutex_unlock(&apple_nvme_quarantine_lock);
	anv = kzalloc_obj(*anv);
	if (!anv)
		return ERR_PTR(-ENOMEM);

	anv->dev = get_device(dev);
	kref_init(&anv->ref);
	mutex_init(&anv->disable_lock);
	spin_lock_init(&anv->event_lock);
	hrtimer_setup(&anv->late_cqe_timer, apple_nvme_late_cqe_timer,
		      CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	INIT_LIST_HEAD(&anv->quarantine_node);
	INIT_LIST_HEAD(&anv->kept_shmem);
	anv->controller_start = resource->start;
	ret = devm_add_action_or_reset(dev, apple_nvme_put_resource_owner, anv);
	if (ret)
		return ERR_PTR(ret);
	anv->adminq.is_adminq = true;
	platform_set_drvdata(pdev, anv);
	/* Its resume waits on the coprocessor (0.2 to 0.9 s after a real sleep): not in the others' way. */
	device_enable_async_suspend(&pdev->dev);

	anv->hw = of_device_get_match_data(&pdev->dev);
	if (!anv->hw) {
		ret = -ENODEV;
		goto out_detach_genpd;
	}

	ret = apple_nvme_attach_genpd(anv);
	if (ret < 0) {
		dev_err_probe(dev, ret, "Failed to attach power domains");
		goto out_detach_genpd;
	}
	if (dma_set_mask_and_coherent(dev, DMA_BIT_MASK(64))) {
		ret = -ENXIO;
		goto out_detach_genpd;
	}
	/*
	 * PRP list entries must be NVME_CTRL_PAGE_SIZE aligned, so a bounced
	 * segment has to keep its offset within the controller page.
	 */
	dma_set_min_align_mask(dev, NVME_CTRL_PAGE_SIZE - 1);

	anv->irq = platform_get_irq(pdev, 0);
	if (anv->irq < 0) {
		ret = anv->irq;
		goto out_detach_genpd;
	}
	if (!anv->irq) {
		ret = -ENXIO;
		goto out_detach_genpd;
	}

	anv->mmio_coproc = devm_platform_ioremap_resource_byname(pdev, "ans");
	if (IS_ERR(anv->mmio_coproc)) {
		ret = PTR_ERR(anv->mmio_coproc);
		goto out_detach_genpd;
	}
	anv->mmio_nvme = devm_platform_ioremap_resource_byname(pdev, "nvme");
	if (IS_ERR(anv->mmio_nvme)) {
		ret = PTR_ERR(anv->mmio_nvme);
		goto out_detach_genpd;
	}
	if (anv->hw->has_separate_nvmmu) {
		anv->mmio_nvmmu =
			devm_platform_ioremap_resource_byname(pdev, "nvmmu");
		if (IS_ERR(anv->mmio_nvmmu)) {
			ret = PTR_ERR(anv->mmio_nvmmu);
			goto out_detach_genpd;
		}
	} else {
		anv->mmio_nvmmu = anv->mmio_nvme;
	}

	ret = apple_nvme_read_handoff(anv);
	if (ret) {
		dev_err_probe(dev, ret, "Invalid live firmware handoff\n");
		goto out_detach_genpd;
	}

	/*
	 * Newer ANS firmware moves the linear submission queue registers into
	 * the NVMMU block and ends the "nvme" block before them (T6040, and
	 * T8142 booting the macOS 27.0 stub: 0x10000, ADT ans reg[9]). A
	 * window that does not reach the doorbells means that layout.
	 */
	anv->lsq_in_nvmmu = anv->hw->lsq_in_nvmmu ||
		(anv->hw->has_lsq_nvmmu && anv->hw->has_separate_nvmmu &&
		 resource_size(resource) < APPLE_ANS_LINEAR_IOSQ_DB + sizeof(u32));

	if (anv->hw->has_lsq_nvmmu) {
		void __iomem *lsq = anv->lsq_in_nvmmu ? anv->mmio_nvmmu : anv->mmio_nvme;

		anv->adminq.sq_db = lsq + APPLE_ANS_LINEAR_ASQ_DB;
		anv->adminq.cq_db = anv->mmio_nvme + APPLE_ANS_ACQ_DB;
		anv->ioq.sq_db = lsq + APPLE_ANS_LINEAR_IOSQ_DB;
		anv->ioq.cq_db = anv->mmio_nvme + APPLE_ANS_IOCQ_DB;
	} else {
		anv->adminq.sq_db = anv->mmio_nvme + NVME_REG_DBS;
		anv->adminq.cq_db = anv->mmio_nvme + APPLE_ANS_ACQ_DB;
		anv->ioq.sq_db = anv->mmio_nvme + NVME_REG_DBS + 8;
		anv->ioq.cq_db = anv->mmio_nvme + APPLE_ANS_IOCQ_DB;
	}

	anv->sart = devm_apple_sart_get(dev);
	if (IS_ERR(anv->sart)) {
		ret = dev_err_probe(dev, PTR_ERR(anv->sart),
				    "Failed to initialize SART");
		goto out_detach_genpd;
	}

	anv->reset = anv->hw->reset_optional ?
		devm_reset_control_array_get_optional_exclusive(anv->dev) :
		devm_reset_control_array_get_exclusive(anv->dev);
	if (IS_ERR(anv->reset)) {
		ret = dev_err_probe(dev, PTR_ERR(anv->reset),
				    "Failed to get reset control");
		goto out_detach_genpd;
	}

	INIT_WORK(&anv->ctrl.reset_work, apple_nvme_reset_work);
	INIT_WORK(&anv->remove_work, apple_nvme_remove_dead_ctrl_work);
	INIT_WORK(&anv->recovery_work, apple_nvme_recovery_work);
	spin_lock_init(&anv->lock);

	ret = apple_nvme_queue_alloc(anv, &anv->adminq);
	if (ret)
		goto out_detach_genpd;
	ret = apple_nvme_queue_alloc(anv, &anv->ioq);
	if (ret)
		goto out_detach_genpd;

	ret = devm_add_action_or_reset(dev, apple_nvme_free_pools, anv);
	if (ret)
		goto out_detach_genpd;
	anv->prp_page_pool = dma_pool_create("prp list page", anv->dev,
					     NVME_CTRL_PAGE_SIZE,
					     NVME_CTRL_PAGE_SIZE, 0);
	if (!anv->prp_page_pool) {
		ret = -ENOMEM;
		goto out_detach_genpd;
	}

	anv->prp_small_pool =
		dma_pool_create("prp list 256", anv->dev, 256, 256, 0);
	if (!anv->prp_small_pool) {
		ret = -ENOMEM;
		goto out_detach_genpd;
	}

	BUILD_BUG_ON(apple_nvme_iod_alloc_size() > PAGE_SIZE);
	anv->iod_mempool =
		mempool_create_kmalloc_pool(1, apple_nvme_iod_alloc_size());
	if (!anv->iod_mempool) {
		ret = -ENOMEM;
		goto out_detach_genpd;
	}
	ret = apple_nvme_alloc_tagsets(anv);
	if (ret)
		goto out_detach_genpd;

	ret = devm_request_irq(anv->dev, anv->irq, apple_nvme_irq, 0,
			       "nvme-apple", anv);
	if (ret)
		goto out_detach_genpd;

	/*
	 * A post-M4 boot stage may leave RTKit fully running.  Prime the known
	 * system endpoints before mailbox RX starts, otherwise inherited syslog
	 * traffic can race the later reset work and be dropped as undiscovered.
	 */
	inherited_rtkit = apple_nvme_can_adopt_rtkit(anv);
	/* Publish admission before the initializer enables mailbox RX. */
	anv->inherited_rtkit = inherited_rtkit;
	if (anv->hw->needs_ioq_registers)
		dev_dbg(dev, "post-M4 firmware handoff: CC=%#x CSTS=%#x adopt=%d\n",
			readl(anv->mmio_nvme + NVME_REG_CC),
			readl(anv->mmio_nvme + NVME_REG_CSTS), inherited_rtkit);
	if (inherited_rtkit)
		anv->rtk = apple_rtkit_init_adopted(dev, anv, NULL, 0,
						    &apple_nvme_rtkit_ops);
	else
		anv->rtk = apple_rtkit_init(dev, anv, NULL, 0,
					    &apple_nvme_rtkit_ops);
	if (IS_ERR(anv->rtk)) {
		ret = dev_err_probe(dev, PTR_ERR(anv->rtk),
				    "Failed to initialize RTKit");
		goto out_detach_genpd;
	}

	/*
	 * The ANS firmware handed over by iBoot can take about 3 s to answer
	 * the power-state and endpoint-map handshake (seen on T6050). A wait
	 * ends as soon as the reply arrives, so the longer limit only delays
	 * reporting an ANS that never answers.
	 */
	apple_rtkit_set_handshake_timeout(anv->rtk, APPLE_NVME_HANDSHAKE_TIMEOUT_MS);

	ret = devm_add_action_or_reset(dev, apple_nvme_free_rtkit, anv);
	if (ret)
		goto out_detach_genpd;

	if (anv->hw->has_lsq_nvmmu) {
		ret = devm_blk_crypto_profile_init(dev, &anv->crypto_profile, 0);
		if (ret)
			goto out_detach_genpd;
		anv->crypto_profile.max_dun_bytes_supported = sizeof(u64);
		anv->crypto_profile.key_types_supported =
			BLK_CRYPTO_KEY_TYPE_HW_WRAPPED;
		anv->crypto_profile.modes_supported[BLK_ENCRYPTION_MODE_AES_256_XTS] =
			BIT(ilog2(APPLE_NVME_CRYPTO_DATA_UNIT_SIZE));
		anv->crypto_profile.dev = dev;
	}

	/*
	 * ANS acknowledges a Write with FUA set while the data is still only in
	 * its volatile cache: on T8112 FUA writes acknowledged up to ~360 ms
	 * before an abrupt reset were gone after it, and on T8140 an fsynced
	 * overwrite reverted the same way, as on T8132. Every ANS is treated
	 * the same, so the block layer follows each FUA write with a flush.
	 * The T6050 sleep checks for this quirk in ctrl.quirks.
	 */
	anv->ctrl.ns_features = anv->hw->ns_features;
	ret = nvme_init_ctrl(&anv->ctrl, anv->dev, &nvme_ctrl_ops,
			     NVME_QUIRK_SKIP_CID_GEN | NVME_QUIRK_IDENTIFY_CNS |
			     NVME_QUIRK_ADMIN_PAGE_ALIGN | NVME_QUIRK_BROKEN_FUA |
			     anv->hw->quirks);
	if (ret) {
		dev_err_probe(dev, ret, "Failed to initialize nvme_ctrl");
		goto out_detach_genpd;
	}

	/* Released by apple_nvme_free_ctrl(), including asynchronous users. */
	kref_get(&anv->ref);

	if (anv->hw->has_lsq_nvmmu)
		anv->ctrl.crypto_profile = &anv->crypto_profile;

	return anv;
out_detach_genpd:
	apple_nvme_detach_genpd(anv);
	return ERR_PTR(ret);
}

/*
 * The sleep's last check, with interrupts off: the shutdown notification sent at suspend
 * (apple_nvme_sleep_send_shn()) has completed. Nothing is written here.
 */
static int apple_nvme_sleep_shutdown(void *data)
{
	struct apple_nvme *anv = data;
	u32 csts = readl(anv->mmio_nvme + NVME_REG_CSTS);

	anv->sleep_csts = csts;
	if ((csts & NVME_CSTS_SHST_MASK) == NVME_CSTS_SHST_CMPLT)
		return 0;
	dev_err(anv->dev, "shutdown notification not complete at the commit: CSTS %#x\n", csts);
	return -EIO;
}

/*
 * The rest of a sleep's stop, last of all. From the first idle message only a real sleep
 * brings it back, so a failure goes on to the commit: what a flush acknowledged is on
 * flash, and the watchdog is the net.
 */
static int apple_nvme_sleep_last_stop(void *data)
{
	struct apple_nvme *anv = data;
	unsigned int us;
	u32 cc, csts = anv->sleep_csts;
	int ret;

	cc = readl(anv->mmio_nvme + NVME_REG_CC);

	anv->sleep_idled = true;
	ret = apple_rtkit_sleep_idle_polled(anv->rtk,
					    anv->mmio_coproc + APPLE_ANS_COPROC_CPU_CONTROL, &us);
	if (ret)
		dev_err(anv->dev, "ANS did not idle: %d\n", ret);
	else
		dev_dbg(anv->dev, "ANS idle, acknowledged in about %u us, CC %#x CSTS %#x\n",
			us, cc, csts);
	apple_rtkit_mailbox_recv_off(anv->rtk);

	return ret ? 1 : 0;
}

static void apple_nvme_keep_link_powered(struct apple_nvme *anv);

#include "apple-m5-sleep.h"

/*
 * A reset with the controller still enabled leaves ANS in a state the next boot stage
 * can't start again (no HELLO, warm or cold, until a power cycle). At a panic, do what
 * the final shutdown does before the platform reset: shutdown notification, then
 * controller disable, ANS left running. Polled: the other CPUs are stopped, interrupts
 * are off and nothing may sleep.
 */
static int apple_nvme_panic_notify(struct notifier_block *nb, unsigned long action, void *data)
{
	struct apple_nvme *anv = container_of(nb, struct apple_nvme, panic_nb);
	void __iomem *regs = anv->mmio_nvme;
	u32 cc = readl(regs + NVME_REG_CC);
	int i;

	if (!(cc & NVME_CC_ENABLE) ||
	    !(readl(anv->mmio_coproc + APPLE_ANS_COPROC_CPU_CONTROL) &
	      APPLE_ANS_COPROC_CPU_CONTROL_RUN))
		return NOTIFY_DONE;
	writel((cc & ~NVME_CC_SHN_MASK) | NVME_CC_SHN_NORMAL, regs + NVME_REG_CC);
	for (i = 0; i < 2000; i++) {
		if ((readl(regs + NVME_REG_CSTS) & NVME_CSTS_SHST_MASK) == NVME_CSTS_SHST_CMPLT)
			break;
		udelay(500);
	}
	writel(readl(regs + NVME_REG_CC) & ~NVME_CC_ENABLE, regs + NVME_REG_CC);
	for (i = 0; i < 2000 && (readl(regs + NVME_REG_CSTS) & NVME_CSTS_RDY); i++)
		udelay(500);
	dev_emerg(anv->dev, "controller disabled at panic (CSTS %#x)\n",
		  readl(regs + NVME_REG_CSTS));

	return NOTIFY_DONE;
}

static int apple_nvme_probe(struct platform_device *pdev)
{
	struct apple_nvme *anv;
	int ret;

	anv = apple_nvme_alloc(pdev);
	if (IS_ERR(anv))
		return PTR_ERR(anv);

	ret = nvme_add_ctrl(&anv->ctrl);
	if (ret)
		goto out_put_ctrl;

	anv->ctrl.admin_q = blk_mq_alloc_queue(&anv->admin_tagset, NULL, NULL);
	if (IS_ERR(anv->ctrl.admin_q)) {
		ret = -ENOMEM;
		anv->ctrl.admin_q = NULL;
		goto out_uninit_ctrl;
	}

	if (flush_interval) {
		anv->flush_interval = msecs_to_jiffies(flush_interval);
		anv->flush_ns = NULL;
		anv->last_flush = jiffies - anv->flush_interval;
	}

	INIT_DELAYED_WORK(&anv->flush_dwork, apple_nvme_flush_work);

	if (anv->hw->sleep_traced && (!anv->hw->sleep_untested || sleep_untested)) {
		if (anv->hw->sleep_untested)
			dev_warn(anv->dev, "firmware stop for sleep enabled, untested on this SoC\n");
		anv->sleep_registered =
			!apple_sleep_coproc_register(anv->dev, anv->mmio_coproc, true,
						     apple_nvme_sleep_last_stop, anv);
		/* Never idled without its shutdown notification. */
		if (anv->sleep_registered &&
		    apple_sleep_coproc_set_last_check(anv->dev, apple_nvme_sleep_shutdown)) {
			apple_sleep_coproc_unregister(anv->dev);
			anv->sleep_registered = false;
		}
		apple_rtkit_set_warm_epmap_mask(anv->rtk, anv->hw->sleep_epmap_last_mask);
	}

	apple_nvme_set_reset_ready(anv, true);
	nvme_reset_ctrl(&anv->ctrl);
	async_schedule(apple_nvme_async_probe, anv);
	if (anv->hw->panic_quiesce) {
		anv->panic_nb.notifier_call = apple_nvme_panic_notify;
		/* After the other notifiers: the controller may hold their writes. */
		anv->panic_nb.priority = INT_MIN;
		atomic_notifier_chain_register(&panic_notifier_list, &anv->panic_nb);
	}

	return 0;

out_uninit_ctrl:
	nvme_uninit_ctrl(&anv->ctrl);
out_put_ctrl:
	nvme_put_ctrl(&anv->ctrl);
	apple_nvme_detach_genpd(anv);
	return ret;
}

static void apple_nvme_remove(struct platform_device *pdev)
{
	struct apple_nvme *anv = platform_get_drvdata(pdev);

	if (anv->panic_nb.notifier_call)
		atomic_notifier_chain_unregister(&panic_notifier_list, &anv->panic_nb);
	if (anv->m5.registered)
		apple_sleep_coproc_unregister(anv->dev);
	if (apple_nvme_m5_fenced(anv)) {
		WRITE_ONCE(anv->removing, true);
		hrtimer_cancel(&anv->late_cqe_timer);
		guard(mutex)(&anv->disable_lock);
		apple_nvme_m5_fail_locked(anv, -ESHUTDOWN);
		return;
	}
	if (anv->sleep_registered)
		apple_sleep_coproc_unregister(anv->dev);
	WRITE_ONCE(anv->removing, true);
	apple_nvme_set_reset_ready(anv, false);
	nvme_change_ctrl_state(&anv->ctrl, NVME_CTRL_DELETING);
	cancel_work_sync(&anv->recovery_work);
	cancel_work_sync(&anv->ctrl.reset_work);
	nvme_stop_ctrl(&anv->ctrl);
	cancel_delayed_work_sync(&anv->flush_dwork);
	nvme_remove_namespaces(&anv->ctrl);
	hrtimer_cancel(&anv->late_cqe_timer);
	/* A quarantined controller keeps everything it may still DMA into. */
	if (apple_nvme_disable(anv, true))
		return;
	if (anv->ctrl.admin_q && !blk_queue_dying(anv->ctrl.admin_q)) {
		/*
		 * If the controller was reset during removal, it's possible
		 * user requests may be waiting on a stopped queue. Start the
		 * queue to flush these to completion.
		 */
		nvme_unquiesce_admin_queue(&anv->ctrl);
		blk_mq_destroy_queue(anv->ctrl.admin_q);
	}
	nvme_uninit_ctrl(&anv->ctrl);

	/* Post-M4 firmware stays live; see apple_nvme_shutdown(). */
	if (!anv->hw->needs_ioq_registers && apple_rtkit_is_running(anv->rtk)) {
		apple_nvme_rtkit_shutdown(anv);

		writel(0, anv->mmio_coproc + APPLE_ANS_COPROC_CPU_CONTROL);
	}

	WRITE_ONCE(anv->detached, true);
	apple_nvme_detach_genpd(anv);
}

static void apple_nvme_shutdown(struct platform_device *pdev)
{
	struct apple_nvme *anv = platform_get_drvdata(pdev);

	WRITE_ONCE(anv->removing, true);
	if (apple_nvme_m5_fenced(anv)) {
		hrtimer_cancel(&anv->late_cqe_timer);
		guard(mutex)(&anv->disable_lock);
		apple_nvme_m5_fail_locked(anv, -ESHUTDOWN);
		return;
	}
	WRITE_ONCE(anv->final_shutdown, true);
	apple_nvme_set_reset_ready(anv, false);
	flush_delayed_work(&anv->flush_dwork);
	if (apple_nvme_disable(anv, true))
		return;
	cancel_work_sync(&anv->recovery_work);
	cancel_work_sync(&anv->ctrl.reset_work);
	/*
	 * Post-M4 ANS firmware crashes when asked to perform the RTKit shutdown
	 * handshake during final system shutdown, even after all Linux queues are
	 * quiesced and the controller is left enabled. Leave the co-processor
	 * running until the imminent platform reset. The controller queues are
	 * stopped separately; firmware-owned shared buffers remain retained.
	 */
	if (anv->hw->needs_ioq_registers) {
		dev_dbg(anv->dev,
			"post-M4 shutdown: leaving RTKit running for system reset\n");
		return;
	}

	if (apple_rtkit_is_running(anv->rtk)) {
		apple_nvme_rtkit_shutdown(anv);

		writel(0, anv->mmio_coproc + APPLE_ANS_COPROC_CPU_CONTROL);
	}
}

/*
 * macOS sees the firmware report on 68 ms after HELLO. Stop trying once this long has passed
 * since the run bit; no try's handshake wait runs past it.
 */
#define APPLE_NVME_SLEEP_ON_MS	15000
/* Even a late try gets this long, so the whole wait ends within about 16 s. */
#define APPLE_NVME_SLEEP_TRY_MIN_MS	1000

/*
 * After a real sleep ANS has lost power, and its resident firmware restarts once the run bit
 * is set. Measured on macOS under aura, the same in five runs: HELLO first and unprompted,
 * then the endpoint map, the last part answered with endpoint 0x20 only. No endpoint is
 * started and no buffer asked for. About 68 ms later the firmware reports on, and the AP state
 * follows, with the controller's registers reading 0. A refused suspend never told the
 * firmware anything, and takes a reset.
 *
 * The run bit goes in the early phase, so HELLO comes within milliseconds of the wake as on
 * macOS. The wait for on doesn't: macOS rings the SEP a few ms after ANS's HELLO, before ANS
 * reports on, so the reset work waits, after the SEP's own resume has had its turn.
 */
static void apple_nvme_t8122_warm_resume(struct apple_nvme *anv)
{
	void __iomem *control = anv->mmio_coproc + APPLE_ANS_COPROC_CPU_CONTROL;
	int ret;

	if (!xchg(&anv->t8122_warm_sleep, false))
		return;

	/*
	 * A sleep refused before the commit left ANS powered, so a warm
	 * restart without a power cycle can hang; fall back to the cold PMGR
	 * reset path in apple_nvme_reset_work_impl().
	 */
	if (!pm_resume_via_firmware()) {
		WRITE_ONCE(anv->t8122_warm_refused, true);
		WRITE_ONCE(anv->fw_sleep_restart, true);
		return;
	}

	apple_sleep_restore_pins();
	if (anv->sart)
		apple_sart_replay(anv->sart);
	apple_rtkit_set_warm_epmap_mask(anv->rtk, BIT(0));
	anv->sleep_run_time = ktime_get();
	ret = apple_rtkit_sleep_return_start(anv->rtk, control);
	if (ret) {
		dev_err(anv->dev, "ANS warm restart failed: %d\n", ret);
		anv->sleep_failed = true;
	} else {
		WRITE_ONCE(anv->sleep_restarting, true);
	}
}

static int apple_nvme_resume_early(struct device *dev)
{
	struct apple_nvme *anv = dev_get_drvdata(dev);
	void __iomem *control = anv->mmio_coproc + APPLE_ANS_COPROC_CPU_CONTROL;
	int ret;

	if (anv->hw->m5_sleep && anv->m5.registered &&
	    READ_ONCE(anv->m5.phase) != APPLE_M5_ANS_LIVE)
		return apple_nvme_m5_resume_early(anv);

	if (!anv->hw->needs_ioq_registers) {
		apple_nvme_t8122_warm_resume(anv);
		return 0;
	}
	if (!anv->suspended || !anv->sleep_idled)
		return 0;
	anv->sleep_idled = false;
	if (anv->sleep_stop)
		apple_sleep_coproc_set_ready(dev, false);
	if (!pm_resume_via_firmware()) {
		if (apple_sleep_s2idle_ans_failed()) {
			dev_crit(dev, "ANS restart skipped: APCIe/ANS power-up failed\n");
			anv->sleep_failed = true;
			return 0;
		}
		if (anv->sart)
			apple_sart_restore(anv->sart);
	}
	/* Its link doesn't come up with the pins as the sleep left them. */
	apple_sleep_restore_pins();
	/* macOS writes the SART's entries back again right before the run bit. */
	if (anv->sart)
		apple_sart_replay(anv->sart);

	dev_dbg(dev, "ANS: restarting after the sleep, CPU control %#x\n", readl(control));
	anv->sleep_run_time = ktime_get();
	if (pm_resume_via_firmware())
		ret = apple_rtkit_sleep_return_start(anv->rtk, control);
	else
		ret = apple_rtkit_power_cycled_return_start(anv->rtk, control);
	if (ret) {
		dev_crit(dev, "ANS restart after sleep failed: %d\n", ret);
		anv->sleep_failed = true;
		return 0;
	}
	WRITE_ONCE(anv->sleep_restarting, true);

	return 0;
}

/* From the reset work: wait for ANS to report on. False means hold every request. */
static bool apple_nvme_sleep_wait_on(struct apple_nvme *anv)
{
	void __iomem *control = anv->mmio_coproc + APPLE_ANS_COPROC_CPU_CONTROL;
	s64 left;
	int ret;

	do {
		left = APPLE_NVME_SLEEP_ON_MS - ktime_ms_delta(ktime_get(), anv->sleep_run_time);
		left = max_t(s64, left, APPLE_NVME_SLEEP_TRY_MIN_MS);
		ret = apple_rtkit_boot_by(anv->rtk, jiffies + msecs_to_jiffies(left));
		if (ret != -ETIME)
			break;
		dev_warn(anv->dev, "ANS: not on %lld ms after the run bit, waiting again\n",
			 ktime_ms_delta(ktime_get(), anv->sleep_run_time));
	} while (ktime_ms_delta(ktime_get(), anv->sleep_run_time) < APPLE_NVME_SLEEP_ON_MS);

	WRITE_ONCE(anv->sleep_restarting, false);
	if (ret) {
		dev_crit(anv->dev, "ANS did not come back after sleep: %d after %lld ms, CPU control %#x status %#x, crashed %d\n",
			 ret, ktime_ms_delta(ktime_get(), anv->sleep_run_time), readl(control),
			 readl(anv->mmio_coproc + APPLE_ANS_COPROC_CPU_STATUS),
			 apple_rtkit_is_crashed(anv->rtk));
		dev_crit(anv->dev, "holding all I/O: ANS is down after the sleep, reboot to recover\n");
		return false;
	}
	WRITE_ONCE(anv->sleep_restarted, true);
	/* The one line per wake that says ANS is back. */
	dev_info(anv->dev, "ANS: on %lld ms after the run bit, resetting the controller before any I/O\n",
		 ktime_ms_delta(ktime_get(), anv->sleep_run_time));

	return true;
}

static int apple_nvme_resume(struct device *dev)
{
	struct apple_nvme *anv = dev_get_drvdata(dev);

	if (anv->hw->m5_sleep && anv->m5.registered &&
	    READ_ONCE(anv->m5.phase) != APPLE_M5_ANS_LIVE)
		return apple_nvme_m5_resume(anv);

	if (anv->hw->needs_ioq_registers) {
		if (apple_nvme_m5_retained(anv))
			return -EIO;
		if (!anv->suspended)
			return 0;
		if (anv->sleep_stop)
			apple_sleep_coproc_set_ready(dev, false);
		if (anv->s2idle_power_off) {
			apple_sleep_s2idle_arm_ans(dev, false);
			if (anv->sart)
				apple_sart_discard_early(anv->sart);
			anv->s2idle_power_off = false;
		}
		anv->sleep_idled = false;
		anv->sleep_stop = false;
		/*
		 * Hold every request rather than fail it: the queues stay frozen and quiesced
		 * from the suspend, so nothing reaches a controller that isn't there and no
		 * filesystem sees a write error. Only a reboot brings ANS back from this.
		 */
		if (READ_ONCE(anv->sleep_failed)) {
			dev_crit(dev, "holding all I/O: ANS is down after the sleep, reboot to recover\n");
			return 0;
		}
		/* The reset work waits for ANS first, if it's still coming up. */
		WRITE_ONCE(anv->suspended, false);
		return nvme_try_sched_reset(&anv->ctrl);
	}
	if (anv->hw->warm_sleep) {
		apple_nvme_t8122_warm_resume(anv);
		if (READ_ONCE(anv->sleep_failed)) {
			dev_crit(dev, "holding all I/O: ANS is down after the sleep, reboot to recover\n");
			return 0;
		}
	} else {
		/*
		 * A firmware sleep took ANS's power: the reset work starts it from that power-on.
		 * A sleep that didn't happen after ANS was idled for it leaves it idle with its
		 * SART gated: the same start, from its reset, with the SART's entries written back.
		 */
		if (anv->rtk && (pm_resume_via_firmware() || anv->fw_sleep_idled))
			WRITE_ONCE(anv->fw_sleep_restart, true);
		anv->fw_sleep_idled = false;
	}
	return nvme_reset_ctrl(&anv->ctrl);
}

/*
 * The ANS stays up across system sleep on post-M4 hardware, and it keeps
 * using its PCIe link while it runs. genpd, however, switches a domain off
 * in the noirq phase once every device attached to it has suspended, no
 * matter what runtime PM says. Put the devices that hold the controller's
 * domains on the awake path so that genpd leaves those domains powered
 * until resume.
 */
static void apple_nvme_keep_link_powered(struct apple_nvme *anv)
{
	int i;

	/* A single domain is attached to the controller device itself. */
	if (anv->pd_count <= 1) {
		device_set_awake_path(anv->dev);
		return;
	}

	for (i = 0; i < anv->pd_count; i++)
		device_set_awake_path(anv->pd_dev[i]);
}

/*
 * What is written has to be on flash before power goes: an fsynced overwrite is
 * known to revert after an abrupt reset on these controllers unless flushed.
 */
static int apple_nvme_sleep_flush(struct apple_nvme *anv)
{
	struct nvme_ctrl *ctrl = &anv->ctrl;
	struct nvme_ns *ns;
	int srcu_idx, ret = 0;

	srcu_idx = srcu_read_lock(&ctrl->srcu);
	list_for_each_entry_srcu(ns, &ctrl->namespaces, list,
				 srcu_read_lock_held(&ctrl->srcu)) {
		struct nvme_command c = { };

		if (ns->head->ns_id > anv->hw->sleep_flush_max_nsid)
			continue;

		c.common.opcode = nvme_cmd_flush;
		c.common.nsid = cpu_to_le32(ns->head->ns_id);
		ret = nvme_submit_sync_cmd(ns->queue, &c, NULL, 0);
		if (ret)
			break;
	}
	srcu_read_unlock(&ctrl->srcu, srcu_idx);

	return ret;
}

static bool apple_nvme_sleep_wanted(struct apple_nvme *anv)
{
	return anv->sleep_registered &&
	       pm_suspend_target_state == PM_SUSPEND_MEM && pm_suspend_via_firmware() &&
	       nvme_ctrl_state(&anv->ctrl) == NVME_CTRL_LIVE && anv->owns_rtkit &&
	       apple_rtkit_is_running(anv->rtk);
}

static bool apple_nvme_s2idle_power_off_wanted(struct apple_nvme *anv)
{
	return READ_ONCE(s2idle_power_off) && anv->sleep_registered &&
	       anv->hw->sleep_traced && anv->hw->sleep_shn &&
	       pm_suspend_target_state == PM_SUSPEND_TO_IDLE && !pm_suspend_via_firmware() &&
	       nvme_ctrl_state(&anv->ctrl) == NVME_CTRL_LIVE && anv->owns_rtkit &&
	       apple_rtkit_is_running(anv->rtk) &&
	       apple_sleep_s2idle_can_power_off_ans();
}

/*
 * As macOS sends it, from its power-state change during the device suspend: the shutdown
 * notification, waited for with interrupts on for as long as macOS allows (35 s). The
 * controller can take seconds to save its context (1.7 s in one macOS sleep). A sleep
 * refused later finds it shut down, and resume's controller reset takes it back.
 */
#define APPLE_ANS_SLEEP_SHN_MACOS_TIMEOUT_US (35 * USEC_PER_SEC)

static int apple_nvme_sleep_send_shn(struct apple_nvme *anv)
{
	ktime_t start = ktime_get();
	u32 csts;
	s64 us;
	int ret;

	anv->ctrl.ctrl_config &= ~NVME_CC_SHN_MASK;
	anv->ctrl.ctrl_config |= anv->hw->sleep_shn;
	writel(anv->ctrl.ctrl_config, anv->mmio_nvme + NVME_REG_CC);
	ret = readl_poll_timeout(anv->mmio_nvme + NVME_REG_CSTS, csts,
				 (csts & NVME_CSTS_SHST_MASK) == NVME_CSTS_SHST_CMPLT,
				 1000, APPLE_ANS_SLEEP_SHN_MACOS_TIMEOUT_US);
	us = ktime_us_delta(ktime_get(), start);
	if (ret)
		dev_err(anv->dev, "shutdown notification failed after %lld ms: CSTS %#x\n",
			div_s64(us, USEC_PER_MSEC), csts);
	else if (us > USEC_PER_SEC)
		dev_info(anv->dev, "shutdown notification took %lld ms\n", div_s64(us, USEC_PER_MSEC));
	return ret;
}

static int apple_nvme_suspend(struct device *dev)
{
	struct apple_nvme *anv = dev_get_drvdata(dev);
	bool s2idle_pwroff = false;
	bool do_shn = false;
	int ret;

	if (anv->hw->m5_sleep && pm_suspend_target_state == PM_SUSPEND_MEM &&
	    pm_suspend_via_firmware())
		return apple_nvme_m5_prepare(anv);

	if (anv->hw->needs_ioq_registers) {
		/* A sleep right after a wake, as from a dark wake: let that reset finish first. */
		flush_work(&anv->ctrl.reset_work);
		anv->sleep_stop = apple_nvme_sleep_wanted(anv);
		anv->s2idle_power_off = false;
		s2idle_pwroff = !anv->sleep_stop && apple_nvme_s2idle_power_off_wanted(anv);
		do_shn = anv->sleep_stop || s2idle_pwroff;
		anv->sleep_idled = false;
		anv->sleep_failed = false;
		anv->sleep_restarted = false;
		if (do_shn) {
			ret = apple_nvme_sleep_flush(anv);
			if (ret) {
				dev_err(dev, "refusing to sleep: flush failed: %d\n", ret);
				anv->sleep_stop = false;
				return -EIO;
			}
		}
		if (!nvme_change_ctrl_state(&anv->ctrl, NVME_CTRL_RESETTING)) {
			anv->sleep_stop = false;
			return -EBUSY;
		}
		WRITE_ONCE(anv->suspended, true);
	}
	if (do_shn) {
		anv->sleep_failed = apple_nvme_sleep_quiesce(anv);
	} else {
		ret = apple_nvme_disable(anv, true);
		if (ret)
			return ret;
	}
	/*
	 * Only the NVMe controller was disabled. Its owned RTKit session stays
	 * live, so resume rebuilds queues without clearing CPU_CONTROL.RUN.
	 */
	if (anv->hw->needs_ioq_registers) {
		cancel_work_sync(&anv->recovery_work);
		apple_nvme_keep_link_powered(anv);
		if (anv->sleep_failed) {
			/* Requests are stuck, so bring it back and refuse. */
			dev_err(dev, "refusing to sleep: NVMe didn't quiesce\n");
			anv->sleep_failed = false;
			anv->sleep_stop = false;
			WRITE_ONCE(anv->suspended, false);
			nvme_try_sched_reset(&anv->ctrl);
			return -EIO;
		}
		if (do_shn && apple_nvme_sleep_send_shn(anv)) {
			dev_err(dev, "refusing to sleep: NVMe shutdown notification didn't complete\n");
			anv->sleep_stop = false;
			WRITE_ONCE(anv->suspended, false);
			nvme_try_sched_reset(&anv->ctrl);
			return -EIO;
		}
		if (anv->sleep_stop) {
			apple_sleep_coproc_set_ready(dev, true);
			dev_dbg(dev, "NVMe suspended for a sleep\n");
		} else if (s2idle_pwroff) {
			if (anv->sart)
				apple_sart_save_now(anv->sart);
			anv->s2idle_power_off = true;
			apple_sleep_s2idle_arm_ans(dev, true);
			dev_dbg(dev, "NVMe armed for s2idle ANS power-off\n");
		}
		return 0;
	}

	if (apple_rtkit_is_running(anv->rtk)) {
		if (anv->hw->warm_sleep &&
		    pm_suspend_target_state == PM_SUSPEND_MEM &&
		    pm_suspend_via_firmware() &&
		    !apple_sleep_dry_run()) {
			anv->sleep_failed = false;
			anv->sleep_restarted = false;
			/*
			 * In IDLE, ANS gates its SART. A sleep refused after this
			 * restarts it cold, as after a firmware sleep: keep the
			 * SART's entries and the word that gates it for that.
			 */
			anv->sart_power = readl(anv->mmio_nvme + APPLE_ANS_SART_POWER);
			if (anv->sart)
				apple_sart_save_now(anv->sart);
			ret = apple_rtkit_idle(anv->rtk);
			if (ret) {
				dev_err(dev, "ANS warm idle failed: %d\n", ret);
				/* No resume follows: drop the snapshot, it's still live. */
				if (anv->sart)
					apple_sart_restore_early(anv->sart);
				return ret;
			}
			writel(0, anv->mmio_coproc + APPLE_ANS_COPROC_CPU_CONTROL);
			WRITE_ONCE(anv->t8122_warm_sleep, true);
			return 0;
		}
		if (!anv->hw->warm_sleep &&
		    pm_suspend_target_state == PM_SUSPEND_MEM &&
		    pm_suspend_via_firmware()) {
			/*
			 * A firmware sleep takes ANS's power. ANS is put in IDLE, both
			 * the AP's state and its own, as for a sleep it is woken from:
			 * after its power-on it then brings its flash links back itself.
			 * In IDLE it gates its SART, so the SART's entries and the word
			 * that gates it are read before that.
			 *
			 * An idled ANS keeps its state, and after the wake it goes on
			 * writing to the buffers it was given without asking for them
			 * again. They stay allocated and in the SART: only the session's
			 * handshake state is reset.
			 */
			anv->sart_power = readl(anv->mmio_nvme + APPLE_ANS_SART_POWER);
			if (anv->sart)
				apple_sart_save_now(anv->sart);
			anv->fw_sleep_idled = true;
			ret = apple_rtkit_idle(anv->rtk);
			if (!ret)
				ret = apple_rtkit_reinit_retaining_buffers(anv->rtk);
		} else {
			ret = apple_nvme_rtkit_shutdown(anv);
		}

		writel(0, anv->mmio_coproc + APPLE_ANS_COPROC_CPU_CONTROL);
		/* Refused here, so no resume follows: ANS starts again now, from its reset. */
		if (ret && anv->fw_sleep_idled) {
			anv->fw_sleep_idled = false;
			WRITE_ONCE(anv->fw_sleep_restart, true);
			nvme_reset_ctrl(&anv->ctrl);
		}
	}

	return ret;
}

/* Only T6050's firmware sleep, prepared at .suspend, does anything here. */
static int apple_nvme_suspend_late(struct device *dev)
{
	struct apple_nvme *anv = dev_get_drvdata(dev);

	if (anv->hw->m5_sleep && anv->m5.registered &&
	    READ_ONCE(anv->m5.phase) == APPLE_M5_ANS_PREPARED)
		return apple_nvme_m5_suspend_late(anv);
	return 0;
}

/*
 * Hibernation restore on post-M4 through a boot. The machine cold-booted since .freeze:
 * the boot firmware restarted ANS, the boot stages kept it running, and the
 * resume kernel adopted that session to read the image (its own queues, and
 * its .freeze cleared CC.EN before jumping here). anv->rtk therefore
 * describes a firmware instance that no longer exists, and the live session
 * on the mailbox has never been adopted by this kernel. Unlike
 * apple_nvme_can_adopt_rtkit(), accept a disabled controller: it was just
 * disabled below, and RUN + BOOT_STATUS_OK + !CFS are what survive.
 */
static bool apple_nvme_can_adopt_restored_rtkit(struct apple_nvme *anv)
{
	u32 csts;

	if (!(readl(anv->mmio_coproc + APPLE_ANS_COPROC_CPU_CONTROL) &
	      APPLE_ANS_COPROC_CPU_CONTROL_RUN) ||
	    readl(anv->mmio_nvme + APPLE_ANS_BOOT_STATUS) != APPLE_ANS_BOOT_STATUS_OK)
		return false;
	csts = readl(anv->mmio_nvme + NVME_REG_CSTS);
	if (csts & NVME_CSTS_CFS)
		return false;
	return !(readl(anv->mmio_nvme + NVME_REG_CC) & NVME_CC_ENABLE) &&
	       !(csts & NVME_CSTS_RDY);
}

static int apple_nvme_restore_post_m4(struct apple_nvme *anv)
{
	struct apple_rtkit *rtk;
	int ret;

	guard(mutex)(&anv->disable_lock);
	if (READ_ONCE(anv->quarantined))
		return -EIO;
	dev_dbg(anv->dev,
		"hibernation restore: CPU_CONTROL=%#x BOOT_STATUS=%#x CC=%#x CSTS=%#x\n",
		readl(anv->mmio_coproc + APPLE_ANS_COPROC_CPU_CONTROL),
		readl(anv->mmio_nvme + APPLE_ANS_BOOT_STATUS),
		readl(anv->mmio_nvme + NVME_REG_CC),
		readl(anv->mmio_nvme + NVME_REG_CSTS));

	/*
	 * Stop the controller first: until CC.EN is clear the firmware may
	 * still fetch from the resume kernel's queues, whose memory is now
	 * this kernel's. This is the owned-session reset path.
	 */
	ret = apple_nvme_disable_locked(anv, false);
	if (ret)
		return ret;

	/*
	 * Our firmware instance ended with the power-off. No shutdown
	 * handshake: the new instance would receive it. Shared buffers are
	 * retained as in apple_nvme_free_rtkit().
	 */
	apple_nvme_set_reset_ready(anv, false);
	apple_rtkit_free_retaining_buffers(anv->rtk);
	anv->rtk = NULL;
	anv->owns_rtkit = false;

	if (!apple_nvme_can_adopt_restored_rtkit(anv)) {
		dev_err(anv->dev, "hibernation restore: no adoptable ANS session\n");
		apple_nvme_quarantine(anv, -EIO);
		return -EIO;
	}

	/* Publish admission before the initializer enables mailbox RX. */
	anv->inherited_rtkit = true;
	rtk = apple_rtkit_init_adopted(anv->dev, anv, NULL, 0,
				       &apple_nvme_rtkit_ops);
	if (IS_ERR(rtk)) {
		ret = PTR_ERR(rtk);
		dev_err(anv->dev, "hibernation restore: RTKit init failed: %d\n", ret);
		apple_nvme_quarantine(anv, ret);
		return ret;
	}
	anv->rtk = rtk;
	ret = apple_rtkit_adopt_running(rtk);
	if (ret) {
		dev_err(anv->dev, "hibernation restore: RTKit adoption failed: %d\n", ret);
		apple_nvme_quarantine(anv, ret);
		return ret;
	}
	/* Owned: reset_work takes the live-session path, as after s2idle. */
	anv->owns_rtkit = true;
	apple_nvme_set_reset_ready(anv, true);
	dev_info(anv->dev,
		 "hibernation restore: adopted the boot loader's ANS session\n");
	return 0;
}

static int apple_nvme_restore(struct device *dev)
{
	struct apple_nvme *anv = dev_get_drvdata(dev);
	int ret;

	/*
	 * From the loading kernel (test_resume) the controller is as its
	 * .freeze left it, disabled with the session kept: a resume.
	 */
	if (anv->hw->needs_ioq_registers && pm_hibernate_restored_cold()) {
		ret = apple_nvme_restore_post_m4(anv);
		if (ret)
			return ret;
	}
	return apple_nvme_resume(dev);
}

/*
 * freeze and poweroff disable the controller and keep the session, like
 * suspend; thaw (image not written) is a resume. Only restore differs. The
 * late suspend sends T6050's firmware sleep notification only when .suspend
 * prepared it, and the early resume restarts ANS only after a firmware-driven
 * suspend idled it.
 */
static const struct dev_pm_ops apple_nvme_pm_ops = {
	.suspend = pm_sleep_ptr(apple_nvme_suspend),
	.resume = pm_sleep_ptr(apple_nvme_resume),
	.freeze = pm_sleep_ptr(apple_nvme_suspend),
	.thaw = pm_sleep_ptr(apple_nvme_resume),
	.poweroff = pm_sleep_ptr(apple_nvme_suspend),
	.restore = pm_sleep_ptr(apple_nvme_restore),
	LATE_SYSTEM_SLEEP_PM_OPS(apple_nvme_suspend_late, apple_nvme_resume_early)
};

static const struct apple_nvme_hw apple_nvme_t8015_hw = {
	.has_lsq_nvmmu = false,
	.has_queue_count = true,
	.max_queue_depth = 16,
};

static const struct apple_nvme_hw apple_nvme_t8103_hw = {
	.ns_features = BLK_FEAT_INLINE_CRYPT_WRITES,
	.has_lsq_nvmmu = true,
	.has_queue_count = true,
	.max_queue_depth = 64,
};

static const struct apple_nvme_hw apple_nvme_t8122_hw = {
	.has_lsq_nvmmu = true,
	.has_queue_count = true,
	.warm_sleep = true,
	.max_queue_depth = 64,
};

/*
 * The post-M4 (T8132 and later) I/O queue setup follows Yureka Lilian's T8132
 * support in m1n1 (commit 53f8ee9b54ba, "nvme: support T8132").
 */
static const struct apple_nvme_hw apple_nvme_t8132_hw = {
	.has_lsq_nvmmu = true,
	.has_separate_nvmmu = true,
	.needs_ioq_registers = true,
	.cold_reset = true,
	.max_queue_depth = 64,
	/* T8140's values: T8132's sleep path hasn't been traced. */
	.sleep_traced = true,
	.sleep_epmap_last_mask = BIT(0),
	.sleep_flush_max_nsid = 1,
	.sleep_shn = NVME_CC_SHN_MASK,
};

static const struct apple_nvme_hw apple_nvme_t8140_hw = {
	.has_lsq_nvmmu = true,
	.has_separate_nvmmu = true,
	.needs_ioq_registers = true,
	.max_queue_depth = 64,
	.sleep_traced = true,
	.sleep_epmap_last_mask = BIT(0),
	.sleep_flush_max_nsid = 1,
	.sleep_shn = NVME_CC_SHN_MASK,
};

/*
 * T8142 (M5) is laid out like T8140; the final shutdown sends SHN, as on
 * every post-M4 controller.
 */
static const struct apple_nvme_hw apple_nvme_t8142_hw = {
	.has_lsq_nvmmu = true,
	.has_separate_nvmmu = true,
	.needs_ioq_registers = true,
	.max_queue_depth = 64,
	/* T8140's values, as T8132 runs them; through deep sleeps on J813 and J815. */
	.sleep_traced = true,
	.sleep_epmap_last_mask = BIT(0),
	.sleep_flush_max_nsid = 1,
	.sleep_shn = NVME_CC_SHN_MASK,
};

/*
 * T6040 (M4 Pro) with the 26.x ANS firmware: the T8132 controller, but the
 * "nvme" register block ends at 0x10000 and the linear submission queue
 * doorbells are in the NVMMU block. APST has never been run on it.
 */
static const struct apple_nvme_hw apple_nvme_t6040_hw = {
	.has_lsq_nvmmu = true,
	.has_separate_nvmmu = true,
	.needs_ioq_registers = true,
	.lsq_in_nvmmu = true,
	.max_queue_depth = 64,
	/* ANS takes part in a firmware sleep, whole endpoint map echoed. */
	.sleep_traced = true,
	.sleep_flush_max_nsid = 1,
	.sleep_shn = NVME_CC_SHN_MASK,
	.panic_quiesce = true,
	.quirks = NVME_QUIRK_NO_APST,
};

/*
 * T6050 (M5 family, including J714s M5 Pro) ANS on bare metal: T6040's split layout (a 64 KiB "nvme"
 * block, a separate NVMMU, linear submission queues), 64 queue entries. Like
 * every post-M4 ANS without cold_reset it is never reset through PMGR, so no
 * reset is named.
 */
static const struct apple_nvme_hw apple_nvme_t6050_hw = {
	.m5_sleep = &apple_nvme_t6050_sleep_policy,
	.has_lsq_nvmmu = true,
	.has_separate_nvmmu = true,
	.needs_ioq_registers = true,
	.lsq_in_nvmmu = true,
	.reset_optional = true,
	.max_queue_depth = 64,
	.quirks = NVME_QUIRK_NO_APST,
};

/*
 * T8152 uses the post-M4 queue setup, but its NVMe registers and NVMMU share
 * one window (0x325cc0000 on J873) like T8103, with the secure register
 * layout. There is no T8152 PMGR driver yet, so the controller has no reset
 * line in the DT.
 */
static const struct apple_nvme_hw apple_nvme_t8152_hw = {
	.has_lsq_nvmmu = true,
	.needs_ioq_registers = true,
	.reset_optional = true,
	.secure_reg_layout = true,
	.shutdown_notify = true,
	.max_queue_depth = 64,
	/* Derived from T8142; verified across committed deep-sleep cycles on J873g. */
	.sleep_traced = true,
	.sleep_epmap_last_mask = BIT(0),
	.sleep_flush_max_nsid = 1,
	.sleep_shn = NVME_CC_SHN_MASK,
};

static const struct of_device_id apple_nvme_of_match[] = {
	{ .compatible = "apple,t6030-nvme-ans3", .data = &apple_nvme_t8122_hw },
	{ .compatible = "apple,t6031-nvme-ans2", .data = &apple_nvme_t8122_hw },
	{ .compatible = "apple,t6041-nvme-ans2", .data = &apple_nvme_t6040_hw },
	{ .compatible = "apple,t6050-nvme-ans2", .data = &apple_nvme_t6050_hw },
	{ .compatible = "apple,t8015-nvme-ans2", .data = &apple_nvme_t8015_hw },
	{ .compatible = "apple,t8103-nvme-ans2", .data = &apple_nvme_t8103_hw },
	{ .compatible = "apple,t8122-nvme-ans2", .data = &apple_nvme_t8122_hw },
	{ .compatible = "apple,t8132-nvme-ans2", .data = &apple_nvme_t8132_hw },
	{ .compatible = "apple,t8140-nvme-ans2", .data = &apple_nvme_t8140_hw },
	{ .compatible = "apple,t8142-nvme-ans2", .data = &apple_nvme_t8142_hw },
	{ .compatible = "apple,t8152-nvme-ans2", .data = &apple_nvme_t8152_hw },
	{ .compatible = "apple,nvme-ans2", .data = &apple_nvme_t8103_hw },
	{},
};
MODULE_DEVICE_TABLE(of, apple_nvme_of_match);

static struct platform_driver apple_nvme_driver = {
	.driver = {
		.name = "nvme-apple",
		.of_match_table = apple_nvme_of_match,
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
		.pm = pm_sleep_ptr(&apple_nvme_pm_ops),
	},
	.probe = apple_nvme_probe,
	.remove = apple_nvme_remove,
	.shutdown = apple_nvme_shutdown,
};

static int __init apple_nvme_init(void)
{
	int ret;

	apple_nvme_fault_init();
	ret = platform_driver_register(&apple_nvme_driver);
	if (ret)
		apple_nvme_fault_exit();
	return ret;
}
module_init(apple_nvme_init);

static void __exit apple_nvme_exit(void)
{
	platform_driver_unregister(&apple_nvme_driver);
	apple_nvme_fault_exit();
}
module_exit(apple_nvme_exit);

#if IS_ENABLED(CONFIG_NVME_APPLE_KUNIT_TEST)
#include "apple-kunit.c"
#endif

MODULE_AUTHOR("Sven Peter <sven@svenpeter.dev>");
MODULE_DESCRIPTION("Apple ANS NVM Express device driver");
MODULE_LICENSE("GPL");
