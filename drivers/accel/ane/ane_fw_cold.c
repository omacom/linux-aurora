// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Shared firmware backend. H17 is the first measured cold power provider. */
#include <crypto/sha2.h>
#include <drm/drm_mm.h>
#include <linux/crash_dump.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/dma-map-ops.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iommu.h>
#include <linux/iopoll.h>
#include <linux/kexec.h>
#include <linux/list.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/of_address.h>
#include <linux/of_device.h>
#include <linux/of_irq.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/scatterlist.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/soc/apple/ane.h>
#include <linux/soc/apple/clpc.h>
#include <linux/soc/apple/sleep.h>
#include <linux/suspend.h>
#include <linux/vmalloc.h>
#include <linux/wait.h>

#include "ane_fw_cold.h"
#include "ane_fw_pages.h"
#include "ane_fw_protocol.h"
#include "ane_fw_sleep.h"
#include "ane_h16_accel.h"

#define ANE_FW_POOL_DVA 0x10000384000ULL
#define ANE_FW_IPC_DVA 0x100003d0000ULL
#define ANE_FW_HEAP_DVA 0x100003e4000ULL
#define ANE_FW_ALLOC_DVA 0x10001300000ULL
/* SHAREDMALLOC and program mappings: DVAs from ANE_FW_ALLOC_DVA on. */
#define ANE_FW_WINDOW (4ULL * SZ_1G)
/* ane_fw_alloc_mem(): a DVA range from the window. */
#define ANE_FW_WINDOW_ANY U64_MAX
#define ANE_FW_TIMEOUT_NS (3ULL * NSEC_PER_SEC)

enum ane_fw_stage {
	ANE_STAGE_UNVERIFIED,
	ANE_STAGE_PROBED,
	ANE_STAGE_MAPPED,
	ANE_STAGE_BOOTED,
	ANE_STAGE_STARTUP,
	ANE_STAGE_PROGRAM,
	ANE_STAGE_QUARANTINED,
};

struct ane_fw_mapping {
	struct list_head list;
	struct ane_fw_surface surface;
	dma_addr_t physical;
	/* The DVA range, for a mapping in the window. */
	struct drm_mm_node node;
	/*
	 * A cached surface: discontiguous pages (ane_fw_pages_alloc()), mapped
	 * through b->memory for cache maintenance and at consecutive DVAs.
	 */
	struct page **pages;
	struct sg_table sgt;
	bool dma_mapped;
};

struct ane_fw_peer_map {
	struct list_head node;
	/* The peer's surface ID; 0 for its rings and networks, freed on detach. */
	u32 id;
	u64 dva;
	size_t size;
	struct drm_mm_node range;
	struct page **pages;
	unsigned int npages;
	void (*put_surface)(void *ctx, u32 id);
	void *peer_ctx;
};

struct ane_fw_backend {
	struct platform_device *pdev;
	const struct ane_fw_platform *soc;
	void __iomem *engine, *pmgr, *gate, *mbox, *dart[ANE_FW_DARTS_MAX];
	/* The optional "xl" window (soc->xl_reg_size), or NULL. */
	void __iomem *xl;
	/* Post-office RTKit management mailbox state (T8152). */
	struct ane_fw_rtk rtk;
	struct {
		u64 word0, word1;
	} mbox_tx[16];
	u32 mbox_tx_read, mbox_tx_write;
	bool rtk_failed;
	/* Mapped register windows, for the MMIO trace hook. */
	struct {
		void __iomem *base;
		phys_addr_t pa;
		resource_size_t size;
	} window[4 + ANE_FW_DARTS_MAX];
	struct device *power, *memory;
	struct iommu_domain *domain;
	struct ane_fw_transport transport;
	int irq;
	/* Protects irq_wait, irq_armed, irq_seq and irq counters. */
	spinlock_t irq_lock;
	wait_queue_head_t irq_wq;
	bool irq_wait;
	bool irq_armed;
	unsigned long irq_seq;
	u64 irq_wakeups;
	u64 irq_timeouts;
	/* Programs and their ABI 3 node, after the program stage. */
	struct ane_h16_session session;
	struct apple_clpc_ane *clpc;
	struct ane_fw_surface pool, ipc, heap;
	/*
	 * For the cold boot after system sleep: the private TEXT/DATA copies,
	 * the reserved preload they came from (no-map and untouched, since the
	 * firmware runs from the copies), the digest DATA had, the heap tail.
	 */
	struct ane_fw_surface preload[2], heap_tail;
	u64 preload_phys[2];
	u8 text_digest[SHA256_DIGEST_SIZE], data_digest[SHA256_DIGEST_SIZE];
	/* Powered down for system sleep; a (cold or warm) boot is due. */
	bool slept;
	/*
	 * Parked: powered off with no firmware, as macOS keeps it without a
	 * client, until a request brings it up (ane_fw_session_wake()).
	 */
	bool parked;
	/* Between PM_SUSPEND_PREPARE and PM_POST_SUSPEND. */
	bool in_sleep;
	/* The last cold boot after sleep: firmware ready, first replay, count. */
	u64 resume_ready_ns, resume_first_ns;
	unsigned int resume_replayed;
	/*
	 * EXCLAVE_MODE_STOP completed in this firmware boot: the warm boots
	 * keep the firmware out of Exclave mode. Cleared by every cold boot.
	 */
	bool exclave_mode_stopped;
	/* The bound device holds ANE_SYS for a hand-off until the bring-up does. */
	bool bind_held;
	/* SET_SNE_PMU_BASE2 completed in this firmware boot. */
	bool pmu_base_set;
	/* The engine's own ANE_SYS reference (b->power) is held. */
	bool power_ref;
	/*
	 * In a runtime PM callback of b->power: genpd has ANE_SYS on (resume)
	 * or turns it off after the callback (suspend), so the power steps
	 * take and drop no reference of their own.
	 */
	bool in_rpm;
	struct list_head mappings;
	/* Serialize stage changes, command publication and retained lifetimes. */
	struct mutex lock;
	struct notifier_block pm_notifier;
	/*
	 * genpd's own ANE_SYS power transitions, which during system sleep
	 * happen only in the noirq phase: counted, with the PMGR state read
	 * back at each, so a wake can say whether the domain really went off.
	 */
	struct notifier_block genpd_nb;
	bool genpd_nb_added;
	unsigned int sys_offs, sys_ons;
	u32 sys_off_pmgr, sys_on_pmgr;
	u64 sys_off_at, sys_off_ns;
	struct ane_fw_cold_state cold;
	u64 ranges[ANE_FW_DAPF_MAX * 2];
	/*
	 * The DVA window and the mappings list. Program mappings come and go
	 * under the session lock while the engine is up; the others are made
	 * with the session closed.
	 */
	struct drm_mm dva_window;
	struct mutex window_lock;
	enum ane_fw_stage stage;
	bool retained;
	/* Brings the engine up to the program stage after a loader hand-off. */
	struct work_struct start;
	/* ANE_SYS and the child power states are on: the engine is readable. */
	bool powered;
	/*
	 * Recovery of a session quarantined by a hung request (ane_fw_hung()):
	 * at runtime by the recover work, else by the next system sleep.
	 * hung_down: the quarantined engine was powered off under its firmware;
	 * from then on genpd's next ANE_SYS OFF, with the PMGR actual state off,
	 * sets hung_off (ane_fw_genpd_event()), the proof the firmware is gone.
	 */
	struct delayed_work recover;
	bool hung_down, hung_off;
	/* Boot time of the OFF that set hung_off. */
	u64 hung_off_at;
	/* Runtime recoveries, limited (ane_fw_recover_admit()); under lock. */
	struct ane_fw_recover_limit recover_limit;
	/* A power-down outside a sleep: a stuck power word cannot wait for one. */
	bool runtime_off;
	u64 recoveries, recover_failures, recover_limited;
	/*
	 * The ISP's peer endpoint while attached; peer_maps/peer_stale under
	 * window_lock, with peer_stale_lock serializing stale drain against
	 * ane_fw_cold_peer_release() across both b->lock and session.lock paths.
	 */
	struct mutex peer_stale_lock;
	struct apple_ane_peer peer;
	struct ane_h16_endpoint peer_ep;
	struct list_head peer_maps;
	struct list_head peer_stale;
	struct work_struct peer_work;
	bool peer_on;
	u32 peer_mcache;
	bool peer_mcache_ready;
};

/* One ANE per SoC. The observer exists before platform driver registration:
 * the platform bus would otherwise resume genpd and attach DMA before probe.
 */
static struct ane_fw_backend *ane_backend;
/* The H17 platform device, bound by ane_fw_staged_bind(). */
static struct device *ane_fw_bound_dev;

/* The bring-up holds ANE_SYS itself now: drop the bind's hand-off reference. */
static void ane_fw_bind_release(struct ane_fw_backend *b)
{
	if (!b->bind_held)
		return;
	b->bind_held = false;
	pm_runtime_put(&b->pdev->dev);
}

/*
 * Every register access of this backend goes through these helpers, so a
 * debug build can log the physical address of each access before it is
 * made. The hook is empty here.
 */
static inline void ane_fw_trace(struct ane_fw_backend *b, char op, const void __iomem *a,
				u64 value)
{
}

static u32 ane_rd32(struct ane_fw_backend *b, const void __iomem *a)
{
	ane_fw_trace(b, 'r', a, 0);
	return readl(a);
}

static u64 ane_rd64(struct ane_fw_backend *b, const void __iomem *a)
{
	ane_fw_trace(b, 'R', a, 0);
	return readq(a);
}

static void ane_wr32(struct ane_fw_backend *b, u32 value, void __iomem *a)
{
	ane_fw_trace(b, 'w', a, value);
	writel(value, a);
}

static void ane_wr64(struct ane_fw_backend *b, u64 value, void __iomem *a)
{
	ane_fw_trace(b, 'W', a, value);
	writeq(value, a);
}

static int ane_poll32(struct ane_fw_backend *b, void __iomem *a, u32 mask, u32 want,
		      unsigned long sleep_us, u64 timeout_us)
{
	u32 value;

	ane_fw_trace(b, 'p', a, want);
	return readl_poll_timeout(a, value, (value & mask) == want, sleep_us, timeout_us);
}
static struct kexec_blocker ane_fw_kexec = {
	.users = ATOMIC_INIT(0),
	.reason = "ANE firmware retains private DMA mappings until hardware reset",
};

/* Engines that park have their power held by runtime PM between requests. */
static bool ane_fw_rpm(const struct ane_fw_backend *b)
{
	return b->soc->macos_sleep;
}

static irqreturn_t ane_fw_irq(int irq, void *data)
{
	struct ane_fw_backend *b = data;

	scoped_guard(spinlock_irqsave, &b->irq_lock) {
		if (b->irq_armed) {
			disable_irq_nosync(irq);
			b->irq_armed = false;
		}
		WRITE_ONCE(b->irq_seq, b->irq_seq + 1);
	}
	wake_up(&b->irq_wq);
	if (READ_ONCE(b->peer_on))
		queue_work(system_highpri_wq, &b->peer_work);
	return IRQ_HANDLED;
}

static void ane_fw_irq_wait_set(struct ane_fw_backend *b, bool on)
{
	if (b->irq < 0 || b->soc->irq_role != ANE_FW_IRQ_CHANNELS)
		return;
	scoped_guard(spinlock_irqsave, &b->irq_lock) {
		WRITE_ONCE(b->irq_wait, on);
		if (!on && b->irq_armed) {
			b->irq_armed = false;
			disable_irq_nosync(b->irq);
		}
	}
	if (!on)
		synchronize_irq(b->irq);
}

static int ane_fw_quarantine(struct ane_fw_backend *b, int error)
{
	unsigned int i;

	ane_fw_irq_wait_set(b, false);
	b->stage = ANE_STAGE_QUARANTINED;
	dev_err(&b->pdev->dev, "ANE quarantined (%d); mappings and power retained, reboot required\n",
		error);
	/* Runtime PM held a powered engine between requests: pin it on. */
	if (ane_fw_rpm(b) && b->powered && !b->power_ref) {
		pm_runtime_get_noresume(&b->pdev->dev);
		b->power_ref = true;
	}
	/* The engine and DARTs are only readable once powered. */
	if (!b->powered)
		return error;
	for (i = 0; i < 8; i++)
		dev_info(&b->pdev->dev, "scratch%u=%#x\n", i,
			 ane_rd32(b, b->engine + b->soc->scratch + i * 4));
	for (i = 0; i < ane_fw_dart_count(b->soc); i++)
		dev_info(&b->pdev->dev, "DART%u error=%#x address=%#x:%#x\n", i,
			 ane_rd32(b, b->dart[i] + 0x100), ane_rd32(b, b->dart[i] + 0x174),
			 ane_rd32(b, b->dart[i] + 0x170));
	return error;
}

bool ane_fw_raw_boot(void)
{
	struct device_node *chosen __free(device_node) = of_find_node_by_path("/chosen");
	const char *evidence;

	return chosen && !of_property_read_string(chosen, "apple,ane-cold-boot", &evidence) &&
	       !strcmp(evidence, ANE_FW_COLD_BOOT_EVIDENCE);
}

/*
 * Step 1: PMGR words only. These are the only reads made with ANE_SYS in an
 * unknown power state; the engine block and its DARTs sit behind ANE_SYS and
 * an access to them while it is off stalls the bus.
 */
static void ane_fw_snapshot_pmgr(struct ane_fw_backend *b)
{
	struct ane_fw_cold_state *s = &b->cold;

	s->sys = ane_rd32(b, b->pmgr + b->soc->pmgr_sys);
	s->cpu = ane_rd32(b, b->pmgr + b->soc->pmgr_cpu);
	s->subblock = ane_rd32(b, b->pmgr + b->soc->pmgr_subblock);
	dev_dbg(&b->pdev->dev, "U2 ANE_SYS=%#x CPU_PS=%#x subblock=%#x\n",
		s->sys, s->cpu, s->subblock);
}

/* Step 2: PWGATE, with ANE_SYS on and before the child power step. */
static void ane_fw_snapshot_gate(struct ane_fw_backend *b)
{
	struct ane_fw_cold_state *s = &b->cold;

	s->gate_request = ane_rd32(b, b->gate + 0xc);
	s->gate_ack = ane_rd32(b, b->gate + 0x30);
	dev_dbg(&b->pdev->dev, "U2 PWGATE=%#x/%#x\n", s->gate_request, s->gate_ack);
}

/* Step 3: the engine and its DARTs, after the child power step. */
static void ane_fw_snapshot_engine(struct ane_fw_backend *b)
{
	struct ane_fw_cold_state *s = &b->cold;
	struct device *dev = &b->pdev->dev;
	unsigned int i, j;

	if (b->soc->no_ce) {
		s->ce_state = 0;
		s->ce_error = 0;
	} else {
		s->ce_state = ane_rd64(b, b->engine + 0x18a4010);
		s->ce_error = ane_rd64(b, b->engine + 0x18a4018);
	}
	s->rvbar = ane_rd64(b, b->engine + 0x1050000);
	s->control = ane_rd32(b, b->engine + b->soc->wrapper + 0x44);
	s->status = ane_rd32(b, b->engine + b->soc->wrapper + 0x48);
	s->pending = ane_rd32(b, b->engine + b->soc->irq_status);
	for (i = 0; i < 8; i++)
		s->scratch[i] = ane_rd32(b, b->engine + b->soc->scratch + i * 4);
	dev_dbg(dev, "U2 control=%#x status=%#x RVBAR=%#llx CE=%#llx/%#llx pending=%#x\n",
		s->control, s->status, s->rvbar, s->ce_state, s->ce_error, s->pending);
	for (i = 0; i < ane_fw_dart_count(b->soc); i++) {
		s->dart[i].version = ane_rd32(b, b->dart[i] + 8);
		s->dart[i].protect = ane_rd32(b, b->dart[i] + 0x200);
		s->dart[i].unprotect = ane_rd32(b, b->dart[i] + 0x204);
		s->dart[i].lock = ane_rd32(b, b->dart[i] + 0x208);
		s->dart[i].error = ane_rd32(b, b->dart[i] + 0x100);
		for (j = 0; j < 16; j++)
			s->dart[i].enabled[j] = ane_rd32(b, b->dart[i] + 0xc00 + 4 * j);
		dev_dbg(dev, "U2 DART%u version=%#x protect=%#x unprotect=%#x lock=%#x error=%#x\n",
			i, s->dart[i].version, s->dart[i].protect,
			s->dart[i].unprotect, s->dart[i].lock, s->dart[i].error);
		for (j = 0; j < 16; j++)
			if (s->dart[i].enabled[j])
				dev_dbg(dev, "U2 DART%u stream enable word %u=%#x\n", i, j,
					s->dart[i].enabled[j]);
	}
	for (i = 0; i < b->soc->dapf_count; i++) {
		void __iomem *r = b->engine + 0x1810000 + i * 0x40;

		dev_dbg(dev, "U2 DAPF%u flags=%#x start=%#llx end=%#llx enable=%#x\n",
			i, ane_rd32(b, r), ane_rd64(b, r + 8), ane_rd64(b, r + 0x10),
			ane_rd32(b, r + 0x20));
	}
}

static int ane_fw_power_up(struct ane_fw_backend *b, bool raw_boot, bool cold_engine);
static int ane_fw_dapf(struct ane_fw_backend *b);
static int ane_fw_scratch_wait(struct ane_fw_backend *b, unsigned int cell, u32 wanted);

/*
 * System sleep the macOS way (SPEC-ANE-SLEEP.md, t-4515): the firmware is
 * suspended, not torn down. At PM_SUSPEND_PREPARE the session is closed to
 * new requests, the firmware gets SUSPEND (0x24), the engine is power gated
 * (sub-block, PWGATE, CPU, then ANE_SYS through genpd); every mapping, the
 * live TEXT/DATA copies, pool, IPC, heap, shared allocations and programs
 * stay as they are. After resume the engine is powered again, the DART and
 * DAPF state the power-off lost is restored, CE is brought up, and the CPU is
 * released with SCRATCH7 = 1, the warm-boot argument, so the same firmware
 * instance resumes. Programs, processes and transport cursors survive; no
 * LOAD or CREATE is replayed. A failure before the power-off refuses the
 * sleep and keeps everything; a failure after it quarantines.
 */
#define ANE_FW_CMD_SUSPEND 0x24
#define ANE_FW_WARM_BOOT 1

/*
 * Two system sleep paths, chosen by the platform's sleep_warm flag:
 * - cold (the H17 default): the engine is powered off with no firmware
 *   cooperation; after resume the firmware is booted again from the
 *   kernel-held preload and every open program is replayed (LOAD, CREATE)
 *   behind its existing handle, so applications see no change;
 * - warm: EXCLAVE_MODE_STOP (0x31, once per firmware boot), SUSPEND (0x24),
 *   WFI, power-off, then a warm boot with SCRATCH7 = 1 that keeps the
 *   firmware and its programs (SPEC-ANE-SLEEP-H17.md). On 25G83 0x24 is
 *   still not taken after 0x31 (C7). A failed warm boot falls back to the
 *   cold one.
 */
#define ane_fw_sleep_warm(b) ((b)->soc->sleep_warm)
#define ANE_FW_SUSPEND_REPORT_MAX 0x100

static int ane_fw_command(struct ane_fw_backend *b, unsigned int channel,
			  void *command, size_t size, u64 deadline);
static u64 ane_fw_load64(void *ctx, const void *p);

/* Scratch, wrapper status and the IO slot, around the sleep handshake. */
static void ane_fw_sleep_trace(struct ane_fw_backend *b, const char *when, u8 *slot)
{
	void __iomem *scratch = b->engine + b->soc->scratch;
	u8 *t2h, *shm;

	dev_info(&b->pdev->dev,
		 "H17 ANE: %s: scratch %#x %#x %#x %#x %#x %#x %#x %#x wrapper %#x\n", when,
		 ane_rd32(b, scratch), ane_rd32(b, scratch + 4), ane_rd32(b, scratch + 8),
		 ane_rd32(b, scratch + 12), ane_rd32(b, scratch + 16), ane_rd32(b, scratch + 20),
		 ane_rd32(b, scratch + 24), ane_rd32(b, scratch + 28),
		 ane_rd32(b, b->engine + b->soc->wrapper + 0x48));
	if (slot)
		dev_info(&b->pdev->dev, "H17 ANE: %s: IO slot %#llx %#llx %#llx, IO head %u\n",
			 when, ane_fw_load64(b, slot), ane_fw_load64(b, slot + 8),
			 ane_fw_load64(b, slot + 16), b->transport.head[ANE_FW_IO]);
	t2h = ane_fw_transport_slot(&b->transport, ANE_FW_IO_T2H);
	shm = ane_fw_transport_slot(&b->transport, ANE_FW_SHAREDMALLOC);
	dev_info(&b->pdev->dev,
		 "H17 ANE: %s: T2H head %u %#llx %#llx %#llx, SHAREDMALLOC head %u %#llx %#llx %#llx, irq %#x\n",
		 when, b->transport.head[ANE_FW_IO_T2H], ane_fw_load64(b, t2h),
		 ane_fw_load64(b, t2h + 8), ane_fw_load64(b, t2h + 16),
		 b->transport.head[ANE_FW_SHAREDMALLOC], ane_fw_load64(b, shm),
		 ane_fw_load64(b, shm + 8), ane_fw_load64(b, shm + 16),
		 ane_rd32(b, b->engine + b->soc->irq_status));
}

/*
 * Wait for the SUSPEND reply. In C2 (boot 0d5a5af9) the firmware took the
 * command: its log gained a task hand-off record at the SUSPEND time, but the
 * IO slot never completed. ane_fw_transport_wait() serves SHAREDMALLOC only;
 * here every T2H report the firmware posts meanwhile is also logged and
 * acknowledged, the way the session pump does during EXECUTE.
 */
static int ane_fw_suspend_wait(struct ane_fw_backend *b)
{
	struct ane_fw_transport *t = &b->transport;
	unsigned int reports = 0, shared = 0;
	u64 start = ktime_get_ns(), now;
	u32 pending, seen = 0;
	size_t size;
	u8 *report;
	int ret;

	report = kmalloc(ANE_FW_SUSPEND_REPORT_MAX, GFP_KERNEL);
	if (!report)
		return -ENOMEM;
	for (;;) {
		ret = ane_fw_transport_poll(t, ANE_FW_IO);
		if (ret != -EAGAIN)
			break;
		ret = ane_fw_transport_consume(t, report, ANE_FW_SUSPEND_REPORT_MAX, &size);
		if (!ret) {
			reports++;
			dev_info(&b->pdev->dev, "H17 ANE: report %u during SUSPEND (%zu bytes): %*ph\n",
				 reports, size, (int)min_t(size_t, size, 64), report);
			continue;
		}
		if (ret != -EAGAIN)
			break;
		ret = ane_fw_transport_irq(t, &pending);
		if (ret)
			break;
		seen |= pending;
		ret = ane_fw_transport_shared(t);
		if (!ret)
			shared++;
		else if (ret != -EAGAIN)
			break;
		now = ktime_get_ns();
		if (now >= t->pending[ANE_FW_IO].deadline_ns) {
			ret = ane_fw_transport_fail(t, -ETIMEDOUT);
			break;
		}
		t->polls++;
		t->ops->relax(t->ctx, now - start);
	}
	dev_info(&b->pdev->dev,
		 "H17 ANE: SUSPEND wait %d after %llu us: %u reports, %u allocations, irq seen %#x\n",
		 ret, div_u64(ktime_get_ns() - start, NSEC_PER_USEC), reports, shared, seen);
	kfree(report);
	return ret;
}

/*
 * Leave the firmware's Exclave mode before SUSPEND, once per firmware boot:
 * the 24-byte zero-body EXCLAVE_MODE_STOP on the control ring, with its
 * normal completion. Linux has no Exclave state, so the warm wake never
 * starts the mode again (no 0x30) and later cycles skip this step.
 */
static int ane_fw_exclave_mode_stop(struct ane_fw_backend *b)
{
	struct ane_fw_transport *t = &b->transport;
	struct device *dev = &b->pdev->dev;
	u32 ch = t->control_ch;
	u64 before[3] = {};
	int published, ret;
	u8 *slot = NULL;

	if (!b->soc->exclave_mode_stop || b->exclave_mode_stopped)
		return 0;
	if (ch < ANE_FW_CHANNELS) {
		slot = ane_fw_transport_slot(t, ch);
		for (unsigned int i = 0; i < 3; i++)
			before[i] = ane_fw_load64(b, slot + 8 * i);
	}
	published = ane_fw_transport_publish_mode_stop(t, ktime_get_ns() + ANE_FW_TIMEOUT_NS);
	ret = published ?: ane_fw_transport_wait(t, ch);
	if (ret) {
		const struct ane_fw_transaction *tx = &t->pending[ch < ANE_FW_CHANNELS ? ch : 0];

		dev_err(dev, "H17 ANE: EXCLAVE_MODE_STOP (0x31) failed %d in %s on %s (table position %d); no SUSPEND, no power-off\n",
			ret, published ? "publish" : "wait", ane_fw_channel_name(ch),
			ch < ANE_FW_CHANNELS ? (int)t->channels[ch].index : -1);
		dev_err(dev, "H17 ANE: 0x31 transport error %d raised at ane_fw_transport.h:%u\n",
			t->error, t->error_line);
		if (slot) {
			dev_err(dev, "H17 ANE: 0x31 slot head %u before %#llx %#llx %#llx after %#llx %#llx %#llx\n",
				t->head[ch], before[0], before[1], before[2],
				ane_fw_load64(b, slot), ane_fw_load64(b, slot + 8),
				ane_fw_load64(b, slot + 16));
		}
		/* Only a published command has its copy in the pool. */
		if (slot && !published)
			dev_err(dev, "H17 ANE: 0x31 command at %#llx size %zu: %*ph\n", tx->dva,
				tx->size, ANE_FW_MODE_STOP_SIZE,
				(u8 *)t->pool.cpu + (tx->dva - t->pool.dva));
		return ret;
	}
	b->exclave_mode_stopped = true;
	dev_info(&b->pdev->dev, "H17 ANE: EXCLAVE_MODE_STOP (0x31) completed on channel %u\n",
		 t->channels[t->control_ch].index);
	return 0;
}

static int ane_fw_suspend_firmware(struct ane_fw_backend *b)
{
	u8 command[8] = {};
	size_t mark;
	u8 *slot;
	u32 status;
	int ret;

	if (b->transport.error)
		return b->transport.error;
	for (unsigned int ch = 0; ch < ANE_FW_CHANNELS; ch++)
		if (b->transport.pending[ch].active)
			return -EBUSY;
	/* Answer any SHAREDMALLOC request already posted (a late FREE). */
	ret = ane_fw_transport_settle(&b->transport, 2 * NSEC_PER_MSEC, 20 * NSEC_PER_MSEC);
	if (ret < 0)
		return ret;
	/*
	 * The transport survives a warm sleep, so the arena the 0x31 and
	 * SUSPEND commands take must be given back once SUSPEND is answered,
	 * or every sleep would keep it until the next firmware boot.
	 */
	mark = ane_fw_transport_mark(&b->transport);
	ret = ane_fw_exclave_mode_stop(b);
	if (ret) {
		ane_h16_session_dump_fwlog(&b->session);
		return ret;
	}
	put_unaligned_le16(ANE_FW_CMD_SUSPEND, command + 4);
	ane_fw_sleep_trace(b, "before SUSPEND", NULL);
	slot = ane_fw_transport_slot(&b->transport, ANE_FW_IO);
	dev_info(&b->pdev->dev, "H17 ANE: SUSPEND %*ph on IO head %u slot %#llx %#llx %#llx\n",
		 (int)sizeof(command), command, b->transport.head[ANE_FW_IO],
		 ane_fw_load64(b, slot), ane_fw_load64(b, slot + 8), ane_fw_load64(b, slot + 16));
	ret = ane_fw_transport_publish(&b->transport, ANE_FW_IO, command, sizeof(command),
				       ktime_get_ns() + ANE_FW_TIMEOUT_NS);
	if (!ret)
		ret = ane_fw_suspend_wait(b);
	if (!ret)
		memcpy(command, b->pool.cpu + b->transport.pending[ANE_FW_IO].dva - b->pool.dva,
		       sizeof(command));
	ane_fw_sleep_trace(b, ret ? "SUSPEND failed" : "SUSPEND done", slot);
	if (ret && ane_fw_load64(b, slot) == b->transport.pending[ANE_FW_IO].dva)
		dev_err(&b->pdev->dev, "H17 ANE: 0x24 not consumed; Exclave mode suspected\n");
	if (ret) {
		/* What the firmware made of it, if anything. */
		ane_h16_session_dump_fwlog(&b->session);
		return ret;
	}
	dev_info(&b->pdev->dev, "H17 ANE: SUSPEND reply %*ph\n", (int)sizeof(command), command);
	if (get_unaligned_le16(command + 6))
		return -EREMOTEIO;
	/* Both commands are answered and their replies read. */
	if (ane_fw_transport_release(&b->transport, mark))
		dev_warn(&b->pdev->dev, "H17 ANE: SUSPEND arena not released\n");
	dev_info(&b->pdev->dev, "H17 ANE: SUSPEND acknowledged, wrapper status %#x\n",
		 ane_rd32(b, b->engine + b->soc->wrapper + 0x48));
	/*
	 * Wait for the ANE CPU to idle in WFI (ASC wrapper status). The held
	 * H16 shutdown reads 0x6e against the 0x6a reset value; this takes
	 * bit 2 as the idle indication. TODO(t-4515): confirm the bit.
	 */
	ret = ane_poll32(b, b->engine + b->soc->wrapper + 0x48, BIT(2), BIT(2), 10, 1000000);
	status = ane_rd32(b, b->engine + b->soc->wrapper + 0x48);
	dev_info(&b->pdev->dev, "H17 ANE: firmware suspended, wrapper status %#x\n", status);
	return ret;
}

static int ane_fw_boot(struct ane_fw_backend *b);
static int ane_fw_startup(struct ane_fw_backend *b);
static int ane_fw_first_bringup(struct ane_fw_backend *b);
static ssize_t ane_fw_stage_action(struct device *dev, const char *buf, size_t count);
static int ane_fw_rvbar_ready(struct ane_fw_backend *b);
static void ane_fw_mbox_reset(struct ane_fw_backend *b);
static int ane_fw_mbox_shutdown(struct ane_fw_backend *b);
static void ane_fw_peer_drain_stale(struct ane_fw_backend *b);

/* A power word goes off whole, and off means target, actual and BUSY clear. */
#define ANE_FW_PS_OFF 0x300
#define ANE_FW_PS_OFF_MASK 0x8ff
#define ANE_FW_PS_BUSY BIT(11)
#define ANE_FW_PS_UNLATCH BIT(12)

/* A word left BUSY stalls a wake that keeps DRAM up: clear it, or send this sleep deep. */
static int ane_fw_ps_off(struct ane_fw_backend *b, u32 offset)
{
	void __iomem *reg = b->pmgr + offset;
	int ret;

	ane_wr32(b, ANE_FW_PS_OFF, reg);
	ret = ane_poll32(b, reg, ANE_FW_PS_OFF_MASK, 0, 1, 100000);
	if (!ret)
		return 0;
	dev_warn(&b->pdev->dev, "H17 ANE: power word %#x stuck at %#x\n", offset, ane_rd32(b, reg));
	if (!(ane_rd32(b, reg) & 0xff)) {
		ane_wr32(b, ANE_FW_PS_OFF | ANE_FW_PS_UNLATCH, reg);
		ane_poll32(b, reg, ANE_FW_PS_BUSY, 0, 1, 1000);
		ane_wr32(b, ANE_FW_PS_OFF, reg);
		if (!ane_poll32(b, reg, ANE_FW_PS_OFF_MASK, 0, 1, 1000))
			return 0;
	}
	if (b->in_rpm || b->runtime_off || !apple_sleep_request_deep_once())
		return ret;
	dev_warn(&b->pdev->dev, "H17 ANE: power word %#x still stuck, taking the deep path\n", offset);
	return 0;
}

/* Reverse of the proven power-up: sub-block, PWGATE, CPU, then ANE_SYS. */
static int ane_fw_power_down_staged(struct ane_fw_backend *b)
{
	void __iomem *cpu = b->pmgr + b->soc->pmgr_cpu, *sub = b->pmgr + b->soc->pmgr_subblock;
	u32 sys;
	int ret;

	ane_wr32(b, ane_rd32(b, sub) & ~0xf, sub);
	ret = ane_poll32(b, sub, 0xf0, 0, 1, 100000);
	if (ret)
		return ret;
	ane_wr32(b, 3, b->gate + 0xc);
	ret = ane_poll32(b, b->gate + 0xc, 3, 3, 1, 100000);
	if (ret)
		return ret;
	ane_wr32(b, ane_rd32(b, cpu) & ~0xf, cpu);
	ret = ane_poll32(b, cpu, 0xf0, 0, 1, 100000);
	if (ret)
		return ret;
	/* No engine or DART access from here until ANE_SYS is back on. */
	WRITE_ONCE(b->powered, false);
	b->power_ref = false;
	pm_runtime_put_sync(b->power);
	/*
	 * PMGR reads are safe in any power state. ANE_SYS's actual state
	 * (bits 7:4) reads 0 once genpd has really turned the domain off.
	 */
	sys = ane_rd32(b, b->pmgr + b->soc->pmgr_sys);
	/*
	 * Here only requested: while other devices of the domain (the ANE
	 * DARTs) are active, genpd turns it off in the noirq phase of the
	 * system suspend; the genpd notifier records when it really does.
	 */
	dev_info(&b->pdev->dev,
		 "H17 ANE: powered down for system sleep; ANE_SYS requested off, %s at the put (%#x)\n",
		 sys & 0xf0 ? "still on" : "off", sys);
	return 0;
}

/* The order macOS uses for this engine: sub-block, PWGATE, its ack, CPU, then ANE_SYS. */
static int ane_fw_power_down(struct ane_fw_backend *b)
{
	int ret;

	ane_fw_irq_wait_set(b, false);
	if (!b->soc->macos_sleep)
		return ane_fw_power_down_staged(b);
	ret = ane_fw_ps_off(b, b->soc->pmgr_subblock);
	if (ret)
		return ret;
	if (b->soc->cpu_with_sys) {
		void __iomem *cpu = b->pmgr + b->soc->pmgr_cpu;

		ane_wr32(b, ane_rd32(b, cpu) & ~BIT(28), cpu);
		ret = ane_poll32(b, cpu, BIT(28), 0, 1, 100000);
		if (ret)
			return ret;
	} else {
		ane_wr32(b, 3, b->gate + 0xc);
		ret = ane_poll32(b, b->gate + 0xc, 3, 3, 1, 100000);
		if (ret)
			return ret;
		ane_wr32(b, 0, b->gate + 0x30);
		ret = ane_poll32(b, b->gate + 0x30, 1, 0, 1, 100000);
		if (ret)
			return ret;
		ret = ane_fw_ps_off(b, b->soc->pmgr_cpu);
		if (ret)
			return ret;
	}
	/* No engine or DART access from here until ANE_SYS is back on. */
	WRITE_ONCE(b->powered, false);
	/*
	 * Our reference was the last one on ANE_SYS: genpd turns it off once the
	 * ANE DARTs are idle, or at the latest in the noirq phase of the system
	 * suspend. ane_fw_genpd_event() records that, and the resume reports a
	 * domain that stayed on. Between requests runtime PM holds the engine
	 * instead, and its runtime suspend lets the domain go.
	 */
	if (b->power_ref) {
		b->power_ref = false;
		pm_runtime_put_sync_suspend(b->power);
	}
	dev_info(&b->pdev->dev, "H17 ANE: powered down\n");
	return 0;
}

/*
 * After resume: power up from the cold child state, give SID0 its
 * translation back and the DAPF records, bring CE up, then release the CPU
 * into the retained firmware with the warm-boot argument.
 */
static int ane_fw_warm_boot(struct ane_fw_backend *b)
{
	struct device *dev = &b->pdev->dev;
	void __iomem *scratch = b->engine + b->soc->scratch;
	unsigned int i;
	int ret;

	ret = ane_fw_power_up(b, true, false);
	if (ret)
		return ret;
	/*
	 * The DART lost SID0's translation registers with ANE_SYS; attaching
	 * the retained domain again rewrites them from its page tables and
	 * synchronizes the TLB. TODO(hardware): check the cold ANE DART
	 * profile accepts the detach.
	 */
	iommu_detach_device(b->domain, dev);
	ret = iommu_attach_device(b->domain, dev);
	if (ret)
		return ret;
	ane_fw_peer_drain_stale(b);
	ret = ane_fw_dapf(b);
	if (ret)
		return ret;
	/* RVBAR must name TEXT: retained, or written again after a real power-off. */
	ret = ane_fw_rvbar_ready(b);
	if (ret)
		return ret;
	ane_fw_mbox_reset(b);
	for (i = 0; i < 8; i++)
		ane_wr32(b, 0, scratch + i * 4);
	ane_wr32(b, 1, scratch + 6 * 4);
	ane_wr32(b, ANE_FW_WARM_BOOT, scratch + 7 * 4);
	ane_wr32(b, 0, b->engine + b->soc->wrapper + 0x44);
	dma_wmb();
	ane_wr32(b, 0x10, b->engine + b->soc->wrapper + 0x44);
	ret = ane_fw_scratch_wait(b, 7, 0x08042006);
	dev_info(dev, "H17 ANE: warm boot RVBAR %#llx SCRATCH7 %#x wrapper status %#x (%d)\n",
		 b->cold.rvbar, ane_rd32(b, scratch + 7 * 4),
		 ane_rd32(b, b->engine + b->soc->wrapper + 0x48), ret);
	if (ret)
		return ret;
	/* The retained channel table must be what the firmware still uses. */
	ret = ane_fw_transport_check(&b->transport);
	if (ret)
		return ret;
	ane_fw_irq_wait_set(b, true);
	dev_info(dev, "H17 ANE: firmware resumed (warm boot); programs kept\n");
	return 0;
}

/*
 * RVBAR must name TEXT before the CPU is released. It keeps the latched
 * entry while ANE_SYS stays on; if a real power-off cleared it, the entry
 * is written again, which the RVBAR lifecycle allows only while bit 0
 * (latched) is clear.
 */
static int ane_fw_rvbar_ready(struct ane_fw_backend *b)
{
	u64 text = b->soc->preload_dva[0];
	u64 rvbar = ane_rd64(b, b->engine + 0x1050000);

	switch (ane_fw_rvbar_check(rvbar, text)) {
	case ANE_FW_RVBAR_LATCHED:
		return 0;
	case ANE_FW_RVBAR_WRITABLE:
		ane_wr64(b, text, b->engine + 0x1050000);
		dev_info(&b->pdev->dev, "H17 ANE: RVBAR was %#llx; wrote %#llx, reads %#llx\n",
			 rvbar, text, ane_rd64(b, b->engine + 0x1050000));
		rvbar = ane_rd64(b, b->engine + 0x1050000);
		return rvbar == text || rvbar == (text | 1) ? 0 : -EIO;
	default:
		dev_err(&b->pdev->dev, "H17 ANE: RVBAR %#llx latched at another entry\n", rvbar);
		return -EIO;
	}
}

/* Copy one preload segment back from its reservation and check its digest. */
static int ane_fw_reload_segment(struct ane_fw_backend *b, unsigned int i)
{
	struct ane_fw_surface *s = &b->preload[i];
	u8 digest[SHA256_DIGEST_SIZE];
	void *source;

	if (!s->cpu || !b->preload_phys[i])
		return -ENODATA;
	source = memremap(b->preload_phys[i], s->size, MEMREMAP_WB);
	if (!source)
		return -ENOMEM;
	memcpy(s->cpu, source, s->size);
	memunmap(source);
	dma_wmb();
	sha256(s->cpu, s->size, digest);
	return memcmp(digest, i ? b->data_digest : b->text_digest, sizeof(digest)) ?
	       -EKEYREJECTED : 0;
}

#define ANE_FW_RECOVER_QUIET_MS 100U

/*
 * A recovered engine takes requests only once it has settled: the new
 * firmware has posted nothing for ANE_FW_RECOVER_QUIET_MS (what it posts
 * meanwhile, such as its own SHAREDMALLOCs, is served), and its power, DARTs
 * and transport read healthy (ane_fw_recover_settled()). Until then the
 * session stays closed: the replay waits, and requests wait in
 * ane_h16_session_enter().
 */
static int ane_fw_recover_settle(struct ane_fw_backend *b)
{
	struct ane_fw_settled st = {};
	u64 start = ktime_get_ns();
	int served;

	served = ane_fw_transport_settle(&b->transport,
					 (u64)ANE_FW_RECOVER_QUIET_MS * NSEC_PER_MSEC,
					 ((u64)ANE_FW_RECOVER_QUIET_MS + 1000) * NSEC_PER_MSEC);
	st.transport_error = served < 0 ? served : b->transport.error;
	st.sys = ane_rd32(b, b->pmgr + b->soc->pmgr_sys);
	st.cpu = ane_rd32(b, b->pmgr + b->soc->pmgr_cpu);
	for (unsigned int i = 0; i < ane_fw_dart_count(b->soc); i++)
		st.dart_error[i] = ane_rd32(b, b->dart[i] + 0x100);
	if (!ane_fw_recover_settled(&st)) {
		dev_err(&b->pdev->dev,
			"H17 ANE: recovered engine not settled: transport %d, ANE_SYS %#x CPU %#x, DART errors %#x %#x %#x %#x\n",
			st.transport_error, st.sys, st.cpu, st.dart_error[0], st.dart_error[1],
			st.dart_error[2], st.dart_error[3]);
		return st.transport_error ?: -EIO;
	}
	dev_dbg(&b->pdev->dev, "H17 ANE: recovered engine settled in %llu ms, %d posts served\n",
		div_u64(ktime_get_ns() - start, NSEC_PER_MSEC), served);
	return 0;
}

/*
 * After resume, the cold way: power up from the cold state with the same
 * checks as at boot (the engine and DARTs must read their reset values),
 * give SID0 its translation back and the DAPF records, put back pristine
 * TEXT and DATA and clean heap, pool and IPC, then run the boot handshake
 * and startup as start-at-boot does. The shared allocations are carried
 * into the new transport and served again; programs loaded before are lost.
 * Every wait is bounded (power polls, READY, ANE_FW_TIMEOUT_NS commands).
 * With @recover the old firmware was a quarantined one, proven gone
 * (ane_fw_hung_gone()): its quarantine ends before the replay.
 */
static int ane_fw_cold_cycle_boot(struct ane_fw_backend *b, bool recover)
{
	struct device *dev = &b->pdev->dev;
	struct ane_fw_transport *old;
	u64 start = ktime_get_ns();
	int ret;

	/*
	 * We powered it down ourselves: the cold PMGR state is our evidence.
	 * The engine either lost power (reset values) or kept it with the CPU
	 * stopped by its power state (C4: status 0x62, CE 0x5, DAPF kept);
	 * either boots from the preload once the DARTs are clean and RVBAR
	 * names TEXT.
	 */
	ret = ane_fw_power_up(b, true, false);
	if (ret)
		return ret;
	/*
	 * Whether the engine registers kept their values (DAPF, status 0x62)
	 * although genpd really turned ANE_SYS off says whether they live in
	 * an always-on block.
	 */
	dev_dbg(dev, "H17 ANE: cold cycle finds the engine %s after ANE_SYS %s (status %#x, DAPF0 %#x)\n",
		ane_fw_cold_engine_valid(&b->cold, b->soc) ? "at its reset values" :
		"with registers kept", b->sys_offs ? "really went off" : "stayed on",
		b->cold.status, ane_rd32(b, b->engine + 0x1810000));
	if (!ane_fw_cold_engine_restartable(&b->cold, b->soc))
		return -EPERM;
	ret = ane_fw_rvbar_ready(b);
	if (ret)
		return ret;
	iommu_detach_device(b->domain, dev);
	ret = iommu_attach_device(b->domain, dev);
	if (ret)
		return ret;
	ane_fw_peer_drain_stale(b);
	ret = ane_fw_dapf(b);
	if (ret)
		return ret;
	ret = ane_fw_reload_segment(b, 0);
	if (!ret)
		ret = ane_fw_reload_segment(b, 1);
	if (ret)
		return ret;
	memset(b->heap.cpu, 0, b->heap.size);
	if (b->heap_tail.cpu)
		memset(b->heap_tail.cpu, 0, b->heap_tail.size);
	memset(b->pool.cpu, 0, b->pool.size);
	memset(b->ipc.cpu, 0, b->ipc.size);
	dma_wmb();
	old = kmemdup(&b->transport, sizeof(*old), GFP_KERNEL);
	if (!old)
		return -ENOMEM;
	ret = ane_fw_boot(b);
	if (!ret)
		ane_fw_transport_carry_shared(&b->transport, old);
	kfree(old);
	if (!ret)
		ret = ane_fw_startup(b);
	if (ret)
		return ret;
	b->transport.allow_free = true;
	/* Nothing reaches a recovered engine before it settled, the replay included. */
	if (recover) {
		ret = ane_fw_recover_settle(b);
		if (ret)
			return ret;
	}
	ane_fw_irq_wait_set(b, true);
	b->resume_ready_ns = ktime_get_ns();
	dev_dbg(dev, "H17 ANE: booted again from the preload after system sleep in %llu ms\n",
		div_u64(b->resume_ready_ns - start, NSEC_PER_MSEC));
	/* Every open program back behind its handle, as the application left it. */
	ane_h16_session_restart(&b->session);
	/* Programs closed while quarantined go back to the spares. */
	if (recover)
		ane_h16_session_recovered(&b->session);
	ret = ane_h16_session_replay(&b->session, &b->resume_replayed, &b->resume_first_ns);
	if (ret) {
		dev_err(dev, "H17 ANE: PROGRAM REPLAY FAILED %d after %u programs; session quarantined\n",
			ret, b->resume_replayed);
		WARN_ONCE(1, "H17 ANE: program replay failed after system sleep (%d)\n", ret);
	}
	return ret;
}

/*
 * macOS stops this firmware before its power goes (ANE_deInit, 25G83): command
 * 1, then SCRATCH0 armed and POWER_DOWN, which is answered in SCRATCH0 and not
 * on the ring. SUSPEND (0x24) is for chips with a warm sleep, not this one.
 */
#define ANE_FW_CMD_STOP 0x1
#define ANE_FW_STOP_SIZE 12
#define ANE_FW_CMD_POWER_DOWN 0xb
#define ANE_FW_POWER_DOWN_SIZE 8
#define ANE_FW_STOP_ARM 0xf7fbdff9
#define ANE_FW_STOP_DONE 0x08042006

static bool clean_stop = true;
module_param(clean_stop, bool, 0644);
MODULE_PARM_DESC(clean_stop, "Stop the H17 firmware before powering it off for system sleep");

#define ane_fw_clean_stop(b) (clean_stop && (b)->soc->exclave_mode_stop)

/* Until SCRATCH0 answers, keep serving what the firmware posts on its way down. */
static int ane_fw_stop_wait(struct ane_fw_backend *b)
{
	struct ane_fw_transport *t = &b->transport;
	void __iomem *scratch0 = b->engine + b->soc->scratch;
	u64 deadline = ktime_get_ns() + NSEC_PER_SEC;
	u8 report[ANE_FW_SUSPEND_REPORT_MAX];
	u32 pending;
	size_t size;
	int ret;

	while (ane_rd32(b, scratch0) != ANE_FW_STOP_DONE) {
		if (ktime_get_ns() >= deadline)
			return -ETIMEDOUT;
		ret = ane_fw_transport_consume(t, report, sizeof(report), &size);
		if (ret && ret != -EAGAIN)
			return ret;
		ret = ane_fw_transport_irq(t, &pending);
		if (ret)
			return ret;
		ret = ane_fw_transport_shared(t);
		if (ret && ret != -EAGAIN)
			return ret;
		usleep_range(100, 200);
	}
	return 0;
}

/*
 * Every port of every ANE DART idle: what macOS checks before it powers one down.
 * Polls each active port for up to @timeout_us (sleeping @sleep_us between reads).
 */
static int ane_fw_dart_idle_wait(struct ane_fw_backend *b, unsigned long sleep_us,
				 u64 timeout_us)
{
	for (unsigned int i = 0; i < ane_fw_dart_count(b->soc); i++) {
		u32 params = ane_rd32(b, b->dart[i] + 4);
		unsigned int ports = max((params >> 16) & 7, (params >> 20) & 7);

		for (unsigned int p = 0; p < min(ports, 4U); p++) {
			int ret = ane_poll32(b, b->dart[i] + 0x230 + 4 * p, U32_MAX, 0,
					     sleep_us, timeout_us);

			if (ret) {
				dev_err(&b->pdev->dev, "H17 ANE: DART %u port %u not idle: %#x\n",
					i, p, ane_rd32(b, b->dart[i] + 0x230 + 4 * p));
				return ret;
			}
		}
	}
	return 0;
}

static int ane_fw_dart_idle(struct ane_fw_backend *b)
{
	return ane_fw_dart_idle_wait(b, 1, 10000);
}

/*
 * Each DART as macOS leaves it before the power words (recorded, 25G83): its counters
 * cleared, error status acknowledged, every enabled stream disabled one at a time, then
 * the TLB flushed.
 */
static void ane_fw_dart_deactivate(struct ane_fw_backend *b)
{
	unsigned int darts = ane_fw_dart_count(b->soc);

	/*
	 * Gen3 DARTs (revision 0x300, T8152) do not use the legacy v2 TLB
	 * command register at +0x80 and restore SID0 via apple-dart's own
	 * restore_on_power_up path.
	 */
	if (b->soc->dart_revision >= 0x300)
		return;
	for (unsigned int i = 0; i < darts; i++) {
		void __iomem *dart = b->dart[i];
		u32 enabled;

		ane_wr32(b, U32_MAX, dart + 0x4060);
		ane_rd32(b, dart + 0x4060);
		ane_rd32(b, dart + 0x4000);
		ane_wr32(b, 0, dart + 0x4000);
		ane_wr32(b, U32_MAX, dart + 0x704);
		ane_rd32(b, dart + 0x704);
		enabled = ane_rd32(b, dart + 0xc00);
		for (unsigned int bit = 0; bit < 16; bit++) {
			if (!(enabled & BIT(bit)) && bit != 11 && bit != 15)
				continue;
			ane_wr32(b, BIT(bit), dart + 0xc20);
			ane_rd32(b, dart + 0xc20);
		}
		/* Flush all: V2 | STT, as macOS writes it. */
		for (unsigned int j = 0; j < darts; j++)
			ane_wr32(b, 0xa000, b->dart[j] + 0x80);
		for (unsigned int j = 0; j < darts; j++)
			ane_rd32(b, b->dart[j] + 0x80);
	}
}

/*
 * macOS's step right before the stop on this chip (ANE_deInit, its h17 case):
 * push telemetry off once bit 4 reads clear, then SCRATCH14 = 0 and wait for
 * SCRATCH15 bit 0, then SCRATCH16 = 1 and wait for SCRATCH17 bit 0. Each wait
 * is 50 ms and macOS goes on after a miss.
 */
static void ane_fw_stop_handshake(struct ane_fw_backend *b)
{
	void __iomem *scratch = b->engine + b->soc->scratch;
	void __iomem *telemetry = b->engine + ane_fw_telemetry_offset(b->soc);
	struct device *dev = &b->pdev->dev;

	if (ane_poll32(b, telemetry, BIT(4), 0, 10, 50000))
		dev_warn(dev, "H17 ANE: telemetry busy before the stop: %#x\n", ane_rd32(b, telemetry));
	ane_wr32(b, ane_rd32(b, telemetry) & ~BIT(0), telemetry);
	ane_wr32(b, 0, scratch + 0x38);
	if (ane_poll32(b, scratch + 0x3c, 1, 1, 10, 50000))
		dev_warn(dev, "H17 ANE: SCRATCH15 not set: %#x\n", ane_rd32(b, scratch + 0x3c));
	ane_wr32(b, 1, scratch + 0x40);
	if (ane_poll32(b, scratch + 0x44, 1, 1, 10, 50000))
		dev_warn(dev, "H17 ANE: SCRATCH17 not set: %#x\n", ane_rd32(b, scratch + 0x44));
}

static int ane_fw_firmware_stop(struct ane_fw_backend *b)
{
	struct ane_fw_transport *t = &b->transport;
	struct device *dev = &b->pdev->dev;
	void __iomem *status = b->engine + b->soc->wrapper + 0x48;
	u8 stop[ANE_FW_STOP_SIZE] = {};
	u8 down[ANE_FW_POWER_DOWN_SIZE] = {};
	u32 val;
	int ret;

	/* A core in WFI can't finish an allocation request, so answer those first. */
	ret = ane_fw_transport_settle(t, 2 * NSEC_PER_MSEC, 20 * NSEC_PER_MSEC);
	if (ret < 0)
		return ret;
	/*
	 * No EXCLAVE_MODE_STOP here: macOS's AP never rings that channel around its sleep
	 * (recorded), and after it this firmware doesn't answer the stop.
	 */
	/* Without the PMU base the stop can't finish: its DM-bus idle query needs it. */
	if (!b->pmu_base_set)
		return -ENODEV;
	ane_fw_stop_handshake(b);
	put_unaligned_le16(ANE_FW_CMD_STOP, stop + 4);
	ret = ane_fw_command(b, ANE_FW_IO, stop, sizeof(stop), ktime_get_ns() + ANE_FW_TIMEOUT_NS);
	if (ret) {
		dev_err(dev, "H17 ANE: STOP failed: %d\n", ret);
		return ret;
	}
	if (b->mbox) {
		ret = ane_fw_mbox_shutdown(b);
		if (ret) {
			ane_fw_sleep_trace(b, "RTKit shutdown failed",
					   ane_fw_transport_slot(t, ANE_FW_IO));
			ane_h16_session_dump_fwlog(&b->session);
			return ret;
		}
	} else {
		put_unaligned_le16(ANE_FW_CMD_POWER_DOWN, down + 4);
		ane_wr32(b, ANE_FW_STOP_ARM, b->engine + b->soc->scratch);
		ret = ane_fw_transport_publish(t, ANE_FW_IO, down, sizeof(down),
					       ktime_get_ns() + ANE_FW_TIMEOUT_NS);
		if (!ret)
			ret = ane_fw_stop_wait(b);
		if (ret) {
			ane_fw_sleep_trace(b, "POWER_DOWN failed",
					   ane_fw_transport_slot(t, ANE_FW_IO));
			ane_h16_session_dump_fwlog(&b->session);
			return ret;
		}
		/* It never completes on the ring; the boot after the wake starts a new one. */
		t->pending[ANE_FW_IO].active = false;
	}
	/* macOS waits up to 200 ms for WFI and goes on without it. */
	if (readl_poll_timeout(status, val, val & 3, 10000, 200000))
		dev_warn(dev, "H17 ANE: no WFI after POWER_DOWN, status %#x\n", ane_rd32(b, status));
	dev_info(dev, "H17 ANE: firmware stopped, status %#x\n", ane_rd32(b, status));
	ane_wr32(b, 0xfeedbabe, b->engine + b->soc->scratch + 4);
	ret = ane_fw_dart_idle(b);
	if (!ret)
		ane_fw_dart_deactivate(b);
	return ret;
}

/* The cold way down: nothing in flight, stop the firmware, then power off. */
static int ane_fw_cold_cycle_down(struct ane_fw_backend *b)
{
	int ret;

	for (unsigned int ch = 0; ch < ANE_FW_CHANNELS; ch++)
		if (b->transport.pending[ch].active)
			return -EBUSY;
	if (ane_fw_clean_stop(b)) {
		ret = ane_fw_firmware_stop(b);
		/* A refused sleep is a failed suspend: the deep path cuts its power cleanly. */
		if (ret && apple_sleep_request_deep_once())
			dev_warn(&b->pdev->dev, "H17 ANE: no clean stop (%d), taking the deep path\n", ret);
		else if (ret)
			return ret == -EBUSY ? -EIO : ret;
	}
	return ane_fw_power_down(b);
}

/*
 * The parked engine's autosuspend delay: a request that finds it parked waits
 * for a cold boot from the preload and the replay of its programs, ~18 ms on
 * a J700 (~10 ms for the boot alone on H16). Two seconds keep that under 1% of
 * a pause longer than the delay, and keep the engine from cycling its power
 * faster than every two seconds. power/autosuspend_delay_ms changes it; a
 * negative value keeps the engine up until the next system sleep.
 */
#define ANE_FW_AUTOSUSPEND_MS 2000

/*
 * After a bring-up or a boot for a request: hand the engine's ANE_SYS
 * reference to runtime PM, which parks the engine once it has been idle for
 * its autosuspend delay. A quarantined engine keeps its reference.
 */
static void ane_fw_rpm_idle(struct ane_fw_backend *b)
{
	lockdep_assert_held(&b->lock);
	if (!ane_fw_rpm(b) || !b->power_ref || b->stage != ANE_STAGE_PROGRAM ||
	    b->session.quarantined)
		return;
	b->power_ref = false;
	pm_runtime_mark_last_busy(&b->pdev->dev);
	pm_runtime_put_autosuspend(&b->pdev->dev);
}

/*
 * Boot a parked engine from the preload, as after a sleep. ANE_SYS is on:
 * runtime PM resumed the device, which holds the domain, so the power steps
 * take no reference of their own.
 */
static void ane_fw_unpark(struct ane_fw_backend *b)
{
	int ret;

	lockdep_assert_held(&b->lock);
	if (!b->parked || READ_ONCE(b->in_sleep))
		return;
	b->in_rpm = true;
	ret = ane_fw_cold_cycle_boot(b, false);
	b->in_rpm = false;
	WRITE_ONCE(b->parked, false);
	WRITE_ONCE(b->session.parked, false);
	if (ret) {
		/* Power and mappings stay for diagnosis: the quarantine pins the device. */
		ane_fw_quarantine(b, ret);
		WRITE_ONCE(b->session.quarantined, true);
	}
	ane_h16_session_sleep(&b->session, false);
	dev_info(&b->pdev->dev, "H17 ANE: up for a request%s\n", ret ? " FAILED" : "");
}

/*
 * Recovery of a session quarantined by a hung request, as the H16 and T8112
 * paths do it and as macOS restarts the firmware after a request timeout:
 * the engine is powered off under the firmware, proven off, booted again
 * from the preload, and every open program is replayed behind its handle.
 *
 * The firmware is not asked for anything: a STOP to a hung firmware times
 * out and changes nothing, and macOS goes on with the power-off when its
 * stop is not answered. No new register is written either: the power-down
 * is the one a sleep and a park use (sub-block, PWGATE and its ack, CPU,
 * then ANE_SYS through genpd, which deactivates the DARTs right before it).
 * At runtime we power down only once every ANE DART port reads idle, so no
 * DMA is cut off mid-flight; ports that stay busy leave recovery to the
 * next system sleep, which takes the deep path.
 *
 * Nothing the old firmware could reach is reused before ane_fw_hung_proven():
 * genpd reported ANE_SYS off after our power-down, with its PMGR actual
 * state off, and the CPU and sub-block power states read off. Only then does
 * the cold boot clear pool, IPC, heap and heap tail, copy TEXT and DATA from
 * the preload again (digests checked) and give back the memory of programs
 * closed while quarantined. The power-up before it repeats the cold PMGR,
 * PWGATE and DART checks of every boot.
 */
#define ANE_FW_HUNG_DRAIN_MS 100U
#define ANE_FW_HUNG_OFF_MS 2000

/*
 * Power a quarantined engine off under its firmware. From here on, genpd's
 * next ANE_SYS OFF proves it off: we hold ANE_SYS until the power-down puts
 * it, so no OFF can come earlier.
 */
static int ane_fw_hung_down(struct ane_fw_backend *b, bool runtime)
{
	int ret;

	if (!b->hung_down) {
		WRITE_ONCE(b->hung_off, false);
		/* Seen by ane_fw_genpd_event() before the put below can turn ANE_SYS off. */
		smp_store_release(&b->hung_down, true);
	}
	if (!b->powered) {
		/* Off already: an earlier attempt, whose proof may still come. */
		if (b->power_ref) {
			b->power_ref = false;
			pm_runtime_put_sync_suspend(b->power);
		}
		return 0;
	}
	/* At runtime there is no deep path: a stuck power word fails it. */
	b->runtime_off = runtime;
	ret = ane_fw_power_down(b);
	b->runtime_off = false;
	return ret;
}

static bool ane_fw_hung_proven(struct ane_fw_backend *b)
{
	struct ane_fw_hung_proof p = {
		.down = b->hung_down,
		.sys_off = READ_ONCE(b->hung_off),
		.held = b->powered || b->power_ref,
	};

	/* PMGR only: readable whatever ANE_SYS does. */
	ane_fw_snapshot_pmgr(b);
	return ane_fw_hung_gone(&p, &b->cold);
}

/* At runtime genpd turns ANE_SYS off once the ANE DARTs are idle too. */
static bool ane_fw_hung_wait_off(struct ane_fw_backend *b)
{
	u64 deadline = ktime_get_ns() + ANE_FW_HUNG_OFF_MS * NSEC_PER_MSEC;

	while (!READ_ONCE(b->hung_off) && ktime_get_ns() < deadline)
		usleep_range(10000, 20000);
	return READ_ONCE(b->hung_off);
}

#define ANE_FW_RECOVER_OFF_MS 100U

/*
 * A recovery used to power ANE_SYS on again within about a millisecond of
 * genpd turning it off: the cold boot's power-up followed the proof at once.
 * Every other power cycle of the engine (idle park, system sleep) keeps it
 * off for seconds. Keep it off for ANE_FW_RECOVER_OFF_MS; returns the ms
 * waited.
 */
static unsigned int ane_fw_hung_stay_off(struct ane_fw_backend *b)
{
	u64 min_ns = (u64)ANE_FW_RECOVER_OFF_MS * NSEC_PER_MSEC;
	/* Acquire: pairs with the release in ane_fw_genpd_event(), after hung_off_at. */
	u64 off_at = smp_load_acquire(&b->hung_off) ? READ_ONCE(b->hung_off_at) : 0;
	u64 wait = ane_fw_recover_off_wait(off_at, ktime_get_boottime_ns(), min_ns);
	unsigned int ms = DIV_ROUND_UP_ULL(wait, NSEC_PER_MSEC);

	if (ms)
		msleep(ms);
	return ms;
}

/* The new firmware is up: the next hang starts its proof afresh. */
static void ane_fw_hung_recovered(struct ane_fw_backend *b)
{
	b->hung_down = false;
	WRITE_ONCE(b->hung_off, false);
	b->recoveries++;
}

/*
 * Runtime recovery limit (ane_fw_recover_admit()): at most five recoveries
 * within a minute, backing off from 1 s (doubling each time) so a client that
 * hangs the engine again right away cannot storm ANE_SYS power cycles. A sixth
 * hang within the window leaves the engine quarantined until a system sleep.
 */
#define ANE_FW_RECOVER_BURST 5U
#define ANE_FW_RECOVER_WINDOW_S 60U
#define ANE_FW_RECOVER_BACKOFF_MS 1000U

static const struct ane_fw_recover_policy ane_fw_recover_default = {
	.burst = ANE_FW_RECOVER_BURST,
	.window_ns = (u64)ANE_FW_RECOVER_WINDOW_S * NSEC_PER_SEC,
	.backoff_ns = (u64)ANE_FW_RECOVER_BACKOFF_MS * NSEC_PER_MSEC,
};

/*
 * Whether this recovery may run now. Called under b->lock; a recovery that
 * must wait is queued again for then, with the session left quarantined
 * (requests fail with -EIO meanwhile and nothing reaches the engine).
 */
static bool ane_fw_recover_admitted(struct ane_fw_backend *b, u64 now)
{
	bool tripped = b->recover_limit.tripped;
	u64 wait;

	switch (ane_fw_recover_admit(&b->recover_limit, &ane_fw_recover_default, now, &wait)) {
	case ANE_FW_RECOVER_NOW:
		ane_fw_recover_note(&b->recover_limit, now);
		return true;
	case ANE_FW_RECOVER_LATER:
		dev_warn(&b->pdev->dev,
			 "H17 ANE: hung again within %u s: recovery backs off %llu ms\n",
			 ANE_FW_RECOVER_WINDOW_S, div_u64(wait, NSEC_PER_MSEC));
		mod_delayed_work(system_dfl_wq, &b->recover,
				 nsecs_to_jiffies(wait) + 1);
		return false;
	case ANE_FW_RECOVER_STOP:
	default:
		b->recover_limited++;
		if (!tripped)
			dev_err(&b->pdev->dev,
				"H17 ANE: %u recoveries within %u s: no more runtime recoveries; quarantined until the next system sleep\n",
				ANE_FW_RECOVER_BURST, ANE_FW_RECOVER_WINDOW_S);
		return false;
	}
}

static void ane_fw_recover_work(struct work_struct *work)
{
	struct ane_fw_backend *b = container_of(to_delayed_work(work), struct ane_fw_backend,
						recover);
	struct device *dev = &b->pdev->dev;
	bool rpm = ane_fw_rpm(b), held = false, reschedule = false;
	unsigned int off = 0;
	u64 start, last;
	int ret;

	/*
	 * Keep runtime PM from starting a park, and wait for any park in
	 * flight before taking b->lock so dropping ANE_SYS under b->lock
	 * cannot wait on a callback that needs b->lock.
	 */
	if (rpm) {
		pm_runtime_get_noresume(dev);
		pm_runtime_barrier(dev);
		held = true;
	}
	scoped_guard(mutex, &b->lock) {
		/* A system sleep recovers it itself (ane_fw_sleep_prepare()). */
		if (READ_ONCE(b->in_sleep) || b->slept || b->parked ||
		    b->stage != ANE_STAGE_PROGRAM || !b->session.quarantined) {
			reschedule = b->stage == ANE_STAGE_PROGRAM && !b->parked && !b->slept &&
				     !READ_ONCE(b->in_sleep) && !b->session.quarantined;
			break;
		}
		start = ktime_get_ns();
		if (!ane_fw_recover_admitted(b, ktime_get_boottime_ns()))
			break;
		/* Closes admission: requests wait in ane_h16_session_enter() meanwhile. */
		ane_h16_session_sleep(&b->session, true);
		/*
		 * Wait for every ANE DART port to drain before cutting power under a
		 * firmware that did not stop, as the clean stop and macOS do.
		 */
		if (b->powered &&
		    ane_fw_dart_idle_wait(b, 1000, ANE_FW_HUNG_DRAIN_MS * USEC_PER_MSEC)) {
			b->recover_failures++;
			dev_err(dev,
				"H17 ANE: hung engine still has DMA in flight after %u ms; no power cut at runtime, quarantined until the next system sleep\n",
				ANE_FW_HUNG_DRAIN_MS);
			ane_h16_session_sleep(&b->session, false);
			break;
		}
		/* Hand our reference to b->power_ref so ane_fw_hung_down() drops ANE_SYS. */
		if (held) {
			if (b->power_ref)
				pm_runtime_put_noidle(dev);
			else
				b->power_ref = true;
			held = false;
		}
		ret = ane_fw_hung_down(b, true);
		if (!ret && !ane_fw_hung_wait_off(b))
			ret = -ETIMEDOUT;
		if (!ret)
			off = ane_fw_hung_stay_off(b);
		if (!ret && !ane_fw_hung_proven(b))
			ret = -EIO;
		if (ret) {
			b->recover_failures++;
			dev_err(dev,
				"H17 ANE: hung engine not proven off (%d; ANE_SYS %#x CPU %#x sub-block %#x); quarantined until the next system sleep\n",
				ret, ane_rd32(b, b->pmgr + b->soc->pmgr_sys),
				ane_rd32(b, b->pmgr + b->soc->pmgr_cpu),
				ane_rd32(b, b->pmgr + b->soc->pmgr_subblock));
			ane_h16_session_sleep(&b->session, false);
			break;
		}
		b->resume_replayed = 0;
		b->resume_first_ns = 0;
		ret = ane_fw_cold_cycle_boot(b, true);
		if (ret) {
			b->recover_failures++;
			/* Booted over memory proven free: as any failed boot, until reboot. */
			ane_fw_quarantine(b, ret);
			WRITE_ONCE(b->session.quarantined, true);
		} else {
			ane_fw_hung_recovered(b);
			ane_fw_rpm_idle(b);
		}
		ane_h16_session_sleep(&b->session, false);
		dev_info(dev,
			 "H17 ANE: %s after a hung request in %llu ms (off %u ms), %u programs replayed; recovery %u of %u within %u s\n",
			 ret ? "recovery FAILED" : "firmware recovered",
			 div_u64(ktime_get_ns() - start, NSEC_PER_MSEC), off, b->resume_replayed,
			 ane_fw_recover_recent(&b->recover_limit, ktime_get_boottime_ns(),
					       ane_fw_recover_default.window_ns, &last),
			 ANE_FW_RECOVER_BURST, ANE_FW_RECOVER_WINDOW_S);
	}
	if (held) {
		if (reschedule) {
			pm_runtime_mark_last_busy(dev);
			pm_runtime_put_autosuspend(dev);
		} else {
			pm_runtime_put_noidle(dev);
		}
	}
}

/* Session ops->hung: may run under the session lock, so only queue. */
static void ane_fw_hung(void *ctx, int error)
{
	struct ane_fw_backend *b = ctx;

	if (READ_ONCE(b->in_sleep))
		return;
	if (READ_ONCE(b->recover_limit.tripped)) {
		dev_warn(&b->pdev->dev,
			 "H17 ANE: session quarantined (%d); recovery limit reached, left quarantined\n",
			 error);
		return;
	}
	dev_warn(&b->pdev->dev, "H17 ANE: session quarantined (%d); restarting the engine\n",
		 error);
	/* A recovery already waiting out its backoff keeps its time. */
	queue_delayed_work(system_dfl_wq, &b->recover, 0);
}

static void ane_fw_session_wake_put(void *ctx)
{
	struct ane_fw_backend *b = ctx;

	pm_runtime_mark_last_busy(&b->pdev->dev);
	pm_runtime_put_autosuspend(&b->pdev->dev);
}

/*
 * A request for a parked engine: runtime PM resumes the device, and its
 * resume callback boots the engine. Called without b->lock, which the
 * callback takes. When @held is non-NULL, hand the runtime-PM reference to the
 * caller so the engine cannot autosuspend again before admission completes.
 */
static int ane_fw_session_wake(void *ctx, bool *held)
{
	struct ane_fw_backend *b = ctx;
	int ret;

	if (held)
		*held = false;
	if (READ_ONCE(b->stage) == ANE_STAGE_PROBED) {
		if (READ_ONCE(b->in_sleep))
			return -EAGAIN;
		ret = ane_fw_first_bringup(b);
		if (!ret) {
			guard(mutex)(&b->lock);
			if (held && ane_fw_rpm(b) && b->power_ref &&
			    b->stage == ANE_STAGE_PROGRAM &&
			    !b->session.quarantined) {
				b->power_ref = false;
				*held = true;
			} else {
				ane_fw_rpm_idle(b);
			}
		}
		return ret;
	}
	if (!READ_ONCE(b->parked))
		return 0;
	/* The system is going to sleep or coming back: PM_POST_SUSPEND wakes waiters. */
	if (READ_ONCE(b->in_sleep))
		return -EAGAIN;
	ret = pm_runtime_resume_and_get(&b->pdev->dev);
	if (ret < 0)
		return ret;
	/*
	 * Still parked: either the device never suspended (runtime PM forbidden,
	 * or a negative autosuspend delay) and a system sleep parked the engine,
	 * or a system sleep began and prevented the resume callback from booting
	 * it.
	 */
	if (READ_ONCE(b->parked)) {
		guard(mutex)(&b->lock);
		ane_fw_unpark(b);
	}
	if (READ_ONCE(b->parked)) {
		pm_runtime_put_sync_suspend(&b->pdev->dev);
		return -EAGAIN;
	}
	if (READ_ONCE(b->session.quarantined)) {
		ane_fw_session_wake_put(b);
		return -EIO;
	}
	if (held) {
		*held = true;
		return 0;
	}
	ane_fw_session_wake_put(b);
	return 0;
}

/*
 * Runtime suspend after the autosuspend delay: the way down a system sleep
 * takes, then parked as after a wake, with the session left closed. There
 * is no firmware to send anything to: a close is deferred and a request
 * waits in ane_h16_session_enter(), which wakes the engine; the wake reopens
 * the session, and a program closed meanwhile is lost to the new firmware
 * and only released. Outside a system sleep there is no deep path to fall
 * back on, so a firmware stop that fails quarantines the engine, which keeps
 * its power, as a failed sleep does.
 */
int ane_fw_staged_runtime_suspend(struct device *dev)
{
	struct ane_fw_backend *b = ane_backend;
	int ret;

	/* Powered off by a power-down that held the reference: nothing to stop. */
	if (!b || &b->pdev->dev != dev || !ane_fw_rpm(b) || !READ_ONCE(b->powered))
		return 0;
	guard(mutex)(&b->lock);
	if (!b->powered)
		return 0;
	/* Bringing up, quarantined, or in a system sleep, which parks it itself. */
	if (b->stage != ANE_STAGE_PROGRAM || READ_ONCE(b->in_sleep) ||
	    READ_ONCE(b->session.quarantined))
		return -EBUSY;
	/* Closes admission and waits for every request in flight. */
	ane_h16_session_sleep(&b->session, true);
	/* The gate release on the way quarantined it: that is the recovery's (ane_fw_hung()). */
	if (READ_ONCE(b->session.quarantined)) {
		ane_h16_session_sleep(&b->session, false);
		return -EBUSY;
	}
	/*
	 * An execute that raced the autosuspend boundary may have finished while
	 * draining and refreshed last_busy: wait out the new delay instead of
	 * parking right after it.
	 */
	if (pm_runtime_autosuspend_expiration(dev)) {
		ane_h16_session_sleep(&b->session, false);
		return -EBUSY;
	}
	for (unsigned int ch = 0; ch < ANE_FW_CHANNELS; ch++) {
		if (b->transport.pending[ch].active) {
			/* Something is still pending on a ring: autosuspend tries later. */
			ane_h16_session_sleep(&b->session, false);
			pm_runtime_mark_last_busy(dev);
			return -EBUSY;
		}
	}
	/* Do not cut power at runtime idle if clean firmware stop is disabled. */
	if (!ane_fw_clean_stop(b) || !b->pmu_base_set) {
		ane_h16_session_sleep(&b->session, false);
		return -EBUSY;
	}
	b->in_rpm = true;
	ret = ane_fw_firmware_stop(b);
	if (!ret)
		ret = ane_fw_power_down(b);
	b->in_rpm = false;
	if (ret) {
		ane_fw_quarantine(b, ret);
		WRITE_ONCE(b->session.quarantined, true);
		ane_h16_session_sleep(&b->session, false);
		dev_err(dev, "H17 ANE: idle park failed (%d): quarantined\n", ret);
		return -EBUSY;
	}
	WRITE_ONCE(b->parked, true);
	WRITE_ONCE(b->session.parked, true);
	wake_up_all(&b->session.wake);
	dev_info(dev, "H17 ANE: idle: parked until the next request\n");
	return 0;
}

/* Runtime resume for a request (ane_fw_session_wake()): boot the parked engine. */
int ane_fw_staged_runtime_resume(struct device *dev)
{
	struct ane_fw_backend *b = ane_backend;

	/* Only a parked engine that serves programs is booted here. */
	if (!b || &b->pdev->dev != dev || !ane_fw_rpm(b) ||
	    READ_ONCE(b->stage) != ANE_STAGE_PROGRAM || !READ_ONCE(b->parked))
		return 0;
	guard(mutex)(&b->lock);
	ane_fw_unpark(b);
	/* A failed boot is the quarantine's to report: the device itself is up. */
	return 0;
}

static int ane_fw_sleep_prepare(struct ane_fw_backend *b)
{
	int ret;

	guard(mutex)(&b->lock);
	/* Parked: already off, with nothing to stop. */
	if (b->parked)
		return 0;
	/*
	 * A quarantined engine that never came up has nothing to lose; give
	 * back an ANE_SYS reference a failed power-up kept.
	 */
	if (b->stage == ANE_STAGE_QUARANTINED && !b->powered) {
		if (b->power_ref) {
			b->power_ref = false;
			pm_runtime_put_sync(b->power);
		}
		return 0;
	}
	/*
	 * Quarantined and still powered: its state was dumped when it was
	 * quarantined. Power it off without the firmware so that the system
	 * can sleep; it stays quarantined and is not booted again.
	 */
	if (b->stage == ANE_STAGE_QUARANTINED) {
		ret = ane_fw_power_down(b);
		dev_info(&b->pdev->dev, "H17 ANE: quarantined engine powered off for system sleep (%d)\n",
			 ret);
		return ret;
	}
	if (b->stage != ANE_STAGE_PROGRAM)
		return -EBUSY;
	ane_h16_session_sleep(&b->session, true);
	b->sys_offs = 0;
	b->sys_ons = 0;
	b->sys_off_ns = 0;
	b->sys_off_at = 0;
	b->sys_off_pmgr = 0;
	b->sys_on_pmgr = 0;
	/*
	 * A session quarantined by a hung request (or by the gate release just
	 * now): the firmware can't be asked for anything, so the engine goes
	 * off under it, and this sleep takes the deep path, as after a failed
	 * stop. The resume ends the quarantine once the power-off is proven.
	 */
	if (b->session.quarantined) {
		if (b->powered || !READ_ONCE(b->hung_off))
			apple_sleep_request_deep_once();
		ret = ane_fw_hung_down(b, false);
		dev_info(&b->pdev->dev, "H17 ANE: hung engine powered off for system sleep (%d)\n",
			 ret);
		if (ret) {
			ane_fw_quarantine(b, ret);
			ane_h16_session_sleep(&b->session, false);
			return ret;
		}
		b->slept = true;
		return 0;
	}
	if (!ane_fw_sleep_warm(b)) {
		ret = ane_fw_cold_cycle_down(b);
		if (ret == -EBUSY) {
			/* Nothing was written: refuse this sleep and keep running. */
			ane_h16_session_sleep(&b->session, false);
			return ret;
		}
	} else {
		ret = ane_fw_suspend_firmware(b);
		if (!ret)
			ret = ane_fw_power_down(b);
	}
	if (ret) {
		/*
		 * Powered, maybe suspended: the firmware state is uncertain.
		 * Keep power and every mapping, refuse the sleep and close the
		 * session (SPEC-ANE-SLEEP.md section 6).
		 */
		ane_fw_quarantine(b, ret);
		WRITE_ONCE(b->session.quarantined, true);
		ane_h16_session_sleep(&b->session, false);
		return ret;
	}
	b->slept = true;
	return 0;
}

static bool dart_off = true;
module_param(dart_off, bool, 0644);
MODULE_PARM_DESC(dart_off, "Deactivate the H17 ANE DARTs before ANE_SYS powers off, as macOS does");

/*
 * Called by genpd under its lock, in the noirq phase too: nothing that sleeps.
 *
 * macOS deactivates the three ANE DARTs before every ANE_SYS power-off, with
 * or without firmware: it also powers ANE_SYS up for DART work alone and down
 * again this way (recorded, 25G83). Here ANE_SYS goes off in genpd, at
 * runtime once the ANE and its DARTs are idle or in the noirq phase of a
 * system suspend, with the DARTs' streams still enabled; without this step
 * it reached off with BUSY latched on most sleeps. Do macOS's step right
 * before the off.
 */
static int ane_fw_genpd_event(struct notifier_block *nb, unsigned long action, void *data)
{
	struct ane_fw_backend *b = container_of(nb, struct ane_fw_backend, genpd_nb);
	u64 now = ktime_get_boottime_ns();

	if (action == GENPD_NOTIFY_PRE_OFF && dart_off && b->soc->exclave_mode_stop &&
	    b->soc->dart_revision < 0x300 && b->dart[0] && b->dart[1] && b->dart[2]) {
		u32 streams[ANE_FW_DARTS_MAX] = {};

		for (unsigned int i = 0; i < ane_fw_dart_count(b->soc); i++)
			streams[i] = ane_rd32(b, b->dart[i] + 0xc00);
		ane_fw_dart_deactivate(b);
		dev_info(&b->pdev->dev,
			 "H17 ANE: DARTs off before ANE_SYS: streams were %#x %#x %#x, PMGR %#x\n",
			 streams[0], streams[1], streams[2], ane_rd32(b, b->pmgr + b->soc->pmgr_sys));
	} else if (action == GENPD_NOTIFY_OFF) {
		b->sys_offs++;
		b->sys_off_pmgr = ane_rd32(b, b->pmgr + b->soc->pmgr_sys);
		b->sys_off_at = now;
		/*
		 * After a hung engine's power-down (acquire: pairs with the release in
		 * ane_fw_hung_down()): the proof it is gone.
		 */
		if (smp_load_acquire(&b->hung_down) && ane_fw_sys_off(b->sys_off_pmgr)) {
			WRITE_ONCE(b->hung_off_at, now);
			/* hung_off_at is read after hung_off (ane_fw_hung_stay_off()). */
			smp_store_release(&b->hung_off, true);
		}
	} else if (action == GENPD_NOTIFY_ON) {
		b->sys_ons++;
		b->sys_on_pmgr = ane_rd32(b, b->pmgr + b->soc->pmgr_sys);
		if (b->sys_off_at)
			b->sys_off_ns += now - b->sys_off_at;
		b->sys_off_at = 0;
	}
	return NOTIFY_OK;
}

static void ane_fw_sleep_resume(struct ane_fw_backend *b)
{
	bool recover = false, warm;
	s64 ready, first;
	u64 start;
	int ret;

	guard(mutex)(&b->lock);
	if (!b->slept)
		return;
	b->slept = false;
	/* A hung engine went off for this sleep: a cold boot once proven gone. */
	if (b->session.quarantined) {
		if (!ane_fw_hung_proven(b)) {
			dev_err(&b->pdev->dev,
				"H17 ANE: hung engine not proven off across the sleep (ANE_SYS genpd off %u, PMGR %#x at off; CPU %#x sub-block %#x); kept quarantined\n",
				b->sys_offs, b->sys_off_pmgr, b->cold.cpu, b->cold.subblock);
			ane_h16_session_sleep(&b->session, false);
			return;
		}
		recover = true;
	}
	/* Stay off until a request needs the engine, as macOS does. */
	if (b->soc->macos_sleep && !recover) {
		/* Powered off for the sleep: runtime recoveries start counting afresh. */
		ane_fw_recover_reset(&b->recover_limit);
		WRITE_ONCE(b->parked, true);
		WRITE_ONCE(b->session.parked, true);
		dev_info(&b->pdev->dev, "H17 ANE: resume ok: parked until the next request\n");
		return;
	}
	start = ktime_get_ns();
	b->resume_ready_ns = 0;
	b->resume_first_ns = 0;
	b->resume_replayed = 0;
	/* The firmware of a hung engine was not suspended: only a cold boot. */
	warm = ane_fw_sleep_warm(b) && !recover;
	ret = warm ? ane_fw_warm_boot(b) : ane_fw_cold_cycle_boot(b, recover);
	if (ret && warm) {
		/* Fall back to the cold cycle: off again, then boot from the preload. */
		dev_warn(&b->pdev->dev, "H17 ANE: warm boot failed (%d); cold boot and program replay\n",
			 ret);
		ret = b->powered ? ane_fw_power_down(b) : 0;
		if (!ret)
			ret = ane_fw_cold_cycle_boot(b, false);
	}
	if (ret) {
		/* Every mapping and backing stays for diagnosis. */
		ane_fw_quarantine(b, ret);
		WRITE_ONCE(b->session.quarantined, true);
	} else if (recover) {
		ane_fw_hung_recovered(b);
		ane_fw_rpm_idle(b);
		dev_info(&b->pdev->dev, "H17 ANE: quarantined engine recovered by system sleep%s\n",
			 b->recover_limit.tripped ? "; recovery limit reset" : "");
		ane_fw_recover_reset(&b->recover_limit);
	}
	ane_h16_session_sleep(&b->session, false);
	/* genpd's record of the domain across this sleep (boot time, so it counts s2idle). */
	if (!b->sys_offs || (b->sys_off_pmgr & 0xf0))
		dev_warn(&b->pdev->dev,
			 "H17 ANE: ANE_SYS stayed on through the sleep: genpd off %u, on %u; PMGR %#x at off, %#x at on\n",
			 b->sys_offs, b->sys_ons, b->sys_off_pmgr, b->sys_on_pmgr);
	else
		dev_dbg(&b->pdev->dev,
			"H17 ANE: ANE_SYS while asleep: genpd off %u, on %u, off for %llu ms; PMGR %#x at off, %#x at on\n",
			b->sys_offs, b->sys_ons, div_u64(b->sys_off_ns, NSEC_PER_MSEC),
			b->sys_off_pmgr, b->sys_on_pmgr);
	/* One line per wake; times from PM_POST_SUSPEND, which follows the thaw. */
	ready = b->resume_ready_ns ? div_u64(b->resume_ready_ns - start, NSEC_PER_MSEC) : -1;
	first = b->resume_first_ns ? div_u64(b->resume_first_ns - start, NSEC_PER_MSEC) : -1;
	dev_info(&b->pdev->dev,
		 "H17 ANE: resume %s: firmware ready %lld ms, first program ready %lld ms, node reopened %llu ms, %u programs replayed\n",
		 ret ? "FAILED" : "ok", ready, first,
		 div_u64(ktime_get_ns() - start, NSEC_PER_MSEC), b->resume_replayed);
}

/*
 * The sleep this notifier refuses does not happen, and the PM core's rollback gives PM_POST_SUSPEND
 * only to the notifiers before the refusing one: undo PM_SUSPEND_PREPARE's block here, or every
 * request would wait (-EAGAIN) until a later sleep completes.
 */
static void ane_fw_sleep_unblock(struct ane_fw_backend *b)
{
	WRITE_ONCE(b->in_sleep, false);
	WRITE_ONCE(b->session.wake_blocked, false);
	wake_up_all(&b->session.wake);
}

static int ane_fw_pm_event(struct notifier_block *nb, unsigned long event, void *unused)
{
	struct ane_fw_backend *b = container_of(nb, struct ane_fw_backend, pm_notifier);
	bool retained = READ_ONCE(b->retained);

	/*
	 * Registered at init, before anything is retained: until then there
	 * is nothing to cycle or refuse. Retaining happens under the system
	 * sleep lock, so it never changes in the middle of a transition.
	 */
	if (!retained)
		return NOTIFY_DONE;
	event = ane_fw_cold_sleep_event(event, ane_fw_sleep_warm(b));
	if (event == PM_POST_SUSPEND) {
		ane_fw_sleep_resume(b);
		WRITE_ONCE(b->in_sleep, false);
		WRITE_ONCE(b->session.wake_blocked, false);
		/* Requests that waited out the sleep now wake the parked engine. */
		wake_up_all(&b->session.wake);
		return NOTIFY_DONE;
	}
	if (event == PM_SUSPEND_PREPARE) {
		WRITE_ONCE(b->in_sleep, true);
		WRITE_ONCE(b->session.wake_blocked, true);
		/*
		 * A recovery under way finishes first; one still waiting out its
		 * backoff is dropped: the sleep recovers the engine itself.
		 */
		cancel_delayed_work_sync(&b->recover);
	}
	if (event == PM_SUSPEND_PREPARE && retained) {
		struct device *dev = &b->pdev->dev;
		int ret;

		/*
		 * No idle park from here on: the sleep takes the engine down
		 * itself. A park that already began finishes first (the sleep
		 * waits for b->lock and finds the engine parked).
		 */
		if (ane_fw_rpm(b))
			pm_runtime_get_noresume(dev);
		ret = ane_fw_sleep_prepare(b);
		if (ane_fw_rpm(b)) {
			if (!ret && !READ_ONCE(b->powered)) {
				/* Off now, as before: genpd may turn ANE_SYS off. */
				pm_runtime_put_sync_suspend(dev);
			} else {
				pm_runtime_mark_last_busy(dev);
				pm_runtime_put_autosuspend(dev);
			}
		}
		if (!ret)
			return NOTIFY_DONE;
		ane_fw_sleep_unblock(b);
		dev_warn_once(&b->pdev->dev, ANE_FW_SLEEP_REFUSED);
		return NOTIFY_BAD;
	}
	/* With a warm sleep, hibernation and restore stay refused. */
	if (ane_fw_sleep_refused_cycle(event, retained, true)) {
		if (event == PM_SUSPEND_PREPARE)
			ane_fw_sleep_unblock(b);
		dev_warn_once(&b->pdev->dev, ANE_FW_SLEEP_REFUSED);
		return NOTIFY_BAD;
	}
	return NOTIFY_DONE;
}

static int ane_fw_retain(struct ane_fw_backend *b)
{
	int ret;

	if (b->retained)
		return 0;

	/*
	 * The kexec blocker takes built-in users only. A module, like the H16
	 * backend, pins itself and refuses system sleep, but cannot veto kexec.
	 */
	if (IS_BUILTIN(CONFIG_DRM_ACCEL_ANE)) {
		ret = kexec_block(&ane_fw_kexec);
		if (ret)
			return ret;
	}
	/*
	 * The PM notifier was registered at init: registering it here, under
	 * b->lock, would order the PM chain rwsem after b->lock, while
	 * ane_fw_pm_event() takes them the other way round.
	 */
	__module_get(THIS_MODULE);
	WRITE_ONCE(b->retained, true);
	return 0;
}

/*
 * iommu_map and iommu_map_sgtable include the DART's normal range
 * synchronization and propagate its timeout. Extra invalidates do not fix
 * stale output BAR bindings between programs; the transport's queued first
 * EXECUTE after a program change does.
 */
static int ane_fw_map_status(struct ane_fw_backend *b)
{
	for (unsigned int i = 0; i < ane_fw_dart_count(b->soc); i++)
		if (ane_rd32(b, b->dart[i] + 0x100))
			return -EIO;
	return 0;
}

static int ane_fw_map(struct ane_fw_backend *b, u64 dva, phys_addr_t pa,
		      size_t size, int prot)
{
	int ret = iommu_map(b->domain, dva, pa, size, prot, GFP_KERNEL);

	return ret ?: ane_fw_map_status(b);
}

/*
 * Pages, CPU alias and cache maintenance of a cached surface no longer mapped
 * for the engine (failed allocation before mapping, or after iommu_unmap()).
 */
static void ane_fw_pages_release(struct ane_fw_backend *b, struct ane_fw_mapping *m)
{
	if (m->sgt.sgl) {
		if (m->dma_mapped)
			dma_unmap_sgtable(b->memory, &m->sgt, DMA_BIDIRECTIONAL,
					  DMA_ATTR_SKIP_CPU_SYNC);
		sg_free_table(&m->sgt);
	}
	if (m->surface.cpu)
		vunmap(m->surface.cpu);
	ane_fw_pages_free(m->pages, m->surface.size);
}

/*
 * A cached surface from discontiguous pages: blocks of the DART granule or
 * larger, charged to the caller's memcg, with a contiguous CPU alias (vmap)
 * and DVA range. The firmware runs from whatever the DARTs map, so nothing
 * needs a contiguous physical range the size of the program, which only CMA
 * could give (a 66 MB H17 program needed cma=256M). b->memory is dma-direct;
 * its mapping only does the cache maintenance, so its addresses must be the
 * physical ones.
 */
static bool ane_fw_program_coherent(const struct ane_fw_backend *b)
{
	return dev_is_dma_coherent(&b->pdev->dev);
}

static int ane_fw_alloc_pages(struct ane_fw_backend *b, size_t size, struct ane_fw_mapping *m)
{
	struct scatterlist *sg;
	int min_order, ret;
	unsigned int i;

	min_order = ane_fw_pages_granule_order(b->domain->pgsize_bitmap);
	if (min_order < 0)
		return min_order;
	m->pages = ane_fw_pages_alloc(size, min_order, get_order(SZ_2M),
				      GFP_KERNEL_ACCOUNT | __GFP_ZERO | __GFP_RETRY_MAYFAIL);
	if (IS_ERR(m->pages)) {
		ret = PTR_ERR(m->pages);
		m->pages = NULL;
		return ret;
	}
	m->surface.size = size;
	m->surface.cpu = vmap(m->pages, size >> PAGE_SHIFT, VM_MAP, PAGE_KERNEL);
	if (!m->surface.cpu)
		return -ENOMEM;
	ret = sg_alloc_table_from_pages(&m->sgt, m->pages, size >> PAGE_SHIFT, 0, size,
					GFP_KERNEL_ACCOUNT | __GFP_NOWARN);
	if (ret)
		return ret;
	if (ane_fw_program_coherent(b))
		return 0;
	/* Writes the zeroes back before a non-snooping engine sees the pages. */
	ret = dma_map_sgtable(b->memory, &m->sgt, DMA_BIDIRECTIONAL, 0);
	if (ret)
		return ret;
	m->dma_mapped = true;
	if (m->sgt.nents != m->sgt.orig_nents)
		return -EIO;
	for_each_sgtable_dma_sg(&m->sgt, sg, i)
		if (sg_dma_address(sg) != sg_phys(sg) || sg_dma_len(sg) != sg->length)
			return -EIO;
	return 0;
}

/*
 * Coherent (uncached) memory for firmware-owned state, or, with cached,
 * CPU-cacheable memory for program surfaces that the CPU copies to and from
 * on every request. The engine does not snoop either; cached surfaces are
 * kept coherent by ane_fw_program_sync() around each use.
 */
static int ane_fw_alloc_mem(struct ane_fw_backend *b, u64 dva, size_t size,
			    int prot, bool cached, struct ane_fw_surface *s)
{
	struct ane_fw_mapping *m;
	int ret;

	/* No memory for a range the window cannot hold. */
	if (dva == ANE_FW_WINDOW_ANY && size > ANE_FW_WINDOW)
		return -ENOSPC;

	m = kzalloc_obj(*m);
	if (!m)
		return -ENOMEM;
	if (cached) {
		ret = ane_fw_alloc_pages(b, size, m);
		if (ret) {
			/* Never mapped for the engine: free it all now. */
			ane_fw_pages_release(b, m);
			kfree(m);
			return ret;
		}
		/* The mapping: ane_fw_program_sync() maintains the whole of it. */
		m->surface.handle = (uintptr_t)m;
	} else {
		m->surface.cpu = dma_alloc_coherent(b->memory, size, &m->physical,
						    GFP_KERNEL);
		if (!m->surface.cpu) {
			kfree(m);
			return -ENOMEM;
		}
	}
	mutex_lock(&b->window_lock);
	if (dva == ANE_FW_WINDOW_ANY) {
		ret = drm_mm_insert_node_in_range(&b->dva_window, &m->node, size, SZ_16K, 0,
						  ANE_FW_ALLOC_DVA,
						  ANE_FW_ALLOC_DVA + ANE_FW_WINDOW,
						  DRM_MM_INSERT_LOW);
		if (ret) {
			mutex_unlock(&b->window_lock);
			if (cached)
				ane_fw_pages_release(b, m);
			else
				dma_free_coherent(b->memory, size, m->surface.cpu, m->physical);
			kfree(m);
			return ret;
		}
		dva = m->node.start;
	}
	m->surface.dva = dva;
	m->surface.size = size;
	/*
	 * Record before publication, including a failed/partial mapping: it
	 * keeps its memory and range until reset.
	 */
	list_add_tail(&m->list, &b->mappings);
	mutex_unlock(&b->window_lock);
	if (cached) {
		ssize_t mapped = iommu_map_sgtable(b->domain, dva, &m->sgt, prot);

		ret = mapped < 0 ? mapped : (size_t)mapped != size ? -EIO : ane_fw_map_status(b);
	} else {
		ret = ane_fw_map(b, dva, m->physical, size, prot);
	}
	if (!ret)
		*s = m->surface;
	return ret;
}

static int ane_fw_alloc_at(struct ane_fw_backend *b, u64 dva, size_t size,
			   int prot, struct ane_fw_surface *s)
{
	return ane_fw_alloc_mem(b, dva, size, prot, false, s);
}

static int ane_fw_alloc(void *ctx, size_t size, u32 tag, struct ane_fw_surface *s)
{
	struct ane_fw_backend *b = ctx;
	int ret;

	if (!size || size > ANE_FW_SHARED_TOTAL)
		return -ENOSPC;
	ret = ane_fw_alloc_at(b, ANE_FW_WINDOW_ANY, size, IOMMU_READ | IOMMU_WRITE, s);
	if (!ret)
		dev_dbg(&b->pdev->dev, "SHAREDMALLOC tag=%#x bytes=%zu\n", tag, size);
	return ret;
}

static u64 ane_fw_load64(void *ctx, const void *p)
{
	return le64_to_cpu(READ_ONCE(*(__le64 *)p));
}

static void ane_fw_store64(void *ctx, void *p, u64 value)
{
	WRITE_ONCE(*(__le64 *)p, cpu_to_le64(value));
}

static void ane_fw_rmb(void *ctx)
{
	dma_rmb();
}

static void ane_fw_wmb(void *ctx)
{
	dma_wmb();
}

static u32 ane_fw_read32(void *ctx, u32 reg)
{
	struct ane_fw_backend *b = ctx;

	return ane_rd32(b, b->engine + reg);
}

static void ane_fw_write32(void *ctx, u32 reg, u32 value)
{
	struct ane_fw_backend *b = ctx;

	ane_wr32(b, value, b->engine + reg);
	if (reg == b->soc->irq_ack) {
		/* Complete the snapshot acknowledgment before coherent ring reads. */
		mb();
	}
}

static u64 ane_fw_now(void *ctx)
{
	return ktime_get_ns();
}

/*
 * Every wait polls, with the shared pacing (see ane_fw_poll_sleep_us()):
 * busy steps for the first 30 us, then short sleeps, backing off for long
 * waits such as a stalled request.
 */
static void ane_fw_irq_pause(struct ane_fw_backend *b, u64 waited_ns)
{
	unsigned int min_us, max_us;
	unsigned long seq = 0;
	bool armed = false;
	long ret;

	min_us = ane_fw_poll_sleep_us(waited_ns, &max_us);
	scoped_guard(spinlock_irqsave, &b->irq_lock) {
		if (b->irq_wait) {
			seq = b->irq_seq;
			if (!b->irq_armed) {
				b->irq_armed = true;
				enable_irq(b->irq);
			}
			armed = true;
		}
	}
	if (!armed) {
		ane_fw_poll_pause(waited_ns);
		return;
	}
	ret = wait_event_hrtimeout(b->irq_wq, READ_ONCE(b->irq_seq) != seq,
				   us_to_ktime(min_us));
	scoped_guard(spinlock_irqsave, &b->irq_lock) {
		if (ret)
			b->irq_timeouts++;
		else
			b->irq_wakeups++;
	}
}

static void ane_fw_pause(void *ctx, u64 waited_ns)
{
	struct ane_fw_backend *b = ctx;

	if (READ_ONCE(b->irq_wait) && waited_ns >= ANE_FW_POLL_SPIN_NS &&
	    !READ_ONCE(b->transport.error))
		ane_fw_irq_pause(b, waited_ns);
	else
		ane_fw_poll_pause(waited_ns);
}

static int ane_fw_mbox_enqueue(void *ctx, u64 word0, u64 word1)
{
	struct ane_fw_backend *b = ctx;

	if (b->mbox_tx_write - b->mbox_tx_read == ARRAY_SIZE(b->mbox_tx))
		return -ENOSPC;
	b->mbox_tx[b->mbox_tx_write % ARRAY_SIZE(b->mbox_tx)].word0 = word0;
	b->mbox_tx[b->mbox_tx_write % ARRAY_SIZE(b->mbox_tx)].word1 = word1;
	b->mbox_tx_write++;
	return 0;
}

static void ane_fw_mbox_drain(struct ane_fw_backend *b)
{
	unsigned int i;

	if (!b->mbox)
		return;
	for (i = 0; i < 16; i++) {
		u64 word0, word1;
		int ret;

		if (!(ane_rd32(b, b->mbox + 0x20) & 0xf))
			break;
		word0 = ane_rd64(b, b->mbox + 0x00);
		word1 = ane_rd64(b, b->mbox + 0x08);
		dev_dbg(&b->pdev->dev, "H18 ANE mbox RX %016llx %016llx\n", word0, word1);
		if (b->rtk_failed)
			continue;
		ret = ane_fw_rtk_receive(&b->rtk, word0, word1, b, ane_fw_mbox_enqueue);
		if (ret == -EOPNOTSUPP) {
			dev_dbg(&b->pdev->dev,
				"H18 ANE RTKit message ignored (%016llx %016llx)\n",
				word0, word1);
		} else if (ret) {
			dev_info(&b->pdev->dev,
				 "H18 ANE RTKit message declined %d (%016llx %016llx)\n",
				 ret, word0, word1);
			b->rtk_failed = true;
		}
	}
	for (i = 0; i < 16 && b->mbox_tx_read != b->mbox_tx_write; i++) {
		u32 index = b->mbox_tx_read % ARRAY_SIZE(b->mbox_tx);

		if (!((ane_rd32(b, b->mbox + 0x20) >> 8) & 0xf))
			break;
		ane_wr64(b, b->mbox_tx[index].word0, b->mbox + 0x10);
		/* Publish word 0 before the word-1 FIFO commit. */
		wmb();
		ane_wr64(b, b->mbox_tx[index].word1, b->mbox + 0x18);
		dev_dbg(&b->pdev->dev, "H18 ANE mbox TX %016llx %016llx\n",
			b->mbox_tx[index].word0, b->mbox_tx[index].word1);
		b->mbox_tx_read++;
	}
}

static void ane_fw_mbox_reset(struct ane_fw_backend *b)
{
	unsigned int i;

	if (!b->mbox)
		return;
	b->rtk = (struct ane_fw_rtk){};
	b->mbox_tx_read = 0;
	b->mbox_tx_write = 0;
	b->rtk_failed = false;
	for (i = 0; i < 16; i++) {
		if (!(ane_rd32(b, b->mbox + 0x20) & 0xf))
			break;
		(void)ane_rd64(b, b->mbox + 0x00);
		(void)ane_rd64(b, b->mbox + 0x08);
	}
}

static int ane_fw_mbox_tx_wait(struct ane_fw_backend *b, u64 word0, u64 word1,
			       u32 ack_type, u16 ack_state)
{
	u64 deadline = ktime_get_ns() + NSEC_PER_SEC;

	while (!((ane_rd32(b, b->mbox + 0x20) >> 8) & 0xf)) {
		if (ktime_get_ns() >= deadline)
			return -ETIMEDOUT;
		usleep_range(50, 100);
	}
	ane_wr64(b, word0, b->mbox + 0x10);
	/* Publish word 0 before the word-1 FIFO commit. */
	wmb();
	ane_wr64(b, word1, b->mbox + 0x18);
	dev_dbg(&b->pdev->dev, "H18 ANE mbox TX %016llx %016llx\n", word0, word1);

	for (;;) {
		if (ktime_get_ns() >= deadline)
			return -ETIMEDOUT;
		if (ane_rd32(b, b->mbox + 0x20) & 0xf) {
			u64 r0 = ane_rd64(b, b->mbox + 0x00);
			u64 r1 = ane_rd64(b, b->mbox + 0x08);

			dev_dbg(&b->pdev->dev, "H18 ANE mbox RX %016llx %016llx\n", r0, r1);
			if (!(r1 & 0xff) && ((r0 >> 52) & 0xff) == ack_type &&
			    (r0 & 0xffff) == ack_state)
				return 0;
			if (!b->rtk_failed) {
				int ret = ane_fw_rtk_receive(&b->rtk, r0, r1, b,
							     ane_fw_mbox_enqueue);

				if (ret == -EOPNOTSUPP)
					dev_dbg(&b->pdev->dev,
						"H18 ANE RTKit message ignored (%016llx %016llx)\n",
						r0, r1);
				else if (ret)
					dev_info(&b->pdev->dev,
						 "H18 ANE RTKit message during shutdown %d (%016llx %016llx)\n",
						 ret, r0, r1);
			}
			continue;
		}
		usleep_range(50, 100);
	}
}

static int ane_fw_mbox_shutdown(struct ane_fw_backend *b)
{
	int ret;

	/* Quiesce AP then sleep IOP, matching apple_rtkit_shutdown(). */
	ret = ane_fw_mbox_tx_wait(b, ANE_FW_RTK_TYPE(0xb) | 0x10, 0, 0xb, 0x10);
	if (ret)
		return ret;
	return ane_fw_mbox_tx_wait(b, ANE_FW_RTK_TYPE(6) | 0x1, 0, 7, 0x1);
}

static void ane_fw_relax(void *ctx, u64 waited_ns)
{
	ane_fw_mbox_drain(ctx);
	ane_fw_pause(ctx, waited_ns);
}

static void ane_fw_refused(void *ctx, u64 word0, u64 word1, u64 word2, int error)
{
	struct ane_fw_backend *b = ctx;

	dev_info(&b->pdev->dev, "SHAREDMALLOC refused tuple=%#llx/%#llx/%#llx error=%d\n",
		 word0, word1, word2, error);
}

static void ane_fw_cold_shared_note(void *ctx, const char *event, u64 dva, u64 size, u32 tag)
{
	struct ane_fw_backend *b = ctx;

	dev_dbg(&b->pdev->dev, "SHAREDMALLOC %s tag=%#x bytes=%llu dva=%#llx\n",
		event, tag, size, dva);
}

static int ane_fw_peer_pin_pages(struct ane_fw_peer_map *m, struct sg_table *sgt)
{
	struct scatterlist *sg;
	unsigned int i, n = 0, idx = 0;

	for_each_sgtable_sg(sgt, sg, i)
		n += DIV_ROUND_UP(sg->offset + sg->length, PAGE_SIZE);
	if (!n)
		return 0;
	m->pages = kvcalloc(n, sizeof(*m->pages), GFP_KERNEL);
	if (!m->pages)
		return -ENOMEM;
	for_each_sgtable_sg(sgt, sg, i) {
		struct page *page = sg_page(sg);
		unsigned int cnt = DIV_ROUND_UP(sg->offset + sg->length, PAGE_SIZE);

		for (unsigned int j = 0; j < cnt; j++) {
			get_page(page + j);
			m->pages[idx++] = page + j;
		}
	}
	m->npages = idx;
	return 0;
}

static void ane_fw_peer_unpin_pages(struct ane_fw_peer_map *m)
{
	if (!m->pages)
		return;
	for (unsigned int i = 0; i < m->npages; i++)
		put_page(m->pages[i]);
	kvfree(m->pages);
	m->pages = NULL;
	m->npages = 0;
}

static void ane_fw_peer_release_backing(struct ane_fw_peer_map *m)
{
	if (m->id && m->put_surface) {
		m->put_surface(m->peer_ctx, m->id);
		m->id = 0;
		m->put_surface = NULL;
		m->peer_ctx = NULL;
	}
	ane_fw_peer_unpin_pages(m);
}

static int ane_fw_peer_map_pages(struct ane_fw_backend *b, u32 id, struct sg_table *sgt,
				 size_t size, u64 *dva)
{
	struct ane_fw_peer_map *m;
	ssize_t mapped;
	int ret;

	if (!size || !IS_ALIGNED(size, SZ_16K) || !b->domain)
		return -EINVAL;
	m = kzalloc_obj(*m);
	if (!m)
		return -ENOMEM;
	m->id = id;
	m->size = size;
	if (id && b->peer.ops && b->peer.ops->put_surface) {
		m->put_surface = b->peer.ops->put_surface;
		m->peer_ctx = b->peer.ctx;
	}
	ret = ane_fw_peer_pin_pages(m, sgt);
	if (ret) {
		kfree(m);
		return ret;
	}
	mutex_lock(&b->window_lock);
	ret = drm_mm_insert_node_in_range(&b->dva_window, &m->range, size, SZ_16K, 0,
					  ANE_FW_ALLOC_DVA, ANE_FW_ALLOC_DVA + ANE_FW_WINDOW,
					  DRM_MM_INSERT_LOW);
	if (!ret) {
		m->dva = m->range.start;
		list_add_tail(&m->node, &b->peer_maps);
	}
	mutex_unlock(&b->window_lock);
	if (ret) {
		ane_fw_peer_unpin_pages(m);
		kfree(m);
		return ret;
	}
	mapped = iommu_map_sgtable(b->domain, m->dva, sgt,
				   IOMMU_READ | IOMMU_WRITE | IOMMU_CACHE);
	if (mapped != (ssize_t)size) {
		if (mapped > 0)
			iommu_unmap(b->domain, m->dva, mapped);
		mutex_lock(&b->window_lock);
		list_del(&m->node);
		drm_mm_remove_node(&m->range);
		mutex_unlock(&b->window_lock);
		ane_fw_peer_unpin_pages(m);
		kfree(m);
		return mapped < 0 ? mapped : -EIO;
	}
	*dva = m->dva;
	return 0;
}

static void ane_fw_peer_unmap_one(struct ane_fw_backend *b, struct ane_fw_peer_map *m)
{
	if (b->domain)
		iommu_unmap(b->domain, m->dva, m->size);
	mutex_lock(&b->window_lock);
	list_del(&m->node);
	drm_mm_remove_node(&m->range);
	mutex_unlock(&b->window_lock);
	ane_fw_peer_release_backing(m);
	kfree(m);
}

static int ane_fw_peer_map(void *ctx, u32 id, u64 *dva, u64 *size)
{
	struct ane_fw_backend *b = ctx;
	struct sg_table *sgt;
	size_t bytes;
	int ret;

	if (!b->peer_on || !id)
		return -ENODEV;
	ret = b->peer.ops->get_surface(b->peer.ctx, id, &sgt, &bytes);
	if (ret)
		return ret;
	ret = ane_fw_peer_map_pages(b, id, sgt, bytes, dva);
	if (ret) {
		if (b->peer.ops->put_surface)
			b->peer.ops->put_surface(b->peer.ctx, id);
		return ret;
	}
	*size = bytes;
	dev_dbg(&b->pdev->dev, "H17 peer surface %#x mapped at %#llx, %zx bytes\n",
		id, *dva, bytes);
	return 0;
}

static int ane_fw_peer_unmap(void *ctx, u64 dva)
{
	struct ane_fw_backend *b = ctx;
	struct ane_fw_peer_map *m, *found = NULL;

	mutex_lock(&b->window_lock);
	list_for_each_entry(m, &b->peer_maps, node) {
		if (m->id && m->dva == dva) {
			found = m;
			break;
		}
	}
	mutex_unlock(&b->window_lock);
	if (!found)
		return -ENOENT;
	dev_dbg(&b->pdev->dev, "H17 peer surface %#x unmapped\n", found->id);
	ane_fw_peer_unmap_one(b, found);
	return 0;
}

/*
 * Drop peer DVA mappings and any retained backing kept when a detach arrived
 * while the engine was powered off or could not be quiesced. Caller guarantees
 * the engine and DARTs are on (with any prior hung firmware already proven
 * off); peer_stale_lock serializes callback invocation against peer release.
 */
static void ane_fw_peer_drain_stale(struct ane_fw_backend *b)
{
	LIST_HEAD(stale);
	struct ane_fw_peer_map *m, *next;

	mutex_lock(&b->peer_stale_lock);
	mutex_lock(&b->window_lock);
	list_splice_init(&b->peer_stale, &stale);
	mutex_unlock(&b->window_lock);
	list_for_each_entry_safe(m, next, &stale, node) {
		if (b->domain)
			iommu_unmap(b->domain, m->dva, m->size);
		mutex_lock(&b->window_lock);
		list_del(&m->node);
		drm_mm_remove_node(&m->range);
		mutex_unlock(&b->window_lock);
		ane_fw_peer_release_backing(m);
		kfree(m);
	}
	mutex_unlock(&b->peer_stale_lock);
}

static void ane_fw_peer_unmap_all(struct ane_fw_backend *b, bool hw_on, bool retain)
{
	LIST_HEAD(maps);
	struct ane_fw_peer_map *m, *next;

	mutex_lock(&b->window_lock);
	list_splice_init(&b->peer_maps, &maps);
	mutex_unlock(&b->window_lock);
	list_for_each_entry_safe(m, next, &maps, node) {
		list_del(&m->node);
		if (retain) {
			/*
			 * Engine and in-flight DMA could not be proven stopped:
			 * retain both DART mappings and backing references until
			 * recovery proves the engine off.
			 */
			mutex_lock(&b->window_lock);
			list_add_tail(&m->node, &b->peer_stale);
			mutex_unlock(&b->window_lock);
		} else if (hw_on) {
			if (b->domain)
				iommu_unmap(b->domain, m->dva, m->size);
			mutex_lock(&b->window_lock);
			drm_mm_remove_node(&m->range);
			mutex_unlock(&b->window_lock);
			ane_fw_peer_release_backing(m);
			kfree(m);
		} else {
			ane_fw_peer_release_backing(m);
			mutex_lock(&b->window_lock);
			list_add_tail(&m->node, &b->peer_stale);
			mutex_unlock(&b->window_lock);
		}
	}
}

static void ane_fw_peer_arm(struct ane_fw_backend *b)
{
	if (b->irq < 0 || b->soc->irq_role != ANE_FW_IRQ_CHANNELS)
		return;
	scoped_guard(spinlock_irqsave, &b->irq_lock) {
		if (READ_ONCE(b->peer_on) && b->irq_wait && !b->irq_armed) {
			b->irq_armed = true;
			enable_irq(b->irq);
		}
	}
}

static void ane_fw_peer_work(struct work_struct *work)
{
	struct ane_fw_backend *b = container_of(work, struct ane_fw_backend, peer_work);
	int ret = 0;

	mutex_lock(b->session.lock);
	if (b->peer_on)
		ret = ane_h16_session_service(&b->session);
	mutex_unlock(b->session.lock);
	if (ret)
		dev_err_ratelimited(&b->pdev->dev, "H17 peer service failed, error %d\n", ret);
	ane_fw_peer_arm(b);
}

struct device *ane_fw_cold_peer_find(struct device_node *np)
{
	struct ane_fw_backend *b = ane_backend;

	if (!b || !b->pdev || b->pdev->dev.of_node != np || !b->session.lock)
		return NULL;
	if (READ_ONCE(b->stage) == ANE_STAGE_QUARANTINED)
		return NULL;
	get_device(&b->pdev->dev);
	return &b->pdev->dev;
}

/*
 * Power down the engine after a failed peer SET2/UNSET2 while it is still
 * running, so a hung firmware cannot ring the peer or touch its memory as
 * the peer tears down next. Caller holds b->session.lock.
 */
static void ane_fw_peer_quiesce(struct ane_fw_backend *b)
{
	struct device *dev = &b->pdev->dev;
	bool in_sleep = READ_ONCE(b->in_sleep);
	int qret;

	if (!in_sleep &&
	    ane_fw_dart_idle_wait(b, 1000, ANE_FW_HUNG_DRAIN_MS * USEC_PER_MSEC)) {
		dev_err(dev,
			"H17 ANE: peer teardown failed with DMA still in flight after %u ms; leaving power on\n",
			ANE_FW_HUNG_DRAIN_MS);
		return;
	}
	qret = ane_fw_hung_down(b, !in_sleep);
	if (qret)
		dev_err(dev, "H17 ANE: failed to power down after peer teardown error (%d)\n",
			qret);
}

int ane_fw_cold_peer_attach(struct device *dev, const struct apple_ane_peer *peer,
			    phys_addr_t *doorbell, u32 *doorbell_value)
{
	struct ane_fw_backend *b = ane_backend;
	const struct ane_fw_platform *soc;
	struct resource *res;
	bool armed_peer = false, quiesced = false, retain = false;
	u64 tx, rx, afpp = 0;
	u32 mcache = 0;
	int ret;

	if (!b || !b->pdev || &b->pdev->dev != dev)
		return -ENODEV;
	soc = b->soc;
	if (!peer || !peer->ops || !peer->ops->get_surface || !peer->tx || !peer->rx ||
	    !peer->ring_size || peer->ring_size > U32_MAX || !peer->doorbell)
		return -EINVAL;
	res = platform_get_resource_byname(b->pdev, IORESOURCE_MEM, "engine");
	if (!soc->peer_doorbell || !res)
		return -EOPNOTSUPP;
	/* Keep the engine from runtime-suspending while the peer is attached. */
	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		return ret;
	ret = ane_h16_session_enter(&b->session, false);
	if (ret)
		goto put;
	if (b->peer_on) {
		ret = -EBUSY;
		goto unlock;
	}
	ane_fw_peer_drain_stale(b);
	mcache = b->peer_mcache;
	b->peer = *peer;
	ret = ane_fw_peer_map_pages(b, 0, peer->tx, peer->ring_size, &tx);
	if (!ret)
		ret = ane_fw_peer_map_pages(b, 0, peer->rx, peer->ring_size, &rx);
	if (!ret && peer->networks)
		ret = ane_fw_peer_map_pages(b, 0, peer->networks,
					    ALIGN(peer->networks_size, SZ_16K), &afpp);
	if (ret)
		goto unmap;
	b->peer_ep = (struct ane_h16_endpoint) {
		.index = 0,
		.tx_dva = tx,
		.tx_size = peer->ring_size,
		.rx_dva = rx,
		.rx_size = peer->ring_size,
		.doorbell = peer->doorbell,
		.doorbell_value = peer->doorbell_value,
		.afpp_dva = afpp,
		.afpp_size = peer->networks ? peer->networks_size : 0,
		.spill_dsid = peer->networks ? soc->peer_spill_dsid : 0,
		.mcache_ready = b->peer_mcache_ready,
	};
	/* Map requests may follow SET2 at once. */
	WRITE_ONCE(b->peer_on, true);
	armed_peer = true;
	ret = ane_h16_session_peer_set(&b->session, &b->peer_ep, &mcache);
	if (ret) {
		if (b->session.quarantined && READ_ONCE(b->powered)) {
			ane_fw_peer_quiesce(b);
			quiesced = !READ_ONCE(b->powered);
			retain = !quiesced;
		}
		WRITE_ONCE(b->peer_on, false);
		goto unmap;
	}
	mutex_unlock(b->session.lock);
	ane_fw_peer_arm(b);
	*doorbell = res->start + soc->peer_doorbell;
	*doorbell_value = soc->peer_doorbell_value;
	dev_info(dev, "H17 peer endpoint set: rings %#llx/%#llx, networks %#llx/%#zx, mcache %#x\n",
		 tx, rx, afpp, peer->networks ? peer->networks_size : 0, mcache);
	return 0;
unmap:
	ane_fw_peer_unmap_all(b, !quiesced && !retain, retain);
unlock:
	mutex_unlock(b->session.lock);
	if (armed_peer) {
		if (b->irq >= 0)
			synchronize_irq(b->irq);
		cancel_work_sync(&b->peer_work);
	}
put:
	if (quiesced) {
		pm_runtime_put_sync_suspend(dev);
	} else {
		pm_runtime_mark_last_busy(dev);
		pm_runtime_put_autosuspend(dev);
	}
	dev_err(dev, "H17 peer endpoint refused, error %d\n", ret);
	return ret;
}

void ane_fw_cold_peer_detach(struct device *dev)
{
	struct ane_fw_backend *b = ane_backend;
	bool hw_on, quiesced = false, retain = false;
	int ret;

	if (!b || !b->pdev || &b->pdev->dev != dev)
		return;
	mutex_lock(b->session.lock);
	if (!b->peer_on) {
		mutex_unlock(b->session.lock);
		return;
	}
	/*
	 * Under the session lock, sleep/park transitions set asleep before
	 * cutting power; if the engine is already off, defer DART unmaps to
	 * the next power-up/attach so we never touch powered-off ANE DARTs.
	 */
	hw_on = READ_ONCE(b->powered) && !b->session.asleep && !b->session.parked;
	ret = ane_h16_session_peer_unset(&b->session, &b->peer_ep);
	/*
	 * A firmware that did not let go of the endpoint (quarantined now, to
	 * be recovered) may still ring the peer or touch its surfaces as the
	 * peer powers down next: stop the engine before releasing mappings, or
	 * retain the mappings and backing until the engine is proven off.
	 */
	if (ret && hw_on) {
		ane_fw_peer_quiesce(b);
		quiesced = !READ_ONCE(b->powered);
		retain = !quiesced;
		hw_on = false;
	}
	WRITE_ONCE(b->peer_on, false);
	ane_fw_peer_unmap_all(b, hw_on, retain);
	mutex_unlock(b->session.lock);
	/* An IRQ that saw the peer may still queue the service. */
	if (b->irq >= 0)
		synchronize_irq(b->irq);
	cancel_work_sync(&b->peer_work);
	if (quiesced) {
		pm_runtime_put_sync_suspend(dev);
	} else {
		pm_runtime_mark_last_busy(dev);
		pm_runtime_put_autosuspend(dev);
	}
	if (ret)
		dev_err(dev, "H17 peer endpoint unset failed, error %d%s\n", ret,
			retain ? " (mappings retained until recovery)" : "");
	else
		dev_info(dev, "H17 peer endpoint unset%s\n", hw_on ? "" : " (DART unmap deferred)");
}

/*
 * Peer driver is releasing its ANE handle (e.g. remove): drop any stored
 * put_surface callbacks on retained mappings while keeping the pinned pages
 * until recovery proves the engine off. peer_stale_lock waits for any
 * in-flight ane_fw_peer_drain_stale() to finish its callbacks before returning.
 */
void ane_fw_cold_peer_release(struct device *dev)
{
	struct ane_fw_backend *b = ane_backend;
	struct ane_fw_peer_map *m;

	if (!b || !b->pdev || &b->pdev->dev != dev)
		return;
	mutex_lock(&b->peer_stale_lock);
	mutex_lock(&b->window_lock);
	list_for_each_entry(m, &b->peer_stale, node) {
		m->id = 0;
		m->put_surface = NULL;
		m->peer_ctx = NULL;
	}
	mutex_unlock(&b->window_lock);
	mutex_unlock(&b->peer_stale_lock);
}

static const struct ane_fw_transport_ops ane_fw_ops = {
	.load64 = ane_fw_load64, .store64 = ane_fw_store64,
	.read_barrier = ane_fw_rmb, .write_barrier = ane_fw_wmb,
	.read32 = ane_fw_read32, .write32 = ane_fw_write32,
	.now_ns = ane_fw_now, .relax = ane_fw_relax, .pause = ane_fw_pause,
	.alloc = ane_fw_alloc, .refused = ane_fw_refused,
	.shared_note = ane_fw_cold_shared_note,
	.peer_map = ane_fw_peer_map,
	.peer_unmap = ane_fw_peer_unmap,
};

/*
 * Power in the order the H17 U2 runs measured: genpd ANE_SYS on, PWGATE read,
 * CPU power state on, PWGATE request cleared, sub-block power state on. Only
 * then are the engine and DARTs read and checked for their reset state, before
 * Linux writes anything to the engine. A failed check after power-on retains
 * power and mappings until reboot, like any other quarantine.
 */
static int ane_fw_power(struct ane_fw_backend *b, bool raw_boot)
{
	struct device *dev = &b->pdev->dev;
	int ret;

	/*
	 * The bound device carries ANE_SYS itself (platform_probe attached it
	 * to its single domain), so genpd sees the engine's own reference.
	 */
	if (!dev->pm_domain || !ane_fw_bound_dev)
		return -ENODEV;
	b->power = dev;
	ret = ane_fw_power_up(b, raw_boot, true);
	/* The bring-up holds ANE_SYS now (or keeps it, quarantined). */
	ane_fw_bind_release(b);
	return ret;
}

static void ane_fw_apply_bridge_table(struct ane_fw_backend *b, void __iomem *base,
				      const struct ane_fw_bridge_op *ops, unsigned int count)
{
	unsigned int i;

	for (i = 0; i < count; i++) {
		void __iomem *reg = base + ops[i].offset;

		ane_wr32(b, ane_fw_bridge_op_apply(ane_rd32(b, reg), &ops[i]), reg);
	}
}

/*
 * The engine window's rows, then the xl window's. A SoC with xl rows gets
 * neither without the xl window: on T6050, leaving the xl rows out made
 * MobileNetV1 slower than no bridge setup at all.
 */
static void ane_fw_apply_bridge_ops(struct ane_fw_backend *b)
{
	if (b->soc->xl_bridge_op_count && !b->xl)
		return;
	ane_fw_apply_bridge_table(b, b->engine, b->soc->bridge_ops, b->soc->bridge_op_count);
	if (b->xl)
		ane_fw_apply_bridge_table(b, b->xl, b->soc->xl_bridge_ops,
					  b->soc->xl_bridge_op_count);
}

/*
 * ANE_SYS on, then the child power steps from the cold state, then (for a
 * cold boot) the engine's reset values, CE, and any per-SoC engine bridge
 * register updates. At boot and again after a power-down for sleep.
 */
static int ane_fw_power_up(struct ane_fw_backend *b, bool raw_boot, bool cold_engine)
{
	void __iomem *cpu = b->pmgr + b->soc->pmgr_cpu, *sub = b->pmgr + b->soc->pmgr_subblock;
	struct device *dev = &b->pdev->dev;
	u64 ce;
	int ret;

	/* Taken once; a failed attempt keeps it for the retry or the quarantine. */
	if (!b->power_ref && !b->in_rpm) {
		ret = pm_runtime_resume_and_get(b->power);
		if (ret < 0)
			return ret;
		b->power_ref = true;
	}
	if ((ane_rd32(b, b->pmgr + b->soc->pmgr_sys) & 0xff) != 0xff)
		return -EIO;
	/* The child state may not have moved since the probe stage. */
	ane_fw_snapshot_pmgr(b);
	ane_fw_snapshot_gate(b);
	if (!ane_fw_cold_pmgr_soc_valid(&b->cold, b->soc, raw_boot) ||
	    !ane_fw_cold_gate_soc_valid(&b->cold, b->soc)) {
		dev_info(dev, "H17 ANE: child power or gate not in the cold state; refusing (sys=%#x cpu=%#x sub=%#x gate=%#x/%#x)\n",
			 b->cold.sys, b->cold.cpu, b->cold.subblock,
			 b->cold.gate_request, b->cold.gate_ack);
		return -EPERM;
	}
	ane_wr32(b, ane_rd32(b, cpu) | 0xf, cpu);
	ret = ane_poll32(b, cpu, 0xff, 0xff, 1, 100000);
	if (ret)
		return ret;
	ane_wr32(b, 0, b->gate + 0xc);
	ret = ane_poll32(b, b->gate + 0xc, 3, 0, 1, 100000);
	if (ret)
		return ret;
	if (b->soc->cpu_with_sys) {
		ane_wr32(b, ane_rd32(b, cpu) | BIT(28), cpu);
		ret = ane_poll32(b, cpu, 0xff, 0xff, 1, 100000);
		if (ret)
			return ret;
	}
	ane_wr32(b, ane_rd32(b, sub) | 0xf, sub);
	ret = ane_poll32(b, sub, 0xff, 0xff, 1, 100000);
	if (ret)
		return ret;
	if (!b->soc->cpu_with_sys) {
		ret = ane_poll32(b, b->gate + 0x30, U32_MAX, 0, 1, 100000);
		if (ret)
			return ret;
	}
	WRITE_ONCE(b->powered, true);
	ane_fw_snapshot_engine(b);
	/* A warm resume finds a suspended firmware's state, not reset values. */
	if (cold_engine && !ane_fw_cold_engine_valid(&b->cold, b->soc)) {
		dev_info(dev, "H17 ANE: engine or DART not in its reset state; refusing (ctrl=%#x status=%#x rvbar=%#llx pending=%#x)\n",
			 b->cold.control, b->cold.status, b->cold.rvbar, b->cold.pending);
		for (unsigned int i = 0; i < ane_fw_dart_count(b->soc); i++)
			dev_info(dev, "H17 ANE: DART%u ver=%#x prot=%#x lock=%#x err=%#x\n",
				 i, b->cold.dart[i].version, b->cold.dart[i].protect,
				 b->cold.dart[i].lock, b->cold.dart[i].error);
		return -EPERM;
	}
	if (!b->soc->no_ce) {
		ane_wr64(b, 3, b->engine + 0x18a4000);
		ane_fw_trace(b, 'P', b->engine + 0x18a4008, 3);
		ret = readq_poll_timeout(b->engine + 0x18a4008, ce, (ce & 3) == 3, 1, 100000);
		if (ret)
			return ret;
		ane_wr64(b, 3, b->engine + 0x18a4008);
		if ((ane_rd64(b, b->engine + 0x18a4010) & 3) != 3 ||
		    ane_rd64(b, b->engine + 0x18a4018))
			return -EIO;
	}
	ane_fw_apply_bridge_ops(b);
	dev_dbg(dev, "ANE power: ANE_SYS on, child/PWGATE%s ready\n",
		b->soc->no_ce ? "" : "/CE");
	return 0;
}

static int ane_fw_dapf(struct ane_fw_backend *b)
{
	unsigned int i;

	for (i = 0; i < b->soc->dapf_count; i++) {
		void __iomem *r = b->engine + 0x1810000 + i * 0x40;
		u64 start = b->ranges[i * 2], end = b->ranges[i * 2 + 1];

		if (ane_rd32(b, b->dart[0] + 0x208) & BIT(2))
			return -EPERM;
		ane_wr32(b, 0x31, r);
		ane_wr32(b, lower_32_bits(start), r + 8);
		ane_wr32(b, upper_32_bits(start), r + 0xc);
		ane_wr32(b, lower_32_bits(end), r + 0x10);
		ane_wr32(b, upper_32_bits(end), r + 0x14);
		ane_wr32(b, 1, r + 0x20);
		if ((ane_rd32(b, r) & 0x333) != 0x31 || ane_rd64(b, r + 8) != start ||
		    ane_rd64(b, r + 0x10) != end || (ane_rd32(b, r + 0x20) & 0xffff) != 1)
			return -EIO;
	}
	return 0;
}

static bool ane_fw_code_pinned(const struct ane_fw_platform *soc,
			       const u8 code[SHA256_DIGEST_SIZE])
{
	return (soc->text_code_pin &&
		!memcmp(code, soc->text_code_pin, SHA256_DIGEST_SIZE)) ||
	       (soc->text_code_pin_alt &&
		!memcmp(code, soc->text_code_pin_alt, SHA256_DIGEST_SIZE));
}

/*
 * Whether TEXT is the build's firmware: as loaded (text_pin, measured) or as
 * code, with the loader-filled environment sections zeroed (text_code_pin,
 * from the image). Both digests are returned for the log; code is zero
 * without a code pin or with an environment table that does not fit TEXT.
 */
static bool ane_fw_text_pinned(const struct ane_fw_platform *soc, const u8 *text,
			       size_t size, u8 raw[SHA256_DIGEST_SIZE],
			       u8 code[SHA256_DIGEST_SIZE])
{
	static const u8 zero[256];
	struct sha256_ctx hash;
	size_t pos = 0;
	unsigned int i;
	bool ok;

	sha256(text, size, raw);
	ok = soc->text_pin && !memcmp(raw, soc->text_pin, SHA256_DIGEST_SIZE);
	memset(code, 0, SHA256_DIGEST_SIZE);
	if (!soc->text_code_pin || !soc->text_env[0].size)
		return ok;
	for (i = 0; i < ARRAY_SIZE(soc->text_env) && soc->text_env[i].size; i++) {
		const struct ane_fw_text_env *env = &soc->text_env[i];

		if (env->offset < pos || env->offset > size || env->size > size - env->offset)
			return ok;
		pos = env->offset + env->size;
	}
	sha256_init(&hash);
	pos = 0;
	for (i = 0; i < ARRAY_SIZE(soc->text_env) && soc->text_env[i].size; i++) {
		const struct ane_fw_text_env *env = &soc->text_env[i];
		size_t left = env->size;

		sha256_update(&hash, text + pos, env->offset - pos);
		while (left) {
			size_t n = min(left, sizeof(zero));

			sha256_update(&hash, zero, n);
			left -= n;
		}
		pos = env->offset + env->size;
	}
	sha256_update(&hash, text + pos, size - pos);
	sha256_final(&hash, code);
	return ok || ane_fw_code_pinned(soc, code);
}

/*
 * The loader's preload hand-off. apple,preload-data-sha256 is optional: with
 * it the private DATA copy must match the loader's digest of what it handed
 * off; without it, the live DATA at copy time (ane_fw_preload()).
 */
static int ane_fw_preload_metadata(struct ane_fw_backend *b, u64 physical[2],
				   u64 size[2], u64 dva[2], u8 data_pin[SHA256_DIGEST_SIZE],
				   bool *have_data_pin)
{
	struct device_node *np = b->pdev->dev.of_node;
	unsigned int i;
	int ret;

	if (!of_property_read_bool(np, "apple,firmware-preloaded") ||
	    of_property_count_u32_elems(np, "memory-region") != 2 ||
	    of_property_read_u64_array(np, "apple,firmware-iovas", dva, 2))
		return -ENODATA;
	*have_data_pin = !of_property_read_u8_array(np, "apple,preload-data-sha256",
						     data_pin, SHA256_DIGEST_SIZE);
	/* The same no-map, outside-System-RAM rule as the H16 preload. */
	for (i = 0; i < 2; i++) {
		const char *name;

		if (of_property_read_string_index(np, "memory-region-names", i, &name) ||
		    strcmp(name, i ? "firmware-data" : "firmware-text"))
			return -EINVAL;
		ret = ane_fw_preload_range(np, i, &physical[i], &size[i]);
		if (ret)
			return ret;
	}
	if (!ane_fw_preload_ranges_valid(b->soc, physical, size, dva))
		return -EINVAL;
	return 0;
}

static int ane_fw_preload(struct ane_fw_backend *b)
{
	u64 physical[2], size[2], dva[2], tail, tail_size;
	struct ane_fw_surface snapshots[2], heap_tail;
	u8 digest[SHA256_DIGEST_SIZE], code[SHA256_DIGEST_SIZE];
	u8 data_pin[SHA256_DIGEST_SIZE];
	bool have_data_pin;
	unsigned int i;
	int ret;

	ret = ane_fw_preload_metadata(b, physical, size, dva, data_pin, &have_data_pin);
	if (ret)
		return ret;
	for (i = 0; i < 2; i++) {
		void *source = memremap(physical[i], size[i], MEMREMAP_WB);
		struct sha256_ctx hash;

		if (!source)
			return -ENOMEM;
		/* Without a loader digest, the copy must match the live DATA. */
		if (i && !have_data_pin)
			sha256(source, size[i], data_pin);
		ret = ane_fw_alloc_at(b, dva[i], size[i],
				      IOMMU_READ | (i ? IOMMU_WRITE : 0), &snapshots[i]);
		if (!ret) {
			memcpy(snapshots[i].cpu, source, size[i]);
			b->preload[i] = snapshots[i];
			b->preload_phys[i] = physical[i];
		}
		memunmap(source);
		if (ret)
			return ret;
		if (!i) {
			/* The copy is what a reload after sleep must give back. */
			if (!ane_fw_text_pinned(b->soc, snapshots[0].cpu, size[0],
						b->text_digest, code))
				return -EKEYREJECTED;
			continue;
		}
		sha256_init(&hash);
		sha256_update(&hash, snapshots[i].cpu, size[i]);
		sha256_final(&hash, digest);
		if (memcmp(digest, data_pin, sizeof(digest)))
			return -EKEYREJECTED;
	}
	/* Preserve every personalized DATA byte, including the iBoot TLV table. */
	dma_wmb();
	memcpy(b->data_digest, data_pin, sizeof(b->data_digest));
	ret = ane_fw_heap_tail(dva, size, ANE_FW_POOL_DVA, &tail, &tail_size);
	if (ret || !tail_size)
		return ret;
	/* Zeroed by the coherent allocation; kept until reset like the preload. */
	ret = ane_fw_alloc_at(b, tail, tail_size, IOMMU_READ | IOMMU_WRITE, &heap_tail);
	if (!ret)
		b->heap_tail = heap_tail;
	if (!ret)
		dev_info(&b->pdev->dev, "ANE map: firmware heap tail at %#llx bytes %#llx\n",
			 tail, tail_size);
	return ret;
}

/* An earlier DAPF record already covers record i's 16 KiB page. */
static bool ane_fw_dapf_page_seen(const struct ane_fw_backend *b, unsigned int i)
{
	for (unsigned int j = 0; j < i; j++)
		if (round_down(b->ranges[j * 2], SZ_16K) == round_down(b->ranges[i * 2], SZ_16K))
			return true;
	return false;
}

static int ane_fw_prepare(struct ane_fw_backend *b)
{
	struct device *dev = &b->pdev->dev;
	unsigned int i;
	int ret;

	ret = ane_fw_power(b, ane_fw_raw_boot());
	if (ret)
		return ret;
	ret = of_dma_configure(dev, dev->of_node, true);
	if (ret)
		return ret;
	ret = iommu_device_claim_dma_owner(dev, b);
	if (ret)
		return ret;
	b->domain = iommu_paging_domain_alloc(dev);
	if (IS_ERR(b->domain))
		return PTR_ERR(b->domain);
	ret = iommu_attach_device(b->domain, dev);
	if (ret)
		return ret;
	if (!(b->domain->pgsize_bitmap & SZ_16K) || !b->domain->ops->iotlb_sync_map ||
	    b->domain->geometry.aperture_start ||
	    b->domain->geometry.aperture_end < ANE_FW_ALLOC_DVA + ANE_FW_WINDOW)
		return -ERANGE;
	b->memory = root_device_register("ane-fw-memory");
	if (IS_ERR(b->memory))
		return PTR_ERR(b->memory);
	ret = dma_coerce_mask_and_coherent(b->memory, DMA_BIT_MASK(64));
	if (ret)
		return ret;
	ret = ane_fw_preload(b);
	if (ret)
		return ret;
	for (i = 0; i < b->soc->dapf_count; i++) {
		u64 page = round_down(b->ranges[i * 2], SZ_16K);

		/* T6050's first two records share a PMGR page: map it once. */
		if (ane_fw_dapf_page_seen(b, i))
			continue;
		ret = ane_fw_map(b, page, page, SZ_16K, IOMMU_READ | IOMMU_WRITE | IOMMU_MMIO);
		if (ret)
			return ret;
	}
	ret = ane_fw_dapf(b);
	if (ret)
		return ret;
	ret = ane_fw_alloc_at(b, ANE_FW_POOL_DVA, SZ_256K,
			      IOMMU_READ | IOMMU_WRITE, &b->pool);
	if (ret)
		return ret;
	ret = ane_fw_alloc_at(b, ANE_FW_IPC_DVA, SZ_64K,
			      IOMMU_READ | IOMMU_WRITE, &b->ipc);
	if (ret)
		return ret;
	ret = ane_fw_alloc_at(b, ANE_FW_HEAP_DVA, 15 * SZ_1M,
			      IOMMU_READ | IOMMU_WRITE, &b->heap);
	if (!ret)
		dev_info(dev, "ANE map: reserved preload, SID0 on %u DARTs, DAPF verified\n",
			 ane_fw_dart_count(b->soc));
	return ret;
}

static int ane_fw_scratch_wait(struct ane_fw_backend *b, unsigned int cell, u32 wanted)
{
	void __iomem *reg = b->engine + b->soc->scratch + cell * 4;
	u64 deadline;

	if (!b->mbox)
		return ane_poll32(b, reg, U32_MAX, wanted, 100, 3000000);
	deadline = ktime_get_ns() + 3000000000ULL;
	for (;;) {
		ane_fw_mbox_drain(b);
		if (ane_rd32(b, reg) == wanted)
			return 0;
		if (ktime_get_ns() >= deadline)
			return -ETIMEDOUT;
		usleep_range(50, 100);
	}
}

static int ane_fw_boot(struct ane_fw_backend *b)
{
	void __iomem *scratch = b->engine + b->soc->scratch;
	u8 *init = b->pool.cpu + 0x180;
	u64 table;
	unsigned int i;
	int ret;

	/* A cold boot starts the firmware in Exclave mode again. */
	b->exclave_mode_stopped = false;
	ane_fw_mbox_reset(b);
	for (i = 0; i < 8; i++)
		ane_wr32(b, 0, scratch + i * 4);
	ane_wr32(b, 1, scratch + 6 * 4);
	ane_wr32(b, 0, b->engine + b->soc->wrapper + 0x44);
	dma_wmb();
	ane_wr32(b, 0x10, b->engine + b->soc->wrapper + 0x44);
	ret = ane_fw_scratch_wait(b, 7, 0x08042006);
	if (ret)
		return ret;
	dev_dbg(&b->pdev->dev, "ANE boot: READY\n");
	if (ane_rd32(b, scratch) != 8 || ane_rd32(b, scratch + 4) != 0xc440 ||
	    ane_rd32(b, scratch + 12) != 0xf00000 || ane_rd32(b, scratch + 16)) {
		dev_info(&b->pdev->dev, "ANE boot READY scratch mismatch: %#x %#x %#x %#x %#x\n",
			 ane_rd32(b, scratch), ane_rd32(b, scratch + 4),
			 ane_rd32(b, scratch + 8), ane_rd32(b, scratch + 12),
			 ane_rd32(b, scratch + 16));
		return -EPROTO;
	}
	put_unaligned_le64(b->ipc.dva, init + 8);
	put_unaligned_le64(ANE_FW_SPAN, init + 0x10);
	put_unaligned_le64(0xfc80000, init + 0x18);
	put_unaligned_le64(b->heap.dva, init + 0x20);
	put_unaligned_le64(b->heap.size, init + 0x28);
	put_unaligned_le64(0xc441, init + 0x50);
	put_unaligned_le64(b->pool.dva, init + 0x58);
	put_unaligned_le64(b->pool.size, init + 0x60);
	put_unaligned_le32(64, init + 0x68);
	put_unaligned_le32(4, init + 0x12c);
	dma_wmb();
	ane_wr32(b, lower_32_bits(b->pool.dva + 0x180), scratch);
	ane_wr32(b, upper_32_bits(b->pool.dva + 0x180), scratch + 4);
	ane_wr32(b, 0xf7fbdff9, scratch + 7 * 4);
	ret = ane_fw_scratch_wait(b, 7, 0x08042006);
	if (ret)
		return ret;
	table = (u64)ane_rd32(b, scratch + 4) << 32 | ane_rd32(b, scratch);
	if (table != b->ipc.dva)
		return -EPROTO;
	ret = ane_fw_transport_init(&b->transport, b->soc, &ane_fw_ops, b,
				    b->ipc, b->pool, 0x4000, table, ANE_FW_TABLE_SIZE);
	if (ret)
		return ret;
	ret = ane_fw_transport_arm(&b->transport);
	if (ret)
		return ret;
	ane_wr32(b, 0x08042006, scratch + 3 * 4);
	ret = ane_fw_scratch_wait(b, 3, 0);
	if (!ret)
		dev_dbg(&b->pdev->dev, "ANE boot: eight channels armed, scratch3 cleared (polled)\n");
	/* The firmware's table order, which the macOS channel selectors index. */
	for (i = 0; !ret && i < ANE_FW_CHANNELS; i++) {
		const struct ane_fw_channel *c = &b->transport.channels[i];

		dev_dbg(&b->pdev->dev,
			"ANE channel %s: table position %u, type %u, doorbell bit %u, %u slots at IPC +%#llx\n",
			ane_fw_channel_name(i), c->index, c->type, c->bit, c->slots, c->offset);
	}
	return ret;
}

static int ane_fw_command(struct ane_fw_backend *b, unsigned int channel,
			  void *command, size_t size, u64 deadline)
{
	struct ane_fw_transaction *tx = &b->transport.pending[channel];
	int ret;

	ret = ane_fw_transport_publish(&b->transport, channel, command, size, deadline);
	if (ret)
		return ret;
	ret = ane_fw_transport_wait(&b->transport, channel);
	if (!ret)
		memcpy(command, b->pool.cpu + tx->dva - b->pool.dva, size);
	return ret;
}

/*
 * SET_SNE_PMU_BASE2 (0x29) with the DT "pmgr" range base, once per firmware
 * boot, right after START, on the IO ring. macOS's command helper takes a
 * queue, not a table position: 0 is IO, 1 DEBUG, 2 DATA_CHAIN_H2T
 * (aneFirmwareCommandSend, 25G83), and 0x29 goes on queue 0, never DEBUG.
 */
static int ane_fw_pmu_base(struct ane_fw_backend *b)
{
	u8 command[ANE_FW_PMU_BASE_SIZE] = {};
	u64 base = b->window[1].pa;
	int ret;

	b->pmu_base_set = false;
	put_unaligned_le16(ANE_FW_CMD_SET_PMU_BASE, command + 4);
	put_unaligned_le64(base, command + 8);
	ret = ane_fw_command(b, ANE_FW_IO, command, sizeof(command),
			     ktime_get_ns() + ANE_FW_TIMEOUT_NS);
	dev_info(&b->pdev->dev, "H17 ANE: SET_SNE_PMU_BASE2 (0x29) %#llx on ring IO: %d\n",
		 base, ret);
	if (!ret)
		b->pmu_base_set = true;
	return ret;
}

static int ane_fw_reply_check(const u8 *reply, u16 id)
{
	if (get_unaligned_le32(reply) || get_unaligned_le16(reply + 4) != id)
		return -EPROTO;
	return get_unaligned_le16(reply + 6) ? -EREMOTEIO : 0;
}

/*
 * Configure the peer mcache spill DSID once per firmware boot, before any
 * user client creates a process: sending MCACHE_DSID_SET after a client
 * process exists leaves it unanswered and quarantines the session.
 */
static int ane_fw_peer_mcache_setup(struct ane_fw_backend *b)
{
	u8 command[ANE_H16_DSID_SET_SIZE];
	u16 id;
	int ret;

	b->peer_mcache = 0;
	b->peer_mcache_ready = false;
	if (!b->soc->peer_spill_dsid)
		return 0;

	ret = ane_h16_mcache_encode(command, ANE_H16_MCACHE_SIZE);
	if (ret)
		return ret;
	id = get_unaligned_le16(command + 4);
	ret = ane_fw_command(b, ANE_FW_IO, command, ANE_H16_MCACHE_SIZE,
			     ktime_get_ns() + ANE_FW_TIMEOUT_NS);
	if (!ret)
		ret = ane_fw_reply_check(command, id);
	if (ret)
		return ret;
	b->peer_mcache = get_unaligned_le32(command + 8);

	ret = ane_h16_dsid_set_encode(command, ANE_H16_DSID_SET_SIZE, 0,
				      b->soc->peer_spill_dsid);
	if (ret)
		return ret;
	id = get_unaligned_le16(command + 4);
	ret = ane_fw_command(b, ANE_FW_IO, command, ANE_H16_DSID_SET_SIZE,
			     ktime_get_ns() + ANE_FW_TIMEOUT_NS);
	if (!ret)
		ret = ane_fw_reply_check(command, id);
	if (ret)
		return ret;

	b->peer_mcache_ready = true;
	dev_info(&b->pdev->dev, "H17 ANE: mcache size %#x, spill DSID %#x\n",
		 b->peer_mcache, b->soc->peer_spill_dsid);
	return 0;
}

static int ane_fw_startup(struct ane_fw_backend *b)
{
	static const struct { u16 id, size; } commands[] = {
		{ 4, 12 }, { 0, 12 }, { 3, 16 }, { 0x22, 100 },
	};
	u8 command[100];
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(commands); i++) {
		memset(command, 0, sizeof(command));
		put_unaligned_le16(commands[i].id, command + 4);
		ret = ane_fw_command(b, ANE_FW_IO, command, commands[i].size,
				     ktime_get_ns() + ANE_FW_TIMEOUT_NS);
		if (ret)
			return ret;
		if (commands[i].id == 4 && get_unaligned_le32(command + 8))
			return -EPROTO;
		if (commands[i].id == 3 && ane_fw_config_status(command, 16))
			return -EPROTO;
		dev_dbg(&b->pdev->dev, "ANE startup: command %#x ack=0\n", commands[i].id);
		if (commands[i].id == 3)
			dev_dbg(&b->pdev->dev, "ANE CONFIG_GET tick=%u\n",
				get_unaligned_le32(command + 8));
		if (commands[i].id == 0x22)
			dev_dbg(&b->pdev->dev, "ANE RESOURCE_INFO: %*ph\n", 100, command);
		/* macOS order: START, then SET_SNE_PMU_BASE2, then CONFIG_GET. */
		if (commands[i].id == 0 && (b->soc->sleep_warm || ane_fw_clean_stop(b))) {
			ret = ane_fw_pmu_base(b);
			if (ret)
				return ret;
		}
	}
	/* The host flags macOS sets once the firmware is up (recorded, 25G83). */
	if (b->soc->macos_sleep) {
		ane_wr32(b, 1, b->engine + b->soc->scratch + 0x38);
		ane_wr32(b, 0, b->engine + b->soc->scratch + 0x40);
	}
	return ane_fw_peer_mcache_setup(b);
}

/* Private program mappings come from the same window as SHAREDMALLOC. */
static int ane_fw_program_map(void *ctx, size_t size, bool write, struct ane_fw_surface *out)
{
	struct ane_fw_backend *b = ctx;
	int prot = IOMMU_READ | (write ? IOMMU_WRITE : 0);

	if (!size || !IS_ALIGNED(size, SZ_16K))
		return -ENOSPC;
	if (ane_fw_program_coherent(b))
		prot |= IOMMU_CACHE;
	return ane_fw_alloc_mem(b, ANE_FW_WINDOW_ANY, size, prot, true, out);
}

/*
 * A program surface the firmware no longer uses (ops->unmap). The session
 * calls it with the engine up, so the DART invalidation that iommu_unmap()
 * ends with reaches the engine before its pages and its DVA range go back.
 * A short unmap keeps everything, as a failed mapping does.
 */
static void ane_fw_program_unmap(void *ctx, const struct ane_fw_surface *s)
{
	struct ane_fw_backend *b = ctx;
	struct ane_fw_mapping *m, *found = NULL;
	size_t unmapped;

	mutex_lock(&b->window_lock);
	list_for_each_entry(m, &b->mappings, list) {
		if (m->surface.dva == s->dva && m->surface.size == s->size &&
		    m->surface.handle && drm_mm_node_allocated(&m->node)) {
			found = m;
			list_del(&m->list);
			break;
		}
	}
	mutex_unlock(&b->window_lock);
	if (WARN_ON_ONCE(!found))
		return;
	m = found;
	unmapped = iommu_unmap(b->domain, s->dva, s->size);
	if (unmapped != s->size) {
		dev_err(&b->pdev->dev, "H17 ANE: program unmap short at %#llx: %zu of %zu; kept\n",
			s->dva, unmapped, s->size);
		mutex_lock(&b->window_lock);
		list_add_tail(&m->list, &b->mappings);
		mutex_unlock(&b->window_lock);
		return;
	}
	ane_fw_pages_release(b, m);
	mutex_lock(&b->window_lock);
	drm_mm_remove_node(&m->node);
	mutex_unlock(&b->window_lock);
	kfree(m);
}

static void ane_fw_program_log(void *ctx, const char *item, u64 a, u64 c)
{
	struct ane_fw_backend *b = ctx;

	dev_info(&b->pdev->dev, "H17 %s %llx %llx\n", item, a, c);
}

/*
 * Program surfaces are cacheable: clean before and invalidate after when the
 * engine does not snoop. Coherent devices map with IOMMU_CACHE and need no
 * software cache maintenance.
 */
static void ane_fw_program_sync(void *ctx, const struct ane_fw_surface *s, bool for_device)
{
	struct ane_fw_backend *b = ctx;
	struct ane_fw_mapping *m = (struct ane_fw_mapping *)(uintptr_t)s->handle;

	if (ane_fw_program_coherent(b))
		return;
	if (for_device)
		dma_sync_sgtable_for_device(b->memory, &m->sgt, DMA_BIDIRECTIONAL);
	else
		dma_sync_sgtable_for_cpu(b->memory, &m->sgt, DMA_BIDIRECTIONAL);
}

static void ane_fw_program_busy(void *ctx, bool busy)
{
	struct ane_fw_backend *b = ctx;

	apple_clpc_ane_set_active(b->clpc, busy);
	/* Under the session lock: no callback runs here, the park drains first. */
	if (!ane_fw_rpm(b))
		return;
	if (busy) {
		pm_runtime_get_noresume(&b->pdev->dev);
	} else {
		pm_runtime_mark_last_busy(&b->pdev->dev);
		pm_runtime_put_autosuspend(&b->pdev->dev);
	}
}

static const struct ane_h16_session_ops ane_fw_session_ops = {
	.map = ane_fw_program_map,
	.unmap = ane_fw_program_unmap,
	.log = ane_fw_program_log,
	.sync = ane_fw_program_sync,
	.busy = ane_fw_program_busy,
	.wake = ane_fw_session_wake,
	.wake_put = ane_fw_session_wake_put,
	.hung = ane_fw_hung,
};

/*
 * After startup: the shared program session and its ABI 3 node. From here on
 * the node serializes all firmware traffic. The firmware frees each process
 * pool after UNLOAD, often only during a later program, so FREE stays
 * admitted; backing is retained until reboot.
 */
/*
 * <debugfs>/ane-h17/<dev>/execute: per-phase EXECUTE times of the shared
 * session, see ane_h16_session_stats_show(). Writing anything resets them.
 * Created at the program stage; the retained backend pins the module, so
 * the file and its session live until reboot.
 */
static int ane_fw_execute_show(struct seq_file *m, void *v)
{
	return ane_h16_session_stats_show(m, m->private);
}

static int ane_fw_execute_open(struct inode *inode, struct file *file)
{
	return single_open(file, ane_fw_execute_show, inode->i_private);
}

static ssize_t ane_fw_execute_write(struct file *file, const char __user *ubuf,
				    size_t count, loff_t *ppos)
{
	ane_h16_session_stats(((struct seq_file *)file->private_data)->private, NULL, true);
	return count;
}

static const struct file_operations ane_fw_execute_fops = {
	.owner = THIS_MODULE,
	.open = ane_fw_execute_open,
	.read = seq_read,
	.write = ane_fw_execute_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static void ane_fw_debugfs(struct ane_fw_backend *b)
{
	struct dentry *root = debugfs_lookup("ane-h17", NULL), *dir;
	bool found = root;

	if (!found)
		root = debugfs_create_dir("ane-h17", NULL);
	dir = debugfs_create_dir(dev_name(&b->pdev->dev), root);
	debugfs_create_file("execute", 0600, dir, &b->session, &ane_fw_execute_fops);
	debugfs_create_u64("irq_wakeups", 0400, dir, &b->irq_wakeups);
	debugfs_create_u64("irq_timeouts", 0400, dir, &b->irq_timeouts);
	/* Hung-request recoveries (ane_fw_hung()), at runtime or by a sleep. */
	debugfs_create_u64("recoveries", 0400, dir, &b->recoveries);
	debugfs_create_u64("recover_failures", 0400, dir, &b->recover_failures);
	/* Recoveries refused by the limit (ane_fw_recover_admit()). */
	debugfs_create_u64("recover_limited", 0400, dir, &b->recover_limited);
	if (found)
		dput(root);
}

/*
 * How long dynamic power gating stays off after the last EXECUTE, as on
 * H16: toggling it around every request costs the H17 engine about 70 us
 * (gate open plus gate close) of each back-to-back EXECUTE.
 */
#define ANE_FW_GATE_HOLD_NS (2 * NSEC_PER_MSEC)

static int ane_fw_program_stage(struct ane_fw_backend *b)
{
	int ret;

	b->transport.allow_free = true;
	ret = ane_h16_session_init(&b->session, &b->transport, &ane_fw_session_ops, b,
				   ANE_FW_TIMEOUT_NS);
	if (ret)
		return ret;
	ret = apple_clpc_ane_get(&b->pdev->dev, &b->clpc);
	if (ret)
		return ret;
	b->session.gate_hold_ns = ANE_FW_GATE_HOLD_NS;
	ret = ane_h16_accel_register(&b->pdev->dev, &b->session);
	if (ret) {
		apple_clpc_ane_put(b->clpc);
		b->clpc = NULL;
		return ret;
	}
	ane_fw_debugfs(b);
	ane_fw_irq_wait_set(b, true);
	dev_info(&b->pdev->dev, "ANE program: session and ABI 3 node ready\n");
	return 0;
}

/*
 * The node without the firmware: macOS has no ANE running until its first
 * client, so the domains stay off and a sleep has nothing to stop. The first
 * request maps, boots and starts the engine (ane_fw_first_bringup()).
 */
static int ane_fw_register_parked(struct ane_fw_backend *b)
{
	int ret;

	ret = ane_fw_retain(b);
	if (ret)
		return ret;
	b->transport.soc = b->soc;
	ret = ane_h16_session_init_parked(&b->session, &b->transport, &ane_fw_session_ops, b,
					  ANE_FW_TIMEOUT_NS);
	if (ret)
		return ret;
	ret = apple_clpc_ane_get(&b->pdev->dev, &b->clpc);
	if (ret)
		return ret;
	b->session.gate_hold_ns = ANE_FW_GATE_HOLD_NS;
	ret = ane_h16_accel_register(&b->pdev->dev, &b->session);
	if (ret) {
		apple_clpc_ane_put(b->clpc);
		b->clpc = NULL;
		return ret;
	}
	ane_fw_debugfs(b);
	WRITE_ONCE(b->parked, true);
	return 0;
}

/* The first request: what the boot used to do, map, boot and start-up, then admit it. */
static int ane_fw_first_bringup(struct ane_fw_backend *b)
{
	static const char *const steps[] = { "map", "boot", "startup" };
	unsigned int flags, i;
	ssize_t ret = 0;

	flags = lock_system_sleep();
	if (READ_ONCE(b->stage) != ANE_STAGE_PROBED)
		goto out;
	for (i = 0; ret >= 0 && i < ARRAY_SIZE(steps); i++)
		ret = ane_fw_stage_action(&b->pdev->dev, steps[i], strlen(steps[i]));
	mutex_lock(&b->lock);
	if (ret >= 0) {
		b->transport.allow_free = true;
		b->stage = ANE_STAGE_PROGRAM;
		ane_fw_irq_wait_set(b, true);
		ret = 0;
	} else {
		WRITE_ONCE(b->session.quarantined, true);
	}
	WRITE_ONCE(b->parked, false);
	WRITE_ONCE(b->session.parked, false);
	ane_h16_session_sleep(&b->session, false);
	mutex_unlock(&b->lock);
	dev_info(&b->pdev->dev, "H17 ANE: first bring-up for a request: %zd\n", ret);
out:
	unlock_system_sleep(flags);
	return ret;
}

static ssize_t firmware_stage_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	static const char * const names[] = {
		"unverified", "probe", "map", "boot", "startup", "program", "quarantined",
	};
	struct ane_fw_backend *b = ane_backend;

	return sysfs_emit(buf, "%s\n", names[READ_ONCE(b->stage)]);
}

static ssize_t ane_fw_stage_action(struct device *dev, const char *buf, size_t count)
{
	struct ane_fw_backend *b = ane_backend;
	enum ane_fw_stage next;
	int ret = 0;

	guard(mutex)(&b->lock);
	if (b->stage == ANE_STAGE_QUARANTINED)
		return -EIO;
	if (sysfs_streq(buf, "probe")) {
		if (b->retained)
			return -EBUSY;
		/* PMGR only: ANE_SYS may be off, which makes the engine unreadable. */
		ane_fw_snapshot_pmgr(b);
		if (!ane_fw_cold_pmgr_soc_valid(&b->cold, b->soc, ane_fw_raw_boot())) {
			dev_info(dev, "H17 ANE: cold acquisition unproven (loader or child power state); refusing\n");
			return -EPERM;
		}
		b->stage = ANE_STAGE_PROBED;
		dev_info(dev, "ANE probe: raw-boot evidence and cold child power verified; no writes\n");
		return count;
	}
	if (sysfs_streq(buf, "map"))
		next = ANE_STAGE_MAPPED;
	else if (sysfs_streq(buf, "boot"))
		next = ANE_STAGE_BOOTED;
	else if (sysfs_streq(buf, "startup"))
		next = ANE_STAGE_STARTUP;
	else if (sysfs_streq(buf, "program"))
		next = ANE_STAGE_PROGRAM;
	else
		return -EINVAL;
	if (next != b->stage + 1)
		return -EINVAL;
	if (next == ANE_STAGE_MAPPED) {
		u64 physical[2], size[2], dva[2];
		u8 data_pin[SHA256_DIGEST_SIZE];
		bool have_data_pin;

		ane_fw_snapshot_pmgr(b);
		if (!ane_fw_cold_pmgr_soc_valid(&b->cold, b->soc, ane_fw_raw_boot())) {
			dev_info(dev, "H17 ANE: cold acquisition unproven (loader or child power state); refusing\n");
			return -EPERM;
		}
		ret = ane_fw_preload_metadata(b, physical, size, dva, data_pin, &have_data_pin);
		if (ret) {
			dev_info(dev, "H17 ANE: loader preload reservation missing; refusing\n");
			return ret;
		}
		ret = ane_fw_retain(b);
		if (ret)
			return ret;
		ret = ane_fw_prepare(b);
	} else if (next == ANE_STAGE_BOOTED) {
		ret = ane_fw_boot(b);
	} else if (next == ANE_STAGE_STARTUP) {
		ret = ane_fw_startup(b);
	} else {
		ret = ane_fw_program_stage(b);
	}
	if (ret)
		return ane_fw_quarantine(b, ret);
	b->stage = next;
	return count;
}

static ssize_t firmware_stage_store(struct device *dev, struct device_attribute *attr,
				    const char *buf, size_t count)
{
	unsigned int sleep_flags = lock_system_sleep();
	ssize_t ret = ane_fw_stage_action(dev, buf, count);

	unlock_system_sleep(sleep_flags);
	return ret;
}
static DEVICE_ATTR_RW(firmware_stage);

/*
 * Read the loader hand-off without touching the engine: the raw-boot marker,
 * the preload reservations (disabled placeholders until a loader fills them)
 * and the TEXT segment against the driver's pin.
 */
static bool ane_fw_handoff_present(struct platform_device *pdev,
				   const struct ane_fw_platform *soc, struct ane_fw_handoff *hp)
{
	struct device_node *np = pdev->dev.of_node;
	struct device_node *chosen __free(device_node) = of_find_node_by_path("/chosen");
	struct ane_fw_handoff h = {};
	u8 digest[SHA256_DIGEST_SIZE] = {}, code[SHA256_DIGEST_SIZE] = {};
	bool mapped = false;
	unsigned int i;

	if (chosen)
		of_property_read_string(chosen, "apple,ane-cold-boot", &h.marker);
	h.preloaded = of_property_read_bool(np, "apple,firmware-preloaded");
	h.regions_ok = of_property_count_u32_elems(np, "memory-region") == 2 &&
		       of_property_count_u64_elems(np, "apple,firmware-iovas") == 2 &&
		       !of_property_read_u64_array(np, "apple,firmware-iovas", h.dva, 2);
	for (i = 0; h.regions_ok && i < 2; i++) {
		const char *name;

		h.regions_ok = !of_property_read_string_index(np, "memory-region-names", i,
							      &name) &&
			       !strcmp(name, i ? "firmware-data" : "firmware-text") &&
			       !ane_fw_preload_range(np, i, &h.phys[i], &h.size[i]);
	}
	/*
	 * Hash what the loader handed over even when its layout is not this
	 * SoC's, so that one boot of a new firmware or SoC reports both.
	 */
	if (h.regions_ok) {
		void *text = memremap(h.phys[0], h.size[0], MEMREMAP_WB);

		if (text) {
			bool pinned = ane_fw_text_pinned(soc, text, h.size[0], digest, code);
			size_t pre = soc->text_env[0].offset;

			/*
			 * On a code pin miss, the code before the first loader-filled
			 * section tells a loader write elsewhere from a different build.
			 */
			if (!pinned && soc->text_code_pin && soc->text_env[0].size &&
			    pre <= h.size[0]) {
				u8 head[SHA256_DIGEST_SIZE];

				sha256(text, pre, head);
				dev_info(&pdev->dev,
					 "H17 ANE: TEXT before 0x%zx sha256 %*phN\n",
					 pre, (int)sizeof(head), head);
			}
			memunmap(text);
			mapped = true;
			h.text_ok = ane_fw_preload_ranges_valid(soc, h.phys, h.size, h.dva) &&
				    pinned;
		}
	}
	/* Each boot shows whether the code pin holds, whatever matched. */
	if (mapped && soc->text_code_pin)
		dev_info(&pdev->dev, "H17 ANE: firmware %s, TEXT code sha256 %*phN (%s)\n",
			 soc->build_name ?: "?", (int)sizeof(code), code,
			 ane_fw_code_pinned(soc, code) ? "code pin" : "not the code pin");
	*hp = h;
	if (ane_fw_cold_handoff_loader_ok(&h, soc))
		return true;
	dev_info(&pdev->dev, "H17 ANE: no loader hand-off (%s); leaving the engine alone\n",
		 !h.marker || strcmp(h.marker, ANE_FW_COLD_BOOT_EVIDENCE) ? "raw-boot marker" :
		 !h.preloaded || !h.regions_ok ? "preload reservations" :
		 !h.text_ok ? "firmware TEXT pin" : "preload layout");
	if (h.regions_ok && !h.text_ok) {
		dev_info(&pdev->dev, "H17 ANE: preloaded TEXT sha256 %*phN\n",
			 (int)sizeof(digest), digest);
		dev_info(&pdev->dev,
			 "H17 ANE: preload TEXT %#llx+%#llx @%#llx, DATA %#llx+%#llx @%#llx (%s)\n",
			 h.phys[0], h.size[0], h.dva[0], h.phys[1], h.size[1], h.dva[1],
			 ane_fw_preload_ranges_valid(soc, h.phys, h.size, h.dva) ?
			 "layout as expected" : "layout differs");
	}
	return false;
}

/*
 * Run probe..program once, as the stage file would, so the accel node exists
 * on every boot with a loader hand-off. A failure stops at that stage; after
 * acquisition it quarantines, as from the stage file.
 */
/* The staged bring-up at boot, for SoCs without macos_sleep. */
static void ane_fw_start_staged(struct ane_fw_backend *b)
{
	static const char *const steps[] = { "probe", "map", "boot", "startup", "program" };
	unsigned int i, flags;
	ssize_t ret;

	for (i = 0; i < ARRAY_SIZE(steps); i++) {
		flags = lock_system_sleep();
		ret = ane_fw_stage_action(&b->pdev->dev, steps[i], strlen(steps[i]));
		unlock_system_sleep(flags);
		if (ret < 0) {
			dev_err(&b->pdev->dev, "H17 ANE: boot bring-up stopped at %s, error %zd\n",
				steps[i], ret);
			ane_fw_bind_release(b);
			return;
		}
	}
	dev_info(&b->pdev->dev, "H17 ANE: up at boot, accel node ready\n");
}

static void ane_fw_start_work(struct work_struct *work)
{
	struct ane_fw_backend *b = container_of(work, struct ane_fw_backend, start);
	unsigned int flags;
	ssize_t ret;

	if (!b->soc->macos_sleep) {
		ane_fw_start_staged(b);
		return;
	}
	flags = lock_system_sleep();
	ret = ane_fw_stage_action(&b->pdev->dev, "probe", strlen("probe"));
	if (ret >= 0) {
		mutex_lock(&b->lock);
		ret = ane_fw_register_parked(b);
		mutex_unlock(&b->lock);
	}
	unlock_system_sleep(flags);
	/* Nothing holds ANE_SYS now: with no firmware, genpd turns it off, as macOS keeps it. */
	ane_fw_bind_release(b);
	if (ret < 0)
		dev_err(&b->pdev->dev, "H17 ANE: node registration stopped: %zd\n", ret);
	else
		dev_info(&b->pdev->dev, "H17 ANE: accel node ready; firmware starts on the first request\n");
}

static void ane_fw_observer_free(struct ane_fw_backend *b)
{
	unsigned int i;

	if (b->irq >= 0)
		free_irq(b->irq, b);
	cancel_work_sync(&b->peer_work);
	for (i = 0; i < ANE_FW_DARTS_MAX; i++)
		if (b->dart[i])
			iounmap(b->dart[i]);
	if (b->engine)
		iounmap(b->engine);
	if (b->pmgr)
		iounmap(b->pmgr);
	if (b->gate)
		iounmap(b->gate);
	if (b->mbox)
		iounmap(b->mbox);
	if (b->xl)
		iounmap(b->xl);
	apple_clpc_ane_put(b->clpc);
	put_device(&b->pdev->dev);
	kfree(b);
}

/* Record a mapped register window; the trace hook names accesses by PA. */
static int ane_fw_window(struct ane_fw_backend *b, unsigned int index, void __iomem *base,
			 struct device_node *np, unsigned int reg)
{
	struct resource res;

	if (!base)
		return -ENOMEM;
	if (of_address_to_resource(np, reg, &res))
		return -EINVAL;
	b->window[index].base = base;
	b->window[index].pa = res.start;
	b->window[index].size = resource_size(&res);
	return 0;
}

int ane_fw_staged_init(struct platform_device *pdev, const struct ane_fw_platform *soc)
{
	struct device_node *np = pdev->dev.of_node;
	struct ane_fw_handoff handoff;
	struct ane_fw_backend *b;
	unsigned int i, darts;
	u32 dart_phandles[ANE_FW_DARTS_MAX];
	int ret = -EINVAL, regs;

	if (ane_backend || !ane_fw_platform_staged(soc))
		return -EOPNOTSUPP;
	/* The firmware build the loader preloaded, if the SoC has several. */
	soc = ane_fw_platform_build(np, soc);
	darts = ane_fw_dart_count(soc);
	if (soc->dapf_count > ANE_FW_DAPF_MAX || darts > ANE_FW_DARTS_MAX)
		return -EOPNOTSUPP;
	/* No hand-off (an older loader, a warm boot): leave the engine alone. */
	if (!ane_fw_handoff_present(pdev, soc, &handoff))
		return -ENODEV;
	b = kzalloc_obj(*b);
	if (!b)
		return -ENOMEM;
	b->pdev = pdev;
	get_device(&pdev->dev);
	b->soc = soc;
	b->irq = -ENXIO;
	spin_lock_init(&b->irq_lock);
	init_waitqueue_head(&b->irq_wq);
	drm_mm_init(&b->dva_window, ANE_FW_ALLOC_DVA, ANE_FW_WINDOW);
	mutex_init(&b->window_lock);
	mutex_init(&b->peer_stale_lock);
	mutex_init(&b->lock);
	INIT_LIST_HEAD(&b->mappings);
	INIT_LIST_HEAD(&b->peer_maps);
	INIT_LIST_HEAD(&b->peer_stale);
	INIT_WORK(&b->peer_work, ane_fw_peer_work);
	INIT_WORK(&b->start, ane_fw_start_work);
	INIT_DELAYED_WORK(&b->recover, ane_fw_recover_work);
	/* The required windows, and on some SoCs an optional "xl" one after them. */
	regs = of_property_count_strings(np, "reg-names");
	if ((regs != soc->reg_count && !(soc->xl_reg_size && regs == soc->reg_count + 1)) ||
	    of_irq_count(np) != soc->interrupt_count ||
	    of_count_phandle_with_args(np, "power-domains", "#power-domain-cells") != 1)
		goto fail;
	for (i = 0; i < soc->reg_count; i++) {
		struct resource res;
		const char *name;

		if (of_address_to_resource(np, i, &res) ||
		    resource_size(&res) != soc->reg_sizes[i] ||
		    of_property_read_string_index(np, "reg-names", i, &name) ||
		    strcmp(name, soc->reg_names[i]))
			goto fail;
	}
	if (regs > soc->reg_count) {
		struct resource res;
		const char *name;

		/* Exactly one reg entry per name: none past the "xl" one. */
		if (of_address_to_resource(np, soc->reg_count, &res) ||
		    resource_size(&res) != soc->xl_reg_size ||
		    of_property_read_string_index(np, "reg-names", soc->reg_count, &name) ||
		    strcmp(name, "xl") || !of_address_to_resource(np, regs, &res))
			goto fail;
	}
	if (of_property_count_u64_elems(np, "apple,dapf-ranges") != soc->dapf_count * 2 ||
	    of_property_read_u64_array(np, "apple,dapf-ranges", b->ranges, soc->dapf_count * 2))
		goto fail;
	for (i = 0; i < soc->dapf_count; i++) {
		u64 start = b->ranges[i * 2], end = b->ranges[i * 2 + 1];

		if (start > end || round_down(start, SZ_16K) != round_down(end, SZ_16K))
			goto fail;
	}
	if (of_count_phandle_with_args(np, "iommus", "#iommu-cells") != darts)
		goto fail;
	for (i = 0; i < darts; i++) {
		struct of_phandle_args args;

		ret = of_parse_phandle_with_args(np, "iommus", "#iommu-cells", i, &args);
		if (ret)
			goto fail;
		if (args.args_count != 1 || args.args[0] ||
		    !of_device_is_compatible(args.np, soc->dart_compatible)) {
			of_node_put(args.np);
			ret = -EINVAL;
			goto fail;
		}
		for (unsigned int j = 0; j < i; j++) {
			if (dart_phandles[j] == args.np->phandle) {
				of_node_put(args.np);
				ret = -EINVAL;
				goto fail;
			}
		}
		dart_phandles[i] = args.np->phandle;
		b->dart[i] = of_iomap(args.np, 0);
		ret = ane_fw_window(b, 3 + i, b->dart[i], args.np, 0);
		of_node_put(args.np);
		if (ret)
			goto fail;
	}
	b->engine = of_iomap(np, 0);
	b->pmgr = of_iomap(np, 1);
	b->gate = of_iomap(np, 2);
	ret = ane_fw_window(b, 0, b->engine, np, 0);
	if (!ret)
		ret = ane_fw_window(b, 1, b->pmgr, np, 1);
	if (!ret)
		ret = ane_fw_window(b, 2, b->gate, np, 2);
	if (ret)
		goto fail;
	if (soc->postoffice_mbox) {
		b->mbox = of_iomap(np, 3);
		ret = ane_fw_window(b, 3 + ANE_FW_DARTS_MAX, b->mbox, np, 3);
		if (ret)
			goto fail;
	}
	if (regs > soc->reg_count) {
		b->xl = of_iomap(np, soc->reg_count);
		if (!b->xl) {
			ret = -ENOMEM;
			goto fail;
		}
	}
	/*
	 * The marker survives a kexec. Read PMGR (safe in any power state) and
	 * start only if the ANE CPU and sub-block are still off, never in a
	 * kdump kernel.
	 */
	ane_fw_snapshot_pmgr(b);
	handoff.pmgr = &b->cold;
	handoff.crash_kernel = is_kdump_kernel();
	if (!ane_fw_cold_handoff_valid(&handoff, soc)) {
		dev_info(&pdev->dev, "H17 ANE: engine not cold (%s; sys=%#x cpu=%#x sub=%#x); leaving it alone\n",
			 handoff.crash_kernel ? "kdump kernel" : "CPU or sub-block powered",
			 b->cold.sys, b->cold.cpu, b->cold.subblock);
		ret = -ENODEV;
		goto fail;
	}
	if (soc->irq_role == ANE_FW_IRQ_CHANNELS) {
		int irq = platform_get_irq(pdev, 0);

		if (irq < 0) {
			ret = irq;
			goto fail;
		}
		ret = request_irq(irq, ane_fw_irq, IRQF_NO_AUTOEN, "ane-h17", b);
		if (ret)
			goto fail;
		b->irq = irq;
	}
	ane_backend = b;
	ret = device_create_file(&pdev->dev, &dev_attr_firmware_stage);
	if (ret) {
		ane_backend = NULL;
		goto fail;
	}
	/* Once, outside b->lock (see ane_fw_retain()); it acts once retained. */
	b->pm_notifier.notifier_call = ane_fw_pm_event;
	ret = register_pm_notifier(&b->pm_notifier);
	if (ret) {
		device_remove_file(&pdev->dev, &dev_attr_firmware_stage);
		ane_backend = NULL;
		goto fail;
	}
	dev_info(&pdev->dev, "H17 ANE: loader hand-off verified; starting the engine\n");
	return 0;
fail:
	ane_fw_observer_free(b);
	return ret;
}

/*
 * Bind the H17 platform device. Left unbound, it is a fw_devlink consumer
 * that never binds, so the PMGR power controller's sync_state never runs and
 * genpd keeps every boot-on domain under it on, ANE_SYS included, whatever
 * the backend puts (C4: ANE_SYS stayed on across system sleep). Bound, the
 * device carries ANE_SYS through its own runtime PM: platform_probe attached
 * it to its single domain. With a loader hand-off, the engine is powered as
 * the loader left it, so the bind holds ANE_SYS until the bring-up takes its
 * own reference (ane_fw_power()) or stops; without one the device is
 * runtime suspended and the domain is free to go off.
 */
int ane_fw_staged_bind(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct ane_fw_backend *b = ane_backend;
	bool handoff = b && b->pdev == pdev;
	int ret;

	if (ane_fw_bound_dev)
		return -EBUSY;
	if (handoff) {
		ret = pm_runtime_set_active(dev);
		if (ret)
			return ret;
		pm_runtime_get_noresume(dev);
		b->bind_held = true;
		/* Idle, runtime PM parks the engine (ane_fw_staged_runtime_suspend()). */
		if (ane_fw_rpm(b)) {
			pm_runtime_set_autosuspend_delay(dev, ANE_FW_AUTOSUSPEND_MS);
			pm_runtime_use_autosuspend(dev);
		}
	}
	ret = devm_pm_runtime_enable(dev);
	if (ret) {
		if (handoff) {
			if (ane_fw_rpm(b))
				pm_runtime_dont_use_autosuspend(dev);
			b->bind_held = false;
			pm_runtime_put_noidle(dev);
			pm_runtime_set_suspended(dev);
		}
		return ret;
	}
	ane_fw_bound_dev = dev;
	if (handoff) {
		b->genpd_nb.notifier_call = ane_fw_genpd_event;
		b->genpd_nb_added = !dev_pm_genpd_add_notifier(dev, &b->genpd_nb);
		if (!b->genpd_nb_added)
			dev_info(dev, "H17 ANE: no genpd notifier; ANE_SYS transitions not recorded\n");
	}
	dev_info(dev, "H17 ANE: bound; %s\n", handoff ?
		 "ANE_SYS held until the bring-up owns it" : "no hand-off, engine left off");
	return 0;
}

bool ane_fw_staged_bound(struct device *dev)
{
	return dev && dev == ane_fw_bound_dev;
}

void ane_fw_staged_unbind(struct platform_device *pdev)
{
	struct ane_fw_backend *b = ane_backend;

	if (b && b->pdev == pdev) {
		cancel_work_sync(&b->start);
		cancel_delayed_work_sync(&b->recover);
		ane_h16_accel_unplug(&b->session);
		ane_fw_bind_release(b);
		if (ane_fw_rpm(b))
			pm_runtime_dont_use_autosuspend(&pdev->dev);
		if (b->genpd_nb_added)
			dev_pm_genpd_remove_notifier(&pdev->dev);
		b->genpd_nb_added = false;
	}
	ane_fw_bound_dev = NULL;
}

/*
 * Device suspend: the notifier already cycled the engine. A backstop for
 * running firmware it did not reach (a sleep path that skipped notifiers).
 */
int ane_fw_staged_suspend(struct device *dev)
{
	struct ane_fw_backend *b = ane_backend;
	bool running = b && &b->pdev->dev == dev && READ_ONCE(b->retained) &&
		       READ_ONCE(b->powered) && !READ_ONCE(b->slept) &&
		       READ_ONCE(b->stage) == ANE_STAGE_PROGRAM;

	if (running)
		dev_warn_once(dev, ANE_FW_SLEEP_REFUSED);
	return ane_fw_sleep_backstop(running);
}

/*
 * Start the bring-up once the platform driver is registered: its probe of
 * this device has bound it (ane_fw_staged_bind()) by then and cannot race
 * the power sequence.
 */
void ane_fw_staged_start(void)
{
	if (ane_backend)
		schedule_work(&ane_backend->start);
}

void ane_fw_staged_exit(void)
{
	struct ane_fw_backend *b = ane_backend;

	if (!b)
		return;
	device_remove_file(&b->pdev->dev, &dev_attr_firmware_stage);
	cancel_work_sync(&b->start);
	cancel_delayed_work_sync(&b->recover);
	/* A retained backend pins the module. No unload or in-place retry. */
	if (WARN_ON(b->retained))
		return;
	unregister_pm_notifier(&b->pm_notifier);
	ane_backend = NULL;
	ane_fw_observer_free(b);
}
