// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple DART (Device Address Resolution Table) IOMMU driver
 *
 * Copyright (C) 2021 The Asahi Linux Contributors
 *
 * Based on arm/arm-smmu/arm-ssmu.c and arm/arm-smmu-v3/arm-smmu-v3.c
 *  Copyright (C) 2013 ARM Limited
 *  Copyright (C) 2015 ARM Limited
 * and on exynos-iommu.c
 *  Copyright (c) 2011,2016 Samsung Electronics Co., Ltd.
 */

#include <kunit/static_stub.h>
#include <linux/align.h>
#include <linux/atomic.h>
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/ktime.h>
#include <linux/dev_printk.h>
#include <linux/dma-mapping.h>
#include <linux/dma-map-ops.h>
#include <linux/err.h>
#include <linux/interrupt.h>
#include <linux/io-pgtable.h>
#include <linux/iommu.h>
#include <linux/iopoll.h>
#include <linux/ioport.h>
#include <linux/mfd/syscon.h>
#include <linux/regmap.h>
#include <linux/kexec.h>
#include <linux/minmax.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/soc/apple/dart.h>
#include <linux/soc/apple/dart-cio.h>
#include <linux/soc/apple/dart-sleep.h>
#include <linux/soc/apple/dcp-v27-sleep.h>
#include <linux/soc/apple/pmgr-pwrstate.h>
#include <linux/soc/apple/sleep.h>
#include <linux/soc/apple/t8132.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_iommu.h>
#include <linux/of_platform.h>
#include <linux/overflow.h>
#include <linux/pci.h>
#include <linux/panic.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/pm_wakeup.h>
#include <linux/semaphore.h>
#include <linux/slab.h>
#include <linux/soc/apple/tunable.h>
#include <linux/string.h>
#include <linux/suspend.h>
#include <linux/swab.h>
#include <linux/sysfs.h>
#include <linux/types.h>

#include <asm/kvm_arm.h>
#include <asm/virt.h>

#include "dma-iommu.h"

#if IS_ENABLED(CONFIG_APPLE_DART_KUNIT_TEST)
#include <kunit/static_stub.h>
#endif

#if IS_ENABLED(CONFIG_KUNIT) && !defined(MODULE)
#include <kunit/test.h>
#endif

#define DART_MAX_STREAMS 256
#define DART_MAX_TTBR 4
#define MAX_DARTS_PER_DEVICE 8
#define DART_PCIEC_PAGE_SHIFT 14
#define DART_PCIEC_ADDR_WIDTH 42
#define DART_PCIEC_STREAMS 64

/* Common registers */

#define DART_PARAMS1 0x00
#define DART_PARAMS1_PAGE_SHIFT GENMASK(27, 24)

#define DART_PARAMS2 0x04
#define DART_PARAMS2_BYPASS_SUPPORT BIT(0)

/* T8020/T6000 registers */

#define DART_T8020_STREAM_COMMAND 0x20
#define DART_T8020_STREAM_COMMAND_BUSY BIT(2)
#define DART_T8020_STREAM_COMMAND_INVALIDATE BIT(20)

#define DART_T8020_STREAM_SELECT 0x34

#define DART_T8020_ERROR 0x40
#define DART_T8020_ERROR_STREAM GENMASK(27, 24)
#define DART_T8020_ERROR_CODE GENMASK(11, 0)
#define DART_T8020_ERROR_FLAG BIT(31)

#define DART_T8020_ERROR_READ_FAULT BIT(4)
#define DART_T8020_ERROR_WRITE_FAULT BIT(3)
#define DART_T8020_ERROR_NO_PTE BIT(2)
#define DART_T8020_ERROR_NO_PMD BIT(1)
#define DART_T8020_ERROR_NO_TTBR BIT(0)

#define DART_T8020_CONFIG 0x60
#define DART_T8020_CONFIG_LOCK BIT(15)

#define DART_STREAM_COMMAND_BUSY_TIMEOUT 100

#define DART_T8020_ERROR_ADDR_HI 0x54
#define DART_T8020_ERROR_ADDR_LO 0x50

#define DART_T8020_STREAMS_ENABLE 0xfc

#define DART_T8020_REMAP       	0x80

#define DART_REMAP_MASK(sid)  GENMASK(7 + (8 * (sid % 4)), 8 * (sid % 4))
#define DART_REMAP(dart, sid) ((dart)->regs + DART_T8020_REMAP + ((sid) & ~0x3))

#define DART_T8020_TCR                  0x100
#define DART_T8020_TCR_TRANSLATE_ENABLE BIT(7)
#define DART_T8020_TCR_BYPASS_DART      BIT(8)
#define DART_T8020_TCR_BYPASS_DAPF      BIT(12)
#define DART_T8020_TCR_REMAP_ENABLE     BIT(24)

#define DART_T8020_TTBR       0x200
#define DART_T8020_USB4_TTBR  0x400
#define DART_T8020_TTBR_VALID BIT(31)
#define DART_T8020_TTBR_ADDR_FIELD_SHIFT 0
#define DART_T8020_TTBR_SHIFT 12

/* T8110 registers */

#define DART_T8110_PARAMS3 0x08
#define DART_T8110_PARAMS3_PA_WIDTH GENMASK(29, 24)
#define DART_T8110_PARAMS3_VA_WIDTH GENMASK(21, 16)
#define DART_T8110_PARAMS3_VER_MAJ GENMASK(15, 8)
#define DART_T8110_PARAMS3_VER_MIN GENMASK(7, 0)

#define DART_T8110_PARAMS4 0x0c
#define DART_T8110_PARAMS4_NUM_CLIENTS GENMASK(24, 16)
#define DART_T8110_PARAMS4_NUM_SIDS GENMASK(8, 0)

#define DART_T8110_TLB_CMD              0x80
#define DART_T8110_TLB_CMD_BUSY         BIT(31)
#define DART_T8110_TLB_CMD_OP           GENMASK(10, 8)
#define DART_T8110_TLB_CMD_OP_FLUSH_ALL 0
#define DART_T8110_TLB_CMD_OP_FLUSH_SID 1
#define DART_T8110_TLB_CMD_OP_FLUSH_UNLOCK 4
#define DART_T8110_TLB_CMD_V2 BIT(15)
#define DART_T8110_TLB_CMD_RANGE BIT(14)
#define DART_T8110_TLB_CMD_STT BIT(13)
/* A second TLB busy flag (bit 0), polled on the J713 external display DARTs */
#define DART_T8110_TLB_BUSY2 0x604
#define DART_T8110_TLB_START 0x98
#define DART_T8110_TLB_END 0xa0
#define DART_T8110_FLUSH_BUSY_TIMEOUT 2000
/* How much longer a range invalidate may stall, polled how often: apple_dart_t8110_tlb_wait() */
#define DART_T8110_FLUSH_STALL_TIMEOUT 250000
#define DART_T8110_FLUSH_STALL_POLL 10
#define DART_T8110_TLB_CMD_STREAM       GENMASK(7, 0)

#define DART_T8110_ERROR 0x100
#define DART_T8110_ERROR_STREAM GENMASK(27, 20)
#define DART_T8110_ERROR_CODE GENMASK(14, 0)
#define DART_T8110_ERROR_FLAG BIT(31)

#define DART_T8110_ERROR_MASK 0x104
#define DART_T8110_V2_ERROR_MASK 0x4060

#define DART_T8110_ERROR_READ_FAULT BIT(5)
#define DART_T8110_ERROR_WRITE_FAULT BIT(4)
#define DART_T8110_ERROR_NO_PTE BIT(3)
#define DART_T8110_ERROR_NO_PMD BIT(2)
#define DART_T8110_ERROR_NO_PGD BIT(1)
#define DART_T8110_ERROR_NO_TTBR BIT(0)

#define DART_T8110_ERROR_ADDR_LO 0x170
#define DART_T8110_ERROR_ADDR_HI 0x174

#define DART_T8110_ERROR_STREAMS 0x1c0

#define DART_T8110_EXCEPTION(i) (0x4000 + 4 * (i))
#define DART_T8110_ERR_SID(sid) (0x8000 + 0x40 * (sid))
#define DART_T8110_ERR_SID_STATUS(sid) (DART_T8110_ERR_SID(sid) + 0x00)
#define DART_T8110_ERR_SID_STATUS_WRITE BIT(8)
#define DART_T8110_EXCEPTION_CODE GENMASK(3, 0)
#define DART_T8110_EXCEPTION_LEVEL GENMASK(13, 12)

/* DART v2.3 adds a block-level exception summary. */
#define DART_T8110_BLOCK_ERROR 0x704
#define DART_T8110_BLOCK_ERROR_MASK 0x777

#define DART_T8110_EXCEPTION_INFO(sid) (0x8000 + 0x40 * (sid))
#define DART_T8110_EXCEPTION_ADDR_LO(sid) (DART_T8110_ERR_SID(sid) + 0x8)
#define DART_T8110_EXCEPTION_ADDR_HI(sid) (DART_T8110_ERR_SID(sid) + 0xc)

#define DART_T8110_PROTECT 0x200
#define DART_T8110_UNPROTECT 0x204
#define DART_T8110_PROTECT_LOCK 0x208
#define DART_T8110_PROTECT_TTBR_TCR BIT(0)
#define DART_T8110_DIAG_LOCK 0x210
#define DART_T8110_DIAG_LOCK_ON_ERR BIT(1)

#define DART_T8110_ENABLE_STREAMS  0xc00
#define DART_T8110_DISABLE_STREAMS 0xc20

/*
 * Revision 2.2 and later moved the error mask; 2.4 also moved the error
 * status, the error interrupt enable and the per-stream error enables.
 */
#define DART_T8110_V2_ERROR_MASK 0x4060
#define DART_T8110_ERR_IRQ_STATUS 0x704
#define DART_T8110_ERR_IRQ_ENABLE 0x700
#define DART_T8110_ERR_SID_ENABLE(i) (0x720 + 4 * (i))
#define DART_T8110_V24_ERR_IRQ_STATUS 0x4204
#define DART_T8110_V24_ERR_IRQ_ENABLE 0x4200
#define DART_T8110_V24_ERR_SID_ENABLE(i) (0x4220 + 4 * (i))

/* PARAMS1 bit 29: client partitions (the 0x800.. registers) exist. */
#define DART_T8110_PARAMS1_CLIENT_PARTITIONS BIT(29)
#define DART_T8110_CLIENT_PARTITION_BASE 0x800
#define DART_T8110_CLIENT_PARTITION_END 0x1000
/* PARAMS2 bit 4: a translation context cache that a full flush leaves alone. */
#define DART_T8110_PARAMS2_CTC BIT(4)
#define DART_T8110_CTC_FLUSH 0x600

/* Per-port outstanding transactions; the port counts are in PARAMS2. */
#define DART_T8110_OUTSTANDING(port) (0x230 + 4 * (port))
#define DART_T8110_PARAMS2_READ_PORTS  GENMASK(18, 16)
#define DART_T8110_PARAMS2_WRITE_PORTS GENMASK(22, 20)
/* How long the power-down and power-up wait for transactions to drain. */
#define DART_T8110_IDLE_TIMEOUT_US 1000
/* TLB command of the power-down path: flush everything, also stream table state. */
#define DART_T8110_TLB_CMD_POWERDOWN (DART_T8110_TLB_CMD_V2 | DART_T8110_TLB_CMD_STT)

/*
 * PS_PROT ("clock protection") bank: one slice per protected DART. An
 * enabled slice (bit 4) guards a power-state register of the DART's power
 * domain; the native DART power-down clears bit 4 after its streams are
 * disabled and flushed, and power-up sets it again.
 */
#define APPLE_PS_PROT_ENABLE		0x20
#define APPLE_PS_PROT_LOCK		0x24
#define APPLE_PS_PROT_SLICE(n)		(0x100 + 0x40 * (n))
#define APPLE_PS_PROT_SLICES		64
#define APPLE_PS_PROT_SLICE_ON		BIT(4)

#define DART_T8110_TCR                  0x1000
#define DART_T8110_TCR_REMAP            GENMASK(11, 8)
#define DART_T8110_TCR_REMAP_ENABLE     BIT(7)
#define DART_T8110_TCR_FOUR_LEVEL       BIT(3)
#define DART_T8110_TCR_BYPASS_DAPF      BIT(2)
#define DART_T8110_TCR_BYPASS_DART      BIT(1)
#define DART_T8110_TCR_TRANSLATE_ENABLE BIT(0)

#define DART_T8110_TTBR       0x1400
#define DART_T8110_TTBR_VALID BIT(0)
#define DART_T8110_TTBR_ADDR_FIELD_SHIFT 2
#define DART_T8110_TTBR_SHIFT 14

#define DART_TCR(dart, sid) ((dart)->hw->tcr + ((sid) << 2))

#define DART_TTBR(dart, sid, idx) ((dart)->hw->ttbr + \
				   (((dart)->hw->ttbr_count * (sid)) << 2) + \
				   ((idx) << 2))

struct apple_dart_stream_map;
struct apple_dart_dcp;

enum dart_type {
	DART_T8020,
	DART_T6000,
	DART_T8110,
};

struct apple_dart;

struct apple_dart_hw {
	enum dart_type type;
	/* T8110 register layout, SPTM-owned TLB invalidation (T8152) */
	bool gen3;
	irqreturn_t (*irq_handler)(int irq, void *dev);
	int (*invalidate_tlb)(struct apple_dart_stream_map *stream_map);
	void (*enable_remap)(struct apple_dart *dart, int sid, int remap_to);

	u32 oas;
	enum io_pgtable_fmt fmt;

	int max_sid_count;

	u32 lock;
	u32 lock_bit;
	/* A firmware sleep resets the DART and its lock: a locked DART is saved and restored. */
	bool sleep_clears_lock;

	u32 error;

	u32 enable_streams;

	u32 tcr;
	u32 tcr_enabled;
	u32 tcr_disabled;
	u32 tcr_bypass;
	u32 tcr_4level;

	u32 ttbr;
	u32 ttbr_valid;
	u32 ttbr_addr_field_shift;
	u32 ttbr_shift;
	int ttbr_count;
};

/*
 * Snapshot of a locked root's firmware-owned slots, taken in process context
 * when the root is mapped: the root entry and a mapping of its leaf table.
 */
struct apple_dart_fw_root {
	u64 *entry;
	u64 **leaf;
	/* Linux root entry already verified against each firmware slot. */
	u64 *accepted;
};

struct apple_dart_sleep_list {
	const u32 *pairs;
	unsigned int count;
};

/*
 * The subtrees behind the slots firmware holds in a four-level locked root
 * (fw_mirror), recorded when the root is mapped: per slot, the root entry and
 * a mapping of its mid-level table, and per mid entry the entry and a mapping
 * of its leaf table. Leaf entries are read live. A table entry that no longer
 * matches what was recorded resolves nothing. Only lookups use it: Linux
 * still never publishes into those slots.
 */
struct apple_dart_fw_tree {
	u64 *entry;
	u64 **mid;
	u64 **mid_entry;
	u64 ***leaf;
};

/*
 * Private structure associated with each DART device.
 *
 * @dev: device struct
 * @hw: SoC-specific hardware data
 * @regs: mapped MMIO region
 * @irq: interrupt number, can be shared with other DARTs
 * @clks: clocks associated with this DART
 * @num_clks: number of @clks
 * @lock: lock for hardware operations involving this dart
 * @pgsize: pagesize supported by this DART
 * @supports_bypass: indicates if this DART supports bypass mode
 * @locked: indicates if this DART is locked
 * @sid2group: maps stream ids to iommu_groups
 * @iommu: iommu core device
 */
#define APPLE_DART_GAPF_PROTECT BIT(4)

/* One address filter entry as a T8020-layout DART reads it back */
struct apple_dart_dapf_entry {
	u32 ctrl;
	u32 r4;
	u64 start;
	u64 end; /* inclusive */
};

struct apple_dart {
	bool cold_gen3;
	u32 cold_gen3_sids;
	bool cold_gen3_pcie;
	bool cold_gen3_4level;
	struct device *dev;
	const struct apple_dart_hw *hw;

	void __iomem *regs;
	void __iomem *gapf;
	/*
	 * The GAPF slice as the boot left it, read before the first write (U32_MAX until
	 * then); a deep sleep resets it to 0. Stays 0 for a shared PS write-disable
	 * register, of which only gapf_protect is ever written.
	 */
	u32 gapf_boot;
	/*
	 * The bit that protects the coprocessor's power state: bit 4 of a GAPF slice, or
	 * this DART's bit in a shared PS write-disable register (T8142)
	 */
	u32 gapf_protect;
	bool sleep_flushed;
	/* The firmware 27 display sleep owns it: never replay locked trees. */
	struct device *m5_sleep_owner;
	u32 m5_disp_streams;	/* the display pipe's streams before its domain went off */
	bool m5_display;
	/* Optional cached evidence; never a sleep-ownership grant. */
	/*
	 * Held for as long as a sleep lease lasts: taken by the suspend that claims the lease and
	 * released by the resume that finishes it, in another task. So a semaphore, not a mutex.
	 */
	struct semaphore v27_lifecycle;
	struct list_head v27_clients;
	atomic_t v27_ops;
	bool v27_provider, v27_lost, v27_noirq_skip, v27_restoring;
	/* Streams whose stray table word after a sleep was logged, once per boot */
	u32 v27_stray[BITS_TO_U32(DART_MAX_STREAMS)];
	/*
	 * A display DART whose streams are off for a power-down: its registers may be
	 * unpowered, so maps use TCR as it was, and invalidations wait for the streams.
	 */
	bool display_dark;
	bool display_tlb_stale;
	unsigned int display_writers;
	unsigned int display_dark_writers;
	/*
	 * Its block was powered down by its display consumer (the DCP's power word step), which
	 * raises it again: a hibernation .restore defers to apple_dart_display_restore().
	 */
	bool display_unpowered;
	bool display_irq_disabled;
	bool restore_pending;
	bool sleep_clears_lock;
	DECLARE_BITMAP(display_tcr_four, DART_MAX_STREAMS);
	bool display_tcr_cached;
	/* T8020: its enabled streams and translations, saved at the display's power-down */
	u32 display_enable;
	bool display_saved;
	/* The address filter the loader programs, from the device tree, replayed after a sleep. */
	void __iomem *dapf;
	u64 *dapf_ranges;
	u32 *dapf_ctrl;
	u32 *dapf_r20;
	unsigned int dapf_count;
	bool dapf_has_ctrl;
	/*
	 * T8020 layout: the entries the loader left programmed, read back at probe, and how
	 * many of them, through the last enabled one. Written back after a sleep.
	 */
	struct apple_dart_dapf_entry *dapf_saved;
	unsigned int dapf_saved_count;

	int irq;
	bool host_irq_disabled;
	struct clk_bulk_data *clks;
	int num_clks;

	spinlock_t lock;

	u32 ias;
	u32 oas;
	u32 pgsize;
	u32 num_streams;
	u32 supports_bypass : 1;
	/* J613 MTP keeps issuing DMA in the boot loader identity domain. */
	bool live_mtp;
	bool live_mtp_sleep;
	u32 four_level : 1;
	u32 locked : 1;
	u32 tunneled : 1;
	u32 per_stream : 1;
	u32 isp_host : 1;
	/* An ISP DART on the board its restore after a sleep has run on (J714s) */
	u32 isp_sleep : 1;
	u32 power_retained : 1;
	/* State a consumer saved for a firmware-driven suspend and will restore. */
	u32 sleep_saved : 1;
	/* apple,keep-live-across-sleep: its consumer stays running through sleep. */
	u32 keep_live : 1;
	/* Its prepare list stopped the streams, and TLB commands wait for the restore. */
	u32 sleep_gated : 1;
	/* Locked roots may hold firmware slots that mirror Linux mappings. */
	u32 fw_mirror : 1;
	/*
	 * fw_mirror's four-level locked roots hold firmware's own subtrees, which
	 * are recorded and reserved (apple_dart_snapshot_fw_tree()). Set only for
	 * apple,t6050-dart, where it was tested (the DCP's log and crash log). Before
	 * widening it, check on T6041/T8140/T8142 whether any locked stream is
	 * four-level and what its foreign slots hold: the reservation moves DMA
	 * placement for every client of that stream.
	 */
	u32 fw_tree : 1;
	u32 fw_handoff : 1;
	u32 tunnel_state_saved : 1;
	u32 tunnel_state_restored : 1;
	/* Clocked by its host's port: the host resumes it after a real sleep. */
	u32 host_resumes : 1;
	/* Its host's sleep entry stopped the streams: reset even if the registers kept their values. */
	u32 host_restart : 1;
	/* Reset and restored, its address filter written, at every power-up. */
	u32 restore_on_power_up : 1;
	/* Powered down by its DCP across a real sleep: see apple_dart_host_power_on(). */
	u32 host_off_slept : 1;
	bool commands_gated;
	bool pmp_sleep_managed;
	bool pmp_wake_gated;
	/* TLB commands written, counted under the lock: see apple_dart_t8110_tlb_wait(). */
	unsigned long tlb_commands;
	/* A locked DART a display subsystem scans out through: apple_dart_display_scanout(). */
	bool display_scanout;
	/*
	 * System sleep or a failed restore left the ISP host streams' registers
	 * lost: the next runtime resume resets them and writes back what the
	 * last suspend saved.
	 */
	bool isp_sleep_lost;
	u32 save_err_irq_enable;
	/* Resume restored the translations, but the last steps of its reset failed. */
	bool reset_incomplete;
	struct apple_tunable *tunables;
	/* The bootloader sets these; written back where a power-off lost them. */
	struct apple_tunable *resume_tunables;
	u16 version;

	/*
	 * Set up from the device tree for a DART nothing else initialised:
	 * tunables applied at every reset, streams kept in static bypass, every
	 * error reported, and the context cache flushed after a full TLB flush.
	 */
	DECLARE_BITMAP(static_bypass, DART_MAX_STREAMS);
	bool full_errors;
	bool ctc_flush;
	bool client_partitions;

	/* J713 internal display DARTs, borrowed from the running DCP. */
	struct apple_dart_dcp *dcp;
	struct apple_dart_dcp *frontend[2];
	/* The display coprocessor whose firmware DART (SID23) this is. */
	const struct dcp_adt_instance *dcp_instance;
	bool preserve_display;
	/* A J713 external display DART, borrowed from its external DCP */
	bool dispext;
	/*
	 * A display DART whose power can go away under its borrowed streams:
	 * an external display DART across sleep (its firmware powers it), or an
	 * internal one powered down by its DCP. Its registers are used only
	 * with its power confirmed (apple_dart_pm_get()).
	 */
	bool power_gated;
	/*
	 * Internal display DART: powered down by its DCP (from
	 * apple_dart_dcp_power_off() until apple_dart_dcp_power_on(); changed
	 * only under apple_dart_host_lock()), with what the power-up checks
	 * and restores.
	 */
	bool host_off;
	u32 off_streams, off_protect, off_lock;
	/* Its clock-protection slice in the PS_PROT bank, if it has one. */
	struct regmap *ps_prot;
	u32 ps_prot_slice, ps_prot_saved;
	/*
	 * Power-gated display DART: its power confirmation across
	 * sleep, under pm_gate_lock (a spinlock: only these fields, never
	 * across a register access): unverified from suspend until a state
	 * check at a D572(1) of the current generation, which every suspend
	 * and resume moves on; sleeping between suspend and resume; and the
	 * register uses in flight (apple_dart_pm_get()), which an
	 * invalidation waits for (pm_wq).
	 */
	spinlock_t pm_gate_lock;	/* the pm_* fields below */
	bool pm_unverified;
	bool pm_sleeping;
	u64 pm_gen;
	unsigned int pm_users;
	wait_queue_head_t pm_wq;
	u32 dispext_protect, dispext_lock;	/* PROTECT and PROTECT_LOCK as adopted */
	/* The register writes around a firmware-driven suspend, from the device tree. */
	struct apple_dart_sleep_list sleep_prepare;
	struct apple_dart_sleep_list sleep_restore;
	struct apple_dart_sleep_list sleep_restore_late;
	u32 sleep_enable[BITS_TO_U32(DART_MAX_STREAMS)];
	/* Its own config words at the sleep, which the restore keeps. */
	u32 sleep_cfg[20];

	/* Retained radio/display state left in place across suspend-to-idle. */
	bool s2idle_kept;
	/* Resources reachable by a retained domain outlive device removal. */
	bool retained;
	bool retained_mtp;
	bool retained_mtp_translated;
	bool retained_mtp_narrow;
	bool retained_mtp_narrowed;
	/*
	 * A narrowed live coprocessor DART stays active across committed deep
	 * sleep while DRAM (and its page tables) is powered down. It enters
	 * DART pass-through (keeping the loader's DAPF) only across the
	 * committed sleep and restores narrowed translation on return.
	 */
	bool sleep_passthrough_active;
	bool sleep_passthrough_failed;
	bool sleep_passthrough_lost;
	bool sleep_passthrough_log_err;
	bool sleep_passthrough_entry_err;
	bool sleep_passthrough_err_ttbr;
	u16 sleep_passthrough_err_sid;
	u32 sleep_passthrough_entry_tcr0;
	u32 sleep_passthrough_err_got;
	u32 sleep_passthrough_err_want;
	/* Cold ANE owns SID0 only; all other streams remain inherited. */
	bool cold_ane;
	u16 managed_sids;
	bool managed_failed;
	/*
	 * The one page the radio's SID16 may reach, or 0 to keep its bypass.
	 * Its table is kept for the lifetime of the binding unless probe
	 * fails and tears the narrowing down before releasing the device.
	 */
	u64 sid16_page;
	struct io_pgtable_ops *sid16_ops;
	u32 sid16_ttbr;
	u32 sid16_init_tcr;
	u32 sid16_init_ttbr;
	bool sid16_init_enabled;
	/* Serialize owned TCR publication against IRQ quarantine. */
	spinlock_t managed_lock;
	struct apple_dart_sleep *sleep_record;
	struct apple_dart_cio *cio;
	bool cio_active;
	/* The CIO transaction is a system sleep's (apple_dart_cio_prepare()), not a runtime one. */
	bool cio_sleep;
	unsigned int sleep_writers;
	bool sleep_closed;

	/* Gen3: shared TLBI aperture and this DART's route in it */
	void __iomem *tlbi;
	u8 tlbi_route;

	DECLARE_BITMAP(remapped, DART_MAX_STREAMS);
	u8 remap_target[DART_MAX_STREAMS];

	dma_addr_t dma_min;
	dma_addr_t dma_max;
	dma_addr_t dma_offset;

	struct iommu_group *sid2group[DART_MAX_STREAMS];
	struct iommu_device iommu;

	u32 save_tcr[DART_MAX_STREAMS];
	u32 save_ttbr[DART_MAX_STREAMS][DART_MAX_TTBR];
	/* A locked DART's lock word and stream enables, see apple_dart_hw.sleep_clears_lock */
	u32 save_lock;
	u32 save_enable[DART_MAX_STREAMS / 32];
	bool locked_saved;

	u64 *locked_ttbr[DART_MAX_STREAMS][DART_MAX_TTBR];
	/* Values published by this driver into initially vacant root slots. */
	u64 *locked_owned[DART_MAX_STREAMS][DART_MAX_TTBR];
	/* Leaf tables behind the root slots firmware held when we attached. */
	struct apple_dart_fw_root *locked_fw[DART_MAX_STREAMS][DART_MAX_TTBR];
	/* Firmware's subtrees in a four-level locked root (TTBR 0 only). */
	struct apple_dart_fw_tree *locked_fw_tree[DART_MAX_STREAMS];
	/* Cached TCR_4LEVEL state for streams mapped via locked_ttbr. */
	DECLARE_BITMAP(locked_tcr_valid, DART_MAX_STREAMS);
	DECLARE_BITMAP(locked_tcr_four, DART_MAX_STREAMS);
	/*
	 * First DVA of the window of the domain using each locked stream.  The
	 * window can be the client's own (apple,dma-range on the client node)
	 * rather than the DART's.
	 */
	u64 locked_window[DART_MAX_STREAMS];
	/*
	 * First error of a TLB invalidate that failed while retiring a locked
	 * root, per stream. The hardware may still cache translations through
	 * the retired page tables, so apple_dart_domain_free() keeps the page
	 * tables of every domain on such a stream. It is never cleared: only
	 * the hardware could show that the TLB no longer holds those entries.
	 * The first error of each stream is logged.
	 */
	int locked_retire_err[DART_MAX_STREAMS];
	/* Physical address of each mapped locked root, as read from its TTBR. */
	phys_addr_t locked_phys[DART_MAX_STREAMS][DART_MAX_TTBR];
	/*
	 * Page-table configuration last published into each locked stream's
	 * roots, for the re-import after a resume from disk (the boot loader
	 * installs fresh firmware roots). Cleared when the stream's roots retire.
	 */
	struct io_pgtable_cfg *locked_cfg[DART_MAX_STREAMS];
};

#define APPLE_DART_WRITER_COUNTED	1
#define APPLE_DART_WRITER_CLOSED	2
static int apple_dart_sleep_writer_get(struct apple_dart *dart);
static void apple_dart_sleep_writer_put(struct apple_dart *dart, int gate);
static void __noreturn apple_dart_sleep_release_failed(void);
static int apple_dart_cio_init(struct apple_dart *dart, resource_size_t size, bool skip);
static void apple_dart_cio_release(struct apple_dart *dart);

#ifndef MODULE
static struct kexec_blocker apple_dart_radio_kexec = {
	.users = ATOMIC_INIT(0),
	.reason = "Apple radio DMA has no qualified takeover/reset boundary",
};
#endif

static int apple_dart_retain_radio(struct apple_dart *dart)
{
#ifndef MODULE
	int ret = kexec_block(&apple_dart_radio_kexec);

	if (ret)
		return ret;
	get_device(dart->dev);
	WRITE_ONCE(dart->retained, true);
	return 0;
#else
	return -EOPNOTSUPP;
#endif
}

#if IS_ENABLED(CONFIG_APPLE_DART_J713_DCP)
static struct kexec_blocker apple_dart_display_kexec = {
	.users = ATOMIC_INIT(0),
	.reason = "retained Apple display DART tables and firmware DMA",
};
#endif

static void apple_dart_release(void *data)
{
	struct apple_dart *dart = data;

	if (!READ_ONCE(dart->retained))
		kfree(dart);
}

/*
 * devres still removes IRQs, sysfs and registrations on unexpected removal.
 * State and mappings reachable from pinned radio or display domains must survive it.
 * Before publication these actions perform ordinary probe rollback.
 */
struct apple_dart_retained_resource {
	struct apple_dart *dart;
	void (*release)(void *ptr, resource_size_t size);
	void *ptr;
	resource_size_t size;
};

static void apple_dart_release_retained_resource(void *data)
{
	struct apple_dart_retained_resource *r = data;

	if (!READ_ONCE(r->dart->retained))
		r->release(r->ptr, r->size);
	kfree(r);
}

static int apple_dart_manage_retained_resource(struct apple_dart *dart,
		void *ptr, resource_size_t size,
		void (*release)(void *, resource_size_t))
{
	struct apple_dart_retained_resource *r = kmalloc(sizeof(*r), GFP_KERNEL);

	if (!r) {
		release(ptr, size);
		return -ENOMEM;
	}
	*r = (struct apple_dart_retained_resource) {
		.dart = dart, .release = release, .ptr = ptr, .size = size,
	};
	return devm_add_action_or_reset(dart->dev,
					apple_dart_release_retained_resource, r);
}

static void apple_dart_free_retained_memory(void *ptr, resource_size_t size)
{
	kfree(ptr);
}

static void *apple_dart_retained_alloc(struct apple_dart *dart, size_t size)
{
	void *ptr = kzalloc(size, GFP_KERNEL);

	if (!ptr || apple_dart_manage_retained_resource(dart, ptr, size,
						apple_dart_free_retained_memory))
		return NULL;
	return ptr;
}

static void apple_dart_unmap_retained_memory(void *ptr, resource_size_t size)
{
	memunmap(ptr);
}

static void *apple_dart_retained_memremap(struct apple_dart *dart,
					phys_addr_t start, size_t size)
{
	void *ptr = memremap(start, size, MEMREMAP_WB);

	if (!ptr || apple_dart_manage_retained_resource(dart, ptr, size,
						apple_dart_unmap_retained_memory))
		return ERR_PTR(-ENOMEM);
	return ptr;
}

static void apple_dart_release_retained_region(void *ptr, resource_size_t size)
{
	struct resource *res = ptr;

	release_mem_region(res->start, resource_size(res));
}

static int apple_dart_retained_request_region(struct apple_dart *dart,
			resource_size_t start, resource_size_t size, const char *name)
{
	struct resource *res = request_mem_region(start, size, name);

	if (!res)
		return -EBUSY;
	return apple_dart_manage_retained_resource(dart, res, size,
						apple_dart_release_retained_region);
}

static void apple_dart_unmap_retained_mmio(void *ptr, resource_size_t size)
{
	iounmap((__force void __iomem *)ptr);
}

static void __iomem *apple_dart_retained_ioremap(struct apple_dart *dart,
						struct resource *res)
{
	void __iomem *ptr;
	int ret;

	ret = apple_dart_retained_request_region(dart, res->start,
						resource_size(res), dev_name(dart->dev));
	if (ret)
		return IOMEM_ERR_PTR(ret);
	/* Match devm_ioremap_resource(): Apple SoC MMIO is non-posted. */
	if (res->flags & IORESOURCE_MEM_NONPOSTED)
		ptr = ioremap_np(res->start, resource_size(res));
	else
		ptr = ioremap(res->start, resource_size(res));
	if (!ptr || apple_dart_manage_retained_resource(dart, (__force void *)ptr,
				resource_size(res), apple_dart_unmap_retained_mmio))
		return IOMEM_ERR_PTR(-ENOMEM);
	return ptr;
}

/*
 * PCIe-C is a cable-powered aperture and can report a failed transaction as
 * an asynchronous external abort unless each access is completed before the
 * next instruction retires.  The DART reset sequence is only stable with
 * Device-nGnRnE attributes and a dsb sy + isb after every access.
 * ioremap_np() supplies the memory type, but writel() only supplies the
 * normal I/O ordering barrier on arm64, so add the barriers here for the
 * tunneled DART and leave all always-on DARTs on the normal fast path.
 */
static inline void apple_dart_writel(struct apple_dart *dart, u32 value,
				    u32 offset)
{
#if IS_ENABLED(CONFIG_APPLE_DART_KUNIT_TEST)
	KUNIT_STATIC_STUB_REDIRECT(apple_dart_writel, dart, value, offset);
#endif
	writel(value, dart->regs + offset);
	if (unlikely(dart->tunneled)) {
		mb();
		isb();
	}
}

static inline u32 apple_dart_readl(struct apple_dart *dart, u32 offset)
{
	u32 value = readl(dart->regs + offset);

	if (unlikely(dart->tunneled)) {
		mb();
		isb();
	}

	return value;
}

/* Returns how many words it had to change. */
static unsigned int apple_dart_apply_tunables(struct apple_dart *dart,
					      const struct apple_tunable *tunables)
{
	unsigned int changed = 0;
	size_t i;

	for (i = 0; i < tunables->sz; ++i) {
		u32 old_value, value;

		old_value = apple_dart_readl(dart, tunables->values[i].offset);
		value = old_value & ~tunables->values[i].mask;
		value |= tunables->values[i].value;
		if (value != old_value) {
			apple_dart_writel(dart, value,
					  tunables->values[i].offset);
			changed++;
		}
	}

	return changed;
}

/*
 * Convenience struct to identify streams.
 *
 * The normal variant is used inside apple_dart_master_cfg which isn't written
 * to concurrently.
 * The atomic variant is used inside apple_dart_domain where we have to guard
 * against races from potential parallel calls to attach/detach_device.
 * Note that even inside the atomic variant the apple_dart pointer is not
 * protected: This pointer is initialized once under the domain init mutex
 * and never changed again afterwards. Devices with different dart pointers
 * cannot be attached to the same domain.
 *
 * @dart dart pointer
 * @sid stream id bitmap
 */
struct apple_dart_stream_map {
	struct apple_dart *dart;
	struct list_head v27_link;
	struct device *v27_dev;
	DECLARE_BITMAP(sidmap, DART_MAX_STREAMS);
};
struct apple_dart_atomic_stream_map {
	struct apple_dart *dart;
	atomic_long_t sidmap[BITS_TO_LONGS(DART_MAX_STREAMS)];
};

/*
 * This structure is attached to each iommu domain handled by a DART.
 *
 * @pgtbl_ops: pagetable ops allocated by io-pgtable
 * @finalized: true if the domain has been completely initialized
 * @init_lock: protects domain initialization
 * @stream_maps: streams attached to this domain (valid for DMA/UNMANAGED only)
 * @fw_sidmap: streams whose locked firmware roots the domain imported at
 *             finalization, per entry of @stream_maps; unlike @stream_maps
 *             they are known before any device is attached
 * @domain: core iommu domain pointer
 */
struct apple_dart_domain {
	struct io_pgtable_ops *pgtbl_ops;
	struct apple_dart_dcp *dcp;

	bool finalized;
	/*
	 * An unmap's retirement failed: no mapping until the domain is freed
	 * (apple_dart_retire_check()).
	 */
	bool retire_failed;
	u64 mask;
	dma_addr_t dma_offset;
	struct mutex init_lock;
	struct apple_dart_atomic_stream_map stream_maps[MAX_DARTS_PER_DEVICE];
	DECLARE_BITMAP(fw_sidmap[MAX_DARTS_PER_DEVICE], DART_MAX_STREAMS);

	struct iommu_domain domain;
};

/*
 * This structure is attached to devices with dev_iommu_priv_set() on of_xlate
 * and contains a list of streams bound to this device.
 * So far the worst case seen is a single device with two streams
 * from different darts, such that this simple static array is enough.
 *
 * @streams: streams for this device
 */
struct apple_dart_master_cfg {
	/* Intersection of DART capabilitles */
	u32 supports_bypass : 1;
	u32 locked : 1;

	/*
	 * DMA aperture start and end to be overridden by "iommus"' phandle
	 * args. By default determined by DART's ias but may be outside of it.
	 */
	dma_addr_t dma_min;
	dma_addr_t dma_max;

	struct apple_dart_stream_map stream_maps[MAX_DARTS_PER_DEVICE];
};

/*
 * Helper macro to iterate over apple_dart_master_cfg.stream_maps and
 * apple_dart_domain.stream_maps
 *
 * @i int used as loop variable
 * @base pointer to base struct (apple_dart_master_cfg or apple_dart_domain)
 * @stream pointer to the apple_dart_streams struct for each loop iteration
 */
#define for_each_stream_map(i, base, stream_map)                               \
	for (i = 0, stream_map = &(base)->stream_maps[0];                      \
	     i < MAX_DARTS_PER_DEVICE && stream_map->dart;                     \
	     stream_map = &(base)->stream_maps[++i])

static struct platform_driver apple_dart_driver;
static const struct iommu_ops apple_dart_iommu_ops;
static bool apple_dart_fault_pending(struct apple_dart *dart);
static bool apple_dart_is_locked(struct apple_dart *dart);

/* The machine's first compatible string, for log lines that name the board. */
static const char *apple_dart_board(void)
{
	struct device_node *root = of_find_node_by_path("/");
	const char *board = NULL;

	if (root) {
		of_property_read_string(root, "compatible", &board);
		of_node_put(root);
	}
	return board ?: "unknown board";
}

static int apple_dart_dcp_invalidate_tlb(struct apple_dart_stream_map *stream_map);

#include "apple-dart-dcp.h"

static struct apple_dart_domain *to_dart_domain(struct iommu_domain *dom)
{
	return container_of(dom, struct apple_dart_domain, domain);
}

#include "apple-dart-v27-admission.inc"

/*
 * Asahi's stream remapping programs only the first stream of a map and
 * remaps the others onto it. A PCIe-C tunnel DART keeps programming and
 * invalidating every stream on its own, with the ordered accesses of
 * apple_dart_writel(). So do the T8140 and T8142 DARTs (per_stream): their
 * locked streams keep firmware-owned roots and filtering state of their own,
 * and their static remaps come from apple,remap-streams.
 */
static bool apple_dart_remaps_streams(struct apple_dart *dart, unsigned int target)
{
	/* T8110 can address 256 streams but its TCR names only 16 targets. */
	if (dart->hw->type == DART_T8110 && target > FIELD_GET(DART_T8110_TCR_REMAP, U32_MAX))
		return false;

	return dart->hw->enable_remap && !dart->tunneled &&
	       !dart->per_stream && !dart->managed_sids;
}

static void
apple_dart_hw_enable_translation(struct apple_dart_stream_map *stream_map, int levels)
{
	struct apple_dart *dart = stream_map->dart;
	u32 tcr = dart->hw->tcr_enabled;
	int sid, remap_to;

	if (levels == 4)
		tcr |= dart->hw->tcr_4level;

	WARN_ON(levels != 3 && levels != 4);
	WARN_ON(levels == 4 && !dart->four_level);

	remap_to = find_first_bit(stream_map->sidmap, dart->num_streams);
	if (remap_to >= dart->num_streams)
		return;

	apple_dart_writel(dart, tcr, DART_TCR(dart, remap_to));
	sid = remap_to + 1;
	for_each_set_bit_from(sid, stream_map->sidmap, dart->num_streams) {
		if (apple_dart_remaps_streams(dart, remap_to))
			dart->hw->enable_remap(dart, sid, remap_to);
		else
			apple_dart_writel(dart, tcr, DART_TCR(dart, sid));
	}
}

static void apple_dart_hw_disable_dma(struct apple_dart_stream_map *stream_map)
{
	struct apple_dart *dart = stream_map->dart;
	int sid;

	/* This will also disable remap enabled in apple_dart_hw_enable_translation(). */
	for_each_set_bit(sid, stream_map->sidmap, dart->num_streams)
		apple_dart_writel(dart, dart->hw->tcr_disabled,
				   DART_TCR(dart, sid));
}

static void
apple_dart_hw_enable_bypass(struct apple_dart_stream_map *stream_map)
{
	struct apple_dart *dart = stream_map->dart;
	int sid;

	WARN_ON(!stream_map->dart->supports_bypass);
	for_each_set_bit(sid, stream_map->sidmap, dart->num_streams)
		apple_dart_writel(dart, dart->hw->tcr_bypass,
				   DART_TCR(dart, sid));
}

static void apple_dart_hw_set_ttbr(struct apple_dart_stream_map *stream_map,
				   u8 idx, phys_addr_t paddr)
{
	struct apple_dart *dart = stream_map->dart;
	int sid;

	WARN_ON(paddr & ((1 << dart->hw->ttbr_shift) - 1));
	for_each_set_bit(sid, stream_map->sidmap, dart->num_streams) {
		apple_dart_writel(dart, dart->hw->ttbr_valid |
				  (paddr >> dart->hw->ttbr_shift) <<
				  dart->hw->ttbr_addr_field_shift,
				  DART_TTBR(dart, sid, idx));
		/* Only a representable first SID can supply the other roots. */
		if (apple_dart_remaps_streams(dart, sid))
			break;
	}
}

static void apple_dart_hw_clear_ttbr(struct apple_dart_stream_map *stream_map,
				     u8 idx)
{
	struct apple_dart *dart = stream_map->dart;
	int sid;

	for_each_set_bit(sid, stream_map->sidmap, dart->num_streams)
		apple_dart_writel(dart, 0, DART_TTBR(dart, sid, idx));
}

static void
apple_dart_hw_clear_all_ttbrs(struct apple_dart_stream_map *stream_map)
{
	int i;

	for (i = 0; i < stream_map->dart->hw->ttbr_count; ++i)
		apple_dart_hw_clear_ttbr(stream_map, i);
}

/* APPLE_DART2 page-table entry layout, as in io-pgtable-dart. */
#define APPLE_DART_PTE_VALID BIT_ULL(0)

static phys_addr_t apple_dart_pte_to_paddr(const struct apple_dart *dart,
					   u64 pte)
{
	return (pte & GENMASK_ULL(37, 10)) << 4;
}

/*
 * Firmware table pages must remain outside Linux's page allocator. The boot
 * loader says it reserved them with apple,firmware-root-handoff; the walker
 * decodes them in the APPLE_DART2 PTE layout, and the handoff paths (retire,
 * per-slot invalidate, locked map/unmap) need a DART whose probed version is
 * at least 2.2. Only the T8110 family reports a version, so a T6000 DART,
 * which shares the APPLE_DART2 layout, never takes the handoff.
 */
static bool apple_dart_fw_handoff_enabled(const struct apple_dart *dart)
{
	struct device_node *np = dart->dev->of_node;
	u32 handoff;

	return dart->locked && dart->hw->fmt == APPLE_DART2 &&
		dart->version >= 0x0202 &&
		of_property_count_u32_elems(np, "apple,firmware-root-handoff") == 1 &&
		!of_property_read_u32(np, "apple,firmware-root-handoff", &handoff) &&
		handoff == 1;
}

/*
 * Whether an available display subsystem, the component master the DRM driver
 * binds and the loader walks for the scan-out DARTs it hands off, lists a
 * stream of @np in its iommus: the display pipe scans out through this DART.
 * On J700 that is disp0 and dispext0, on J815 disp0, dispext0 and dispext1.
 * The DCP and DCPEXT firmware DARTs are named only by their coprocessors, and
 * a PCIe device such as the Wi-Fi reaches its DART through its host bridge's
 * iommu-map.
 */
static bool apple_dart_display_scanout(struct device_node *np)
{
	struct of_phandle_args args;
	bool match;
	int i;

	for_each_compatible_node_scoped(display, NULL, "apple,display-subsystem") {
		if (!of_device_is_available(display))
			continue;
		for (i = 0; !of_parse_phandle_with_args(display, "iommus", "#iommu-cells",
							i, &args); i++) {
			match = args.np == np;
			of_node_put(args.np);
			if (match)
				return true;
		}
	}
	return false;
}

#ifdef CONFIG_HIBERNATION
/*
 * Locked DARTs whose consumer is a coprocessor the boot loader restarts
 * (the display pipe, or the PMP): reimport at that consumer's power-up,
 * not in the DART's own .restore, so the loader's roots are no longer live.
 */
static bool apple_dart_hib_defer_reimport(struct device_node *np)
{
	struct of_phandle_args args;
	int i;

	if (apple_dart_display_scanout(np))
		return true;

	for_each_compatible_node_scoped(pmp, NULL, "apple,t6000-pmp-v2") {
		if (!of_device_is_available(pmp))
			continue;
		for (i = 0; !of_parse_phandle_with_args(pmp, "iommus",
							"#iommu-cells", i,
							&args); i++) {
			bool match = args.np == np;

			of_node_put(args.np);
			if (match)
				return true;
		}
	}
	return false;
}
#endif

/* A 16K table page, aligned and inside the output address space. */
static bool apple_dart_fw_table_page(const struct apple_dart *dart,
				     phys_addr_t phys, phys_addr_t *end)
{
	return dart->pgsize == SZ_16K && IS_ALIGNED(phys, dart->pgsize) &&
	       !check_add_overflow(phys, (phys_addr_t)dart->pgsize - 1, end) &&
	       dart->oas < 64 && *end < BIT_ULL(dart->oas);
}

static bool apple_dart_fw_table_ram(const struct apple_dart *dart,
				   phys_addr_t phys)
{
	unsigned long first, last, pfn;
	phys_addr_t end;

	if (!apple_dart_fw_table_page(dart, phys, &end))
		return false;
	first = PHYS_PFN(phys);
	last = PHYS_PFN(end);
	for (pfn = first; pfn <= last; pfn++)
		if (!pfn_valid(pfn) || !PageReserved(pfn_to_page(pfn)))
			return false;
	return true;
}

/* A valid table entry with no bits but the next table's address. */
static bool apple_dart_fw_table_pte(const struct apple_dart *dart, u64 pte,
				    phys_addr_t *phys)
{
	if (!(pte & APPLE_DART_PTE_VALID) ||
	    (pte & ~(GENMASK_ULL(37, 10) | APPLE_DART_PTE_VALID)))
		return false;
	*phys = apple_dart_pte_to_paddr(dart, pte);
	return true;
}

static bool apple_dart_fw_table_decode(const struct apple_dart *dart,
				      u64 pte, phys_addr_t *phys)
{
	return apple_dart_fw_table_pte(dart, pte, phys) &&
	       apple_dart_fw_table_ram(dart, *phys);
}

/*
 * A table page of firmware's four-level subtrees, which is mapped write-back:
 * reserved RAM as for apple_dart_fw_table_ram(), or memory no resource
 * claims. T6050's boot loader places these tables outside the memory node,
 * so they are not RAM to Linux. An entry naming Linux's own RAM or a
 * device's registers is refused, and its DVAs resolve nothing.
 */
static bool apple_dart_fw_tree_table(const struct apple_dart *dart,
				     phys_addr_t phys)
{
	phys_addr_t end;

	if (apple_dart_fw_table_ram(dart, phys))
		return true;
	return apple_dart_fw_table_page(dart, phys, &end) &&
	       region_intersects(phys, dart->pgsize, IORESOURCE_MEM,
				 IORES_DESC_NONE) == REGION_DISJOINT;
}

static bool apple_dart_fw_slot_owned(const struct apple_dart_fw_root *fw,
				     const u64 *live, size_t i)
{
	return fw && fw->leaf[i] && READ_ONCE(live[i]) == fw->entry[i];
}

static bool apple_dart_fw_leaf_decode(u64 pte, dma_addr_t iova,
				      phys_addr_t *phys, int *prot)
{
	if (!(pte & BIT_ULL(0)) || (pte & GENMASK_ULL(63, 52)) ||
	    (pte & GENMASK_ULL(51, 40)) != GENMASK_ULL(51, 40))
		return false;

	*phys = ((pte & GENMASK_ULL(37, 10)) << 4) | (iova & (SZ_16K - 1));
	*prot = (!(pte & BIT_ULL(3)) ? IOMMU_READ : 0) |
		(!(pte & BIT_ULL(2)) ? IOMMU_WRITE : 0) |
		(!(pte & BIT_ULL(1)) ? IOMMU_CACHE : 0);
	return true;
}

static bool apple_dart_fw_mapping_matches(phys_addr_t phys, int prot,
					  phys_addr_t expected, int required)
{
	const int mask = IOMMU_READ | IOMMU_WRITE | IOMMU_CACHE;

	return phys == expected && (prot & mask) == (required & mask);
}

/*
 * Whether the firmware leaf behind root @slot of a three-level stream already
 * translates the page at @addr to @paddr with the protection Linux asks for.
 */
static bool apple_dart_fw_page_matches(const struct apple_dart *dart,
				       const struct apple_dart_fw_root *fw,
				       u64 slot, u64 addr, phys_addr_t paddr,
				       int prot)
{
	u64 leaf = (addr / dart->pgsize) % (dart->pgsize / sizeof(u64));
	phys_addr_t phys;
	int fw_prot;

	return apple_dart_fw_leaf_decode(READ_ONCE(fw->leaf[slot][leaf]), addr,
					 &phys, &fw_prot) &&
	       apple_dart_fw_mapping_matches(phys, fw_prot, paddr, prot);
}

/*
 * A root slot firmware already uses can still back Linux mappings when the
 * firmware's leaf table translates every page Linux mapped there to the same
 * physical address. That is the case for the boot loader's handoff, which
 * re-exports live firmware translations as reserved IOVA regions; the
 * hardware keeps walking the firmware table and Linux's copy stays private.
 */
static bool apple_dart_fw_slot_mirrors(const struct apple_dart *dart,
				       const struct apple_dart_fw_root *fw,
				       u64 next, size_t i, size_t entries)
{
	const u64 *ours_leaf, *fw_leaf;
	size_t j;

	ours_leaf = phys_to_virt(apple_dart_pte_to_paddr(dart, next));
	fw_leaf = fw->leaf[i];
	for (j = 0; j < entries; j++) {
		u64 ours = READ_ONCE(ours_leaf[j]);
		u64 theirs = READ_ONCE(fw_leaf[j]);

		phys_addr_t ours_phys, fw_phys;
		int ours_prot, fw_prot;

		if (!(ours & APPLE_DART_PTE_VALID))
			continue;

		if (!apple_dart_fw_leaf_decode(ours, 0, &ours_phys, &ours_prot) ||
		    !apple_dart_fw_leaf_decode(theirs, 0, &fw_phys, &fw_prot) ||
		    !apple_dart_fw_mapping_matches(fw_phys, fw_prot,
					   ours_phys, ours_prot))
			return false;
	}
	return true;
}

/*
 * A locked root belongs to firmware. Publish only into vacant slots and
 * remember exactly what we installed, so teardown cannot erase firmware
 * mappings added after Linux attached. A slot firmware already holds is
 * never written; its descendants must still mirror Linux's mappings, and
 * apple_dart_check_fw_map() rejects new mappings anywhere in that slot.
 */
static int apple_dart_publish_root(const struct apple_dart *dart,
				   u64 *live, u64 *owned, const u64 *ours,
				   struct apple_dart_fw_root *fw,
				   size_t entries, bool adopt)
{
	size_t i;

	for (i = 0; i < entries; i++) {
		u64 next = READ_ONCE(ours[i]);
		u64 previous = READ_ONCE(owned[i]);

		if (!next && !previous)
			continue;
		/*
		 * Hibernation adopt: owned was forgotten and the boot loader
		 * filled a new root. A vacant slot is not already published,
		 * and the pre-image tables need not mirror the loader's slots.
		 */
		if (adopt)
			continue;
		if (READ_ONCE(live[i]) == previous)
			continue;
		if (previous || !apple_dart_fw_slot_owned(fw, live, i))
			return -EBUSY;
		if ((dart->fw_handoff || next != fw->accepted[i]) &&
		    !apple_dart_fw_slot_mirrors(dart, fw, next, i, entries))
			return -EBUSY;
	}

	dma_wmb();
	for (i = 0; i < entries; i++) {
		u64 next = READ_ONCE(ours[i]);
		u64 previous = READ_ONCE(owned[i]);
		u64 live_now = READ_ONCE(live[i]);

		if (adopt && next) {
			if (apple_dart_fw_slot_owned(fw, live, i) &&
			    apple_dart_fw_slot_mirrors(dart, fw, next, i, entries)) {
				fw->accepted[i] = next;
				continue;
			}
			/* Take the slot: the boot loader's session is over. */
			if (cmpxchg(&live[i], live_now, next) != live_now)
				return -EBUSY;
			WRITE_ONCE(owned[i], next);
			if (fw && fw->entry)
				WRITE_ONCE(fw->entry[i], 0);
			if (fw && fw->accepted)
				WRITE_ONCE(fw->accepted[i], 0);
			continue;
		}
		if (next == previous)
			continue;
		if (!previous && apple_dart_fw_slot_owned(fw, live, i)) {
			fw->accepted[i] = next;
			continue;
		}
		if (cmpxchg(&live[i], previous, next) != previous)
			return -EBUSY;
		WRITE_ONCE(owned[i], next);
	}
	return 0;
}

static void apple_dart_retire_root(u64 *live, u64 *owned, size_t entries)
{
	size_t i;

	for (i = 0; i < entries; i++) {
		u64 previous = READ_ONCE(owned[i]);

		if (!previous)
			continue;
		/* Preserve a slot if its owner changed after we published it. */
		cmpxchg(&live[i], previous, 0);
		WRITE_ONCE(owned[i], 0);
	}
	dma_wmb();
}

static void apple_dart_free_fw_root(struct apple_dart *dart,
				    struct apple_dart_fw_root *fw)
{
	size_t i;

	if (!fw)
		return;
	if (fw->leaf)
		for (i = 0; i < dart->pgsize / sizeof(u64); i++)
			if (fw->leaf[i])
				memunmap(fw->leaf[i]);
	kfree(fw->accepted);
	kfree(fw->leaf);
	kfree(fw->entry);
	kfree(fw);
}

/*
 * Record the leaf tables behind the slots firmware holds in a three-level
 * T8110-format locked root, on DARTs whose loader re-exports firmware
 * translations (fw_handoff). Other roots are not snapshotted; their firmware
 * slots keep rejecting Linux mappings as before.
 */
static struct apple_dart_fw_root *
apple_dart_snapshot_fw_root(struct apple_dart *dart, int sid, const u64 *live)
{
	size_t i, entries = dart->pgsize / sizeof(u64);
	struct apple_dart_fw_root *fw;
	struct apple_dart_fw_root *nomem = dart->fw_handoff ? ERR_PTR(-ENOMEM) : NULL;

	/* Only the T8110-style table layout this walker decodes. */
	if ((!dart->fw_mirror && !dart->fw_handoff) || dart->hw->fmt != APPLE_DART2)
		return NULL;
	if (dart->hw->tcr_4level &&
	    (apple_dart_readl(dart, DART_TCR(dart, sid)) & dart->hw->tcr_4level))
		return NULL;

	fw = kzalloc(sizeof(*fw), GFP_KERNEL);
	if (!fw)
		return nomem;
	fw->entry = kcalloc(entries, sizeof(*fw->entry), GFP_KERNEL);
	fw->leaf = kcalloc(entries, sizeof(*fw->leaf), GFP_KERNEL);
	fw->accepted = kcalloc(entries, sizeof(*fw->accepted), GFP_KERNEL);
	if (!fw->entry || !fw->leaf || !fw->accepted) {
		apple_dart_free_fw_root(dart, fw);
		return nomem;
	}

	for (i = 0; i < entries; i++) {
		u64 pte = READ_ONCE(live[i]);
		phys_addr_t phys;

		if (!(pte & APPLE_DART_PTE_VALID))
			continue;
		if (!dart->fw_handoff) {
			fw->leaf[i] = memremap(apple_dart_pte_to_paddr(dart, pte),
					       dart->pgsize, MEMREMAP_WB);
			if (!fw->leaf[i])
				continue;
			fw->entry[i] = pte;
			continue;
		}
		if (!apple_dart_fw_table_decode(dart, pte, &phys)) {
			apple_dart_free_fw_root(dart, fw);
			return ERR_PTR(-EINVAL);
		}
		fw->leaf[i] = memremap(phys, dart->pgsize, MEMREMAP_WB);
		if (!fw->leaf[i]) {
			apple_dart_free_fw_root(dart, fw);
			return ERR_PTR(-ENOMEM);
		}
		if (READ_ONCE(live[i]) != pte) {
			apple_dart_free_fw_root(dart, fw);
			return ERR_PTR(-EBUSY);
		}
		fw->entry[i] = pte;
	}
	return fw;
}

static void apple_dart_free_fw_tree(struct apple_dart *dart,
				    struct apple_dart_fw_tree *tree)
{
	size_t i, j, entries = dart->pgsize / sizeof(u64);

	if (!tree)
		return;
	/* Any of the four arrays may be missing after a failed allocation. */
	for (i = 0; i < entries; i++) {
		if (tree->leaf && tree->leaf[i]) {
			for (j = 0; j < entries; j++)
				if (tree->leaf[i][j])
					memunmap(tree->leaf[i][j]);
			kfree(tree->leaf[i]);
		}
		if (tree->mid_entry)
			kfree(tree->mid_entry[i]);
		if (tree->mid && tree->mid[i])
			memunmap(tree->mid[i]);
	}
	kfree(tree->leaf);
	kfree(tree->mid_entry);
	kfree(tree->mid);
	kfree(tree->entry);
	kfree(tree);
}

/*
 * Record firmware's subtrees in the four-level root @live of @sid, so that
 * firmware-placed buffers (an RTKit co-processor's shared segments, which
 * it asks the AP to map at its own DVA) resolve through iova_to_phys. A
 * table that cannot be mapped, or that apple_dart_fw_tree_table() refuses,
 * is left out; its DVAs resolve nothing. A slot can map up to one leaf table
 * per mid-level entry (2048 with 16K pages); firmware holds a few slots.
 */
static struct apple_dart_fw_tree *
apple_dart_snapshot_fw_tree(struct apple_dart *dart, int sid, const u64 *live)
{
	size_t i, j, entries = dart->pgsize / sizeof(u64);
	struct apple_dart_fw_tree *tree;

	if (!dart->fw_tree || !dart->fw_mirror || dart->fw_handoff ||
	    dart->hw->fmt != APPLE_DART2 ||
	    !dart->hw->tcr_4level ||
	    !(apple_dart_readl(dart, DART_TCR(dart, sid)) & dart->hw->tcr_4level))
		return NULL;

	tree = kzalloc(sizeof(*tree), GFP_KERNEL);
	if (!tree)
		return NULL;
	tree->entry = kcalloc(entries, sizeof(*tree->entry), GFP_KERNEL);
	tree->mid = kcalloc(entries, sizeof(*tree->mid), GFP_KERNEL);
	tree->mid_entry = kcalloc(entries, sizeof(*tree->mid_entry), GFP_KERNEL);
	tree->leaf = kcalloc(entries, sizeof(*tree->leaf), GFP_KERNEL);
	if (!tree->entry || !tree->mid || !tree->mid_entry || !tree->leaf) {
		apple_dart_free_fw_tree(dart, tree);
		return NULL;
	}

	for (i = 0; i < entries; i++) {
		u64 pte = READ_ONCE(live[i]);
		phys_addr_t phys;

		if (!apple_dart_fw_table_pte(dart, pte, &phys) ||
		    !apple_dart_fw_tree_table(dart, phys))
			continue;
		tree->mid_entry[i] = kcalloc(entries, sizeof(u64), GFP_KERNEL);
		tree->leaf[i] = kcalloc(entries, sizeof(u64 *), GFP_KERNEL);
		tree->mid[i] = memremap(phys, dart->pgsize, MEMREMAP_WB);
		if (!tree->mid_entry[i] || !tree->leaf[i] || !tree->mid[i])
			continue;
		tree->entry[i] = pte;
		for (j = 0; j < entries; j++) {
			u64 mid = READ_ONCE(tree->mid[i][j]);

			if (!apple_dart_fw_table_pte(dart, mid, &phys) ||
			    !apple_dart_fw_tree_table(dart, phys))
				continue;
			tree->leaf[i][j] = memremap(phys, dart->pgsize, MEMREMAP_WB);
			if (tree->leaf[i][j])
				tree->mid_entry[i][j] = mid;
		}
	}
	return tree;
}

/* What firmware's recorded four-level subtree translates @addr to, or 0. */
static phys_addr_t apple_dart_fw_tree_phys(const struct apple_dart *dart,
					   const struct apple_dart_fw_tree *tree,
					   const u64 *live, u64 addr, int *prot_out)
{
	u32 pgshift = ilog2(dart->pgsize);
	u32 bits = ilog2(dart->pgsize / sizeof(u64));
	u64 mask = BIT_ULL(bits) - 1;
	u64 slot = addr >> (pgshift + 2 * bits);
	u64 mid = (addr >> (pgshift + bits)) & mask;
	u64 page = (addr >> pgshift) & mask;
	phys_addr_t phys;
	int prot;

	if (!tree || !live || slot > mask || !tree->entry[slot] ||
	    READ_ONCE(live[slot]) != tree->entry[slot] ||
	    !tree->mid_entry[slot][mid] ||
	    READ_ONCE(tree->mid[slot][mid]) != tree->mid_entry[slot][mid] ||
	    !apple_dart_fw_leaf_decode(READ_ONCE(tree->leaf[slot][mid][page]),
				       addr, &phys, &prot))
		return 0;
	if (prot_out)
		*prot_out = prot;
	return phys;
}

static int
apple_dart_gen3_hw_tlb_command_range(struct apple_dart_stream_map *stream_map,
				     bool range, u64 start, u64 end);

static int apple_dart_fw_invalidate(struct apple_dart_stream_map *stream_map,
				    u64 lo, u64 hi);

static int
apple_dart_hw_map_locked_ttbr(struct apple_dart_stream_map *stream_map, u8 idx)
{
	struct apple_dart *dart = stream_map->dart;
	int sid;

	for_each_set_bit(sid, stream_map->sidmap, dart->num_streams) {
		struct apple_dart_fw_tree *tree = NULL;
		struct apple_dart_fw_root *fw;
		unsigned long flags;
		u32 ttbr;
		phys_addr_t phys;
		u64 *l1_tbl, *owned;
		bool four;

		if (dart->locked_ttbr[sid][idx])
			continue;
		four = dart->hw->tcr_4level &&
		       (apple_dart_readl(dart, DART_TCR(dart, sid)) & dart->hw->tcr_4level);
		/* The matched firmware handoff exports three-level tables only. */
		if (dart->fw_handoff && four)
			return -EINVAL;

		ttbr = apple_dart_readl(dart, DART_TTBR(dart, sid, idx));

		if (!(ttbr & dart->hw->ttbr_valid)) {
			dev_err(dart->dev, "Invalid ttbr[%u] for locked dart\n",
				idx);
			return -EIO;
		}

		ttbr &= ~dart->hw->ttbr_valid;

		if (dart->hw->ttbr_addr_field_shift)
			ttbr >>= dart->hw->ttbr_addr_field_shift;
		phys = ((phys_addr_t) ttbr) << dart->hw->ttbr_shift;

		if (dart->fw_handoff && !apple_dart_fw_table_ram(dart, phys))
			return -EINVAL;

		l1_tbl = devm_memremap(dart->dev, phys, dart->pgsize,
				       MEMREMAP_WB);
		if (IS_ERR(l1_tbl))
			return PTR_ERR(l1_tbl);

		owned = devm_kzalloc(dart->dev, dart->pgsize, GFP_KERNEL);
		if (!owned) {
			devm_memunmap(dart->dev, l1_tbl);
			return -ENOMEM;
		}
		fw = apple_dart_snapshot_fw_root(dart, sid, l1_tbl);
		if (IS_ERR(fw)) {
			devm_kfree(dart->dev, owned);
			devm_memunmap(dart->dev, l1_tbl);
			return PTR_ERR(fw);
		}
		if (!idx)
			tree = apple_dart_snapshot_fw_tree(dart, sid, l1_tbl);
		spin_lock_irqsave(&dart->lock, flags);
		dart->locked_owned[sid][idx] = owned;
		dart->locked_ttbr[sid][idx] = l1_tbl;
		dart->locked_fw[sid][idx] = fw;
		dart->locked_phys[sid][idx] = phys;
		__assign_bit(sid, dart->locked_tcr_four, four);
		__set_bit(sid, dart->locked_tcr_valid);
		if (!idx)
			dart->locked_fw_tree[sid] = tree;
		spin_unlock_irqrestore(&dart->lock, flags);
	}

	return 0;
}

/*
 * Retire the locked roots @idx of @stream_map's streams. Returns the first
 * error of the TLB invalidate that retiring needs, which is also remembered
 * per stream for apple_dart_domain_free(): a consumer release or an attach
 * rollback can retire the root before the domain is freed.
 */
static int
apple_dart_hw_unmap_locked_ttbr(struct apple_dart_stream_map *stream_map, u8 idx)
{
	struct apple_dart *dart = stream_map->dart;
	int sid, ret = 0;

	for_each_set_bit(sid, stream_map->sidmap, dart->num_streams) {
		u64 *live = dart->locked_ttbr[sid][idx];
		u64 *owned = dart->locked_owned[sid][idx];
		struct apple_dart_fw_tree *tree = NULL;
		struct apple_dart_fw_root *fw;
		unsigned long flags;
		bool first = false;
		int err = 0;

		if (!live)
			continue;
		apple_dart_retire_root(live, owned, dart->pgsize / sizeof(*live));
		if ((dart->fw_mirror || dart->fw_handoff) &&
		    dart->version >= 0x0202 && !idx) {
			struct apple_dart_stream_map stream = { .dart = dart };

			__set_bit(sid, stream.sidmap);
			err = apple_dart_fw_invalidate(&stream, 0, U64_MAX);
			ret = ret ?: err;
		}
		spin_lock_irqsave(&dart->lock, flags);
		if (err && !dart->locked_retire_err[sid]) {
			dart->locked_retire_err[sid] = err;
			first = true;
		}
		fw = dart->locked_fw[sid][idx];
		dart->locked_fw[sid][idx] = NULL;
		dart->locked_ttbr[sid][idx] = NULL;
		dart->locked_phys[sid][idx] = 0;
		dart->locked_cfg[sid] = NULL;
		if (!idx) {
			tree = dart->locked_fw_tree[sid];
			dart->locked_fw_tree[sid] = NULL;
			__clear_bit(sid, dart->locked_tcr_valid);
			__clear_bit(sid, dart->locked_tcr_four);
		}
		spin_unlock_irqrestore(&dart->lock, flags);
		/* Once per stream: the error is never cleared. */
		if (first)
			dev_warn(dart->dev,
				 "stream %d: TLB invalidate failed retiring its root (%d); keeping the page tables of its domains until reboot\n",
				 sid, err);
		apple_dart_free_fw_root(dart, fw);
		apple_dart_free_fw_tree(dart, tree);
		devm_memunmap(dart->dev, live);
		devm_kfree(dart->dev, owned);
		dart->locked_owned[sid][idx] = NULL;
	}
	return ret;
}

/* The remembered retire-time invalidate error of @stream_map's streams, or 0. */
static int apple_dart_retire_error(struct apple_dart_stream_map *stream_map)
{
	struct apple_dart *dart = stream_map->dart;
	unsigned long flags;
	int sid, ret = 0;

	spin_lock_irqsave(&dart->lock, flags);
	for_each_set_bit(sid, stream_map->sidmap, dart->num_streams) {
		ret = dart->locked_retire_err[sid];
		if (ret)
			break;
	}
	spin_unlock_irqrestore(&dart->lock, flags);
	return ret;
}

static int
apple_dart_hw_sync_locked(struct io_pgtable_cfg *cfg,
			 struct apple_dart_stream_map *stream_map,
			 bool defer_unknown, bool adopt)
{
	struct apple_dart *dart = stream_map->dart;
	unsigned long flags;
	int sid, idx, ret = 0;

	spin_lock_irqsave(&dart->lock, flags);
	for_each_set_bit(sid, stream_map->sidmap, dart->num_streams) {
		bool ready = true;

		if (defer_unknown) {
			for (idx = 0; idx < cfg->apple_dart_cfg.n_ttbrs; idx++) {
				if (!dart->locked_ttbr[sid][idx] ||
				    !dart->locked_owned[sid][idx]) {
					ready = false;
					break;
				}
			}
			if (!ready)
				continue;
		}

		for (idx = 0; idx < cfg->apple_dart_cfg.n_ttbrs; idx++) {
			u64 *live = dart->locked_ttbr[sid][idx];
			u64 *owned = dart->locked_owned[sid][idx];
			u64 *ours = cfg->apple_dart_cfg.ttbr[idx];

			/*
			 * Firmware mappings are created before attach maps the
			 * locked roots. Attach will publish these entries once
			 * both the live root and its ownership shadow exist.
			 */
			if (!live && !owned)
				continue;
			if (!live || !owned || !ours) {
				ret = -EIO;
				goto out;
			}
			/*
			 * Legacy display DARTs hand their locked root to Linux.
			 * The IOMMU core has rebuilt the firmware reservations
			 * before attachment, so replace the old root entries.
			 * T8110 v2.2+ instead retains firmware-owned entries.
			 */
			if (!dart->fw_mirror && !dart->fw_handoff &&
			    (dart->hw->type != DART_T8110 || dart->version < 0x0202)) {
				size_t entry;

				dma_wmb();
				for (entry = 0; entry < dart->pgsize / sizeof(*live); entry++) {
					u64 next = READ_ONCE(ours[entry]);

					WRITE_ONCE(live[entry], next);
					WRITE_ONCE(owned[entry], next);
				}
				dma_wmb();
				continue;
			}
			ret = apple_dart_publish_root(dart, live, owned, ours,
						      dart->locked_fw[sid][idx],
						      dart->pgsize / sizeof(*live),
						      adopt);
			if (ret)
				goto out;
		}
		if (dart->locked_ttbr[sid][0])
			dart->locked_cfg[sid] = cfg;
	}
out:
	spin_unlock_irqrestore(&dart->lock, flags);
	return ret;
}

static int
apple_dart_t8020_hw_stream_command(struct apple_dart_stream_map *stream_map,
			     u32 command)
{
	struct apple_dart *dart = stream_map->dart;
	unsigned long flags;
	int ret, i;
	u32 sidmap[BITS_TO_U32(DART_MAX_STREAMS)];
	u32 command_reg;

	spin_lock_irqsave(&dart->lock, flags);
	if (dart->commands_gated || dart->pmp_wake_gated) {
		spin_unlock_irqrestore(&dart->lock, flags);
		return -EHOSTDOWN;
	}

	bitmap_to_arr32(sidmap, stream_map->sidmap, dart->num_streams);
	for (i = 0; i < BITS_TO_U32(dart->num_streams); i++)
		apple_dart_writel(dart, sidmap[i],
				  DART_T8020_STREAM_SELECT + 4 * i);
	apple_dart_writel(dart, command, DART_T8020_STREAM_COMMAND);

	ret = read_poll_timeout_atomic(
		apple_dart_readl, command_reg,
		!(command_reg & DART_T8020_STREAM_COMMAND_BUSY), 1,
		DART_STREAM_COMMAND_BUSY_TIMEOUT, false, dart,
		DART_T8020_STREAM_COMMAND);

	spin_unlock_irqrestore(&dart->lock, flags);

	if (ret) {
		dev_err(stream_map->dart->dev,
			"busy bit did not clear after command %x for streams %lx\n",
			command, stream_map->sidmap[0]);
		return ret;
	}

	return 0;
}

/*
 * The TLB command engine is idle, or a command was written after @issued.
 * A command is only ever written to an idle engine, so @issued has finished
 * in both cases.
 */
static bool apple_dart_t8110_tlb_settled(struct apple_dart *dart,
					 unsigned long issued, u32 *status)
{
	if (issued && READ_ONCE(dart->tlb_commands) != issued)
		return true;
	*status = apple_dart_readl(dart, DART_T8110_TLB_CMD);
	return !(*status & DART_T8110_TLB_CMD_BUSY);
}

/*
 * Wait for the TLB command engine, called and returning with dart->lock
 * held: before a command (@issued 0) until it is idle, after one until
 * command @issued finished.
 *
 * On J700 (whose boot loader hands the display DARTs' roots off) and on
 * J815 (locked, no handoff) a range invalidate of the internal display's
 * stream 0 can stay busy well past DART_T8110_FLUSH_BUSY_TIMEOUT while the
 * display pipe changes what it scans out (compositor start, screen locker,
 * panel power-off, after a resume), reading 0x8700e100, and it finishes on
 * its own: the next commands work. Giving up fails the mapping of a
 * framebuffer the compositor imports, and returns from an unmap while the
 * TLB can still translate to the pages its caller frees next. So keep
 * waiting on the locked DARTs the display subsystem scans out through
 * (display_scanout: disp0, and dispext0 when the loader locked it), not on
 * the DCP firmware DARTs or any other device's DART, for up to
 * DART_T8110_FLUSH_STALL_TIMEOUT more, without the lock and with interrupts
 * as the caller had them. Every command here waits for an idle engine
 * before it is written, so the engine needs no lock meanwhile (the
 * suspend-time writes of apple_dart_display_streams() never took it). What
 * relies on the lock to find the engine idle is left out: a CTC flush, the
 * sleep lists of apple_dart_sleep_prepare(), and apple_dart_quiesce_commands(),
 * which serves only PCIe port DARTs, without firmware roots to hand off.
 * Commands that aren't range invalidates, such as the unlock of the fault
 * handler, keep the short wait.
 */
static int apple_dart_t8110_tlb_wait(struct apple_dart *dart, unsigned long *flags,
				     bool range, unsigned long issued, u32 *status,
				     unsigned int *stalled_us)
{
	unsigned int waited = 0;
	bool settled;
	int ret;

	ret = read_poll_timeout_atomic(apple_dart_readl, *status,
		!(*status & DART_T8110_TLB_CMD_BUSY), 1,
		DART_T8110_FLUSH_BUSY_TIMEOUT, false, dart,
		DART_T8110_TLB_CMD);
	if (!ret || !range || !dart->display_scanout ||
	    dart->ctc_flush || dart->sleep_restore.count)
		return ret;

	spin_unlock_irqrestore(&dart->lock, *flags);
	while (!(settled = apple_dart_t8110_tlb_settled(dart, issued, status)) &&
	       waited < DART_T8110_FLUSH_STALL_TIMEOUT) {
		udelay(DART_T8110_FLUSH_STALL_POLL);
		waited += DART_T8110_FLUSH_STALL_POLL;
	}
	spin_lock_irqsave(&dart->lock, *flags);
	if (!settled)
		return -ETIMEDOUT;
	*stalled_us = max(*stalled_us, DART_T8110_FLUSH_BUSY_TIMEOUT + waited);
	if (issued)
		return 0;
	/* Not yet written: another command may have gone in meanwhile. */
	if (dart->commands_gated || dart->pmp_wake_gated)
		return -EHOSTDOWN;
	return read_poll_timeout_atomic(apple_dart_readl, *status,
		!(*status & DART_T8110_TLB_CMD_BUSY), 1,
		DART_T8110_FLUSH_BUSY_TIMEOUT, false, dart,
		DART_T8110_TLB_CMD);
}

static int
apple_dart_t8110_hw_tlb_command_range(struct apple_dart_stream_map *stream_map,
				   u32 command, bool range, u64 first, u64 last)
{
	struct apple_dart *dart = stream_map->dart;
	unsigned int stalled_us = 0;
	unsigned long flags;
	u32 status;
	int sid, ret = 0;

	spin_lock_irqsave(&dart->lock, flags);
	if (dart->commands_gated || dart->pmp_wake_gated) {
		spin_unlock_irqrestore(&dart->lock, flags);
		return -EHOSTDOWN;
	}
	/* A domain bitmap can contain independent remap targets. */
	for_each_set_bit(sid, stream_map->sidmap, dart->num_streams) {
		u32 val = FIELD_PREP(DART_T8110_TLB_CMD_OP, command) |
			  FIELD_PREP(DART_T8110_TLB_CMD_STREAM, sid);

		ret = apple_dart_t8110_tlb_wait(dart, &flags, range, 0, &status,
						&stalled_us);
		if (ret)
			break;
		if (dart->version >= 0x0202 &&
		    command == DART_T8110_TLB_CMD_OP_FLUSH_SID)
			val |= DART_T8110_TLB_CMD_V2;
		if (range) {
			val |= DART_T8110_TLB_CMD_RANGE | DART_T8110_TLB_CMD_STT;
			apple_dart_writel(dart, (first >> ilog2(dart->pgsize)) << 2,
					  DART_T8110_TLB_START);
			apple_dart_writel(dart, (last >> ilog2(dart->pgsize)) << 2,
					  DART_T8110_TLB_END);
		}
		dma_wmb();
		apple_dart_writel(dart, val, DART_T8110_TLB_CMD);
		WRITE_ONCE(dart->tlb_commands, dart->tlb_commands + 1);
		ret = apple_dart_t8110_tlb_wait(dart, &flags, range, dart->tlb_commands,
						&status, &stalled_us);
		if (ret)
			break;
	}
	/* A V2 flush leaves the context cache alone: flush all of it after. */
	if (!ret && dart->ctc_flush && dart->version >= 0x0202 &&
	    command == DART_T8110_TLB_CMD_OP_FLUSH_SID)
		apple_dart_writel(dart, 0, DART_T8110_CTC_FLUSH);
	spin_unlock_irqrestore(&dart->lock, flags);
	if (ret == -ETIMEDOUT)
		dev_err_ratelimited(dart->dev,
			"TLB command %#x for stream %d timed out (%#x)\n",
			command, sid, status);
	else if (!ret && stalled_us)
		dev_info_ratelimited(dart->dev,
			"TLB command %#x for streams %*pbl stayed busy for at least %u us\n",
			command, dart->num_streams, stream_map->sidmap, stalled_us);
	return ret;
}

/* A root table is at most 16 KiB of 64-bit entries. */
#define DART_MAX_ROOT_ENTRIES (SZ_16K / sizeof(u64))

/*
 * A slot of a four-level locked root that firmware holds: valid, and not an
 * entry Linux published. The loader's four-level roots are not snapshotted,
 * so this is the only firmware state Linux knows about them.
 */
static bool apple_dart_fw_slot_foreign(const u64 *live, const u64 *owned,
				       size_t i)
{
	u64 pte = READ_ONCE(live[i]);

	return (pte & APPLE_DART_PTE_VALID) && (!owned || pte != READ_ONCE(owned[i]));
}

/*
 * On T8140 DARTs that keep firmware roots, the hardware keeps
 * using the translations behind the firmware-owned root slots, e.g. the
 * display controller scanning out the boot framebuffer while Linux attaches,
 * or the AOP firmware's own DMA on the AOP DART streams that Linux shares.
 * Invalidating those translations, for the whole stream or by DVA range, can
 * break that DMA: the scanout fails a translation and the display
 * coprocessor panics on the failed read, and a whole-stream invalidate on a
 * busy AOP stream can stay busy for good. Linux never changes what those
 * slots resolve to, so only invalidate the parts of [lo, hi] reached through
 * other root slots, by DVA range, on three-level and four-level streams alike.
 */
static int apple_dart_fw_invalidate(struct apple_dart_stream_map *stream_map,
				    u64 lo, u64 hi)
{
	const u32 op = DART_T8110_TLB_CMD_OP_FLUSH_SID;
	struct apple_dart *dart = stream_map->dart;
	struct apple_dart_stream_map stream = { .dart = dart };
	size_t entries = dart->pgsize / sizeof(u64);
	u32 table_bits = ilog2(entries);
	DECLARE_BITMAP(fw_slots, DART_MAX_ROOT_ENTRIES);
	size_t first, last, i, end;
	unsigned long flags;
	int sid, ret = 0;

#if IS_ENABLED(CONFIG_APPLE_DART_KUNIT_TEST)
	KUNIT_STATIC_STUB_REDIRECT(apple_dart_fw_invalidate, stream_map, lo, hi);
#endif
	if (entries > DART_MAX_ROOT_ENTRIES)
		return 0;

	for_each_set_bit(sid, stream_map->sidmap, dart->num_streams) {
		const struct apple_dart_fw_root *fw;
		const u64 *live, *owned;
		u64 base, span, start_dva, end_dva;
		bool four_level;
		u32 slot_shift;

		__set_bit(sid, stream.sidmap);
		four_level = apple_dart_readl(dart, DART_TCR(dart, sid)) &
			     dart->hw->tcr_4level;
		if (four_level) {
			/*
			 * A four-level stream walks the whole DVA: its root slots
			 * cover the input address space from zero.
			 */
			slot_shift = ilog2(dart->pgsize) + 2 * table_bits;
			span = BIT_ULL(min(slot_shift + table_bits, dart->ias));
			base = 0;
		} else {
			/*
			 * A three-level stream walks the low bits of the DVA; the
			 * TLB is tagged with the whole DVA, inside the window of
			 * the stream's domain.
			 */
			slot_shift = ilog2(dart->pgsize) + table_bits;
			span = BIT_ULL(slot_shift + table_bits);
			base = READ_ONCE(dart->locked_window[sid]) & ~(span - 1);
		}
		if (hi < base || lo > base + span - 1)
			goto next;
		start_dva = max(lo, base);
		end_dva = min(hi, base + span - 1);
		first = (start_dva - base) >> slot_shift;
		last = (end_dva - base) >> slot_shift;

		/* Nothing of Linux reaches the hardware without the root. */
		bitmap_zero(fw_slots, entries);
		spin_lock_irqsave(&dart->lock, flags);
		live = dart->locked_ttbr[sid][0];
		owned = dart->locked_owned[sid][0];
		fw = dart->locked_fw[sid][0];
		/*
		 * Four-level roots are not snapshotted, and with the reserved-table
		 * handoff firmware may replace its slots' descendants: there every
		 * valid slot Linux did not publish is firmware's.
		 */
		for (i = first; live && i <= last; i++)
			if (four_level || dart->fw_handoff ?
			    apple_dart_fw_slot_foreign(live, owned, i) :
			    apple_dart_fw_slot_owned(fw, live, i))
				__set_bit(i, fw_slots);
		spin_unlock_irqrestore(&dart->lock, flags);
		if (!live)
			goto next;

		for (i = find_next_zero_bit(fw_slots, last + 1, first); i <= last;
		     i = find_next_zero_bit(fw_slots, last + 1, end + 1)) {
			u64 start, stop;

			end = find_next_bit(fw_slots, last + 1, i) - 1;
			start = max(start_dva, base + ((u64)i << slot_shift));
			stop = min(end_dva, base + ((u64)(end + 1) << slot_shift) - 1);
			ret = dart->hw->gen3 ?
			      apple_dart_gen3_hw_tlb_command_range(&stream, true,
								   start, stop) :
			      apple_dart_t8110_hw_tlb_command_range(&stream, op, true,
								    start, stop);
			if (ret)
				break;
		}
next:
		__clear_bit(sid, stream.sidmap);
		if (ret)
			return ret;
	}
	return 0;
}

#define DART_GEN3_TLBI_ROUTE		0x4604
#define DART_GEN3_TLBI_OP		GENMASK_ULL(63, 60)
#define DART_GEN3_TLBI_OP_ALL		0x0ULL
#define DART_GEN3_TLBI_OP_SID		0x1ULL
#define DART_GEN3_TLBI_OP_RANGE		0x3ULL
#define DART_GEN3_TLBI_ROUTE_FIELD	GENMASK_ULL(59, 56)
#define DART_GEN3_TLBI_SID		GENMASK_ULL(55, 48)
#define DART_GEN3_TLBI_ADDR		GENMASK_ULL(41, 14)

/*
 * Multiple Gen3 DARTs can share the same TLBI aperture slot (distinguished by
 * tlbi_route at 0x4604). Serialize aperture writes and the following TLBI
 * broadcast so concurrent flushes across DARTs cannot race between stp and
 * tlbi vale1os.
 */
static DEFINE_SPINLOCK(apple_dart_gen3_tlbi_lock);

/*
 * Gen3 DARTs (T8152) are owned by the SPTM, and their TLB command register at
 * 0x80 answers translation queries instead of flushing. Invalidations write a
 * 128-bit (lo, hi) payload to the shared TLBI aperture, then broadcast a TLBI
 * which the DART snoops and applies:
 *  - OP_SID (0x1): whole-stream invalidate (hi = 0)
 *  - OP_RANGE (0x3): inclusive 16 KiB-aligned [start, end] DVA range for one SID
 */
static int
apple_dart_gen3_hw_tlb_command_range(struct apple_dart_stream_map *stream_map,
				     bool range, u64 start, u64 end)
{
	struct apple_dart *dart = stream_map->dart;
	unsigned long flags;
	u64 hcr = 0;
	int sid;

	if (range) {
		u64 first = start & DART_GEN3_TLBI_ADDR;
		u64 last = end & DART_GEN3_TLBI_ADDR;

		/*
		 * Gen3 OP_RANGE encodes 42-bit DVAs; fall back to whole-stream
		 * OP_SID rather than failing retirement on a wider 4-level span.
		 */
		if (start >= BIT_ULL(42) || end >= BIT_ULL(42) || first > last) {
			range = false;
		} else {
			start = first;
			end = last;
		}
	}

	spin_lock_irqsave(&apple_dart_gen3_tlbi_lock, flags);
	/*
	 * The DART snoops an EL1&0 TLBI, as iBoot and aura (EL2 without VHE)
	 * issue it. A VHE kernel's TLBI VALE1OS targets EL2&0 while
	 * HCR_EL2.TGE is set, so clear TGE around it, as KVM does to reach
	 * the EL1&0 regime.
	 */
	if (is_kernel_in_hyp_mode()) {
		hcr = read_sysreg(hcr_el2);
		write_sysreg(hcr & ~HCR_TGE, hcr_el2);
		isb();
	}
	for_each_set_bit(sid, stream_map->sidmap, dart->num_streams) {
		u64 lo, hi;

		if (range) {
			lo = FIELD_PREP(DART_GEN3_TLBI_OP, DART_GEN3_TLBI_OP_RANGE) |
			     FIELD_PREP(DART_GEN3_TLBI_ROUTE_FIELD, dart->tlbi_route) |
			     FIELD_PREP(DART_GEN3_TLBI_SID, sid) |
			     start;
			hi = end;
		} else {
			lo = FIELD_PREP(DART_GEN3_TLBI_OP, DART_GEN3_TLBI_OP_SID) |
			     FIELD_PREP(DART_GEN3_TLBI_ROUTE_FIELD, dart->tlbi_route) |
			     FIELD_PREP(DART_GEN3_TLBI_SID, sid);
			hi = 0;
		}

		dma_wmb();
		asm volatile("stp %0, %1, [%2]\n"
			     "dsb ish\n"
			     ".inst 0xd50881bf\n" /* tlbi vale1os, xzr */
			     "dsb osh\n"
			     : : "r"(lo), "r"(hi), "r"(dart->tlbi) : "memory");
	}
	if (is_kernel_in_hyp_mode()) {
		write_sysreg(hcr, hcr_el2);
		isb();
	}
	spin_unlock_irqrestore(&apple_dart_gen3_tlbi_lock, flags);

	return 0;
}

static int
apple_dart_gen3_hw_invalidate_tlb(struct apple_dart_stream_map *stream_map)
{
	/* Keep out of firmware-held slots; see apple_dart_fw_invalidate(). */
	if ((stream_map->dart->fw_mirror || stream_map->dart->fw_handoff) &&
	    stream_map->dart->version >= 0x0202)
		return apple_dart_fw_invalidate(stream_map, 0, U64_MAX);
	return apple_dart_gen3_hw_tlb_command_range(stream_map, false, 0, 0);
}

static int
apple_dart_t8020_hw_invalidate_tlb(struct apple_dart_stream_map *stream_map)
{
	return apple_dart_t8020_hw_stream_command(
		stream_map, DART_T8020_STREAM_COMMAND_INVALIDATE);
}

/*
 * Borrowed J713 display streams use the exact command the cleanroom DCP
 * profile was qualified with: FLUSH_SID without the v2 or range flags, and
 * only for SID23, strict SID0 or the private SID16 publisher. A refused or
 * timed-out command fails the whole retained session.
 */
static int apple_dart_dcp_invalidate_tlb(struct apple_dart_stream_map *stream_map)
{
	struct apple_dart *dart = stream_map->dart;
	const u32 command = DART_T8110_TLB_CMD_OP_FLUSH_SID;
	unsigned long flags;
	u32 status;
	int sid, ret = 0;

	spin_lock_irqsave(&dart->lock, flags);
	for_each_set_bit(sid, stream_map->sidmap, dart->num_streams) {
		struct apple_dart_dcp *borrowed = apple_dart_borrowed_sid(dart, sid);
		u32 val = FIELD_PREP(DART_T8110_TLB_CMD_OP, command) |
			  FIELD_PREP(DART_T8110_TLB_CMD_STREAM, sid);

		if (!borrowed || (borrowed->sid == 16 &&
				  !READ_ONCE(borrowed->shared_flushing)) ||
		    !apple_dart_dcp_registers(borrowed)) {
			ret = -EIO;
			break;
		}
		ret = readl_poll_timeout_atomic(dart->regs + DART_T8110_TLB_CMD, status,
						!(status & DART_T8110_TLB_CMD_BUSY), 1,
						DART_STREAM_COMMAND_BUSY_TIMEOUT);
		/* An external display DART also reports busy at 0x604 bit 0. */
		if (!ret && dart->dispext)
			ret = readl_poll_timeout_atomic(dart->regs + DART_T8110_TLB_BUSY2, status,
							!(status & BIT(0)), 1,
							DART_STREAM_COMMAND_BUSY_TIMEOUT);
		if (ret)
			break;
		writel(val, dart->regs + DART_T8110_TLB_CMD);
		ret = readl_poll_timeout_atomic(dart->regs + DART_T8110_TLB_CMD, status,
						!(status & DART_T8110_TLB_CMD_BUSY), 1,
						DART_STREAM_COMMAND_BUSY_TIMEOUT);
		if (!ret && dart->dispext)
			ret = readl_poll_timeout_atomic(dart->regs + DART_T8110_TLB_BUSY2, status,
							!(status & BIT(0)), 1,
							DART_STREAM_COMMAND_BUSY_TIMEOUT);
		if (ret)
			break;
	}
	spin_unlock_irqrestore(&dart->lock, flags);

	if (ret) {
		apple_dart_fail_borrowed(dart, "busy bit did not clear after TLB command %x for stream %d",
					 command, sid);
	}
	return ret;
}

/*
 * The IOMMU core's TLB command on a borrowed DART: on an external display
 * DART only with its power confirmed (a use of its own); the borrowed
 * streams' own operations run theirs inside their use, raw.
 */
static int apple_dart_dcp_invalidate_tlb_gated(struct apple_dart_stream_map *stream_map)
{
	int ret;

	if (!apple_dart_pm_get(stream_map->dart))
		return -EAGAIN;
	ret = apple_dart_dcp_invalidate_tlb(stream_map);
	apple_dart_pm_put(stream_map->dart);
	return ret;
}

static int
apple_dart_t8110_hw_invalidate_tlb(struct apple_dart_stream_map *stream_map)
{
	if (apple_dart_has_borrowed(stream_map->dart))
		return apple_dart_dcp_invalidate_tlb_gated(stream_map);
	/* Keep out of firmware-held slots; see apple_dart_fw_invalidate(). */
	if ((stream_map->dart->fw_mirror || stream_map->dart->fw_handoff) &&
	    stream_map->dart->version >= 0x0202)
		return apple_dart_fw_invalidate(stream_map, 0, U64_MAX);
	return apple_dart_t8110_hw_tlb_command_range(
		stream_map, DART_T8110_TLB_CMD_OP_FLUSH_SID, false, 0, 0);
}

static const char *apple_dart_t8110_v2_fault_name(u32 exception);

/*
 * Exceptions can latch on any stream the hardware has. A tunnel DART runs with
 * a fixed 64-stream topology, but a PCIe-C port also uses its reserved streams
 * 253..255 (for example for MSIs), so scan all of them there.
 */
static unsigned int apple_dart_exception_sids(struct apple_dart *dart)
{
	return dart->tunneled ? DART_MAX_STREAMS : dart->num_streams;
}

static void apple_dart_drain_stale_exceptions(struct apple_dart *dart)
{
	unsigned int i, drained = 0;

	if (dart->hw->type != DART_T8110 || dart->version < 0x0202)
		return;

	for (i = 0; i < DIV_ROUND_UP(apple_dart_exception_sids(dart), 32) && i < 8; i++) {
		u32 pending = readl(dart->regs + DART_T8110_EXCEPTION(i));
		unsigned long bits = pending;
		unsigned int bit;

		if (!pending)
			continue;

		for_each_set_bit(bit, &bits, 32) {
			unsigned int sid = i * 32 + bit;
			u32 status;
			u64 addr;

			if (sid >= apple_dart_exception_sids(dart))
				break;

			status = readl(dart->regs +
				       DART_T8110_ERR_SID_STATUS(sid));
			addr = readl(dart->regs +
				     DART_T8110_EXCEPTION_ADDR_LO(sid)) |
			       (u64)readl(dart->regs +
					  DART_T8110_EXCEPTION_ADDR_HI(sid)) << 32;
			dev_dbg(dart->dev,
				 "stale exception latched before probe: SID:%u %s %s at %#llx (status %#010x)\n",
				 sid,
				 status & DART_T8110_ERR_SID_STATUS_WRITE ?
					 "write" : "read",
				 apple_dart_t8110_v2_fault_name(status),
				 addr, status);
			drained++;
		}

		writel(pending, dart->regs + DART_T8110_EXCEPTION(i));
	}

	if (drained) {
		dsb(sy);
		readl(dart->regs + DART_T8110_EXCEPTION(0));
	}

	if (dart->version >= 0x0203)
		readl(dart->regs + DART_T8110_BLOCK_ERROR);

	if (drained)
		dev_dbg(dart->dev,
			 "%u stale exception(s) drained; these predate Linux\n",
			 drained);
}

static int apple_dart_t8110_v2_unlock(struct apple_dart *dart)
{
	struct apple_dart_stream_map stream_map = { .dart = dart };

	KUNIT_STATIC_STUB_REDIRECT(apple_dart_t8110_v2_unlock, dart);

	if (dart->managed_sids)
		return -EPERM;
	if (!(readl(dart->regs + DART_T8110_DIAG_LOCK) & DART_T8110_DIAG_LOCK_ON_ERR))
		return 0;
	/*
	 * A Gen3 DART's TLB command register serves translation queries and
	 * cannot unlock it. Its streams stay stopped until the DART is reset.
	 */
	if (dart->hw->gen3) {
		dev_err_ratelimited(dart->dev,
				    "locked on error; a Gen3 DART is not unlocked\n");
		return -EOPNOTSUPP;
	}

	/* Unlock after acknowledging a lock-on-error exception. */
	__set_bit(0, stream_map.sidmap);
	return apple_dart_t8110_hw_tlb_command_range(&stream_map,
					    DART_T8110_TLB_CMD_OP_FLUSH_UNLOCK,
					    false, 0, 0);
}

static int apple_dart_read_remaps(struct apple_dart *dart)
{
	struct device_node *np = dart->dev->of_node;
	u32 src, dst;
	int count, i, ret;

	if (!of_property_present(np, "apple,remap-streams"))
		return 0;
	count = of_property_count_u32_elems(np, "apple,remap-streams");
	if (count <= 0 || count > 2 * dart->num_streams || count % 2 ||
	    dart->hw->type != DART_T8110)
		return -EINVAL;
	for (i = 0; i < count; i += 2) {
		ret = of_property_read_u32_index(np, "apple,remap-streams", i, &src);
		if (!ret)
			ret = of_property_read_u32_index(np, "apple,remap-streams", i + 1, &dst);
		if (ret)
			return ret;
		if (src >= dart->num_streams || dst >= dart->num_streams ||
		    dst > FIELD_MAX(DART_T8110_TCR_REMAP) || src == dst)
			return -ERANGE;
		if (test_and_set_bit(src, dart->remapped))
			return -EINVAL;
		dart->remap_target[src] = dst;
	}
	/* Only a single remap hop is described by this binding. */
	for_each_set_bit(i, dart->remapped, dart->num_streams)
		if (test_bit(dart->remap_target[i], dart->remapped))
			return -EINVAL;
	return 0;
}

static void apple_dart_hw_apply_remaps(struct apple_dart *dart)
{
	int sid;

	for_each_set_bit(sid, dart->remapped, dart->num_streams)
		writel(DART_T8110_TCR_REMAP_ENABLE |
		       FIELD_PREP(DART_T8110_TCR_REMAP, dart->remap_target[sid]),
		       dart->regs + DART_TCR(dart, sid));
}

static void
apple_dart_t8020_hw_enable_remap(struct apple_dart *dart, int sid, int remap_to)
{
	u32 remap = readl(DART_REMAP(dart, sid));
	remap = (remap & ~DART_REMAP_MASK(sid)) |
		field_prep(DART_REMAP_MASK(sid), remap_to);
	writel(remap, DART_REMAP(dart, sid));

	u32 tcr = FIELD_PREP(DART_T8020_TCR_REMAP_ENABLE, 1) |
		  FIELD_PREP(DART_T8020_TCR_TRANSLATE_ENABLE, 1);
	writel(tcr, dart->regs + DART_TCR(dart, sid));
}

static void
apple_dart_t8110_hw_enable_remap(struct apple_dart *dart, int sid, int remap_to)
{
	u32 tcr = FIELD_PREP(DART_T8110_TCR_REMAP, remap_to) |
		  FIELD_PREP(DART_T8110_TCR_REMAP_ENABLE, 1);
	writel(tcr, dart->regs + DART_TCR(dart, sid));
}

/*
 * The last steps of a reset, which leave the translation registers alone:
 * acknowledge the errors latched so far, unlock a DART that locks on errors,
 * unmask the error interrupt and flush the TLBs.
 */
/*
 * Unmask every error and enable its interrupt for each stream, with the
 * registers of this revision: the T8110 reset value leaves them masked on
 * 2.2 and later, where the error mask is no longer at ERROR_MASK.
 */
static void apple_dart_t8110_enable_errors(struct apple_dart *dart)
{
	bool v24 = dart->version >= 0x0204;
	unsigned int i;

	apple_dart_writel(dart, 0, dart->version >= 0x0202 ?
			  DART_T8110_V2_ERROR_MASK : DART_T8110_ERROR_MASK);
	apple_dart_readl(dart, dart->version >= 0x0202 ?
			 DART_T8110_V2_ERROR_MASK : DART_T8110_ERROR_MASK);
	apple_dart_writel(dart, U32_MAX, v24 ? DART_T8110_V24_ERR_IRQ_STATUS :
			  DART_T8110_ERR_IRQ_STATUS);
	apple_dart_writel(dart, U32_MAX, v24 ? DART_T8110_V24_ERR_IRQ_ENABLE :
			  DART_T8110_ERR_IRQ_ENABLE);
	for (i = 0; i < DIV_ROUND_UP(dart->num_streams, 32); i++) {
		u32 sids = dart->num_streams >= 32 * (i + 1) ? U32_MAX :
			   GENMASK(dart->num_streams - 32 * i - 1, 0);

		apple_dart_writel(dart, sids, v24 ? DART_T8110_V24_ERR_SID_ENABLE(i) :
				  DART_T8110_ERR_SID_ENABLE(i));
	}
	/* No lock on error: the driver acknowledges and carries on. */
	apple_dart_writel(dart, 0, DART_T8110_DIAG_LOCK);
}

/*
 * Apply the DART's own tunables. Client partition registers exist only where
 * PARAMS1 says so; a write to one that does not exist is skipped.
 */
static void apple_dart_apply_own_tunables(struct apple_dart *dart)
{
	size_t i;

	if (!dart->tunables)
		return;

	for (i = 0; i < dart->tunables->sz; ++i) {
		u32 offset = dart->tunables->values[i].offset;
		u32 old_value, value;

		if (offset >= DART_T8110_CLIENT_PARTITION_BASE &&
		    offset < DART_T8110_CLIENT_PARTITION_END &&
		    !dart->client_partitions)
			continue;
		old_value = apple_dart_readl(dart, offset);
		value = old_value & ~dart->tunables->values[i].mask;
		value |= dart->tunables->values[i].value;
		if (value != old_value)
			apple_dart_writel(dart, value, offset);
	}
}

static int __apple_dart_hw_finish_reset(struct apple_dart *dart,
					bool ignore_tlb_timeout)
{
	struct apple_dart_stream_map stream_map = { .dart = dart };
	int ret;

	/* Newer revisions expose per-stream exception records. */
	if (dart->hw->type == DART_T8110 && dart->version >= 0x0202) {
		apple_dart_drain_stale_exceptions(dart);
		ret = apple_dart_t8110_v2_unlock(dart);
		if (ret) {
			dev_err(dart->dev, "failed to unlock after reset: %d\n", ret);
			return ret;
		}
	} else {
		/* Clear pending errors before the interrupt is unmasked. */
		apple_dart_writel(dart, apple_dart_readl(dart, dart->hw->error),
				  dart->hw->error);
	}

	if (dart->hw->type == DART_T8110)
		apple_dart_writel(dart, 0, DART_T8110_ERROR_MASK);

	/*
	 * A PCIe-C port issues its own writes, such as MSIs turned into
	 * interrupt controller writes, on reserved streams outside the
	 * translated ones. Those must bypass.
	 */
	if (dart->tunneled && dart->hw->type == DART_T8110) {
		u32 sid;

		of_property_for_each_u32(dart->dev->of_node, "apple,bypass-sids", sid) {
			if (sid >= DART_MAX_STREAMS)
				continue;
			apple_dart_writel(dart, dart->hw->tcr_bypass,
					  dart->hw->tcr + 4 * sid);
			apple_dart_writel(dart, BIT(sid % 32),
					  dart->hw->enable_streams + 4 * (sid / 32));
		}
	}

	bitmap_set(stream_map.sidmap, 0, dart->num_streams);
	ret = dart->hw->invalidate_tlb(&stream_map);
	if (ret) {
		if (ret == -ETIMEDOUT && ignore_tlb_timeout &&
		    dart->hw->type == DART_T8110 &&
		    (apple_dart_readl(dart, DART_T8110_TLB_CMD) &
		     DART_T8110_TLB_CMD_BUSY)) {
			/*
			 * Only a post-unlock TLB flush timeout with BUSY still
			 * latched is absorbed here; unlock timeouts return
			 * above before error masks and enables are restored.
			 * Tables are already active, so avoid failing every
			 * subsequent resume with -ETIMEDOUT.
			 */
			dev_err_once(dart->dev,
				     "TLB flush timed out on narrowed live DART; continuing with active tables\n");
			ret = 0;
		} else {
			dev_err(dart->dev, "failed to flush the TLBs after reset: %d\n", ret);
		}
	}

	if (dart->full_errors)
		apple_dart_t8110_enable_errors(dart);

	return ret;
}

static int apple_dart_hw_finish_reset(struct apple_dart *dart)
{
	return __apple_dart_hw_finish_reset(dart, false);
}

static bool apple_dart_managed_static_bypass(u32 tcr)
{
	/* T8132 does not retain the DAPF bypass request in the readable TCR. */
	return (tcr & ~DART_T8110_TCR_BYPASS_DAPF) == DART_T8110_TCR_BYPASS_DART;
}

/* SID16 translates through the one-page table this driver published. */
static bool apple_dart_managed_sid16_narrowed(struct apple_dart *dart)
{
	u32 tcr = apple_dart_readl(dart, DART_TCR(dart, 16));

	return dart->sid16_ops && tcr == DART_T8110_TCR_TRANSLATE_ENABLE &&
	       apple_dart_readl(dart, DART_TTBR(dart, 16, 0)) == dart->sid16_ttbr &&
	       (apple_dart_readl(dart, dart->hw->enable_streams) & BIT(16));
}

/*
 * SID16 needs no more than one page, but a bypassed stream reaches all of
 * physical memory, and nothing routes a requester to it that admission can
 * check. Translate it through a table that maps only that page. Called after
 * admission and before any radio DMA is set up; the SID16 TLB is flushed after
 * switching TCR to translate so no firmware entry survives.
 */
static int apple_dart_managed_narrow_sid16(struct apple_dart *dart)
{
	struct apple_dart_stream_map stream = { .dart = dart };
	struct io_pgtable_cfg cfg = {
		.pgsize_bitmap = SZ_16K,
		.ias = 36,
		.oas = dart->oas,
		.coherent_walk = 1,
		.iommu_dev = dart->dev,
	};
	struct io_pgtable_ops *ops;
	size_t mapped = 0;
	phys_addr_t root;
	u32 tcr, ttbr, init_tcr, init_ttbr;
	int ret;

	if (dart->hw->type != DART_T8110 || dart->num_streams <= 16 ||
	    dart->hw->ttbr_count != 1 || dart->pgsize != SZ_16K ||
	    dart->oas < 36 || dart->sid16_page >= BIT_ULL(dart->oas))
		return -EINVAL;
	if (dart->sid16_ops)
		return -EBUSY;
	init_tcr = apple_dart_readl(dart, DART_TCR(dart, 16));
	init_ttbr = apple_dart_readl(dart, DART_TTBR(dart, 16, 0));
	if (init_tcr == dart->hw->tcr_disabled) {
		if (init_ttbr & dart->hw->ttbr_valid)
			return -EBUSY;
	} else if (apple_dart_managed_static_bypass(init_tcr)) {
		if (!dart->supports_bypass || !dart->hw->tcr_bypass)
			return -EBUSY;
	} else {
		return -EBUSY;
	}
	ops = alloc_io_pgtable_ops(APPLE_DART2, &cfg, NULL);
	if (!ops)
		return -ENOMEM;
	if (cfg.apple_dart_cfg.n_ttbrs != 1 || cfg.apple_dart_cfg.n_levels != 3) {
		ret = -EINVAL;
		goto err_free;
	}
	ret = ops->map_pages(ops, dart->sid16_page, dart->sid16_page, SZ_16K, 1,
			     IOMMU_READ | IOMMU_WRITE | IOMMU_MMIO, GFP_KERNEL, &mapped);
	if (!ret && (mapped != SZ_16K ||
		     ops->iova_to_phys(ops, dart->sid16_page) != dart->sid16_page))
		ret = -EIO;
	if (ret)
		goto err_free;

	dart->sid16_init_tcr = init_tcr;
	dart->sid16_init_ttbr = init_ttbr;
	dart->sid16_init_enabled = !!(apple_dart_readl(dart, dart->hw->enable_streams) & BIT(16));
	root = virt_to_phys(cfg.apple_dart_cfg.ttbr[0]);
	dart->sid16_ttbr = dart->hw->ttbr_valid |
			   (root >> dart->hw->ttbr_shift) << dart->hw->ttbr_addr_field_shift;
	/* From here on the table may be walked until torn down and flushed. */
	dart->sid16_ops = ops;
	apple_dart_writel(dart, dart->sid16_ttbr, DART_TTBR(dart, 16, 0));
	ttbr = apple_dart_readl(dart, DART_TTBR(dart, 16, 0));
	if (ttbr != dart->sid16_ttbr) {
		dev_err(dart->dev, "SID16 TTBR0 readback failed (TTBR0 %#x)\n", ttbr);
		return -EIO;
	}
	/* Plain translation: sleep restore replays the TCR as it reads back. */
	apple_dart_writel(dart, DART_T8110_TCR_TRANSLATE_ENABLE, DART_TCR(dart, 16));
	tcr = apple_dart_readl(dart, DART_TCR(dart, 16));
	if (tcr != DART_T8110_TCR_TRANSLATE_ENABLE) {
		dev_err(dart->dev, "SID16 narrowing readback failed (TCR %#x)\n", tcr);
		return -EIO;
	}
	__set_bit(16, stream.sidmap);
	ret = dart->hw->invalidate_tlb(&stream);
	if (ret) {
		dev_err(dart->dev, "SID16 TLB invalidation failed (%d)\n", ret);
		return ret;
	}
	apple_dart_writel(dart, BIT(16), dart->hw->enable_streams);
	if (!apple_dart_managed_sid16_narrowed(dart)) {
		dev_err(dart->dev, "SID16 enable readback failed (ENABLE %#x)\n",
			apple_dart_readl(dart, dart->hw->enable_streams));
		return -EIO;
	}
	dev_dbg(dart->dev, "SID16 bypass narrowed to page %#llx\n", dart->sid16_page);
	return 0;

err_free:
	free_io_pgtable_ops(ops);
	return ret;
}

static void apple_dart_managed_unnarrow_sid16(struct apple_dart *dart)
{
	struct apple_dart_stream_map stream = { .dart = dart };
	u32 tcr, enabled, restore_tcr;

	if (!dart->sid16_ops)
		return;

	__set_bit(16, stream.sidmap);
	if (!dart->sid16_init_enabled) {
		apple_dart_writel(dart, BIT(16), DART_T8110_DISABLE_STREAMS);
		if (apple_dart_readl(dart, dart->hw->enable_streams) & BIT(16)) {
			dev_warn(dart->dev,
				 "failed to tear down SID16 narrowing; keeping page table\n");
			return;
		}
	}

	/*
	 * Static bypass restores the documented bypass request (including DAPF)
	 * while checking exact readback against the saved entry TCR.
	 */
	restore_tcr = dart->sid16_init_tcr == dart->hw->tcr_disabled ?
		      dart->hw->tcr_disabled : dart->hw->tcr_bypass;
	apple_dart_writel(dart, restore_tcr, DART_TCR(dart, 16));
	tcr = apple_dart_readl(dart, DART_TCR(dart, 16));
	if (tcr != dart->sid16_init_tcr) {
		dev_warn(dart->dev, "failed to tear down SID16 narrowing; keeping page table\n");
		return;
	}

	apple_dart_writel(dart, dart->sid16_init_ttbr, DART_TTBR(dart, 16, 0));
	enabled = apple_dart_readl(dart, dart->hw->enable_streams);
	if (apple_dart_readl(dart, DART_TTBR(dart, 16, 0)) != dart->sid16_init_ttbr ||
	    !!(enabled & BIT(16)) != dart->sid16_init_enabled ||
	    dart->hw->invalidate_tlb(&stream)) {
		dev_warn(dart->dev, "failed to tear down SID16 narrowing; keeping page table\n");
		return;
	}

	free_io_pgtable_ops(dart->sid16_ops);
	dart->sid16_ops = NULL;
	dart->sid16_ttbr = 0;
	dart->sid16_init_tcr = 0;
	dart->sid16_init_ttbr = 0;
	dart->sid16_init_enabled = false;
}

static ssize_t j713_radio_fault_state_show(struct device *dev,
					 struct device_attribute *attr, char *buf)
{
	struct apple_dart *dart = dev_get_drvdata(dev);
	unsigned long flags;
	ssize_t len = 0;
	unsigned int sid, word;

	if (!device_is_bound(dev) || !dart || !READ_ONCE(dart->iommu.ready) ||
	    !dart->managed_sids)
		return -ENODEV;

	/*
	 * A live, passive snapshot can race hardware updates and IRQ acknowledgements.
	 * Never acknowledge a latch, unmask errors, or change an owned/foreign stream.
	 */
	spin_lock_irqsave(&dart->managed_lock, flags);
	len += sysfs_emit_at(buf, len, "version=%#x managed=%#x failed=%u\n",
			     dart->version, dart->managed_sids, dart->managed_failed);
	len += sysfs_emit_at(buf, len, "error_mask=%#x error=%#x\n",
			     apple_dart_readl(dart, DART_T8110_ERROR_MASK),
			     apple_dart_readl(dart, DART_T8110_ERROR));
	for (word = 0; word < BITS_TO_U32(dart->num_streams); word++) {
		u32 streams = apple_dart_readl(dart, DART_T8110_ERROR_STREAMS + 4 * word);
		u32 exceptions = apple_dart_readl(dart, DART_T8110_EXCEPTION(word));

		len += sysfs_emit_at(buf, len, "error_streams[%u]=%#x exceptions[%u]=%#x\n",
				     word, streams, word, exceptions);
	}
	for (sid = 1; sid < 16; sid++) {
		u32 status;
		u64 addr;

		if (!(dart->managed_sids & BIT(sid)))
			continue;
		status = apple_dart_readl(dart, DART_T8110_ERR_SID_STATUS(sid));
		addr = apple_dart_readl(dart, DART_T8110_EXCEPTION_ADDR_LO(sid)) |
		       (u64)apple_dart_readl(dart, DART_T8110_EXCEPTION_ADDR_HI(sid)) << 32;
		len += sysfs_emit_at(buf, len, "sid%u status=%#x addr=%#llx\n", sid, status, addr);
	}
	spin_unlock_irqrestore(&dart->managed_lock, flags);
	return len;
}
static DEVICE_ATTR_ADMIN_RO(j713_radio_fault_state);

static struct attribute *apple_dart_managed_attrs[] = {
	&dev_attr_j713_radio_fault_state.attr,
	NULL,
};

static const struct attribute_group apple_dart_managed_group = {
	.attrs = apple_dart_managed_attrs,
};

/* Ordinary-stream admission does not authorize a controller-wide reset. */
static int apple_dart_managed_admit(struct apple_dart *dart, bool *init_bypass)
{
	unsigned int sid;
	int idx;
	bool initialize = false;
	u32 reserved_tcr, protect, protect_lock, enabled, command, error, error_mask;

	if (!dart->managed_sids) {
		*init_bypass = false;
		return 0;
	}
	if (dart->hw->type != DART_T8110 || dart->locked || dart->num_streams < 19 ||
	    dart->version < 0x0202)
		return -EINVAL;
	protect = apple_dart_readl(dart, DART_T8110_PROTECT);
	protect_lock = apple_dart_readl(dart, DART_T8110_PROTECT_LOCK);
	enabled = apple_dart_readl(dart, DART_T8110_ENABLE_STREAMS);
	command = apple_dart_readl(dart, DART_T8110_TLB_CMD);
	error = apple_dart_readl(dart, DART_T8110_ERROR);
	error_mask = apple_dart_readl(dart, DART_T8110_ERROR_MASK);
	dev_dbg(dart->dev,
		 "managed radio: PROTECT %#x LOCK %#x ENABLE %#x TLB %#x ERROR %#x MASK %#x\n",
		 protect, protect_lock, enabled, command, error, error_mask);
	/* Preserve global policy; owned-stream quarantine requires unmasked errors. */
	if (error_mask) {
		dev_err(dart->dev, "managed radio requires inherited unmasked errors (mask %#x)\n",
			error_mask);
		return -EBUSY;
	}
	/* LOCK freezes protection policy; ENABLE is not an allocation receipt. */
	if ((protect & DART_T8110_PROTECT_TTBR_TCR) ||
	    (command & DART_T8110_TLB_CMD_BUSY) ||
	    (error & DART_T8110_ERROR_FLAG) || apple_dart_fault_pending(dart))
		return -EBUSY;
	for (idx = 0; idx < BITS_TO_U32(dart->num_streams); idx++) {
		u32 errors = apple_dart_readl(dart, DART_T8110_ERROR_STREAMS + 4 * idx);

		if (errors) {
			dev_err(dart->dev, "inherited error-stream word%d %#x\n", idx, errors);
			return -EBUSY;
		}
	}
	/* A requester can reach an ordinary target through another stream. */
	for (sid = 0; sid < (unsigned int)dart->num_streams; sid++) {
		u32 tcr = apple_dart_readl(dart, DART_TCR(dart, sid));
		u32 target = FIELD_GET(DART_T8110_TCR_REMAP, tcr);

		if ((tcr & DART_T8110_TCR_REMAP_ENABLE) &&
		    (dart->managed_sids & BIT(target))) {
			dev_err(dart->dev, "inherited SID%u remaps into ordinary SID%u\n",
				sid, target);
			return -EBUSY;
		}
	}
	/*
	 * ADT assigns SID16 a static bypass role, independently of radio data.
	 * Once narrowed to its one page by this driver, it stays so.
	 */
	reserved_tcr = apple_dart_readl(dart, DART_TCR(dart, 16));
	if (dart->sid16_ops) {
		if (!apple_dart_managed_sid16_narrowed(dart))
			return -EBUSY;
	} else if (!apple_dart_managed_static_bypass(reserved_tcr)) {
		if (reserved_tcr != dart->hw->tcr_disabled || !dart->supports_bypass)
			return -EBUSY;
		for (idx = 0; idx < dart->hw->ttbr_count; idx++)
			if (apple_dart_readl(dart, DART_TTBR(dart, 16, idx)) &
			    dart->hw->ttbr_valid)
				return -EBUSY;
		initialize = true;
	}
	for (sid = 1; sid < 16; sid++) {
		u32 tcr;

		if (!(dart->managed_sids & BIT(sid)))
			continue;
		tcr = apple_dart_readl(dart, DART_TCR(dart, sid));
		if (tcr != dart->hw->tcr_disabled && tcr != DART_T8110_TCR_TRANSLATE_ENABLE) {
			dev_err(dart->dev, "ordinary SID%u has an inherited active mode\n", sid);
			return -EBUSY;
		}
		for (idx = 0; idx < dart->hw->ttbr_count; idx++)
			if (apple_dart_readl(dart, DART_TTBR(dart, sid, idx)) &
			    dart->hw->ttbr_valid) {
				dev_err(dart->dev, "ordinary SID%u still has a valid root\n", sid);
				return -EBUSY;
			}
	}
	*init_bypass = initialize;
	return 0;
}

/* The host may start its cold link only before any owned root is published. */
int apple_dart_radio_check_idle(struct device *dev)
{
	struct apple_dart *dart;
	unsigned long flags;
	bool init_bypass = false;
	int ret;

	device_lock(dev);
	if (dev->driver != &apple_dart_driver.driver || !device_is_bound(dev)) {
		ret = -EPROBE_DEFER;
		goto out_unlock;
	}
	dart = dev_get_drvdata(dev);
	if (!dart || !READ_ONCE(dart->iommu.ready)) {
		ret = -EPROBE_DEFER;
		goto out_unlock;
	}
	if (dart->managed_sids != (BIT(1) | BIT(2))) {
		ret = -EINVAL;
		goto out_unlock;
	}
	spin_lock_irqsave(&dart->managed_lock, flags);
	ret = dart->managed_failed || apple_dart_fault_pending(dart) ? -EIO :
		apple_dart_managed_admit(dart, &init_bypass);
	if (!ret && init_bypass)
		ret = -EBUSY;
	spin_unlock_irqrestore(&dart->managed_lock, flags);
out_unlock:
	device_unlock(dev);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_dart_radio_check_idle);

static void apple_dart_managed_quarantine_locked(struct apple_dart *dart)
{
	struct apple_dart_stream_map stream = { .dart = dart };
	unsigned int sid;

	lockdep_assert_held(&dart->managed_lock);
	WRITE_ONCE(dart->managed_failed, true);
	for (sid = 1; sid < 16; sid++)
		if (dart->managed_sids & BIT(sid))
			__set_bit(sid, stream.sidmap);
	apple_dart_hw_disable_dma(&stream);
}

static void apple_dart_managed_quarantine(struct apple_dart *dart)
{
	unsigned long flags;

	spin_lock_irqsave(&dart->managed_lock, flags);
	apple_dart_managed_quarantine_locked(dart);
	spin_unlock_irqrestore(&dart->managed_lock, flags);
}

/* ISP streams 4/5/8/9 belong to its secure core. Never reset those roots. */
#define DART_T6050_ISP_HOST_SIDS (BIT(0) | BIT(1) | BIT(6) | BIT(7) | \
				  BIT(10) | BIT(11) | BIT(12))

static void apple_dart_isp_host_enable_errors(struct apple_dart *dart)
{
	if (dart->version >= 0x0202) {
		bool v24 = dart->version >= 0x0204;
		u32 sid_en_reg = v24 ? DART_T8110_V24_ERR_SID_ENABLE(0) :
				 DART_T8110_ERR_SID_ENABLE(0);
		u32 sid_en;

		apple_dart_writel(dart, 0, DART_T8110_V2_ERROR_MASK);
		apple_dart_readl(dart, DART_T8110_V2_ERROR_MASK);
		if (dart->full_errors) {
			apple_dart_writel(dart, U32_MAX,
					  v24 ? DART_T8110_V24_ERR_IRQ_STATUS :
					  DART_T8110_ERR_IRQ_STATUS);
			apple_dart_writel(dart, U32_MAX,
					  v24 ? DART_T8110_V24_ERR_IRQ_ENABLE :
					  DART_T8110_ERR_IRQ_ENABLE);
		}
		sid_en = apple_dart_readl(dart, sid_en_reg);
		apple_dart_writel(dart, sid_en | DART_T6050_ISP_HOST_SIDS,
				  sid_en_reg);
	} else {
		apple_dart_writel(dart, 0, DART_T8110_ERROR_MASK);
	}
}

static int apple_dart_isp_host_reset(struct apple_dart *dart)
{
	const u32 host = DART_T6050_ISP_HOST_SIDS;
	struct apple_dart_stream_map map = { .dart = dart };
	unsigned int sid;
	int ret;

	if (dart->hw->type != DART_T8110 || dart->num_streams != 16 ||
	    dart->locked || apple_dart_is_locked(dart) ||
	    apple_dart_fault_pending(dart))
		return -EBUSY;
	for (sid = 0; sid < 16; sid++)
		if (host & BIT(sid))
			__set_bit(sid, map.sidmap);
	apple_dart_hw_disable_dma(&map);
	apple_dart_hw_clear_all_ttbrs(&map);
	apple_dart_hw_apply_remaps(dart);
	apple_dart_writel(dart,
			  apple_dart_readl(dart, DART_T8110_ENABLE_STREAMS) | host,
			  DART_T8110_ENABLE_STREAMS);
	for (sid = 0; sid < 16; sid++) {
		if (!(host & BIT(sid)))
			continue;
		bitmap_zero(map.sidmap, DART_MAX_STREAMS);
		__set_bit(sid, map.sidmap);
		ret = dart->hw->invalidate_tlb(&map);
		if (ret)
			return ret;
	}
	apple_dart_isp_host_enable_errors(dart);
	return 0;
}

static int apple_dart_hw_reset(struct apple_dart *dart)
{
	struct apple_dart_stream_map stream_map;
	int i;

	if (dart->cold_gen3) {
		stream_map.dart = dart;
		bitmap_zero(stream_map.sidmap, DART_MAX_STREAMS);
		for (i = 0; i < 32; i++)
			if (dart->cold_gen3_sids & BIT(i))
				__set_bit(i, stream_map.sidmap);
		if (dart->cold_gen3_pcie)
			bitmap_set(stream_map.sidmap, 0, 253);
		apple_dart_hw_disable_dma(&stream_map);
		apple_dart_hw_clear_all_ttbrs(&stream_map);
		apple_dart_apply_own_tunables(dart);
		apple_dart_writel(dart, apple_dart_readl(dart, dart->hw->enable_streams) |
				  dart->cold_gen3_sids, dart->hw->enable_streams);
		if (dart->cold_gen3_pcie) {
			/* ADT reserves 253/255 for host transactions, including MSI
			 * writes to AIC. Stream 254 belongs to firmware; preserve it.
			 */
			for (i = 253; i <= 255; i += 2) {
				apple_dart_writel(dart, DART_T8110_TCR_BYPASS_DART,
						  DART_TCR(dart, i));
				__set_bit(i, stream_map.sidmap);
			}
			for (i = 0; i < 8; i++) {
				u32 reg = dart->hw->enable_streams + i * 4;
				u32 enabled = apple_dart_readl(dart, reg);

				enabled |= i == 7 ? (U32_MAX & ~BIT(30)) : U32_MAX;
				apple_dart_writel(dart, enabled, reg);
			}
		}
		return dart->hw->invalidate_tlb(&stream_map);
	}

	if (dart->isp_host)
		return apple_dart_isp_host_reset(dart);
	if (dart->managed_sids || dart->cold_ane)
		return -EBUSY;
	stream_map.dart = dart;
	bitmap_zero(stream_map.sidmap, DART_MAX_STREAMS);
	bitmap_set(stream_map.sidmap, 0, dart->num_streams);

	/* Before the first stream is configured. */
	if (!dart->tunneled && dart->tunables)
		apple_dart_apply_own_tunables(dart);

	apple_dart_hw_disable_dma(&stream_map);
	apple_dart_hw_clear_all_ttbrs(&stream_map);
	apple_dart_hw_apply_remaps(dart);

	/* Streams that bypass translation for good, outside any domain. */
	for_each_set_bit(i, dart->static_bypass, dart->num_streams)
		apple_dart_writel(dart, DART_T8110_TCR_BYPASS_DART, DART_TCR(dart, i));

	/* enable all streams globally since TCR is used to control isolation */
	for (i = 0; i < BITS_TO_U32(dart->num_streams); i++)
		apple_dart_writel(dart, U32_MAX,
				   dart->hw->enable_streams + 4 * i);

	return apple_dart_hw_finish_reset(dart);
}

static int __apple_dart_dcp_domain_flush(struct apple_dart_domain *domain);

/*
 * Borrowed DCP domains have no io-pgtable; their flush ignores the range.
 * On an external display DART only with its power confirmed: -EAGAIN
 * (nothing retired) from sleep until its next confirmed power-up. An
 * internal display DART that its DCP has powered down needs none: nothing
 * is cached, and its power-up flushes every update made before it (they
 * hold the stream's lock, which the power-up takes; apple_dart_host_lock()).
 * A power-up that completed meanwhile confirmed the power in the same step.
 */
/*
 * A hibernation .restore deferred to its display's power-up
 * (apple_dart_restore()): the restoring boot's loader locked the DART again
 * with roots of its own, which hold none of this kernel's tables, and its
 * block may not answer. Until apple_dart_display_restore() nothing reads or
 * writes its registers: a flush has nothing of ours to drop, and a map that
 * would need its live roots fails instead.
 */
static bool apple_dart_restore_deferred(struct apple_dart *dart)
{
	return IS_ENABLED(CONFIG_HIBERNATION) && READ_ONCE(dart->restore_pending);
}

static int apple_dart_dcp_domain_flush(struct apple_dart_domain *domain)
{
	struct apple_dart *dart = domain->dcp->dart;
	int ret;

	/* See apple_dart_restore_deferred(): no register of it is touched. */
	if (apple_dart_restore_deferred(dart))
		return 0;
	if (!apple_dart_pm_get(dart)) {
		if (READ_ONCE(dart->host_off))
			return 0;
		if (!dart->ps_prot || !apple_dart_pm_get(dart))
			return -EAGAIN;
	}
	ret = __apple_dart_dcp_domain_flush(domain);
	apple_dart_pm_put(dart);
	return ret;
}

static int __apple_dart_dcp_domain_flush(struct apple_dart_domain *domain)
{
	struct apple_dart_dcp *dcp = domain->dcp;
	struct apple_dart *dart = dcp->dart;
	struct apple_dart_stream_map stream_map;
	int ret;

	/* Not as adopted: apple_dart_dcp_registers() retired it, saying why. */
	if (!apple_dart_dcp_registers(dcp))
		return -EIO;
	/* SID0 generic DMA is strict: map sync and unmap use the real 0x100 flush. */
	if (dcp->sid == 0)
		return apple_dart_dcp_flush(dcp);
	/* Only the private shared-buffer API can publish SID16 leaves. */
	if (dcp->sid != 23)
		return 0;
	stream_map.dart = dart;
	bitmap_zero(stream_map.sidmap, DART_MAX_STREAMS);
	set_bit(dcp->sid, stream_map.sidmap);
	dma_wmb();
	ret = apple_dart_dcp_invalidate_tlb(&stream_map);
	if (ret)
		apple_dart_dcp_fail(dcp, "domain flush failed: %d", ret);
	return ret;
}

/*
 * A flush that retires unmapped pages: its caller frees them, and their IOVA,
 * once it returns. @err is the first DART that failed to publish or invalidate
 * them; @stuck is one that could not then be shown to have stopped its
 * streams' DMA.
 */
struct apple_dart_retire {
	int err;
	struct apple_dart *stuck;
};

/*
 * Stops the DMA of @stream's streams, which a failed flush left able to reach
 * unmapped pages: their TCRs disabled, whatever their TLBs and tables still
 * hold. Whether every one reads back disabled; a locked DART may not take it.
 */
static bool apple_dart_retire_fence(struct apple_dart_stream_map *stream)
{
	struct apple_dart *dart = stream->dart;
	int sid;

	apple_dart_hw_disable_dma(stream);
	for_each_set_bit(sid, stream->sidmap, dart->num_streams)
		if (apple_dart_readl(dart, DART_TCR(dart, sid)) != dart->hw->tcr_disabled)
			return false;
	return true;
}

/*
 * @stream failed to retire unmapped pages (@ret). If its DART can be reached
 * now (@reachable: powered, its commands not gated), its streams are stopped;
 * otherwise, or if they do not stop, it is stuck.
 */
static void apple_dart_retire_fail(struct apple_dart_retire *retire,
				   struct apple_dart_stream_map *stream, int ret, bool reachable)
{
	if (!retire || !ret)
		return;
	retire->err = retire->err ?: ret;
	if (reachable && apple_dart_retire_fence(stream)) {
		dev_err_ratelimited(stream->dart->dev,
				    "streams %*pbl stopped: unmapped pages not retired: %d\n",
				    (int)stream->dart->num_streams, stream->sidmap, ret);
		return;
	}
	retire->stuck = retire->stuck ?: stream->dart;
}

/*
 * A DART that may still translate unmapped pages, which the caller frees
 * next, and whose streams could not be stopped: as the display sleep's live
 * unmap, stop rather than hand that memory out again.
 */
static void apple_dart_retire_stuck(struct apple_dart *dart, int err)
{
#if IS_ENABLED(CONFIG_APPLE_DART_KUNIT_TEST)
	KUNIT_STATIC_STUB_REDIRECT(apple_dart_retire_stuck, dart, err);
#endif
	panic("%s: unmapped pages not retired (%d) and its streams not stopped; DMA backing retained\n",
	      dev_name(dart->dev), err);
}

/*
 * After a flush that retires unmapped pages: if one failed, the domain takes
 * no mapping any more, and a DART that could not be stopped stops the machine.
 */
static void apple_dart_retire_check(struct apple_dart_domain *domain,
				    struct apple_dart_retire *retire)
{
	if (!retire->err)
		return;
	WRITE_ONCE(domain->retire_failed, true);
	if (retire->stuck)
		apple_dart_retire_stuck(retire->stuck, retire->err);
}

/*
 * @retire, for a flush whose caller frees what was unmapped: a DART that fails
 * to publish or invalidate has its streams stopped, or is stuck. See
 * apple_dart_retire_check().
 */
static int apple_dart_domain_flush_tlb_range(struct apple_dart_domain *domain,
					   bool range, u64 first, u64 last,
					   struct apple_dart_retire *retire)
{
	struct apple_dart_atomic_stream_map *map;
	struct apple_dart_stream_map stream;
	struct io_pgtable_cfg *cfg;
	const u32 op = DART_T8110_TLB_CMD_OP_FLUSH_SID;
	int i, j, ret, published, gate, err = 0;
	u64 start, end;

	if (domain->dcp)
		return apple_dart_dcp_domain_flush(domain);
	cfg = &io_pgtable_ops_to_pgtable(domain->pgtbl_ops)->cfg;

	/*
	 * After an unmap, the caller frees the pages once this returns. Every
	 * DART that can be reached must therefore be invalidated, even if
	 * publishing the page table or powering another DART failed.
	 */
	for_each_stream_map(i, domain, map) {
		unsigned long flags;
		bool dark;

		stream.dart = map->dart;
		for (j = 0; j < BITS_TO_LONGS(stream.dart->num_streams); j++)
			stream.sidmap[j] = atomic_long_read(&map->sidmap[j]);
		if (bitmap_empty(stream.sidmap, stream.dart->num_streams))
			continue;
		if (apple_dart_restore_deferred(stream.dart))
			continue;
		/*
		 * Its display is powered off: publish to memory only. With its streams off
		 * nothing walks the tables, and the TLB is invalidated before they're on.
		 */
		spin_lock_irqsave(&stream.dart->managed_lock, flags);
		dark = stream.dart->display_dark;
		if (dark) {
			stream.dart->display_dark_writers++;
			WRITE_ONCE(stream.dart->display_tlb_stale, true);
		} else {
			stream.dart->display_writers++;
		}
		spin_unlock_irqrestore(&stream.dart->managed_lock, flags);
		if (dark) {
			ret = stream.dart->locked ?
				apple_dart_hw_sync_locked(cfg, &stream, true, false) : 0;
			/* Unpublished, the tables its power-up walks still map them. */
			apple_dart_retire_fail(retire, &stream, ret, false);
			spin_lock_irqsave(&stream.dart->managed_lock, flags);
			stream.dart->display_dark_writers--;
			spin_unlock_irqrestore(&stream.dart->managed_lock, flags);
			err = err ?: ret;
			continue;
		}
		gate = apple_dart_sleep_writer_get(stream.dart);
		if (gate < 0)
			apple_dart_sleep_release_failed();
		/* Closed for its owner's power cycle: likewise, the owner flushes it. */
		if (gate == APPLE_DART_WRITER_CLOSED) {
			ret = stream.dart->locked ?
				apple_dart_hw_sync_locked(cfg, &stream, true, false) : 0;
			apple_dart_retire_fail(retire, &stream, ret, false);
			apple_dart_sleep_writer_put(stream.dart, gate);
			spin_lock_irqsave(&stream.dart->managed_lock, flags);
			stream.dart->display_writers--;
			spin_unlock_irqrestore(&stream.dart->managed_lock, flags);
			err = err ?: ret;
			continue;
		}
		ret = pm_runtime_resume_and_get(stream.dart->dev);
		if (ret < 0) {
			apple_dart_sleep_writer_put(stream.dart, gate);
			spin_lock_irqsave(&stream.dart->managed_lock, flags);
			stream.dart->display_writers--;
			spin_unlock_irqrestore(&stream.dart->managed_lock, flags);
			dev_err_ratelimited(stream.dart->dev,
				"failed to power DART for TLB synchronization: %d\n", ret);
			/* Unpowered by us, its TLB cannot be shown dropped. */
			apple_dart_retire_fail(retire, &stream, ret, false);
			err = err ?: ret;
			continue;
		}
		published = stream.dart->locked ?
			apple_dart_hw_sync_locked(cfg, &stream, true, false) : 0;
		if (published) {
			dev_err_ratelimited(stream.dart->dev,
				"failed to publish host page-table entries: %d\n", published);
			err = err ?: published;
		}
		/* The range registers take the DVA the device issues. */
		start = first + domain->dma_offset;
		end = last + domain->dma_offset;
		if (range && (stream.dart->fw_mirror || stream.dart->fw_handoff) &&
		    stream.dart->version >= 0x0202)
			ret = apple_dart_fw_invalidate(&stream, start, end);
		else if (stream.dart->hw->gen3)
			ret = stream.dart->hw->invalidate_tlb(&stream);
		else if (range && stream.dart->locked && stream.dart->version >= 0x0202)
			ret = apple_dart_t8110_hw_tlb_command_range(&stream, op, true,
								    start, end);
		else
			ret = stream.dart->hw->invalidate_tlb(&stream);
		if (ret && stream.dart->managed_sids)
			apple_dart_managed_quarantine(stream.dart);
		/*
		 * Gated commands mean the DART's sleep list stopped every stream and
		 * flushed its TLB first: nothing translates until a restore. Gated,
		 * its registers are not touched either.
		 */
		apple_dart_retire_fail(retire, &stream,
				       published ?: (ret == -EHOSTDOWN ? 0 : ret),
				       !READ_ONCE(stream.dart->commands_gated));
		pm_runtime_put(stream.dart->dev);
		apple_dart_sleep_writer_put(stream.dart, gate);
		spin_lock_irqsave(&stream.dart->managed_lock, flags);
		stream.dart->display_writers--;
		spin_unlock_irqrestore(&stream.dart->managed_lock, flags);
		err = err ?: ret;
	}
	return err;
}

static void apple_dart_flush_iotlb_all(struct iommu_domain *domain)
{
	struct apple_dart_domain *dart_domain = to_dart_domain(domain);
	struct apple_dart_retire retire = {};
	/* With a flush queue, this retires the unmaps queued until now. */
	bool retiring = domain->type == IOMMU_DOMAIN_DMA_FQ;

	apple_dart_v27_domain_hold(dart_domain);
	(void)apple_dart_domain_flush_tlb_range(dart_domain, false, 0, 0,
						retiring ? &retire : NULL);
	apple_dart_v27_domain_drop(dart_domain);
	apple_dart_retire_check(dart_domain, &retire);
}

static void apple_dart_iotlb_sync(struct iommu_domain *domain,
				  struct iommu_iotlb_gather *gather)
{
	struct apple_dart_domain *dart_domain = to_dart_domain(domain);
	struct apple_dart_retire retire = {};

	apple_dart_v27_domain_hold(dart_domain);
	(void)apple_dart_domain_flush_tlb_range(dart_domain, gather->start <= gather->end,
						gather->start, gather->end, &retire);
	apple_dart_v27_domain_drop(dart_domain);
	apple_dart_retire_check(dart_domain, &retire);
}

static int apple_dart_iotlb_sync_map(struct iommu_domain *domain,
				   unsigned long iova, size_t size)
{
	int ret;

	if (!size || iova + size - 1 < iova)
		return -EINVAL;
	apple_dart_v27_domain_hold(to_dart_domain(domain));
	ret = apple_dart_domain_flush_tlb_range(to_dart_domain(domain), true,
					     iova, iova + size - 1, NULL);
	apple_dart_v27_domain_drop(to_dart_domain(domain));
	return ret;
}

/*
 * The core installs reserved mappings before it attaches the first device,
 * while the attached-stream map is still empty. A locked stream whose
 * firmware root the domain imported keeps its inherited translations from
 * then on, so treat it as part of the domain for firmware lookups.
 */
static bool apple_dart_domain_uses_fw(struct apple_dart_domain *domain, int i,
				      struct apple_dart_atomic_stream_map *map,
				      int sid)
{
	return test_bit(sid, domain->fw_sidmap[i]) ||
	       (atomic_long_read(&map->sidmap[BIT_WORD(sid)]) & BIT_MASK(sid));
}

/*
 * Hardware continues to use every firmware-owned slot. Its entire IOVA
 * span is excluded from Linux allocation, including currently unmapped holes.
 *
 * Linux may still repeat a page the firmware leaf already translates, with
 * the same physical address and protection. That happens when one domain
 * spans several DARTs and only some of them inherited a reserved region:
 * the J700 display subsystem uses disp0 and dispext0, and only disp0 scans
 * out the boot framebuffer. apple_dart_inherited_phys() cannot report the
 * region as mapped for the whole domain, so the core maps it, and the copy
 * must be accepted on disp0 while dispext0 gets it in a vacant slot.
 * apple_dart_publish_root() never writes the firmware slot itself.
 */
static int apple_dart_check_fw_map(struct apple_dart_domain *domain, u64 dva,
				   phys_addr_t paddr, size_t size, int prot)
{
	struct apple_dart_atomic_stream_map *map;
	int i, sid, ret = 0;

	for_each_stream_map(i, domain, map) {
		struct apple_dart *dart = map->dart;
		u32 entries = dart->pgsize / sizeof(u64);
		u32 pgshift = ilog2(dart->pgsize), bits = ilog2(entries);
		unsigned long flags;
		size_t off;

		if (!dart->fw_handoff && !dart->fw_mirror)
			continue;
		/* Its live roots are the loader's until the deferred restore. */
		if (apple_dart_restore_deferred(dart))
			return -EBUSY;
		spin_lock_irqsave(&dart->lock, flags);
		for (off = 0; off < size; off += dart->pgsize) {
			u64 addr = dva + off;

			for (sid = 0; sid < dart->num_streams; sid++) {
				const struct apple_dart_fw_root *fw;
				bool four;
				u64 idx, slot;
				const u64 *live, *owned;

				if (!apple_dart_domain_uses_fw(domain, i, map, sid))
					continue;
				if (!dart->fw_handoff) {
					slot = (addr >> (pgshift + bits)) & (entries - 1);
					idx = addr >> (pgshift + 2 * bits);
					if (idx >= DART_MAX_TTBR)
						continue;
					fw = dart->locked_fw[sid][idx];
					live = dart->locked_ttbr[sid][idx];
					if (!live || !apple_dart_fw_slot_owned(fw, live, slot))
						continue;
					if (!apple_dart_fw_page_matches(dart, fw, slot, addr,
									paddr + off, prot)) {
						ret = -EBUSY;
						goto unlock;
					}
					continue;
				}
				if (READ_ONCE(dart->display_dark))
					four = test_bit(sid, dart->display_tcr_four);
				else
					four = apple_dart_readl(dart, DART_TCR(dart, sid)) &
					       dart->hw->tcr_4level;
				idx = four ? 0 : addr >> (pgshift + 2 * bits);
				slot = (addr >> (pgshift + (four ? 2 : 1) * bits)) &
					(entries - 1);
				if (idx >= DART_MAX_TTBR)
					continue;
				live = dart->locked_ttbr[sid][idx];
				owned = dart->locked_owned[sid][idx];
				if (!live || !apple_dart_fw_slot_foreign(live, owned, slot))
					continue;
				/*
				 * All pages of an inherited slot remain firmware's;
				 * only a page its firmware leaf already maps the
				 * same way may be repeated.
				 */
				fw = dart->locked_fw[sid][idx];
				if (four || !apple_dart_fw_slot_owned(fw, live, slot) ||
				    !apple_dart_fw_page_matches(dart, fw, slot, addr,
								paddr + off, prot)) {
					ret = -EBUSY;
					goto unlock;
				}
			}
		}
 unlock:
		spin_unlock_irqrestore(&dart->lock, flags);
		if (ret)
			return ret;
	}
	return 0;
}

/*
 * What firmware's own retained translations in @domain map @address to, or 0.
 * With @prot_out, also the protection every stream grants (IOMMU_READ and
 * IOMMU_WRITE as the leaves say).
 */
static phys_addr_t
apple_dart_inherited_phys_prot(struct apple_dart_domain *domain, dma_addr_t address,
			       int *prot_out)
{
	struct apple_dart_atomic_stream_map *map;
	phys_addr_t result = 0;
	int granted = IOMMU_READ | IOMMU_WRITE | IOMMU_CACHE;
	int i, sid;

	for_each_stream_map(i, domain, map) {
		struct apple_dart *dart = map->dart;
		unsigned long flags;
		size_t entries = dart->pgsize / sizeof(u64);
		size_t page = (address / dart->pgsize) % entries;
		size_t slot = address / dart->pgsize / entries;

		if (!dart->locked || (!dart->fw_handoff && !dart->fw_mirror))
			return 0;
		spin_lock_irqsave(&dart->lock, flags);
		for (sid = 0; sid < dart->num_streams; sid++) {
			const struct apple_dart_fw_tree *tree;
			struct apple_dart_fw_root *fw;
			phys_addr_t phys = 0;
			int prot;

			if (!apple_dart_domain_uses_fw(domain, i, map, sid))
				continue;
			tree = dart->locked_fw_tree[sid];
			fw = dart->locked_fw[sid][0];
			prot = 0;
			if (tree)
				phys = apple_dart_fw_tree_phys(dart, tree,
							       dart->locked_ttbr[sid][0],
							       address, &prot);
			else if (slot >= entries ||
				 !apple_dart_fw_slot_owned(fw, dart->locked_ttbr[sid][0], slot) ||
				 !apple_dart_fw_leaf_decode(READ_ONCE(fw->leaf[slot][page]),
							    address, &phys, &prot))
				phys = 0;
			if (!phys || (result && result != phys)) {
				spin_unlock_irqrestore(&dart->lock, flags);
				return 0;
			}
			result = phys;
			granted &= prot;
		}
		spin_unlock_irqrestore(&dart->lock, flags);
	}
	if (prot_out)
		*prot_out = result ? granted : 0;
	return result;
}

static phys_addr_t
apple_dart_inherited_phys(struct apple_dart_domain *domain, dma_addr_t address)
{
	return apple_dart_inherited_phys_prot(domain, address, NULL);
}

/*
 * Resolves a DVA a co-processor's firmware names in a request of its own, for
 * a host copy to or from that buffer. Only firmware's retained mappings count:
 * a DVA Linux mapped itself (a framebuffer, an imported or DMA_TO_DEVICE
 * buffer) is refused, so the host never writes what the device may only read.
 * @write requires the leaf to grant writes. -EACCES when refused, -ENXIO when
 * unmapped.
 */
int apple_dart_fw_remote(struct device *dev, dma_addr_t iova, bool write,
			 phys_addr_t *phys)
{
	struct iommu_domain *domain = iommu_get_domain_for_dev(dev);
	struct apple_dart_domain *dart_domain;
	struct io_pgtable_ops *ops;
	struct io_pgtable_cfg *cfg;
	dma_addr_t address;
	phys_addr_t result;
	int prot;

	if (!domain || domain->owner != &apple_dart_iommu_ops)
		return -ENODEV;
	dart_domain = to_dart_domain(domain);
	ops = dart_domain->pgtbl_ops;
	if (dart_domain->dcp || !ops)
		return -ENODEV;
	address = (iova + dart_domain->dma_offset) & dart_domain->mask;
	if (ops->iova_to_phys(ops, address))
		return -EACCES;
	cfg = &io_pgtable_ops_to_pgtable(ops)->cfg;
	if (cfg->apple_dart_cfg.n_levels != 3 && cfg->apple_dart_cfg.n_levels != 4)
		return -ENXIO;
	result = apple_dart_inherited_phys_prot(dart_domain, address, &prot);
	if (!result)
		return -ENXIO;
	if (!(prot & IOMMU_READ) || (write && !(prot & IOMMU_WRITE)))
		return -EACCES;
	*phys = result;
	return 0;
}
EXPORT_SYMBOL_GPL(apple_dart_fw_remote);

/*
 * Memory a co-processor's firmware may share with the host for a CPU mapping: DRAM,
 * at or above the first System RAM (Apple SoCs place every device's registers below
 * it), that isn't System RAM. That leaves the firmware's own carveouts, which the
 * kernel doesn't use or map, and refuses memory the kernel allocates from, which its
 * linear map also covers with other attributes.
 */
static bool apple_dart_fw_phys_shareable(phys_addr_t pa, size_t size)
{
	phys_addr_t page_start, page_end, end;

	if (!pa || !size || check_add_overflow(pa, (phys_addr_t)size, &end) ||
	    end > (phys_addr_t)~(PAGE_SIZE - 1))
		return false;
	page_start = ALIGN_DOWN(pa, PAGE_SIZE);
	page_end = ALIGN(end, PAGE_SIZE);
	return region_intersects(0, page_end, IORESOURCE_SYSTEM_RAM,
				 IORES_DESC_NONE) != REGION_DISJOINT &&
	       region_intersects(page_start, page_end - page_start,
				 IORESOURCE_SYSTEM_RAM,
				 IORES_DESC_NONE) == REGION_DISJOINT;
}

static phys_addr_t apple_dart_fw_range_page(struct device *dev,
					    struct iommu_domain *domain,
					    dma_addr_t iova, unsigned int flags)
{
	phys_addr_t phys = 0;

	/*
	 * On an identity domain iommu_iova_to_phys() returns iova verbatim: skip
	 * APPLE_DART_FW_LINUX there so an unmapped DVA is never treated as a
	 * translation and APPLE_DART_FW_RETAINED is still consulted.
	 */
	if ((flags & APPLE_DART_FW_LINUX) && (domain->type & __IOMMU_DOMAIN_PAGING))
		phys = iommu_iova_to_phys(domain, iova);
	if (!phys && (flags & APPLE_DART_FW_RETAINED) &&
	    apple_dart_fw_remote(dev, iova, false, &phys))
		phys = 0;
	return phys;
}

/*
 * The physical range behind a buffer a co-processor's firmware names by its DVA, for
 * a CPU mapping. @flags chooses what resolves a DVA: APPLE_DART_FW_LINUX, the
 * mappings Linux made (on a paging domain), and APPLE_DART_FW_RETAINED, those the
 * firmware kept from the boot loader (apple_dart_fw_remote()). Every IOMMU page the
 * buffer touches is resolved, at the domain's smallest page and from page boundary
 * to page boundary, as the buffer need not start on one. *@phys is set only when
 * they translate to one contiguous range whose CPU-page-rounded span
 * apple_dart_fw_phys_shareable() accepts. -EINVAL for an empty, wrapping or
 * flagless request, -ENODEV without an IOMMU domain, -ENOENT when its first byte
 * doesn't translate, -ERANGE when a later page lies elsewhere or doesn't translate,
 * -EACCES when the range isn't such memory.
 */
int apple_dart_fw_range(struct device *dev, dma_addr_t iova, size_t size,
			unsigned int flags, phys_addr_t *phys)
{
	struct iommu_domain *domain = iommu_get_domain_for_dev(dev);
	unsigned long pgsize;
	dma_addr_t addr, last;
	phys_addr_t start, phys_last;

	if (!size || !(flags & (APPLE_DART_FW_LINUX | APPLE_DART_FW_RETAINED)) ||
	    check_add_overflow(iova, (dma_addr_t)size - 1, &last))
		return -EINVAL;
	if (!domain)
		return -ENODEV;
	start = apple_dart_fw_range_page(dev, domain, iova, flags);
	if (!start)
		return -ENOENT;
	if (check_add_overflow(start, (phys_addr_t)size - 1, &phys_last))
		return -ERANGE;
	pgsize = domain->pgsize_bitmap ? 1UL << __ffs(domain->pgsize_bitmap) : PAGE_SIZE;
	for (addr = ALIGN_DOWN(iova, pgsize) + pgsize; addr && addr <= last; addr += pgsize)
		if (apple_dart_fw_range_page(dev, domain, addr, flags) !=
		    start + (addr - iova))
			return -ERANGE;
	if (!apple_dart_fw_phys_shareable(start, size))
		return -EACCES;
	*phys = start;
	return 0;
}
EXPORT_SYMBOL_GPL(apple_dart_fw_range);

static phys_addr_t apple_dart_iova_to_phys(struct iommu_domain *domain,
					   dma_addr_t iova)
{
	struct apple_dart_domain *dart_domain = to_dart_domain(domain);
	struct io_pgtable_ops *ops = dart_domain->pgtbl_ops;
	struct io_pgtable_cfg *cfg;
	phys_addr_t phys;
	dma_addr_t address;

	if (dart_domain->dcp)
		return apple_dart_dcp_translate(dart_domain->dcp, iova);
	if (!ops)
		return 0;

	address = (iova + dart_domain->dma_offset) & dart_domain->mask;
	phys = ops->iova_to_phys(ops, address);
	if (phys)
		return phys;
	cfg = &io_pgtable_ops_to_pgtable(ops)->cfg;
	if (cfg->apple_dart_cfg.n_levels != 3 && cfg->apple_dart_cfg.n_levels != 4)
		return 0;
	/* Existing firmware translations need no replacement software mapping. */
	return apple_dart_inherited_phys(dart_domain, address);
}

static int apple_dart_map_pages_unguarded(struct iommu_domain *domain, unsigned long iova,
				phys_addr_t paddr, size_t pgsize,
				size_t pgcount, int prot, gfp_t gfp,
				size_t *mapped)
{
	struct apple_dart_domain *dart_domain = to_dart_domain(domain);
	struct io_pgtable_ops *ops = dart_domain->pgtbl_ops;

	u64 dva;
	int ret;

	if (dart_domain->dcp) {
		/* No publication while iommu_device_register() can still roll back. */
		if (!READ_ONCE(dart_domain->dcp->dart->iommu.ready))
			return -EAGAIN;
		return apple_dart_dcp_map(dart_domain->dcp, iova, paddr, pgsize,
					  pgcount, prot, gfp, mapped);
	}
	if (!ops)
		return -ENODEV;
	if (dart_domain->stream_maps[0].dart &&
	    READ_ONCE(dart_domain->stream_maps[0].dart->managed_failed))
		return -EIO;
	/* Its streams are stopped: see apple_dart_retire_check(). */
	if (READ_ONCE(dart_domain->retire_failed))
		return -EIO;

	dva = (iova + dart_domain->dma_offset) & dart_domain->mask;
	ret = apple_dart_check_fw_map(dart_domain, dva, paddr, pgsize * pgcount,
				      prot);
	if (ret)
		return ret;

	return ops->map_pages(ops, dva, paddr, pgsize, pgcount, prot, gfp,
			      mapped);
}

/* The T6050 display sleep's admission, inside the sleep writer's gate. */
static int apple_dart_map_pages_v27(struct iommu_domain *domain, unsigned long iova,
	phys_addr_t paddr, size_t pgsize, size_t pgcount, int prot, gfp_t gfp, size_t *mapped)
{
	struct apple_dart_domain *dd = to_dart_domain(domain);
	int i, ret;

	for (i = 0; i < MAX_DARTS_PER_DEVICE && dd->stream_maps[i].dart; i++) {
		ret = apple_dart_v27_enter(dd->stream_maps[i].dart, false);
		if (ret) {
			while (i--)
				apple_dart_v27_leave(dd->stream_maps[i].dart);
			*mapped = 0;
			return ret;
		}
	}
	ret = apple_dart_map_pages_unguarded(domain, iova, paddr, pgsize, pgcount, prot, gfp, mapped);
	for (i = 0; i < MAX_DARTS_PER_DEVICE && dd->stream_maps[i].dart; i++)
		apple_dart_v27_leave(dd->stream_maps[i].dart);
	return ret;
}

static int apple_dart_map_pages(struct iommu_domain *domain, unsigned long iova,
		phys_addr_t paddr, size_t pgsize, size_t pgcount, int prot,
		gfp_t gfp, size_t *mapped)
{
	struct apple_dart_domain *cfg = to_dart_domain(domain);
	struct apple_dart *dart = cfg->stream_maps[0].dart;
	int result;
	int gate;

	gate = dart ? apple_dart_sleep_writer_get(dart) : 0;
	if (gate < 0)
		return gate;
	result = apple_dart_map_pages_v27(domain, iova, paddr, pgsize, pgcount,
						prot, gfp, mapped);
	if (dart)
		apple_dart_sleep_writer_put(dart, gate);
	return result;
}

static size_t apple_dart_unmap_pages_unguarded(struct iommu_domain *domain,
				     unsigned long iova, size_t pgsize,
				     size_t pgcount,
				     struct iommu_iotlb_gather *gather)
{
	struct apple_dart_domain *dart_domain = to_dart_domain(domain);
	struct io_pgtable_ops *ops = dart_domain->pgtbl_ops;

	if (dart_domain->dcp)
		return apple_dart_dcp_unmap(dart_domain->dcp, iova, pgsize, pgcount, gather);
	return ops->unmap_pages(ops,
				(iova + dart_domain->dma_offset) &
				dart_domain->mask, pgsize, pgcount,
				gather);
}

/* The T6050 display sleep's admission, inside the sleep writer's gate. */
static size_t apple_dart_unmap_pages_v27(struct iommu_domain *domain,
	unsigned long iova, size_t pgsize, size_t pgcount, struct iommu_iotlb_gather *gather)
{
	struct apple_dart_domain *dd = to_dart_domain(domain);
	bool owned = false;
	size_t unmapped;
	int i, ret;

	for (i = 0; i < MAX_DARTS_PER_DEVICE && dd->stream_maps[i].dart; i++) {
		struct apple_dart *d = dd->stream_maps[i].dart;

		apple_dart_v27_enter(d, true);
		owned |= !!READ_ONCE(d->m5_sleep_owner);
	}
	unmapped = apple_dart_unmap_pages_unguarded(domain, iova, pgsize, pgcount, gather);
	if (owned && unmapped) {
		/* A real unmap, with synchronous retirement before a caller can free
		 * its backing. After stopped+dark, the existing helper safely defers
		 * the flush until restore. Never report success over a failed live
		 * invalidation: that could let the caller reuse DMA-visible memory.
		 */
		ret = apple_dart_domain_flush_tlb_range(dd, false, 0, U64_MAX, NULL);
		if (ret)
			panic("DCP DART live unmap invalidation failed: %d; DMA backing retained", ret);
	}
	for (i = 0; i < MAX_DARTS_PER_DEVICE && dd->stream_maps[i].dart; i++)
		apple_dart_v27_leave(dd->stream_maps[i].dart);
	return unmapped;
}

static size_t apple_dart_unmap_pages(struct iommu_domain *domain, unsigned long iova,
		size_t pgsize, size_t pgcount, struct iommu_iotlb_gather *gather)
{
	struct apple_dart_domain *cfg = to_dart_domain(domain);
	struct apple_dart *dart = cfg->stream_maps[0].dart;
	size_t result;
	int gate;

	gate = dart ? apple_dart_sleep_writer_get(dart) : 0;
	if (gate < 0)
		apple_dart_sleep_release_failed();
	result = apple_dart_unmap_pages_v27(domain, iova, pgsize, pgcount, gather);
	if (dart)
		apple_dart_sleep_writer_put(dart, gate);
	return result;
}

/*
 * Transition a live bypassed MTP DART cleanly into strict translation:
 * TTBRs for @stream_map are already programmed; post them before switching
 * active stream(s) from bypass to translation, apply static stream remaps so
 * remapped sub-streams translate through the same page table, disable every
 * other unused stream so no residual bypass survives, flush all stream TLBs,
 * and unmask error reporting.
 */
static int
apple_dart_narrow_live_mtp_streams(struct apple_dart *dart,
				   struct apple_dart_stream_map *stream_map,
				   int levels)
{
	struct apple_dart_stream_map all_streams = { .dart = dart };
	struct apple_dart_stream_map unused = { .dart = dart };
	unsigned int sid, first_sid;
	int ret;

	first_sid = find_first_bit(stream_map->sidmap, dart->num_streams);
	if (first_sid >= dart->num_streams)
		return -EINVAL;

	/* Post TTBR writes to the DART before flipping TCR out of bypass. */
	wmb();
	(void)apple_dart_readl(dart, DART_TTBR(dart, first_sid, 0));

	apple_dart_hw_enable_translation(stream_map, levels);
	apple_dart_hw_apply_remaps(dart);

	for (sid = 0; sid < dart->num_streams; sid++) {
		if (test_bit(sid, stream_map->sidmap) ||
		    test_bit(sid, dart->remapped))
			continue;
		__set_bit(sid, unused.sidmap);
	}
	if (!bitmap_empty(unused.sidmap, dart->num_streams)) {
		apple_dart_hw_disable_dma(&unused);
		apple_dart_hw_clear_all_ttbrs(&unused);
	}

	bitmap_set(all_streams.sidmap, 0, dart->num_streams);
	ret = dart->hw->invalidate_tlb(&all_streams);
	if (ret)
		return ret;

	if (dart->hw->type == DART_T8110) {
		if (dart->version >= 0x0202) {
			apple_dart_drain_stale_exceptions(dart);
			ret = apple_dart_t8110_v2_unlock(dart);
			if (ret)
				return ret;
		}
		apple_dart_writel(dart, 0, DART_T8110_ERROR_MASK);
		if (dart->full_errors)
			apple_dart_t8110_enable_errors(dart);
	}
	dart->retained_mtp_narrowed = true;
	return 0;
}

static int
apple_dart_setup_translation(struct apple_dart_domain *domain,
			     struct apple_dart_stream_map *stream_map)
{
	int i;
	struct apple_dart *dart = stream_map->dart;
	struct io_pgtable_cfg *pgtbl_cfg =
		&io_pgtable_ops_to_pgtable(domain->pgtbl_ops)->cfg;

	if (dart->cold_ane) {
		if (bitmap_weight(stream_map->sidmap, dart->num_streams) != 1 ||
		    !test_bit(0, stream_map->sidmap))
			return -EPERM;
		apple_dart_writel(dart, apple_dart_readl(dart, dart->hw->enable_streams) | BIT(0),
				  dart->hw->enable_streams);
	} else if (dart->managed_sids) {
		/* Admission owns only ordinary SIDs 1/2, both in the first word. */
		apple_dart_writel(dart, stream_map->sidmap[0] & dart->managed_sids,
				  dart->hw->enable_streams);
	} else {
		/* Other profiles use TCR to control isolation. */
		for (i = 0; i < BITS_TO_U32(dart->num_streams); i++)
			apple_dart_writel(dart, U32_MAX,
					  dart->hw->enable_streams + 4 * i);
	}

	for (i = 0; i < pgtbl_cfg->apple_dart_cfg.n_ttbrs; ++i) {
		u64 ttbr = virt_to_phys(pgtbl_cfg->apple_dart_cfg.ttbr[i]);
		apple_dart_hw_set_ttbr(stream_map, i, ttbr);
	}
	for (; i < stream_map->dart->hw->ttbr_count; ++i)
		apple_dart_hw_clear_ttbr(stream_map, i);

	if (dart->retained_mtp_narrow && !dart->retained_mtp_narrowed)
		return apple_dart_narrow_live_mtp_streams(
			dart, stream_map, pgtbl_cfg->apple_dart_cfg.n_levels);

	apple_dart_hw_enable_translation(stream_map,
					 pgtbl_cfg->apple_dart_cfg.n_levels);
	return dart->hw->invalidate_tlb(stream_map);
}

/* Record the DVA window of @domain for invalidates of @stream_map's streams. */
static void apple_dart_set_locked_window(struct apple_dart_domain *domain,
					 struct apple_dart_stream_map *stream_map)
{
	struct apple_dart *dart = stream_map->dart;
	u64 start = domain->domain.geometry.aperture_start + domain->dma_offset;
	int sid;

	for_each_set_bit(sid, stream_map->sidmap, dart->num_streams)
		WRITE_ONCE(dart->locked_window[sid], start);
}

static int
apple_dart_setup_translation_locked(struct apple_dart_domain *domain,
				    struct apple_dart_stream_map *stream_map)
{
	struct io_pgtable_cfg *cfg = &io_pgtable_ops_to_pgtable(domain->pgtbl_ops)->cfg;
	int i, ret;

	apple_dart_set_locked_window(domain, stream_map);
	for (i = 0; i < cfg->apple_dart_cfg.n_ttbrs; i++) {
		ret = apple_dart_hw_map_locked_ttbr(stream_map, i);
		if (ret)
			goto unmap;
	}
	ret = apple_dart_hw_sync_locked(cfg, stream_map, false, false);
	if (!ret)
		ret = stream_map->dart->hw->invalidate_tlb(stream_map);
	if (!ret)
		return 0;
unmap:
	while (i--)
		apple_dart_hw_unmap_locked_ttbr(stream_map, i);
	return ret;
}

static int apple_dart_dma_window(u64 base, u64 size, u64 *last)
{
	if (!size || check_add_overflow(base, size - 1, last))
		return -EINVAL;
	return 0;
}

static bool apple_dart_dma_window_aligned(u64 base, u64 last, u32 pgsize)
{
	/* An inclusive end has all page-offset bits set, even at U64_MAX. */
	return IS_ALIGNED(base, pgsize) && IS_ALIGNED(~last, pgsize);
}

static bool apple_dart_dma_window_fits_32bit(u64 base, u64 size, u64 offset)
{
	u64 last, translated_last;

	if (apple_dart_dma_window(base, size, &last))
		return false;
	if (check_add_overflow(last, offset, &translated_last))
		return false;
	return translated_last <= DMA_BIT_MASK(32);
}

static bool apple_dart_pciec_iova32(const struct device_node *np)
{
	u64 dma_range[2];
	u64 dma_offset = 0;
	int ret;

	ret = of_property_read_u64(np, "apple,dma-offset", &dma_offset);
	if (ret == -EINVAL)
		dma_offset = 0;
	else if (ret)
		return false;

	ret = of_property_read_u64_array(np, "apple,dma-range", dma_range, 2);
	if (ret == -EINVAL)
		return !dma_offset && of_machine_is_compatible("apple,t8112");
	if (ret)
		return false;

	return apple_dart_dma_window_fits_32bit(dma_range[0], dma_range[1],
						dma_offset);
}

static int apple_dart_pciec_clamp_doorbell(dma_addr_t dma_min,
					   dma_addr_t *dma_max, u32 pgsize)
{
	dma_addr_t limit = SZ_4G - pgsize - 1;

	if (*dma_max > limit)
		*dma_max = limit;
	if (dma_min > *dma_max)
		return -EINVAL;
	return 0;
}

static int __apple_dart_finalize_domain(struct apple_dart_domain *dart_domain,
				      struct apple_dart_master_cfg *cfg)
{
	struct apple_dart *dart = cfg->stream_maps[0].dart;
	struct io_pgtable_cfg pgtbl_cfg;
	/* of_xlate already narrowed this to any consumer apple,dma-range. */
	dma_addr_t dma_min = cfg->dma_min;
	dma_addr_t dma_max = cfg->dma_max;
	u64 translated_max;
	u32 ias;
	int ret = 0;
	int i, j;

	if (dart->pgsize > PAGE_SIZE)
		return -EINVAL;
	if (check_add_overflow((u64)dma_max, (u64)dart->dma_offset,
			       &translated_max))
		return -ERANGE;
	ias = min_t(u32, dart->ias, fls64(translated_max));
	if (!apple_dart_dma_window_aligned(dma_min, dma_max, dart->pgsize))
		return -EINVAL;
	if ((dma_min ^ dma_max) & ~DMA_BIT_MASK(dart->ias))
		return -ERANGE;

	mutex_lock(&dart_domain->init_lock);

	if (dart_domain->finalized) {
		if (dart_domain->dcp && (apple_dart_borrowed_cfg(cfg) != dart_domain->dcp ||
		    READ_ONCE(dart_domain->dcp->failed)))
			ret = -EIO;
		goto done;
	}

	/* A borrowed J713 display stream uses its live root, not an io-pgtable. */
	if (apple_dart_has_borrowed(dart)) {
		struct apple_dart_dcp *dcp = apple_dart_borrowed_cfg(cfg);

		if (!dcp || cfg->stream_maps[1].dart || !dcp->owner || dcp->domain ||
		    READ_ONCE(dcp->failed) ||
		    bitmap_weight(cfg->stream_maps[0].sidmap, dart->num_streams) != 1 ||
		    !test_bit(dcp->sid, cfg->stream_maps[0].sidmap)) {
			ret = -EBUSY;
			goto done;
		}
		dart_domain->dcp = dcp;
		dcp->domain = dart_domain;
		dart_domain->domain.pgsize_bitmap = SZ_16K;
		dart_domain->domain.geometry.aperture_start = DCP_DART_ALIAS;
		dart_domain->domain.geometry.aperture_end = DCP_DART_ALIAS + DCP_DART_APERTURE - 1;
		dart_domain->domain.geometry.force_aperture = true;
		dart_domain->finalized = true;
		goto done;
	}

	/* Reserved mappings may be installed before any device is attached. */
	for (i = 0; i < MAX_DARTS_PER_DEVICE; ++i) {
		dart_domain->stream_maps[i].dart = cfg->stream_maps[i].dart;
		for (j = 0; j < BITS_TO_LONGS(DART_MAX_STREAMS); j++)
			atomic_long_set(&dart_domain->stream_maps[i].sidmap[j], 0);
	}

	pgtbl_cfg = (struct io_pgtable_cfg){
		.pgsize_bitmap = dart->pgsize,
		.ias = ias,
		.oas = dart->oas,
		.coherent_walk = 1,
		.iommu_dev = dart->dev,
	};

	if (dart->cold_gen3 && !dart->cold_gen3_4level) {
		if ((dma_min ^ dma_max) & ~DMA_BIT_MASK(36)) {
			ret = -ERANGE;
			goto done;
		}
		/* Gen3 selects the high DMA window separately from its two-level
		 * 16K page-table indices, as with iBoot's display streams.
		 */
		pgtbl_cfg.ias = 36;
	}

	if (dart->locked) {
		unsigned long *sidmap;
		int sid;
		u32 ttbr;

		/* Locked DARTs can only have a single stream bound */
		sidmap = cfg->stream_maps[0].sidmap;
		sid = find_first_bit(sidmap, dart->num_streams);

		if (sid >= dart->num_streams || bitmap_weight(sidmap, dart->num_streams) != 1) {
			ret = -EINVAL;
			goto done;
		}
		ttbr = apple_dart_readl(dart, DART_TTBR(dart, sid, 0));

		WARN_ON(!(ttbr & dart->hw->ttbr_valid));

		/* If the DART is locked, we need to keep the translation level count. */
		if (dart->hw->tcr_4level && dart->ias > 36) {
			if (apple_dart_readl(dart, DART_TCR(dart, sid)) &
			    dart->hw->tcr_4level) {
				if (ias < 37) {
					dev_dbg(dart->dev, "Expanded to ias=37 due to lock\n");
					pgtbl_cfg.ias = 37;
				}
			} else if (ias > 36) {
				dev_dbg(dart->dev, "Limited to ias=36 due to lock\n");
				pgtbl_cfg.ias = 36;
				if (dma_min == 0 && dma_max == DMA_BIT_MASK(dart->ias)) {
					dma_max = DMA_BIT_MASK(pgtbl_cfg.ias);
				} else if ((dma_min ^ dma_max) & ~DMA_BIT_MASK(36)) {
					dev_err(dart->dev,
						"Invalid DMA range for locked 3-level PT\n");
					ret = -ENOMEM;
					goto done;
				}
			}
		}
	}

	dart_domain->pgtbl_ops = alloc_io_pgtable_ops(dart->hw->fmt, &pgtbl_cfg,
						      &dart_domain->domain);
	if (!dart_domain->pgtbl_ops) {
		ret = -ENOMEM;
		goto done;
	}

	dart_domain->mask = DMA_BIT_MASK(pgtbl_cfg.ias);
	dart_domain->domain.pgsize_bitmap = pgtbl_cfg.pgsize_bitmap;
	dart_domain->domain.geometry.aperture_start = dma_min;
	dart_domain->domain.geometry.aperture_end = dma_max;
	dart_domain->domain.geometry.force_aperture = true;
	dart_domain->dma_offset = dart->dma_offset;

	if (pgtbl_cfg.apple_dart_cfg.n_levels == 3 ||
	    pgtbl_cfg.apple_dart_cfg.n_levels == 4) {
		bool four = pgtbl_cfg.apple_dart_cfg.n_levels == 4;
		struct apple_dart_stream_map *stream;
		int index;

		/*
		 * Make inherited translations visible before core reservation setup.
		 *
		 * A four-level table here means a locked four-level stream (the
		 * lock check above kept its walk depth). Its root is imported
		 * only where firmware's subtrees are recorded (fw_tree): then
		 * iova_to_phys resolves the firmware's own buffers, which a boot
		 * loader re-exports as iommu-addresses when it hands over a
		 * running co-processor, so the core does not copy them into the
		 * root slot firmware holds, and apple_dart_get_fw_resv_regions()
		 * keeps that slot out of IOVA allocation. Without the import the
		 * core's copy lands in that slot and the attach refuses it.
		 */
		for_each_stream_map(i, cfg, stream) {
			if (!stream->dart->locked ||
			    (!stream->dart->fw_handoff && !stream->dart->fw_mirror) ||
			    (four && !stream->dart->fw_tree))
				continue;
			apple_dart_set_locked_window(dart_domain, stream);
			for (index = 0; index < pgtbl_cfg.apple_dart_cfg.n_ttbrs; index++) {
				ret = apple_dart_hw_map_locked_ttbr(stream, index);
				if (ret) {
					free_io_pgtable_ops(dart_domain->pgtbl_ops);
					dart_domain->pgtbl_ops = NULL;
					goto done;
				}
			}
			bitmap_copy(dart_domain->fw_sidmap[i], stream->sidmap,
				    stream->dart->num_streams);
		}
	}

	dart_domain->finalized = true;

done:
	mutex_unlock(&dart_domain->init_lock);
	return ret;
}

static int apple_dart_finalize_domain(struct apple_dart_domain *dart_domain,
	struct apple_dart_master_cfg *cfg)
{
	int ret = apple_dart_v27_cfg_enter(cfg);

	if (ret)
		return ret;
	ret = __apple_dart_finalize_domain(dart_domain, cfg);
	apple_dart_v27_cfg_leave(cfg);
	return ret;
}

static int
apple_dart_mod_streams(struct apple_dart_atomic_stream_map *domain_maps,
		       struct apple_dart_stream_map *master_maps,
		       bool add_streams)
{
	int i, j;

	for (i = 0; i < MAX_DARTS_PER_DEVICE; ++i) {
		if (domain_maps[i].dart != master_maps[i].dart)
			return -EINVAL;
	}

	for (i = 0; i < MAX_DARTS_PER_DEVICE; ++i) {
		if (!domain_maps[i].dart)
			break;
		for (j = 0; j < BITS_TO_LONGS(domain_maps[i].dart->num_streams); j++) {
			if (add_streams)
				atomic_long_or(master_maps[i].sidmap[j],
					       &domain_maps[i].sidmap[j]);
			else
				atomic_long_and(~master_maps[i].sidmap[j],
						&domain_maps[i].sidmap[j]);
		}
	}

	return 0;
}

static int apple_dart_domain_add_streams(struct apple_dart_domain *domain,
					 struct apple_dart_master_cfg *cfg)
{
	return apple_dart_mod_streams(domain->stream_maps, cfg->stream_maps,
				      true);
}

/*
 * Undo a paging attach that failed after it programmed the first @reached of
 * the device's stream maps (the failing one included) with @domain's tables.
 * The IOMMU core keeps a device whose attach failed on @old and may free
 * @domain at once, so none of these streams may go on translating through
 * it. Each goes back to @old where that is the identity domain or a paging
 * domain of this driver, and is blocked otherwise (a first attach has no
 * @old) or when putting @old back fails. A managed DART is quarantined. A
 * locked DART keeps the firmware's roots; apple_dart_domain_free() unmaps
 * them before it frees @domain's tables.
 */
static void apple_dart_attach_paging_undo(struct iommu_domain *domain,
					  struct apple_dart_master_cfg *cfg,
					  int reached, struct iommu_domain *old)
{
	struct apple_dart_domain *old_paging = NULL;
	struct apple_dart_stream_map *stream_map;
	int i;

	if (old && old != domain && old->ops == domain->ops) {
		old_paging = to_dart_domain(old);
		if (!old_paging->finalized || !old_paging->pgtbl_ops || old_paging->dcp)
			old_paging = NULL;
	}

	for_each_stream_map(i, cfg, stream_map) {
		struct apple_dart *dart = stream_map->dart;

		if (i >= reached)
			break;
		if (dart->managed_sids) {
			apple_dart_managed_quarantine(dart);
			continue;
		}
		if (dart->locked || dart->retained_mtp_narrow)
			continue;
		if (old && old->type == IOMMU_DOMAIN_IDENTITY && dart->supports_bypass &&
		    !dart->retained_mtp) {
			apple_dart_hw_enable_bypass(stream_map);
			continue;
		}
		if (old_paging && !apple_dart_setup_translation(old_paging, stream_map))
			continue;
		apple_dart_hw_disable_dma(stream_map);
	}
}

/*
 * Take a failed attach's streams back out of @domain's stream maps, on every
 * DART, so that @domain's invalidations and apple_dart_domain_free() no
 * longer count them. A locked stream the attach reached stays: its firmware
 * root may name @domain's tables, and apple_dart_domain_free() must unmap it
 * before it frees them.
 */
static void apple_dart_attach_paging_drop_streams(struct apple_dart_domain *domain,
						  struct apple_dart_master_cfg *cfg,
						  int reached)
{
	struct apple_dart_stream_map *stream_map;
	int i, j;

	for_each_stream_map(i, cfg, stream_map) {
		struct apple_dart *dart = stream_map->dart;

		if (dart->locked && !dart->managed_sids && i < reached)
			continue;
		for (j = 0; j < BITS_TO_LONGS(dart->num_streams); j++)
			atomic_long_and(~stream_map->sidmap[j],
					&domain->stream_maps[i].sidmap[j]);
	}
}

static int apple_dart_cfg_pm_get(struct apple_dart_master_cfg *cfg)
{
	struct apple_dart_stream_map *stream_map;
	int i, ret;

	for_each_stream_map(i, cfg, stream_map) {
		ret = pm_runtime_resume_and_get(stream_map->dart->dev);
		if (ret < 0) {
			while (--i >= 0)
				pm_runtime_put(cfg->stream_maps[i].dart->dev);
			return ret;
		}
	}
	return 0;
}

static void apple_dart_cfg_pm_put(struct apple_dart_master_cfg *cfg)
{
	struct apple_dart_stream_map *stream_map;
	int i;

	for_each_stream_map(i, cfg, stream_map)
		pm_runtime_put(stream_map->dart->dev);
}

static int apple_dart_attach_dev_paging_unguarded(struct iommu_domain *domain,
					struct device *dev,
					struct iommu_domain *old)
{
	int ret, i, reached = 0;
	struct apple_dart_stream_map *stream_map;
	struct apple_dart_master_cfg *cfg = dev_iommu_priv_get(dev);
	struct apple_dart_domain *dart_domain = to_dart_domain(domain);
	bool streams_added = false;

	for_each_stream_map(i, cfg, stream_map)
		if (stream_map->dart->live_mtp)
			return -EBUSY;

	ret = apple_dart_cfg_pm_get(cfg);
	if (ret)
		return ret;

	ret = apple_dart_finalize_domain(dart_domain, cfg);
	if (ret)
		goto err;

	/* Live root is already validated and borrowed; attach must not publish it. */
	if (dart_domain->dcp)
		goto err;

	ret = apple_dart_domain_add_streams(dart_domain, cfg);
	if (ret)
		goto err;
	streams_added = true;

	for_each_stream_map(i, cfg, stream_map) {
		/* From here this stream map may name @domain's tables. */
		reached = i + 1;
		if (stream_map->dart->managed_sids) {
			struct apple_dart *dart = stream_map->dart;
			unsigned long flags;

			spin_lock_irqsave(&dart->managed_lock, flags);
			if (dart->managed_failed)
				ret = -EIO;
			else
				ret = apple_dart_setup_translation(dart_domain, stream_map);
			if (ret)
				apple_dart_managed_quarantine_locked(dart);
			spin_unlock_irqrestore(&dart->managed_lock, flags);
			if (ret)
				goto err;
		} else if (!stream_map->dart->locked) {
			ret = apple_dart_setup_translation(dart_domain, stream_map);
			if (ret)
				goto err;
		} else {
			ret = apple_dart_setup_translation_locked(dart_domain, stream_map);
			if (ret)
				goto err;
		}
	}

err:
	if (ret) {
		apple_dart_attach_paging_undo(domain, cfg, reached, old);
		if (streams_added)
			apple_dart_attach_paging_drop_streams(dart_domain, cfg, reached);
	}
	apple_dart_cfg_pm_put(cfg);
	return ret;
}

/* The T6050 display sleep's admission, inside the sleep writer's gate. */
static int apple_dart_attach_dev_paging_v27(struct iommu_domain *domain, struct device *dev, struct iommu_domain *old)
{
	struct apple_dart_master_cfg *cfg = dev_iommu_priv_get(dev);
	int ret = apple_dart_v27_cfg_enter(cfg);

	if (ret)
		return ret;
	ret = apple_dart_attach_dev_paging_unguarded(domain, dev, old);
	apple_dart_v27_cfg_leave(cfg);
	return ret;
}

static int apple_dart_attach_dev_paging(struct iommu_domain *domain, struct device *dev,
		struct iommu_domain *old)
{
	struct apple_dart_master_cfg *cfg = dev_iommu_priv_get(dev);
	struct apple_dart *dart = cfg->stream_maps[0].dart;
	int result;
	int gate;

	gate = dart ? apple_dart_sleep_writer_get(dart) : 0;
	if (gate < 0)
		return gate;
	/* These write the stream registers of a DART that is powered down. */
	if (gate == APPLE_DART_WRITER_CLOSED) {
		apple_dart_sleep_writer_put(dart, gate);
		return -EBUSY;
	}
	result = apple_dart_attach_dev_paging_v27(domain, dev, old);
	if (dart)
		apple_dart_sleep_writer_put(dart, gate);
	return result;
}

static int apple_dart_attach_dev_identity_unguarded(struct iommu_domain *domain,
					  struct device *dev,
					  struct iommu_domain *old)
{
	struct apple_dart_master_cfg *cfg = dev_iommu_priv_get(dev);
	struct apple_dart_stream_map *stream_map;
	int i, ret;

	if (!cfg->supports_bypass || cfg->stream_maps[0].dart->managed_sids ||
	    cfg->stream_maps[0].dart->retained_mtp_narrow)
		return -EINVAL;

	if (cfg->locked)
		return -EINVAL;

	ret = apple_dart_cfg_pm_get(cfg);
	if (ret)
		return ret;

	for_each_stream_map(i, cfg, stream_map)
		if (!stream_map->dart->retained_mtp)
			apple_dart_hw_enable_bypass(stream_map);

	apple_dart_cfg_pm_put(cfg);
	return 0;
}

/* The T6050 display sleep's admission, inside the sleep writer's gate. */
static int apple_dart_attach_dev_identity_v27(struct iommu_domain *domain, struct device *dev, struct iommu_domain *old)
{
	struct apple_dart_master_cfg *cfg = dev_iommu_priv_get(dev);
	int ret = apple_dart_v27_cfg_enter(cfg);

	if (ret)
		return ret;
	ret = apple_dart_attach_dev_identity_unguarded(domain, dev, old);
	apple_dart_v27_cfg_leave(cfg);
	return ret;
}

static int apple_dart_attach_dev_identity(struct iommu_domain *domain, struct device *dev,
		struct iommu_domain *old)
{
	struct apple_dart_master_cfg *cfg = dev_iommu_priv_get(dev);
	struct apple_dart *dart = cfg->stream_maps[0].dart;
	int result;
	int gate;

	gate = dart ? apple_dart_sleep_writer_get(dart) : 0;
	if (gate < 0)
		return gate;
	/* These write the stream registers of a DART that is powered down. */
	if (gate == APPLE_DART_WRITER_CLOSED) {
		apple_dart_sleep_writer_put(dart, gate);
		return -EBUSY;
	}
	result = apple_dart_attach_dev_identity_v27(domain, dev, old);
	if (dart)
		apple_dart_sleep_writer_put(dart, gate);
	return result;
}

static const struct iommu_domain_ops apple_dart_identity_ops = {
	.attach_dev = apple_dart_attach_dev_identity,
};

static struct iommu_domain apple_dart_identity_domain = {
	.type = IOMMU_DOMAIN_IDENTITY,
	.ops = &apple_dart_identity_ops,
};

static int apple_dart_attach_dev_blocked_unguarded(struct iommu_domain *domain,
					 struct device *dev,
					 struct iommu_domain *old)
{
	struct apple_dart_master_cfg *cfg = dev_iommu_priv_get(dev);
	struct apple_dart_stream_map *stream_map;
	int i, ret;

	for_each_stream_map(i, cfg, stream_map)
		if (stream_map->dart->live_mtp)
			return -EBUSY;

	if (cfg->locked)
		return -EINVAL;

	ret = apple_dart_cfg_pm_get(cfg);
	if (ret)
		return ret;

	for_each_stream_map(i, cfg, stream_map)
		apple_dart_hw_disable_dma(stream_map);

	apple_dart_cfg_pm_put(cfg);
	return 0;
}

/* The T6050 display sleep's admission, inside the sleep writer's gate. */
static int apple_dart_attach_dev_blocked_v27(struct iommu_domain *domain, struct device *dev, struct iommu_domain *old)
{
	struct apple_dart_master_cfg *cfg = dev_iommu_priv_get(dev);
	int ret = apple_dart_v27_cfg_enter(cfg);

	if (ret)
		return ret;
	ret = apple_dart_attach_dev_blocked_unguarded(domain, dev, old);
	apple_dart_v27_cfg_leave(cfg);
	return ret;
}

static int apple_dart_attach_dev_blocked(struct iommu_domain *domain, struct device *dev,
		struct iommu_domain *old)
{
	struct apple_dart_master_cfg *cfg = dev_iommu_priv_get(dev);
	struct apple_dart *dart = cfg->stream_maps[0].dart;
	int result;
	int gate;

	gate = dart ? apple_dart_sleep_writer_get(dart) : 0;
	if (gate < 0)
		return gate;
	/* These write the stream registers of a DART that is powered down. */
	if (gate == APPLE_DART_WRITER_CLOSED) {
		apple_dart_sleep_writer_put(dart, gate);
		return -EBUSY;
	}
	result = apple_dart_attach_dev_blocked_v27(domain, dev, old);
	if (dart)
		apple_dart_sleep_writer_put(dart, gate);
	return result;
}

static const struct iommu_domain_ops apple_dart_blocked_ops = {
	.attach_dev = apple_dart_attach_dev_blocked,
};

static struct iommu_domain apple_dart_blocked_domain = {
	.type = IOMMU_DOMAIN_BLOCKED,
	.ops = &apple_dart_blocked_ops,
};

static void apple_dart_free_master(struct apple_dart_master_cfg *cfg)
{
	struct apple_dart_stream_map *stream_map;
	int i;

	for_each_stream_map(i, cfg, stream_map)
		apple_dart_v27_client_remove(stream_map);
	kfree(cfg);
}

static bool apple_dart_consumer_manages_rpm(struct device *dev)
{
	return dev->of_node &&
	       (of_device_is_compatible(dev->of_node, "apple,prores") ||
		of_device_is_compatible(dev->of_node, "apple,t8140-prores"));
}

static u32 apple_dart_consumer_link_flags(struct device *dev,
					  const struct apple_dart *dart)
{
	u32 flags = DL_FLAG_PM_RUNTIME;

	if (dart->isp_host)
		return flags;

	flags |= DL_FLAG_AUTOREMOVE_SUPPLIER;

	/*
	 * ProRes engines (apple-prores) always manage runtime PM themselves
	 * and may intentionally refuse probe with -ENODEV (e.g. standalone
	 * apr1 when its optional init firmware is absent). Omit
	 * DL_FLAG_RPM_ACTIVE so an unbound ProRes consumer cannot permanently
	 * hold its DART, ps_prores, and parent SoC fabric powered on.
	 */
	if (!apple_dart_consumer_manages_rpm(dev))
		flags |= DL_FLAG_RPM_ACTIVE;

	return flags;
}

static struct iommu_device *apple_dart_probe_device(struct device *dev)
{
	struct apple_dart_master_cfg *cfg = dev_iommu_priv_get(dev);
	struct apple_dart_stream_map *stream_map;
	int i, ret;

	if (!dev_iommu_fwspec_get(dev) || !cfg)
		return ERR_PTR(-ENODEV);

	if (apple_dart_has_borrowed(cfg->stream_maps[0].dart)) {
		struct apple_dart_dcp *borrowed = apple_dart_borrowed_cfg(cfg);

		ret = -EINVAL;
		/* An external display DART's registers only inside a use. */
		if (borrowed && !apple_dart_pm_get(borrowed->dart)) {
			ret = -EAGAIN;
		} else if (borrowed) {
			ret = apple_dart_dcp_validate(borrowed, dev);
			apple_dart_pm_put(borrowed->dart);
		}
		if (ret)
			goto err_free_cfg;
	}

	/*
	 * ISP host DARTs rely on their runtime-PM-enabled consumer rather than
	 * DL_FLAG_RPM_ACTIVE at IOMMU probe so a failed link cannot pin
	 * ps_isp_sys. Use persistent managed DL_FLAG_PM_RUNTIME links (without
	 * DL_FLAG_STATELESS or DL_FLAG_AUTOREMOVE_*) so the driver core
	 * enforces consumer-before-supplier unbind ordering across all ISP
	 * DARTs and keeps the link dormant if a secondary DART unbinds; driver
	 * core owns managed link lifetime on registered consumers (calling
	 * device_link_del()/device_link_remove() WARNs in device_link_put_kref),
	 * so return -ENODEV on link failure and let driver core purge links on
	 * device unregistration while apple-isp defers probe if its IOMMU
	 * domain is missing.
	 */
	for_each_stream_map(i, cfg, stream_map) {
		u32 flags = apple_dart_consumer_link_flags(dev, stream_map->dart);

		if (!device_link_add(dev, stream_map->dart->dev, flags) &&
		    stream_map->dart->isp_host) {
			ret = -ENODEV;
			goto err_free_cfg;
		}
	}

	return &cfg->stream_maps[0].dart->iommu;

err_free_cfg:
	dev_iommu_priv_set(dev, NULL);
	apple_dart_free_master(cfg);
	return ERR_PTR(ret);
}

static void apple_dart_release_device(struct device *dev)
{
	int i, j, ret;
	struct apple_dart_stream_map *stream_map;
	struct apple_dart_master_cfg *cfg = dev_iommu_priv_get(dev);

	for_each_stream_map(j, cfg, stream_map) {
		int gate;

		if (READ_ONCE(stream_map->dart->sleep_record))
			apple_dart_sleep_release_failed();
		/* Borrowed display roots stay exactly as the DCP left them. */
		if (!stream_map->dart->locked || apple_dart_has_borrowed(stream_map->dart))
			continue;
		/* A DART closed for its owner's power cycle keeps its registers until then. */
		gate = apple_dart_sleep_writer_get(stream_map->dart);
		if (gate < 0)
			continue;
		if (gate == APPLE_DART_WRITER_CLOSED) {
			apple_dart_sleep_writer_put(stream_map->dart, gate);
			continue;
		}
		ret = pm_runtime_resume_and_get(stream_map->dart->dev);
		if (ret < 0) {
			apple_dart_sleep_writer_put(stream_map->dart, gate);
			dev_err_ratelimited(stream_map->dart->dev,
				"failed to power DART for consumer release: %d\n", ret);
			continue;
		}
		for (i = 0; i < stream_map->dart->hw->ttbr_count; ++i)
			apple_dart_hw_unmap_locked_ttbr(stream_map, i);
		(void)stream_map->dart->hw->invalidate_tlb(stream_map);
		pm_runtime_put(stream_map->dart->dev);
		apple_dart_sleep_writer_put(stream_map->dart, gate);
	}

	apple_dart_free_master(cfg);
}

static struct iommu_domain *apple_dart_domain_alloc_paging(struct device *dev)
{
	struct apple_dart_domain *dart_domain;

	dart_domain = kzalloc_obj(*dart_domain);
	if (!dart_domain)
		return NULL;

	mutex_init(&dart_domain->init_lock);

	if (dev) {
		struct apple_dart_master_cfg *cfg = dev_iommu_priv_get(dev);
		int ret;

		ret = apple_dart_finalize_domain(dart_domain, cfg);
		if (ret) {
			kfree(dart_domain);
			return ERR_PTR(ret);
		}
	}
	return &dart_domain->domain;
}

static void apple_dart_domain_free(struct iommu_domain *domain)
{
	struct apple_dart_domain *dart_domain = to_dart_domain(domain);
	struct apple_dart_atomic_stream_map *map;
	struct apple_dart_stream_map stream;
	int i, j, idx, ret, gate;

	for (i = 0; i < MAX_DARTS_PER_DEVICE && dart_domain->stream_maps[i].dart; i++)
		if (READ_ONCE(dart_domain->stream_maps[i].dart->m5_sleep_owner)) {
			WRITE_ONCE(dart_domain->stream_maps[i].dart->v27_lost, true);
			return; /* real domain backing retained, never a fake unmap */
		}
	if (dart_domain->dcp) {
		/* Registration rollback: no consumer could publish host DMA yet. */
		if (!READ_ONCE(dart_domain->dcp->dart->iommu.ready)) {
			dart_domain->dcp->domain = NULL;
			kfree(dart_domain);
			return;
		}
		dev_info(dart_domain->dcp->dart->dev, "Pinning DCP domain until reboot\n");
		return;
	}
	for_each_stream_map(i, dart_domain, map) {
		if (map->dart->managed_sids || READ_ONCE(map->dart->sleep_record))
			return;
		if (!map->dart->locked)
			continue;
		stream.dart = map->dart;
		for (j = 0; j < BITS_TO_LONGS(stream.dart->num_streams); j++)
			stream.sidmap[j] = atomic_long_read(&map->sidmap[j]);
		if (bitmap_empty(stream.sidmap, stream.dart->num_streams))
			continue;
		/* Its owner restores these roots from its copy: keep the tables they name. */
		gate = apple_dart_sleep_writer_get(stream.dart);
		if (gate < 0)
			return;
		if (gate == APPLE_DART_WRITER_CLOSED) {
			apple_dart_sleep_writer_put(stream.dart, gate);
			return;
		}
		j = pm_runtime_resume_and_get(stream.dart->dev);
		if (j < 0) {
			apple_dart_sleep_writer_put(stream.dart, gate);
			dev_err_ratelimited(stream.dart->dev,
				"retaining page tables after power failure: %d\n", j);
			return;
		}
		ret = 0;
		for (idx = 0; idx < stream.dart->hw->ttbr_count; idx++) {
			j = apple_dart_hw_unmap_locked_ttbr(&stream, idx);
			ret = ret ?: j;
		}
		j = stream.dart->hw->invalidate_tlb(&stream);
		ret = ret ?: j;
		pm_runtime_put(stream.dart->dev);
		apple_dart_sleep_writer_put(stream.dart, gate);
		/*
		 * Do not free page tables that hardware may still cache, also
		 * when a consumer release or an attach rollback retired the root.
		 */
		ret = ret ?: apple_dart_retire_error(&stream);
		if (ret) {
			dev_err_ratelimited(stream.dart->dev,
				"retaining page tables after TLB invalidation failure: %d\n", ret);
			return;
		}
	}
	free_io_pgtable_ops(dart_domain->pgtbl_ops);
	kfree(dart_domain);
}

static int apple_dart_validate_dma_window(struct device *dev,
					  const struct apple_dart *dart,
					  dma_addr_t dma_min, dma_addr_t length,
					  dma_addr_t *dma_max)
{
	if (!length)
		return -EINVAL;
	if (!IS_ALIGNED(dma_min, dart->pgsize) || !IS_ALIGNED(length, dart->pgsize)) {
		dev_err(dev, "Unaligned DMA window %pad, %pad (0x%x)\n",
			&dma_min, &length, dart->pgsize);
		return -EINVAL;
	}
	if (check_add_overflow(dma_min, length - 1, dma_max)) {
		dev_err(dev, "DMA window length (%pad) overflows range for start %pad\n",
			&length, &dma_min);
		return -EINVAL;
	}

	/* High bits may select an alias, but the window must fit within it. */
	if ((dma_min ^ *dma_max) & ~DMA_BIT_MASK(dart->ias)) {
		dev_err(dev, "Invalid DMA window for ias=%d\n", dart->ias);
		return -EINVAL;
	}
	return 0;
}

/*
 * Work out the DMA window of one "iommus" specifier. One cell is the stream
 * ID alone and keeps the window of the DART node. Five cells add the 64-bit
 * start and length of the window that the device uses. A consumer's
 * apple,dma-range narrows either window: its bits above the DART's ias pick
 * the alias the consumer uses, and its low bits are intersected with the
 * stream's own window, masked the same way. The DART translates only the low
 * bits, so an address outside the stream's window must never be handed out.
 */
static int apple_dart_parse_dma_window(struct device *dev,
				       const struct apple_dart *dart,
				       const struct of_phandle_args *args,
				       dma_addr_t *dma_min,
				       dma_addr_t *dma_max)
{
	dma_addr_t length, consumer_max, low_min, low_max;
	u64 mask = DMA_BIT_MASK(dart->ias);
	u64 window[2];
	int ret;

	if (args->args_count != 1 && args->args_count != 5)
		return -EINVAL;
	*dma_min = dart->dma_min;
	*dma_max = dart->dma_max;

	if (args->args_count == 5) {
		if (*dma_min != 0 || *dma_max != DMA_BIT_MASK(dart->ias))
			dev_err(dev, "still using legacy \"apple,dma-range\" property\n");
		*dma_min = ((dma_addr_t)args->args[1] << 32) | args->args[2];
		length = ((dma_addr_t)args->args[3] << 32) | args->args[4];
		ret = apple_dart_validate_dma_window(dev, dart, *dma_min, length, dma_max);
		if (ret)
			return ret;
	}

	/* Narrow to the consumer aperture before intersecting its DART windows. */
	if (!of_property_present(dev->of_node, "apple,dma-range"))
		return 0;
	ret = of_property_read_u64_array(dev->of_node, "apple,dma-range",
					window, ARRAY_SIZE(window));
	if (ret)
		return ret;
	ret = apple_dart_validate_dma_window(dev, dart, window[0], window[1],
					     &consumer_max);
	if (ret)
		return ret;

	low_min = max(window[0] & mask, *dma_min & mask);
	low_max = min(consumer_max & mask, *dma_max & mask);
	if (low_min > low_max) {
		dev_err(dev, "DMA window %#llx..%#llx does not overlap stream window %pad..%pad\n",
			window[0], (u64)consumer_max, dma_min, dma_max);
		return -EINVAL;
	}
	*dma_min = (window[0] & ~mask) | low_min;
	*dma_max = (window[0] & ~mask) | low_max;
	return 0;
}

static int apple_dart_configure_stream(struct device *dev, struct apple_dart *dart,
				       const struct of_phandle_args *args)
{
	struct apple_dart_master_cfg *cfg = dev_iommu_priv_get(dev);
	struct apple_dart_stream_map *map;
	dma_addr_t dma_min, dma_max;
	int i, ret;
	u32 sid;

	ret = apple_dart_parse_dma_window(dev, dart, args, &dma_min, &dma_max);
	if (ret)
		return ret;

	sid = args->args[0];
	if (sid >= dart->num_streams)
		return -EINVAL;
	if (dart->cold_gen3 && (dart->cold_gen3_pcie ? sid >= 253 :
	    (sid >= 32 || !(dart->cold_gen3_sids & BIT(sid)))))
		return -EPERM;
	if (dart->isp_host && sid != 0 && sid != 12)
		return -EINVAL;
	if (dart->cold_ane && sid != 0)
		return -EPERM;
	if (dart->managed_sids &&
	    (!sid || sid >= 16 || !(dart->managed_sids & BIT(sid))))
		return -EINVAL;
	if (apple_dart_has_borrowed(dart) &&
	    (!apple_dart_borrowed_sid(dart, sid) ||
	     (cfg && cfg->stream_maps[0].dart)))
		return -EINVAL;

	if (!cfg) {
		cfg = kzalloc_obj(*cfg);
		if (!cfg)
			return -ENOMEM;
		cfg->supports_bypass = true;
		dev_iommu_priv_set(dev, cfg);
	} else {
		struct apple_dart *first = cfg->stream_maps[0].dart;

		if (first->pgsize != dart->pgsize || first->ias != dart->ias)
			return -EINVAL;
		if (dma_min >= cfg->dma_max || cfg->dma_min >= dma_max) {
			dev_err(dev, "non-overlapping DMA windows: %pad..%pad, %pad..%pad\n",
				&dma_min, &dma_max, &cfg->dma_min, &cfg->dma_max);
			return -EINVAL;
		}
		dma_min = max(dma_min, cfg->dma_min);
		dma_max = min(dma_max, cfg->dma_max);
	}

	for (i = 0; i < MAX_DARTS_PER_DEVICE; i++) {
		map = &cfg->stream_maps[i];
		if (!map->dart || map->dart == dart)
			break;
	}
	if (i == MAX_DARTS_PER_DEVICE)
		return -EINVAL;

	ret = apple_dart_v27_publish(dart, map, dev, sid, !map->dart);
	if (ret)
		return ret;

	cfg->dma_min = dma_min;
	cfg->dma_max = dma_max;
	cfg->supports_bypass &= dart->supports_bypass && !dart->managed_sids && !dart->cold_ane;
	cfg->locked |= dart->locked;
	return 0;
}

static int apple_dart_of_xlate(struct device *dev,
			       const struct of_phandle_args *args)
{
	struct platform_device *pdev = of_find_device_by_node(args->np);
	struct apple_dart *dart;
	int ret = -ENODEV;

	if (pdev) {
		dart = platform_get_drvdata(pdev);
		if (dart)
			ret = apple_dart_configure_stream(dev, dart, args);
		put_device(&pdev->dev);
	}

	/* The OF core drops the whole specifier list without a release on error. */
	if (ret && dev_iommu_priv_get(dev)) {
		apple_dart_free_master(dev_iommu_priv_get(dev));
		dev_iommu_priv_set(dev, NULL);
	}
	return ret;
}

#if IS_ENABLED(CONFIG_APPLE_DART_J713_DCP)
/*
 * The check, inside a use of the DART's registers (on an external display
 * DART, apple_dart_pm_get() by the caller).
 */
static int __apple_dart_dcp_check(struct device *dev)
{
	struct iommu_domain *domain = iommu_get_domain_for_dev(dev);
	struct apple_dart_domain *dd;
	struct apple_dart_dcp *dcp;
	unsigned long flags;
	bool drift = false;
	int ret;

	if (!domain || domain->owner != &apple_dart_iommu_ops || !iommu_is_dma_domain(domain))
		return -ENODEV;
	dd = to_dart_domain(domain);
	if (!dd->dcp || dd->dcp->owner != dev || dd->dcp->domain != dd ||
	    !READ_ONCE(dd->dcp->dart->iommu.ready))
		return -ENODEV;
	if (READ_ONCE(dd->dcp->failed))
		return -EIO;
	dcp = dd->dcp;
	if (!apple_dart_dcp_registers(dcp))
		goto failed;
	spin_lock_irqsave(&dcp->lock, flags);
	for (unsigned int i = 0; i < DCP_DART_ENTRIES; i++) {
		if (READ_ONCE(dcp->root[i]) != READ_ONCE(dcp->entry[i])) {
			drift = true;
			break;
		}
		/* SID23 may update leaves under an inherited, stable root. Check
		 * their physical ownership too, not just known firmware segments.
		 */
		if (dcp->sid == 23 && test_bit(i, dcp->foreign) && dcp->table[i])
			for (unsigned int j = 0; j < DCP_DART_ENTRIES; j++)
				if (!apple_dart_dcp_leaf_safe(dcp, READ_ONCE(dcp->table[i][j]))) {
					drift = true;
					break;
				}
		if (drift)
			break;
	}
	spin_unlock_irqrestore(&dcp->lock, flags);
	if (drift)
		goto failed;
	ret = apple_dart_dcp_validate(dcp, dev);
	if (ret)
		goto failed;
	return 0;
failed:
	/* On an external display DART, both frontends: the DART is retired. */
	if (dcp->dart->dispext)
		apple_dart_fail_borrowed(dcp->dart, "check: %s", drift ? "a root or leaf changed" :
					 "registers or ownership not as adopted");
	else
		apple_dart_dcp_fail(dcp, "check: %s", drift ? "a root or leaf changed" :
				    "registers or ownership not as adopted");
	return -EIO;
}

/*
 * On an external display DART, only with its power confirmed (a use of its
 * registers): -EAGAIN, nothing retired, from sleep until its firmware's next
 * confirmed power-up.
 */
int apple_dart_dcp_check(struct device *dev)
{
	struct iommu_domain *domain = iommu_get_domain_for_dev(dev);
	struct apple_dart *dart;
	int ret;

	if (!domain || domain->owner != &apple_dart_iommu_ops || !to_dart_domain(domain)->dcp)
		return __apple_dart_dcp_check(dev);
	dart = to_dart_domain(domain)->dcp->dart;
	if (!apple_dart_pm_get(dart))
		return -EAGAIN;
	ret = __apple_dart_dcp_check(dev);
	apple_dart_pm_put(dart);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_dart_dcp_check);

int apple_dart_dcp_check_buffer(struct device *dev, dma_addr_t iova, size_t size)
{
	struct apple_dart_domain *dd;
	struct apple_dart_dcp *dcp;
	u64 end;
	int ret = apple_dart_dcp_check(dev);

	if (ret)
		return ret;
	if (size > SZ_16M || !dcp_dart_contains(DCP_DART_ALIAS,
			DCP_DART_ALIAS + DCP_DART_APERTURE, iova, size))
		return -EINVAL;
	dd = to_dart_domain(iommu_get_domain_for_dev(dev));
	dcp = dd->dcp;
	if (dcp->sid != 23)
		return -ENODEV;
	end = iova + size;
	for (u64 page = iova & ~(DCP_DART_PAGE - 1); page < end; page += DCP_DART_PAGE) {
		unsigned int root = (page >> 25) & 2047;
		unsigned int leaf = (page >> 14) & 2047;

		/* A readable firmware TEXT mapping is never writable RTKit shared memory. */
		if (!apple_dart_dcp_translate(dcp, page) || !test_bit(root, dcp->foreign) ||
		    !dcp_dart_pte_full_rw(READ_ONCE(dcp->table[root][leaf]), true)) {
			apple_dart_dcp_fail(dcp, "buffer at %llx is not writable shared memory",
					    page);
			return -EACCES;
		}
	}
	return 0;
}
EXPORT_SYMBOL_GPL(apple_dart_dcp_check_buffer);

void *apple_dart_dcp_alloc(struct device *dev, size_t size, dma_addr_t *dva)
{
	struct apple_dart_dcp_allocation *allocation;
	struct apple_dart_domain *dd;
	struct apple_dart_dcp *dcp;
	unsigned int root, count, allocated = 0;
	bool coherent = dev_is_dma_coherent(dev);
	int prot = IOMMU_READ | IOMMU_WRITE | (coherent ? IOMMU_CACHE : 0);
	int ret = apple_dart_dcp_check(dev);
	void *result;

	if (ret)
		return ERR_PTR(ret);
	if (!size || size > SZ_16M)
		return ERR_PTR(-EINVAL);
	size = PAGE_ALIGN(size);
	count = size >> PAGE_SHIFT;
	dd = to_dart_domain(iommu_get_domain_for_dev(dev));
	dcp = dd->dcp;
	mutex_lock(&dcp->alloc_lock);
	if (dcp->sid != 23) {
		result = ERR_PTR(-ENODEV);
		goto unlock;
	}
	if (READ_ONCE(dcp->failed) || dcp->allocated > SZ_64M - size) {
		result = ERR_PTR(-ENOSPC);
		goto unlock;
	}
	/* One empty 32-MiB slice per object. Never alias a foreign or previous object. */
	for (root = 0; root < DCP_DART_ENTRIES; root++)
		if (!test_bit(root, dcp->claimed) &&
		    !dcp->entry[root] && !READ_ONCE(dcp->root[root]))
			break;
	if (root == DCP_DART_ENTRIES) {
		result = ERR_PTR(-ENOSPC);
		goto unlock;
	}
	set_bit(root, dcp->claimed); /* Includes failures before a root PTE appears. */
	allocation = kzalloc(struct_size(allocation, pages, count), GFP_KERNEL);
	if (!allocation) {
		result = ERR_PTR(-ENOMEM);
		goto unlock;
	}
	allocation->size = size;
	allocation->dva = DCP_DART_ALIAS + root * DCP_DART_SLICE;
	for (allocated = 0; allocated < count; allocated++) {
		allocation->pages[allocated] = alloc_page(GFP_KERNEL | __GFP_ZERO);
		if (!allocation->pages[allocated])
			goto free_unpublished;
		if (!coherent)
			arch_dma_prep_coherent(allocation->pages[allocated], PAGE_SIZE);
	}
	allocation->cpu = dma_common_pages_remap(allocation->pages, size,
						 dma_pgprot(dev, PAGE_KERNEL, 0),
						 __builtin_return_address(0));
	if (!allocation->cpu)
		goto free_unpublished;
	/* Own payload pages BEFORE the first PTE, including every rollback case. */
	list_add_tail(&allocation->link, &dcp->allocations);
	dcp->allocated += size;
	for (unsigned int i = 0; i < count; i++) {
		ret = iommu_map(&dd->domain, allocation->dva + i * PAGE_SIZE,
				page_to_phys(allocation->pages[i]), PAGE_SIZE, prot, GFP_KERNEL);
		if (ret)
			goto pin_failure;
	}
	ret = apple_dart_dcp_check(dev);
	if (ret)
		goto pin_failure;
	for (unsigned int i = 0; i < count; i++) {
		if (apple_dart_dcp_translate(dcp, allocation->dva + i * PAGE_SIZE) !=
		    page_to_phys(allocation->pages[i])) {
			ret = -EIO;
			goto pin_failure;
		}
	}
	*dva = allocation->dva;
	result = allocation->cpu;
	goto unlock;
pin_failure:
	apple_dart_dcp_fail(dcp, "payload mapping failed: %d", ret);
	dev_err(dev, "Retaining %zu payload bytes after DCP mapping failure %d\n", size, ret);
	result = ERR_PTR(ret);
	goto unlock;
free_unpublished:
	/* Safe only because no page address or PTE has been exposed yet. */
	while (allocated)
		__free_page(allocation->pages[--allocated]);
	kfree(allocation);
	result = ERR_PTR(-ENOMEM);
unlock:
	mutex_unlock(&dcp->alloc_lock);
	return result;
}
EXPORT_SYMBOL_GPL(apple_dart_dcp_alloc);

static int apple_dart_dcp_shared_flush(struct apple_dart_dcp *dcp)
{
	struct apple_dart_stream_map map = { .dart = dcp->dart };
	int ret;

	if (dcp->sid != 16 || !apple_dart_dcp_registers(dcp))
		return -EIO;
	/* An external display DART has no fault IRQ attached: look first. */
	if (dcp->dart->dispext && apple_dart_fault_pending(dcp->dart)) {
		apple_dart_fail_borrowed(dcp->dart, "a DART fault is pending (SID16 flush)");
		return -EIO;
	}
	bitmap_zero(map.sidmap, DART_MAX_STREAMS);
	set_bit(16, map.sidmap);
	/* Generic SID16 flush is a no-op; authorize only this synchronous call. */
	WRITE_ONCE(dcp->shared_flushing, true);
	dma_wmb();
	/* Raw: inside the caller's use of the DART (no gate taken again). */
	ret = apple_dart_dcp_invalidate_tlb(&map);
	WRITE_ONCE(dcp->shared_flushing, false);
	return ret;
}

#include "apple-dart-dcp-shared.h"
#include "apple-dart-dcp-scanout.h"
#endif /* CONFIG_APPLE_DART_J713_DCP */

static DEFINE_MUTEX(apple_dart_groups_lock);

static void apple_dart_release_group(void *iommu_data)
{
	int i, sid;
	struct apple_dart_stream_map *stream_map;
	struct apple_dart_master_cfg *group_master_cfg = iommu_data;

	mutex_lock(&apple_dart_groups_lock);

	for_each_stream_map(i, group_master_cfg, stream_map)
		for_each_set_bit(sid, stream_map->sidmap, stream_map->dart->num_streams)
			stream_map->dart->sid2group[sid] = NULL;

	kfree(iommu_data);
	mutex_unlock(&apple_dart_groups_lock);
}

static int apple_dart_merge_master_cfg(struct apple_dart_master_cfg *dst,
				       struct apple_dart_master_cfg *src)
{
	/*
	 * We know that this function is only called for groups returned from
	 * pci_device_group and that all Apple Silicon platforms never spread
	 * PCIe devices from the same bus across multiple DARTs such that we can
	 * just assume that both src and dst only have the same single DART.
	 */
	if (src->stream_maps[1].dart)
		return -EINVAL;
	if (dst->stream_maps[1].dart)
		return -EINVAL;
	if (src->stream_maps[0].dart != dst->stream_maps[0].dart)
		return -EINVAL;

	bitmap_or(dst->stream_maps[0].sidmap,
		  dst->stream_maps[0].sidmap,
		  src->stream_maps[0].sidmap,
		  dst->stream_maps[0].dart->num_streams);
	return 0;
}

static struct iommu_group *apple_dart_device_group(struct device *dev)
{
	int i, sid;
	struct apple_dart_master_cfg *cfg = dev_iommu_priv_get(dev);
	struct apple_dart_stream_map *stream_map;
	struct apple_dart_master_cfg *group_master_cfg;
	struct iommu_group *group = NULL;
	struct iommu_group *res = ERR_PTR(-EINVAL);
	bool seen = false;

	mutex_lock(&apple_dart_groups_lock);

	for_each_stream_map(i, cfg, stream_map) {
		for_each_set_bit(sid, stream_map->sidmap, stream_map->dart->num_streams) {
			struct iommu_group *stream_group =
				stream_map->dart->sid2group[sid];

			/* An unassigned first stream must match the rest too. */
			if (seen && group != stream_group)
				goto out;

			seen = true;
			group = stream_group;
		}
	}

	if (group) {
		res = iommu_group_ref_get(group);
		goto out;
	}

#ifdef CONFIG_PCI
	if (dev_is_pci(dev))
		group = pci_device_group(dev);
	else
#endif
		group = generic_device_group(dev);

	if (IS_ERR(group)) {
		res = group;
		goto out;
	}

	group_master_cfg = iommu_group_get_iommudata(group);
	if (group_master_cfg) {
		int ret;

		ret = apple_dart_merge_master_cfg(group_master_cfg, cfg);
		if (ret) {
			dev_err(dev, "Failed to merge DART IOMMU groups.\n");
			res = ERR_PTR(ret);
			goto put_group;
		}
	} else {
		group_master_cfg = kmemdup(cfg, sizeof(*group_master_cfg),
					   GFP_KERNEL);
		if (!group_master_cfg) {
			res = ERR_PTR(-ENOMEM);
			goto put_group;
		}

		iommu_group_set_iommudata(group, group_master_cfg,
			apple_dart_release_group);
	}

	for_each_stream_map(i, cfg, stream_map)
		for_each_set_bit(sid, stream_map->sidmap, stream_map->dart->num_streams)
			stream_map->dart->sid2group[sid] = group;

	res = group;

out:
	mutex_unlock(&apple_dart_groups_lock);
	return res;

put_group:
	/* apple_dart_release_group() takes the same lock on the final put. */
	mutex_unlock(&apple_dart_groups_lock);
	iommu_group_put(group);
	return res;
}

/*
 * VFIO and iommufd require IOMMU_CAP_CACHE_COHERENCY because they always map
 * with IOMMU_CACHE and claim exclusive paging/blocked ownership of the group.
 * APPLE_DART (coherent fabric) and APPLE_DART2 (NO_CACHE PTE bit cleared when
 * IOMMU_CACHE is set) honor IOMMU_CACHE for DMA-coherent devices, provided
 * Linux can freely manage paging and blocking on every DART backing the device.
 */
static bool apple_dart_supports_cache_coherency(struct apple_dart *dart)
{
	return dart->pgsize <= PAGE_SIZE &&
	       !dart->locked &&
	       !dart->managed_sids &&
	       !dart->retained &&
	       !dart->retained_mtp &&
	       !dart->retained_mtp_translated &&
	       !dart->retained_mtp_narrow &&
	       !dart->live_mtp &&
	       !dart->cold_ane &&
	       !dart->isp_host &&
	       !dart->preserve_display &&
	       !dart->v27_provider &&
	       !apple_dart_has_borrowed(dart);
}

static bool apple_dart_capable(struct device *dev, enum iommu_cap cap)
{
	struct apple_dart_master_cfg *cfg = dev_iommu_priv_get(dev);
	struct apple_dart_stream_map *stream_map;
	int i;

	switch (cap) {
	case IOMMU_CAP_CACHE_COHERENCY:
		if (!dev_is_dma_coherent(dev) || !cfg ||
		    !cfg->stream_maps[0].dart)
			return false;
		for_each_stream_map(i, cfg, stream_map)
			if (!apple_dart_supports_cache_coherency(stream_map->dart))
				return false;
		return true;
	case IOMMU_CAP_DEFERRED_FLUSH:
		/*
		 * A deferred flush invalidates whole streams. On a T8140 or
		 * T8142 DART the firmware may still be translating through
		 * the same stream, and a whole-stream invalidate can fault
		 * its live accesses, so keep those DARTs on strict flushes.
		 */
		if (cfg)
			for_each_stream_map(i, cfg, stream_map)
				if (stream_map->dart->per_stream)
					return false;
		return true;
	default:
		return false;
	}
}

/*
 * Media and ML engines (video decode and encode, neural engine, camera ISP)
 * are run by their own coprocessor firmware, which can still have DMA in
 * flight after the host driver has given up on a job: a timeout, a reset,
 * a stream torn down mid-frame. With deferred flushing the DART keeps
 * translating a freed buffer's addresses until the flush queue drains, so
 * such a late write lands silently in pages that already went back to the
 * allocator. Strict flushing makes it fault at the DART instead. These
 * engines map their buffers once per stream or model, so the per-unmap
 * invalidate is not on any hot path.
 *
 * The client is identified by its device tree compatible, "apple,<soc>-avd"
 * and so on, so every SoC generation is covered without a per-SoC table.
 */
static const char * const apple_dart_strict_engines[] = {
	"avd", "ave", "ane", "isp",
};

static bool apple_dart_compat_is_strict_engine(const char *compat)
{
	const char *engine;
	unsigned int i;

	if (!str_has_prefix(compat, "apple,"))
		return false;
	engine = strrchr(compat, '-');
	engine = engine ? engine + 1 : compat + strlen("apple,");
	for (i = 0; i < ARRAY_SIZE(apple_dart_strict_engines); i++)
		if (!strcmp(engine, apple_dart_strict_engines[i]))
			return true;
	return false;
}

static bool apple_dart_master_needs_strict(struct device *dev)
{
	struct property *prop;
	const char *compat;

	if (!dev->of_node)
		return false;
	of_property_for_each_string(dev->of_node, "compatible", prop, compat)
		if (apple_dart_compat_is_strict_engine(compat))
			return true;
	return false;
}

static int apple_dart_def_domain_type(struct device *dev)
{
	struct apple_dart_master_cfg *cfg = dev_iommu_priv_get(dev);

	/* Retained radio, translated/narrowed MTP, and borrowed display streams require strict DMA. */
	if (cfg->stream_maps[0].dart->managed_sids ||
	    cfg->stream_maps[0].dart->retained_mtp_translated ||
	    cfg->stream_maps[0].dart->retained_mtp_narrow ||
	    apple_dart_has_borrowed(cfg->stream_maps[0].dart))
		return IOMMU_DOMAIN_DMA;
	if (cfg->stream_maps[0].dart->retained_mtp ||
	    cfg->stream_maps[0].dart->live_mtp)
		return IOMMU_DOMAIN_IDENTITY;
	if (cfg->stream_maps[0].dart->pgsize > PAGE_SIZE)
		return IOMMU_DOMAIN_IDENTITY;
	/*
	 * Tunneled PCIe is untrusted, and the PCIe-C DART bypasses only its
	 * reserved streams: translate everything behind a USB4 port.
	 */
	if (cfg->stream_maps[0].dart->tunneled)
		return IOMMU_DOMAIN_DMA;
	if (!cfg->supports_bypass)
		return IOMMU_DOMAIN_DMA;
	if (cfg->locked)
		return IOMMU_DOMAIN_DMA;
	if (apple_dart_master_needs_strict(dev))
		return IOMMU_DOMAIN_DMA;

	return 0;
}

#ifndef CONFIG_PCIE_APPLE_MSI_DOORBELL_ADDR
/* Keep things compiling when CONFIG_PCIE_APPLE isn't selected */
#define CONFIG_PCIE_APPLE_MSI_DOORBELL_ADDR	0
#endif
#define DOORBELL_ADDR	(CONFIG_PCIE_APPLE_MSI_DOORBELL_ADDR & PAGE_MASK)

/* Convert an occupied root slot's device window back to allocator IOVA. */
static bool apple_dart_fw_slot_range(const struct apple_dart *dart, u64 window,
				    size_t slot, bool four, u64 *start, u64 *length)
{
	u32 bits = ilog2(dart->pgsize / sizeof(u64));
	u32 shift = ilog2(dart->pgsize) + (four ? 2 : 1) * bits;
	u32 width = four ? dart->ias : shift + bits;
	u64 span, base, offset, end;

	if (dart->ias >= 64 || shift >= dart->ias || width >= 64 ||
	    slot >= dart->pgsize / sizeof(u64))
		return false;
	span = BIT_ULL(shift);
	base = four ? 0 : window & ~(BIT_ULL(width) - 1);
	if (check_mul_overflow((u64)slot, span, &offset) ||
	    check_add_overflow(base, offset, start) ||
	    check_add_overflow(*start, span - 1, &end) ||
	    end >= BIT_ULL(dart->ias) || *start < dart->dma_offset)
		return false;
	*start -= dart->dma_offset;
	*length = span;
	return true;
}

static bool apple_dart_mmio_gated(const struct apple_dart *dart)
{
	return READ_ONCE(dart->commands_gated) ||
	       READ_ONCE(dart->pmp_wake_gated) ||
	       READ_ONCE(dart->host_off) ||
	       READ_ONCE(dart->display_dark) ||
	       READ_ONCE(dart->display_unpowered) ||
	       READ_ONCE(dart->m5_sleep_owner);
}

static bool apple_dart_cached_tcr_4level(const struct apple_dart *dart,
					 unsigned int sid, bool *four)
{
	if (!dart->hw->tcr_4level) {
		*four = false;
		return true;
	}
	if (READ_ONCE(dart->display_tcr_cached)) {
		*four = test_bit(sid, dart->display_tcr_four);
		return true;
	}
	if (test_bit(sid, dart->locked_tcr_valid)) {
		*four = test_bit(sid, dart->locked_tcr_four);
		return true;
	}
	if (dart->locked_fw_tree[sid]) {
		*four = true;
		return true;
	}
	return false;
}

static bool apple_dart_read_tcr_4level_active(struct apple_dart *dart,
					      unsigned int sid, bool *four)
{
	unsigned long flags;
	bool known = false;

	if (apple_dart_mmio_gated(dart) || !dart->regs || !dart->dev)
		return false;
	if (pm_runtime_get_if_active(dart->dev) <= 0)
		return false;

	spin_lock_irqsave(&dart->lock, flags);
	if (!apple_dart_mmio_gated(dart)) {
		*four = apple_dart_readl(dart, DART_TCR(dart, sid)) &
			dart->hw->tcr_4level;
		known = true;
	}
	spin_unlock_irqrestore(&dart->lock, flags);
	pm_runtime_put(dart->dev);
	return known;
}

static void apple_dart_get_fw_resv_regions(struct device *dev,
					 struct list_head *head)
{
	struct apple_dart_master_cfg *cfg = dev_iommu_priv_get(dev);
	struct apple_dart_stream_map *stream;
	int i, sid, idx;

	if (!cfg)
		return;
	for_each_stream_map(i, cfg, stream) {
		struct apple_dart *dart = stream->dart;
		size_t entries = dart->pgsize / sizeof(u64);

		/*
		 * Only the handoff and fw_tree reserve anything: leave the other
		 * fw_mirror DARTs (T6041, T8140, T8142) untouched, TCR reads included.
		 */
		if ((!dart->fw_handoff && !dart->fw_tree) ||
		    entries > DART_MAX_ROOT_ENTRIES)
			continue;
		for_each_set_bit(sid, stream->sidmap, dart->num_streams) {
			for (idx = 0; idx < dart->hw->ttbr_count; idx++) {
				DECLARE_BITMAP(slots, DART_MAX_ROOT_ENTRIES);
				const u64 *live, *owned;
				unsigned long flags;
				size_t slot;
				u64 window;
				bool four = false;
				bool tcr_known;

				bitmap_zero(slots, entries);
				/* Teardown may unmap both tables after dropping this lock. */
				spin_lock_irqsave(&dart->lock, flags);
				live = dart->locked_ttbr[sid][idx];
				if (!live) {
					spin_unlock_irqrestore(&dart->lock, flags);
					continue;
				}
				owned = dart->locked_owned[sid][idx];
				window = dart->locked_window[sid];
				tcr_known = apple_dart_cached_tcr_4level(dart, sid, &four);
				for (slot = 0; slot < entries; slot++)
					if (apple_dart_fw_slot_foreign(live, owned, slot))
						__set_bit(slot, slots);
				spin_unlock_irqrestore(&dart->lock, flags);

				if (bitmap_empty(slots, entries))
					continue;

				if (!tcr_known) {
					if (dart->fw_handoff) {
						/* Handoff exports three-level roots only. */
						four = false;
						tcr_known = true;
					} else {
						tcr_known = apple_dart_read_tcr_4level_active(
							dart, sid, &four);
					}
				}
				if (!tcr_known)
					continue;

				/*
				 * A three-level fw_mirror slot may repeat firmware's
				 * pages (apple_dart_check_fw_map()); a four-level one
				 * is firmware's alone, so keep the allocator out of it.
				 */
				if (!dart->fw_handoff && !(four && dart->fw_tree))
					continue;
				if (!four && check_add_overflow(window,
					((u64)idx << (ilog2(dart->pgsize) + 2 * ilog2(entries))),
					&window))
					continue;
				for_each_set_bit(slot, slots, entries) {
					struct iommu_resv_region *region;
					u64 start, length;

					if (!apple_dart_fw_slot_range(dart, window, slot,
						four, &start, &length))
						continue;
					/* RESERVED excludes holes without asking the core to map them. */
					region = iommu_alloc_resv_region(start, length, 0,
						IOMMU_RESV_RESERVED, GFP_KERNEL);
					if (!region)
						return;
					list_add_tail(&region->list, head);
				}
			}
		}
	}
}

/*
 * A fw_mirror DART (locked, no reserved-table handoff, not borrowed) on a
 * three-level root: a boot loader may re-export the firmware's own segments
 * as iommu-addresses, which the core maps read-write, and uncached for a
 * non-coherent client such as a DCP. The firmware's leaves say what those
 * pages are: its text read-only, all of it cacheable. A Linux table in a slot
 * the firmware holds must mirror its leaves exactly (apple_dart_fw_slot_mirrors(),
 * apple_dart_check_fw_map()), so give each such region the protection the
 * live leaves give every one of its pages. A region whose pages are not mapped
 * there, map elsewhere or disagree keeps its protection, and the attach then
 * refuses it as before. A region whose protection already matches is left
 * alone, so this changes only a mapping the attach would otherwise refuse.
 */
static void __apple_dart_fw_mirror_prot(struct apple_dart_master_cfg *cfg,
					struct device *dev, struct list_head *head)
{
	const int mask = IOMMU_READ | IOMMU_WRITE | IOMMU_CACHE;
	struct iommu_resv_region *region;
	struct apple_dart *dart;
	unsigned long flags;
	phys_addr_t table = 0;
	u64 *root, span, base;
	size_t entries;
	u32 ttbr = 0, tcr = 0;
	bool has_translated = false;
	bool four = false;
	bool tcr_known = false;
	int sid;

	if (!cfg || !cfg->stream_maps[0].dart || cfg->stream_maps[1].dart)
		return;
	dart = cfg->stream_maps[0].dart;
	if (!dart->fw_mirror || dart->fw_handoff || !dart->locked ||
	    dart->hw->fmt != APPLE_DART2)
		return;
	entries = dart->pgsize / sizeof(u64);
	sid = find_first_bit(cfg->stream_maps[0].sidmap, dart->num_streams);
	if (sid >= dart->num_streams ||
	    bitmap_weight(cfg->stream_maps[0].sidmap, dart->num_streams) != 1)
		return;

	list_for_each_entry(region, head, list) {
		if (region->type == IOMMU_RESV_TRANSLATED && region->length &&
		    IS_ALIGNED(region->dva | region->start | region->length, dart->pgsize)) {
			has_translated = true;
			break;
		}
	}
	if (!has_translated)
		return;

	spin_lock_irqsave(&dart->lock, flags);
	table = dart->locked_phys[sid][0];
	tcr_known = apple_dart_cached_tcr_4level(dart, sid, &four);
	spin_unlock_irqrestore(&dart->lock, flags);

	if (tcr_known && four)
		return;

	if (!table || !tcr_known) {
		bool gated;

		if (apple_dart_mmio_gated(dart) || !dart->regs || !dart->dev)
			return;
		if (pm_runtime_get_if_active(dart->dev) <= 0)
			return;
		/* Read only while the DART is confirmed active and ungated. */
		spin_lock_irqsave(&dart->lock, flags);
		gated = apple_dart_mmio_gated(dart);
		if (!gated) {
			if (!table)
				ttbr = apple_dart_readl(dart, DART_TTBR(dart, sid, 0));
			if (!tcr_known && dart->hw->tcr_4level)
				tcr = apple_dart_readl(dart, DART_TCR(dart, sid));
		}
		spin_unlock_irqrestore(&dart->lock, flags);
		pm_runtime_put(dart->dev);
		if (gated || (tcr & dart->hw->tcr_4level))
			return;
		if (!table) {
			if (!(ttbr & dart->hw->ttbr_valid))
				return;
			ttbr &= ~dart->hw->ttbr_valid;
			if (dart->hw->ttbr_addr_field_shift)
				ttbr >>= dart->hw->ttbr_addr_field_shift;
			table = ((phys_addr_t)ttbr) << dart->hw->ttbr_shift;
		}
	}
	/* Only a firmware table in reserved RAM is mapped write-back, as elsewhere. */
	if (!apple_dart_fw_table_ram(dart, table))
		return;
	root = memremap(table, dart->pgsize, MEMREMAP_WB);
	if (!root)
		return;
	/* A three-level root walks one span of the stream's window (DVA bits 14..35). */
	span = BIT_ULL(ilog2(dart->pgsize) + 2 * ilog2(entries));
	base = READ_ONCE(dart->locked_window[sid]) & ~(span - 1);

	list_for_each_entry(region, head, list) {
		u64 *leaf = NULL;
		size_t mapped_slot = entries;
		int prot = -1;

		if (region->type != IOMMU_RESV_TRANSLATED || !region->length ||
		    !IS_ALIGNED(region->dva | region->start | region->length, dart->pgsize))
			continue;
		/* Outside the window the slot bits would alias another region's leaves. */
		if (region->dva < base || region->length > span ||
		    region->dva - base > span - region->length)
			continue;
		for (u64 off = 0; off < region->length; off += dart->pgsize) {
			u64 dva = region->dva + off;	/* bits 14..35: the 1 TiB base drops out */
			size_t slot = (dva >> (ilog2(dart->pgsize) + ilog2(entries))) & (entries - 1);
			size_t idx = (dva >> ilog2(dart->pgsize)) & (entries - 1);
			u64 entry = READ_ONCE(root[slot]);
			phys_addr_t phys;
			int page_prot;

			if (slot != mapped_slot) {
				if (leaf)
					memunmap(leaf);
				leaf = apple_dart_fw_table_decode(dart, entry, &table) ?
				       memremap(table, dart->pgsize, MEMREMAP_WB) : NULL;
				mapped_slot = slot;
			}
			if (!leaf ||
			    !apple_dart_fw_leaf_decode(READ_ONCE(leaf[idx]), 0, &phys, &page_prot) ||
			    phys != region->start + off || (prot >= 0 && page_prot != prot)) {
				prot = -1;
				break;
			}
			prot = page_prot;
		}
		if (leaf)
			memunmap(leaf);
		if (prot >= 0 && (region->prot & mask) != (prot & mask)) {
			dev_dbg(dev, "firmware segment %pad+%#zx: protection %#x as its live leaves (asked %#x)\n",
				 &region->dva, region->length, prot & mask, region->prot & mask);
			region->prot = (region->prot & ~mask) | (prot & mask);
		}
	}
	memunmap(root);
}

static void apple_dart_fw_mirror_prot(struct device *dev, struct list_head *head)
{
	__apple_dart_fw_mirror_prot(dev_iommu_priv_get(dev), dev, head);
}

/*
 * Aura describes the AVE's preloaded TEXT and DATA, in that order.
 * The generic OF reservations ask for RW on both. Narrow the exact TEXT
 * mapping of the one T6031 build known not to write its own code before
 * the core installs it, so the encoder cannot rewrite its firmware.
 */
static void apple_dart_ave_text_prot(struct device *dev, struct list_head *head)
{
	struct device_node *np = dev->of_node;
	struct device_node *text __free(device_node) = NULL;
	struct iommu_resv_region *region;
	struct resource res;
	const __be32 *map;
	const char *crc;
	u32 build;
	int len;

	if (!of_device_is_compatible(np, "apple,t6031-ave") ||
	    of_property_read_string(np, "aurora,ave-text-crc32", &crc) ||
	    kstrtou32(crc, 16, &build) || build != 0xd9f7ebdf)
		return;

	text = of_parse_phandle(np, "memory-region", 0);
	if (!text || !of_device_is_compatible(text, "apple,asc-mem") ||
	    !of_property_read_bool(text, "no-map") ||
	    of_address_to_resource(text, 0, &res))
		return;

	map = of_get_property(text, "iommu-addresses", &len);
	if (!map || len != 5 * sizeof(*map) || be32_to_cpup(map) != np->phandle ||
	    of_read_number(map + 3, 2) != resource_size(&res))
		return;

	list_for_each_entry(region, head, list) {
		if (region->type == IOMMU_RESV_TRANSLATED &&
		    region->start == res.start && region->length == resource_size(&res) &&
		    region->dva == of_read_number(map + 1, 2))
			region->prot &= ~IOMMU_WRITE;
	}
}

/*
 * Find an available coprocessor handed over running by the boot loader
 * ("mtp-live-v1") whose iommus all target @np. Caller drops the reference.
 */
static struct device_node *apple_dart_find_live_rtkit_client(struct device_node *np)
{
	struct of_phandle_args args;
	struct device_node *client;
	const char *handoff;
	int i;

	if (!np)
		return NULL;
	for_each_node_with_property(client, "apple,rtkit-handoff") {
		bool match = true;

		if (!of_device_is_available(client) ||
		    of_property_read_string(client, "apple,rtkit-handoff", &handoff) ||
		    strcmp(handoff, "mtp-live-v1"))
			continue;
		for (i = 0; ; i++) {
			int ret = of_parse_phandle_with_args(client, "iommus",
							     "#iommu-cells", i,
							     &args);
			if (ret == -ENOENT)
				break;
			if (ret) {
				match = false;
				break;
			}
			if (args.np != np)
				match = false;
			of_node_put(args.np);
			if (!match)
				break;
		}
		if (i > 0 && match)
			return client;
	}
	return NULL;
}

static bool apple_dart_has_live_rtkit_client(struct device_node *np)
{
	struct device_node *client __free(device_node) =
		apple_dart_find_live_rtkit_client(np);

	return client != NULL;
}

/*
 * Check whether a 1:1 reserved DRAM region [start, start + size) can be
 * identity-mapped inside @dart's translated paging window without aliasing.
 */
static bool apple_dart_mtp_region_valid(const struct apple_dart *dart,
					phys_addr_t start, size_t size)
{
	u64 end;

	if (!dart || !size || dart->dma_offset || dart->pgsize != PAGE_SIZE)
		return false;
	if (!IS_ALIGNED(start | size, dart->pgsize))
		return false;
	if (check_add_overflow((u64)start, (u64)size - 1, &end))
		return false;
	if (dart->ias >= 64 || end >= BIT_ULL(dart->ias))
		return false;
	return start >= dart->dma_min && end <= dart->dma_max;
}

/*
 * Check whether a bypassed live MTP DART has a complete, self-contained buffer
 * inventory whose non-SRAM buffers all fall inside valid page-aligned no-map
 * memory-regions within @dart's translated DMA window. When true, Linux can
 * replace the open hardware bypass with a strict 1:1 DMA domain over only
 * those reserved carveouts.
 */
/* Upper bound on apple,dapf-ranges entries accepted during live MTP narrowing. */
#define DART_MTP_MAX_DAPF_RANGES 32

static bool apple_dart_mtp_needs_dapf(const struct apple_dart *dart,
				      const struct device_node *client,
				      const struct device_node *chosen)
{
	if (!dart)
		return false;
	if (dart->dapf)
		return true;
	if (!client || !of_device_is_compatible(client, "apple,mtp"))
		return false;
	return chosen &&
	       of_property_match_string(chosen,
					"linux-enablement-mac,dapf-handoff",
					"/arm-io/mtp") >= 0;
}

/*
 * Round an inclusive DAPF filter window [raw_start, raw_end] outward to
 * @dart's page size and verify that it can be identity-mapped in @dart's
 * translated page table without overflowing or overlapping reserved DRAM.
 * Unlike apple_dart_mtp_region_valid(), this permits SoC MMIO windows outside
 * the DMA allocator aperture [dma_min, dma_max] when a 4-level table is used
 * (4-level T8110 DARTs translate from DVA 0).
 */
static bool apple_dart_mtp_dapf_page_range(const struct apple_dart *dart,
					   u64 raw_start, u64 raw_end,
					   const struct resource *dram,
					   int n_dram, phys_addr_t *page_start,
					   size_t *page_len)
{
	u64 mask, pstart, pend, len;
	u32 eff_ias;
	int i;

	if (!dart || dart->dma_offset || dart->pgsize != PAGE_SIZE ||
	    !is_power_of_2(dart->pgsize) || !dart->dma_max)
		return false;
	if (raw_start > raw_end)
		return false;

	mask = dart->pgsize - 1;
	pstart = raw_start & ~mask;
	pend = raw_end | mask;
	if (!pstart || check_add_overflow(pend - pstart, 1ULL, &len) || len > SIZE_MAX)
		return false;

	if (dart->ias >= 64 || dart->oas >= 64)
		return false;
	eff_ias = min_t(u32, dart->ias, fls64(dart->dma_max));
	if (pend >= BIT_ULL(eff_ias) || pend >= BIT_ULL(dart->oas))
		return false;
	if ((pstart < dart->dma_min || pend > dart->dma_max) && !dart->four_level)
		return false;

	for (i = 0; i < n_dram; i++) {
		if (pstart <= dram[i].end && pend >= dram[i].start)
			return false;
	}

	if (page_start)
		*page_start = pstart;
	if (page_len)
		*page_len = len;
	return true;
}

static bool apple_dart_mtp_dapf_valid(const struct apple_dart *dart,
				      const struct device_node *client,
				      const struct device_node *chosen,
				      const struct resource *dram, int n_dram,
				      const char **reason)
{
	const struct device_node *np = dart && dart->dev ? dart->dev->of_node : NULL;
	int i, n;

	if (!np || !of_property_present(np, "apple,dapf-ranges")) {
		if (apple_dart_mtp_needs_dapf(dart, client, chosen)) {
			if (reason)
				*reason = "active DAPF handoff without apple,dapf-ranges";
			return false;
		}
		return true;
	}

	n = of_property_count_u64_elems(np, "apple,dapf-ranges");
	if (n <= 0 || n % 2 || n / 2 > DART_MTP_MAX_DAPF_RANGES) {
		if (reason)
			*reason = "invalid apple,dapf-ranges entry count";
		return false;
	}

	for (i = 0; i < n; i += 2) {
		u64 start, end;

		if (of_property_read_u64_index(np, "apple,dapf-ranges", i, &start) ||
		    of_property_read_u64_index(np, "apple,dapf-ranges", i + 1, &end) ||
		    !apple_dart_mtp_dapf_page_range(dart, start, end, dram, n_dram,
						    NULL, NULL)) {
			if (reason)
				*reason = "invalid apple,dapf-ranges window";
			return false;
		}
	}
	return true;
}

static bool apple_dart_mtp_can_narrow(const struct apple_dart *dart)
{
	struct device_node *client __free(device_node) = NULL;
	struct resource regions[8];
	const char *reason = NULL;
	u32 cells[4 * 5];
	int i, j, count, mem_count, n_regions = 0;

	if (!dart || !dart->dev || !dart->dev->of_node ||
	    dart->hw->type != DART_T8110 || dart->hw->gen3 ||
	    dart->locked || dart->tunneled || dart->live_mtp ||
	    dart->dma_offset || dart->pgsize != PAGE_SIZE)
		return false;

	client = apple_dart_find_live_rtkit_client(dart->dev->of_node);
	if (!client)
		return false;

	count = of_property_count_u32_elems(client, "apple,rtkit-buffers");
	if (count <= 0 || count > ARRAY_SIZE(cells) || count % 5)
		return false;
	if (of_property_read_u32_array(client, "apple,rtkit-buffers", cells, count))
		return false;

	mem_count = of_count_phandle_with_args(client, "memory-region", NULL);
	if (mem_count <= 0 || mem_count > ARRAY_SIZE(regions))
		return false;

	for (i = 0; i < mem_count; i++) {
		struct device_node *mem __free(device_node) =
			of_parse_phandle(client, "memory-region", i);
		struct resource res;

		if (!mem)
			return false;
		if (!of_property_read_bool(mem, "no-map") ||
		    of_property_read_bool(mem, "reusable"))
			continue;
		if (of_address_to_resource(mem, 0, &res))
			return false;
		if (!apple_dart_mtp_region_valid(dart, res.start, resource_size(&res)))
			return false;
		regions[n_regions++] = res;
	}
	if (!n_regions)
		return false;

	for (i = 0; i < count / 5; i++) {
		u32 *t = &cells[i * 5];
		u64 dva = ((u64)t[1] << 32) | t[2];
		u64 size = t[3];
		u64 end;
		bool covered = false;

		if ((t[0] != 1 && t[0] != 2 && t[0] != 4 && t[0] != 8) ||
		    !size || t[4] > 1 || check_add_overflow(dva, size - 1, &end))
			return false;

		for (j = 0; j < n_regions; j++) {
			if (dva >= regions[j].start && end <= regions[j].end) {
				covered = true;
				break;
			}
		}
		if (!covered) {
			/* On-chip SRAM ranges (reg index >= 1) do not traverse DRAM DART. */
			for (j = 1; ; j++) {
				struct resource sram;

				if (of_address_to_resource(client, j, &sram))
					break;
				if (dva >= sram.start && end <= sram.end) {
					covered = true;
					break;
				}
			}
		}
		if (!covered)
			return false;
	}

	if (!apple_dart_mtp_dapf_valid(dart, client, of_chosen, regions, n_regions,
				       &reason)) {
		dev_warn(dart->dev, "Skipping live MTP narrowing: %s; keeping bypass\n",
			 reason);
		return false;
	}
	return true;
}

static int apple_dart_mtp_add_resv_region(struct list_head *head,
					  phys_addr_t start, size_t length,
					  int prot)
{
	struct iommu_resv_region *existing, *region;

	list_for_each_entry(existing, head, list) {
		if (existing->type == IOMMU_RESV_DIRECT &&
		    existing->start == start && existing->length == length)
			return 0;
	}

	region = iommu_alloc_resv_region(start, length, prot,
					 IOMMU_RESV_DIRECT, GFP_KERNEL);
	if (!region)
		return -ENOMEM;
	list_add_tail(&region->list, head);
	return 0;
}

static void apple_dart_get_mtp_resv_regions(struct device *dev,
					    struct list_head *head)
{
	struct apple_dart_master_cfg *cfg = dev_iommu_priv_get(dev);
	struct device_node *client __free(device_node) = NULL;
	struct resource dram[8];
	struct apple_dart *dart;
	int i, mem_count, n_dram = 0, n_dapf;

	if (!cfg || !cfg->stream_maps[0].dart || cfg->stream_maps[1].dart)
		return;
	dart = cfg->stream_maps[0].dart;
	if (!dart->retained_mtp_narrow || !dart->dev || !dart->dev->of_node)
		return;

	client = apple_dart_find_live_rtkit_client(dart->dev->of_node);
	if (!client)
		return;

	mem_count = of_count_phandle_with_args(client, "memory-region", NULL);
	for (i = 0; i < mem_count; i++) {
		struct device_node *mem __free(device_node) =
			of_parse_phandle(client, "memory-region", i);
		struct resource res;

		if (!mem || !of_property_read_bool(mem, "no-map") ||
		    of_property_read_bool(mem, "reusable") ||
		    of_address_to_resource(mem, 0, &res))
			continue;
		if (!apple_dart_mtp_region_valid(dart, res.start, resource_size(&res)))
			continue;
		if (n_dram < ARRAY_SIZE(dram))
			dram[n_dram++] = res;
		if (apple_dart_mtp_add_resv_region(head, res.start, resource_size(&res),
						   IOMMU_READ | IOMMU_WRITE))
			return;
	}

	n_dapf = of_property_count_u64_elems(dart->dev->of_node, "apple,dapf-ranges");
	if (n_dapf <= 0 || n_dapf % 2 || n_dapf / 2 > DART_MTP_MAX_DAPF_RANGES)
		return;

	for (i = 0; i < n_dapf; i += 2) {
		phys_addr_t pstart;
		size_t plen;
		u64 start, end;

		if (of_property_read_u64_index(dart->dev->of_node, "apple,dapf-ranges",
					       i, &start) ||
		    of_property_read_u64_index(dart->dev->of_node, "apple,dapf-ranges",
					       i + 1, &end) ||
		    !apple_dart_mtp_dapf_page_range(dart, start, end, dram, n_dram,
						    &pstart, &plen))
			continue;
		if (apple_dart_mtp_add_resv_region(head, pstart, plen,
						   IOMMU_READ | IOMMU_WRITE | IOMMU_MMIO))
			return;
	}
}

static void apple_dart_get_resv_regions(struct device *dev,
					struct list_head *head)
{
	struct apple_dart_master_cfg *cfg = dev_iommu_priv_get(dev);
	struct iommu_resv_region *region;

	if (cfg && apple_dart_has_borrowed(cfg->stream_maps[0].dart)) {
		struct apple_dart_dcp *borrowed = apple_dart_borrowed_cfg(cfg);

		/* Already reconciled against live leaves; never request reconstruction. */
		if (borrowed)
			apple_dart_dcp_reserve(borrowed, head);
		return;
	}

	if (IS_ENABLED(CONFIG_PCIE_APPLE) && dev_is_pci(dev)) {
		int prot = IOMMU_WRITE | IOMMU_NOEXEC | IOMMU_MMIO;

		region = iommu_alloc_resv_region(DOORBELL_ADDR,
						 PAGE_SIZE, prot,
						 IOMMU_RESV_MSI, GFP_KERNEL);
		if (!region)
			return;

		list_add_tail(&region->list, head);
	}

	/* Keep the translated-domain requirement and inherited translations. */
	iommu_dma_get_resv_regions(dev, head);
	apple_dart_get_mtp_resv_regions(dev, head);
	apple_dart_fw_mirror_prot(dev, head);
	apple_dart_ave_text_prot(dev, head);
	apple_dart_get_fw_resv_regions(dev, head);
}

static const struct iommu_ops apple_dart_iommu_ops = {
	.capable = apple_dart_capable,
	.identity_domain = &apple_dart_identity_domain,
	.blocked_domain = &apple_dart_blocked_domain,
	.def_domain_type = apple_dart_def_domain_type,
	.domain_alloc_paging = apple_dart_domain_alloc_paging,
	.probe_device = apple_dart_probe_device,
	.release_device = apple_dart_release_device,
	.device_group = apple_dart_device_group,
	.of_xlate = apple_dart_of_xlate,
	.get_resv_regions = apple_dart_get_resv_regions,
	.owner = THIS_MODULE,
	.default_domain_ops = &(const struct iommu_domain_ops) {
		.attach_dev	= apple_dart_attach_dev_paging,
		.map_pages	= apple_dart_map_pages,
		.unmap_pages	= apple_dart_unmap_pages,
		.flush_iotlb_all = apple_dart_flush_iotlb_all,
		.iotlb_sync	= apple_dart_iotlb_sync,
		.iotlb_sync_map	= apple_dart_iotlb_sync_map,
		.iova_to_phys	= apple_dart_iova_to_phys,
		.free		= apple_dart_domain_free,
	}
};

static irqreturn_t apple_dart_t8020_irq(int irq, void *dev)
{
	struct apple_dart *dart = dev;
	const char *fault_name = NULL;
	u32 error = apple_dart_readl(dart, DART_T8020_ERROR);
	u32 error_code = FIELD_GET(DART_T8020_ERROR_CODE, error);
	u32 addr_lo = apple_dart_readl(dart, DART_T8020_ERROR_ADDR_LO);
	u32 addr_hi = apple_dart_readl(dart, DART_T8020_ERROR_ADDR_HI);
	u64 addr = addr_lo | (((u64)addr_hi) << 32);
	u8 stream_idx = FIELD_GET(DART_T8020_ERROR_STREAM, error);

	if (!(error & DART_T8020_ERROR_FLAG))
		return IRQ_NONE;

	/* there should only be a single bit set but let's use == to be sure */
	if (error_code == DART_T8020_ERROR_READ_FAULT)
		fault_name = "READ FAULT";
	else if (error_code == DART_T8020_ERROR_WRITE_FAULT)
		fault_name = "WRITE FAULT";
	else if (error_code == DART_T8020_ERROR_NO_PTE)
		fault_name = "NO PTE FOR IOVA";
	else if (error_code == DART_T8020_ERROR_NO_PMD)
		fault_name = "NO PMD FOR IOVA";
	else if (error_code == DART_T8020_ERROR_NO_TTBR)
		fault_name = "NO TTBR FOR IOVA";
	else
		fault_name = "unknown";

	dev_err_ratelimited(
		dart->dev,
		"translation fault: status:0x%x stream:%d code:0x%x (%s) at 0x%llx",
		error, stream_idx, error_code, fault_name, addr);

	apple_dart_writel(dart, error, DART_T8020_ERROR);
	return IRQ_HANDLED;
}

static irqreturn_t apple_dart_t8110_legacy_irq(int irq, void *dev)
{
	struct apple_dart *dart = dev;
	const char *fault_name = NULL;
	u32 error = apple_dart_readl(dart, DART_T8110_ERROR);
	u32 error_code = FIELD_GET(DART_T8110_ERROR_CODE, error);
	u32 addr_lo = apple_dart_readl(dart, DART_T8110_ERROR_ADDR_LO);
	u32 addr_hi = apple_dart_readl(dart, DART_T8110_ERROR_ADDR_HI);
	u64 addr = addr_lo | (((u64)addr_hi) << 32);
	u8 stream_idx = FIELD_GET(DART_T8110_ERROR_STREAM, error);

	if (!(error & DART_T8110_ERROR_FLAG))
		return IRQ_NONE;

	/* there should only be a single bit set but let's use == to be sure */
	if (error_code == DART_T8110_ERROR_READ_FAULT)
		fault_name = "READ FAULT";
	else if (error_code == DART_T8110_ERROR_WRITE_FAULT)
		fault_name = "WRITE FAULT";
	else if (error_code == DART_T8110_ERROR_NO_PTE)
		fault_name = "NO PTE FOR IOVA";
	else if (error_code == DART_T8110_ERROR_NO_PMD)
		fault_name = "NO PMD FOR IOVA";
	else if (error_code == DART_T8110_ERROR_NO_PGD)
		fault_name = "NO PGD FOR IOVA";
	else if (error_code == DART_T8110_ERROR_NO_TTBR)
		fault_name = "NO TTBR FOR IOVA";
	else
		fault_name = "unknown";

	dev_err_ratelimited(
		dart->dev,
		"translation fault: status:0x%x stream:%d code:0x%x (%s) at 0x%llx",
		error, stream_idx, error_code, fault_name, addr);

	apple_dart_writel(dart, error, DART_T8110_ERROR);
	for (int i = 0; i < BITS_TO_U32(dart->num_streams); i++)
		apple_dart_writel(dart, U32_MAX,
				   DART_T8110_ERROR_STREAMS + 4 * i);

	return IRQ_HANDLED;
}

static const char *apple_dart_t8110_v2_fault_name(u32 exception)
{
	switch (FIELD_GET(DART_T8110_EXCEPTION_CODE, exception)) {
	case 0:
		switch (FIELD_GET(DART_T8110_EXCEPTION_LEVEL, exception)) {
		case 0:
			return "TTBR invalid";
		case 1:
			return "CTE invalid";
		case 2:
			return "STE invalid";
		case 3:
			return "PTE invalid";
		}
		break;
	case 1:
		return "write protect";
	case 2:
		return "read protect";
	case 3:
		return "drop protect";
	case 4:
		return "AXI decode";
	case 5:
		return "AXI error";
	case 6:
		return "fill region";
	case 7:
		return "region protect";
	case 8:
		return "CTRR write protect";
	case 9:
		return "APF reject";
	case 10:
		return "BPF reject";
	case 11:
		return "STT mismatch";
	case 12:
		return "STT flush";
	case 13:
		return "external";
	case 14:
		return "illegal SID";
	}

	return "unknown";
}

static void apple_dart_quarantine_borrowed(struct apple_dart *dart, const char *why)
{
	apple_dart_fail_borrowed(dart, "%s", why);
}

static bool apple_dart_t8110_v2_block_pending(u16 version, u32 block_error)
{
	return version >= 0x0203 &&
	       (block_error & DART_T8110_BLOCK_ERROR_MASK);
}

static irqreturn_t apple_dart_t8110_v2_irq(int irq, void *dev)
{
	struct apple_dart *dart = dev;
	irqreturn_t ret = IRQ_NONE;
	unsigned int words = DIV_ROUND_UP(apple_dart_exception_sids(dart), 32);
	unsigned int i;
	u32 block_error;

	/*
	 * 0x4000 + 4*i is a bitmap of SIDs with a pending exception, one word
	 * per 32 SIDs -- not a per-SID code.  Iterating it per SID (as this
	 * used to) runs off the end of the array into the register arrays at
	 * 0x4020/0x4040 for every sid >= ceil(nsid/32).
	 */
	for (i = 0; i < words && i < 8; i++) {
		u32 pending = readl(dart->regs + DART_T8110_EXCEPTION(i));
		unsigned long bits = pending;
		unsigned int bit;

		if (!pending)
			continue;
		if (dart->managed_sids)
			apple_dart_managed_quarantine(dart);
		apple_dart_quarantine_borrowed(dart, "a stream exception is pending");

		for_each_set_bit(bit, &bits, 32) {
			unsigned int sid = i * 32 + bit;
			u32 status;
			u64 addr;

			if (sid >= apple_dart_exception_sids(dart))
				break;

			status = readl(dart->regs +
				       DART_T8110_ERR_SID_STATUS(sid));
			addr = readl(dart->regs +
				     DART_T8110_EXCEPTION_ADDR_LO(sid)) |
			       (u64)readl(dart->regs +
					  DART_T8110_EXCEPTION_ADDR_HI(sid)) << 32;

			dev_err_ratelimited(dart->dev,
					    "translation fault: SID:%u %s %s at %#llx (status %#010x)\n",
					    sid,
					    status & DART_T8110_ERR_SID_STATUS_WRITE ?
						    "write" : "read",
						    apple_dart_t8110_v2_fault_name(status),
						    addr, status);
		}

		/*
		 * Acknowledge: the bitmap is write-1-to-clear.  Without this the
		 * same latched bit re-fires immediately and one historical
		 * exception looks like a fault storm.
		 */
		writel(pending, dart->regs + DART_T8110_EXCEPTION(i));
		ret = IRQ_HANDLED;
	}

	if (ret == IRQ_HANDLED) {
		dsb(sy);
		readl(dart->regs + DART_T8110_EXCEPTION(0));
	}

	/* With every error enabled, 2.4 latches the rest in its own status. */
	if (dart->full_errors && dart->version >= 0x0204) {
		u32 status = readl(dart->regs + DART_T8110_V24_ERR_IRQ_STATUS);

		if (status) {
			dev_err_ratelimited(dart->dev, "error status: 0x%08x\n", status);
			writel(status, dart->regs + DART_T8110_V24_ERR_IRQ_STATUS);
			ret = IRQ_HANDLED;
		}
	}

	if (dart->version >= 0x0203) {
		block_error = readl(dart->regs + DART_T8110_BLOCK_ERROR);
		if (apple_dart_t8110_v2_block_pending(dart->version, block_error)) {
			if (dart->managed_sids)
				apple_dart_managed_quarantine(dart);
			apple_dart_quarantine_borrowed(dart, "a block error is pending");
			dev_err_ratelimited(dart->dev,
					    "block exception: status:0x%08x\n",
					    block_error);
			writel(block_error & DART_T8110_BLOCK_ERROR_MASK,
			       dart->regs + DART_T8110_BLOCK_ERROR);
			ret = IRQ_HANDLED;
		}
	}
	/* Retained radio and borrowed display streams stay quarantined. */
	if (ret == IRQ_HANDLED && !dart->managed_sids && !apple_dart_has_borrowed(dart))
		apple_dart_t8110_v2_unlock(dart);

	return ret;
}

/*
 * Borrowed J713 display DARTs share one IRQ. Any fault quarantines the
 * retained session. Linux is the IRQ handler for the entire block, including
 * inherited streams: acknowledge their diagnostic latch without changing any
 * translation or disabling the shared level-triggered interrupt.
 */
static irqreturn_t apple_dart_dcp_irq(struct apple_dart *dart)
{
	const char *fault_name = NULL;
	u32 error = readl(dart->regs + DART_T8110_ERROR);
	u32 error_code = FIELD_GET(DART_T8110_ERROR_CODE, error);
	u32 addr_lo = readl(dart->regs + DART_T8110_ERROR_ADDR_LO);
	u32 addr_hi = readl(dart->regs + DART_T8110_ERROR_ADDR_HI);
	u64 addr = addr_lo | (((u64)addr_hi) << 32);
	u8 stream_idx = FIELD_GET(DART_T8110_ERROR_STREAM, error);

	if (!(error & DART_T8110_ERROR_FLAG))
		return IRQ_NONE;
	/* Quarantine the session, but never disable the shared display IRQ. */
	apple_dart_fail_borrowed(dart, "DART error %08x", error);
	if (!apple_dart_borrowed_sid(dart, stream_idx)) {
		dev_err_ratelimited(dart->dev,
			"Unowned display fault: status=%08x SID%u at %llx; retained state pinned\n",
			error, stream_idx, addr);
		/* No other Linux handler owns this DART's inherited stream. */
		writel(error, dart->regs + DART_T8110_ERROR);
		if (stream_idx < 32)
			writel(BIT(stream_idx), dart->regs + DART_T8110_ERROR_STREAMS);
		return IRQ_HANDLED;
	}

	if (error_code == DART_T8110_ERROR_READ_FAULT)
		fault_name = "READ FAULT";
	else if (error_code == DART_T8110_ERROR_WRITE_FAULT)
		fault_name = "WRITE FAULT";
	else if (error_code == DART_T8110_ERROR_NO_PTE)
		fault_name = "NO PTE FOR IOVA";
	else if (error_code == DART_T8110_ERROR_NO_PMD)
		fault_name = "NO PMD FOR IOVA";
	else if (error_code == DART_T8110_ERROR_NO_PGD)
		fault_name = "NO PGD FOR IOVA";
	else if (error_code == DART_T8110_ERROR_NO_TTBR)
		fault_name = "NO TTBR FOR IOVA";
	else
		fault_name = "unknown";

	dev_err_ratelimited(dart->dev,
		"translation fault: status:0x%x stream:%d code:0x%x (%s) at 0x%llx",
		error, stream_idx, error_code, fault_name, addr);

	writel(error, dart->regs + DART_T8110_ERROR);
	writel(BIT(stream_idx), dart->regs + DART_T8110_ERROR_STREAMS);
	return IRQ_HANDLED;
}

/* Read-only admission: do not clear a pending inherited fault before ownership. */
static bool apple_dart_fault_pending(struct apple_dart *dart)
{
	if (dart->version >= 0x0202) {
		for (unsigned int i = 0; i < DIV_ROUND_UP(dart->num_streams, 32); i++)
			if (readl(dart->regs + DART_T8110_EXCEPTION(i)))
				return true;
		return dart->version >= 0x0203 &&
			apple_dart_t8110_v2_block_pending(dart->version,
				readl(dart->regs + DART_T8110_BLOCK_ERROR));
	}
	return (readl(dart->regs + DART_T8110_ERROR) & DART_T8110_ERROR_FLAG) ||
		readl(dart->regs + DART_T8110_ERROR_STREAMS);
}

static irqreturn_t apple_dart_t8110_irq(int irq, void *dev)
{
	struct apple_dart *dart = dev;

	/* Borrowed T8132 is v2.2 too: use its per-SID exception ABI. */
	if (dart->version >= 0x0202)
		return apple_dart_t8110_v2_irq(irq, dev);
	if (apple_dart_has_borrowed(dart))
		return apple_dart_dcp_irq(dart);

	return apple_dart_t8110_legacy_irq(irq, dev);
}

static irqreturn_t apple_dart_irq(int irq, void *dev)
{
	irqreturn_t ret = IRQ_NONE;
	struct apple_dart *dart = dev;

	/*
	 * A DART its DCP powered down (host_off) has no registers to read: on
	 * this fabric a read of a powered-down block stalls the CPU instead of
	 * faulting. Its line can be shared or still pending, so leave it alone;
	 * apple_dart_host_power_off() waits for a handler already past this.
	 */
	if (READ_ONCE(dart->commands_gated) || READ_ONCE(dart->pmp_wake_gated) ||
	    READ_ONCE(dart->host_off) || READ_ONCE(dart->display_dark) ||
	    READ_ONCE(dart->display_unpowered) || apple_dart_restore_deferred(dart))
		return IRQ_NONE;
	if (pm_runtime_resume_and_get(dart->dev) < 0)
		return IRQ_NONE;
	if (!READ_ONCE(dart->commands_gated) && !READ_ONCE(dart->pmp_wake_gated) &&
	    !READ_ONCE(dart->host_off) && !READ_ONCE(dart->display_dark) &&
	    !READ_ONCE(dart->display_unpowered) && !apple_dart_restore_deferred(dart))
		ret = dart->hw->irq_handler(irq, dev);
	pm_runtime_put(dart->dev);
	return ret;
}

static bool apple_dart_is_hw_locked(struct apple_dart *dart)
{
	return !!(apple_dart_readl(dart, dart->hw->lock) & dart->hw->lock_bit);
}

static bool apple_dart_is_locked(struct apple_dart *dart)
{
	/*
	 * apple,retain-translation: the bootloader left live stream tables
	 * that a co-processor's firmware depends on, but did not set the lock
	 * bit (T8152 dart-sbr: AOP, MTP HID, and audio ADMAC streams). Treat
	 * it as locked so the tables are inherited rather than reset.
	 */
	if (of_property_read_bool(dart->dev->of_node, "apple,retain-translation"))
		return true;
	return apple_dart_is_hw_locked(dart);
}

static bool apple_dart_streams_bypassed(struct apple_dart *dart)
{
	unsigned int sid;

	for (sid = 0; sid < dart->num_streams; sid++) {
		if ((apple_dart_readl(dart, DART_TCR(dart, sid)) &
		     (DART_T8110_TCR_BYPASS_DART | DART_T8110_TCR_TRANSLATE_ENABLE)) !=
		    DART_T8110_TCR_BYPASS_DART ||
		    (apple_dart_readl(dart, DART_TTBR(dart, sid, 0)) & dart->hw->ttbr_valid))
			return false;
	}
	return true;
}

static bool apple_dart_streams_translated(struct apple_dart *dart)
{
	u32 want_tcr;
	unsigned int sid;

	if (dart->hw->type != DART_T8110 || dart->hw->gen3 || !dart->num_streams)
		return false;
	want_tcr = dart->hw->tcr_enabled |
		   (dart->four_level ? dart->hw->tcr_4level : 0);
	for (sid = 0; sid < dart->num_streams; sid++) {
		if (apple_dart_readl(dart, DART_TCR(dart, sid)) != want_tcr ||
		    !(apple_dart_readl(dart, DART_TTBR(dart, sid, 0)) &
		      dart->hw->ttbr_valid))
			return false;
	}
	return true;
}

/*
 * Aura Stage 2 initializes T8152's Gen3 SEP DART stream 0 for SEP CSR
 * measured-boot handoff before Linux boots, leaving SID 0 enabled in
 * translation with a valid TTBR and publishing /chosen/aurora,sep-handoff.
 * Validate that exact state so cold_sep accepts the handed-off stream while
 * still rejecting unexpected enabled streams when no handoff is present.
 */
static bool apple_dart_cold_sep_handoff_valid(struct apple_dart *dart,
					      bool has_handoff_node)
{
	u32 enabled, tcr, ttbr;

	if (!has_handoff_node || !dart->hw->gen3 || !dart->cold_gen3 ||
	    dart->cold_gen3_sids != BIT(0))
		return false;
	enabled = apple_dart_readl(dart, dart->hw->enable_streams);
	if ((enabled & dart->cold_gen3_sids) != BIT(0))
		return false;
	tcr = apple_dart_readl(dart, DART_TCR(dart, 0));
	ttbr = apple_dart_readl(dart, DART_TTBR(dart, 0, 0));
	return (tcr & ~dart->hw->tcr_4level) == dart->hw->tcr_enabled &&
	       (ttbr & dart->hw->ttbr_valid);
}

static void apple_dart_iounmap_np(void *data)
{
	iounmap((__force void __iomem *)data);
}

static void __iomem *
apple_dart_platform_ioremap_np_resource(struct platform_device *pdev,
					unsigned int index,
					struct resource **res_out)
{
	struct device *dev = &pdev->dev;
	struct resource *res;
	void __iomem *regs;
	int ret;

	res = platform_get_resource(pdev, IORESOURCE_MEM, index);
	if (!res)
		return IOMEM_ERR_PTR(-EINVAL);

	if (!devm_request_mem_region(dev, res->start, resource_size(res),
				     dev_name(dev)))
		return IOMEM_ERR_PTR(-EBUSY);

	regs = ioremap_np(res->start, resource_size(res));
	if (!regs)
		return IOMEM_ERR_PTR(-ENOMEM);

	ret = devm_add_action_or_reset(dev, apple_dart_iounmap_np,
				       (__force void *)regs);
	if (ret)
		return IOMEM_ERR_PTR(ret);

	*res_out = res;
	return regs;
}

static DEFINE_MUTEX(apple_dart_display_irq_lock);
static struct apple_dart *apple_dart_display_irq_peers[2];
static int apple_dart_display_shared_irq = -1;

static irqreturn_t apple_dart_display_pair_irq(int irq, void *data)
{
	irqreturn_t result = IRQ_NONE;

	/* Both admitted suppliers are retained. Removal frees/synchronizes this
	 * action before changing either pointer; the handler takes no pair mutex.
	 */
	for (unsigned int i = 0; i < ARRAY_SIZE(apple_dart_display_irq_peers); i++)
		if (apple_dart_irq(irq, apple_dart_display_irq_peers[i]) == IRQ_HANDLED)
			result = IRQ_HANDLED;
	return result;
}

static int apple_dart_display_irq_request(struct apple_dart *dart)
{
	unsigned int peer = dart->dcp ? 1 : 0;
	int ret;

	guard(mutex)(&apple_dart_display_irq_lock);
	if (apple_dart_display_irq_peers[peer])
		return -EBUSY;
	apple_dart_display_irq_peers[peer] = dart;
	if (!apple_dart_display_irq_peers[!peer])
		return 0; /* Never enable this level IRQ for just one admitted block. */
	if (dart->irq != apple_dart_display_irq_peers[!peer]->irq ||
	    apple_dart_fault_pending(dart) ||
	    apple_dart_fault_pending(apple_dart_display_irq_peers[!peer])) {
		ret = -EIO;
		goto err;
	}
	ret = request_irq(dart->irq, apple_dart_display_pair_irq, IRQF_SHARED,
			 "apple-dart display fault handlers", apple_dart_display_irq_peers);
	if (ret)
		goto err;
	apple_dart_display_shared_irq = dart->irq;
	return 0;
err:
	apple_dart_display_irq_peers[peer] = NULL;
	return ret;
}

static void apple_dart_display_irq_disable(struct apple_dart *dart)
{
	if (dart->irq <= 0 || dart->display_irq_disabled)
		return;
	if (dart->preserve_display) {
		guard(mutex)(&apple_dart_display_irq_lock);
		if (apple_dart_display_shared_irq != dart->irq)
			return;
	}
	dart->display_irq_disabled = true;
	disable_irq(dart->irq);
}

static void apple_dart_display_irq_enable(struct apple_dart *dart)
{
	if (!dart->display_irq_disabled)
		return;
	dart->display_irq_disabled = false;
	if (dart->irq > 0)
		enable_irq(dart->irq);
}

static void apple_dart_free_irq(struct apple_dart *dart)
{
	if (dart->irq < 0)
		return;
	if (dart->host_irq_disabled) {
		WRITE_ONCE(dart->commands_gated, true);
		dart->host_irq_disabled = false;
		enable_irq(dart->irq);
	}
	if (!dart->preserve_display) {
		apple_dart_display_irq_enable(dart);
		free_irq(dart->irq, dart);
		return;
	}
	guard(mutex)(&apple_dart_display_irq_lock);
	if (apple_dart_display_shared_irq >= 0) {
		/* Neither peer may publish DMA after losing shared fault observation. */
		for (unsigned int i = 0; i < ARRAY_SIZE(apple_dart_display_irq_peers); i++)
			if (apple_dart_display_irq_peers[i]) {
				apple_dart_display_irq_enable(apple_dart_display_irq_peers[i]);
				apple_dart_quarantine_borrowed(apple_dart_display_irq_peers[i],
							       "the shared fault IRQ went");
			}
		free_irq(apple_dart_display_shared_irq, apple_dart_display_irq_peers);
		apple_dart_display_shared_irq = -1;
	}
	for (unsigned int i = 0; i < ARRAY_SIZE(apple_dart_display_irq_peers); i++)
		if (apple_dart_display_irq_peers[i] == dart)
			apple_dart_display_irq_peers[i] = NULL;
}

static void apple_dart_parse_sleep_list(struct apple_dart *dart, const struct resource *res,
					const char *name, struct apple_dart_sleep_list *list)
{
	struct device_node *np = dart->dev->of_node;
	unsigned int i;
	u32 *pairs;
	int count;

	count = of_property_count_u32_elems(np, name);
	if (count <= 0)
		return;
	if (count % 2) {
		dev_err(dart->dev, "%s: not a list of offset and value\n", name);
		return;
	}
	pairs = devm_kcalloc(dart->dev, count, sizeof(*pairs), GFP_KERNEL);
	if (!pairs || of_property_read_u32_array(np, name, pairs, count))
		return;
	for (i = 0; i < count; i += 2) {
		if (pairs[i] % 4 || pairs[i] + 4 > resource_size(res)) {
			dev_err(dart->dev, "%s: bad offset %#x\n", name, pairs[i]);
			return;
		}
	}
	list->pairs = pairs;
	list->count = count / 2;
}

/* The config words a sleep list writes: 0x200 to 0x22c and 0x300 to 0x31c. */
#define DART_SLEEP_CFG_WORDS	20

static unsigned int apple_dart_sleep_cfg_off(unsigned int i)
{
	return i < 12 ? 0x200 + 4 * i : 0x300 + 4 * (i - 12);
}

static void apple_dart_sleep_cfg_read(struct apple_dart *dart, u32 *cfg)
{
	unsigned int i;

	for (i = 0; i < DART_SLEEP_CFG_WORDS; i++)
		cfg[i] = readl(dart->regs + apple_dart_sleep_cfg_off(i));
}

/*
 * The DART's address filter, which the loader programs and a real sleep clears: one entry
 * per range, 0x40 apart, written in the order the loader writes them.
 * apple,dapf-ranges gives start and end pairs from the ADT's dapf-instance-0.
 * apple,dapf-ctrl and apple,dapf-r20 give each entry's control and last words.
 * apple,dapf-r0 provides the same control words when apple,dapf-ctrl is absent.
 */
#define DART_DAPF_LOCK		0x208
#define DART_DAPF_LOCKED	BIT(2)
#define DART_DAPF_STRIDE	0x40
#define DART_DAPF_CONFIG	0x31

/*
 * A T8020-layout address filter (the M1 family's) has 16 entries, 0x40 apart: a control
 * word at 0x00 whose low four bits enable the entry, a word at 0x04 and an inclusive range
 * at 0x08 and 0x10. The loader writes them from the ADT's filter-data-instance-0. A deep
 * sleep clears the enable bits and keeps the rest, so a filter that only compares its
 * ranges looks intact while it admits nothing.
 */
#define DART_T8020_DAPF_ENTRIES	16
#define DART_T8020_DAPF_ENABLE	GENMASK(3, 0)

/* How many leading entries to keep: through the last enabled one, 0 with none. */
static unsigned int apple_dart_dapf_t8020_used(const struct apple_dart_dapf_entry *e,
					       unsigned int n)
{
	unsigned int used = 0;

	for (unsigned int i = 0; i < n; i++)
		if (e[i].ctrl & DART_T8020_DAPF_ENABLE)
			used = i + 1;
	return used;
}

/*
 * Whether the live entries are the saved ones, enable bits included. Only the low byte
 * of a control word and all but the low two bits of an end are compared: those are what
 * read back as written.
 */
static bool apple_dart_dapf_t8020_same(const struct apple_dart_dapf_entry *saved,
				       const struct apple_dart_dapf_entry *live,
				       unsigned int n)
{
	for (unsigned int i = 0; i < n; i++)
		if ((saved[i].ctrl ^ live[i].ctrl) & 0xff || saved[i].r4 != live[i].r4 ||
		    saved[i].start != live[i].start || (saved[i].end | 3) != (live[i].end | 3))
			return false;
	return true;
}

static void apple_dart_dapf_t8020_read(struct apple_dart *dart,
				       struct apple_dart_dapf_entry *e, unsigned int n)
{
	for (unsigned int i = 0; i < n; i++) {
		void __iomem *entry = dart->dapf + i * DART_DAPF_STRIDE;

		e[i].ctrl = readl(entry + 0x00);
		e[i].r4 = readl(entry + 0x04);
		e[i].start = readq(entry + 0x08);
		e[i].end = readq(entry + 0x10);
	}
}

/*
 * A T8020-layout DART that names its filter window ("dapf") without apple,dapf-ranges:
 * keep what the loader programmed, read back while the DART is powered at probe, to write
 * it back after a sleep. A filter nothing programmed keeps nothing.
 */
static int apple_dart_dapf_t8020_save(struct apple_dart *dart)
{
	struct apple_dart_dapf_entry live[DART_T8020_DAPF_ENTRIES];
	unsigned int used;

	apple_dart_dapf_t8020_read(dart, live, ARRAY_SIZE(live));
	used = apple_dart_dapf_t8020_used(live, ARRAY_SIZE(live));
	if (!used) {
		dev_info(dart->dev, "address filter not programmed: nothing to keep across sleep\n");
		return 0;
	}
	dart->dapf_saved = devm_kmemdup(dart->dev, live, used * sizeof(*live), GFP_KERNEL);
	if (!dart->dapf_saved)
		return -ENOMEM;
	dart->dapf_saved_count = used;
	dev_dbg(dart->dev, "address filter: %u entries kept for write-back after sleep\n", used);
	return 0;
}

/* After a power-off: write the kept entries back unless they still read as kept. */
static void apple_dart_dapf_t8020_replay(struct apple_dart *dart, bool always)
{
	struct apple_dart_dapf_entry live[DART_T8020_DAPF_ENTRIES];
	unsigned int n = dart->dapf_saved_count;

	apple_dart_dapf_t8020_read(dart, live, n);
	if (!always && apple_dart_dapf_t8020_same(dart->dapf_saved, live, n))
		return;
	/* In the loader's order: each entry's control word last. */
	for (unsigned int i = 0; i < n; i++) {
		void __iomem *entry = dart->dapf + i * DART_DAPF_STRIDE;

		writel(dart->dapf_saved[i].r4, entry + 0x04);
		writeq(dart->dapf_saved[i].start, entry + 0x08);
		writeq(dart->dapf_saved[i].end, entry + 0x10);
		writel(dart->dapf_saved[i].ctrl, entry + 0x00);
	}
	apple_dart_dapf_t8020_read(dart, live, n);
	if (!apple_dart_dapf_t8020_same(dart->dapf_saved, live, n)) {
		dev_err(dart->dev, "address filter write-back didn't take: entry 0 reads %#x %#llx..%#llx\n",
			live[0].ctrl, live[0].start, live[0].end);
		return;
	}
	dev_dbg(dart->dev, "address filter: %u entries written back after the sleep\n", n);
}

static int apple_dart_dapf_parse(struct platform_device *pdev, struct apple_dart *dart)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct resource *res;
	unsigned int i;
	int n, ret;

	/* Some cold-boot paths inherit a DAPF window without replay metadata. */
	if (!of_property_present(np, "apple,dapf-ranges")) {
		if (of_property_present(np, "apple,dapf-r20") ||
		    of_property_present(np, "apple,dapf-ctrl") ||
		    of_property_present(np, "apple,dapf-r0") ||
		    of_property_read_bool(np, "apple,restore-on-power-up"))
			return dev_err_probe(dev, -EINVAL,
					     "DAPF replay requested without apple,dapf-ranges\n");
		return 0;
	}

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "dapf");
	if (!res) {
		if (of_property_present(np, "apple,dapf-r20") ||
		    of_property_present(np, "apple,dapf-ctrl") ||
		    of_property_present(np, "apple,dapf-r0") ||
		    of_property_read_bool(np, "apple,restore-on-power-up"))
			return dev_err_probe(dev, -EINVAL,
					     "DAPF replay needs a dapf register window\n");
		/* Mapping-only ranges (no hardware replay) are parsed on demand. */
		return 0;
	}
	n = of_property_count_u64_elems(np, "apple,dapf-ranges");
	if (n <= 0 || n % 2)
		return dev_err_probe(dev, -EINVAL, "apple,dapf-ranges needs start and end pairs\n");
	dart->dapf_count = n / 2;
	if (dart->dapf_count > resource_size(res) / DART_DAPF_STRIDE)
		return dev_err_probe(dev, -EINVAL, "DAPF region too small for %u ranges\n",
				     dart->dapf_count);

	dart->dapf = devm_platform_ioremap_resource_byname(pdev, "dapf");
	if (IS_ERR(dart->dapf))
		return PTR_ERR(dart->dapf);
	dart->dapf_ranges = devm_kcalloc(dev, n, sizeof(*dart->dapf_ranges), GFP_KERNEL);
	dart->dapf_ctrl = devm_kcalloc(dev, dart->dapf_count, sizeof(*dart->dapf_ctrl), GFP_KERNEL);
	dart->dapf_r20 = devm_kcalloc(dev, dart->dapf_count, sizeof(*dart->dapf_r20), GFP_KERNEL);
	if (!dart->dapf_ranges || !dart->dapf_ctrl || !dart->dapf_r20)
		return -ENOMEM;
	ret = of_property_read_u64_array(np, "apple,dapf-ranges", dart->dapf_ranges, n);
	if (ret)
		return ret;
	for (i = 0; i < dart->dapf_count; i++) {
		dart->dapf_ctrl[i] = DART_DAPF_CONFIG;
		dart->dapf_r20[i] = 1;
	}
	dart->dapf_has_ctrl = of_property_present(np, "apple,dapf-ctrl");
	if (dart->dapf_has_ctrl) {
		if (of_property_count_u32_elems(np, "apple,dapf-ctrl") != dart->dapf_count)
			return dev_err_probe(dev, -EINVAL,
					     "apple,dapf-ctrl length must match apple,dapf-ranges\n");
		ret = of_property_read_u32_array(np, "apple,dapf-ctrl", dart->dapf_ctrl,
						 dart->dapf_count);
		if (ret)
			return ret;
	} else if (of_property_count_u32_elems(np, "apple,dapf-r0") == dart->dapf_count) {
		of_property_read_u32_array(np, "apple,dapf-r0", dart->dapf_ctrl, dart->dapf_count);
	}
	if (of_property_count_u32_elems(np, "apple,dapf-r20") == dart->dapf_count)
		of_property_read_u32_array(np, "apple,dapf-r20", dart->dapf_r20, dart->dapf_count);

	return 0;
}

/* Entry 0 as written: the end reads back with its low two bits set. */
static bool apple_dart_dapf_holds(struct apple_dart *dart)
{
	return (!dart->dapf_has_ctrl ||
		(readl(dart->dapf) & 0xff) == (dart->dapf_ctrl[0] & 0xff)) &&
	       readq(dart->dapf + 0x08) == dart->dapf_ranges[0] &&
	       (readq(dart->dapf + 0x10) | 3) == (dart->dapf_ranges[1] | 3);
}

/*
 * After a power-off, before any consumer's firmware starts. Not while it's kept, unless
 * @always, and not while it's locked. Each entry's config word goes last, after its
 * streams, as macOS writes it.
 */
static void apple_dart_dapf_replay(struct apple_dart *dart, bool always)
{
	unsigned int i;

	if (dart->dapf_saved_count) {
		apple_dart_dapf_t8020_replay(dart, always);
		return;
	}
	if (!dart->dapf || !dart->dapf_count)
		return;
	if (!always && apple_dart_dapf_holds(dart))
		return;
	if (readl(dart->regs + DART_DAPF_LOCK) & DART_DAPF_LOCKED) {
		dev_warn(dart->dev, "DAPF locked after the sleep: not replayed\n");
		return;
	}

	for (i = 0; i < dart->dapf_count; i++) {
		void __iomem *entry = dart->dapf + i * DART_DAPF_STRIDE;

		writel(0, entry + 0x04);
		writeq(dart->dapf_ranges[2 * i], entry + 0x08);
		writeq(dart->dapf_ranges[2 * i + 1], entry + 0x10);
		writel(dart->dapf_r20[i], entry + 0x20);
		writel(dart->dapf_ctrl[i], entry + 0x00);
	}
	/* Its consumer's firmware faults on its first access without it: say so plainly. */
	if (!apple_dart_dapf_holds(dart)) {
		dev_err(dart->dev, "DAPF write-back didn't take: entry 0 reads %#llx..%#llx\n",
			readq(dart->dapf + 0x08), readq(dart->dapf + 0x10));
		return;
	}
	dev_dbg(dart->dev, "DAPF: %u ranges written back after the sleep\n", dart->dapf_count);
}

/*
 * A DART reports its page size in PARAMS1 and, on T8110, its address widths
 * and stream count in PARAMS3/PARAMS4. A register window that is not a DART
 * translation unit reads back a zero address width there. The DMA masks are
 * built from these values, so refuse a block whose topology cannot be a DART.
 */
static bool apple_dart_topology_valid(u32 pgsize, u32 ias, u32 oas,
				      u32 num_streams)
{
	return (pgsize == SZ_4K || pgsize == SZ_16K) &&
	       ias && ias <= 64 && oas && oas <= 64 && num_streams;
}

/*
 * The setup a T8110 DART needs when nothing initialised it before Linux:
 * apple,tunable (applied at every reset), apple,bypass-sids (streams kept in
 * static bypass), apple,full-error-reporting and apple,ctc-flush. Log the
 * identification registers of such a DART.
 */
static int apple_dart_parse_own_setup(struct apple_dart *dart, struct resource *res,
				      const u32 *params)
{
	struct device *dev = dart->dev;
	struct device_node *np = dev->of_node;
	int count, i;
	u32 sid;

	dart->full_errors = of_property_read_bool(np, "apple,full-error-reporting");
	dart->ctc_flush = of_property_read_bool(np, "apple,ctc-flush") &&
			  (params[1] & DART_T8110_PARAMS2_CTC);
	dart->client_partitions = params[0] & DART_T8110_PARAMS1_CLIENT_PARTITIONS;

	if (of_property_present(np, "apple,tunable")) {
		dart->tunables = devm_apple_tunable_parse(dev, np, "apple,tunable", res);
		if (IS_ERR(dart->tunables))
			return dev_err_probe(dev, PTR_ERR(dart->tunables),
					     "failed to parse DART tunables\n");
	}

	count = of_property_count_u32_elems(np, "apple,bypass-sids");
	for (i = 0; i < count; i++) {
		if (of_property_read_u32_index(np, "apple,bypass-sids", i, &sid) ||
		    sid >= dart->num_streams)
			return dev_err_probe(dev, -EINVAL, "invalid bypass stream\n");
		__set_bit(sid, dart->static_bypass);
	}

	if (dart->tunables || count > 0 || dart->full_errors ||
	    of_property_read_bool(np, "apple,ctc-flush"))
		dev_dbg(dev,
			 "params %08x %08x %08x %08x, version %04x, %u streams, AS %u -> %u, protect %08x/%08x, diag lock %08x; %zu tunables%s, %d bypass streams, CTC flush %s\n",
			 params[0], params[1], params[2], params[3], dart->version,
			 dart->num_streams, dart->ias, dart->oas,
			 apple_dart_readl(dart, DART_T8110_PROTECT),
			 apple_dart_readl(dart, DART_T8110_PROTECT_LOCK),
			 apple_dart_readl(dart, DART_T8110_DIAG_LOCK),
			 dart->tunables ? dart->tunables->sz : 0,
			 dart->tunables && !dart->client_partitions ?
				" (no client partitions)" : "",
			 max(count, 0), dart->ctc_flush ? "on" : "off");
	return 0;
}

struct apple_dart_available {
	struct list_head list;
	struct device_node *np;
};

static DEFINE_MUTEX(apple_dart_available_lock);
static LIST_HEAD(apple_dart_available_list);

void apple_dart_make_available(struct device_node *np)
{
	struct apple_dart_available *a;

	guard(mutex)(&apple_dart_available_lock);
	list_for_each_entry(a, &apple_dart_available_list, list)
		if (a->np == np)
			return;
	a = kzalloc_obj(*a);
	if (!a)
		return;
	a->np = of_node_get(np);
	list_add(&a->list, &apple_dart_available_list);
}
EXPORT_SYMBOL_GPL(apple_dart_make_available);

static bool apple_dart_is_available(struct device_node *np)
{
	struct apple_dart_available *a;

	if (!of_property_read_bool(np, "apple,manual-availability"))
		return true;
	guard(mutex)(&apple_dart_available_lock);
	list_for_each_entry(a, &apple_dart_available_list, list)
		if (a->np == np)
			return true;
	return false;
}

/* Whether @consumer names @dart_np in its iommus. */
static bool apple_dart_np_is_iommu_of(const struct device_node *consumer,
				      const struct device_node *dart_np)
{
	struct of_phandle_args args;

	for (int i = 0; !of_parse_phandle_with_args(consumer, "iommus", "#iommu-cells", i, &args);
	     i++) {
		bool match = args.np == dart_np;

		of_node_put(args.np);
		if (match)
			return true;
	}
	return false;
}

enum apple_dart_t8132_dcp_role {
	APPLE_DART_T8132_DCP_NONE,
	APPLE_DART_T8132_DCP_INT_FW,
	APPLE_DART_T8132_DCP_INT_DISP,
	APPLE_DART_T8132_DCP_EXT_FW,
	APPLE_DART_T8132_DCP_EXT_DISP,
};

enum apple_dart_t8132_dcp_mode {
	APPLE_DART_T8132_DCP_MODE_NONE,
	APPLE_DART_T8132_DCP_MODE_V27_MIRROR,
	APPLE_DART_T8132_DCP_MODE_M4_BORROWED,
	APPLE_DART_T8132_DCP_MODE_REFUSED,
};

/*
 * Find the T8132 display processor (internal apple,t8132-dcp or external
 * apple,t8132-dcpext) that names @dart_np in its own iommus (firmware DART)
 * or in a child's iommus (PIODMA/display DART). Searches all nodes regardless
 * of status so an un-handed-over or disabled display processor's DART is still
 * recognized and left untouched without relying on hardcoded MMIO addresses.
 * Returns a referenced owner node in *@owner_out when role != NONE.
 */
static enum apple_dart_t8132_dcp_role
apple_dart_find_t8132_dcp(const struct device_node *dart_np,
			  struct device_node **owner_out)
{
	static const struct {
		const char *compat;
		enum apple_dart_t8132_dcp_role fw;
		enum apple_dart_t8132_dcp_role disp;
	} types[] = {
		{ "apple,t8132-dcp", APPLE_DART_T8132_DCP_INT_FW,
		  APPLE_DART_T8132_DCP_INT_DISP },
		{ "apple,t8132-dcpext", APPLE_DART_T8132_DCP_EXT_FW,
		  APPLE_DART_T8132_DCP_EXT_DISP },
	};
	struct device_node *np, *child;

	*owner_out = NULL;
	for (unsigned int i = 0; i < ARRAY_SIZE(types); i++) {
		for_each_compatible_node(np, NULL, types[i].compat) {
			if (apple_dart_np_is_iommu_of(np, dart_np)) {
				*owner_out = np;
				return types[i].fw;
			}
			for_each_child_of_node(np, child) {
				if (apple_dart_np_is_iommu_of(child, dart_np)) {
					of_node_put(child);
					*owner_out = np;
					return types[i].disp;
				}
			}
		}
	}
	return APPLE_DART_T8132_DCP_NONE;
}

/*
 * Decide how a T8132 display DART is handled purely from the handoff on its
 * owning DCP node (@owner):
 * - firmware-27 clocks (apple,clock-ids, with no explicit ready=0 refusal):
 *   locked roots kept via fw_mirror (ordinary IOMMU domains);
 * - M4 retained handoff (26.6.2 firmware with apple,t8132-dcp-firmware-ready=1
 *   or absent marker for internal; 26.6.2 with apple,t8132-dcpext-firmware-ready=1
 *   for external): borrowed live display tables (preserve_display);
 * - anything else (disabled DCP, missing/refused handoff): leave untouched.
 */
static enum apple_dart_t8132_dcp_mode
apple_dart_classify_t8132_dcp(enum apple_dart_t8132_dcp_role role,
			      const struct device_node *owner)
{
	if (role == APPLE_DART_T8132_DCP_NONE)
		return APPLE_DART_T8132_DCP_MODE_NONE;
	if (!owner || !of_device_is_available(owner))
		return APPLE_DART_T8132_DCP_MODE_REFUSED;
	if (apple_t8132_dcp_v27_clocks_ready(owner))
		return APPLE_DART_T8132_DCP_MODE_V27_MIRROR;
	if (role == APPLE_DART_T8132_DCP_INT_FW ||
	    role == APPLE_DART_T8132_DCP_INT_DISP) {
		return apple_t8132_dcp_m4_ready(owner) ?
			APPLE_DART_T8132_DCP_MODE_M4_BORROWED :
			APPLE_DART_T8132_DCP_MODE_REFUSED;
	}
	return apple_t8132_dcpext_m4_ready(owner) ?
		APPLE_DART_T8132_DCP_MODE_M4_BORROWED :
		APPLE_DART_T8132_DCP_MODE_REFUSED;
}

/*
 * Map an external T8132 DCP node to its ADT descriptor entry via its DT
 * apple,dcp-index property (1 -> dcpext0, 2 -> dcpext1), falling back to the
 * dcpext0/dcpext1 aliases if the index property is absent.
 */
static const struct dcp_adt_instance *
apple_dart_t8132_ext_instance(const struct device_node *owner)
{
	u32 index;

	if (!owner)
		return NULL;
	if (!of_property_read_u32(owner, "apple,dcp-index", &index) &&
	    index >= 1 && index <= ARRAY_SIZE(dcp_adt_external))
		return &dcp_adt_external[index - 1];

	for (unsigned int i = 0; i < ARRAY_SIZE(dcp_adt_external); i++) {
		struct device_node *alias = of_find_node_by_path(dcp_adt_external[i].dcp);
		bool match = alias == owner;

		of_node_put(alias);
		if (match)
			return &dcp_adt_external[i];
	}
	return NULL;
}

static bool apple_dart_serves_t8152_dcp(const struct device_node *dart_np)
{
	struct device_node *np, *child;
	bool serves = false;

	for_each_compatible_node(np, NULL, "apple,t8152-dcp") {
		if (serves || !of_device_is_available(np))
			continue;
		serves = apple_dart_np_is_iommu_of(np, dart_np);
		for_each_available_child_of_node(np, child)
			if (!serves && apple_dart_np_is_iommu_of(child, dart_np))
				serves = true;
	}
	return serves;
}

/*
 * Whether a locked DART keeps its firmware's roots and mirrors Linux mappings
 * into them (fw_mirror): it is locked, its boot loader handed over no reserved
 * tables (fw_handoff), and no display driver borrows its live roots
 * (preserve_display). That is the DART's own state; which DARTs take it is the
 * SoC's (T6041, T6050, T8140, T8142: every one) or, on T8132, the DARTs of its
 * handed-over internal or external display processors (@t8132_dcp). Other
 * locked T8132 DARTs, the PMP's among them, keep the retained-root path they
 * always had.
 */
static bool apple_dart_selects_fw_mirror(const struct apple_dart *dart,
					 const struct device_node *np, bool t8132_dcp)
{
	if (!dart->locked || dart->fw_handoff || dart->preserve_display)
		return false;
	return apple_dart_keeps_locked_roots(np) || t8132_dcp;
}

/*
 * While the resuming boot kernel is still waiting to load a hibernation image,
 * probing a hardware-locked DART would attach default IOMMU domains and
 * overwrite the boot loader's live L1 page tables (e.g. disp0 scanout and
 * quiesced DCP) with pointers to transient boot-kernel L2 pages.
 * swsusp_arch_resume() then overwrites those transient L2 pages with the
 * restored OS image while the display pipe is still actively scanning out,
 * triggering bus/DAPF faults and wedging the internal DCP before the restored
 * kernel runs. Defer hardware-locked DARTs (leaving software-retained DARTs
 * such as T8152 sbr_dart, which carries MTP HID keyboard DMA, free to probe
 * for LUKS passphrase entry) until hibernate_clear_resume_pending() confirms
 * a normal boot.
 */
static bool apple_dart_hib_defer_probe(bool hw_locked, bool resume_pending)
{
	return hw_locked && resume_pending;
}

#define DART_MAX_SLEEP_PASSTHROUGH 8

/*
 * Protects slot updates during probe/remove only. The committed-sleep enter
 * and exit hooks run with local IRQs masked, all other CPUs parked, and
 * dpm_suspend_noirq() complete, so they scan the fixed array with READ_ONCE()
 * and never take a lock that a parked CPU could hold.
 */
static DEFINE_SPINLOCK(apple_dart_sleep_passthrough_lock);
static struct apple_dart *apple_dart_sleep_passthrough_darts[DART_MAX_SLEEP_PASSTHROUGH];

static int apple_dart_sleep_passthrough_register(struct apple_dart *dart)
{
	unsigned int i, free_slot = DART_MAX_SLEEP_PASSTHROUGH;

	guard(spinlock_irqsave)(&apple_dart_sleep_passthrough_lock);
	for (i = 0; i < DART_MAX_SLEEP_PASSTHROUGH; i++) {
		if (apple_dart_sleep_passthrough_darts[i] == dart)
			return 0;
		if (!apple_dart_sleep_passthrough_darts[i] &&
		    free_slot == DART_MAX_SLEEP_PASSTHROUGH)
			free_slot = i;
	}
	if (free_slot == DART_MAX_SLEEP_PASSTHROUGH)
		return -ENOSPC;
	WRITE_ONCE(apple_dart_sleep_passthrough_darts[free_slot], dart);
	return 0;
}

static void apple_dart_sleep_passthrough_unregister(struct apple_dart *dart)
{
	unsigned int i;

	guard(spinlock_irqsave)(&apple_dart_sleep_passthrough_lock);
	for (i = 0; i < DART_MAX_SLEEP_PASSTHROUGH; i++) {
		if (apple_dart_sleep_passthrough_darts[i] == dart)
			WRITE_ONCE(apple_dart_sleep_passthrough_darts[i], NULL);
	}
}

static int apple_dart_probe(struct platform_device *pdev)
{
	int ret, sid;
	u32 dart_params[4] = {};
	struct device_node *pd_np;
	struct resource *res;
	struct apple_dart *dart;
	struct device *dev = &pdev->dev;
	u64 dma_range[2];
	bool tunneled = dev->of_node->parent &&
			 of_node_name_prefix(dev->of_node->parent,
					     "usb4-pcie-tunnel-");
	bool j713_display = false, j713_dcpext = false, j713_dispext = false;
	bool j713_radio, t8132_dcp = false, t8132_dcpext = false;
	bool t8152_dcp = false;
	bool dcp_fw_dart = false;
	const struct dcp_adt_instance *dcp_instance = NULL;
	bool cold_avd = of_device_is_compatible(dev->of_node, "apple,t8152-avd-dart");
	bool cold_ave = of_device_is_compatible(dev->of_node, "apple,t8152-ave-dart");
	bool cold_jpeg = of_device_is_compatible(dev->of_node, "apple,t8152-jpeg-dart");
	bool cold_apr = of_device_is_compatible(dev->of_node, "apple,t8152-apr-dart");
	bool cold_ane_gen3 = of_device_is_compatible(dev->of_node, "apple,t8152-ane-dart");
	bool cold_scaler = of_device_is_compatible(dev->of_node, "apple,t8152-scaler-dart");
	bool cold_isoc = of_device_is_compatible(dev->of_node, "apple,t8152-disp-isoc-dart");
	bool cold_sep = of_device_is_compatible(dev->of_node, "apple,t8152-sep-dart");
	bool cold_sio = of_device_is_compatible(dev->of_node, "apple,t8152-sio-dart");

	/*
	 * Classify any T8132 display DART from the handoff of the DCP node
	 * that references it (in its own iommus or its PIODMA child's iommus),
	 * rather than from hardcoded MMIO addresses or global version checks.
	 */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (res && !tunneled &&
	    of_device_is_compatible(dev->of_node, "apple,t8132-dart")) {
		struct device_node *dcp_owner = NULL;
		enum apple_dart_t8132_dcp_role role;
		enum apple_dart_t8132_dcp_mode mode;

		role = apple_dart_find_t8132_dcp(dev->of_node, &dcp_owner);
		mode = apple_dart_classify_t8132_dcp(role, dcp_owner);

		switch (mode) {
		case APPLE_DART_T8132_DCP_MODE_NONE:
			break;
		case APPLE_DART_T8132_DCP_MODE_V27_MIRROR:
			if (role == APPLE_DART_T8132_DCP_INT_FW ||
			    role == APPLE_DART_T8132_DCP_INT_DISP)
				t8132_dcp = true;
			else
				t8132_dcpext = true;
			break;
		case APPLE_DART_T8132_DCP_MODE_M4_BORROWED:
			if (role == APPLE_DART_T8132_DCP_INT_FW ||
			    role == APPLE_DART_T8132_DCP_INT_DISP) {
				if (!IS_ENABLED(CONFIG_APPLE_DART_J713_DCP)) {
					of_node_put(dcp_owner);
					return dev_err_probe(dev, -EOPNOTSUPP,
						"retained T8132 display requires CONFIG_APPLE_DART_J713_DCP=y\n");
				}
				j713_display = true;
				dcp_fw_dart = role == APPLE_DART_T8132_DCP_INT_FW;
				dcp_instance = &dcp_adt_internal;
			} else {
				if (role == APPLE_DART_T8132_DCP_EXT_DISP) {
					struct platform_device *owner_dev =
						of_find_device_by_node(dcp_owner);
					/*
					 * Probed at boot in the loader's state. Not once the
					 * dcpext's driver has its session: its firmware may
					 * have the DART off.
					 */
					bool session = owner_dev &&
						device_is_bound(&owner_dev->dev);

					if (owner_dev)
						put_device(&owner_dev->dev);
					if (session) {
						of_node_put(dcp_owner);
						dev_info(dev, "External DCP session already running: display DART left untouched\n");
						return -ENODEV;
					}
				}
				dcp_instance = apple_dart_t8132_ext_instance(dcp_owner);
				if (!IS_ENABLED(CONFIG_APPLE_DART_J713_DCP) || !dcp_instance) {
					of_node_put(dcp_owner);
					dev_info(dev, "Leaving inherited external display DART untouched\n");
					return -ENODEV;
				}
				if (role == APPLE_DART_T8132_DCP_EXT_FW) {
					j713_dcpext = true;
					dcp_fw_dart = true;
				} else {
					j713_dispext = true;
				}
			}
			break;
		case APPLE_DART_T8132_DCP_MODE_REFUSED:
			of_node_put(dcp_owner);
			if (role == APPLE_DART_T8132_DCP_INT_FW ||
			    role == APPLE_DART_T8132_DCP_INT_DISP)
				dev_info(dev, "Leaving inherited display DART untouched\n");
			else
				dev_info(dev, "Leaving inherited external display DART untouched\n");
			return -ENODEV;
		}
		of_node_put(dcp_owner);
	}
	/*
	 * A T8152 internal DCP enabled by the loader runs the firmware-27
	 * backend on locked Gen3 roots (fw_mirror below). Scope this to DARTs
	 * serving an available apple,t8152-dcp node so J873g's
	 * apple,t8152-dcp-iboot Gen3 display DARTs remain unchanged.
	 */
	t8152_dcp = res && !tunneled &&
		of_device_is_compatible(dev->of_node, "apple,t8152-dart-gen3") &&
		apple_dart_serves_t8152_dcp(dev->of_node);
	/* The radio DART's fault interrupt is not described by the loader. */
	j713_radio = res && !tunneled && apple_t8132_managed_radio() &&
		of_device_is_compatible(dev->of_node, "apple,t8132-dart") &&
		res->start == 0x490000000ULL;

	/* Its registers answer only once its client is up */
	if (!apple_dart_is_available(dev->of_node))
		return dev_err_probe(dev, -EPROBE_DEFER, "waiting for its client\n");

	dart = kzalloc(sizeof(*dart), GFP_KERNEL);
	if (!dart)
		return -ENOMEM;
	ret = devm_add_action_or_reset(dev, apple_dart_release, dart);
	if (ret)
		return ret;

	dart->dev = dev;
	dart->hw = of_device_get_match_data(dev);
	dart->tunneled = tunneled;
	/* Streams 0-2 of the AVD instance, the ones the decoder uses. */
	if (cold_avd) {
		dart->cold_gen3 = true;
		dart->cold_gen3_sids = 0x7;
	}
	/* Streams 0-15 of the AVE instance (ADT sid-count = 16). */
	if (cold_ave) {
		dart->cold_gen3 = true;
		dart->cold_gen3_sids = 0xffff;
	}
	/* Streams 0-1 of the JPEG instance (jpeg0 and jpeg1). */
	if (cold_jpeg) {
		dart->cold_gen3 = true;
		dart->cold_gen3_sids = 0x3;
	}
	/* Stream 1 of the APR (ProRes) instance (ADT sid-count = 16). */
	if (cold_apr) {
		dart->cold_gen3 = true;
		dart->cold_gen3_sids = BIT(1);
	}
	/* Stream 0 of each T8152 ANE Gen3 instance (four-level 42-bit tables). */
	if (cold_ane_gen3) {
		dart->cold_gen3 = true;
		dart->cold_gen3_sids = BIT(0);
		dart->cold_gen3_4level = true;
	}
	/* Streams 0-1 of the T8152 scaler Gen3 instance (pixel data and PIODMA). */
	if (cold_scaler) {
		dart->cold_gen3 = true;
		dart->cold_gen3_sids = 0x3;
	}
	/* Stream 0 of the T8152 SEP Gen3 instance (four-level 42-bit tables). */
	if (cold_sep) {
		dart->cold_gen3 = true;
		dart->cold_gen3_sids = BIT(0);
		dart->cold_gen3_4level = true;
	}
	/* Streams 0 (SIO) and 1 (AES) of the T8152 SIO Gen3 instance (four-level 42-bit tables). */
	if (cold_sio) {
		dart->cold_gen3 = true;
		dart->cold_gen3_sids = BIT(0) | BIT(1);
		dart->cold_gen3_4level = true;
	}
	if (cold_isoc) {
		dart->cold_gen3 = true;
		dart->cold_gen3_sids = BIT(30);
	}
	if (of_device_is_compatible(dev->of_node, "apple,t8152-acio-dart")) {
		dart->cold_gen3 = true;
		dart->cold_gen3_sids = 0x0fff0fff;
	}
	if (of_device_is_compatible(dev->of_node, "apple,t8152-pciec-dart")) {
		dart->cold_gen3 = true;
		dart->cold_gen3_pcie = true;
		dart->cold_gen3_sids = U32_MAX;
	}
	dart->cold_ane = of_device_is_compatible(dev->of_node, "apple,t8140-ane-dart") ||
			 of_device_is_compatible(dev->of_node, "apple,t8142-ane-dart");
	if (dart->cold_ane && !IS_BUILTIN(CONFIG_APPLE_DART))
		return -EOPNOTSUPP;
	dart->isp_host = of_device_is_compatible(dev->of_node, "apple,t6050-isp-dart");
	dart->isp_sleep = dart->isp_host && apple_t6050_sleep_described();
	dart->per_stream = dart->isp_host ||
			   of_device_is_compatible(dev->of_node, "apple,t8140-dart") ||
			   of_device_is_compatible(dev->of_node, "apple,t8142-dart");
	if (of_property_present(dev->of_node, "apple,managed-sids")) {
		u32 ids[2];

		if (!IS_BUILTIN(CONFIG_APPLE_DART))
			return dev_err_probe(dev, -EOPNOTSUPP,
					     "managed radio requires built-in DART support\n");
		if (!j713_radio ||
		    of_property_count_u32_elems(dev->of_node, "apple,managed-sids") != 2 ||
		    of_property_read_u32_array(dev->of_node, "apple,managed-sids", ids, 2) ||
		    ids[0] != 1 || ids[1] != 2)
			return -EINVAL;
		dart->managed_sids = BIT(1) | BIT(2);
		/* An identity-mapped page needs a 36-bit, 3-level table. */
		if (of_property_present(dev->of_node, "apple,sid16-page") &&
		    (of_property_read_u64(dev->of_node, "apple,sid16-page", &dart->sid16_page) ||
		     !dart->sid16_page || !IS_ALIGNED(dart->sid16_page, SZ_16K) ||
		     dart->sid16_page >= BIT_ULL(36)))
			return dev_err_probe(dev, -EINVAL, "invalid apple,sid16-page\n");
	}
	spin_lock_init(&dart->managed_lock);
	ret = apple_dart_cio_init(dart, resource_size(res), j713_display);
	if (ret)
		return ret;
	dart->preserve_display = j713_display || j713_dcpext || j713_dispext;
	dart->dispext = j713_dispext;
	dart->power_gated = j713_dispext;
	if (j713_display && of_property_present(dev->of_node, "apple,clock-protection")) {
		/* Its DCP can power it down: see apple_dart_dcp_power_off(). */
		dart->ps_prot = syscon_regmap_lookup_by_phandle_args(dev->of_node,
								     "apple,clock-protection",
								     1, &dart->ps_prot_slice);
		if (IS_ERR(dart->ps_prot))
			return dev_err_probe(dev, PTR_ERR(dart->ps_prot),
					     "clock-protection bank\n");
		if (dart->ps_prot_slice >= APPLE_PS_PROT_SLICES)
			return -EINVAL;
		dart->power_gated = true;
	}
	spin_lock_init(&dart->pm_gate_lock);
	init_waitqueue_head(&dart->pm_wq);
	dart->dcp_instance = dcp_instance;
	if (tunneled) {
		pd_np = of_parse_phandle(dev->of_node, "power-domains", 0);
		if (pd_np) {
			dart->power_retained =
				of_property_read_bool(pd_np, "apple,always-on");
			of_node_put(pd_np);
		}
	}
	spin_lock_init(&dart->lock);
	sema_init(&dart->v27_lifecycle, 1);
	INIT_LIST_HEAD(&dart->v27_clients);
	atomic_set(&dart->v27_ops, 0);
	dart->v27_provider = res && apple_dart_v27_provider(dev, res->start);
	platform_set_drvdata(pdev, dart);

	/*
	 * PCIe-C is a cable-powered aperture whose writes must complete before
	 * the following transaction.  The normal arm64 ioremap() mapping is
	 * Device-nGnRE and allowed the first posted DART reset write to surface as
	 * an asynchronous external abort at a later instruction.  The same
	 * reset sequence is stable with a Device-nGnRnE mapping, and PCI
	 * configuration forwarding already requires the same non-posted
	 * ordering.  Keep ordinary always-on DARTs on their existing mapping.
	 */
	if (tunneled)
		dart->regs = apple_dart_platform_ioremap_np_resource(pdev, 0,
							      &res);
	else if (dart->managed_sids || dart->preserve_display || dart->cold_ane)
		dart->regs = apple_dart_retained_ioremap(dart, res);
	else
		dart->regs = devm_platform_get_and_ioremap_resource(pdev, 0,
							     &res);
	if (IS_ERR(dart->regs))
		return PTR_ERR(dart->regs);

	if (resource_size(res) < 0x4000) {
		dev_err(dev, "MMIO region too small (%pr)\n", res);
		return -EINVAL;
	}
	if (platform_get_resource_byname(pdev, IORESOURCE_MEM, "gapf")) {
		dart->gapf = devm_platform_ioremap_resource_byname(pdev, "gapf");
		if (IS_ERR(dart->gapf))
			return PTR_ERR(dart->gapf);
		/* Read at its first use, a sleep's: a boot without one never touches it. */
		dart->gapf_boot = U32_MAX;
		dart->gapf_protect = APPLE_DART_GAPF_PROTECT;
	} else if (platform_get_resource_byname(pdev, IORESOURCE_MEM, "ps-wr-dis")) {
		u32 bit;

		/*
		 * T8142: the SPTM's dart-ps-wr-dis-entries give each DART a bit in a register
		 * of a PSWRDIS block instead of a GAPF slice. The register is shared, so
		 * only this DART's bit is ever changed: nothing of the boot value is put
		 * back (gapf_boot stays 0).
		 */
		ret = of_property_read_u32(dev->of_node, "apple,ps-wr-dis-bit", &bit);
		if (ret || bit > 31)
			return dev_err_probe(dev, ret ?: -EINVAL,
					     "ps-wr-dis needs apple,ps-wr-dis-bit\n");
		dart->gapf = devm_platform_ioremap_resource_byname(pdev, "ps-wr-dis");
		if (IS_ERR(dart->gapf))
			return PTR_ERR(dart->gapf);
		dart->gapf_protect = BIT(bit);
	}
	dart->restore_on_power_up = cold_ane_gen3 || cold_avd || cold_ave ||
				    cold_jpeg || cold_apr || cold_isoc ||
				    of_device_is_compatible(dev->of_node,
							    "apple,t8152-acio-dart") ||
				    of_device_is_compatible(dev->of_node,
							    "apple,t8152-pciec-dart") ||
				    of_property_read_bool(dev->of_node,
							  "apple,restore-on-power-up");
	dart->keep_live =
		of_property_read_bool(dev->of_node, "apple,keep-live-across-sleep");
	dart->sleep_clears_lock = dart->hw->sleep_clears_lock ||
				  (of_device_is_compatible(dev->of_node, "apple,t8152-dart") &&
				   of_property_present(dev->of_node, "apple,retain-translation"));
	ret = apple_dart_dapf_parse(pdev, dart);
	if (ret)
		return ret;
	if (!dart->dapf_count &&
	    (dart->hw->type == DART_T8020 || dart->hw->type == DART_T6000) &&
	    platform_get_resource_byname(pdev, IORESOURCE_MEM, "dapf")) {
		/* Read back once the DART is powered, below. */
		dart->dapf = devm_platform_ioremap_resource_byname(pdev, "dapf");
		if (IS_ERR(dart->dapf))
			return PTR_ERR(dart->dapf);
	}
	if (tunneled) {
		dart->tunables = devm_apple_tunable_parse(dev, dev->of_node,
							  "apple,tunable", res);
		if (IS_ERR(dart->tunables)) {
			/*
			 * T8110 publishes tunables and the driver requires them.
			 * A t8103 PCIe-C DART may omit them. Its values include
			 * the configuration lock, which has to be written after
			 * the translation context is programmed, so leave them
			 * off until that ordering exists.
			 */
			if (PTR_ERR(dart->tunables) == -ENOENT &&
			    dart->hw->type != DART_T8110) {
				dart->tunables = NULL;
			} else {
				return dev_err_probe(dev, PTR_ERR(dart->tunables),
						     "failed to parse PCIe-C DART tunables\n");
			}
		}
	}
	dart->resume_tunables = devm_apple_tunable_parse(dev, dev->of_node,
							 "apple,resume-tunable", res);
	if (IS_ERR(dart->resume_tunables)) {
		if (PTR_ERR(dart->resume_tunables) != -ENOENT)
			return dev_err_probe(dev, PTR_ERR(dart->resume_tunables),
					     "failed to parse resume tunables\n");
		dart->resume_tunables = NULL;
	}

	if (j713_dcpext || j713_dispext) {
		/*
		 * Its fault IRQ is shared with the external display DART, which is
		 * not admitted: never enable that level IRQ for one block alone.
		 */
		dart->irq = -1;
	} else if (dart->hw->gen3) {
		/*
		 * Gen3 reports a fault like a v2 DART: the per-SID exception
		 * bitmap and records, acknowledged by writing the bitmap back
		 * (apple_dart_t8110_v2_irq()). Only the unlock after a
		 * lock-on-error exception differs: see apple_dart_t8110_v2_unlock().
		 */
		dart->irq = platform_get_irq_optional(pdev, 0);
		if (dart->irq == -ENXIO)
			dart->irq = -1;
		else if (dart->irq < 0)
			return dart->irq;
	} else if (dart->preserve_display || j713_radio) {
		dart->irq = platform_get_irq_optional(pdev, 0);
		if (dart->irq == -ENXIO)
			dart->irq = -1;
		else if (dart->irq < 0)
			return dart->irq;
	} else {
		dart->irq = platform_get_irq(pdev, 0);
		if (dart->irq < 0)
			return -ENODEV;
	}

	if (dart->managed_sids && dart->irq < 0)
		return dev_err_probe(dev, -ENODEV, "managed radio requires a fault IRQ\n");

	ret = devm_clk_bulk_get_all(dev, &dart->clks);
	if (ret < 0)
		return ret;
	dart->num_clks = ret;
	if (dart->managed_sids && dart->num_clks)
		return -EINVAL;
	/* This inherited profile has no managed clocks; do not acquire new ones. */
	if (dart->preserve_display && dart->num_clks)
		return -ENODEV;

	ret = clk_bulk_prepare_enable(dart->num_clks, dart->clks);
	if (ret)
		return ret;

	pm_runtime_get_noresume(dev);
	pm_runtime_set_active(dev);
	pm_runtime_irq_safe(dev);

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		goto err_clk_disable;
	if (tunneled && dart->tunables && !dart->cold_gen3) {
		dev_dbg(dev, "applying %zu PCIe-C DART tunables\n",
			dart->tunables->sz);
		apple_dart_apply_tunables(dart, dart->tunables);
	}

	if (tunneled) {
		/*
		 * The parameter registers of a tunneled DART cannot be read
		 * safely at this point of PCIe tunnel activation: the read
		 * raises an asynchronous SError.  The topology is fixed
		 * instead.  T8110 is 16 KiB pages, 42-bit addresses, 64
		 * streams and four levels.  A T8020 PCIe-C DART is 16 KiB
		 * pages, a 32-bit IOVA, a 36-bit PA and as many streams as its
		 * register block describes.
		 *
		 * The T8110 PCIe-C DARTs on T8112 (M2) and T600x (M1
		 * Pro/Max/Ultra) are 32-bit IOVA spaces (vm-base 0, vm-size
		 * <= 4 GiB in the ADT; T602x aliases at 1 TiB via
		 * apple,dma-offset, and M3 and later start at 1 TiB + 2 MiB).
		 * A four-level, 42-bit table there leaves every upstream DMA
		 * read to be Completer-Aborted without a DART fault.  Select
		 * the three-level, 32-bit profile when the DT's DMA window
		 * (with any apple,dma-offset) fits within 32 bits, or when
		 * apple,dma-range is omitted on a legacy T8112 DT.
		 */
		if (dart->cold_gen3_pcie) {
			dart->pgsize = SZ_16K;
			dart->supports_bypass = true;
			dart->ias = 42;
			dart->oas = 42;
			dart->num_streams = 256;
			dart->four_level = false;
			dart->version = 0x300;
		} else if (dart->hw->type == DART_T8110) {
			bool iova32 = apple_dart_pciec_iova32(dev->of_node);

			dart->pgsize = 1 << DART_PCIEC_PAGE_SHIFT;
			dart->supports_bypass = true;
			dart->ias = iova32 ? 32 : DART_PCIEC_ADDR_WIDTH;
			dart->oas = DART_PCIEC_ADDR_WIDTH;
			dart->num_streams = DART_PCIEC_STREAMS;
			dart->four_level = !iova32;
			/* T8132 PCIe-C DARTs keep per-stream exception records. */
			if (of_device_is_compatible(dev->of_node, "apple,t8132-dart"))
				dart->version = 0x0202;
		} else {
			dart->pgsize = 1 << DART_PCIEC_PAGE_SHIFT;
			dart->supports_bypass = false;
			dart->ias = 32;
			dart->oas = dart->hw->oas;
			dart->num_streams = dart->hw->max_sid_count;
			dart->four_level = false;
		}
		dev_dbg(dev,
			"PCIe-C DART using fixed topology: pagesize %#x, %u streams, AS %u -> %u\n",
			dart->pgsize, dart->num_streams, dart->ias, dart->oas);
		goto params_done;
	}

	dart_params[0] = apple_dart_readl(dart, DART_PARAMS1);
	dart_params[1] = apple_dart_readl(dart, DART_PARAMS2);
	dart->pgsize = 1 << FIELD_GET(DART_PARAMS1_PAGE_SHIFT, dart_params[0]);
	dart->supports_bypass = dart_params[1] & DART_PARAMS2_BYPASS_SUPPORT;

	switch (dart->hw->type) {
	case DART_T8020:
	case DART_T6000:
		dart->ias = 32;
		dart->oas = dart->hw->oas;
		dart->num_streams = dart->hw->max_sid_count;
		break;

	case DART_T8110:
		dart_params[2] = apple_dart_readl(dart, DART_T8110_PARAMS3);
		dart->ias = FIELD_GET(DART_T8110_PARAMS3_VA_WIDTH, dart_params[2]);
		dart->oas = FIELD_GET(DART_T8110_PARAMS3_PA_WIDTH, dart_params[2]);
		dart_params[3] = apple_dart_readl(dart, DART_T8110_PARAMS4);
		dart->num_streams = FIELD_GET(DART_T8110_PARAMS4_NUM_SIDS,
					      dart_params[3]);
		dart->four_level = dart->ias > 36;
		dart->version = dart_params[2] & GENMASK(15, 0);
		break;
	}

params_done:
	if (!apple_dart_topology_valid(dart->pgsize, dart->ias, dart->oas,
				       dart->num_streams)) {
		ret = dev_err_probe(dev, -ENODEV,
				    "not a DART translation unit: params %08x %08x %08x %08x (page size %#x, AS %u -> %u, %u streams)\n",
				    dart_params[0], dart_params[1], dart_params[2],
				    dart_params[3], dart->pgsize, dart->ias,
				    dart->oas, dart->num_streams);
		goto err_clk_disable;
	}

	if (dart->dapf && !dart->dapf_count) {
		ret = apple_dart_dapf_t8020_save(dart);
		if (ret)
			goto err_clk_disable;
	}

	if (!tunneled && dart->hw->type == DART_T8110) {
		ret = apple_dart_parse_own_setup(dart, res, dart_params);
		if (ret)
			goto err_clk_disable;
	}

	dart->dma_min = 0;
	dart->dma_max = DMA_BIT_MASK(dart->ias);
	dart->dma_offset = 0;

	ret = of_property_read_u64_array(dev->of_node, "apple,dma-range", dma_range, 2);
	if (ret == -EINVAL) {
		ret = 0;
	} else if (ret) {
		goto err_clk_disable;
	} else {
		dart->dma_min = dma_range[0];
		ret = apple_dart_dma_window(dma_range[0], dma_range[1], &dart->dma_max);
		if (ret)
			goto err_clk_disable;
		if (!apple_dart_dma_window_aligned(dart->dma_min, dart->dma_max,
						   dart->pgsize)) {
			ret = -EINVAL;
			goto err_clk_disable;
		}
		if ((dart->dma_min ^ dart->dma_max) & ~DMA_BIT_MASK(dart->ias)) {
			dev_err(&pdev->dev, "Invalid DMA range for ias=%d\n",
				dart->ias);
			ret = -EINVAL;
			goto err_clk_disable;
		}
		dev_dbg(&pdev->dev, "Limiting DMA range to %pad..%pad\n",
			 &dart->dma_min, &dart->dma_max);
	}

	/*
	 * A 32-bit PCIe-C DART shares bus space with the host bridge's MSI
	 * doorbell at 0xfffff000: an endpoint write there is an MSI, not DMA.
	 * Keep the last page out of the IOVA space even if apple,dma-range
	 * spans all 4 GiB.
	 */
	if (tunneled && dart->ias == 32) {
		ret = apple_dart_pciec_clamp_doorbell(dart->dma_min,
						      &dart->dma_max,
						      dart->pgsize);
		if (ret)
			goto err_clk_disable;
	}

	ret = of_property_read_u64(dev->of_node, "apple,dma-offset",
				   &dart->dma_offset);
	if (ret == -EINVAL) {
		dart->dma_offset = 0;
		ret = 0;
	} else if (ret) {
		goto err_clk_disable;
	} else if (dart->dma_offset > DMA_BIT_MASK(dart->ias) ||
		   dart->dma_max > DMA_BIT_MASK(dart->ias) - dart->dma_offset) {
		dev_err(dev, "Invalid DMA offset for ias=%u\n", dart->ias);
		ret = -EINVAL;
		goto err_clk_disable;
	} else {
		dev_dbg(dev,
			"aliasing DMA range %pad..%pad at DART offset %pad\n",
			&dart->dma_min, &dart->dma_max, &dart->dma_offset);
	}

	/*
	 * Older FDTs described the T602x PCIe-C DART-visible 1 TiB window
	 * directly. PCIe endpoints cannot issue those addresses: the host bridge
	 * accepts the upper 2 GiB of its 32-bit bus window and adds the 1 TiB
	 * alias before DART translation. Keep those FDTs bootable while returning
	 * the low bus address to DMA clients.
	 */
	if (!dart->dma_offset && tunneled &&
	    (of_machine_is_compatible("apple,t6020") ||
	     of_machine_is_compatible("apple,t6021")) &&
	    ((dart->dma_min == 0 &&
	      dart->dma_max == DMA_BIT_MASK(dart->ias)) ||
	     (dart->dma_min == BIT_ULL(40) &&
	      dart->dma_max == BIT_ULL(40) + BIT_ULL(32) - 1))) {
		dart->dma_min = BIT_ULL(31);
		dart->dma_max = DMA_BIT_MASK(32);
		dart->dma_offset = BIT_ULL(40);
		dev_info(dev,
			 "using T602x PCIe-C bus DMA window %pad..%pad at DART offset %pad\n",
			 &dart->dma_min, &dart->dma_max, &dart->dma_offset);
	}

	for (sid = 0; sid < DART_MAX_STREAMS; sid++)
		dart->locked_window[sid] = dart->dma_min + dart->dma_offset;

	if (dart->num_streams > DART_MAX_STREAMS) {
		dev_err(&pdev->dev, "Too many streams (%d > %d)\n",
			dart->num_streams, DART_MAX_STREAMS);
		ret = -EINVAL;
		goto err_clk_disable;
	}

	/*
	 * v2.2 moved the exception bitmap to 0x4000 and the per-stream
	 * exception records to 0x8000. A node whose reg stops short of them
	 * would fault on the first exception read during reset.
	 */
	if (dart->hw->type == DART_T8110 && dart->version >= 0x0202 &&
	    resource_size(res) < DART_T8110_ERR_SID(dart->num_streams)) {
		ret = dev_err_probe(dev, -EINVAL,
				    "MMIO region %pR too small for v2.2 exception records (need %#x); fix the DT reg\n",
				    res, DART_T8110_ERR_SID(dart->num_streams));
		goto err_clk_disable;
	}

	/* A live MTP epoch must never lose its firmware DMA addresses. */
	if (of_property_present(dev->of_node, "apple,bypass-handoff-streams")) {
		u32 stream;

		/* A zero stream value advertises no live handoff (e.g. J700). */
		if (of_property_count_u32_elems(dev->of_node,
					    "apple,bypass-handoff-streams") != 1 ||
		    of_property_read_u32(dev->of_node, "apple,bypass-handoff-streams",
					 &stream)) {
			ret = -EINVAL;
			goto err_clk_disable;
		}
		/*
		 * Inherit the stream only if this DART can bypass and the boot
		 * stage really left that stream in bypass: the TCR read back is
		 * the hardware's own statement of the handoff, on any board.
		 */
		if (stream && (!dart->supports_bypass ||
		    stream != 1 || stream >= dart->num_streams ||
		    apple_dart_readl(dart, DART_TCR(dart, stream)) != dart->hw->tcr_bypass)) {
			ret = -EINVAL;
			goto err_clk_disable;
		}
		dart->live_mtp = stream != 0;
	}

	ret = apple_dart_read_remaps(dart);
	if (ret)
		goto err_clk_disable;

	/* A hot-plug PCIe-C DART has no retained/locked translation context. */
	if (tunneled)
		dart->locked = false;
	else
		dart->locked = apple_dart_is_locked(dart);
	if (!tunneled &&
	    apple_dart_hib_defer_probe(apple_dart_is_hw_locked(dart),
				       pm_hibernate_resume_pending())) {
		dev_dbg(dev, "deferring hardware-locked DART probe while hibernation resume is pending\n");
		ret = -EPROBE_DEFER;
		goto err_clk_disable;
	}
	if (dart->isp_host && dart->locked) {
		ret = -EBUSY;
		goto err_clk_disable;
	}
	if (dart->hw->gen3) {
		struct resource *tlbi;
		bool cold_sep_handoff = false;

		/* Cold setup only for the instances a T8152 compatible selects. */
		if (!dart->locked && !dart->cold_gen3) {
			dev_err(dev, "Gen3 DART is not locked; cold setup is not supported\n");
			ret = -ENODEV;
			goto err_clk_disable;
		}
		if (cold_sep) {
			struct device_node *handoff __free(device_node) =
				of_find_node_by_path("/chosen/aurora,sep-handoff");

			cold_sep_handoff = apple_dart_cold_sep_handoff_valid(dart, handoff != NULL);
		}
		if (dart->cold_gen3 &&
		    (dart->locked || dart->version != 0x300 ||
		     (!cold_isoc && !dart->tunables) ||
		     (dart->cold_gen3_pcie ? (!tunneled || !dev->pm_domain) :
		      (cold_avd || cold_ave || cold_apr || cold_ane_gen3 || cold_scaler) ?
			      (dart->num_streams != 16 || !dev->pm_domain) :
		      cold_jpeg ? (dart->num_streams != 2 || !dev->pm_domain) :
		      cold_sep ? (dart->num_streams != 3) :
		      cold_sio ? (dart->num_streams != 6) :
		      cold_isoc ? (dart->num_streams < 31 || dart->num_streams > 32 ||
				   !dev->pm_domain) :
		      dart->num_streams != 32) ||
		     (dart->cold_gen3_4level && !dart->four_level) ||
		     (!cold_sep_handoff &&
		      (apple_dart_readl(dart, dart->hw->enable_streams) & dart->cold_gen3_sids)))) {
			ret = -EINVAL;
			goto err_clk_disable;
		}
		if (dart->cold_gen3_pcie) {
			for (sid = 0; sid < 8; sid++) {
				u32 mask = sid == 7 ? GENMASK(28, 0) : U32_MAX;
				u32 reg = dart->hw->enable_streams + sid * 4;

				if (apple_dart_readl(dart, reg) & mask) {
					ret = -EBUSY;
					goto err_clk_disable;
				}
			}
		}
		/* The aperture is shared by every Gen3 DART: map, do not claim. */
		tlbi = platform_get_resource_byname(pdev, IORESOURCE_MEM, "tlbi");
		if (!tlbi || resource_size(tlbi) < 16) {
			dev_err(dev, "Gen3 DART needs its TLBI aperture\n");
			ret = -EINVAL;
			goto err_clk_disable;
		}
		dart->tlbi = devm_ioremap(dev, tlbi->start, resource_size(tlbi));
		if (!dart->tlbi) {
			ret = -ENOMEM;
			goto err_clk_disable;
		}
		dart->tlbi_route = apple_dart_readl(dart, DART_GEN3_TLBI_ROUTE) & 0xf;
		dev_info(dev, "Gen3 DART, version %#x, TLBI route %u\n",
			 dart->version, dart->tlbi_route);
	}

	apple_dart_parse_sleep_list(dart, res, "apple,sleep-prepare", &dart->sleep_prepare);
	apple_dart_parse_sleep_list(dart, res, "apple,sleep-restore", &dart->sleep_restore);
	apple_dart_parse_sleep_list(dart, res, "apple,sleep-restore-late",
				    &dart->sleep_restore_late);
	/* Reserved table-page lifetime requires the matched three-level loader. */
	dart->fw_handoff = apple_dart_fw_handoff_enabled(dart);
	/* Only a locked DART takes the range invalidates apple_dart_t8110_tlb_wait() waits out. */
	dart->display_scanout = dart->locked && apple_dart_display_scanout(dev->of_node);
	/* Locked DART TCR_4LEVEL bits are immutable after boot; cache them while powered. */
	if (dart->locked && !dart->cold_gen3 && dart->hw->tcr_4level) {
		unsigned int sid;

		for (sid = 0; sid < dart->num_streams; sid++)
			__assign_bit(sid, dart->display_tcr_four,
				     apple_dart_readl(dart, DART_TCR(dart, sid)) &
				     dart->hw->tcr_4level);
		dart->display_tcr_cached = true;
	}
	/*
	 * Preserve our retained-root path when no reserved-table handoff exists.
	 * T6050's boot loader leaves every display DART locked on four-level
	 * roots of its own (dart-dcpextN SID 23, dart-dispextN SIDs 0 and 16).
	 */
	dart->fw_mirror = apple_dart_selects_fw_mirror(dart, dev->of_node,
						       t8132_dcp || t8132_dcpext || t8152_dcp);
	/*
	 * The firmware-27 backend runs on the locked roots alone: a DART that
	 * is not locked, or whose boot loader also handed over reserved tables,
	 * is not the handoff it was written for. Refuse either, saying which.
	 */
	if (t8132_dcp || t8132_dcpext || t8152_dcp) {
		const char *soc = t8152_dcp ? "T8152" : "T8132";
		const char *what = t8132_dcpext ? "external" : "internal";

		if (dart->fw_mirror)
			dev_dbg(dev, "%s %s display DART: locked roots kept (mirror)\n", soc, what);
		else if (!dart->locked)
			dev_err(dev, "%s %s display DART: NOT locked: refusing\n", soc, what);
		else
			dev_err(dev, "%s %s display DART: locked with a reserved-table handoff: refusing\n",
				soc, what);
	}
	if ((t8132_dcp || t8132_dcpext || t8152_dcp) && !dart->fw_mirror) {
		ret = -EINVAL;
		goto err_clk_disable;
	}
	/*
	 * A T6040/T6041 MTP (apple,t6041-mtp on both) may arrive live after the
	 * boot keyboard used it; its firmware cannot be restarted. Do not reset
	 * the DART it sits behind unless there is no advertised handoff. This
	 * follows the MTP node and its iommus link, so it holds on every board
	 * with that MTP.
	 */
	if (of_device_is_compatible(dev->of_node, "apple,t6041-dart")) {
		struct device_node *mtp, *iommu;
		const char *handoff;
		bool live, advertised;

		mtp = of_find_compatible_node(NULL, NULL, "apple,t6041-mtp");
		iommu = mtp ? of_parse_phandle(mtp, "iommus", 0) : NULL;
		advertised = iommu == dev->of_node &&
			     of_find_property(mtp, "apple,rtkit-handoff", NULL);
		live = advertised &&
		       !of_property_read_string(mtp, "apple,rtkit-handoff", &handoff) &&
		       !strcmp(handoff, "mtp-live-v1");
		if (advertised && (!live || dart->hw->type != DART_T8110 ||
				   dart->locked || tunneled || !dart->supports_bypass ||
				   !apple_dart_streams_bypassed(dart))) {
			of_node_put(iommu);
			of_node_put(mtp);
			dev_err(dev, "Refusing invalid live MTP DART handoff\n");
			ret = -EINVAL;
			goto err_clk_disable;
		}
		if (live) {
			dart->retained_mtp = true;
			dev_dbg(dev, "Retaining the live MTP bypass\n");
		}
		of_node_put(iommu);
		of_node_put(mtp);
	}
	dart->fw_tree = dart->fw_mirror &&
		of_device_is_compatible(dev->of_node, "apple,t6050-dart");
	if (apple_t8132_live_mtp() &&
	    res->start == 0x394800000ULL && dart->hw->type == DART_T8110 &&
	    !dart->locked && !tunneled && dart->supports_bypass &&
	    apple_dart_streams_bypassed(dart)) {
		dart->retained_mtp = true;
		dev_dbg(dev, "Retaining the live T8132 MTP bypass\n");
	}
	if (!dart->retained_mtp && !dart->live_mtp &&
	    !dart->locked && !tunneled &&
	    dart->hw->type == DART_T8110 && !dart->hw->gen3 &&
	    apple_dart_has_live_rtkit_client(dev->of_node) &&
	    apple_dart_streams_translated(dart)) {
		/*
		 * The boot loader left a live coprocessor translating through
		 * reserved page tables (for example on DART v2.4 blocks that
		 * reject TCR bypass writes). Preserve those tables through
		 * probe so the IOMMU core can map the client's direct regions
		 * into Linux's paging domain and atomically replace TTBR.
		 */
		dart->retained_mtp_translated = true;
		dev_dbg(dev, "Retaining live translated coprocessor tables until DMA attach\n");
	}
	if (!dart->retained_mtp && !dart->retained_mtp_translated && !dart->live_mtp &&
	    dart->hw->type == DART_T8110 && !dart->hw->gen3 &&
	    dart->version >= 0x0204 &&
	    apple_dart_has_live_rtkit_client(dev->of_node)) {
		/*
		 * DART v2.4 (T8142, T6050) TCR bypass bits do not read back,
		 * so the loader's bypass cannot be confirmed from the
		 * registers; trust the handoff, and refuse only a DART that
		 * cannot bypass at all.
		 */
		if (dart->locked || tunneled || !dart->supports_bypass) {
			dev_err(dev, "Refusing a live coprocessor handoff on a DART that cannot bypass\n");
			ret = -EINVAL;
			goto err_clk_disable;
		}
		dart->retained_mtp = true;
		dev_dbg(dev, "Retaining the live coprocessor bypass\n");
	}
	if (dart->retained_mtp && apple_dart_mtp_can_narrow(dart)) {
		if (!IS_BUILTIN(CONFIG_APPLE_DART) && IS_ENABLED(CONFIG_APPLE_SOC_SLEEP)) {
			dev_warn(dev, "Skipping live MTP narrowing: driver is modular and unreachable from built-in sleep\n");
		} else if (!dart->supports_bypass) {
			dev_warn(dev, "Skipping live MTP narrowing: DART cannot pass through across sleep\n");
		} else if (apple_dart_sleep_passthrough_register(dart)) {
			dev_warn(dev, "Skipping live MTP narrowing: sleep pass-through registry full\n");
		} else {
			dart->retained_mtp = false;
			dart->retained_mtp_narrow = true;
			dev_dbg(dev, "Narrowing live MTP bypass to strict DMA over reserved buffers\n");
		}
	}
	if (dart->preserve_display) {
		if (dart->hw->type != DART_T8110 || !bitmap_empty(dart->remapped, DART_MAX_STREAMS)) {
			ret = -EINVAL;
			goto err_clk_disable;
		}
		dev_info(dev, "%s display DART version %04x, locked %d\n",
			 apple_dart_board(), dart->version, dart->locked);
		ret = dcp_fw_dart ?
			apple_dart_dcp_prepare(dart) :
			dart->dispext ? apple_dart_dispext_prepare(dart) :
			apple_dart_frontend_prepare(dart);
		if (ret)
			goto err_clk_disable;
	}
	if (dart->cold_ane) {
		/* No reset, TCR/TTBR clear, global enable, remap or IRQ ACK.
		 * Cold acquisition is checked by the staged ANE backend before
		 * it attaches a private SID0 domain. Even bypass SIDs stay intact.
		 * T8140's ANE DARTs are revision 0x203, T8142's 0x204.
		 */
		u32 cold_version = of_device_is_compatible(dev->of_node, "apple,t8142-ane-dart") ?
				   0x204 : 0x203;

		if (dart->locked || dart->version != cold_version || dart->num_streams != 16 ||
		    !bitmap_empty(dart->remapped, DART_MAX_STREAMS)) {
			ret = -EPERM;
			goto err_clk_disable;
		}
		dart->irq = -1;
		dart->retained = true;
		get_device(dev);
		dev_info(dev, "cold ANE DART: inherited streams preserved; SID0 only\n");
	} else if (dart->managed_sids) {
		bool init_bypass = false;

		ret = apple_dart_fault_pending(dart) ? -EBUSY :
			apple_dart_managed_admit(dart, &init_bypass);
		if (ret)
			goto err_clk_disable;
		/* Acquire the takeover guard before the first managed register write. */
		ret = apple_dart_retain_radio(dart);
		if (ret)
			goto err_clk_disable;
		/* With a named page, a disabled SID16 is narrowed, never bypassed. */
		if (init_bypass && !dart->sid16_page) {
			struct apple_dart_stream_map stream = { .dart = dart };
			u32 bypass_tcr;

			__set_bit(16, stream.sidmap);
			apple_dart_hw_enable_bypass(&stream);
			bypass_tcr = apple_dart_readl(dart, DART_TCR(dart, 16));
			if (!apple_dart_managed_static_bypass(bypass_tcr)) {
				ret = dev_err_probe(dev, -EIO,
						    "static SID16 bypass readback failed\n");
				goto err_clk_disable;
			}
			apple_dart_writel(dart, BIT(16), dart->hw->enable_streams);
		}
		if (dart->sid16_page) {
			ret = apple_dart_managed_narrow_sid16(dart);
			if (ret) {
				ret = dev_err_probe(dev, ret, "cannot narrow the SID16 bypass\n");
				goto err_clk_disable;
			}
		}
		/* ENABLE is write-one-to-set; no foreign stream changes state. */
		apple_dart_writel(dart, dart->managed_sids, dart->hw->enable_streams);
	} else if (!dart->locked && !dart->retained_mtp &&
		   !dart->retained_mtp_translated &&
		   !dart->retained_mtp_narrow && !dart->live_mtp &&
		   !dart->preserve_display) {
		ret = apple_dart_hw_reset(dart);
		if (ret)
			goto err_clk_disable;
	}

	/* Borrowed display state: never acknowledge someone else's fault. */
	if (dart->locked && !dart->preserve_display && !dart->hw->gen3)
		apple_dart_drain_stale_exceptions(dart);

	/* Refuse an already pending inherited fault before joining the shared IRQ. */
	if (dart->preserve_display &&
	    (apple_dart_fault_pending(dart) ||
	     readl(dart->regs + DART_T8110_ERROR_MASK))) {
		ret = dev_err_probe(dev, -EIO,
				    "pending or masked display DART faults; no IRQ attachment\n");
		goto err_clk_disable;
	}

	if (dart->irq >= 0) {
		ret = dart->preserve_display ? apple_dart_display_irq_request(dart) :
			request_irq(dart->irq, apple_dart_irq, IRQF_SHARED,
				    "apple-dart fault handler", dart);
		if (ret)
			goto err_clk_disable;
	}

	ret = iommu_device_sysfs_add(&dart->iommu, dev, NULL, "apple-dart.%s",
				     dev_name(&pdev->dev));
	if (ret)
		goto err_free_irq;
	if (dart->managed_sids) {
		ret = devm_device_add_group(dev, &apple_dart_managed_group);
		if (ret)
			goto err_sysfs_remove;
	}
	/* An external display DART's state is not read from sysfs. */
	if (dart->frontend[0] && !dart->dispext) {
		ret = devm_device_add_group(dev, &apple_dart_frontend_group);
		if (ret)
			goto err_sysfs_remove;
	}

#if IS_ENABLED(CONFIG_APPLE_DART_J713_DCP)
	if (apple_dart_has_borrowed(dart)) {
		/* iommu_device_register() may attach consumers and publish host
		 * tables. From this point neither successful nor failed removal
		 * returns ownership of any hardware-visible memory.
		 */
		/* Pin the guard and immutable reason before the generic API can
		 * retain their addresses. No successful acquisition is released:
		 * the display has no proven DMA-stop/reset boundary before reboot.
		 */
		__module_get(THIS_MODULE);
		ret = kexec_block(&apple_dart_display_kexec);
		if (ret) {
			module_put(THIS_MODULE);
			goto err_sysfs_remove;
		}
		get_device(dev);
		WRITE_ONCE(dart->retained, true);
	}
#endif
	ret = iommu_device_register(&dart->iommu, &apple_dart_iommu_ops, dev);
	if (ret)
		goto err_sysfs_remove;

	/*
	 * Allow DART suspend/resume callbacks to run asynchronously across
	 * independent IOMMU instances. Each instance owns its own MMIO window
	 * and spinlock, and device links enforce supplier/consumer ordering
	 * against PMGR power domains and DMA clients (e.g. PCIe/USB4 NHI).
	 * Without this, synchronous noirq resume of a DART stalls behind
	 * unrelated async devices in dpm_noirq_list and serializes multi-port
	 * Thunderbolt NHI and PCIe resume.
	 */
	device_enable_async_suspend(dev);

	/*
	 * Retain supplier references; generic suspend/resume is not applicable.
	 * Not for a cold ANE DART: ANE_SYS goes off while the ANE has no client,
	 * as on macOS, instead of staying on until the next system sleep.
	 */
	if (!dart->retained_mtp && !dart->retained_mtp_translated &&
	    !dart->retained_mtp_narrow &&
	    !dart->managed_sids && !apple_dart_has_borrowed(dart))
		pm_runtime_put(dev);

	dev_dbg(
		&pdev->dev,
		"DART [pagesize %x, %d streams, bypass support: %d, bypass forced: %d, locked: %d, AS %d -> %d] initialized\n",
		dart->pgsize, dart->num_streams, dart->supports_bypass,
		dart->pgsize > PAGE_SIZE, dart->locked, dart->ias, dart->oas);
	return 0;

err_sysfs_remove:
	/* Failed registration can already have published retained DMA state. */
	if (dart->retained) {
		if (dart->managed_sids)
			apple_dart_managed_quarantine(dart);
		apple_dart_quarantine_borrowed(dart, "registration failed");
	}
	iommu_device_sysfs_remove(&dart->iommu);
err_free_irq:
	if (dart->irq >= 0)
		apple_dart_free_irq(dart);
err_clk_disable:
	apple_dart_sleep_passthrough_unregister(dart);
	if (dart->managed_sids && dart->retained && !READ_ONCE(dart->managed_failed))
		apple_dart_managed_quarantine(dart);
	if (dart->sid16_ops)
		apple_dart_managed_unnarrow_sid16(dart);
	/*
	 * Do not schedule runtime suspend on failed radio or display adoption,
	 * or when deferring a hardware-locked DART across a pending hibernation
	 * resume (skipping the DART's own runtime-suspend callback while
	 * simpledrm holds the bootloader's display domains across driver-core
	 * detach).
	 */
	if (dart->retained || dart->preserve_display ||
	    (dart->locked && ret == -EPROBE_DEFER))
		pm_runtime_put_noidle(dev);
	else
		pm_runtime_put(dev);
	clk_bulk_disable_unprepare(dart->num_clks, dart->clks);

	return ret;
}

int apple_dart_quiesce_commands(struct device *dev)
{
	struct apple_dart *dart = dev_get_drvdata(dev);

	if (dart) {
		/* Finish any in-flight command before the port clock is stopped. */
		scoped_guard(spinlock_irqsave, &dart->lock)
			WRITE_ONCE(dart->commands_gated, true);
		/* The fault handler can take dart->lock while acknowledging errors. */
		if (dart->irq > 0)
			synchronize_irq(dart->irq);
	}
	return 0;
}
EXPORT_SYMBOL_GPL(apple_dart_quiesce_commands);

void apple_dart_host_wake_failed(struct device *dev)
{
	struct apple_dart *dart = dev_get_drvdata(dev);

	if (WARN_ON_ONCE(!dart))
		return;
	guard(spinlock_irqsave)(&dart->lock);
	dart->host_resumes = true;
	WRITE_ONCE(dart->commands_gated, true);
}
EXPORT_SYMBOL_GPL(apple_dart_host_wake_failed);

int apple_dart_resume_commands(struct device *dev)
{
	struct apple_dart *dart = dev_get_drvdata(dev);
	int ret;

	if (!dart)
		return -ENODEV;
	if (!READ_ONCE(dart->commands_gated))
		return 0;

	scoped_guard(spinlock_irqsave, &dart->lock)
		WRITE_ONCE(dart->commands_gated, false);
	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0) {
		apple_dart_quiesce_commands(dev);
		return ret;
	}
	pm_runtime_put(dev);
	return 0;
}
EXPORT_SYMBOL_GPL(apple_dart_resume_commands);

static bool apple_dart_tunables_lock(const struct apple_dart *dart)
{
	size_t i;

	if (!dart->tunables)
		return false;

	for (i = 0; i < dart->tunables->sz; ++i) {
		if (dart->tunables->values[i].offset == dart->hw->lock &&
		    (dart->tunables->values[i].value & dart->hw->lock_bit))
			return true;
	}
	return false;
}

/*
 * System sleep has quiesced every downstream device. PCIe-C calls this
 * before stopping APPCLK because its domain reset also loses DART state,
 * even when ordinary runtime PM treats the domain as retained.
 */
int apple_dart_save_tunnel_state(struct device *dev)
{
	struct apple_dart *dart = dev_get_drvdata(dev);
	unsigned int sid, idx;

	if (!dart || !dart->tunneled || dart->locked ||
	    dart->hw->type != DART_T8020 || apple_dart_tunables_lock(dart))
		return -EOPNOTSUPP;

	guard(spinlock_irqsave)(&dart->lock);
	if (dart->commands_gated)
		return -EBUSY;
	dart->tunnel_state_saved = false;
	dart->tunnel_state_restored = false;

	for (sid = 0; sid < dart->num_streams; sid++) {
		dart->save_tcr[sid] = apple_dart_readl(dart, DART_TCR(dart, sid));
		for (idx = 0; idx < dart->hw->ttbr_count; idx++)
			dart->save_ttbr[sid][idx] =
				apple_dart_readl(dart, DART_TTBR(dart, sid, idx));
	}
	dart->tunnel_state_saved = true;
	return 0;
}
EXPORT_SYMBOL_GPL(apple_dart_save_tunnel_state);

/* APPCLK is running again, but PCIe link training has not started. */
int apple_dart_restore_tunnel_state(struct device *dev)
{
	struct apple_dart *dart = dev_get_drvdata(dev);
	unsigned int sid, idx;
	int ret;

	if (!dart || !dart->tunneled || dart->locked ||
	    dart->hw->type != DART_T8020 || apple_dart_tunables_lock(dart))
		return -EOPNOTSUPP;
	if (!dart->tunnel_state_saved || READ_ONCE(dart->commands_gated))
		return -EINVAL;

	ret = apple_dart_hw_reset(dart);
	if (ret)
		return ret;
	if (dart->tunables)
		apple_dart_apply_own_tunables(dart);

	for (sid = 0; sid < dart->num_streams; sid++) {
		for (idx = 0; idx < dart->hw->ttbr_count; idx++)
			apple_dart_writel(dart, dart->save_ttbr[sid][idx],
					  DART_TTBR(dart, sid, idx));
		apple_dart_writel(dart, dart->save_tcr[sid], DART_TCR(dart, sid));
	}
	dart->tunnel_state_saved = false;
	dart->tunnel_state_restored = true;
	return 0;
}
EXPORT_SYMBOL_GPL(apple_dart_restore_tunnel_state);

DEFINE_GUARD(apple_dart_v27_lifecycle, struct semaphore *, down(_T), up(_T))

static void apple_dart_remove(struct platform_device *pdev)
{
	struct apple_dart *dart = platform_get_drvdata(pdev);
	guard(apple_dart_v27_lifecycle)(&dart->v27_lifecycle);

	apple_dart_sleep_passthrough_unregister(dart);

	if (dart->cold_ane) {
		dev_warn(&pdev->dev, "cold ANE DART retained until reset\n");
		return;
	}
	if (dart->managed_sids) {
		apple_dart_managed_quarantine(dart);
		if (dart->irq >= 0)
			apple_dart_free_irq(dart);
		iommu_device_unregister(&dart->iommu);
		iommu_device_sysfs_remove(&dart->iommu);
		return;
	}
	if (apple_dart_has_borrowed(dart)) {
		/* Unbind is suppressed and the module is pinned. If the device
		 * itself is removed, detach callbacks before devres runs, while
		 * retaining all state a domain or running firmware can reach.
		 */
		apple_dart_fail_borrowed(dart, "the DART device is removed");
		if (dart->irq >= 0)
			apple_dart_free_irq(dart);
		iommu_device_unregister(&dart->iommu);
		iommu_device_sysfs_remove(&dart->iommu);
		dev_warn(&pdev->dev, "display DART removed; live state retained until hardware reset\n");
		return;
	}

	/*
	 * Cable removal gates the port clock before this device is removed.
	 * A command issued then never completes. The next probe resets the
	 * block after that clock is running again.
	 */
	if (!dart->locked && !dart->retained_mtp &&
	    !dart->retained_mtp_translated && !dart->retained_mtp_narrow &&
	    !dart->live_mtp &&
	    !READ_ONCE(dart->commands_gated) && !READ_ONCE(dart->pmp_wake_gated)) {
		if (pm_runtime_resume_and_get(&pdev->dev) >= 0) {
			apple_dart_hw_reset(dart);
			pm_runtime_put_sync(&pdev->dev);
		}
	}

	/* Its streams are off: its clock protection goes before its domain can. */
	apple_dart_cio_release(dart);

	if (dart->irq >= 0)
		apple_dart_free_irq(dart);

	iommu_device_unregister(&dart->iommu);
	iommu_device_sysfs_remove(&dart->iommu);

	if (!dart->live_mtp)
		clk_bulk_disable_unprepare(dart->num_clks, dart->clks);
}

static void apple_dart_shutdown(struct platform_device *pdev)
{
	struct apple_dart *dart = platform_get_drvdata(pdev);

	/*
	 * A sleep lease that lost its retained state keeps this semaphore for good, so that nothing
	 * reuses the DART before the platform reset. The reset is what follows here: waiting for
	 * it would hang the shutdown.
	 */
	if (down_trylock(&dart->v27_lifecycle)) {
		dev_info(&pdev->dev, "shutdown: left as its sleep lease pinned it\n");
		return;
	}
	if (dart->managed_sids)
		apple_dart_managed_quarantine(dart);
	/* Stop host publication; firmware mappings and backing stay intact
	 * until the platform reset. The retained kexec guard prevents a new
	 * kernel from reusing any of this memory without that reset.
	 */
	if (apple_dart_has_borrowed(dart))
		apple_dart_fail_borrowed(dart, "shutdown");
	up(&dart->v27_lifecycle);
}

static const struct apple_dart_hw apple_dart_hw_t8103 = {
	.type = DART_T8020,
	.irq_handler = apple_dart_t8020_irq,
	.invalidate_tlb = apple_dart_t8020_hw_invalidate_tlb,
	.enable_remap = apple_dart_t8020_hw_enable_remap,
	.oas = 36,
	.fmt = APPLE_DART,
	.max_sid_count = 16,

	.enable_streams = DART_T8020_STREAMS_ENABLE,
	.lock = DART_T8020_CONFIG,
	.lock_bit = DART_T8020_CONFIG_LOCK,

	.error = DART_T8020_ERROR,

	.tcr = DART_T8020_TCR,
	.tcr_enabled = DART_T8020_TCR_TRANSLATE_ENABLE,
	.tcr_disabled = 0,
	.tcr_bypass = DART_T8020_TCR_BYPASS_DAPF | DART_T8020_TCR_BYPASS_DART,

	.ttbr = DART_T8020_TTBR,
	.ttbr_valid = DART_T8020_TTBR_VALID,
	.ttbr_addr_field_shift = DART_T8020_TTBR_ADDR_FIELD_SHIFT,
	.ttbr_shift = DART_T8020_TTBR_SHIFT,
	.ttbr_count = 4,
};

static const struct apple_dart_hw apple_dart_hw_t8103_usb4 = {
	.type = DART_T8020,
	.irq_handler = apple_dart_t8020_irq,
	.invalidate_tlb = apple_dart_t8020_hw_invalidate_tlb,
	.enable_remap = apple_dart_t8020_hw_enable_remap,
	.oas = 36,
	.fmt = APPLE_DART,
	.max_sid_count = 64,

	.enable_streams = DART_T8020_STREAMS_ENABLE,
	.lock = DART_T8020_CONFIG,
	.lock_bit = DART_T8020_CONFIG_LOCK,

	.error = DART_T8020_ERROR,

	.tcr = DART_T8020_TCR,
	.tcr_enabled = DART_T8020_TCR_TRANSLATE_ENABLE,
	.tcr_disabled = 0,
	.tcr_bypass = 0,

	.ttbr = DART_T8020_USB4_TTBR,
	.ttbr_valid = DART_T8020_TTBR_VALID,
	.ttbr_addr_field_shift = DART_T8020_TTBR_ADDR_FIELD_SHIFT,
	.ttbr_shift = DART_T8020_TTBR_SHIFT,
	.ttbr_count = 4,
};

static const struct apple_dart_hw apple_dart_hw_t6000 = {
	.type = DART_T6000,
	.irq_handler = apple_dart_t8020_irq,
	.invalidate_tlb = apple_dart_t8020_hw_invalidate_tlb,
	.enable_remap = apple_dart_t8020_hw_enable_remap,
	.oas = 42,
	.fmt = APPLE_DART2,
	.max_sid_count = 16,

	.enable_streams = DART_T8020_STREAMS_ENABLE,
	.lock = DART_T8020_CONFIG,
	.lock_bit = DART_T8020_CONFIG_LOCK,
	.sleep_clears_lock = true,

	.error = DART_T8020_ERROR,

	.tcr = DART_T8020_TCR,
	.tcr_enabled = DART_T8020_TCR_TRANSLATE_ENABLE,
	.tcr_disabled = 0,
	.tcr_bypass = DART_T8020_TCR_BYPASS_DAPF | DART_T8020_TCR_BYPASS_DART,

	.ttbr = DART_T8020_TTBR,
	.ttbr_valid = DART_T8020_TTBR_VALID,
	.ttbr_addr_field_shift = DART_T8020_TTBR_ADDR_FIELD_SHIFT,
	.ttbr_shift = DART_T8020_TTBR_SHIFT,
	.ttbr_count = 4,
};

static const struct apple_dart_hw apple_dart_hw_gen3 = {
	.type = DART_T8110,
	.gen3 = true,
	.irq_handler = apple_dart_t8110_irq,
	.invalidate_tlb = apple_dart_gen3_hw_invalidate_tlb,
	.fmt = APPLE_DART2,
	.max_sid_count = 256,

	.enable_streams = DART_T8110_ENABLE_STREAMS,
	.lock = DART_T8110_PROTECT,
	.lock_bit = DART_T8110_PROTECT_TTBR_TCR,

	.error = DART_T8110_ERROR,

	.tcr = DART_T8110_TCR,
	.tcr_enabled = DART_T8110_TCR_TRANSLATE_ENABLE,
	.tcr_disabled = 0,
	.tcr_bypass = DART_T8110_TCR_BYPASS_DAPF | DART_T8110_TCR_BYPASS_DART,
	.tcr_4level = DART_T8110_TCR_FOUR_LEVEL,

	.ttbr = DART_T8110_TTBR,
	.ttbr_valid = DART_T8110_TTBR_VALID,
	.ttbr_addr_field_shift = DART_T8110_TTBR_ADDR_FIELD_SHIFT,
	.ttbr_shift = DART_T8110_TTBR_SHIFT,
	.ttbr_count = 1,
};

static const struct apple_dart_hw apple_dart_hw_t8110 = {
	.type = DART_T8110,
	.irq_handler = apple_dart_t8110_irq,
	.invalidate_tlb = apple_dart_t8110_hw_invalidate_tlb,
	.enable_remap = apple_dart_t8110_hw_enable_remap,
	.fmt = APPLE_DART2,
	.max_sid_count = 256,

	.enable_streams = DART_T8110_ENABLE_STREAMS,
	.lock = DART_T8110_PROTECT,
	.lock_bit = DART_T8110_PROTECT_TTBR_TCR,

	.error = DART_T8110_ERROR,

	.tcr = DART_T8110_TCR,
	.tcr_enabled = DART_T8110_TCR_TRANSLATE_ENABLE,
	.tcr_disabled = 0,
	.tcr_bypass = DART_T8110_TCR_BYPASS_DAPF | DART_T8110_TCR_BYPASS_DART,
	.tcr_4level = DART_T8110_TCR_FOUR_LEVEL,

	.ttbr = DART_T8110_TTBR,
	.ttbr_valid = DART_T8110_TTBR_VALID,
	.ttbr_addr_field_shift = DART_T8110_TTBR_ADDR_FIELD_SHIFT,
	.ttbr_shift = DART_T8110_TTBR_SHIFT,
	.ttbr_count = 1,
};

#include "apple-dart-cio-owner.h"
#include "apple-dart-sleep.c"
#include "apple-dart-cio.c"

static void apple_dart_save_state(struct apple_dart *dart)
{
	unsigned int sid, idx;

	for (sid = 0; sid < dart->num_streams; sid++) {
		if (dart->cold_gen3_4level &&
		    (sid >= 32 || !(dart->cold_gen3_sids & BIT(sid))))
			continue;
		dart->save_tcr[sid] = apple_dart_readl(dart,
						       DART_TCR(dart, sid));
		for (idx = 0; idx < dart->hw->ttbr_count; idx++)
			dart->save_ttbr[sid][idx] =
				apple_dart_readl(dart,
						 DART_TTBR(dart, sid, idx));
	}
}

static bool apple_dart_sleep_passthrough_verify(struct apple_dart *dart)
{
	unsigned int sid, idx;

	for (sid = 0; sid < dart->num_streams; sid++) {
		u32 tcr = apple_dart_readl(dart, DART_TCR(dart, sid));

		if (tcr != dart->save_tcr[sid]) {
			WRITE_ONCE(dart->sleep_passthrough_failed, true);
			dart->sleep_passthrough_log_err = true;
			dart->sleep_passthrough_err_ttbr = false;
			dart->sleep_passthrough_err_sid = sid;
			dart->sleep_passthrough_err_got = tcr;
			dart->sleep_passthrough_err_want = dart->save_tcr[sid];
			return false;
		}
		for (idx = 0; idx < dart->hw->ttbr_count; idx++) {
			u32 ttbr = apple_dart_readl(dart, DART_TTBR(dart, sid, idx));
			u32 want = dart->save_ttbr[sid][idx];

			if (ttbr != want && ((ttbr | want) & dart->hw->ttbr_valid)) {
				WRITE_ONCE(dart->sleep_passthrough_failed, true);
				dart->sleep_passthrough_log_err = true;
				dart->sleep_passthrough_err_ttbr = true;
				dart->sleep_passthrough_err_sid = sid;
				dart->sleep_passthrough_err_got = ttbr;
				dart->sleep_passthrough_err_want = want;
				return false;
			}
		}
	}
	return true;
}

static void apple_dart_sleep_passthrough_enter_one(struct apple_dart *dart)
{
	unsigned int sid;
	u32 tcr0;

	if (!dart->retained_mtp_narrowed || !dart->supports_bypass ||
	    dart->hw->type != DART_T8110 || dart->sleep_passthrough_active ||
	    READ_ONCE(dart->sleep_passthrough_failed))
		return;

	/*
	 * Refresh the saved translation only while translation is active so an
	 * unexpected register reset cannot be captured as the restore target.
	 */
	if (apple_dart_readl(dart, DART_TCR(dart, 0)) & DART_T8110_TCR_TRANSLATE_ENABLE)
		apple_dart_save_state(dart);

	/*
	 * Leave DART_T8110_TCR_BYPASS_DAPF clear so the loader-programmed
	 * address filter remains untouched while DRAM is down. Switch every
	 * translating stream and every statically remapped stream so no active
	 * stream can trigger a page-table walk while DRAM is unreachable.
	 */
	for (sid = 0; sid < dart->num_streams; sid++) {
		if ((dart->save_tcr[sid] & DART_T8110_TCR_TRANSLATE_ENABLE) ||
		    test_bit(sid, dart->remapped))
			apple_dart_writel(dart, DART_T8110_TCR_BYPASS_DART,
					  DART_TCR(dart, sid));
	}
	/* Order bypass TCR writes before readback and memory shutdown. */
	wmb();
	tcr0 = apple_dart_readl(dart, DART_TCR(dart, 0));
	if (dart->version < 0x0204 && !apple_dart_managed_static_bypass(tcr0)) {
		dart->sleep_passthrough_entry_err = true;
		dart->sleep_passthrough_entry_tcr0 = tcr0;
	}
	dart->sleep_passthrough_active = true;
}

static void apple_dart_sleep_passthrough_exit_one(struct apple_dart *dart)
{
	unsigned int sid, idx;

	if (!dart->sleep_passthrough_active)
		return;

	/*
	 * Note if the DART lost state across the sleep so apple_dart_resume()
	 * still takes the full non-retained restore path to reapply tunables
	 * and error masks. enter() never writes TTBRs, so a changed valid
	 * TTBR(0,0) catches state loss on all revisions, including >= 0x0204
	 * where TCR bypass bits do not read back.
	 */
	{
		u32 ttbr0 = apple_dart_readl(dart, DART_TTBR(dart, 0, 0));
		u32 want0 = dart->save_ttbr[0][0];

		if ((dart->version < 0x0204 &&
		     !apple_dart_managed_static_bypass(apple_dart_readl(dart,
									DART_TCR(dart, 0)))) ||
		    (ttbr0 != want0 && ((ttbr0 | want0) & dart->hw->ttbr_valid)))
			dart->sleep_passthrough_lost = true;
	}

	for (sid = 0; sid < dart->num_streams; sid++)
		for (idx = 0; idx < dart->hw->ttbr_count; idx++)
			apple_dart_writel(dart, dart->save_ttbr[sid][idx],
					  DART_TTBR(dart, sid, idx));
	/* Order saved TTBR writes before restoring translating TCRs. */
	wmb();
	(void)apple_dart_readl(dart, DART_TTBR(dart, 0, 0));

	for (sid = 0; sid < dart->num_streams; sid++)
		apple_dart_writel(dart, dart->save_tcr[sid], DART_TCR(dart, sid));
	apple_dart_hw_apply_remaps(dart);
	for (idx = 0; idx < BITS_TO_U32(dart->num_streams); idx++)
		apple_dart_writel(dart, U32_MAX, dart->hw->enable_streams + 4 * idx);
	/* Order restored TCR and enable writes before readback verification. */
	wmb();

	apple_dart_sleep_passthrough_verify(dart);
	dart->sleep_passthrough_active = false;
}

static void apple_dart_sleep_passthrough_report(struct apple_dart *dart)
{
	if (dart->sleep_passthrough_entry_err) {
		dart->sleep_passthrough_entry_err = false;
		dev_warn(dart->dev,
			 "sleep pass-through entry readback mismatch: TCR0=0x%08x\n",
			 dart->sleep_passthrough_entry_tcr0);
	}
	if (dart->sleep_passthrough_log_err) {
		dart->sleep_passthrough_log_err = false;
		dev_err(dart->dev,
			"failed to restore narrowed translation after sleep (SID %u %s=0x%08x, expected 0x%08x); refusing further sleeps\n",
			dart->sleep_passthrough_err_sid,
			dart->sleep_passthrough_err_ttbr ? "TTBR" : "TCR",
			dart->sleep_passthrough_err_got,
			dart->sleep_passthrough_err_want);
	}
}

void apple_dart_sleep_passthrough_enter(void)
{
	unsigned int i;

	for (i = 0; i < DART_MAX_SLEEP_PASSTHROUGH; i++) {
		struct apple_dart *dart = READ_ONCE(apple_dart_sleep_passthrough_darts[i]);

		if (dart)
			apple_dart_sleep_passthrough_enter_one(dart);
	}
}
EXPORT_SYMBOL_GPL(apple_dart_sleep_passthrough_enter);

void apple_dart_sleep_passthrough_exit(void)
{
	unsigned int i;

	for (i = 0; i < DART_MAX_SLEEP_PASSTHROUGH; i++) {
		struct apple_dart *dart = READ_ONCE(apple_dart_sleep_passthrough_darts[i]);

		if (dart)
			apple_dart_sleep_passthrough_exit_one(dart);
	}
}
EXPORT_SYMBOL_GPL(apple_dart_sleep_passthrough_exit);

static void apple_dart_sleep_write(struct apple_dart *dart,
				   const struct apple_dart_sleep_list *list)
{
	unsigned int i;

	for (i = 0; i < list->count; i++)
		apple_dart_writel(dart, list->pairs[2 * i + 1], list->pairs[2 * i]);
}

/*
 * A sleep list's config words go back as this DART had them before the sleep, not as
 * the list has them: Linux's own setup of those words can differ from macOS's.
 */
static u32 apple_dart_sleep_value(struct apple_dart *dart, u32 off, u32 val)
{
	unsigned int i;

	for (i = 0; i < DART_SLEEP_CFG_WORDS; i++)
		if (apple_dart_sleep_cfg_off(i) == off)
			return dart->sleep_cfg[i];
	return val;
}

/* A sleep list, with its config words as the DART had them before the sleep. */
static void apple_dart_sleep_write_kept(struct apple_dart *dart,
					const struct apple_dart_sleep_list *list)
{
	unsigned int i;

	for (i = 0; i < list->count; i++)
		apple_dart_writel(dart,
				  apple_dart_sleep_value(dart, list->pairs[2 * i],
							 list->pairs[2 * i + 1]),
				  list->pairs[2 * i]);
}

static void apple_dart_sleep_wait_tlb(struct apple_dart *dart)
{
	u32 status;

	if (readl_poll_timeout_atomic(dart->regs + DART_T8110_TLB_CMD, status,
				      !(status & DART_T8110_TLB_CMD_BUSY), 1,
				      DART_T8110_FLUSH_BUSY_TIMEOUT))
		dev_err(dart->dev, "TLB command still busy around a sleep: %#x\n", status);
}

/* Whether a sleep list stops streams, which the restore then has to start again. */
static bool apple_dart_sleep_list_stops_streams(struct apple_dart *dart,
						const struct apple_dart_sleep_list *list)
{
	unsigned int i;

	if (dart->hw->type != DART_T8110)
		return false;
	for (i = 0; i < list->count; i++)
		if (list->pairs[2 * i] >= DART_T8110_DISABLE_STREAMS &&
		    list->pairs[2 * i] < DART_T8110_DISABLE_STREAMS + 0x20)
			return true;
	return false;
}

/**
 * apple_dart_sleep_listed() - Whether a DART's consumer saves and restores it for a sleep
 * @dev: the DART
 *
 * Return: true if its node has apple,sleep-restore and the DART driver is bound.
 */
bool apple_dart_sleep_listed(struct device *dev)
{
	struct apple_dart *dart = dev_get_drvdata(dev);

	return dart && dart->sleep_restore.count;
}
EXPORT_SYMBOL_GPL(apple_dart_sleep_listed);

/**
 * apple_dart_sleep_prepare() - Save a DART whose consumer is about to gate itself
 * @dev: the DART
 *
 * For a DART with apple,sleep-restore in its node. A consumer calls this before
 * telling its firmware to sleep, while the DART's state can be read, and
 * apple_dart_sleep_restore() before starting that firmware again. The DART's own
 * callbacks then leave it alone. Without the property nothing happens here, and
 * they do what they always do. The state is saved before apple,sleep-prepare is
 * written, so that list may stop the streams.
 *
 * Return: 0, or -ENODEV if the DART driver isn't bound.
 */
int apple_dart_sleep_prepare(struct device *dev)
{
	struct apple_dart *dart = dev_get_drvdata(dev);
	unsigned long flags;
	unsigned int i;

	if (!dart)
		return -ENODEV;
	if (!dart->sleep_restore.count)
		return 0;

	apple_dart_sleep_cfg_read(dart, dart->sleep_cfg);
	spin_lock_irqsave(&dart->lock, flags);
	apple_dart_save_state(dart);
	for (i = 0; i < BITS_TO_U32(dart->num_streams); i++)
		dart->sleep_enable[i] = apple_dart_readl(dart, dart->hw->enable_streams + 4 * i);
	apple_dart_sleep_write(dart, &dart->sleep_prepare);
	apple_dart_sleep_wait_tlb(dart);
	/* Flushed with no stream left to fill it: nothing may reach a DART whose power goes. */
	if (apple_dart_sleep_list_stops_streams(dart, &dart->sleep_prepare) &&
	    !dart->commands_gated) {
		WRITE_ONCE(dart->commands_gated, true);
		dart->sleep_gated = true;
	}
	dart->sleep_saved = true;
	spin_unlock_irqrestore(&dart->lock, flags);

	return 0;
}
EXPORT_SYMBOL_GPL(apple_dart_sleep_prepare);

/**
 * apple_dart_sleep_restore_lost() - Put back a DART saved by apple_dart_sleep_prepare()
 * @dev: the DART
 * @lost: its power went off since, so its registers are at their reset values
 *
 * A DART that kept its registers only gets back what its prepare list stopped: the late
 * list and the streams.
 */
void apple_dart_sleep_restore_lost(struct device *dev, bool lost)
{
	struct apple_dart *dart = dev_get_drvdata(dev);
	unsigned int sid, idx, i;
	unsigned long flags;

	if (!dart || !dart->sleep_saved)
		return;

	spin_lock_irqsave(&dart->lock, flags);
	dart->sleep_saved = false;
	if (lost) {
		apple_dart_sleep_write_kept(dart, &dart->sleep_restore);
		for (sid = 0; sid < dart->num_streams; sid++) {
			const u32 *ttbr = dart->save_ttbr[sid];

			if (!dart->save_tcr[sid] &&
			    !memchr_inv(ttbr, 0, dart->hw->ttbr_count * sizeof(*ttbr)))
				continue;
			for (idx = 0; idx < dart->hw->ttbr_count; idx++)
				apple_dart_writel(dart, ttbr[idx], DART_TTBR(dart, sid, idx));
			apple_dart_writel(dart, dart->save_tcr[sid], DART_TCR(dart, sid));
		}
	}
	if (lost || dart->sleep_gated) {
		apple_dart_sleep_write_kept(dart, &dart->sleep_restore_late);
		for (i = 0; i < BITS_TO_U32(dart->num_streams); i++)
			apple_dart_writel(dart, dart->sleep_enable[i],
					  dart->hw->enable_streams + 4 * i);
		apple_dart_sleep_wait_tlb(dart);
	}
	if (dart->sleep_gated) {
		dart->sleep_gated = false;
		WRITE_ONCE(dart->commands_gated, false);
	}
	spin_unlock_irqrestore(&dart->lock, flags);
}
EXPORT_SYMBOL_GPL(apple_dart_sleep_restore_lost);

/**
 * apple_dart_sleep_restore() - The same, for a consumer whose DART loses its registers
 * only in a real sleep
 * @dev: the DART
 *
 * A suspend that was refused lost nothing, so nothing is written then.
 */
void apple_dart_sleep_restore(struct device *dev)
{
	apple_dart_sleep_restore_lost(dev, pm_resume_via_firmware());
}
EXPORT_SYMBOL_GPL(apple_dart_sleep_restore);

static __maybe_unused int apple_dart_suspend(struct device *dev)
{
	struct apple_dart *dart = dev_get_drvdata(dev);

	/* Runtime PM may not stop the live MTP; system sleep uses its own callbacks. */
	if (dart->live_mtp)
		return -EBUSY;
	if (READ_ONCE(dart->sleep_passthrough_failed) && pm_suspend_via_firmware())
		return -EIO;
	/* Native owners restore after host clocks and before their requesters. */
	if ((dart->managed_sids && READ_ONCE(dart->sleep_record)) || READ_ONCE(dart->cio_active))
		return 0;

	dart->tunnel_state_restored = false;
	/* The display sleep's owner checks retained state before its firmware can run. */
	if (dart->m5_sleep_owner || READ_ONCE(dart->display_dark))
		return 0;
	/* Its consumer saved this already and restores it: see apple_dart_sleep_prepare(). */
	if (dart->sleep_saved)
		return 0;
	if (READ_ONCE(dart->commands_gated) || READ_ONCE(dart->pmp_wake_gated))
		return 0;
	/*
	 * The cold ANE DARTs belong to the ANE backend: it deactivates them
	 * before ANE_SYS goes off and attaches SID0 again once it is back on.
	 * Neither save nor reset them.
	 */
	if (dart->cold_ane)
		return 0;
	/*
	 * An adopted external display DART may be off while its display is: no
	 * register is read for sleep, and none until its firmware powers it up
	 * again.
	 */
	if (dart->dispext) {
		if (pm_suspend_target_state != PM_SUSPEND_TO_IDLE)
			return -EBUSY;
		if (apple_dart_has_borrowed(dart))
			apple_dart_pm_invalidate(dart, true);
		return 0;
	}
	/*
	 * Retained radio and display DMA has no suspend boundary of its own.
	 * Suspend-to-idle leaves it running in place: these DARTs have no
	 * power domain here, and the DCP keeps the display domains on. The
	 * registers are saved only for resume to check.
	 */
	if (dart->managed_sids || dart->preserve_display || apple_dart_has_borrowed(dart)) {
		if (pm_suspend_target_state != PM_SUSPEND_TO_IDLE) {
			/* Powered down by its DCP, which restores it at power-up. */
			if (READ_ONCE(dart->host_off))
				return 0;
			return -EBUSY;
		}
		apple_dart_save_state(dart);
		dart->s2idle_kept = true;
		return 0;
	}
	/*
	 * Save the ISP's host stream registers on runtime suspend so
	 * apple_dart_isp_host_restore() can write them back after either
	 * runtime ps_isp_sys power-off or system sleep. Do not overwrite
	 * saved state while the registers are still known lost.
	 */
	if (dart->isp_host) {
		if (!dart->isp_sleep_lost) {
			apple_dart_save_state(dart);
			if (dart->version >= 0x0202) {
				u32 irq_en_reg = dart->version >= 0x0204 ?
						 DART_T8110_V24_ERR_IRQ_ENABLE :
						 DART_T8110_ERR_IRQ_ENABLE;

				dart->save_err_irq_enable =
					apple_dart_readl(dart, irq_en_reg);
			}
		}
		return 0;
	}
	/* The tunneled DART has no state to save when its domain stays on. */
	if (dart->power_retained || dart->retained_mtp)
		return 0;

	/* Locked DARTs can't be restored so skip saving their registers. */
	if (dart->locked) {
		unsigned int idx;

		/*
		 * Unless a sleep takes the lock with the registers. Saved at every suspend:
		 * a DART that is runtime suspended when the system sleeps isn't asked again.
		 */
		if (!dart->sleep_clears_lock)
			return 0;
		dart->save_lock = apple_dart_readl(dart, dart->hw->lock);
		for (idx = 0; idx < BITS_TO_U32(dart->num_streams); idx++)
			dart->save_enable[idx] =
				apple_dart_readl(dart, dart->hw->enable_streams + 4 * idx);
		dart->locked_saved = true;
	}

	apple_dart_save_state(dart);
	return 0;
}

/*
 * Whether the DART still holds the translation state that apple_dart_suspend()
 * saved, because its power domain stayed on across system sleep. That is the
 * case while a consumer that keeps running in suspend-to-idle, such as a DWC3
 * controller in host mode, holds the domain on. Such a consumer may still be
 * doing DMA, so the DART must not be reset under it.
 */
static bool apple_dart_state_retained_except(struct apple_dart *dart, u64 skip)
{
	bool live = false;
	unsigned int sid, idx;

	for (sid = 0; sid < dart->num_streams; sid++) {
		u32 tcr;

		if (sid < 64 && (skip & BIT_ULL(sid)))
			continue;
		tcr = apple_dart_readl(dart, DART_TCR(dart, sid));

		if (tcr != dart->save_tcr[sid]) {
			if (dart->host_off_slept)
				dev_info(dart->dev, "SID%u TCR %08x, had %08x\n", sid, tcr,
					 dart->save_tcr[sid]);
			return false;
		}
		/* An identity domain bypasses the DART without any page table. */
		if (dart->supports_bypass && dart->hw->tcr_bypass && tcr == dart->hw->tcr_bypass)
			live = true;

		for (idx = 0; idx < dart->hw->ttbr_count; idx++) {
			u32 ttbr = apple_dart_readl(dart, DART_TTBR(dart, sid, idx));

			if (ttbr != dart->save_ttbr[sid][idx]) {
				/* Without its valid bit a TTBR translates nothing: not a loss. */
				if (!((ttbr | dart->save_ttbr[sid][idx]) & dart->hw->ttbr_valid))
					continue;
				if (dart->host_off_slept)
					dev_info(dart->dev, "SID%u TTBR%u %08x, had %08x\n",
						 sid, idx, ttbr, dart->save_ttbr[sid][idx]);
				return false;
			}
			if (ttbr & dart->hw->ttbr_valid)
				live = true;
		}
	}

	/*
	 * A DART that lost power reads back as reset: no stream bypasses it and
	 * none has a valid page table.
	 */
	return live;
}

static bool apple_dart_state_retained(struct apple_dart *dart)
{
	return apple_dart_state_retained_except(dart, 0);
}

/*
 * Before the state check of a power-up after a real sleep. The wake rebuilds a
 * DCP's DART as iBoot set it up, not as this kernel left it at power-down: on
 * the J604 the internal display DART comes back with SID6 TTBR0 0x01000000,
 * 0x01200000 or 0x03200000 where its power-down state had 0, while SID6 keeps
 * the TCR iBoot gave it (TRANSLATE_ENABLE) and stays off.
 *
 * Only a stream with a valid page table of this kernel's at power-down holds
 * state that can be lost: the tables live in memory and the retained DCP
 * session maps through them. Such a stream gets its saved TCR and TTBRs written
 * back and stays in the check, so it fails if the DART does not take them. Any
 * other stream is put back as it was and left out of the check. A stream the
 * wake turned on that was off at power-down goes off again, so the stream
 * enable at power-up reads back as saved.
 *
 * A DART whose TTBRs and TCRs were protected and locked at power-down (the
 * J604's internal display DART, adopted from iBoot with no writes) is not
 * written: its streams without a table of ours are iBoot's and stay as the wake
 * handed them over, as iBoot's boot did, unless such a stream was on at
 * power-down and now has a valid table: power-up would enable it through a
 * table this kernel does not know, so it stays in the check.
 */
static __maybe_unused u64 apple_dart_slept_restore(struct apple_dart *dart)
{
	unsigned int sid, idx, n = min_t(unsigned int, dart->num_streams, 32);
	u32 enabled = readl(dart->regs + DART_T8110_ENABLE_STREAMS);
	u32 extra = enabled & ~dart->off_streams;
	bool locked = dart->off_protect & dart->off_lock & DART_T8110_PROTECT_TTBR_TCR;
	u64 skip = 0;

	if (n < 32)
		extra &= GENMASK(n - 1, 0);
	for (sid = 0; sid < dart->num_streams; sid++) {
		u32 tcr = apple_dart_readl(dart, DART_TCR(dart, sid));
		u32 ttbr0 = apple_dart_readl(dart, DART_TTBR(dart, sid, 0));
		bool ours = false, live = false, held = tcr == dart->save_tcr[sid];
		bool was_on = sid < 32 && (dart->off_streams & BIT(sid));

		for (idx = 0; idx < dart->hw->ttbr_count; idx++) {
			u32 ttbr = apple_dart_readl(dart, DART_TTBR(dart, sid, idx));

			ours |= !!(dart->save_ttbr[sid][idx] & dart->hw->ttbr_valid);
			live |= !!(ttbr & dart->hw->ttbr_valid);
			held &= ttbr == dart->save_ttbr[sid][idx];
		}
		if (held && !(sid < 32 && (extra & BIT(sid))))
			continue;

		if (!locked && !held) {
			/* A TCR the wake changed: translation off, the tables, then the TCR. */
			if (tcr != dart->save_tcr[sid])
				apple_dart_writel(dart, dart->hw->tcr_disabled,
						  DART_TCR(dart, sid));
			for (idx = 0; idx < dart->hw->ttbr_count; idx++)
				apple_dart_writel(dart, dart->save_ttbr[sid][idx],
						  DART_TTBR(dart, sid, idx));
			if (tcr != dart->save_tcr[sid])
				apple_dart_writel(dart, dart->save_tcr[sid], DART_TCR(dart, sid));
			held = apple_dart_readl(dart, DART_TCR(dart, sid)) == dart->save_tcr[sid];
			for (idx = 0; idx < dart->hw->ttbr_count; idx++)
				held &= apple_dart_readl(dart, DART_TTBR(dart, sid, idx)) ==
					dart->save_ttbr[sid][idx];
		}
		dev_dbg(dart->dev,
			"SID%u after the wake: on %d (had %d), TCR %08x (had %08x), TTBR0 %08x (had %08x): %s\n",
			sid, sid < 32 && (enabled & BIT(sid)), was_on,
			tcr, dart->save_tcr[sid], ttbr0, dart->save_ttbr[sid][0],
			ours ? (held ? "ours, as saved" : locked ? "ours, locked, not written" :
				"ours, write not taken") :
			locked ? (was_on && live ?
				  "not ours, locked, on with a valid table: checked" :
				  "not ours, locked: left as the wake set it") :
			held ? "not ours, put back" : "not ours, write not taken");
		if (ours || sid >= 64)
			continue;
		if (locked ? !(was_on && live) :
		    held || apple_dart_readl(dart, DART_TCR(dart, sid)) == dart->hw->tcr_disabled)
			skip |= BIT_ULL(sid);
	}
	if (extra) {
		dev_dbg(dart->dev, "streams %08x turned on by the wake, off at power-down: turned off\n",
			extra);
		apple_dart_writel(dart, extra, DART_T8110_DISABLE_STREAMS);
	}
	return skip;
}

/*
 * Flush the TLBs of every stream with a command of its own. A stream map flush
 * is not enough for the whole DART: where the streams of a map are remapped
 * onto its first stream, it only reaches that first stream.
 */
static int apple_dart_invalidate_each_stream(struct apple_dart *dart)
{
	unsigned int sid;
	int ret;

	for (sid = 0; sid < dart->num_streams; sid++) {
		struct apple_dart_stream_map stream_map = { .dart = dart };

		__set_bit(sid, stream_map.sidmap);
		ret = dart->hw->invalidate_tlb(&stream_map);
		if (ret)
			return ret;
	}

	return 0;
}

/*
 * Resume of a DART whose live DMA stayed in place through suspend-to-idle. It
 * cannot be restored from the saved copy. If the translations changed, the
 * consumers' DMA is no longer what they set up: refuse their further use
 * through the same paths as a translation fault before failing resume, since
 * a resume error does not stop the PM core from resuming them.
 */
static int apple_dart_resume_retained(struct apple_dart *dart)
{
	if (!dart->s2idle_kept)
		return -EBUSY;
	dart->s2idle_kept = false;
	if (apple_dart_state_retained(dart))
		return 0;

	dev_err(dart->dev, "retained DMA state lost in suspend-to-idle\n");
	if (dart->managed_sids)
		apple_dart_managed_quarantine(dart);
	apple_dart_quarantine_borrowed(dart, "retained DMA state lost in suspend-to-idle");
	return -EIO;
}

/*
 * The T6050 ISP DARTs lose their host stream registers when ps_isp_sys powers
 * off at runtime or during system sleep. Nothing is written at system wake:
 * the block is next needed when the ISP powers up. Check host stream and error
 * reporting retention on runtime resume, and on loss repeat the probe's host
 * stream reset and write back what the last runtime suspend saved. The secure
 * core's streams stay untouched, and apple-isp owns and reprograms the DAPF on
 * every firmware boot.
 */
static bool apple_dart_isp_host_retained(struct apple_dart *dart)
{
	unsigned int sid, idx;

	if ((apple_dart_readl(dart, DART_T8110_ENABLE_STREAMS) &
	     DART_T6050_ISP_HOST_SIDS) != DART_T6050_ISP_HOST_SIDS)
		return false;

	if (dart->version >= 0x0202) {
		bool v24 = dart->version >= 0x0204;
		u32 sid_en_reg = v24 ? DART_T8110_V24_ERR_SID_ENABLE(0) :
				 DART_T8110_ERR_SID_ENABLE(0);
		u32 irq_en_reg = v24 ? DART_T8110_V24_ERR_IRQ_ENABLE :
				 DART_T8110_ERR_IRQ_ENABLE;

		if (apple_dart_readl(dart, DART_T8110_V2_ERROR_MASK))
			return false;
		if ((apple_dart_readl(dart, sid_en_reg) &
		     DART_T6050_ISP_HOST_SIDS) != DART_T6050_ISP_HOST_SIDS)
			return false;
		if (!dart->full_errors && dart->save_err_irq_enable &&
		    (apple_dart_readl(dart, irq_en_reg) &
		     dart->save_err_irq_enable) != dart->save_err_irq_enable)
			return false;
	}

	for (sid = 0; sid < dart->num_streams; sid++) {
		if (!(DART_T6050_ISP_HOST_SIDS & BIT(sid)))
			continue;
		if (apple_dart_readl(dart, DART_TCR(dart, sid)) != dart->save_tcr[sid])
			return false;
		for (idx = 0; idx < dart->hw->ttbr_count; idx++) {
			u32 ttbr = apple_dart_readl(dart, DART_TTBR(dart, sid, idx));

			if (ttbr != dart->save_ttbr[sid][idx] &&
			    ((ttbr | dart->save_ttbr[sid][idx]) & dart->hw->ttbr_valid))
				return false;
		}
	}

	return true;
}

static int apple_dart_isp_host_restore(struct apple_dart *dart)
{
	unsigned int sid, idx;
	u32 enabled;
	int ret;

	dart->isp_sleep_lost = true;
	ret = apple_dart_isp_host_reset(dart);
	if (ret) {
		dev_err(dart->dev, "host stream reset after power loss failed: %d\n", ret);
		return ret;
	}

	if (dart->version >= 0x0202 && !dart->full_errors && dart->save_err_irq_enable) {
		u32 irq_en_reg = dart->version >= 0x0204 ?
				 DART_T8110_V24_ERR_IRQ_ENABLE :
				 DART_T8110_ERR_IRQ_ENABLE;

		apple_dart_writel(dart,
				  apple_dart_readl(dart, irq_en_reg) |
				  dart->save_err_irq_enable, irq_en_reg);
	}

	for (sid = 0; sid < dart->num_streams; sid++) {
		if (!(DART_T6050_ISP_HOST_SIDS & BIT(sid)))
			continue;
		for (idx = 0; idx < dart->hw->ttbr_count; idx++)
			apple_dart_writel(dart, dart->save_ttbr[sid][idx],
					  DART_TTBR(dart, sid, idx));
		apple_dart_writel(dart, dart->save_tcr[sid], DART_TCR(dart, sid));
	}

	/* A block that is off or locked keeps none of it: the firmware would fault again. */
	enabled = apple_dart_readl(dart, DART_T8110_ENABLE_STREAMS);
	if ((enabled & DART_T6050_ISP_HOST_SIDS) != DART_T6050_ISP_HOST_SIDS) {
		dev_err(dart->dev,
			"host streams not enabled after power loss: ENABLE_STREAMS %#x (need %#lx)\n",
			enabled, DART_T6050_ISP_HOST_SIDS);
		return -EIO;
	}
	for (sid = 0; sid < dart->num_streams; sid++) {
		u32 tcr;

		if (!(DART_T6050_ISP_HOST_SIDS & BIT(sid)))
			continue;
		tcr = apple_dart_readl(dart, DART_TCR(dart, sid));
		if (tcr != dart->save_tcr[sid]) {
			dev_err(dart->dev,
				"stream %u not restored after power loss: TCR %#x (saved %#x)\n",
				sid, tcr, dart->save_tcr[sid]);
			return -EIO;
		}
		for (idx = 0; idx < dart->hw->ttbr_count; idx++) {
			u32 ttbr = apple_dart_readl(dart, DART_TTBR(dart, sid, idx));

			if (ttbr != dart->save_ttbr[sid][idx]) {
				dev_err(dart->dev,
					"stream %u TTBR%u not restored after power loss: %#x (saved %#x)\n",
					sid, idx, ttbr, dart->save_ttbr[sid][idx]);
				return -EIO;
			}
		}
	}

	dart->isp_sleep_lost = false;
	dev_dbg(dart->dev, "host streams restored after power loss\n");
	return 0;
}

static __maybe_unused int apple_dart_resume(struct device *dev)
{
	struct apple_dart *dart = dev_get_drvdata(dev);
	unsigned int sid, idx;
	int ret;

	apple_dart_sleep_passthrough_report(dart);

	/* Do not enable DMA or overwrite its snapshot behind the display sleep's owner. */
	if (dart->m5_sleep_owner || READ_ONCE(dart->display_dark))
		return 0;
	/* Native owners restore after host clocks and before their requesters. */
	if ((dart->managed_sids && READ_ONCE(dart->sleep_record)) || READ_ONCE(dart->cio_active))
		return 0;

	/* No reset or restore: see apple_dart_suspend(). */
	if (dart->cold_ane || dart->live_mtp || dart->sleep_saved)
		return 0;
	/* Its block can't answer yet: apple_dart_host_resume() restores it. */
	if (dart->host_resumes && READ_ONCE(dart->commands_gated))
		return 0;
	/* Powered down by its DCP, which restores it at power-up. */
	if (READ_ONCE(dart->host_off)) {
		/* Rebuilt by a real sleep; an s2idle or refused sleep since leaves it so. */
		if (pm_resume_via_firmware())
			dart->host_off_slept = true;
		return 0;
	}
	/*
	 * An adopted external display DART may be off now, its display with it,
	 * and nothing confirms otherwise: no register of it is read or written
	 * (apple_dart_pm_unconfirmed()) until its firmware powers it up
	 * again; the state check then (apple_dart_dcp_dispext_state()) runs
	 * first: kept, it goes on; lost, it is retired, saying so.
	 */
	if (dart->dispext) {
		if (apple_dart_has_borrowed(dart)) {
			apple_dart_pm_invalidate(dart, false);
			dev_dbg(dev, "external display DART unconfirmed after sleep\n");
		}
		return 0;
	}
	if (dart->managed_sids || dart->preserve_display || apple_dart_has_borrowed(dart))
		return apple_dart_resume_retained(dart);

	/* PCIe-C restored these mappings before starting its downstream link. */
	if (dart->tunnel_state_restored) {
		dart->tunnel_state_restored = false;
		return 0;
	}

	/* Restore host streams if system sleep or runtime ps_isp_sys power-off cleared them. */
	if (dart->isp_host)
		return (dart->isp_sleep_lost || !apple_dart_isp_host_retained(dart)) ?
			apple_dart_isp_host_restore(dart) : 0;

	/*
	 * PCIe-C DARTs on an apple,always-on domain retain their translation
	 * state. Resetting one here is unnecessary; DART access must remain
	 * ordered after PCIe-C port resume.
	 */
	if (dart->power_retained || dart->retained_mtp ||
	    READ_ONCE(dart->commands_gated) || READ_ONCE(dart->pmp_wake_gated))
		return 0;

	/*
	 * Ensure the DART's PMGR power domain has cleared APPLE_PMGR_BUSY
	 * before any DART MMIO or reset runs (e.g. during rpm_get_suppliers()).
	 */
	ret = apple_pmgr_ps_verify_state(dev, true);
	if (ret && ret != -EINVAL && ret != -EOPNOTSUPP && ret != -EPERM) {
		dev_err(dev, "power domain did not settle on before DART resume (%d)\n", ret);
		return ret;
	}

	/* Locked DARTs can't be restored, and they should not need it */
	if (dart->locked) {
		/*
		 * Except one the sleep reset, lock included: the translations and stream
		 * enables go back as they were, then the lock word, which closes them again.
		 */
		if (!dart->locked_saved || !pm_resume_via_firmware() ||
		    apple_dart_state_retained(dart))
			return 0;
		for (sid = 0; sid < dart->num_streams; sid++) {
			for (idx = 0; idx < dart->hw->ttbr_count; idx++)
				apple_dart_writel(dart, dart->save_ttbr[sid][idx],
						  DART_TTBR(dart, sid, idx));
			apple_dart_writel(dart, dart->save_tcr[sid], DART_TCR(dart, sid));
		}
		for (idx = 0; idx < BITS_TO_U32(dart->num_streams); idx++)
			apple_dart_writel(dart, dart->save_enable[idx],
					  dart->hw->enable_streams + 4 * idx);
		apple_dart_writel(dart, dart->save_lock, dart->hw->lock);
		ret = apple_dart_invalidate_each_stream(dart);
		if (ret)
			dev_warn(dev, "locked DART restored after the sleep, TLB flush failed: %d\n",
				 ret);
		return 0;
	}

	/*
	 * Not for a DART restored at every power-up, as macOS's SPTM does (its
	 * t8110dart powerup): T8140's ISP DART keeps Linux's values through a wake
	 * that kept DRAM up, but its address filter takes effect only once written
	 * again, and the firmware's first access through it faults.
	 */
	if (!dart->restore_on_power_up && !dart->host_restart &&
	    !dart->sleep_passthrough_lost &&
	    apple_dart_state_retained(dart)) {
		/* Nothing was lost, only drop what the TLBs may still hold. */
		if (!dart->reset_incomplete) {
			/*
			 * No mappings are removed while asleep, and any unmap
			 * while awake already invalidates the TLB. Skip the
			 * wake-time flush on a narrowed live DART to avoid
			 * stalling TLB_CMD while its coprocessor is active.
			 */
			if (dart->retained_mtp_narrowed)
				return 0;
			return apple_dart_invalidate_each_stream(dart);
		}

		/* A failed resume restored the translations: finish its reset. */
		ret = __apple_dart_hw_finish_reset(dart, dart->retained_mtp_narrowed);
		dart->reset_incomplete = ret;
		return ret;
	}

	if (dart->cold_gen3_4level) {
		struct apple_dart_stream_map stream_map = { .dart = dart };
		unsigned int limit = min_t(unsigned int, dart->num_streams, 32);

		ret = apple_dart_hw_reset(dart);
		for (sid = 0; sid < limit; sid++) {
			if (!(dart->cold_gen3_sids & BIT(sid)))
				continue;
			for (idx = 0; idx < dart->hw->ttbr_count; idx++)
				apple_dart_writel(dart, dart->save_ttbr[sid][idx],
						  DART_TTBR(dart, sid, idx));
			apple_dart_writel(dart, dart->save_tcr[sid],
					  DART_TCR(dart, sid));
			__set_bit(sid, stream_map.sidmap);
		}
		ret = dart->hw->invalidate_tlb(&stream_map) ?: ret;
		dart->reset_incomplete = ret;
		return ret;
	}

	if (dart->retained_mtp_narrow) {
		unsigned int i;

		if (!dart->retained_mtp_narrowed)
			return 0;

		/*
		 * Restore narrowed MTP translation glitchlessly after deep
		 * sleep without disabling active streams first: post saved
		 * TTBRs before writing TCRs, reapply static stream remaps,
		 * flush all stream TLBs, and unmask error reporting.
		 */
		for (sid = 0; sid < dart->num_streams; sid++)
			for (idx = 0; idx < dart->hw->ttbr_count; idx++)
				apple_dart_writel(dart, dart->save_ttbr[sid][idx],
						  DART_TTBR(dart, sid, idx));
		/* Order saved TTBR writes before restoring translating TCRs. */
		wmb();
		(void)apple_dart_readl(dart, DART_TTBR(dart, 0, 0));

		for (sid = 0; sid < dart->num_streams; sid++)
			apple_dart_writel(dart, dart->save_tcr[sid],
					  DART_TCR(dart, sid));
		apple_dart_hw_apply_remaps(dart);
		for (i = 0; i < BITS_TO_U32(dart->num_streams); i++)
			apple_dart_writel(dart, U32_MAX,
					  dart->hw->enable_streams + 4 * i);

		if (!dart->tunneled && dart->tunables)
			apple_dart_apply_own_tunables(dart);
		ret = __apple_dart_hw_finish_reset(dart, true);
		apple_dart_dapf_replay(dart, dart->restore_on_power_up);
		if (dart->resume_tunables)
			apple_dart_apply_tunables(dart, dart->resume_tunables);
		dart->sleep_passthrough_lost = false;
		dart->reset_incomplete = ret;
		return ret;
	}

	ret = apple_dart_hw_reset(dart);

	/*
	 * Restore the translations even if the reset failed. It can only fail
	 * in its last steps, after clearing them, and the saved registers still
	 * point to the page tables in use. Leaving them cleared would fault
	 * every DMA of the consumers until the next reset.
	 */
	for (sid = 0; sid < dart->num_streams; sid++) {
		for (idx = 0; idx < dart->hw->ttbr_count; idx++)
			apple_dart_writel(dart, dart->save_ttbr[sid][idx],
					  DART_TTBR(dart, sid, idx));
		apple_dart_writel(dart, dart->save_tcr[sid],
				   DART_TCR(dart, sid));
	}

	/*
	 * Then repeat all of those last steps once. A TLB flush that completes
	 * now does not show that the DART was unlocked and its error interrupt
	 * unmasked.
	 */
	if (ret) {
		dev_warn(dev, "reset on resume failed (%d), retrying\n", ret);
		ret = apple_dart_hw_finish_reset(dart);
	}

	/* The address filter went with the same power-off, and so may these. */
	apple_dart_dapf_replay(dart, dart->restore_on_power_up);
	if (dart->resume_tunables) {
		unsigned int changed = apple_dart_apply_tunables(dart, dart->resume_tunables);

		if (changed)
			dev_dbg(dev, "%u of %zu tunables written back\n", changed,
				dart->resume_tunables->sz);
	}

	/* Should they fail again, the next resume repeats them. */
	dart->reset_incomplete = ret;
	return ret;
}

static __maybe_unused int apple_dart_resume_noirq(struct device *dev)
{
	struct apple_dart *dart = dev_get_drvdata(dev);
	int ret;

	if (READ_ONCE(dart->m5_sleep_owner) || READ_ONCE(dart->display_dark))
		return 0;
	/* Its host restores every register after the native port clocks return. */
	if ((dart->managed_sids && READ_ONCE(dart->sleep_record)) || READ_ONCE(dart->cio_active))
		return pm_runtime_force_resume(dev);

	/*
	 * After a real sleep (or s2idle that lowered APCIe) a DART clocked by its
	 * host's port reads nothing until the host sets the port up again. Gate it,
	 * so that nothing touches it, until then.
	 */
	if (dart->host_resumes &&
	    (pm_resume_via_firmware() || apple_sleep_s2idle_apcie_lowered())) {
		scoped_guard(spinlock_irqsave, &dart->lock)
			WRITE_ONCE(dart->commands_gated, true);
		if (dart->irq >= 0 && !dart->host_irq_disabled) {
			disable_irq_nosync(dart->irq);
			dart->host_irq_disabled = true;
		}
		return pm_runtime_force_resume(dev);
	}

	/*
	 * The ISP's DARTs are written when the ISP is next powered up, not here: its
	 * firmware only starts with a stream, through the DART's runtime resume.
	 */
	if (dart->isp_host && pm_resume_via_firmware())
		dart->isp_sleep_lost = true;
	/*
	 * A sleep refused after its entry had switched the ISP's domain off: the domain is on
	 * again, and the registers are gone as after a real sleep. The firmware's first access
	 * through one of its remapped streams then faults and its first command times out.
	 */
	if (dart->isp_sleep && !pm_resume_via_firmware()) {
		struct device_node *pd __free(device_node) =
			of_parse_phandle(dev->of_node, "power-domains", 0);

		if (apple_sleep_refusal_cycled(pd)) {
			if (!dart->isp_sleep_lost)
				dev_info(dev, "host streams lost in a refused sleep: restored at the camera's next start\n");
			dart->isp_sleep_lost = true;
		}
	}

	ret = pm_runtime_force_resume(dev);
	/* Restore power-up DARTs through runtime PM, with their domain on. */
	if (ret || !pm_resume_via_firmware() || dart->isp_host || dart->restore_on_power_up)
		return ret;

	/*
	 * A real sleep took the registers even of a DART runtime PM had suspended, which
	 * force_resume leaves alone. Its consumer's firmware may DMA through it before
	 * anything resumes it at runtime, so write the saved state back now. Not one with its
	 * own sleep list, as the SEP's: its consumer restores that with macOS's writes before
	 * starting its firmware, and this would land on top.
	 */
	if (pm_runtime_status_suspended(dev) && !dart->sleep_restore.count) {
		struct device_node *pd __free(device_node) =
			of_parse_phandle(dev->of_node, "power-domains", 0);

		if (pd && apple_sleep_domain_is_down(pd))
			return 0;
		dev_dbg(dev, "restoring after sleep\n");
		ret = apple_dart_resume(dev);
		if (ret)
			dev_err(dev, "restore after sleep failed: %d\n", ret);
		else
			dev_dbg(dev, "restored after sleep\n");
	}
	if (!ret)
		apple_dart_dapf_replay(dart, false);

	return ret;
}

/* The host will set this DART's port clock up again after a real sleep, and resume it then. */
int apple_dart_set_host_resumes(struct device *dev)
{
	struct apple_dart *dart = dev_get_drvdata(dev);

	if (!dart)
		return -EPROBE_DEFER;
	if (dart->tunneled || dart->power_retained || dart->sleep_saved || dart->cold_ane)
		return -EINVAL;
	dart->host_resumes = true;
	return 0;
}
EXPORT_SYMBOL_GPL(apple_dart_set_host_resumes);

void apple_dart_clear_host_resumes(struct device *dev)
{
	struct apple_dart *dart = dev_get_drvdata(dev);

	if (dart)
		dart->host_resumes = false;
}
EXPORT_SYMBOL_GPL(apple_dart_clear_host_resumes);

bool apple_dart_is_host_resumed(struct device *dev)
{
	struct apple_dart *dart = dev_get_drvdata(dev);

	return dart && dart->host_resumes;
}
EXPORT_SYMBOL_GPL(apple_dart_is_host_resumed);

/* The host's port is up again: ungate the DART and restore what it saved. */
int apple_dart_host_resume(struct device *dev)
{
	struct apple_dart *dart = dev_get_drvdata(dev);
	int ret;

	if (!dart || !dart->host_resumes)
		return -EINVAL;
	if (!READ_ONCE(dart->commands_gated))
		return 0;
	scoped_guard(spinlock_irqsave, &dart->lock)
		WRITE_ONCE(dart->commands_gated, false);
	ret = apple_dart_resume(dev);
	if (ret) {
		scoped_guard(spinlock_irqsave, &dart->lock)
			WRITE_ONCE(dart->commands_gated, true);
		dev_err(dev, "restore after its host came back failed: %d\n", ret);
	} else {
		if (dart->host_irq_disabled) {
			dart->host_irq_disabled = false;
			enable_irq(dart->irq);
		}
		dev_info(dev, "restored after its host came back\n");
	}
	return ret;
}
EXPORT_SYMBOL_GPL(apple_dart_host_resume);

/*
 * As apple_dart_host_resume(), for a host whose sleep entry stopped the DART's streams itself:
 * the whole reset and restore, also when the sleep was abandoned and no register was lost.
 */
int apple_dart_host_restart(struct device *dev)
{
	struct apple_dart *dart = dev_get_drvdata(dev);
	int ret;

	if (!dart || !dart->host_resumes)
		return -EINVAL;
	dart->host_restart = true;
	ret = apple_dart_host_resume(dev);
	dart->host_restart = false;
	return ret;
}
EXPORT_SYMBOL_GPL(apple_dart_host_restart);

/*
 * Its consumer's own power cycle, outside a system sleep: the registers saved and put back.
 * Only for a device apple-dart is bound to.
 */
int apple_dart_state_save(struct device *dev)
{
	if (dev->driver != &apple_dart_driver.driver || !dev_get_drvdata(dev))
		return -ENODEV;
	return apple_dart_suspend(dev);
}
EXPORT_SYMBOL_GPL(apple_dart_state_save);

int apple_dart_state_restore(struct device *dev)
{
	if (dev->driver != &apple_dart_driver.driver || !dev_get_drvdata(dev))
		return -ENODEV;
	return apple_dart_resume(dev);
}
EXPORT_SYMBOL_GPL(apple_dart_state_restore);

int apple_dart_set_pmp_sleep(struct device_node *np)
{
	struct platform_device *pdev;
	struct apple_dart *dart;

	if (!np)
		return -EINVAL;
	pdev = of_find_device_by_node(np);
	if (!pdev)
		return -EPROBE_DEFER;
	if (pdev->dev.driver != &apple_dart_driver.driver) {
		put_device(&pdev->dev);
		return -EPROBE_DEFER;
	}
	dart = platform_get_drvdata(pdev);
	if (!dart) {
		put_device(&pdev->dev);
		return -EPROBE_DEFER;
	}
	dart->pmp_sleep_managed = true;
	put_device(&pdev->dev);
	return 0;
}
EXPORT_SYMBOL_GPL(apple_dart_set_pmp_sleep);

/*
 * A firmware-driven sleep takes the DARTs in the noirq phase, which every device finishes
 * before any early resume: coprocessors such as the PMP and SIO restart their firmware in
 * their early resume, and its first DMA has to find the DART already restored. Any other
 * sleep keeps the normal phase, which the PCIe-C tunnel DARTs need: their host stops and
 * restarts the port clock in its own noirq callbacks. The adopted J613 MTP stays live:
 * system s2idle must retain, never reset it.
 */
static int apple_dart_system_suspend(struct device *dev)
{
	struct apple_dart *dart = dev_get_drvdata(dev);

	if (READ_ONCE(dart->sleep_passthrough_failed) &&
	    pm_suspend_target_state != PM_SUSPEND_TO_IDLE) {
		dev_err(dev, "refusing sleep after failed narrowed translation restore\n");
		return -EIO;
	}
	if (dart->pmp_sleep_managed && READ_ONCE(dart->pmp_wake_gated))
		return 0;
	/*
	 * Inside a CIO sleep its owner stops and starts it from the noirq phases, a
	 * suspend-to-idle's included (apple_dart_cio_prepare()): left running here, as
	 * for a firmware-driven sleep.
	 */
	if (READ_ONCE(dart->cio_sleep))
		return 0;
	if (!dart->live_mtp)
		return pm_suspend_via_firmware() ? 0 : pm_runtime_force_suspend(dev);
	/*
	 * A firmware-driven sleep keeps the MTP running too (see the rtkit
	 * helper's suspend): its DART is kept exactly as through s2idle, and
	 * the resume below checks that the bypass is still in place.
	 */
	if (pm_suspend_target_state != PM_SUSPEND_TO_IDLE && !pm_suspend_via_firmware())
		return -EBUSY;
	if (apple_dart_readl(dart, DART_TCR(dart, 1)) != dart->hw->tcr_bypass)
		return -EIO;
	/* PMGR's ACTIVE_WAKEUP domains and their ancestors must stay powered. */
	device_set_awake_path(dev);
	dart->live_mtp_sleep = true;
	dev_dbg(dev, "live MTP sleep: retaining clocks, supplier power and bypass stream 1\n");
	return 0;
}

static int apple_dart_system_resume(struct device *dev)
{
	struct apple_dart *dart = dev_get_drvdata(dev);

	if (dart->pmp_sleep_managed && READ_ONCE(dart->pmp_wake_gated))
		return 0;
	/* Not suspended above: its CIO sleep's owner started it again. */
	if (READ_ONCE(dart->cio_sleep))
		return 0;
	if (!dart->live_mtp)
		return pm_suspend_via_firmware() ? 0 : pm_runtime_force_resume(dev);
	if (!dart->live_mtp_sleep)
		return 0;
	dart->live_mtp_sleep = false;
	if (apple_dart_readl(dart, DART_TCR(dart, 1)) != dart->hw->tcr_bypass) {
		dev_err(dev, "live MTP bypass lost across the sleep; refusing reset of inherited DMA\n");
		return -EIO;
	}
	dev_dbg(dev, "live MTP sleep: bypass retained; no reset or invalidate\n");
	return 0;
}

static __maybe_unused int apple_dart_sys_suspend_noirq(struct device *dev)
{
	struct apple_dart *dart = dev_get_drvdata(dev);

	if (READ_ONCE(dart->m5_sleep_owner) || READ_ONCE(dart->display_dark)) {
		dart->v27_noirq_skip = true;
		return 0;
	}
	/* Kept running by .suspend above: no runtime suspend, which refuses a live MTP. */
	if (dart->live_mtp_sleep ||
	    (dart->pmp_sleep_managed && READ_ONCE(dart->pmp_wake_gated)))
		return 0;

	return pm_suspend_via_firmware() ? pm_runtime_force_suspend(dev) : 0;
}

static __maybe_unused int apple_dart_sys_resume_noirq(struct device *dev)
{
	struct apple_dart *dart = dev_get_drvdata(dev);

	if (dart->v27_noirq_skip) {
		dart->v27_noirq_skip = false;
		return 0;
	}
	if (dart->live_mtp_sleep)
		return 0;
	if (dart->pmp_sleep_managed) {
		int ret = apple_sleep_pmp_wake_error();

		/*
		 * Keep the original suspend snapshot and runtime PM reference
		 * until a later firmware wake restores the PMP power words.
		 */
		if (ret) {
			scoped_guard(spinlock_irqsave, &dart->lock)
				WRITE_ONCE(dart->pmp_wake_gated, true);
			return pm_resume_via_firmware() ? ret : 0;
		}
		scoped_guard(spinlock_irqsave, &dart->lock)
			WRITE_ONCE(dart->pmp_wake_gated, false);
	}
	return pm_suspend_via_firmware() ? apple_dart_resume_noirq(dev) : 0;
}

#ifdef CONFIG_HIBERNATION
/*
 * After a resume from disk through a boot, the boot loader has locked every
 * locked DART again with fresh firmware-owned roots, while the restored kernel
 * still describes the roots of the image (their mapping, their firmware
 * snapshot and the slots it had published): every publication then fails
 * (-EBUSY), and with it every DMA mapping through the DART (the PMP and every
 * DCP fail their buffer requests with -ENOMEM). .restore re-reads the live
 * roots whichever kernel loaded the image, re-imports them the way attach maps
 * them, and publishes the stream's page tables into them again, as attach
 * does. A root at the address the image describes is re-read too: the boot
 * loader places its roots the same way on every boot, and fills them afresh,
 * without the slots the image published. Firmware-owned memory is never
 * written: the old roots' published slots are forgotten, not retired.
 */
static int apple_dart_reimport_locked(struct apple_dart *dart)
{
	DECLARE_BITMAP(redo, DART_MAX_STREAMS) = {};
	unsigned int sid, idx;
	int ret = 0, done = 0;

	/*
	 * Two passes, as attach does: every stream's live roots are re-read and
	 * snapshotted before any of them is republished, so that a root shared
	 * by several streams is snapshotted before Linux slots enter it.
	 */
	for (sid = 0; sid < dart->num_streams; sid++) {
		bool any = false;

		for (idx = 0; idx < dart->hw->ttbr_count; idx++) {
			u64 *live = dart->locked_ttbr[sid][idx];
			u64 *owned = dart->locked_owned[sid][idx];
			struct apple_dart_fw_tree *tree = NULL, *old_tree = NULL;
			struct apple_dart_fw_root *fw, *old_fw;
			unsigned long flags;
			phys_addr_t phys;
			u64 *l1;
			u32 ttbr;
			bool four;

			if (!live || !owned)
				continue;
			four = dart->hw->tcr_4level &&
			       (apple_dart_readl(dart, DART_TCR(dart, sid)) &
				dart->hw->tcr_4level);
			ttbr = apple_dart_readl(dart, DART_TTBR(dart, sid, idx));
			if (!(ttbr & dart->hw->ttbr_valid)) {
				dev_err(dart->dev, "hibernation restore: stream %u ttbr[%u] not valid\n",
					sid, idx);
				ret = ret ?: -EIO;
				continue;
			}
			ttbr &= ~dart->hw->ttbr_valid;
			if (dart->hw->ttbr_addr_field_shift)
				ttbr >>= dart->hw->ttbr_addr_field_shift;
			phys = ((phys_addr_t)ttbr) << dart->hw->ttbr_shift;
			if (dart->fw_handoff && !apple_dart_fw_table_ram(dart, phys)) {
				ret = ret ?: -EINVAL;
				continue;
			}
			l1 = devm_memremap(dart->dev, phys, dart->pgsize, MEMREMAP_WB);
			if (IS_ERR(l1)) {
				ret = ret ?: PTR_ERR(l1);
				continue;
			}
			fw = apple_dart_snapshot_fw_root(dart, sid, l1);
			if (IS_ERR(fw)) {
				devm_memunmap(dart->dev, l1);
				ret = ret ?: PTR_ERR(fw);
				continue;
			}
			if (!idx)
				tree = apple_dart_snapshot_fw_tree(dart, sid, l1);
			spin_lock_irqsave(&dart->lock, flags);
			old_fw = dart->locked_fw[sid][idx];
			memset(owned, 0, dart->pgsize);
			dart->locked_ttbr[sid][idx] = l1;
			dart->locked_phys[sid][idx] = phys;
			dart->locked_fw[sid][idx] = fw;
			__assign_bit(sid, dart->locked_tcr_four, four);
			__set_bit(sid, dart->locked_tcr_valid);
			if (!idx) {
				old_tree = dart->locked_fw_tree[sid];
				dart->locked_fw_tree[sid] = tree;
			}
			spin_unlock_irqrestore(&dart->lock, flags);
			apple_dart_free_fw_root(dart, old_fw);
			apple_dart_free_fw_tree(dart, old_tree);
			devm_memunmap(dart->dev, live);
			any = true;
		}
		if (any)
			__set_bit(sid, redo);
	}

	for_each_set_bit(sid, redo, dart->num_streams) {
		struct apple_dart_stream_map stream = { .dart = dart };
		struct io_pgtable_cfg *cfg = READ_ONCE(dart->locked_cfg[sid]);
		int err;

		if (!cfg)
			continue;
		__set_bit(sid, stream.sidmap);
		err = apple_dart_hw_sync_locked(cfg, &stream, false, true);
		if (!err)
			err = dart->hw->invalidate_tlb(&stream);
		if (err) {
			dev_err(dart->dev, "hibernation restore: stream %u not republished: %d\n",
				sid, err);
			ret = ret ?: err;
			continue;
		}
		done++;
	}
	dev_dbg(dart->dev, "hibernation restore: %d locked streams re-imported (%d)\n",
		done, ret);
	return ret;
}

static int apple_dart_restore(struct device *dev)
{
	struct apple_dart *dart = dev_get_drvdata(dev);
	int ret;

	/*
	 * No register of a block its consumer took down can be read before it
	 * is up. Locked display and PMP DARTs also defer: the boot loader
	 * still owns those roots until the consumer's power-up. A reimport
	 * here races with that and fails with -EBUSY.
	 */
	if (READ_ONCE(dart->display_unpowered) ||
	    (dart->locked && apple_dart_hib_defer_reimport(dev->of_node))) {
		WRITE_ONCE(dart->restore_pending, true);
		apple_dart_display_irq_disable(dart);
		dev_info(dev, "hibernation restore deferred until the consumer is up\n");
		return 0;
	}
	ret = apple_dart_system_resume(dev);
	if (ret || !dart->locked)
		return ret;
	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		return ret;
	/* Logged per stream; a failed stream must not fail the whole restore. */
	apple_dart_reimport_locked(dart);
	pm_runtime_put(dev);
	return 0;
}
#endif

/* The display consumer powers the DART's block down: see apple_dart_restore(). */
void apple_dart_display_unpowered(struct device *dev)
{
	struct apple_dart *dart = dev_get_drvdata(dev);

	if (!dart)
		return;
	WRITE_ONCE(dart->display_unpowered, true);
	apple_dart_display_irq_disable(dart);
}
EXPORT_SYMBOL_GPL(apple_dart_display_unpowered);

/*
 * The display consumer powered the DART's block up again: a .restore deferred by
 * apple_dart_restore() runs now, the resume and the re-import of the locked roots.
 */
int apple_dart_display_restore(struct device *dev)
{
	struct apple_dart *dart = dev_get_drvdata(dev);
	int ret = 0;

	if (!dart)
		return -ENODEV;
	WRITE_ONCE(dart->display_unpowered, false);
#ifdef CONFIG_HIBERNATION
	if (!dart->restore_pending) {
		apple_dart_display_irq_enable(dart);
		return 0;
	}
	WRITE_ONCE(dart->restore_pending, false);
	{
		ktime_t adopt_start = ktime_get();

		ret = apple_dart_system_resume(dev);
		if (ret || !dart->locked) {
			if (ret) {
				WRITE_ONCE(dart->restore_pending, true);
				dev_err(dev, "deferred hibernation restore failed: %d\n", ret);
			} else {
				apple_dart_display_irq_enable(dart);
			}
			return ret;
		}
		ret = pm_runtime_resume_and_get(dev);
		if (ret < 0) {
			WRITE_ONCE(dart->restore_pending, true);
			return ret;
		}
		ret = apple_dart_reimport_locked(dart);
		pm_runtime_put(dev);
		if (ret)
			WRITE_ONCE(dart->restore_pending, true);
		else
			apple_dart_display_irq_enable(dart);
		dev_info(dev, "hibernation restore at consumer power-up: %d in %lld us\n",
			 ret, ktime_to_us(ktime_sub(ktime_get(), adopt_start)));
	}
#else
	apple_dart_display_irq_enable(dart);
#endif
	return ret;
}
EXPORT_SYMBOL_GPL(apple_dart_display_restore);

/*
 * A live USB controller still issues DMA during suspend-to-idle, so keep
 * both its DART and the supplier domain awake through the noirq phase.
 * Firmware-driven deep sleep and hibernation power off the SoC and wipe
 * the DART registers, so keep both on the normal save/restore path.
 */
static int apple_dart_pm_suspend(struct device *dev)
{
	struct apple_dart *dart = dev_get_drvdata(dev);

	if (!dart->keep_live || pm_suspend_via_firmware())
		return apple_dart_system_suspend(dev);

	device_set_awake_path(dev);
	return 0;
}

static int apple_dart_pm_resume(struct device *dev)
{
	struct apple_dart *dart = dev_get_drvdata(dev);

	return (dart->keep_live && !pm_suspend_via_firmware()) ?
		0 : apple_dart_system_resume(dev);
}

static int apple_dart_pm_suspend_noirq(struct device *dev)
{
	struct apple_dart *dart = dev_get_drvdata(dev);

	return (dart->keep_live && !pm_suspend_via_firmware()) ?
		0 : apple_dart_sys_suspend_noirq(dev);
}

static int apple_dart_pm_resume_noirq(struct device *dev)
{
	struct apple_dart *dart = dev_get_drvdata(dev);

	return (dart->keep_live && !pm_suspend_via_firmware()) ?
		0 : apple_dart_sys_resume_noirq(dev);
}

static const struct dev_pm_ops apple_dart_pm_ops = {
	.suspend = pm_sleep_ptr(apple_dart_pm_suspend),
	.resume = pm_sleep_ptr(apple_dart_pm_resume),
	.freeze = pm_sleep_ptr(apple_dart_system_suspend),
	.thaw = pm_sleep_ptr(apple_dart_system_resume),
	.poweroff = pm_sleep_ptr(apple_dart_system_suspend),
#ifdef CONFIG_HIBERNATION
	.restore = apple_dart_restore,
#else
	.restore = pm_sleep_ptr(apple_dart_system_resume),
#endif
	.suspend_noirq = pm_sleep_ptr(apple_dart_pm_suspend_noirq),
	.resume_noirq = pm_sleep_ptr(apple_dart_pm_resume_noirq),
	.freeze_noirq = pm_sleep_ptr(apple_dart_sys_suspend_noirq),
	.thaw_noirq = pm_sleep_ptr(apple_dart_sys_resume_noirq),
	.poweroff_noirq = pm_sleep_ptr(apple_dart_sys_suspend_noirq),
	.restore_noirq = pm_sleep_ptr(apple_dart_sys_resume_noirq),
	RUNTIME_PM_OPS(apple_dart_suspend, apple_dart_resume, NULL)
};

static const struct of_device_id apple_dart_of_match[] = {
	{ .compatible = "apple,t8152-dart-gen3", .data = &apple_dart_hw_gen3 },
	{ .compatible = "apple,t8152-avd-dart", .data = &apple_dart_hw_gen3 },
	{ .compatible = "apple,t8152-ave-dart", .data = &apple_dart_hw_gen3 },
	{ .compatible = "apple,t8152-jpeg-dart", .data = &apple_dart_hw_gen3 },
	{ .compatible = "apple,t8152-apr-dart", .data = &apple_dart_hw_gen3 },
	{ .compatible = "apple,t8152-ane-dart", .data = &apple_dart_hw_gen3 },
	{ .compatible = "apple,t8152-scaler-dart", .data = &apple_dart_hw_gen3 },
	{ .compatible = "apple,t8152-disp-isoc-dart", .data = &apple_dart_hw_gen3 },
	{ .compatible = "apple,t8152-sep-dart", .data = &apple_dart_hw_gen3 },
	{ .compatible = "apple,t8152-sio-dart", .data = &apple_dart_hw_gen3 },
	{ .compatible = "apple,t8152-acio-dart", .data = &apple_dart_hw_gen3 },
	{ .compatible = "apple,t8152-pciec-dart", .data = &apple_dart_hw_gen3 },
	{ .compatible = "apple,t8103-dart", .data = &apple_dart_hw_t8103 },
	{ .compatible = "apple,t8103-usb4-dart", .data = &apple_dart_hw_t8103_usb4 },
	{ .compatible = "apple,t8110-dart", .data = &apple_dart_hw_t8110 },
	{ .compatible = "apple,t8132-dart", .data = &apple_dart_hw_t8110 },
	{ .compatible = "apple,t6000-dart", .data = &apple_dart_hw_t6000 },
	{},
};
MODULE_DEVICE_TABLE(of, apple_dart_of_match);

/* No TLB command and no transaction outstanding on any port: -EBUSY until then. */
static int apple_dart_drained(struct apple_dart *dart)
{
	u32 params = readl(dart->regs + DART_PARAMS2);
	unsigned int rports = FIELD_GET(DART_T8110_PARAMS2_READ_PORTS, params);
	unsigned int wports = FIELD_GET(DART_T8110_PARAMS2_WRITE_PORTS, params);
	unsigned int ports = max(rports, wports);

	if (!ports || ports > 4)
		return -EIO;
	if (readl(dart->regs + DART_T8110_TLB_CMD) & DART_T8110_TLB_CMD_BUSY)
		return -EBUSY;
	for (unsigned int port = 0; port < ports; port++)
		if (readl(dart->regs + DART_T8110_OUTSTANDING(port)))
			return -EBUSY;
	return 0;
}

int apple_dart_wait_drained(struct device *dev, unsigned int timeout_us)
{
	struct apple_dart *dart;
	int ret;

	if (!dev)
		return -ENODEV;
	dart = dev_get_drvdata(dev);
	if (!dart || !dart->hw)
		return -ENODEV;
	if (dart->hw->type != DART_T8110 || dart->hw->gen3)
		return -EOPNOTSUPP;
	if (pm_runtime_suspended(dev))
		return 0;
	if (read_poll_timeout(apple_dart_drained, ret, ret != -EBUSY,
			      10, timeout_us, false, dart))
		return -EBUSY;
	return ret;
}
EXPORT_SYMBOL_GPL(apple_dart_wait_drained);

#if IS_ENABLED(CONFIG_APPLE_DART_J713_DCP)
/* The internal display DART of a DCP consumer (its firmware or display stream). */
static struct apple_dart *apple_dart_dcp_consumer(struct device *dev)
{
	struct iommu_domain *domain = iommu_get_domain_for_dev(dev);
	struct apple_dart_domain *dd;

	if (!domain || domain->owner != &apple_dart_iommu_ops)
		return NULL;
	dd = to_dart_domain(domain);
	if (!dd->dcp || dd->dcp->owner != dev || dd->dcp->dart->dispext ||
	    !dd->dcp->dart->ps_prot)
		return NULL;
	return dd->dcp->dart;
}

static int apple_dart_tlb_command(struct apple_dart *dart, u32 command)
{
	u32 status;

	writel(command, dart->regs + DART_T8110_TLB_CMD);
	return readl_poll_timeout_atomic(dart->regs + DART_T8110_TLB_CMD, status,
					 !(status & DART_T8110_TLB_CMD_BUSY), 1,
					 DART_STREAM_COMMAND_BUSY_TIMEOUT);
}

/*
 * Nothing in flight: no fault (-EIO), and no TLB command or outstanding
 * transaction (-EBUSY, which can drain).
 */
static int apple_dart_idle(struct apple_dart *dart)
{
	if (apple_dart_fault_pending(dart))
		return -EIO;
	return apple_dart_drained(dart);
}

/* Idle, giving transactions and a command just issued time to drain. */
static int apple_dart_wait_idle(struct apple_dart *dart)
{
	int ret, idle;

	ret = read_poll_timeout_atomic(apple_dart_idle, idle, idle != -EBUSY, 1,
				       DART_T8110_IDLE_TIMEOUT_US, false, dart);
	return ret ?: idle;
}

/* Its PS_PROT bank enabled and not locked: its slice can be switched. */
static int apple_dart_ps_prot_usable(struct apple_dart *dart)
{
	u32 enable, lock;
	int ret;

	ret = regmap_read(dart->ps_prot, APPLE_PS_PROT_ENABLE, &enable) ?:
	      regmap_read(dart->ps_prot, APPLE_PS_PROT_LOCK, &lock);
	if (!ret && (!(enable & BIT(0)) || (lock & BIT(0))))
		ret = -EPERM;
	return ret;
}

static int apple_dart_ps_prot_set(struct apple_dart *dart, u32 value)
{
	unsigned int reg = APPLE_PS_PROT_SLICE(dart->ps_prot_slice), now;
	int ret;

	ret = regmap_write(dart->ps_prot, reg, value);
	if (!ret)
		ret = regmap_read(dart->ps_prot, reg, &now);
	return ret ?: now == value ? 0 : -EIO;
}

/*
 * Whether apple_dart_dcp_power_off() can run for @dev's DART, changing
 * nothing: its DCP asks before the first step of its power-down.
 */
int apple_dart_dcp_power_check(struct device *dev)
{
	struct apple_dart *dart = apple_dart_dcp_consumer(dev);
	struct apple_dart_dcp *streams[3];

	if (!dart)
		return -ENODEV;
	if (READ_ONCE(dart->host_off))
		return -EALREADY;
	streams[0] = dart->dcp;
	streams[1] = dart->frontend[0];
	streams[2] = dart->frontend[1];
	for (unsigned int i = 0; i < ARRAY_SIZE(streams); i++)
		if (streams[i] && READ_ONCE(streams[i]->failed))
			return -EIO;
	return apple_dart_ps_prot_usable(dart);
}
EXPORT_SYMBOL_GPL(apple_dart_dcp_power_check);

/*
 * J713 internal display DART, before its DCP powers the display domains
 * down (its DCP CPU stopped, the DART's masters idle): as the native DART
 * power-down does, disable its enabled streams, flush with the power-down
 * TLB command and clear its clock-protection slice. From here until
 * apple_dart_dcp_power_on() its registers are not used: its commands are
 * gated, its generic DMA streams update their page tables in memory only
 * (apple_dart_host_lock()) and system sleep leaves it alone. On failure its
 * borrowed streams are retired.
 * @dev is a consumer: the DCP (firmware DART) or its PIODMA (display DART).
 */
static int apple_dart_host_power_off(struct apple_dart *dart)
{
	unsigned long flags;
	u32 enabled;
	const char *why;
	int ret;

	if (READ_ONCE(dart->host_off))
		return -EALREADY;
	/*
	 * Page-table updates stay in memory from now on; then no use of its
	 * registers either, and the uses in flight are waited for.
	 */
	apple_dart_host_lock(dart, &flags);
	WRITE_ONCE(dart->host_off, true);
	apple_dart_host_unlock(dart, flags);
	/* No exception handler may still be reading it once it powers down. */
	if (dart->irq > 0)
		synchronize_irq(dart->irq);
	apple_dart_pm_invalidate(dart, false);
	apple_dart_quiesce_commands(dart->dev);

	why = "not idle";
	ret = apple_dart_wait_idle(dart);
	if (ret)
		goto fail;
	why = "clock protection";
	ret = apple_dart_ps_prot_usable(dart) ?:
	      regmap_read(dart->ps_prot, APPLE_PS_PROT_SLICE(dart->ps_prot_slice),
			  &dart->ps_prot_saved);
	if (ret)
		goto fail;

	/* What power-up checks: the translations and their lock, and the streams. */
	apple_dart_save_state(dart);
	dart->off_protect = readl(dart->regs + DART_T8110_PROTECT);
	dart->off_lock = readl(dart->regs + DART_T8110_PROTECT_LOCK);
	dart->off_streams = readl(dart->regs + DART_T8110_ENABLE_STREAMS);

	why = "stream disable";
	writel(dart->off_streams, dart->regs + DART_T8110_DISABLE_STREAMS);
	enabled = readl(dart->regs + DART_T8110_ENABLE_STREAMS);
	ret = enabled ? -EIO : 0;
	if (ret)
		goto fail;
	why = "power-down flush";
	ret = apple_dart_tlb_command(dart, DART_T8110_TLB_CMD_POWERDOWN) ?:
	      apple_dart_wait_idle(dart);
	if (ret)
		goto fail;
	if (dart->ps_prot_saved & APPLE_PS_PROT_SLICE_ON) {
		why = "clock protection off";
		ret = apple_dart_ps_prot_set(dart, dart->ps_prot_saved & ~APPLE_PS_PROT_SLICE_ON);
		if (ret)
			goto fail;
	}
	dev_dbg(dart->dev, "powered down: streams %08x, clock protection %08x\n",
		dart->off_streams, dart->ps_prot_saved);
	return 0;
fail:
	apple_dart_fail_borrowed(dart, "power-down: %s (%d)", why, ret);
	return ret;
}

int apple_dart_dcp_power_off(struct device *dev)
{
	struct apple_dart *dart = apple_dart_dcp_consumer(dev);

	return dart ? apple_dart_host_power_off(dart) : -ENODEV;
}
EXPORT_SYMBOL_GPL(apple_dart_dcp_power_off);

/*
 * After its DCP powered the display domains up again, before the DCP CPU
 * runs: restore the clock-protection slice, check that the DART kept its
 * translations and their lock (it is not rebuilt), flush, and enable the
 * streams that were enabled at power-down. Its registers are then usable
 * again. On failure its borrowed streams are retired.
 */
static int apple_dart_host_power_on(struct apple_dart *dart)
{
	unsigned long flags;
	const char *why;
	int ret;

	if (!READ_ONCE(dart->host_off))
		return -EALREADY;
	why = "clock protection on";
	ret = apple_dart_ps_prot_set(dart, dart->ps_prot_saved);
	if (ret)
		goto fail;
	why = "state lost";
	ret = -EIO;
	/* The sleep engine rebuilt it as iBoot set it up, its streams already on. */
	if (dart->host_off_slept)
		dev_dbg(dart->dev, "power-up after a sleep: streams %08x, had %08x; protect %08x, had %08x; lock %08x, had %08x; retained %d\n",
			 readl(dart->regs + DART_T8110_ENABLE_STREAMS), dart->off_streams,
			 readl(dart->regs + DART_T8110_PROTECT), dart->off_protect,
			 readl(dart->regs + DART_T8110_PROTECT_LOCK), dart->off_lock,
			 apple_dart_state_retained(dart));
	if ((!dart->host_off_slept && readl(dart->regs + DART_T8110_ENABLE_STREAMS)) ||
	    readl(dart->regs + DART_T8110_PROTECT) != dart->off_protect ||
	    readl(dart->regs + DART_T8110_PROTECT_LOCK) != dart->off_lock ||
	    !apple_dart_state_retained_except(dart, dart->host_off_slept ?
					      apple_dart_slept_restore(dart) : 0))
		goto fail;
	dart->host_off_slept = false;
	why = "commands";
	ret = apple_dart_resume_commands(dart->dev);
	if (ret)
		goto fail;

	/*
	 * The flush, the streams and the confirmed power are one step for the
	 * streams' page-table updates (apple_dart_host_lock()): the flush covers
	 * every update made while the DART was down, and every later update
	 * finds it powered.
	 */
	apple_dart_host_lock(dart, &flags);
	why = "flush";
	ret = apple_dart_wait_idle(dart) ?:
	      apple_dart_tlb_command(dart, DART_T8110_TLB_CMD_V2);
	if (!ret) {
		why = "stream enable";
		writel(dart->off_streams, dart->regs + DART_T8110_ENABLE_STREAMS);
		if (readl(dart->regs + DART_T8110_ENABLE_STREAMS) != dart->off_streams)
			ret = -EIO;
	}
	if (!ret) {
		WRITE_ONCE(dart->host_off, false);
		spin_lock(&dart->pm_gate_lock);
		dart->pm_unverified = false;
		spin_unlock(&dart->pm_gate_lock);
	}
	apple_dart_host_unlock(dart, flags);
	if (ret)
		goto fail;
	dev_dbg(dart->dev, "powered up: state kept, streams %08x\n", dart->off_streams);
	return 0;
fail:
	apple_dart_fail_borrowed(dart, "power-up: %s (%d)", why, ret);
	return ret;
}

int apple_dart_dcp_power_on(struct device *dev)
{
	struct apple_dart *dart = apple_dart_dcp_consumer(dev);

	return dart ? apple_dart_host_power_on(dart) : -ENODEV;
}
EXPORT_SYMBOL_GPL(apple_dart_dcp_power_on);

/*
 * J713 external DCP: whether an adopted external display DART kept its
 * state, its power on (the caller's to know): the TTBR/TCR lock (PROTECT
 * and PROTECT_LOCK bit 0) as adopted, and the adopted streams' TCR and TTBR
 * as adopted. Register reads only. Kept: no longer unverified after sleep.
 * Lost (it is not rebuilt): every borrowed stream is retired, saying why.
 * @when names the occasion for the log.
 */
static int apple_dart_dispext_verify(struct apple_dart *dart, const char *when)
{
	bool kept = true, was, current_gen = false;
	unsigned long flags;
	u32 protect, lock;
	u64 gen;

	/*
	 * A use of its registers of its own, of the generation it starts in:
	 * not while asleep (between suspend and resume nothing confirms its
	 * power), and an invalidation meanwhile waits for it to end.
	 */
	spin_lock_irqsave(&dart->pm_gate_lock, flags);
	if (dart->pm_sleeping) {
		spin_unlock_irqrestore(&dart->pm_gate_lock, flags);
		dev_dbg(dart->dev, "external display DART %s during sleep: not checked\n", when);
		return -EAGAIN;
	}
	gen = dart->pm_gen;
	was = dart->pm_unverified;
	dart->pm_users++;
	spin_unlock_irqrestore(&dart->pm_gate_lock, flags);

	protect = readl(dart->regs + DART_T8110_PROTECT);
	lock = readl(dart->regs + DART_T8110_PROTECT_LOCK);
	for (unsigned int i = 0; i < ARRAY_SIZE(dart->frontend); i++) {
		struct apple_dart_dcp *dcp = dart->frontend[i];
		u32 tcr, ttbr;

		if (!dcp)
			continue;
		tcr = readl(dart->regs + DART_TCR(dart, dcp->sid));
		ttbr = readl(dart->regs + DART_TTBR(dart, dcp->sid, 0));
		kept &= tcr == DART_T8110_TCR_TRANSLATE_ENABLE && ttbr == dcp->ttbr;
		dev_dbg(dart->dev, "external display DART %s: SID%u TCR %08x TTBR0 %08x (adopted %08x)\n",
			when, dcp->sid, tcr, ttbr, dcp->ttbr);
	}
	/* The lock as adopted: set then, it must still be set. */
	kept &= (protect & lock & DART_T8110_PROTECT_TTBR_TCR) ==
		(dart->dispext_protect & dart->dispext_lock & DART_T8110_PROTECT_TTBR_TCR);

	spin_lock_irqsave(&dart->pm_gate_lock, flags);
	/* Only a check of the current generation confirms: a sleep since voids it. */
	current_gen = gen == dart->pm_gen;
	if (kept && current_gen)
		dart->pm_unverified = false;
	if (!--dart->pm_users)
		wake_up_all(&dart->pm_wq);
	spin_unlock_irqrestore(&dart->pm_gate_lock, flags);

	dev_dbg(dart->dev, "external display DART %s: protect %08x lock %08x (adopted %08x/%08x): state %s%s%s\n",
		when, protect, lock, dart->dispext_protect, dart->dispext_lock,
		kept ? "kept" : "lost",
		was ? " (unconfirmed since sleep until now)" : "",
		kept && !current_gen ? "; a sleep came meanwhile: not confirmed" : "");
	if (!kept) {
		apple_dart_quarantine_borrowed(dart, "state lost (TTBR, TCR or the lock not as adopted)");
		return -EIO;
	}
	return current_gen ? 0 : -EAGAIN;
}

/*
 * J713 external DCP: after its firmware switched the display DART on again,
 * check that the DART kept its state: the TTBR/TCR lock (PROTECT and
 * PROTECT_LOCK bit 0) still set, and the adopted streams' TCR and TTBR as
 * adopted. Register reads only. A lost state is not rebuilt: the borrowed
 * streams are retired. @consumer is the dcpext's piodma node; -ENODEV if
 * its DART is not an adopted external display DART.
 */
int apple_dart_dcp_dispext_state(struct device_node *consumer)
{
	struct of_phandle_args spec;
	struct platform_device *pdev;
	struct apple_dart *dart;
	int ret = -ENODEV;

	if (!consumer ||
	    of_parse_phandle_with_args(consumer, "iommus", "#iommu-cells", 0, &spec))
		return -ENODEV;
	pdev = of_find_device_by_node(spec.np);
	of_node_put(spec.np);
	if (!pdev)
		return -ENODEV;
	/* Only a bound, adopted one: a failed probe leaves no live state. */
	if (!device_is_bound(&pdev->dev) || pdev->dev.driver != &apple_dart_driver.driver)
		goto out;
	dart = platform_get_drvdata(pdev);
	if (!dart || !dart->dispext || !dart->frontend[1])
		goto out;
	ret = apple_dart_dispext_verify(dart, "after power-up");
out:
	put_device(&pdev->dev);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_dart_dcp_dispext_state);
#endif

/* The slice as the boot left it is the first value read, before any write. */
static u32 apple_dart_gapf_read(struct apple_dart *dart)
{
	u32 val = readl(dart->gapf);

	if (dart->gapf_boot == U32_MAX)
		dart->gapf_boot = val;

	return val;
}

/*
 * Bit 4 of this DART's GAPF slice (or its PS write-disable bit) makes the fabric reject
 * writes to its coprocessor's CPU power state. It's clear from the flush until the
 * streams come back on.
 */
static int apple_dart_gapf_release(struct apple_dart *dart)
{
	u32 val;

	if (!dart->gapf)
		return 0;

	val = apple_dart_gapf_read(dart);
	writel(val & ~dart->gapf_protect, dart->gapf);
	if (readl(dart->gapf) & dart->gapf_protect) {
		dev_err(dart->dev, "power state write protection stayed set: %#x\n", val);
		return -EIO;
	}
	dev_dbg(dart->dev, "GAPF slice %#x -> %#x\n", val, readl(dart->gapf));

	return 0;
}

/* Back to the probe value: after a wake the slice reads 0, and protect alone would give 0x10. */
static void apple_dart_gapf_protect(struct apple_dart *dart)
{
	u32 val;

	if (!dart->gapf || !dart->sleep_flushed || dart->gapf_boot == U32_MAX)
		return;

	val = readl(dart->gapf);
	writel(val | dart->gapf_boot | dart->gapf_protect, dart->gapf);
	dev_dbg(dart->dev, "GAPF slice %#x -> %#x\n", val, readl(dart->gapf));
}

/* Before its coprocessor's CPU domain is written: a protected slice would fault the write. */
int apple_dart_gapf_ready(struct device *dev)
{
	struct apple_dart *dart = dev_get_drvdata(dev);

	if (!dart->gapf || !(apple_dart_gapf_read(dart) & dart->gapf_protect))
		return 0;

	return apple_dart_gapf_release(dart);
}
EXPORT_SYMBOL_GPL(apple_dart_gapf_ready);

/*
 * T8020-type display DARTs, around their DCP's power-down. On the M1 both of them are
 * in the DCP's CPU domain and share one interrupt, so from the power-down to the
 * power-up neither is read (host_off), and maps go to memory only (display_dark).
 *
 * The DCP's power cycle resets the display DART, its lock included (measured on J313),
 * while the boot loader's wake after a real sleep sets it up locked again. So at the
 * power-up the translations saved at the power-down are written back when they were
 * lost and the DART is unlocked; lost and still locked, it stays off.
 */
static int apple_dart_display_dark_exit(struct apple_dart *dart);

/*
 * Close admission to display DART MMIO and drain in-flight TLB flushes, map
 * TCR readers, and fault IRQ handlers before the display domain powers down.
 */
static int apple_dart_display_dark_enter(struct apple_dart *dart)
{
	unsigned long flags;
	unsigned int sid, tries;
	bool entered = false;

	if (!READ_ONCE(dart->display_dark)) {
		if (!dart->display_tcr_cached) {
			for (sid = 0; sid < dart->num_streams; sid++)
				__assign_bit(sid, dart->display_tcr_four,
					     readl(dart->regs + DART_TCR(dart, sid)) &
					     dart->hw->tcr_4level);
		}
		spin_lock_irqsave(&dart->managed_lock, flags);
		if (!dart->display_dark) {
			WRITE_ONCE(dart->display_dark, true);
			entered = true;
		}
		spin_unlock_irqrestore(&dart->managed_lock, flags);
	}

	for (tries = 0; tries < 10000; tries++) {
		bool busy;

		spin_lock_irqsave(&dart->managed_lock, flags);
		busy = dart->display_writers != 0;
		spin_unlock_irqrestore(&dart->managed_lock, flags);
		if (!busy)
			break;
		usleep_range(10, 20);
	}
	if (tries == 10000) {
		if (entered)
			apple_dart_display_dark_exit(dart);
		dev_err(dart->dev, "display DART TLB writers did not drain before power-down\n");
		return -EBUSY;
	}

	/* Serialize with map paths reading DART_TCR under dart->lock. */
	spin_lock_irqsave(&dart->lock, flags);
	spin_unlock_irqrestore(&dart->lock, flags);

	if (dart->irq > 0)
		synchronize_irq(dart->irq);
	return 0;
}

static int apple_dart_display_dark_exit(struct apple_dart *dart)
{
	struct apple_dart_stream_map all = { .dart = dart };
	unsigned long flags;
	unsigned int tries;
	int ret;

	bitmap_fill(all.sidmap, dart->num_streams);
	for (tries = 0; tries < 10000; tries++) {
		bool stale = false;

		spin_lock_irqsave(&dart->managed_lock, flags);
		if (!dart->display_dark) {
			spin_unlock_irqrestore(&dart->managed_lock, flags);
			return 0;
		}
		if (!dart->display_dark_writers) {
			stale = READ_ONCE(dart->display_tlb_stale);
			WRITE_ONCE(dart->display_tlb_stale, false);
			if (!stale) {
				WRITE_ONCE(dart->display_dark, false);
				spin_unlock_irqrestore(&dart->managed_lock, flags);
				return 0;
			}
		}
		spin_unlock_irqrestore(&dart->managed_lock, flags);
		if (stale) {
			ret = dart->hw->invalidate_tlb(&all);
			if (ret) {
				spin_lock_irqsave(&dart->managed_lock, flags);
				WRITE_ONCE(dart->display_tlb_stale, true);
				spin_unlock_irqrestore(&dart->managed_lock, flags);
				dev_err(dart->dev, "TLB invalidation at power-on failed: %d\n",
					ret);
				return ret;
			}
			continue;
		}
		usleep_range(10, 20);
	}
	dev_err(dart->dev, "display DART dark writers did not drain at power-on\n");
	return -EBUSY;
}

static int apple_dart_t8020_display_streams(struct apple_dart *dart, u32 streams, bool on,
					    bool flush)
{
	struct apple_dart_stream_map map = { .dart = dart };
	void __iomem *enable = dart->regs + dart->hw->enable_streams;
	unsigned long bits = streams;
	unsigned int sid, idx;
	u32 error;
	int ret = 0;

	if (on) {
		if (!READ_ONCE(dart->host_off) && !READ_ONCE(dart->display_dark))
			return 0;
		if (dart->display_saved && !apple_dart_state_retained(dart)) {
			/* Not rewritable: it stays off and dark, and its streams stay off. */
			if (apple_dart_is_locked(dart)) {
				if (!streams ||
				    !apple_dart_state_retained_except(dart, ~(u64)streams)) {
					unsigned int fs = streams ? __ffs(streams) : 0;

					if (fs >= dart->num_streams)
						fs = 0;
					dev_err(dart->dev,
						"translations lost at the power-down, and locked (cfg=%#x en=%#x sid%u tcr=%#x/%#x ttbr0=%#x/%#x)\n",
						apple_dart_readl(dart, dart->hw->lock),
						readl(enable), fs,
						apple_dart_readl(dart, DART_TCR(dart, fs)),
						dart->save_tcr[fs],
						apple_dart_readl(dart, DART_TTBR(dart, fs, 0)),
						dart->save_ttbr[fs][0]);
					return -EIO;
				}
				dev_info(dart->dev,
					 "locked display DART retained active streams %#x across power-down (cfg=%#x)\n",
					 streams, apple_dart_readl(dart, dart->hw->lock));
			} else {
				/*
				 * Reset with its domain: set up as at a resume,
				 * with its translations.
				 */
				ret = apple_dart_hw_reset(dart);
				if (ret && ret != -EBUSY)
					dev_warn(dart->dev, "reset at power-on: %d\n", ret);
				/*
				 * Keep target streams disabled until dark drain
				 * and TLB flush succeed.
				 */
				writel(readl(enable) & ~streams, enable);
				for (sid = 0; sid < dart->num_streams; sid++) {
					for (idx = 0; idx < dart->hw->ttbr_count; idx++)
						writel(dart->save_ttbr[sid][idx],
						       dart->regs + DART_TTBR(dart, sid, idx));
					writel(dart->save_tcr[sid],
					       dart->regs + DART_TCR(dart, sid));
				}
				ret = 0;
				dev_dbg(dart->dev, "translations put back at power-on\n");
			}
		}
		error = readl(dart->regs + DART_T8020_ERROR);
		if (error & DART_T8020_ERROR_FLAG)
			writel(error, dart->regs + DART_T8020_ERROR);
		/*
		 * Drain dark page-table writers and invalidate the TLB before
		 * enabling streams or reopening DMA.
		 */
		scoped_guard(spinlock_irqsave, &dart->managed_lock)
			WRITE_ONCE(dart->display_tlb_stale, true);
		ret = apple_dart_display_dark_exit(dart);
		if (ret)
			return ret;
		if (dart->display_saved)
			writel(readl(enable) | (dart->display_enable & streams), enable);
		dart->host_off_slept = false;
		dart->display_saved = false;
		dart->sleep_flushed = false;
		WRITE_ONCE(dart->host_off, false);
		return 0;
	}

	/*
	 * The first power-down call sets it off, flushed or not (the display DART's comes from
	 * its firmware, without a flush). A later one, as after a sleep that didn't reach the
	 * commit, may find the domains off already, and leaves it.
	 */
	if (READ_ONCE(dart->host_off))
		return 0;
	ret = apple_dart_display_dark_enter(dart);
	if (ret)
		return ret;
	if (!dart->display_saved) {
		apple_dart_save_state(dart);
		dart->display_enable = readl(enable);
		dart->display_saved = true;
	}
	writel(readl(enable) & ~streams, enable);
	if (flush) {
		for_each_set_bit(sid, &bits, dart->num_streams)
			set_bit(sid, map.sidmap);
		ret = dart->hw->invalidate_tlb(&map);
		if (ret) {
			dev_err(dart->dev, "flush for a power-down failed: %d\n", ret);
			return ret;
		}
		dart->sleep_flushed = true;
	}
	/* Its interrupt handler checks this before it reads anything. */
	WRITE_ONCE(dart->host_off, true);

	return 0;
}

/*
 * What macOS writes to T8140's display DARTs around a display power cycle:
 * measured under aura, with the offsets the driver has no name for. It never
 * writes their TCR or TTBR, and reads the same values back after each power-on,
 * deep sleep included, so neither does this.
 *
 * Stopping again after a sleep that never reached the commit does nothing: the
 * domains may be off by then.
 */
/*
 * T6041: a display DART is locked, so the driver neither saves nor restores its TCR / TTBR, and
 * after a real sleep the panel stayed black with everything else up. Keep the words of @streams
 * before the sleep (save), and after it write back what differs (!save). Returns how many words
 * were written back.
 */
int apple_dart_display_keep(struct device *dev, u32 streams, bool save)
{
	static DEFINE_MUTEX(keep_lock);
	/* Two DARTs (DCP and display) for each of the T6041's five display processors. */
	static struct { struct apple_dart *dart; u32 tcr[32]; u32 ttbr[32][4]; } keep[10];
	struct apple_dart *dart = dev_get_drvdata(dev);
	unsigned long bits = streams;
	unsigned int sid, idx, k, n = 0;

	if (!dart)
		return -ENODEV;
	/* Runtime idle workers and panel DPMS may allocate slots concurrently. */
	guard(mutex)(&keep_lock);
	for (k = 0; k < ARRAY_SIZE(keep) && keep[k].dart && keep[k].dart != dart; k++)
		;
	if (k == ARRAY_SIZE(keep))
		return -ENOSPC;
	if (!save && keep[k].dart != dart)
		return -ENOENT;
	keep[k].dart = dart;
	for_each_set_bit(sid, &bits, 32) {
		u32 tcr = readl(dart->regs + DART_TCR(dart, sid));

		if (sid >= dart->num_streams)
			break;
		if (save)
			keep[k].tcr[sid] = tcr;
		for (idx = 0; idx < dart->hw->ttbr_count && idx < 4; idx++) {
			u32 ttbr = readl(dart->regs + DART_TTBR(dart, sid, idx));

			if (save) {
				keep[k].ttbr[sid][idx] = ttbr;
				continue;
			}
			if (ttbr != keep[k].ttbr[sid][idx]) {
				writel(keep[k].ttbr[sid][idx], dart->regs + DART_TTBR(dart, sid, idx));
				n++;
			}
		}
		if (!save && tcr != keep[k].tcr[sid]) {
			writel(keep[k].tcr[sid], dart->regs + DART_TCR(dart, sid));
			n++;
		}
	}
	return n;
}
EXPORT_SYMBOL_GPL(apple_dart_display_keep);

static int apple_dart_t8112_display_streams(struct apple_dart *dart, u32 streams, bool on,
					    bool flush)
{
	struct apple_dart_stream_map map = { .dart = dart };
	unsigned long bits = streams;
	unsigned int sid, idx;
	u32 error;
	int ret = 0;

	if (on) {
		if (!READ_ONCE(dart->host_off) && !READ_ONCE(dart->display_dark))
			return 0;
		if (dart->display_saved && !apple_dart_state_retained(dart)) {
			if (apple_dart_is_locked(dart)) {
				dev_err(dart->dev, "translations lost at the power-down, and locked\n");
				return -EIO;
			}
			ret = apple_dart_hw_reset(dart);
			if (ret && ret != -EBUSY)
				dev_warn(dart->dev, "reset at power-on: %d\n", ret);
			for_each_set_bit(sid, &bits, dart->num_streams)
				writel(BIT(sid), dart->regs + DART_T8110_DISABLE_STREAMS);
			for (sid = 0; sid < dart->num_streams; sid++) {
				for (idx = 0; idx < dart->hw->ttbr_count; idx++)
					writel(dart->save_ttbr[sid][idx],
					       dart->regs + DART_TTBR(dart, sid, idx));
				writel(dart->save_tcr[sid], dart->regs + DART_TCR(dart, sid));
			}
			ret = 0;
			dev_dbg(dart->dev, "translations put back at power-on\n");
		}
		error = readl(dart->regs + DART_T8110_ERROR);
		if (error & DART_T8110_ERROR_FLAG)
			writel(error, dart->regs + DART_T8110_ERROR);
		scoped_guard(spinlock_irqsave, &dart->managed_lock)
			WRITE_ONCE(dart->display_tlb_stale, true);
		ret = apple_dart_display_dark_exit(dart);
		if (ret)
			return ret;
		if (dart->display_saved)
			writel(dart->display_enable & streams,
			       dart->regs + DART_T8110_ENABLE_STREAMS);
		else
			writel(streams, dart->regs + DART_T8110_ENABLE_STREAMS);
		dart->host_off_slept = false;
		dart->display_saved = false;
		dart->sleep_flushed = false;
		WRITE_ONCE(dart->host_off, false);
		return 0;
	}

	if (READ_ONCE(dart->host_off))
		return 0;
	if (!READ_ONCE(dart->display_dark)) {
		apple_dart_save_state(dart);
		dart->display_enable = readl(dart->regs + DART_T8110_ENABLE_STREAMS);
		dart->display_saved = true;
	}
	ret = apple_dart_display_dark_enter(dart);
	if (ret)
		return ret;
	for_each_set_bit(sid, &bits, dart->num_streams)
		writel(BIT(sid), dart->regs + DART_T8110_DISABLE_STREAMS);
	if (flush) {
		for_each_set_bit(sid, &bits, dart->num_streams)
			set_bit(sid, map.sidmap);
		ret = dart->hw->invalidate_tlb(&map);
		if (ret) {
			dev_err(dart->dev, "flush for a power-down failed: %d\n", ret);
			return ret;
		}
		dart->sleep_flushed = true;
	}
	WRITE_ONCE(dart->host_off, true);

	return 0;
}

int apple_dart_display_streams_saved(struct device *dev, u32 streams, bool on, bool flush)
{
	struct apple_dart *dart = dev_get_drvdata(dev);

	if (!dart)
		return -ENODEV;
	return apple_dart_t8112_display_streams(dart, streams, on, flush);
}
EXPORT_SYMBOL_GPL(apple_dart_display_streams_saved);

int apple_dart_display_streams(struct device *dev, u32 streams, bool on, bool flush)
{
	struct apple_dart *dart = dev_get_drvdata(dev);
	unsigned long bits = streams;
	unsigned int sid;
	u32 status;
	int ret;

	if (dart->hw->type == DART_T8020 || dart->hw->type == DART_T6000)
		return apple_dart_t8020_display_streams(dart, streams, on, flush);
	if (of_device_is_compatible(dev->of_node, "apple,t8112-dart"))
		return apple_dart_t8112_display_streams(dart, streams, on, flush);
	/* Gen3 display DARTs are SPTM-locked; mark dark without touching T8110 regs. */
	if (dart->hw->gen3)
		return on ? apple_dart_display_dark_exit(dart) :
			    apple_dart_display_dark_enter(dart);

	if (on) {
		apple_dart_gapf_protect(dart);
		dart->sleep_flushed = false;
		/* Maps or unmaps while it was dark left their invalidations here. */
		ret = apple_dart_display_dark_exit(dart);
		if (ret)
			return ret;
		writel(0, dart->regs + DART_T8110_DIAG_LOCK);
		writel(0, dart->regs + (dart->version >= 0x0202 ?
					DART_T8110_V2_ERROR_MASK :
					DART_T8110_ERROR_MASK));
		writel(streams, dart->regs + DART_T8110_ENABLE_STREAMS);
		return 0;
	}

	if (flush && dart->sleep_flushed)
		return 0;

	ret = apple_dart_display_dark_enter(dart);
	if (ret)
		return ret;

	if (dart->version >= 0x0202) {
		writel(U32_MAX, dart->regs + DART_T8110_V2_ERROR_MASK);
		writel(0, dart->regs + DART_T8110_EXCEPTION(0));
		writel(U32_MAX, dart->regs + DART_T8110_ERR_IRQ_STATUS);
	} else {
		unsigned int i;

		writel(U32_MAX, dart->regs + DART_T8110_ERROR_MASK);
		writel(readl(dart->regs + DART_T8110_ERROR),
		       dart->regs + DART_T8110_ERROR);
		for (i = 0; i < DIV_ROUND_UP(dart->num_streams, 32); i++)
			writel(U32_MAX, dart->regs + DART_T8110_ERROR_STREAMS + 4 * i);
	}
	for_each_set_bit(sid, &bits, BITS_PER_TYPE(streams))
		writel(BIT(sid), dart->regs + DART_T8110_DISABLE_STREAMS);
	if (!flush)
		return 0;

	if (dart->version >= 0x0202) {
		writel(0xa000, dart->regs + DART_T8110_TLB_CMD);
		ret = readl_poll_timeout_atomic(dart->regs + DART_T8110_TLB_CMD, status,
						!(status & DART_T8110_TLB_CMD_BUSY), 1,
						DART_T8110_FLUSH_BUSY_TIMEOUT);
	} else {
		ret = 0;
		for_each_set_bit(sid, &bits, BITS_PER_TYPE(streams)) {
			u32 cmd = FIELD_PREP(DART_T8110_TLB_CMD_OP,
					     DART_T8110_TLB_CMD_OP_FLUSH_SID) |
				  FIELD_PREP(DART_T8110_TLB_CMD_STREAM, sid);

			ret = readl_poll_timeout_atomic(dart->regs + DART_T8110_TLB_CMD,
							status,
							!(status & DART_T8110_TLB_CMD_BUSY),
							1, DART_T8110_FLUSH_BUSY_TIMEOUT);
			if (ret)
				break;
			writel(cmd, dart->regs + DART_T8110_TLB_CMD);
			ret = readl_poll_timeout_atomic(dart->regs + DART_T8110_TLB_CMD,
							status,
							!(status & DART_T8110_TLB_CMD_BUSY),
							1, DART_T8110_FLUSH_BUSY_TIMEOUT);
			if (ret)
				break;
		}
	}
	if (ret) {
		dev_err(dev, "flush for a power-down didn't finish: %#x\n", status);
		return ret;
	}
	ret = apple_dart_gapf_release(dart);
	if (ret)
		return ret;
	dart->sleep_flushed = true;

	return 0;
}
EXPORT_SYMBOL_GPL(apple_dart_display_streams);

/*
 * After apple_dart_display_streams(@streams, off): the streams read disabled, and the DART has
 * no TLB command and no transaction outstanding on any port, so the blocks behind it can be
 * powered down. A pending fault doesn't hold that up. -EIO if a stream is still enabled,
 * -ETIMEDOUT if the transactions did not drain.
 */
int apple_dart_display_streams_idle(struct device *dev, u32 streams)
{
	struct apple_dart *dart = dev_get_drvdata(dev);
	int ret, drained;

	if (!dart)
		return -ENODEV;
	if (readl(dart->regs + DART_T8110_ENABLE_STREAMS) & streams)
		return -EIO;
	ret = read_poll_timeout_atomic(apple_dart_drained, drained, drained != -EBUSY, 1,
				       DART_T8110_IDLE_TIMEOUT_US, false, dart);
	return ret ?: drained;
}
EXPORT_SYMBOL_GPL(apple_dart_display_streams_idle);

/*
 * The streams a T8110 display DART has enabled, read while its domain is up: what a DCP
 * whose device tree names no streams stops and enables again around its power cycle. The
 * mask holds streams 0 to 31; a DART with any stream above them enabled can't be described
 * by it and reads 0, which its caller takes as no streams to stop.
 */
u32 apple_dart_enabled_streams(struct device *dev)
{
	struct apple_dart *dart = dev_get_drvdata(dev);
	unsigned int i;

	if (!dart || dart->hw->type != DART_T8110)
		return 0;
	for (i = 1; i < DIV_ROUND_UP(dart->num_streams, 32); i++) {
		if (readl(dart->regs + DART_T8110_ENABLE_STREAMS + 4 * i)) {
			dev_warn_once(dart->dev, "streams above 31 enabled: not reported\n");
			return 0;
		}
	}
	return readl(dart->regs + DART_T8110_ENABLE_STREAMS);
}
EXPORT_SYMBOL_GPL(apple_dart_enabled_streams);

/*
 * A DART whose domain goes off with its consumer's, at runtime, while other users still map
 * into it: dark, maps reach memory only and their invalidations wait; lit, those run. Its
 * streams are left as they are. Call it dark while it's still powered.
 */
int apple_dart_power_dark(struct device *dev, bool dark)
{
	struct apple_dart *dart = dev_get_drvdata(dev);

	if (!dart)
		return -ENODEV;
	if (dark)
		return apple_dart_display_dark_enter(dart);
	return apple_dart_display_dark_exit(dart);
}
EXPORT_SYMBOL_GPL(apple_dart_power_dark);

static struct platform_driver apple_dart_driver = {
	.driver	= {
		.name			= "apple-dart",
		.of_match_table		= apple_dart_of_match,
		.suppress_bind_attrs    = true,
		.pm			= pm_ptr(&apple_dart_pm_ops),
	},
	.probe	= apple_dart_probe,
	.remove = apple_dart_remove,
	.shutdown = apple_dart_shutdown,
};

module_platform_driver(apple_dart_driver);

#if IS_ENABLED(CONFIG_KUNIT) && !defined(MODULE)
static void apple_dart_fw_leaf_test(struct kunit *test)
{
	const u64 leaf = GENMASK_ULL(51, 40) |
			 ((u64)(0x280000 >> 4) & GENMASK_ULL(37, 10)) |
			 BIT_ULL(0);
	const int rwc = IOMMU_READ | IOMMU_WRITE | IOMMU_CACHE;
	phys_addr_t phys;
	int prot;
	bool valid, matched;

	valid = apple_dart_fw_leaf_decode(0, 0x4000, &phys, &prot);
	KUNIT_EXPECT_FALSE(test, valid);
	valid = apple_dart_fw_leaf_decode(BIT_ULL(0), 0x4000,
					  &phys, &prot);
	KUNIT_EXPECT_FALSE(test, valid);
	valid = apple_dart_fw_leaf_decode(leaf, 0x4000, &phys, &prot);
	KUNIT_ASSERT_TRUE(test, valid);
	matched = apple_dart_fw_mapping_matches(phys, prot, 0x280000, rwc);
	KUNIT_EXPECT_TRUE(test, matched);
	matched = apple_dart_fw_mapping_matches(phys, prot, 0x284000, rwc);
	KUNIT_EXPECT_FALSE(test, matched);
	valid = apple_dart_fw_leaf_decode(leaf | BIT_ULL(2), 0x4000,
					  &phys, &prot);
	KUNIT_ASSERT_TRUE(test, valid);
	matched = apple_dart_fw_mapping_matches(phys, prot, 0x280000, rwc);
	KUNIT_EXPECT_FALSE(test, matched);
}

static struct kunit_case apple_dart_fw_cases[] = {
	KUNIT_CASE(apple_dart_fw_leaf_test),
	{}
};

static struct kunit_suite apple_dart_fw_suite = {
	.name = "apple-dart-firmware-leaf",
	.test_cases = apple_dart_fw_cases,
};

kunit_test_suite(apple_dart_fw_suite);
#endif

#if IS_ENABLED(CONFIG_APPLE_DART_KUNIT_TEST)
static int apple_dart_v27_cycle_flush(struct apple_dart *d);
#include "apple-dart-test.c"
#endif

MODULE_DESCRIPTION("IOMMU API for Apple's DART");
MODULE_AUTHOR("Sven Peter <sven@svenpeter.dev>");
MODULE_LICENSE("GPL v2");

static bool apple_dart_m5_streams_unowned(struct apple_dart *dart, u32 allowed)
{
	unsigned int word;

	for (word = 0; word < BITS_TO_U32(dart->num_streams); word++)
		if (readl(dart->regs + DART_T8110_ENABLE_STREAMS + 4 * word) &
		    ~(word ? 0U : allowed))
			return true;
	return false;
}

static int apple_dart_m5_idle(struct apple_dart *dart)
{
	u32 params = readl(dart->regs + DART_PARAMS2);
	unsigned int rports = FIELD_GET(DART_T8110_PARAMS2_READ_PORTS, params);
	unsigned int wports = FIELD_GET(DART_T8110_PARAMS2_WRITE_PORTS, params);
	unsigned int port, ports = max(rports, wports);

	if (!ports || ports > 4 || apple_dart_fault_pending(dart))
		return -EIO;
	if (readl(dart->regs + DART_T8110_TLB_CMD) & DART_T8110_TLB_CMD_BUSY)
		return -EBUSY;
	for (port = 0; port < ports; port++)
		if (readl(dart->regs + DART_T8110_OUTSTANDING(port)))
			return -EBUSY;
	return 0;
}


/*
 * T6050 (firmware 27): a display coprocessor's DART around a stop and restart of that
 * coprocessor after a wake, outside a system sleep, and the internal display pipe's DART
 * around a power cycle of the display's domain.
 *
 * One stop or start of the internal display coprocessor's DART around a firmware restart after a
 * wake, in the order macOS writes it around every stop and run bit: at a
 * stop the error interrupts masked and cleared, streams 23 and 24 disabled one write each, the TLB
 * command, then the protection slice to 2; before a start the slice back to 0x12, the diagnostic
 * lock and error mask cleared and both streams enabled. No table is touched.
 */
/*
 * The display coprocessors' DARTs have no protection range in this machine's tree; each one's
 * slice is the GAPF word macOS writes for it around these writes.
 */
static const struct {
	resource_size_t dart, slice;
} m5_dcp_slices[] = {
	{ 0x48a340000ULL, 0x2803f0a80ULL },	/* the internal panel's */
	{ 0x2b2340000ULL, 0x2803f0500ULL },	/* DCPEXT0 */
	{ 0x392340000ULL, 0x2803f0840ULL },	/* DCPEXT1 */
	{ 0x302340000ULL, 0x2803f06c0ULL },	/* DCPEXT2 */
	{ 0x306340000ULL, 0x2803f0780ULL },	/* DCPEXT3 */
};
static void __iomem *m5_dcp_slice[ARRAY_SIZE(m5_dcp_slices)];

int apple_dart_m5_display_cycle(struct device *dev, bool on)
{
	struct apple_dart *dart;
	void __iomem *gapf;
	u32 status;
	int ret = 0;

	if (!dev || dev->driver != &apple_dart_driver.driver || !dev_get_drvdata(dev))
		return -ENODEV;
	dart = dev_get_drvdata(dev);
	if (dart->hw->type != DART_T8110)
		return -EOPNOTSUPP;
	gapf = dart->gapf;
	if (!gapf) {
		struct resource *res = platform_get_resource(to_platform_device(dev),
							     IORESOURCE_MEM, 0);
		unsigned int i;

		for (i = 0; res && i < ARRAY_SIZE(m5_dcp_slices); i++)
			if (res->start == m5_dcp_slices[i].dart)
				break;
		if (!res || i == ARRAY_SIZE(m5_dcp_slices))
			return -EOPNOTSUPP;
		if (!m5_dcp_slice[i])
			m5_dcp_slice[i] = ioremap(m5_dcp_slices[i].slice, 4);
		gapf = m5_dcp_slice[i];
		if (!gapf)
			return -ENOMEM;
	}
	if (on) {
		scoped_guard(spinlock_irqsave, &dart->lock) {
			writel(0x12, gapf);
			writel(0, dart->regs + DART_T8110_DIAG_LOCK);
			writel(0, dart->regs + DART_T8110_V2_ERROR_MASK);
			writel(BIT(23) | BIT(24), dart->regs + DART_T8110_ENABLE_STREAMS);
		}
		dev_dbg(dev, "display start: TCR23 %#x TTBR23 %#x TCR24 %#x TTBR24 %#x slice %#x\n",
			readl(dart->regs + DART_TCR(dart, 23)),
			readl(dart->regs + DART_TTBR(dart, 23, 0)),
			readl(dart->regs + DART_TCR(dart, 24)),
			readl(dart->regs + DART_TTBR(dart, 24, 0)), readl(gapf));
		return 0;
	}
	dev_dbg(dev, "display stop: TCR23 %#x TTBR23 %#x TCR24 %#x TTBR24 %#x slice %#x\n",
		readl(dart->regs + DART_TCR(dart, 23)), readl(dart->regs + DART_TTBR(dart, 23, 0)),
		readl(dart->regs + DART_TCR(dart, 24)), readl(dart->regs + DART_TTBR(dart, 24, 0)),
		readl(gapf));
	guard(spinlock_irqsave)(&dart->lock);
	writel(0xffffffff, dart->regs + DART_T8110_V2_ERROR_MASK);
	writel(0, dart->regs + DART_T8110_EXCEPTION(0));
	writel(0xffffffff, dart->regs + DART_T8110_V24_ERR_IRQ_STATUS);
	writel(BIT(23), dart->regs + DART_T8110_DISABLE_STREAMS);
	writel(BIT(24), dart->regs + DART_T8110_DISABLE_STREAMS);
	writel(0xa000, dart->regs + DART_T8110_TLB_CMD);
	ret = readl_poll_timeout_atomic(dart->regs + DART_T8110_TLB_CMD, status,
					!(status & DART_T8110_TLB_CMD_BUSY), 1, 1000);
	writel(0x2, gapf);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_dart_m5_display_cycle);

static int apple_dart_m5_match_disp0(struct device *dev, const void *data)
{
	struct resource *res = platform_get_resource(to_platform_device(dev), IORESOURCE_MEM, 0);

	return res && res->start == 0x48a300000ULL && dev_get_drvdata(dev);
}

/*
 * Before the display domain goes off: every stream whose context is valid now is remembered, for
 * apple_dart_m5_display_rewrite(). A locked DART has no saved state otherwise. A stream already
 * found invalid keeps what was remembered for it.
 */
int apple_dart_m5_display_snapshot(struct device *dev)
{
	struct apple_dart *dart;
	unsigned int sid, idx, n = 0;

	if (dev)
		get_device(dev);
	else
		dev = driver_find_device(&apple_dart_driver.driver, NULL, NULL,
					 apple_dart_m5_match_disp0);
	if (!dev)
		return -ENODEV;
	dart = dev_get_drvdata(dev);
	if (dev->driver != &apple_dart_driver.driver || !dart || dart->hw->type != DART_T8110) {
		put_device(dev);
		return -EOPNOTSUPP;
	}
	scoped_guard(spinlock_irqsave, &dart->lock) {
		for (sid = 0; sid < dart->num_streams; sid++) {
			if (!(readl(dart->regs + DART_TTBR(dart, sid, 0)) & dart->hw->ttbr_valid))
				continue;
			dart->save_tcr[sid] = readl(dart->regs + DART_TCR(dart, sid));
			for (idx = 0; idx < dart->hw->ttbr_count; idx++)
				dart->save_ttbr[sid][idx] =
					readl(dart->regs + DART_TTBR(dart, sid, idx));
			n++;
		}
		dart->m5_disp_streams = readl(dart->regs + DART_T8110_ENABLE_STREAMS);
	}
	dev_dbg(dev, "display pipe: %u streams remembered, stream 0 TCR %#x TTBR %#x, streams %#x\n",
		n, dart->save_tcr[0], dart->save_ttbr[0][0], dart->m5_disp_streams);
	put_device(dev);
	return n;
}
EXPORT_SYMBOL_GPL(apple_dart_m5_display_snapshot);

/*
 * The internal display pipe's DART after a power cycle of the display domain: Linux's own saved
 * translation registers written back wherever a stream's no longer read as saved. macOS does
 * not write this DART from the AP; here stream 0 carries Linux's framebuffer
 * mappings, and the firmware's first scan-out after the restart cycles faulted on a cleared
 * context entry. With no device, the internal panel's display pipe DART is looked up.
 */
int apple_dart_m5_display_rewrite(struct device *dev)
{
	struct apple_dart_stream_map map = { };
	struct apple_dart *dart;
	unsigned int sid, idx, n = 0;
	u32 tcr0, ttbr0, streams;
	bool found = !dev;
	int ret = 0;

	if (dev)
		get_device(dev);
	else
		dev = driver_find_device(&apple_dart_driver.driver, NULL, NULL,
					 apple_dart_m5_match_disp0);
	if (!dev)
		return -ENODEV;
	dart = dev_get_drvdata(dev);
	if (dev->driver != &apple_dart_driver.driver || !dart || dart->hw->type != DART_T8110) {
		put_device(dev);
		return -EOPNOTSUPP;
	}
	map.dart = dart;
	scoped_guard(spinlock_irqsave, &dart->lock) {
		tcr0 = readl(dart->regs + DART_TCR(dart, 0));
		ttbr0 = readl(dart->regs + DART_TTBR(dart, 0, 0));
		streams = readl(dart->regs + DART_T8110_ENABLE_STREAMS);
		for (sid = 0; sid < dart->num_streams; sid++) {
			bool differs = false;

			/* The firmware's locked streams keep their own; they are not Linux's. */
			if (dart->locked_fw_tree[sid])
				continue;
			if (!dart->save_tcr[sid] && !dart->save_ttbr[sid][0])
				continue;
			for (idx = 0; idx < dart->hw->ttbr_count; idx++)
				differs |= readl(dart->regs + DART_TTBR(dart, sid, idx)) !=
					   dart->save_ttbr[sid][idx];
			differs |= readl(dart->regs + DART_TCR(dart, sid)) != dart->save_tcr[sid];
			if (!differs)
				continue;
			for (idx = 0; idx < dart->hw->ttbr_count; idx++)
				writel(dart->save_ttbr[sid][idx],
				       dart->regs + DART_TTBR(dart, sid, idx));
			writel(dart->save_tcr[sid], dart->regs + DART_TCR(dart, sid));
			for (idx = 0; idx < dart->hw->ttbr_count; idx++)
				if (readl(dart->regs + DART_TTBR(dart, sid, idx)) !=
				    dart->save_ttbr[sid][idx])
					ret = -EIO;
			if (readl(dart->regs + DART_TCR(dart, sid)) != dart->save_tcr[sid])
				ret = -EIO;
			__set_bit(sid, map.sidmap);
			n++;
		}
		if (n && dart->m5_disp_streams && streams != dart->m5_disp_streams)
			writel(dart->m5_disp_streams, dart->regs + DART_T8110_ENABLE_STREAMS);
	}
	if (n && dart->hw->invalidate_tlb(&map))
		ret = ret ?: -EIO;
	dev_dbg(dev,
		"display pipe%s: %u streams rewritten (%d); stream 0 TCR %#x TTBR %#x (saved %#x %#x) -> %#x %#x, streams %#x (saved %#x) -> %#x, protect %#x lock %#x\n",
		found ? "" : " (driver)", n, ret, tcr0, ttbr0, dart->save_tcr[0],
		dart->save_ttbr[0][0], readl(dart->regs + DART_TCR(dart, 0)),
		readl(dart->regs + DART_TTBR(dart, 0, 0)), streams, dart->m5_disp_streams,
		readl(dart->regs + DART_T8110_ENABLE_STREAMS),
		readl(dart->regs + DART_T8110_PROTECT), readl(dart->regs + DART_T8110_PROTECT_LOCK));
	put_device(dev);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_dart_m5_display_rewrite);

#include "apple-dart-v27-late.inc"
