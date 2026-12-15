// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple internal display enable gate (T6030, T6031, T6034, T8122 and T6041)
 *
 * The T6030 device tree describes the internal display (the DCP, its
 * mailbox, the two display DARTs and the display subsystem) with every node
 * disabled. Kernels that cannot take the display over from iBoot therefore
 * keep scanning out through the simple framebuffer, and all of them can
 * share one device tree.
 *
 * This gate enables those five nodes before platform devices are created.
 * It acts only if the boot loader has set apple,t6030-handoff = <1> on the
 * DCP and on the display subsystem, which it does after it has checked and
 * locked the inherited DART mappings; the external display processors get
 * their own markers (see gate_dcpext() below). A boot loader that does
 * not hand the internal display over leaves no
 * marker, and the display stays on the boot framebuffer, as it does with
 * nomodeset, which keeps the display driver (and so the PMP start) away.
 * The targets are found through the DCP's and the
 * display subsystem's phandles, and each must still be disabled. Otherwise
 * nothing is changed.
 *
 * The DCP firmware needs the power management processor (PMP) running,
 * which iBoot leaves loaded but halted. Once the display nodes are enabled,
 * the gate also adds the PMP from a built-in overlay: its node, DART and
 * mailbox (disabled), and a PMP report node whose driver sets the display
 * and storage requests and starts the PMP when the display driver asks for
 * it. The PMP node needs this Mac's board and DRAM vendor ids and its PMP
 * tunables. A boot loader that copies them from the ADT into
 * /chosen/aurora,t6030-pmp gets the T6030 overlay with those values, on any
 * T6030 board; without them, only a J516S gets the PMP, from an overlay with
 * one J516S's values. Before any driver probes, the gate then
 *  - raises the minimum power state of the display domains (display
 *    subsystem, front end and DCP CPU) to "active", so that the PMP can
 *    never power the running DCP down;
 *  - keeps the PMP and PMS_SRAM domains on, as iBoot left them: the PTD the
 *    DCP firmware and the PMP share lives in that SRAM;
 *  - gives the PMP DART and mailbox the interrupt parent of the DCP mailbox.
 * Everything the PMP needs is checked before the display nodes are enabled.
 * Without PMP values for this Mac, or if a check fails or the PMP cannot be
 * added, the display nodes stay (or are put back) disabled and the display
 * stays on the boot framebuffer.
 *
 * What differs between SoCs is in struct gate_soc. On T8122 (M3) the gate
 * serves the same handoff, marked apple,t8122-handoff by the boot loader on
 * apple,t8122-dcp and apple,t8122-display-subsystem nodes. Its device tree
 * already describes the PMP, its DART, mailbox and report (disabled where it
 * must be), so the gate adds no overlay there: it checks that the PMP
 * topology is complete and unused, and then completes it (see
 * gate_reuse_resolve()). There is no T8122 fallback: the boot loader must pass
 * this Mac's PMP values in /chosen/aurora,t8122-pmp, or nothing is enabled. A
 * T8122 device tree without display nodes is normal and the gate says
 * nothing.
 *
 * On T6031 (M3 Max) the gate serves the same handoff, marked
 * apple,t6031-handoff, on every T6031 board whose boot loader marks it: the
 * marker is what says the display can be taken over, not the board. There
 * is no command-line switch: a boot loader that does not hand the display
 * over (aura's chosen.aurora,t6031-dcp=0) leaves no marker, and the display
 * stays on the boot framebuffer. The T6031 GPU starts its firmware only
 * after this native display is up, so a display that is not handed over or
 * never comes up keeps the GPU off for that boot too. The PMP values must
 * come from the boot loader, in
 * /chosen/aurora,t6031-pmp; there is no fallback. Its PMP topology is
 * reused from the device tree, as on T8122. The T6031 display power
 * states nest the other way round (the DCP's DISP_FE under DISP_CPU under
 * DISP_SYS), and its PMP power states are in another PMGR block. On every
 * T6031 boot the gate also logs what the boot loader handed over, so that
 * a boot whose handoff is refused still records what was missing.
 *
 * On T6041 (the display coprocessor of the M4 Pro, apple,t6040) aura hands
 * over the DCP that iBoot leaves running. It marks the DCP, the display
 * subsystem and the DCP's piodma child with apple,t6041-handoff and names
 * the display firmware in apple,firmware-compat. There is no PMP to add or
 * complete: the device tree describes it and its own driver starts it. The
 * gate checks the handoff and the running DCP, enables the internal display
 * nodes, and powers up the external display chain in stages once the PMP is
 * bound, even long after the boot (see gate_t6041_run()). This part was a
 * driver of its own, t6041-display-gate.c, by Ryan Murray and František
 * Balázsy.
 *
 * On the M4 Max (J614c and J616c, apple,t6041) the internal display is
 * handed over and enabled as on the M4 Pro. The PMP never runs there: iBoot
 * leaves the external chains powered and the boot loader fills each external
 * display processor's firmware memory. The gate enables a chain once its
 * processor has that memory and the display subsystem is enabled, before any
 * device exists (see gate_t6041_max_run()).
 *
 * On T8132 the firmware-27 handoff supplies the image identity, firmware
 * memory and clocks of each external processor. Enable each complete HDMI
 * or Type-C chain with its scanout mapping. The 26.6.2 firmware-ready
 * handoff keeps its own Type-C route policy.
 */

#define pr_fmt(fmt) fmt

#include <linux/atomic.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/fwnode.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kstrtox.h>
#include <linux/memblock.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_graph.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/of_reserved_mem.h>
#include <linux/printk.h>
#include <linux/slab.h>
#include <linux/sizes.h>
#include <linux/soc/apple/chosen.h>
#include <linux/soc/apple/display.h>
#include <linux/soc/apple/t8132.h>
#include <linux/string.h>
#include <linux/stringify.h>
#include <linux/types.h>
#include <linux/workqueue.h>
#include <video/nomodeset.h>

enum {
	GATE_DCP_DART,
	GATE_DISP0_DART,
	GATE_DCP_MBOX,
	GATE_DCP,
	GATE_DISPLAY,
	GATE_NR_NODES,
};

enum {
	PMP_PS_DISP_SYS,
	PMP_PS_DISP_FE,
	PMP_PS_DISP_CPU,
	PMP_PS_PMP,
	PMP_PS_PMS_SRAM,
	PMP_PS_NR,
};

static const char *const pmp_ps_labels[PMP_PS_NR] __initconst = {
	"disp_sys", "disp_fe", "disp_cpu", "pmp", "pms_sram",
};

#define PMGR_PS_ACTIVE	15

/*
 * Built-in overlays with the PMP, its DART and mailbox, and its report. The
 * T6030 one has no per-Mac values: the gate copies them from the node the
 * boot loader fills from this Mac's ADT. The J516S one carries the values
 * of one J516S, for a boot loader that passes none.
 */
extern const u8 __dtbo_t6030_pmp_begin[];
extern const u8 __dtbo_t6030_pmp_end[];
extern const u8 __dtbo_t6030_j516s_pmp_begin[];
extern const u8 __dtbo_t6030_j516s_pmp_end[];

/* This Mac's PMP values, from the boot loader, or NULL. */
static struct device_node *gate_pmp_values __initdata;

/*
 * The PMP firmware image the T6030 PMP support was brought up with, as the
 * J516S overlay names it. The report driver starts only the image the PMP
 * node names; values from the boot loader must name this one too.
 */
static const char gate_pmp_uuid[] __initconst = "2F4EB4C4-001B-3ACF-A9A0-68D8E42FC3A7";

/*
 * The T6030 PMP image of the 27.2 (26B123) system firmware, as the J516S ADT
 * names it. Its soc-device records are those of the J516S overlay, and the PMP
 * report driver checks the running image against the values the boot loader
 * passes, so the same PMP support takes either image.
 */
static const char gate_t6030_pmp_uuid_27_2[] __initconst = "5D66805B-E4AD-335E-BDC3-26828C682AAC";

/* The T8122 PMP image of the 14.x system firmware. */
static const char gate_t8122_pmp_uuid[] __initconst = "3B18C886-4C70-349B-B1C4-70F35DE2C5CD";

/*
 * The T8122 PMP image of the 27.2 (26B123) system firmware. The PMP report
 * driver checks the running image against the values the boot loader passes
 * and reads the soc-device records from them, so the same PMP support takes
 * either image.
 */
static const char gate_t8122_pmp_uuid_27_2[] __initconst = "C6CCB960-AC83-34A2-9493-C3131BD5AE4B";

/*
 * The T6031 PMP image of the 14.x system firmware, as the J516C ADT names it
 * (iop-pmp-nub, passed on by the boot loader in /chosen/aurora,t6031-pmp). It
 * is not the T6030 image.
 */
static const char gate_t6031_pmp_uuid[] __initconst = "07FF4C5B-CB2E-3DE6-95FF-3B107D19B7AB";

/*
 * The T6031 PMP image of the 27.2 (26B123) system firmware, as the J516C ADT
 * names it (iop-pmp0-nub). Its PTD map keeps SOC-DEV-PS-REQ (0x200), PS-ACK
 * (0x208) and PMP-STATUS (0x1) at the 14.7 offsets and its 35 soc-device
 * records stay in ID order (DISPINT at 0x10, ANS at 0x21), so the same PMP
 * support takes either image.
 */
static const char gate_t6031_pmp_uuid_27_2[] __initconst = "5135AF78-00F4-3217-9DA3-B33A2B9CCA70";

/* One SoC's internal display handoff, as the gate checks and completes it */
struct gate_soc {
	const char *machine;		/* root compatible */
	const char *prefix;		/* log prefix */
	const char *name;
	const char *dcp_compat;
	const char *display_compat;
	const char *marker;		/* set to <1> by the boot loader */
	const char *pwrstate_compat;	/* the PMGR power states */
	const char *dcp_full_name;	/* the DCP node the PMP overlay expects, under /soc */
	const char *pmp_values;		/* /chosen key: this Mac's PMP values */
	const char *pmp_uuid;		/* the PMP image the PMP support is written for */
	const char *pmp_uuid_alt;	/* another PMP image it takes, or NULL */
	const char *report_compat;	/* the PMP report the overlay adds, or the reused one */
	const char *disp_entry;		/* its display request entry, which the DCP waits for */
	const u8 *pmp_dtbo, *pmp_dtbo_end;	/* NULL: no PMP description built in */
	/*
	 * Set: the device tree describes the PMP (pmp_compat), its DART, its
	 * mailbox and its report, and the gate completes those nodes instead of
	 * adding an overlay. ans_entry is the storage request the PMP must see
	 * when it starts; dispext_entry the external display request.
	 */
	bool reuse_pmp;
	const char *pmp_compat;
	const char *ans_entry;
	const char *dispext_entry;
	bool records;			/* PTD bits are soc-device records (T8122) */
	const char *fallback_board;	/* gets the fallback overlay without boot loader values */
	const u8 *fallback_dtbo, *fallback_dtbo_end;
	/* The DCP's power state and its parents, nearest first, as PMP_PS_*. */
	u8 ps_chain[3];
	bool pmp_ps_any_pmgr;		/* PMP and PMS_SRAM are not beside the DCP's power state */
	bool describe;			/* log the boot loader's handoff on every boot */
	const char *fw_uuids;		/* /chosen key of the strings naming each firmware image */
	bool quiet_without_nodes;	/* no display nodes in the device tree is normal */
	bool dcpext;			/* the external display processors and their DARTs */
	/*
	 * Set: this handoff has its own sequence instead of gate_run() (T6041:
	 * the DCP is adopted running, and the PMP is the device tree's own).
	 */
	void (*run)(void);
};

static const struct gate_soc gate_t6030 __initconst = {
	.machine = "apple,t6030",
	.prefix = "apple-t6030-display: ",
	.name = "T6030",
	.dcp_compat = "apple,t6030-dcp",
	.display_compat = "apple,t6030-display-subsystem",
	.marker = "apple,t6030-handoff",
	.pwrstate_compat = "apple,t6030-pmgr-pwrstate",
	.dcp_full_name = "dcp@28ec00000",
	.pmp_values = "t6030-pmp",
	.pmp_uuid = gate_pmp_uuid,
	.pmp_uuid_alt = gate_t6030_pmp_uuid_27_2,
	.report_compat = "apple,t6030-pmp-v2-report",
	.disp_entry = "report@7",
	.pmp_dtbo = __dtbo_t6030_pmp_begin,
	.pmp_dtbo_end = __dtbo_t6030_pmp_end,
	.fallback_board = "apple,j516s",
	.fallback_dtbo = __dtbo_t6030_j516s_pmp_begin,
	.fallback_dtbo_end = __dtbo_t6030_j516s_pmp_end,
	.ps_chain = { PMP_PS_DISP_CPU, PMP_PS_DISP_FE, PMP_PS_DISP_SYS },
	.dcpext = true,
};

/*
 * T8122 (M3 MacBook Air): the same handoff and power states. The PMP and its
 * report are the device tree's own. The PMP values must come from the boot
 * loader: there is no built-in fallback.
 */
static const struct gate_soc gate_t8122 __initconst = {
	.machine = "apple,t8122",
	.prefix = "apple-t8122-display: ",
	.name = "T8122",
	.dcp_compat = "apple,t8122-dcp",
	.display_compat = "apple,t8122-display-subsystem",
	.marker = "apple,t8122-handoff",
	.pwrstate_compat = "apple,t8122-pmgr-pwrstate",
	.dcp_full_name = "dcp@28ec00000",
	.pmp_values = "t8122-pmp",
	.pmp_uuid = gate_t8122_pmp_uuid,
	.pmp_uuid_alt = gate_t8122_pmp_uuid_27_2,
	.report_compat = "apple,t8122-pmp-v2-report",
	.disp_entry = "report@7",
	.reuse_pmp = true,
	.pmp_compat = "apple,t8122-pmp-v2",
	.ans_entry = "report@11",
	.dispext_entry = "report@8",
	.records = true,
	.ps_chain = { PMP_PS_DISP_CPU, PMP_PS_DISP_FE, PMP_PS_DISP_SYS },
	.quiet_without_nodes = true,
};

/*
 * T6031 (M3 Max): the T6030 handoff at the T6031 addresses, on every board
 * whose boot loader marks it, with no command-line switch. The PMP values
 * must come from the boot
 * loader: there is no built-in fallback. The PMP image is T6031's own
 * (14.x or 27.2); any other, the T6030 image included, is refused. The report driver checks
 * the image's SRAM layout before it starts the PMP. The internal display's
 * PMP request is bit 0x10.
 */
static const struct gate_soc gate_t6031 __initconst = {
	.machine = "apple,t6031",
	.prefix = "apple-t6031-display: ",
	.name = "T6031",
	.dcp_compat = "apple,t6031-dcp",
	.display_compat = "apple,t6031-display-subsystem",
	.marker = "apple,t6031-handoff",
	.pwrstate_compat = "apple,t6031-pmgr-pwrstate",
	.dcp_full_name = "dcp@386c00000",
	.pmp_values = "t6031-pmp",
	.pmp_uuid = gate_t6031_pmp_uuid,
	.pmp_uuid_alt = gate_t6031_pmp_uuid_27_2,
	.report_compat = "apple,t6031-pmp-v2-report",
	.disp_entry = "report@10",
	.reuse_pmp = true,
	.pmp_compat = "apple,t6031-pmp-v2",
	.ans_entry = "report@21",
	.dispext_entry = "report@11",
	.ps_chain = { PMP_PS_DISP_FE, PMP_PS_DISP_CPU, PMP_PS_DISP_SYS },
	.pmp_ps_any_pmgr = true,
	.describe = true,
	.fw_uuids = "t6031-fw-uuids",
};

/*
 * T6034 uses the T6031 power states and the 14.x PMP image. Both panel sizes
 * use the T6034 handoff. There is no external display or 27.2 admission here.
 */
static const struct gate_soc gate_t6034 __initconst = {
	.machine = "apple,t6034",
	.prefix = "apple-t6034-display: ",
	.name = "T6034",
	.dcp_compat = "apple,t6034-dcp",
	.display_compat = "apple,t6034-display-subsystem",
	.marker = "apple,t6034-handoff",
	.pwrstate_compat = "apple,t6031-pmgr-pwrstate",
	.dcp_full_name = "dcp@386c00000",
	.pmp_values = "t6034-pmp",
	.pmp_uuid = gate_t6031_pmp_uuid,
	.report_compat = "apple,t6034-pmp-v2-report",
	.disp_entry = "report@10",
	.reuse_pmp = true,
	.pmp_compat = "apple,t6034-pmp-v2",
	.ans_entry = "report@21",
	.ps_chain = { PMP_PS_DISP_FE, PMP_PS_DISP_CPU, PMP_PS_DISP_SYS },
	.pmp_ps_any_pmgr = true,
	.describe = true,
	.fw_uuids = "t6034-fw-uuids",
};

static void __init gate_t6041_run(void);

/*
 * T6041 (M4 Pro): the DCP is adopted running; no PMP is added or completed.
 */
static const struct gate_soc gate_t6041 __initconst = {
	.machine = "apple,t6040",
	.prefix = "apple-t6041-display: ",
	.name = "T6041",
	.dcp_compat = "apple,t6041-dcp",
	.display_compat = "apple,display-subsystem",
	.marker = "apple,t6041-handoff",
	.run = gate_t6041_run,
};

static void __init gate_t6041_max_run(void);

/*
 * T6041 (M4 Max): the M4 Pro's internal display handoff; no PMP, so the
 * external chains follow the boot loader's firmware memory.
 */
static const struct gate_soc gate_t6041_max __initconst = {
	.machine = "apple,t6041",
	.prefix = "apple-t6041-display: ",
	.name = "T6041",
	.dcp_compat = "apple,t6041-dcp",
	.display_compat = "apple,display-subsystem",
	.marker = "apple,t6041-handoff",
	.run = gate_t6041_max_run,
};

static void __init gate_t8132_run(void);

/*
 * T8132 external display gate (both the legacy 26.6.2/Air path after
 * gate_j713_dcpext_routes() and off-firmware-path 27.2 boots): enable
 * admitted fixed-DP and Type-C external display chains on the pinned 27.2
 * image, or retire the display subsystem on panel-less boots with no
 * admitted pipe.
 */
static const struct gate_soc gate_t8132 __initconst = {
	.machine = "apple,t8132",
	.prefix = "apple-t8132-display: ",
	.name = "T8132",
	.dcp_compat = "apple,t8132-dcp",
	.display_compat = "apple,t8132-display-subsystem",
	.run = gate_t8132_run,
};

static const struct gate_soc *const gate_socs[] __initconst = {
	&gate_t6030,
	&gate_t8122,
	&gate_t6031,
	&gate_t6034,
	&gate_t6041,
	&gate_t6041_max,
	&gate_t8132,
};

/* The SoC this boot runs on, if the gate serves it. */
static const struct gate_soc *gate_soc __initdata;

#define gate_info(fmt, ...) pr_info("%s" fmt, gate_soc->prefix, ##__VA_ARGS__)
#define gate_warn(fmt, ...) pr_warn("%s" fmt, gate_soc->prefix, ##__VA_ARGS__)
#define gate_err(fmt, ...) pr_err("%s" fmt, gate_soc->prefix, ##__VA_ARGS__)

/* The boot loader's values the gate copies onto the PMP node. */
static bool __init gate_pmp_value_wanted(const struct property *prop)
{
	if (!strcmp(prop->name, "apple,board-id") ||
	    !strcmp(prop->name, "apple,dram-vendor-id") ||
	    !strcmp(prop->name, "apple,dram-capacity"))
		return prop->length == sizeof(u32);
	return strstarts(prop->name, "apple,tunable-");
}

/* Kept after a successful apply: the live tree now holds its properties. */
static struct of_changeset gate_cs;
static struct of_changeset gate_pmp_cs;
/* The PMP overlay, once applied; only the KUnit test removes it again. */
static int gate_pmp_ovcs __initdata;
/* gate_pmp_cs completed the device tree's own PMP; only the KUnit test reverts it. */
static bool gate_pmp_reused __initdata;

/* The device tree's own PMP topology, found by gate_reuse_resolve(). */
struct gate_reuse {
	struct device_node *report, *pmp, *dart, *mbox, *disp, *ans;
};

static struct gate_reuse gate_reuse __initdata;

static void __init gate_reuse_put(void)
{
	of_node_put(gate_reuse.ans);
	of_node_put(gate_reuse.disp);
	of_node_put(gate_reuse.mbox);
	of_node_put(gate_reuse.dart);
	of_node_put(gate_reuse.pmp);
	of_node_put(gate_reuse.report);
	memset(&gate_reuse, 0, sizeof(gate_reuse));
}

/* Returns the only node compatible with @compat, or NULL if there are none or several. */
static struct device_node *__init gate_find_one(const char *compat)
{
	struct device_node *np, *found = NULL;

	for_each_compatible_node(np, NULL, compat) {
		if (found) {
			of_node_put(np);
			of_node_put(found);
			return NULL;
		}
		found = of_node_get(np);
	}

	return found;
}

static bool __init gate_marked(const struct device_node *np)
{
	u32 val;

	return !of_property_read_u32(np, gate_soc->marker, &val) && val == 1;
}

static bool __init gate_disabled(const struct device_node *np)
{
	const char *status;

	return !of_property_read_string(np, "status", &status) &&
	       !strcmp(status, "disabled");
}

/*
 * Returns the node named by the single entry of @list in @np, if that entry
 * has @nargs cells (the first equal to @arg0) and the node is compatible
 * with @compat. Returns NULL otherwise.
 */
static struct device_node *__init gate_target(const struct device_node *np,
					      const char *list,
					      const char *cells_name,
					      int nargs, u32 arg0,
					      const char *compat)
{
	struct of_phandle_args args;

	if (of_count_phandle_with_args(np, list, cells_name) != 1)
		return NULL;
	if (of_parse_phandle_with_args(np, list, cells_name, 0, &args))
		return NULL;

	if (args.args_count != nargs || (nargs && args.args[0] != arg0) ||
	    !of_device_is_compatible(args.np, compat)) {
		of_node_put(args.np);
		return NULL;
	}

	return args.np;
}

static int __init gate_resolve(struct device_node **np)
{
	int i;

	struct device_node *any;

	if (gate_soc->quiet_without_nodes) {
		any = of_find_compatible_node(NULL, NULL, gate_soc->dcp_compat);
		if (!any)
			return -ENODEV;
		of_node_put(any);
	}

	np[GATE_DCP] = gate_find_one(gate_soc->dcp_compat);
	if (!np[GATE_DCP]) {
		gate_warn("not enabling: need exactly one %s node\n", gate_soc->dcp_compat);
		return -ENODEV;
	}

	np[GATE_DISPLAY] = gate_find_one(gate_soc->display_compat);
	if (!np[GATE_DISPLAY]) {
		gate_warn("not enabling: need exactly one %s node\n", gate_soc->display_compat);
		return -ENODEV;
	}

	if (!gate_marked(np[GATE_DCP]) || !gate_marked(np[GATE_DISPLAY])) {
		gate_warn("not enabling: the boot loader did not set %s\n", gate_soc->marker);
		return -EPERM;
	}

	np[GATE_DCP_DART] = gate_target(np[GATE_DCP], "iommus", "#iommu-cells",
					1, 5, "apple,t8110-dart");
	if (!np[GATE_DCP_DART]) {
		gate_warn("not enabling: %pOF iommus is not one apple,t8110-dart stream 5\n",
			np[GATE_DCP]);
		return -EINVAL;
	}

	np[GATE_DISP0_DART] = gate_target(np[GATE_DISPLAY], "iommus",
					  "#iommu-cells", 1, 0,
					  "apple,t8110-dart");
	if (!np[GATE_DISP0_DART]) {
		gate_warn("not enabling: %pOF iommus is not one apple,t8110-dart stream 0\n",
			np[GATE_DISPLAY]);
		return -EINVAL;
	}

	np[GATE_DCP_MBOX] = gate_target(np[GATE_DCP], "mboxes", "#mbox-cells",
					0, 0, "apple,asc-mailbox-v4");
	if (!np[GATE_DCP_MBOX]) {
		gate_warn("not enabling: %pOF mboxes is not one apple,asc-mailbox-v4\n",
			np[GATE_DCP]);
		return -EINVAL;
	}

	if (np[GATE_DCP_DART] == np[GATE_DISP0_DART]) {
		gate_warn("not enabling: the DCP and the display subsystem share %pOF\n",
			np[GATE_DCP_DART]);
		return -EINVAL;
	}

	for (i = 0; i < GATE_NR_NODES; i++) {
		if (!gate_disabled(np[i])) {
			gate_warn("not enabling: %pOF is not disabled\n", np[i]);
			return -EBUSY;
		}
	}

	return 0;
}

static int __init gate_apply(struct device_node **np)
{
	int i, ret = 0;

	of_changeset_init(&gate_cs);

	for (i = 0; i < GATE_NR_NODES; i++) {
		ret = of_changeset_update_prop_string(&gate_cs, np[i], "status",
						      "okay");
		if (ret)
			break;
	}
	if (!ret)
		ret = of_changeset_apply(&gate_cs);

	if (ret) {
		of_changeset_destroy(&gate_cs);
		gate_err("not enabling: changeset failed: %d\n", ret);
		return ret;
	}

	gate_info("enabled %pOF, %pOF, %pOF, %pOF and %pOF\n",
		np[GATE_DCP_DART], np[GATE_DISP0_DART], np[GATE_DCP_MBOX],
		np[GATE_DCP], np[GATE_DISPLAY]);

	return 0;
}

/* Disables the display nodes again when the PMP could not be added. */
static void __init gate_revert(void)
{
	int ret = of_changeset_revert(&gate_cs);

	if (ret) {
		gate_err("could not disable the display nodes again: %d\n", ret);
		return;
	}
	of_changeset_destroy(&gate_cs);
	gate_info("display nodes disabled again, display stays on the boot framebuffer\n");
}

/* The single power domain of @np, if it is one of the SoC's power states. */
static struct device_node *__init gate_ps_parent(struct device_node *np)
{
	return gate_target(np, "power-domains", "#power-domain-cells", 0, 0,
			   gate_soc->pwrstate_compat);
}

static bool __init gate_ps_is(const struct device_node *np, const char *label)
{
	const char *name;

	return np && of_device_is_compatible(np, gate_soc->pwrstate_compat) &&
	       !of_property_read_string(np, "label", &name) && !strcmp(name, label);
}

/* The only power state below @pmgr labelled @label. */
static struct device_node *__init gate_ps_child(struct device_node *pmgr, const char *label)
{
	struct device_node *child, *found = NULL;

	for_each_child_of_node(pmgr, child) {
		if (!gate_ps_is(child, label))
			continue;
		if (found) {
			of_node_put(child);
			of_node_put(found);
			return NULL;
		}
		found = of_node_get(child);
	}

	return found;
}

/* The only power state of this SoC labelled @label, in any PMGR block. */
static struct device_node *__init gate_ps_unique(const char *label)
{
	struct device_node *np, *found = NULL;

	for_each_compatible_node(np, NULL, gate_soc->pwrstate_compat) {
		if (!gate_ps_is(np, label))
			continue;
		if (found) {
			of_node_put(np);
			of_node_put(found);
			return NULL;
		}
		found = of_node_get(np);
	}

	return found;
}

/* The available report entry of @report named @full_name. */
static struct device_node *__init gate_report_entry(struct device_node *report,
						    const char *full_name)
{
	struct device_node *child;

	for_each_available_child_of_node(report, child) {
		if (!strcmp(of_node_full_name(child), full_name) &&
		    of_device_is_compatible(child, "apple,t6000-pmp-v2-report-entry"))
			return child;
	}
	return NULL;
}

/* Match a PMP report entry regardless of status (for disabled dispext entries). */
static struct device_node *__init gate_report_entry_any(struct device_node *report,
							const char *full_name)
{
	struct device_node *child;

	for_each_child_of_node(report, child) {
		if (!strcmp(of_node_full_name(child), full_name) &&
		    of_device_is_compatible(child, "apple,t6000-pmp-v2-report-entry"))
			return child;
	}
	return NULL;
}

/*
 * The PMP topology a device tree describes itself (T8122, T6031): the report,
 * linked to its PMP by apple,pmp; the PMP, disabled and with no values yet,
 * with one DART stream and one ASC mailbox; the display request entry, always
 * on and the DCP's apple,pmp-report; and the storage request entry. Nothing
 * here is changed. The report driver starts the PMP, and enables it, once the
 * display driver asks; the DART and the mailbox are left as described.
 */
static int __init gate_reuse_resolve(struct device_node **np)
{
	struct gate_reuse *r = &gate_reuse;
	struct device_node *other, *link;
	bool single;

	r->report = gate_find_one(gate_soc->report_compat);
	if (!r->report || !of_device_is_available(r->report)) {
		gate_warn("PMP not added: need exactly one available %s node\n",
			  gate_soc->report_compat);
		return -ENODEV;
	}
	r->pmp = of_parse_phandle(r->report, "apple,pmp", 0);
	other = gate_find_one(gate_soc->pmp_compat);
	single = r->pmp && r->pmp == other;
	of_node_put(other);
	if (!single || !of_device_is_compatible(r->pmp, "apple,t6000-pmp-v2") ||
	    !gate_disabled(r->pmp) || !r->pmp->phandle) {
		gate_warn("PMP not added: %pOF apple,pmp is not the only %s node, disabled\n",
			  r->report, gate_soc->pmp_compat);
		return -ENODEV;
	}
	if (of_property_present(r->pmp, "apple,board-id") ||
	    of_property_present(r->pmp, "apple,dram-vendor-id") ||
	    of_property_present(r->pmp, "apple,tunable-uuid")) {
		gate_warn("PMP not added: %pOF already has PMP values\n", r->pmp);
		return -EEXIST;
	}
	r->dart = gate_target(r->pmp, "iommus", "#iommu-cells", 1, 0, "apple,t8110-dart");
	r->mbox = gate_target(r->pmp, "mboxes", "#mbox-cells", 0, 0, "apple,asc-mailbox-v4");
	if (!r->dart || !r->mbox) {
		gate_warn("PMP not added: %pOF is not on one apple,t8110-dart stream 0 and one apple,asc-mailbox-v4\n",
			  r->pmp);
		return -EINVAL;
	}

	r->disp = gate_report_entry(r->report, gate_soc->disp_entry);
	if (!r->disp || !r->disp->phandle ||
	    !of_property_read_bool(r->disp, "apple,always-on") ||
	    of_property_read_bool(r->disp, "apple,no-ack")) {
		gate_warn("PMP not added: %pOF has no acknowledged always-on display request %s\n",
			  r->report, gate_soc->disp_entry);
		return -ENODEV;
	}
	link = of_parse_phandle(np[GATE_DCP], "apple,pmp-report", 0);
	of_node_put(link);
	if (link != r->disp) {
		gate_warn("PMP not added: %pOF apple,pmp-report is not %pOF\n",
			  np[GATE_DCP], r->disp);
		return -EINVAL;
	}
	r->ans = gate_report_entry(r->report, gate_soc->ans_entry);
	if (!r->ans) {
		gate_warn("PMP not added: %pOF has no storage request %s\n",
			  r->report, gate_soc->ans_entry);
		return -ENODEV;
	}
	return 0;
}

/*
 * The display domains are the DCP's power domain and its parents, in the
 * SoC's order; the PMP and PMS_SRAM domains are found by label beside them,
 * or anywhere on a SoC that has them in another PMGR block.
 */
static int __init gate_pmp_resolve(struct device_node **np, struct device_node **ps,
				   struct device_node **aic)
{
	const u8 *chain = gate_soc->ps_chain;
	struct device_node *pmgr, *other;
	int i;

	if (!gate_soc->reuse_pmp && !gate_soc->pmp_dtbo) {
		gate_warn("PMP not added: no %s PMP description is built in\n", gate_soc->name);
		return -ENODEV;
	}

	gate_pmp_values = aurora_chosen_find_node(gate_soc->pmp_values);
	if (gate_pmp_values) {
		const char *uuid = NULL;
		u32 v;

		if (of_property_read_u32(gate_pmp_values, "apple,board-id", &v) ||
		    of_property_read_u32(gate_pmp_values, "apple,dram-vendor-id", &v) ||
		    of_property_read_string(gate_pmp_values, "apple,tunable-uuid", &uuid)) {
			gate_warn("PMP not added: %pOF is incomplete\n", gate_pmp_values);
			of_node_put(gate_pmp_values);
			gate_pmp_values = NULL;
			return -EINVAL;
		}
		if (strcmp(uuid, gate_soc->pmp_uuid) &&
		    (!gate_soc->pmp_uuid_alt || strcmp(uuid, gate_soc->pmp_uuid_alt))) {
			gate_warn("PMP not added: this Mac's PMP firmware image is %s, not %s%s%s\n",
				uuid, gate_soc->pmp_uuid,
				gate_soc->pmp_uuid_alt ? " or " : "",
				gate_soc->pmp_uuid_alt ?: "");
			of_node_put(gate_pmp_values);
			gate_pmp_values = NULL;
			return -EINVAL;
		}
	}
	if (!gate_pmp_values && (!gate_soc->fallback_board ||
				 !of_machine_is_compatible(gate_soc->fallback_board))) {
		gate_warn("PMP not added: the boot loader passed no PMP values for this Mac\n");
		return -ENODEV;
	}

	if (gate_soc->reuse_pmp) {
		int ret = gate_reuse_resolve(np);

		if (ret)
			return ret;
	} else {
		other = of_find_compatible_node(NULL, NULL, "apple,t6000-pmp-v2");
		if (!other)
			other = of_find_compatible_node(NULL, NULL, gate_soc->report_compat);
		if (other) {
			gate_warn("PMP not added: %pOF already exists\n", other);
			of_node_put(other);
			return -EEXIST;
		}

		/* The overlay's DCP fragment names this path. */
		if (strcmp(of_node_full_name(np[GATE_DCP]), gate_soc->dcp_full_name) ||
		    !of_node_name_eq(np[GATE_DCP]->parent, "soc") ||
		    !of_node_is_root(np[GATE_DCP]->parent->parent)) {
			gate_warn("PMP not added: the DCP is %pOF, not /soc/%s\n",
				  np[GATE_DCP], gate_soc->dcp_full_name);
			return -EINVAL;
		}
	}

	ps[chain[0]] = gate_ps_parent(np[GATE_DCP]);
	if (ps[chain[0]])
		ps[chain[1]] = gate_ps_parent(ps[chain[0]]);
	if (ps[chain[1]])
		ps[chain[2]] = gate_ps_parent(ps[chain[1]]);
	if (gate_soc->pmp_ps_any_pmgr) {
		ps[PMP_PS_PMP] = gate_ps_unique("pmp");
		ps[PMP_PS_PMS_SRAM] = gate_ps_unique("pms_sram");
	} else {
		pmgr = of_get_parent(ps[PMP_PS_DISP_CPU]);
		if (pmgr) {
			ps[PMP_PS_PMP] = gate_ps_child(pmgr, "pmp");
			ps[PMP_PS_PMS_SRAM] = gate_ps_child(pmgr, "pms_sram");
			of_node_put(pmgr);
		}
	}
	for (i = 0; i < PMP_PS_NR; i++) {
		if (!gate_ps_is(ps[i], pmp_ps_labels[i])) {
			gate_warn("PMP not added: no %s power state where expected\n",
				pmp_ps_labels[i]);
			return -ENODEV;
		}
	}
	for (i = PMP_PS_DISP_SYS; i <= PMP_PS_DISP_CPU; i++) {
		if (!of_property_read_bool(ps[i], "apple,inherited-on")) {
			gate_warn("PMP not added: %pOF is not apple,inherited-on\n", ps[i]);
			return -EINVAL;
		}
	}

	/* Only the overlay's nodes need it: the reused ones have their own. */
	if (gate_soc->reuse_pmp)
		return 0;
	*aic = of_parse_phandle(np[GATE_DCP_MBOX], "interrupt-parent", 0);
	if (!*aic || !of_property_read_bool(*aic, "interrupt-controller")) {
		gate_warn("PMP not added: %pOF has no interrupt parent\n", np[GATE_DCP_MBOX]);
		return -EINVAL;
	}

	return 0;
}

/* Sets the u32 property @name of @np, adding it if it is missing. */
static int __init gate_set_u32(struct of_changeset *cs, struct device_node *np,
			       const char *name, u32 val)
{
	struct property *prop;
	__be32 *value;

	/* Kept for good: the live tree refers to it once applied. */
	prop = kzalloc_obj(*prop);
	value = kmalloc_obj(*value);
	if (!prop || !value) {
		kfree(prop);
		kfree(value);
		return -ENOMEM;
	}
	*value = cpu_to_be32(val);
	prop->name = (char *)name;
	prop->length = sizeof(*value);
	prop->value = value;

	return of_changeset_update_property(cs, np, prop);
}

/*
 * Adds the boot loader's PMP values (gate_pmp_value_wanted()) to @pmp, which
 * the T6030 overlay leaves without them. Returns the number added.
 */
static int __init gate_pmp_copy_values(struct of_changeset *cs, struct device_node *pmp)
{
	struct property *src, *prop;
	int n = 0, ret;

	for_each_property_of_node(gate_pmp_values, src) {
		if (!gate_pmp_value_wanted(src))
			continue;
		/* Kept for good: the live tree refers to it once applied. */
		prop = kzalloc_obj(*prop);
		if (!prop)
			return -ENOMEM;
		prop->name = kstrdup(src->name, GFP_KERNEL);
		prop->value = kmemdup(src->value, src->length, GFP_KERNEL);
		prop->length = src->length;
		if (!prop->name || (src->length && !prop->value)) {
			kfree(prop->name);
			kfree(prop->value);
			kfree(prop);
			return -ENOMEM;
		}
		ret = of_changeset_add_property(cs, pmp, prop);
		if (ret) {
			kfree(prop->name);
			kfree(prop->value);
			kfree(prop);
			return ret;
		}
		n++;
	}
	return n;
}

static int __init gate_gpu_pmp_link(struct of_changeset *cs, struct device_node *pmp)
{
	struct device_node *gpu, *linked;
	bool t6030 = IS_ENABLED(CONFIG_APPLE_T6030_GPU_PMP_LINK) && gate_soc == &gate_t6030;
	int ret = 0;

	if (gate_soc != &gate_t8122 && !t6030)
		return 0;
	gpu = t6030 ? gate_find_one("apple,agx-t6030") :
		of_find_compatible_node(NULL, NULL, "apple,agx-t8122");
	if (!gpu || !of_device_is_available(gpu))
		goto out;
	/* Do not replace a malformed or unresolved pre-existing GPU supplier. */
	if (t6030 && of_property_present(gpu, "apple,pmp") &&
	    of_property_count_u32_elems(gpu, "apple,pmp") != 1) {
		ret = -EINVAL;
		goto out;
	}
	linked = of_parse_phandle(gpu, "apple,pmp", 0);
	if (!pmp || !pmp->phandle || (linked && linked != pmp) ||
	    (t6030 && of_property_present(gpu, "apple,pmp") && !linked))
		ret = -EINVAL;
	else if (!linked)
		ret = of_changeset_add_prop_u32(cs, gpu, "apple,pmp", pmp->phandle);

	/*
	 * The G16 boot handoff removes the PMP link and forces GFX on for
	 * cold start. When this changeset supplies the link, let PMGR
	 * follow the running firmware's idle requests. Keep the policy of
	 * a tree that already provided its own GPU supplier.
	 */
	if (!ret && !linked && of_property_present(gpu, "apple,g16-handoff-version")) {
		struct device_node *domain = of_parse_phandle(gpu, "power-domains", 0);
		struct property *hold = of_find_property(domain, "apple,no-auto-pm", NULL);

		if (hold)
			ret = of_changeset_remove_property(cs, domain, hold);
		of_node_put(domain);
	}
	of_node_put(linked);
out:
	of_node_put(gpu);
	return ret;
}

/*
 * A GPU linked to its PMP request runs GFX under automatic power, as macOS runs it (J516s: GFX
 * 0x1f0003ff). The boot loader's 27.2 handoff marks the domain apple,no-auto-pm for a GPU it
 * finds unlinked (the link is made here, after it); drop that mark with the link, before
 * the PMGR driver probes the domain, so that it arms automatic power as for any other.
 */
static int __init gate_gpu_auto_pm(struct of_changeset *cs, struct device_node *gpu)
{
	struct device_node *domain = of_parse_phandle(gpu, "power-domains", 0);
	struct property *prop = domain ? of_find_property(domain, "apple,no-auto-pm", NULL) : NULL;
	struct of_changeset_entry *ce;
	int ret = 0;

	/* gate_gpu_pmp_link() may have dropped it with the link: a second removal would fail. */
	list_for_each_entry(ce, &cs->entries, node)
		if (ce->action == OF_RECONFIG_REMOVE_PROPERTY && ce->prop == prop)
			prop = NULL;
	if (prop)
		ret = of_changeset_remove_property(cs, domain, prop);
	of_node_put(domain);
	return ret;
}

/*
 * Wire T6030 CPU clusters to the PMP fast die-temperature effort report
 * (lane 0 for EACC, lane 1 for PACC/ANE per fast-die-ctrl-ce-map) when
 * CONFIG_APPLE_T6030_GPU_PMP_LINK opts the PMP into starting at probe.
 */
static int __init gate_cpufreq_fast_die(struct of_changeset *cs, struct device_node *report)
{
	struct device_node *np;
	int ret = 0;

	if (!IS_ENABLED(CONFIG_APPLE_T6030_GPU_PMP_LINK) || gate_soc != &gate_t6030 ||
	    !report || !report->phandle)
		return 0;

	for_each_compatible_node(np, NULL, "apple,t6030-cluster-cpufreq") {
		u64 addr;
		u32 spec[2];

		if (!of_device_is_available(np) ||
		    of_property_present(np, "apple,fast-die-effort"))
			continue;
		if (of_property_read_reg(np, 0, &addr, NULL))
			continue;

		if (addr == 0x210e20000ULL)
			spec[1] = 0;
		else if (addr == 0x211e20000ULL)
			spec[1] = 1;
		else
			continue;

		spec[0] = report->phandle;
		ret = of_changeset_add_prop_u32_array(cs, np, "apple,fast-die-effort",
						      spec, ARRAY_SIZE(spec));
		if (ret) {
			of_node_put(np);
			break;
		}
	}
	return ret;
}

/*
 * The T6030 GPU's own PMP request (AGX, report@4), for a GPU linked to the PMP above: the GPU
 * driver holds it while its firmware runs and withdraws it before GFX goes off, as macOS does.
 */
static int __init gate_gpu_agx_entry(struct of_changeset *cs, struct device_node *report)
{
	struct device_node *gpu, *child, *agx = NULL;
	int ret = 0;
	u32 id;

	if (!IS_ENABLED(CONFIG_APPLE_T6030_GPU_PMP_LINK) || gate_soc != &gate_t6030 || !report)
		return 0;
	for_each_child_of_node(report, child) {
		if (of_node_name_eq(child, "report") && !of_property_read_u32(child, "reg", &id) &&
		    id == 4) {
			agx = child;
			break;
		}
	}
	gpu = gate_find_one("apple,agx-t6030");
	if (gpu && of_device_is_available(gpu) && agx && agx->phandle &&
	    !of_property_present(gpu, "apple,pmp-report-entry")) {
		ret = of_changeset_add_prop_u32(cs, gpu, "apple,pmp-report-entry", agx->phandle);
		if (!ret)
			ret = gate_gpu_auto_pm(cs, gpu);
	}
	of_node_put(agx);
	of_node_put(gpu);
	return ret;
}

/* Sets @name on @np to a copy of @len bytes at @value, kept for good once applied. */
static int __init gate_set_bytes(struct of_changeset *cs, struct device_node *np,
				 const char *name, const void *value, int len)
{
	struct property *prop = kzalloc_obj(*prop);
	void *copy = kmemdup(value, len, GFP_KERNEL);

	if (!prop || !copy) {
		kfree(prop);
		kfree(copy);
		return -ENOMEM;
	}
	prop->name = (char *)name;
	prop->length = len;
	prop->value = copy;
	return of_changeset_update_property(cs, np, prop);
}

/*
 * The T6030 engines with a PMP request of their own in the overlay: the
 * request's report entry (reg, the engine's soc-device record) and, for an
 * engine whose driver finds the request by name while its power domains are
 * unnamed, how many domains it has and the names to give them, "perf" last.
 * The JPEG and AVD drivers look up "core" and "perf"; the ANE's H16 backend
 * takes a sixth domain only when it is named "perf" (ane_h16_acquire()), with
 * its own five named as T6041's are.
 */
struct gate_t6030_engine {
	const char *compat;
	u32 entry;
	int unnamed;
	const char *names;
	int names_len;
};

static const char gate_ane_names[] __initconst = "sys\0cpu\0mpm\0td\0base\0perf";
static const char gate_core_perf[] __initconst = "core\0perf";

static const struct gate_t6030_engine gate_t6030_engines[] __initconst = {
	{ "apple,t6030-ane", 0x5, 5, gate_ane_names, sizeof(gate_ane_names) },
	{ "apple,t6030-isp", 0x6 },
	{ "apple,t6030-ave", 0xa },
	{ "apple,t6030-avd", 0xb, 1, gate_core_perf, sizeof(gate_core_perf) },
	{ "apple,t6030-scaler", 0xc },
	{ "apple,t6030-jpeg", 0xd, 1, gate_core_perf, sizeof(gate_core_perf) },
};

/*
 * Adds the PMP request @entry after @np's own power domains, named "perf" when
 * the domains are named, so the engine's driver makes the request while the
 * engine runs. An engine whose domains are not all single-cell, that lists
 * the request already, or whose driver needs names it can't be given (an
 * unexpected count of unnamed domains) is left as it is.
 */
static int __init gate_t6030_engine_link(struct of_changeset *cs, struct device_node *np,
					 const struct gate_t6030_engine *e, phandle entry)
{
	const char *names;
	const __be32 *pd;
	int len, nlen, n, i, ret;
	__be32 *pds;
	char *nv;

	if (!of_device_is_available(np))
		return 0;
	pd = of_get_property(np, "power-domains", &len);
	n = of_count_phandle_with_args(np, "power-domains", "#power-domain-cells");
	if (!pd || n < 1 || len != n * (int)sizeof(*pd))
		return 0;
	for (i = 0; i < n; i++)
		if (be32_to_cpup(pd + i) == entry)
			return 0;
	names = of_get_property(np, "power-domain-names", &nlen);
	if (names && of_property_count_strings(np, "power-domain-names") != n)
		return 0;
	if (!names && e->names && n != e->unnamed)
		return 0;

	pds = kmalloc_array(n + 1, sizeof(*pds), GFP_KERNEL);
	if (!pds)
		return -ENOMEM;
	memcpy(pds, pd, len);
	pds[n] = cpu_to_be32(entry);
	ret = gate_set_bytes(cs, np, "power-domains", pds, len + sizeof(*pds));
	kfree(pds);
	if (ret)
		return ret;

	if (names) {
		nv = kmalloc(nlen + sizeof("perf"), GFP_KERNEL);
		if (!nv)
			return -ENOMEM;
		memcpy(nv, names, nlen);
		memcpy(nv + nlen, "perf", sizeof("perf"));
		ret = gate_set_bytes(cs, np, "power-domain-names", nv, nlen + sizeof("perf"));
		kfree(nv);
	} else if (e->names) {
		ret = gate_set_bytes(cs, np, "power-domain-names", e->names, e->names_len);
	}
	return ret;
}

/*
 * The T6030 media engines (JPEG, AVE, AVD, the scaler), the ISP and the ANE
 * request their soc-device from the PMP while they run, as their macOS drivers
 * do: each gets the overlay's report entry for it as an extra power domain.
 * Only where this kernel starts the PMP, as for the GPU's request.
 */
static int __init gate_t6030_engines_link(struct of_changeset *cs, struct device_node *report)
{
	struct device_node *child, *np;
	unsigned int i;
	int ret = 0;
	u32 id;

	if (!IS_ENABLED(CONFIG_APPLE_T6030_GPU_PMP_LINK) || gate_soc != &gate_t6030 || !report)
		return 0;
	for (i = 0; i < ARRAY_SIZE(gate_t6030_engines) && !ret; i++) {
		const struct gate_t6030_engine *e = &gate_t6030_engines[i];
		phandle entry = 0;

		for_each_available_child_of_node(report, child) {
			if (of_node_name_eq(child, "report") &&
			    !of_property_read_u32(child, "reg", &id) && id == e->entry) {
				entry = child->phandle;
				of_node_put(child);
				break;
			}
		}
		if (!entry)
			continue;
		for_each_compatible_node(np, NULL, e->compat) {
			ret = gate_t6030_engine_link(cs, np, e, entry);
			if (ret) {
				of_node_put(np);
				break;
			}
		}
	}
	return ret;
}

/* Adds the boolean @name to @np unless it is there already. */
static int __init gate_add_bool(struct of_changeset *cs, struct device_node *np,
				const char *name)
{
	if (of_property_read_bool(np, name))
		return 0;
	return of_changeset_add_prop_bool(cs, np, name);
}

/*
 * Completes the device tree's own PMP topology (gate_reuse_resolve()) in one
 * changeset, as the overlay path completes the overlay's:
 *  - the display and storage requests are requested by soc-device record
 *    where the PTD is indexed that way (T8122);
 *  - the storage request is always on, and not acknowledged, as the PMP
 *    keeps a block up only if its request was set when it started;
 *  - the T8122 GPU, if available, is linked to the PMP;
 *  - the display domains' floor, and the PMP and PMS_SRAM domains kept on;
 *  - this Mac's PMP values on the PMP node.
 * The PMP stays disabled: the report driver enables it once it starts it.
 */
static int __init gate_reuse_apply(struct device_node **ps)
{
	struct gate_reuse *r = &gate_reuse;
	int ret = 0, i, values = 0;

	of_changeset_init(&gate_pmp_cs);
	if (gate_soc->records)
		ret = gate_add_bool(&gate_pmp_cs, r->disp, "apple,soc-device-record");
	/* The storage request too: its bit is its record, not its ID - 1. */
	if (!ret && gate_soc->records)
		ret = gate_add_bool(&gate_pmp_cs, r->ans, "apple,soc-device-record");
	if (!ret)
		ret = gate_add_bool(&gate_pmp_cs, r->ans, "apple,always-on");
	/* The PMP does not acknowledge storage requests. */
	if (!ret)
		ret = gate_add_bool(&gate_pmp_cs, r->ans, "apple,no-ack");
	/* The current14 T8122 GPU needs an inner AGX vote from this Mac's PMP. */
	if (!ret)
		ret = gate_gpu_pmp_link(&gate_pmp_cs, r->pmp);
	/* The display domains' floor, applied by the PMGR driver when it probes. */
	for (i = PMP_PS_DISP_SYS; i <= PMP_PS_DISP_CPU && !ret; i++)
		ret = gate_set_u32(&gate_pmp_cs, ps[i], "apple,min-state", PMGR_PS_ACTIVE);
	/* Linux would otherwise power these off as unused. */
	for (i = PMP_PS_PMP; i <= PMP_PS_PMS_SRAM && !ret; i++)
		ret = gate_add_bool(&gate_pmp_cs, ps[i], "apple,always-on");
	if (!ret) {
		values = gate_pmp_copy_values(&gate_pmp_cs, r->pmp);
		ret = values < 0 ? values : 0;
	}
	if (!ret)
		ret = of_changeset_apply(&gate_pmp_cs);
	if (ret) {
		of_changeset_destroy(&gate_pmp_cs);
		gate_err("PMP not added: changeset failed: %d\n", ret);
		return ret;
	}
	gate_pmp_reused = true;

	gate_info("PMP: this Mac's %d values from %pOF on %pOF\n", values, gate_pmp_values,
		  r->pmp);
	gate_info("completed %pOF with its display (%pOF) and storage (%pOF) requests; minimum power state of %s, %s and %s raised to active; %s and %s kept on\n",
		  r->report, r->disp, r->ans,
		  pmp_ps_labels[PMP_PS_DISP_SYS], pmp_ps_labels[PMP_PS_DISP_FE],
		  pmp_ps_labels[PMP_PS_DISP_CPU], pmp_ps_labels[PMP_PS_PMP],
		  pmp_ps_labels[PMP_PS_PMS_SRAM]);
	return 0;
}

static int __init gate_pmp_apply(struct device_node *dcp, struct device_node **ps,
				 struct device_node *aic)
{
	const u8 *dtbo = gate_pmp_values ? gate_soc->pmp_dtbo : gate_soc->fallback_dtbo;
	const size_t size = gate_pmp_values ?
		gate_soc->pmp_dtbo_end - gate_soc->pmp_dtbo :
		gate_soc->fallback_dtbo_end - gate_soc->fallback_dtbo;
	struct device_node *report, *disp = NULL, *pmp = NULL, *dart = NULL, *mbox = NULL;
	int ovcs_id = 0, ret, i, values = 0;

	if (gate_soc->reuse_pmp)
		return gate_reuse_apply(ps);

	ret = of_overlay_fdt_apply(dtbo, size, &ovcs_id, NULL);
	if (ret) {
		gate_err("PMP not added: overlay failed: %d\n", ret);
		return ret;
	}

	report = of_find_compatible_node(NULL, NULL, gate_soc->report_compat);
	if (report) {
		struct device_node *child;

		pmp = of_parse_phandle(report, "apple,pmp", 0);
		/* The display request entry: DISP is PMP device 7 (0x10 on T6031). */
		for_each_child_of_node(report, child) {
			if (!strcmp(of_node_full_name(child), gate_soc->disp_entry)) {
				disp = child;
				break;
			}
		}
	}
	if (pmp) {
		dart = of_parse_phandle(pmp, "iommus", 0);
		mbox = of_parse_phandle(pmp, "mboxes", 0);
	}

	of_changeset_init(&gate_pmp_cs);
	ret = dart && mbox && disp && disp->phandle ? 0 : -ENODEV;
	/* The DCP driver starts once the PMP acknowledges this request. */
	if (!ret)
		ret = of_changeset_add_prop_u32(&gate_pmp_cs, dcp, "apple,pmp-report",
						disp->phandle);
	/* T8122 and an opted-in T6030 GPU need this Mac's PMP AGX vote. */
	if (!ret)
		ret = gate_gpu_pmp_link(&gate_pmp_cs, pmp);
	if (!ret)
		ret = gate_gpu_agx_entry(&gate_pmp_cs, report);
	if (!ret)
		ret = gate_t6030_engines_link(&gate_pmp_cs, report);
	if (!ret)
		ret = gate_cpufreq_fast_die(&gate_pmp_cs, report);
	/* The DART and mailbox interrupt parent lives in the base tree. */
	if (!ret)
		ret = of_changeset_add_prop_u32(&gate_pmp_cs, dart, "interrupt-parent",
						aic->phandle);
	if (!ret)
		ret = of_changeset_add_prop_u32(&gate_pmp_cs, mbox, "interrupt-parent",
						aic->phandle);
	/* The display domains' floor, applied by the PMGR driver when it probes. */
	for (i = PMP_PS_DISP_SYS; i <= PMP_PS_DISP_CPU && !ret; i++)
		ret = gate_set_u32(&gate_pmp_cs, ps[i], "apple,min-state", PMGR_PS_ACTIVE);
	/* Linux would otherwise power these off as unused. */
	for (i = PMP_PS_PMP; i <= PMP_PS_PMS_SRAM && !ret; i++) {
		if (!of_property_read_bool(ps[i], "apple,always-on"))
			ret = of_changeset_add_prop_bool(&gate_pmp_cs, ps[i], "apple,always-on");
	}
	if (!ret && gate_pmp_values) {
		values = gate_pmp_copy_values(&gate_pmp_cs, pmp);
		ret = values < 0 ? values : 0;
	}
	if (!ret)
		ret = of_changeset_apply(&gate_pmp_cs);

	of_node_put(mbox);
	of_node_put(dart);
	of_node_put(pmp);
	of_node_put(disp);
	of_node_put(report);

	if (ret) {
		of_changeset_destroy(&gate_pmp_cs);
		of_overlay_remove(&ovcs_id);
		gate_err("PMP not added: changeset failed: %d\n", ret);
		return ret;
	}
	gate_pmp_ovcs = ovcs_id;

	if (gate_pmp_values)
		gate_info("PMP: this Mac's %d values from %pOF\n", values, gate_pmp_values);
	else
		gate_info("PMP: the built-in J516S values; the boot loader passed none\n");
	gate_info("added the PMP and its display and storage report; minimum power state of %s, %s and %s raised to active; %s and %s kept on\n",
		pmp_ps_labels[PMP_PS_DISP_SYS], pmp_ps_labels[PMP_PS_DISP_FE],
		pmp_ps_labels[PMP_PS_DISP_CPU], pmp_ps_labels[PMP_PS_PMP],
		pmp_ps_labels[PMP_PS_PMS_SRAM]);
	return 0;
}

/*
 * External display processors (dcpext0, dcpext1, ...). The boot loader hands
 * each one over separately: its memory (apple,t6030-dcpext-memory-ready), and
 * its display DART with a scanout child that names it
 * (apple,t6030-dispext-handoff). Nothing here touches a processor's CPU: the
 * display driver starts the firmware when a display is first attached.
 *
 * Each processor has three possible outcomes:
 *  - enabled: the processor, its DART, mailbox, PMP request and Type-C
 *    routes are enabled; its display DART is added to the display
 *    subsystem's iommus, so every framebuffer is mapped for this pipe as on
 *    M1/M2, and a piodma child is added for the DART's PIODMA stream 4. The
 *    processor then joins the main DRM device.
 *  - idle-only: an opted-in 27.2 processor starts its firmware without
 *    scanout, a display DART or Type-C display routes.
 *  - refused (no required handoff, or a check fails):
 *    everything stays disabled, and so do its Type-C routes, so the USB-C
 *    ports never wait for a display mode switch nobody registers.
 * A boot loader that omits the memory handoff leaves the processor refused.
 */

#define GATE_DCPEXT_MAX		4

/* One external display processor and what the gate found for it. */
struct gate_ext {
	struct device_node *dcp, *dart, *mbox;
	struct device_node *cpu, *fe, *sys;
	struct device_node *entry;	/* its PMP request, pmp-dispextN */
	struct device_node *scanout;	/* the boot loader's scanout child */
	struct device_node *disp_dart;	/* the display DART that child names */
	unsigned int index;		/* N of dispextN */
	bool memory;			/* the memory handoff is present */
	bool scanout_ok;		/* the display DART handoff checked out */
};

static void __init gate_ext_put(struct gate_ext *ext)
{
	of_node_put(ext->disp_dart);
	of_node_put(ext->scanout);
	of_node_put(ext->entry);
	of_node_put(ext->sys);
	of_node_put(ext->fe);
	of_node_put(ext->cpu);
	of_node_put(ext->mbox);
	of_node_put(ext->dart);
	of_node_put(ext->dcp);
}

/*
 * True if @ps is the power state labelled "dispext<N>_<suffix>". The first
 * call sets *@index (UINT_MAX on entry); later calls must name the same N.
 */
static bool __init gate_ps_dispext(const struct device_node *ps, const char *suffix,
				   unsigned int *index)
{
	const char *label, *p;
	unsigned int n = 0;

	if (!ps || !of_device_is_compatible(ps, gate_soc->pwrstate_compat) ||
	    of_property_read_string(ps, "label", &label) || !strstarts(label, "dispext"))
		return false;
	p = label + strlen("dispext");
	if (*p < '0' || *p > '9')
		return false;
	while (*p >= '0' && *p <= '9' && n < GATE_DCPEXT_MAX)
		n = n * 10 + *p++ - '0';
	if (n >= GATE_DCPEXT_MAX || *p++ != '_' || strcmp(p, suffix))
		return false;
	if (*index != UINT_MAX && *index != n)
		return false;
	*index = n;
	return true;
}

/* The PMP request entry labelled pmp-dispext<index>. */
static struct device_node *__init gate_pmp_dispext_entry(unsigned int index)
{
	struct device_node *report, *child, *found = NULL;
	char want[16];
	const char *label;

	report = gate_find_one(gate_soc->report_compat);
	if (!report || !of_device_is_available(report)) {
		of_node_put(report);
		return NULL;
	}
	snprintf(want, sizeof(want), "pmp-dispext%u", index);
	for_each_child_of_node(report, child) {
		if (!of_property_read_string(child, "label", &label) && !strcmp(label, want)) {
			found = child;
			break;
		}
	}
	of_node_put(report);
	return found;
}

/*
 * A no-map DT reservation is recorded by the reserved-memory parser, but
 * need not appear in memblock.reserved: no-map marks memblock.memory, and
 * the bootloader's carveouts can be outside the usable-memory list entirely.
 * memblock_is_region_reserved() only checks intersection, not full coverage.
 */
static bool __init gate_scanout_table_reserved(struct device_node *region,
					     const struct resource *table)
{
	struct reserved_mem *rmem;
	struct memblock_region *m;
	u64 size;

	if (!region || !region->parent ||
	    !of_node_name_eq(region->parent, "reserved-memory") ||
	    !of_node_is_root(region->parent->parent) ||
	    !of_device_is_available(region) ||
	    !of_property_read_bool(region, "no-map") ||
	    of_property_read_bool(region, "reusable") || table->end < table->start)
		return false;
	size = resource_size(table);
	if (size < SZ_16K || size > SZ_1M || !IS_ALIGNED(table->start, SZ_16K) ||
	    !IS_ALIGNED(size, SZ_16K))
		return false;
	rmem = of_reserved_mem_lookup(region);
	if (!rmem || rmem->base != table->start || rmem->size != size)
		return false;
	/* Reject even partially allocatable or linearly mapped RAM. */
	for_each_mem_region(m) {
		if (m->size && m->base <= table->end &&
		    (table->start < m->base || table->start - m->base < m->size) &&
		    !memblock_is_nomap(m))
			return false;
	}
	return true;
}

/*
 * Read-only check of the display DART the boot loader handed over with
 * @ext's scanout child, before Linux may attach to it: locked, translating,
 * with empty stream 0 and stream 4 roots in reserved tables, and powered by
 * the processor's own CPU domain.
 */
static int __init gate_dispext_check(struct gate_ext *ext)
{
	struct device_node *dart = NULL, *region = NULL;
	struct resource regs, table, first_table = {};
	struct of_phandle_args spec;
	void __iomem *mmio = NULL;
	void *root;
	u32 state[6], marker;
	u64 phys;
	int i, ret = -EINVAL;

	ext->scanout = of_get_child_by_name(ext->dcp, "scanout");
	if (!ext->scanout || !gate_disabled(ext->scanout) ||
	    !of_device_is_compatible(ext->scanout, "apple,t6030-dispext-scanout") ||
	    of_property_read_u32(ext->scanout, "apple,t6030-dispext-handoff", &marker) ||
	    marker != 1)
		return -ENODEV;
	if (of_count_phandle_with_args(ext->scanout, "iommus", "#iommu-cells") != 1 ||
	    of_parse_phandle_with_args(ext->scanout, "iommus", "#iommu-cells", 0, &spec))
		return -EINVAL;
	dart = spec.np;
	if (spec.args_count != 1 || spec.args[0] != 0 || !gate_disabled(dart) ||
	    !dart->phandle || dart == ext->dart ||
	    !of_device_is_compatible(dart, "apple,t8110-dart") ||
	    of_property_read_u32(dart, "apple,t6030-dispext-handoff", &marker) || marker != 1 ||
	    of_property_count_u32_elems(dart, "apple,inherited-dart-state") != 6 ||
	    of_property_read_u32_array(dart, "apple,inherited-dart-state", state, 6) ||
	    of_count_phandle_with_args(dart, "memory-region", NULL) != 2 ||
	    of_property_match_string(dart, "memory-region-names", "sid0-page-tables") != 0 ||
	    of_property_match_string(dart, "memory-region-names", "sid4-page-tables") != 1 ||
	    state[0] != 0 || state[3] != 4 ||
	    of_address_to_resource(dart, 0, &regs) || resource_size(&regs) != SZ_16K)
		goto out;
	/* The DART belongs to this processor's pipe: it shares its CPU domain. */
	region = gate_ps_parent(dart);
	if (region != ext->cpu)
		goto out;
	of_node_put(region);
	region = NULL;
	mmio = ioremap(regs.start, resource_size(&regs));
	if (!mmio || !(readl(mmio + 0x200) & BIT(0)))
		goto out;
	for (i = 0; i < 2; i++) {
		u32 sid = state[3 * i], tcr = state[3 * i + 1], ttbr = state[3 * i + 2];

		/* A valid SID0 root must not turn a later SID4 refusal into success. */
		ret = -EINVAL;
		if ((tcr & (BIT(0) | BIT(1) | BIT(3))) != BIT(0) || !(ttbr & BIT(0)) ||
		    (ttbr & ~(GENMASK(29, 2) | BIT(0))) ||
		    readl(mmio + 0x1000 + 4 * sid) != tcr ||
		    readl(mmio + 0x1400 + 4 * sid) != ttbr)
			goto out;
		/* T8110: address bits29:2, 16KiB page shift (42-bit output PA). */
		phys = (u64)(ttbr & GENMASK(29, 2)) << 12;
		region = of_parse_phandle(dart, "memory-region", i);
		if (!region ||
		    of_address_to_resource(region, 0, &table) ||
		    !gate_scanout_table_reserved(region, &table) ||
		    phys < table.start || phys > table.end - SZ_16K + 1 ||
		    (i && table.start <= first_table.end && first_table.start <= table.end))
			goto out;
		if (!i)
			first_table = table;
		/* arch_initcall runs after vmalloc initialization. On arm64,
		 * MEMREMAP_WB uses ioremap_cache for no-map/outside-usable RAM;
		 * the validation above excludes an allocatable/direct-map alias.
		 */
		root = memremap(phys, SZ_16K, MEMREMAP_WB);
		if (!root)
			goto out;
		ret = memchr_inv(root, 0, SZ_16K) ? -EBUSY : 0;
		memunmap(root);
		if (ret)
			goto out;
		of_node_put(region);
		region = NULL;
	}
	ext->disp_dart = of_node_get(dart);
	ext->scanout_ok = true;
out:
	if (mmio)
		iounmap(mmio);
	of_node_put(region);
	of_node_put(dart);
	return ret;
}

/* Everything @ext's processor needs, checked without changing anything. */
static int __init gate_ext_resolve(struct gate_ext *ext)
{
	struct device_node *domain;
	u32 ready, id;
	int i;

	ext->index = UINT_MAX;
	ext->memory = !of_property_read_u32(ext->dcp, "apple,t6030-dcpext-memory-ready", &ready) &&
		      ready == 1 && of_property_present(ext->dcp, "memory-region");
	if (!ext->memory)
		return -ENODEV;
	ext->dart = gate_target(ext->dcp, "iommus", "#iommu-cells", 1, 5, "apple,t8110-dart");
	ext->mbox = gate_target(ext->dcp, "mboxes", "#mbox-cells", 0, 0, "apple,asc-mailbox-v4");
	if (!ext->dart || !ext->mbox || !gate_disabled(ext->dcp) ||
	    !gate_disabled(ext->dart) || !gate_disabled(ext->mbox))
		return -EINVAL;

	/* Do not enable a CPU whose power ownership is not fully described. */
	if (gate_soc->ps_chain[0] == PMP_PS_DISP_FE) {
		/*
		 * T6031/T6034: dispextN_fe is the child of dispextN_cpu, as
		 * disp_fe is of disp_cpu, so the processor holds the front end
		 * and with it all three states. Its DART and mailbox hold the CPU.
		 */
		ext->fe = gate_ps_parent(ext->dcp);
		if (!gate_ps_dispext(ext->fe, "fe", &ext->index))
			return -EINVAL;
		ext->cpu = gate_ps_parent(ext->fe);
		if (!gate_ps_dispext(ext->cpu, "cpu", &ext->index))
			return -EINVAL;
		ext->sys = gate_ps_parent(ext->cpu);
		if (!gate_ps_dispext(ext->sys, "sys", &ext->index))
			return -EINVAL;
	} else {
		ext->cpu = gate_ps_parent(ext->dcp);
		if (!gate_ps_dispext(ext->cpu, "cpu", &ext->index))
			return -EINVAL;
		ext->fe = gate_ps_parent(ext->cpu);
		if (!gate_ps_dispext(ext->fe, "fe", &ext->index))
			return -EINVAL;
		ext->sys = gate_ps_parent(ext->fe);
		if (!gate_ps_dispext(ext->sys, "sys", &ext->index))
			return -EINVAL;
	}
	for (i = 0; i < 2; i++) {
		domain = gate_ps_parent(i ? ext->mbox : ext->dart);
		of_node_put(domain);
		if (domain != ext->cpu)
			return -EINVAL;
	}

	/* The driver waits for this request's acknowledgement before RUN. */
	ext->entry = gate_pmp_dispext_entry(ext->index);
	if (!ext->entry || !gate_disabled(ext->entry) || !ext->entry->phandle ||
	    !of_device_is_compatible(ext->entry, "apple,t6000-pmp-v2-report-entry") ||
	    of_property_read_u32(ext->entry, "reg", &id) ||
	    !of_property_read_bool(ext->entry, "apple,always-on") ||
	    of_property_read_bool(ext->entry, "apple,no-ack"))
		return -ENOENT;
	return 0;
}

/* Kept for good once applied: the live tree refers to it. */
static struct of_changeset *__init gate_cs_alloc(void)
{
	struct of_changeset *cs = kzalloc_obj(*cs);

	if (cs)
		of_changeset_init(cs);
	return cs;
}

static void __init gate_cs_free(struct of_changeset *cs)
{
	of_changeset_destroy(cs);
	kfree(cs);
}

/* Sets "status" of every Type-C route of @dcp that does not already have it. */
static int __init gate_ext_routes(struct of_changeset *cs, struct device_node *dcp,
				  const char *status)
{
	struct device_node *routes, *route;
	const char *now;
	int ret = 0;

	routes = of_get_child_by_name(dcp, "typec-routes");
	for_each_child_of_node(routes, route) {
		if (!of_property_read_string(route, "status", &now) && !strcmp(now, status))
			continue;
		ret = of_changeset_update_prop_string(cs, route, "status", status);
		if (ret) {
			of_node_put(route);
			break;
		}
	}
	of_node_put(routes);
	return ret;
}

/*
 * @display's iommus with <@dart 0> appended, in @cs. Every entry must have one
 * cell and none may name @dart already. With @drop_disabled, entries whose
 * DART is disabled are left out: of_iommu gives up on a device's whole iommus
 * list when one of its DARTs never probes, so a display subsystem that still
 * names the internal display DART of a board without one (J773s: its ADT has
 * no disp0) would lose the external processors' DARTs too. Not __init: the
 * T6041 external chain is powered up from a work item.
 */
static int __gate_iommus_append(struct of_changeset *cs, struct device_node *display,
				struct device_node *dart, bool drop_disabled)
{
	struct of_phandle_args args;
	struct property *old, *prop;
	const __be32 *cell;
	__be32 *value;
	int i, n, k = 0;

	old = of_find_property(display, "iommus", NULL);
	n = of_count_phandle_with_args(display, "iommus", "#iommu-cells");
	if (!old || !dart->phandle || n < 1 || old->length != n * 2 * sizeof(__be32))
		return -EINVAL;
	for (i = 0; i < n; i++) {
		if (of_parse_phandle_with_args(display, "iommus", "#iommu-cells", i, &args))
			return -EINVAL;
		of_node_put(args.np);
		if (args.np == dart || args.args_count != 1)
			return -EINVAL;
	}
	prop = kzalloc_obj(*prop);
	value = kmalloc(old->length + 2 * sizeof(*value), GFP_KERNEL);
	if (!prop || !value) {
		kfree(prop);
		kfree(value);
		return -ENOMEM;
	}
	for (i = 0, cell = old->value; i < n; i++, cell += 2) {
		if (drop_disabled) {
			struct device_node *np = of_find_node_by_phandle(be32_to_cpu(cell[0]));
			bool available = np && of_device_is_available(np);

			of_node_put(np);
			if (!available)
				continue;
		}
		value[k++] = cell[0];
		value[k++] = cell[1];
	}
	value[k++] = cpu_to_be32(dart->phandle);
	value[k++] = cpu_to_be32(0);
	prop->name = "iommus";
	prop->length = k * sizeof(*value);
	prop->value = value;
	return of_changeset_update_property(cs, display, prop);
}

static int gate_iommus_append(struct of_changeset *cs, struct device_node *display,
			      struct device_node *dart)
{
	return __gate_iommus_append(cs, display, dart, false);
}

/* The display subsystem's iommus with <@dart 0> appended. */
static int __init gate_display_add_dart(struct of_changeset *cs, struct device_node *dart)
{
	struct device_node *display = gate_find_one(gate_soc->display_compat);
	int ret;

	if (!display)
		return -ENODEV;
	ret = gate_iommus_append(cs, display, dart);
	of_node_put(display);
	return ret;
}

/*
 * The processor's PIODMA stream on its display DART, as the internal DCP's
 * piodma child: the driver maps firmware buffers there on request.
 */
static int __init gate_ext_piodma(struct of_changeset *cs, struct gate_ext *ext)
{
	u32 iommus[2] = { ext->disp_dart->phandle, 4 };
	struct device_node *piodma;
	int ret;

	piodma = of_get_child_by_name(ext->dcp, "piodma");
	if (piodma) {
		ret = of_changeset_update_prop_string(cs, piodma, "status", "okay");
		if (!ret) {
			struct property *prop = kzalloc_obj(*prop);
			__be32 *value = kmalloc(sizeof(iommus), GFP_KERNEL);

			if (!prop || !value) {
				kfree(prop);
				kfree(value);
				ret = -ENOMEM;
			} else {
				value[0] = cpu_to_be32(iommus[0]);
				value[1] = cpu_to_be32(iommus[1]);
				prop->name = "iommus";
				prop->length = sizeof(iommus);
				prop->value = value;
				ret = of_changeset_update_property(cs, piodma, prop);
			}
		}
		if (!ret)
			ret = gate_set_u32(cs, piodma, "apple,t6030-dispext-handoff", 1);
		of_node_put(piodma);
		return ret;
	}
	piodma = of_changeset_create_node(cs, ext->dcp, "piodma");
	if (!piodma)
		return -ENOMEM;
	/* The new node is kept for good, like the changeset that attaches it. */
	ret = of_changeset_add_prop_u32_array(cs, piodma, "iommus", iommus, ARRAY_SIZE(iommus));
	if (!ret)
		ret = of_changeset_add_prop_u32(cs, piodma, "apple,t6030-dispext-handoff", 1);
	return ret;
}

/* Enable native display, or only the firmware session when @idle is set. */
static int __init gate_ext_apply(struct gate_ext *ext, bool idle)
{
	struct of_changeset *cs = gate_cs_alloc();
	int ret;

	if (!cs)
		return -ENOMEM;
	/* PMGR applies the floor at probe, before the PMP can manage this CPU. */
	ret = gate_set_u32(cs, ext->cpu, "apple,min-state", PMGR_PS_ACTIVE);
	/* The driver must wait for this request's acknowledgement before RUN. */
	if (!ret)
		ret = gate_set_u32(cs, ext->dcp, "apple,pmp-report", ext->entry->phandle);
	/* No external display is attached in system sleep: the PMP may drop it. */
	if (!ret)
		ret = gate_add_bool(cs, ext->entry, "apple,release-for-sleep");
	if (!ret)
		ret = of_changeset_update_prop_string(cs, ext->entry, "status", "okay");
	if (!ret)
		ret = of_changeset_update_prop_string(cs, ext->dart, "status", "okay");
	if (!ret)
		ret = of_changeset_update_prop_string(cs, ext->mbox, "status", "okay");
	if (!ret)
		ret = of_changeset_update_prop_string(cs, ext->dcp, "status", "okay");
	if (!ret && idle)
		ret = gate_set_u32(cs, ext->dcp, "apple,t6030-dcpext-272-idle", 1);
	/* USB-C must not wait for mode switches from an idle-only processor. */
	if (!ret)
		ret = gate_ext_routes(cs, ext->dcp, idle ? "disabled" : "okay");
	if (!ret && !idle)
		ret = of_changeset_update_prop_string(cs, ext->disp_dart, "status", "okay");
	if (!ret && !idle)
		ret = gate_ext_piodma(cs, ext);
	if (!ret && !idle)
		ret = gate_display_add_dart(cs, ext->disp_dart);
	if (!ret)
		ret = of_changeset_apply(cs);
	if (ret)
		gate_cs_free(cs);
	return ret;
}

/* Leaves @dcp disabled, and its routes with it. */
static void __init gate_ext_refuse(struct device_node *dcp, const char *why)
{
	struct of_changeset *cs;
	int ret = -ENOMEM;

	cs = gate_cs_alloc();
	if (cs) {
		ret = gate_ext_routes(cs, dcp, "disabled");
		if (!ret)
			ret = of_changeset_apply(cs);
		if (ret)
			gate_cs_free(cs);
	}
	gate_info("%pOF left disabled: %s%s\n", dcp, why,
		  ret ? "; its Type-C routes could not be disabled" : "");
}

/* The firmware the display driver runs external processors with. */
static bool __init gate_ext_firmware_ok(struct device_node *np)
{
	u32 ver[3];

	return of_property_count_u32_elems(np, "apple,firmware-compat") == 3 &&
	       !of_property_read_u32_array(np, "apple,firmware-compat", ver, 3) &&
	       ver[0] == 14 && ver[1] == 7 && ver[2] == 0;
}

/* Firmware 27.2 external DCPs use an idle-only session. */
static bool __init gate_ext_firmware_272(struct device_node *np)
{
	u32 ver[3];

	return of_property_count_u32_elems(np, "apple,firmware-compat") == 3 &&
	       !of_property_read_u32_array(np, "apple,firmware-compat", ver, 3) &&
	       ver[0] == 27 && ver[1] == 2 && ver[2] == 0;
}

static void __init gate_dcpext_one(struct device_node *np, const char *refuse)
{
	struct gate_ext ext = { .dcp = of_node_get(np) };
	bool idle = false;
	int ret;

	if (!gate_disabled(np)) {
		gate_warn("%pOF is not disabled; external display gate skipped\n", np);
		goto put;
	}
	if (refuse) {
		gate_ext_refuse(np, refuse);
		goto put;
	}
	ret = gate_ext_resolve(&ext);
	if (ret == -ENODEV) {
		gate_ext_refuse(np, "the boot loader did not hand it over");
		goto put;
	}
	if (ret) {
		gate_ext_refuse(np, "power, memory or PMP prerequisites are not described");
		goto put;
	}
	/*
	 * The display driver refuses any other firmware at probe. Its Type-C
	 * routes would then never register, and every port that lists them
	 * would wait for them.
	 */
	if (!gate_ext_firmware_ok(np)) {
		if (!gate_ext_firmware_272(np)) {
			gate_ext_refuse(np, "its firmware-compat is not 14.7.0");
			goto put;
		}
		if (of_property_match_string(np, "reg-names", "disp-0") < 0) {
			idle = true;
		} else {
			ret = gate_dispext_check(&ext);
			if (ret && ret != -ENODEV)
				gate_warn("%pOF: display DART handoff failed validation (%d)\n",
					  np, ret);
			if (!ext.scanout_ok)
				idle = true;
		}
	} else {
		ret = gate_dispext_check(&ext);
		if (ret && ret != -ENODEV)
			gate_warn("%pOF: display DART handoff failed validation (%d)\n", np, ret);
		if (!ext.scanout_ok) {
			gate_ext_refuse(np, "no usable display DART handoff");
			goto put;
		}
	}
	ret = gate_ext_apply(&ext, idle);
	if (ret) {
		gate_warn("%pOF: changeset failed: %d\n", np, ret);
		gate_ext_refuse(np, "the gate could not enable it");
		goto put;
	}
	if (idle)
		gate_info("enabled dcpext%u (%pOF) on the 27.2 image, idle-only\n", ext.index, np);
	else
		gate_info("enabled dcpext%u (%pOF) with PMP DISPEXT%u request, CPU power floor, display DART %pOF and its Type-C routes; started by the display driver on first use\n",
			  ext.index, np, ext.index, ext.disp_dart);
put:
	gate_ext_put(&ext);
}

/* Every external processor; @refuse, if set, says why none is enabled. */
static void __init gate_dcpext(const char *refuse)
{
	struct device_node *np;

	for_each_compatible_node(np, NULL, "apple,t6030-dcpext")
		gate_dcpext_one(np, refuse);
}

/* A one-cell property of @np as text, or "-" if there is none. */
static const char *__init gate_u32_text(const struct device_node *np, const char *name,
					char *buf, size_t len)
{
	u32 val;

	if (!np || of_property_count_u32_elems(np, name) != 1 ||
	    of_property_read_u32(np, name, &val))
		return "-";
	snprintf(buf, len, "%#x", val);
	return buf;
}

/* A firmware version property (3 to 5 cells) of @np as text, or "-". */
static const char *__init gate_version_text(const struct device_node *np, const char *name,
					    char *buf, size_t len)
{
	u32 ver[5];
	int i, n, pos;

	n = np ? of_property_read_variable_u32_array(np, name, ver, 3, ARRAY_SIZE(ver)) : -EINVAL;
	if (n < 3)
		return "-";
	pos = scnprintf(buf, len, "%u", ver[0]);
	for (i = 1; i < n; i++)
		pos += scnprintf(buf + pos, len - pos, ".%u", ver[i]);
	return buf;
}

/*
 * What the boot loader handed over, as found before the gate changes
 * anything: the markers, the DCP firmware identity and memory, this Mac's
 * PMP values and the DCP OS log reservations. Logged on every boot, also
 * when the handoff is then refused.
 */
static void __init gate_describe(void)
{
	struct device_node *dcp, *display, *piodma = NULL, *values, *resv, *node;
	char m_dcp[12], m_disp[12], m_pio[12], compat[48], version[48], bdid[12], dvid[12];
	const char *uuid = "-", *pmp_uuid = "-";
	int i, regions = 0, oslog = 0, tunables = 0, reserved = 0;
	struct property *prop;
	struct resource res;

	dcp = gate_find_one(gate_soc->dcp_compat);
	display = gate_find_one(gate_soc->display_compat);
	if (dcp) {
		piodma = of_get_child_by_name(dcp, "piodma");
		of_property_read_string(dcp, "apple,firmware-uuid", &uuid);
		for (i = 0; (node = of_parse_phandle(dcp, "memory-region", i)); i++) {
			regions++;
			if (of_property_read_bool(node, "apple,dcp-os-log"))
				oslog++;
			of_node_put(node);
		}
	}
	gate_info("handoff: %s dcp %s display %s piodma %s; dcp firmware-compat %s version %s uuid %s; %d memory regions, %d OS log\n",
		  gate_soc->marker,
		  gate_u32_text(dcp, gate_soc->marker, m_dcp, sizeof(m_dcp)),
		  gate_u32_text(display, gate_soc->marker, m_disp, sizeof(m_disp)),
		  gate_u32_text(piodma, gate_soc->marker, m_pio, sizeof(m_pio)),
		  gate_version_text(dcp, "apple,firmware-compat", compat, sizeof(compat)),
		  gate_version_text(dcp, "apple,firmware-version", version, sizeof(version)),
		  uuid, regions, oslog);

	values = aurora_chosen_find_node(gate_soc->pmp_values);
	if (values) {
		of_property_read_string(values, "apple,tunable-uuid", &pmp_uuid);
		for_each_property_of_node(values, prop)
			if (strstarts(prop->name, "apple,tunable-"))
				tunables++;
		gate_info("handoff: PMP values %pOF: board-id %s dram-vendor-id %s tunable-uuid %s, %d tunables (image pinned: %s)\n",
			  values, gate_u32_text(values, "apple,board-id", bdid, sizeof(bdid)),
			  gate_u32_text(values, "apple,dram-vendor-id", dvid, sizeof(dvid)),
			  pmp_uuid, tunables, gate_soc->pmp_uuid);
	} else {
		gate_info("handoff: no PMP values (/chosen/aurora,%s or asahi,%s)\n",
			  gate_soc->pmp_values, gate_soc->pmp_values);
	}

	resv = of_find_node_by_path("/reserved-memory");
	for_each_child_of_node(resv, node) {
		if (!of_node_name_prefix(node, "dcp-oslog"))
			continue;
		reserved++;
		if (!of_address_to_resource(node, 0, &res))
			gate_info("handoff: %pOFn %pR%s\n", node, &res,
				  of_property_read_bool(node, "no-map") ? " no-map" : "");
	}
	gate_info("handoff: %d dcp-oslog reservations\n", reserved);

	if (gate_soc->fw_uuids) {
		static const char *const prefixes[] = { "aurora,", "asahi," };
		char name[AURORA_CHOSEN_NAME_MAX];
		const char *image;
		unsigned int p;

		i = 0;
		for (p = 0; p < ARRAY_SIZE(prefixes) && !i; p++) {
			if (snprintf(name, sizeof(name), "%s%s", prefixes[p],
				     gate_soc->fw_uuids) >= sizeof(name))
				break;
			of_property_for_each_string(of_chosen, name, prop, image) {
				if (!image[0])
					continue;
				gate_info("handoff: firmware image %s\n", image);
				i++;
			}
		}
		if (!i)
			gate_info("handoff: no /chosen/aurora,%s or asahi,%s\n",
				  gate_soc->fw_uuids, gate_soc->fw_uuids);
	}

	of_node_put(resv);
	of_node_put(values);
	of_node_put(piodma);
	of_node_put(display);
	of_node_put(dcp);
}

/*
 * The T8122 (M3) external display processor, dcpext. Unlike T6030's, the
 * boot loader does not hand it over: the display driver starts its firmware
 * itself, as on M1/M2 (DCP_FIRMWARE_V_14_7_TEMPLATE). The boot loader only
 * reserves that firmware (memory-region and iommu-addresses), sets its
 * firmware version and marks the node apple,t8122-dcpext-firmware-ready =
 * <1>. The node stays disabled in the device tree, so a kernel that cannot
 * drive it never sees it, and neither does a USB-C port controller waiting
 * for its Type-C display route. So do its DARTs, its mailbox and the display
 * crossbars of its routes, and the ATC power states are left as they are:
 * without the marker, nothing of the dcpext's probes or stays powered.
 *
 * Once the internal display was handed over, this enables, in one
 * changeset:
 *  - the dcpext node and its Type-C routes (a processor's routes are usable
 *    exactly when the processor is);
 *  - its DART, its display DART and its mailbox;
 *  - the display crossbars its routes switch (mux-controls), and
 *    apple,always-on on the common power state of each crossbar's ATC, as
 *    the M1/M2 laptops have for DP alt mode across suspend;
 *  - <&dispextN_dart 0> in the display subsystem's iommus, so that every
 *    framebuffer is mapped for the external pipe too, as on M1/M2 (the
 *    display DART is the one the dcpext's piodma child names);
 *  - an active floor on the dcpext's CPU power state, as on T6030, so that
 *    the running PMP cannot power the processor down under its firmware;
 *  - its DISPEXT request, the report entry the dcpext names in
 *    apple,pmp-report, made always on, as on T6030: once the PMP runs it
 *    owns the SoC power and performance states and keeps a block up only if
 *    that block's request bit was set when it started. The display driver
 *    waits for its acknowledgment before it runs the dcpext CPU.
 * The DARTs, the mailbox and the crossbars must be described and still
 * disabled. Without the marker, with other firmware, or if anything does not
 * check out, all of them stay disabled and the ATC power states are left
 * alone. There is no command-line switch: a boot loader that does not mark
 * the firmware ready (aura's chosen.aurora,t8122-dcpext) keeps them disabled.
 *
 * The same changeset enables the Type-C routes the device tree gives the
 * internal DCP (J613: to the left-front port, for a second external display
 * with the lid closed). They lead to ports that dcpext drives too, and only
 * the display driver's lid handling makes them usable, which it has for the
 * 14.7.0 firmware: they are enabled exactly when dcpext is and the internal
 * DCP runs that firmware, and must be disabled until then.
 */
/* The changeset that enabled the dcpext; only the KUnit test reverts it. */
static struct of_changeset *gate_t8122_dcpext_cs __initdata;

/* The most display crossbars a dcpext's routes switch (2 on T8122, up to 4 on T6031). */
#define GATE_T8122_XBARS	4

/*
 * The ATC common power state above display crossbar @xbar: the crossbar sits
 * in atcN_usb, one of whose parents is atcN_common.
 */
static struct device_node *__init gate_t8122_atc_common(struct device_node *xbar)
{
	struct device_node *usb, *found = NULL;
	struct of_phandle_args args;
	const char *label;
	char want[32];
	size_t len;
	int i, n;

	usb = gate_ps_parent(xbar);
	if (!usb || of_property_read_string(usb, "label", &label))
		goto out;
	len = strlen(label);
	if (!strstarts(label, "atc") || len < 8 || strcmp(label + len - 4, "_usb"))
		goto out;
	snprintf(want, sizeof(want), "%.*s_common", (int)(len - 4), label);
	n = of_count_phandle_with_args(usb, "power-domains", "#power-domain-cells");
	for (i = 0; i < n && !found; i++) {
		if (of_parse_phandle_with_args(usb, "power-domains", "#power-domain-cells",
					       i, &args))
			break;
		if (!args.args_count && gate_ps_is(args.np, want))
			found = args.np;
		else
			of_node_put(args.np);
	}
out:
	of_node_put(usb);
	return found;
}

/* Is @np among the first @n entries of @nodes? */
static bool __init gate_node_in(struct device_node *const *nodes, int n,
				const struct device_node *np)
{
	while (n--)
		if (nodes[n] == np)
			return true;
	return false;
}

/* Give @np the DMA window @window, in @cs. */
static int __init gate_set_window(struct of_changeset *cs, struct device_node *np,
				  const struct property *window)
{
	/* Kept for good: the live tree refers to it once applied. */
	struct property *prop = kzalloc_obj(*prop);
	void *value = kmemdup(window->value, window->length, GFP_KERNEL);
	int ret = -ENOMEM;

	if (prop && value) {
		prop->name = "apple,dma-range";
		prop->length = window->length;
		prop->value = value;
		ret = of_changeset_update_property(cs, np, prop);
	}
	if (ret) {
		kfree(prop);
		kfree(value);
	}
	return ret;
}

/*
 * On the 27.2 image the T8122 external processor and its scanout use the
 * panel's DMA window (the 1 TiB alias): the display subsystem takes the
 * window all its display DARTs share, and the device tree's 14.7 windows for
 * the external DARTs (from 0) share none with the panel's. Give @dart and
 * @disp_dart the window of the internal processor's DART.
 */
static int __init gate_t8122_dcpext_alias(struct of_changeset *cs,
					  struct device_node *dart,
					  struct device_node *disp_dart)
{
	struct device_node *dcp, *panel_dart;
	struct device_node *targets[] = { dart, disp_dart };
	const struct property *window;
	int i, ret = 0;

	dcp = of_find_compatible_node(NULL, NULL, gate_soc->dcp_compat);
	panel_dart = dcp ? of_parse_phandle(dcp, "iommus", 0) : NULL;
	of_node_put(dcp);
	window = panel_dart ? of_find_property(panel_dart, "apple,dma-range", NULL) : NULL;
	/* One window: its start and its size, as the DART driver reads it. */
	if (!window || window->length != 2 * sizeof(u64)) {
		of_node_put(panel_dart);
		return -ENODEV;
	}

	for (i = 0; i < ARRAY_SIZE(targets) && !ret; i++)
		ret = gate_set_window(cs, targets[i], window);
	of_node_put(panel_dart);
	return ret;
}

/*
 * On 14.7 the device tree's window of @disp_dart (from 0) is the one its
 * PIODMA stream uses. Scanout reads framebuffers through another stream of
 * that DART, at the panel's window (the 1 TiB alias). The DART translates 42
 * bits, so the two windows are disjoint, and the DART driver refuses a
 * consumer whose window its DART's excludes: the display subsystem, or fbdma
 * on a board that keeps the DART out of it, would get no IOMMU domain. Move
 * the window to @piodma, so that it binds that stream alone.
 */
static int __init gate_t8122_dcpext_piodma_window(struct of_changeset *cs,
						  struct device_node *piodma,
						  struct device_node *disp_dart)
{
	struct property *window = of_find_property(disp_dart, "apple,dma-range", NULL);
	int ret = 0;

	if (!window)
		return 0;
	if (!of_property_present(piodma, "apple,dma-range"))
		ret = gate_set_window(cs, piodma, window);
	if (!ret)
		ret = of_changeset_remove_property(cs, disp_dart, window);
	return ret;
}

/*
 * Does @np's display DART go into the display subsystem's domain? 1 or 0,
 * or -ENODEV on a board that forbids it and has no @fbdma child to mirror
 * framebuffers through: the dcpext then has no way to scan them out.
 */
static int __init gate_t8122_dcpext_shares_dart(struct device_node *np,
						struct device_node *fbdma)
{
	if (!of_property_read_bool(np, "apple,no-shared-display-dart"))
		return 1;
	return fbdma ? 0 : -ENODEV;
}

/*
 * The internal DCP's Type-C routes, which the gate enables together with
 * dcpext: they must be disabled, and every crossbar the internal DCP switches
 * must be one of dcpext's (@xbar), which the same changeset enables. Returns
 * why not, or NULL. Without them the dcpext is enabled as it is without the
 * routes in the device tree.
 */
static const char *__init gate_t8122_dcp_routes_bad(struct device_node *dcp,
						    struct device_node *routes,
						    struct device_node *const *xbar, int nxbar)
{
	struct device_node *route;
	struct of_phandle_args args;
	bool listed;
	int i, n;

	for_each_child_of_node(routes, route) {
		if (!gate_disabled(route)) {
			of_node_put(route);
			return "the internal display's Type-C route is not disabled";
		}
	}
	n = of_count_phandle_with_args(dcp, "mux-controls", "#mux-control-cells");
	if (n < 1)
		return "the internal display's Type-C route has no display crossbar";
	for (i = 0; i < n; i++) {
		if (of_parse_phandle_with_args(dcp, "mux-controls", "#mux-control-cells",
					       i, &args))
			return "the internal display's display crossbar is not described";
		listed = gate_node_in(xbar, nxbar, args.np);
		of_node_put(args.np);
		if (!listed)
			return "the internal display's display crossbar is not one of the dcpext's";
	}
	return NULL;
}

/*
 * The J516c HDMI tree lists four direct outputs followed by the two
 * Thunderbolt DP IN outputs of each Type-C crossbar. Only the direct
 * outputs own power states. Check each extra selector against its named
 * provider before allowing the gate to enable the four physical switches.
 */
static __always_inline bool gate_t6031_dpin_valid(struct device_node *np,
						  struct device_node *const *xbar)
{
	struct of_phandle_args args;
	char name[24];
	int port, pin, index;
	bool valid;

	for (port = 0; port < 3; port++) {
		snprintf(name, sizeof(name), "typec%d", port);
		index = of_property_match_string(np, "mux-control-names", name);
		if (index != port + 1 || gate_node_in(xbar, index, xbar[index]))
			return false;

		for (pin = 0; pin < 2; pin++) {
			snprintf(name, sizeof(name), "typec%d-dpin%d", port, pin);
			index = of_property_match_string(np, "mux-control-names", name);
			if (index != 4 + 2 * port + pin ||
			    of_parse_phandle_with_args(np, "mux-controls", "#mux-control-cells",
						       index, &args))
				return false;
			valid = args.np == xbar[port + 1] && args.args_count == 1 &&
				args.args[0] == pin + 1;
			of_node_put(args.np);
			if (!valid)
				return false;
		}
	}
	return of_property_match_string(np, "mux-control-names", "dp-xbar") == 0;
}

static void __init gate_t8122_dcpext_one(struct device_node *np, struct device_node *dcp)
{
	struct device_node *dcp_routes = NULL;
	struct device_node *dart = NULL, *mbox = NULL, *piodma = NULL;
	struct device_node *disp_dart = NULL, *ps = NULL, *ps_cpu = NULL;
	struct device_node *entry = NULL, *link;
	struct device_node *fbdma = NULL;
	struct device_node *xbar[GATE_T8122_XBARS] = {};
	struct device_node *common[GATE_T8122_XBARS] = {};
	struct of_phandle_args args;
	struct of_changeset *cs;
	const char *label;
	bool is_t6031 = gate_soc == &gate_t6031;
	bool has_dpin;
	const char *ready_prop = is_t6031 ? "apple,t6031-dcpext-firmware-ready"
					  : "apple,t8122-dcpext-firmware-ready";
	int share_dart, ret, i, nxbar = 0;
	u32 ready;

	if (!gate_disabled(np)) {
		gate_warn("%pOF is not disabled; external display gate skipped\n", np);
		return;
	}
	if (of_property_read_u32(np, ready_prop, &ready) ||
	    (ready != 1 && ready != 2)) {
		gate_ext_refuse(np, "the boot loader did not reserve its firmware");
		return;
	}
	if (is_t6031 ? !apple_t6031_dcpext_v27_2(np)
		     : (!gate_ext_firmware_ok(np) && !apple_t8122_dcpext_v27_2(np))) {
		gate_ext_refuse(np, is_t6031 ? "its firmware is not the 27.2 image"
					     : "its firmware is neither 14.7.0 nor the 27.2 image");
		return;
	}
	if (!of_property_present(np, "memory-region")) {
		gate_ext_refuse(np, "it has no firmware memory");
		goto put;
	}
	fbdma = of_get_available_child_by_name(np, "fbdma");
	share_dart = gate_t8122_dcpext_shares_dart(np, fbdma);
	if (share_dart < 0) {
		gate_ext_refuse(np,
				"apple,no-shared-display-dart without an fbdma child to mirror framebuffers through");
		goto put;
	}
	dart = gate_target(np, "iommus", "#iommu-cells", 1, 5, "apple,t8110-dart");
	mbox = gate_target(np, "mboxes", "#mbox-cells", 0, 0, "apple,asc-mailbox-v4");
	piodma = of_get_child_by_name(np, "piodma");
	if (piodma)
		disp_dart = gate_target(piodma, "iommus", "#iommu-cells", 1, 4,
					"apple,t8110-dart");
	if (!dart || !mbox || !disp_dart || dart == disp_dart || !gate_disabled(dart) ||
	    !gate_disabled(mbox) || !gate_disabled(disp_dart)) {
		gate_ext_refuse(np, "its DARTs or mailbox are not described or not disabled");
		goto put;
	}
	ret = of_count_phandle_with_args(np, "mux-controls", "#mux-control-cells");
	has_dpin = is_t6031 && ret == 10;
	if (has_dpin)
		ret = 4;
	if (ret != -ENOENT && (ret < 0 || ret > GATE_T8122_XBARS)) {
		gate_ext_refuse(np, "its display crossbars are not described");
		goto put;
	}
	for (i = 0; i < ret; i++, nxbar++) {
		if (of_parse_phandle_with_args(np, "mux-controls", "#mux-control-cells",
					       i, &args))
			break;
		xbar[i] = args.np;
		if (args.args_count != 1 || args.args[0] ||
		    !of_device_is_compatible(xbar[i], "apple,t6020-display-crossbar") ||
		    !gate_disabled(xbar[i]))
			break;
		common[i] = gate_t8122_atc_common(xbar[i]);
		if (!common[i])
			break;
	}
	if (i < ret || (has_dpin && !gate_t6031_dpin_valid(np, xbar))) {
		gate_ext_refuse(np,
				"a display crossbar or its ATC power state is not described, or the crossbar is not disabled");
		goto put;
	}
	ps = of_parse_phandle(np, "power-domains", 0);
	if (is_t6031) {
		if (!ps || !of_device_is_compatible(ps, gate_soc->pwrstate_compat) ||
		    of_property_read_string(ps, "label", &label) ||
		    strcmp(label, "dispext0_fe")) {
			gate_ext_refuse(np, "its power state is not dispext0_fe");
			goto put;
		}
		ps_cpu = gate_ps_parent(ps);
		if (!gate_ps_is(ps_cpu, "dispext0_cpu")) {
			gate_ext_refuse(np, "its parent power state is not dispext0_cpu");
			goto put;
		}
	} else if (!ps || !of_device_is_compatible(ps, gate_soc->pwrstate_compat) ||
		   of_property_read_string(ps, "label", &label) ||
		   strcmp(label, "dispext_cpu")) {
		gate_ext_refuse(np, "its power state is not dispext_cpu");
		goto put;
	}

	/*
	 * The PMP DISPEXT request: the first external mode set does not
	 * complete without it, so there is no dcpext without it, as on T6030.
	 * It is the device tree's own entry, which the dcpext names in
	 * apple,pmp-report, and nothing requests it yet.
	 */
	entry = gate_reuse.report && gate_soc->dispext_entry ?
		(is_t6031 ? gate_report_entry_any(gate_reuse.report, gate_soc->dispext_entry)
			  : gate_report_entry(gate_reuse.report, gate_soc->dispext_entry)) : NULL;
	link = of_parse_phandle(np, "apple,pmp-report", 0);
	of_node_put(link);
	if (!entry || !entry->phandle || link != entry ||
	    of_property_read_bool(entry, "apple,always-on") ||
	    of_property_read_bool(entry, "apple,no-ack")) {
		gate_ext_refuse(np, "its PMP DISPEXT request is not described or not usable");
		goto put;
	}

	/* The driver follows the lid only on the 14.7.0 firmware. */
	if (gate_ext_firmware_ok(dcp))
		dcp_routes = of_get_child_by_name(dcp, "typec-routes");
	if (dcp_routes) {
		const char *why = gate_t8122_dcp_routes_bad(dcp, dcp_routes, xbar, nxbar);

		/* The dcpext does not depend on them. */
		if (why) {
			gate_warn("%pOF: %s; the gate leaves its Type-C routes alone\n", dcp, why);
			of_node_put(dcp_routes);
			dcp_routes = NULL;
		}
	}
	cs = gate_cs_alloc();
	if (!cs) {
		gate_ext_refuse(np, "out of memory");
		goto put;
	}
	ret = gate_set_u32(cs, ps, "apple,min-state", PMGR_PS_ACTIVE);
	if (!ret && ps_cpu)
		ret = gate_set_u32(cs, ps_cpu, "apple,min-state", PMGR_PS_ACTIVE);
	/*
	 * The driver waits for this request's acknowledgment before RUN. It
	 * is seeded with the display's, by soc-device record, and a missing
	 * acknowledgment must not hold up the panel.
	 */
	if (!ret && gate_disabled(entry))
		ret = of_changeset_update_prop_string(cs, entry, "status", "okay");
	if (!ret)
		ret = gate_add_bool(cs, entry, "apple,always-on");
	if (!ret)
		ret = gate_add_bool(cs, entry, "apple,soc-device-record");
	if (!ret)
		ret = gate_add_bool(cs, entry, "apple,defer-startup-ack");
	if (!ret && (apple_t8122_dcpext_v27_2(np) || apple_t6031_dcpext_v27_2(np)))
		ret = gate_t8122_dcpext_alias(cs, dart, disp_dart);
	else if (!ret)
		ret = gate_t8122_dcpext_piodma_window(cs, piodma, disp_dart);
	if (!ret)
		ret = of_changeset_update_prop_string(cs, dart, "status", "okay");
	if (!ret)
		ret = of_changeset_update_prop_string(cs, disp_dart, "status", "okay");
	if (!ret)
		ret = of_changeset_update_prop_string(cs, mbox, "status", "okay");
	/*
	 * Enable each display crossbar. T8122 and T6031 crossbars hold
	 * ps_atcN_usb (and its parent ps_atcN_common) via runtime PM while an
	 * output is selected; older crossbars without runtime PM keep
	 * ps_atcN_common on.
	 */
	for (i = 0; i < nxbar && !ret; i++) {
		if (!gate_node_in(xbar, i, xbar[i]))
			ret = of_changeset_update_prop_string(cs, xbar[i], "status", "okay");
		if (!ret && !gate_node_in(common, i, common[i]) &&
		    !of_device_is_compatible(xbar[i], "apple,t8122-display-crossbar") &&
		    !of_device_is_compatible(xbar[i], "apple,t6031-display-crossbar") &&
		    !of_property_read_bool(common[i], "apple,always-on"))
			ret = of_changeset_add_prop_bool(cs, common[i], "apple,always-on");
	}
	if (!ret)
		ret = of_changeset_update_prop_string(cs, np, "status", "okay");
	if (!ret)
		ret = gate_ext_routes(cs, np, "okay");
	if (!ret && dcp_routes)
		ret = gate_ext_routes(cs, dcp, "okay");
	if (!ret && share_dart) {
		ret = gate_display_add_dart(cs, disp_dart);
		/* The shared domain maps what fbdma would, at the same addresses. */
		if (!ret && fbdma) {
			ret = of_changeset_update_prop_string(cs, fbdma, "status", "disabled");
			gate_warn("%pOF: display DART %pOF shared with the display subsystem; %pOF disabled\n",
				  np, disp_dart, fbdma);
		}
	} else if (!ret) {
		gate_info("%pOF: display DART %pOF kept out of the display subsystem; framebuffers are mirrored\n",
			  np, disp_dart);
	}
	if (!ret)
		ret = of_changeset_apply(cs);
	if (ret) {
		gate_cs_free(cs);
		gate_warn("%pOF: changeset failed: %d\n", np, ret);
		gate_ext_refuse(np, "the gate could not enable it");
		goto put;
	}
	gate_t8122_dcpext_cs = cs;
	gate_info("enabled %pOF with its Type-C routes, DARTs, mailbox, %d display crossbar(s), display DART %pOF %s the display subsystem, CPU power floor and PMP DISPEXT request; started by the display driver\n",
		  np, nxbar, disp_dart, share_dart ? "in" : "kept out of");
	if (dcp_routes)
		gate_info("enabled the Type-C routes of %pOF with it, for a second external display with the lid closed\n",
			  dcp);
put:
	of_node_put(dcp_routes);
	for (i = 0; i < GATE_T8122_XBARS; i++) {
		of_node_put(common[i]);
		of_node_put(xbar[i]);
	}
	of_node_put(fbdma);
	of_node_put(entry);
	of_node_put(ps_cpu);
	of_node_put(ps);
	of_node_put(disp_dart);
	of_node_put(piodma);
	of_node_put(mbox);
	of_node_put(dart);
}

/* @dcp: the internal DCP, if the internal display was handed over. */
static void __init gate_t8122_dcpext(struct device_node *dcp, bool display_driver)
{
	const char *compat = gate_soc == &gate_t6031 ? "apple,t6031-dcpext"
						     : "apple,t8122-dcpext";
	struct device_node *np;

	for_each_compatible_node(np, NULL, compat) {
		if (!dcp)
			gate_ext_refuse(np, "the internal display was not handed over");
		/*
		 * Enabled routes make the Type-C ports wait for the display
		 * driver's mode switches: without a display driver that would
		 * take USB from both ports of a J613.
		 */
		else if (!display_driver)
			gate_ext_refuse(np, "the display driver is not built");
		else if (IS_ENABLED(CONFIG_VIDEO) && video_firmware_drivers_only())
			gate_ext_refuse(np, "nomodeset is on the command line");
		else
			gate_t8122_dcpext_one(np, dcp);
	}
}

static void __init gate_run(bool display_driver)
{
	struct device_node *np[GATE_NR_NODES] = {};
	struct device_node *ps[PMP_PS_NR] = {};
	struct device_node *aic = NULL;
	bool panel = false;
	int i;

	if (gate_soc->describe)
		gate_describe();

	if (!gate_resolve(np) && !gate_pmp_resolve(np, ps, &aic) && !gate_apply(np)) {
		if (gate_pmp_apply(np[GATE_DCP], ps, aic))
			gate_revert();
		else
			panel = true;
	}
	/* External processors need the panel's PMP; without it they stay off. */
	if (gate_soc->dcpext)
		gate_dcpext(panel ? NULL : "the internal display was not handed over");
	if (gate_soc == &gate_t8122 || gate_soc == &gate_t6031)
		gate_t8122_dcpext(panel ? np[GATE_DCP] : NULL, display_driver);
	gate_reuse_put();
	of_node_put(aic);
	for (i = 0; i < PMP_PS_NR; i++)
		of_node_put(ps[i]);
	for (i = 0; i < GATE_NR_NODES; i++)
		of_node_put(np[i]);
}

/*
 * T6041 internal display. The handoff describes the DCP that iBoot left
 * running: the DCP, the display subsystem and the DCP's piodma child carry
 * the marker, the DCP names the 26.6.2 firmware the desktop IOMFB instance is
 * written for, and the DCP, display and piodma streams sit on the expected
 * DARTs. The display nodes are enabled only when all of that checks out and
 * the DCP is running.
 */
#define T6041_DCP_SID		23
#define T6041_DISP_SID		0
#define T6041_PIODMA_SID	16
#define ASC_CPU_CONTROL		0x44
#define ASC_CPU_CONTROL_RUN	BIT(4)

enum {
	T6041_DCP, T6041_DISPLAY, T6041_PIODMA, T6041_DCP_DART,
	T6041_DISP_DART, T6041_DCP_MBOX, T6041_PANEL, T6041_NR_NODES
};

/* Nodes enabled, in this order: the DARTs and the mailbox before their users. */
static const int t6041_enable[] __initconst = { T6041_DCP_DART, T6041_DISP_DART, T6041_DCP_MBOX,
						T6041_DISPLAY, T6041_DCP, T6041_PANEL };

/* Applied, it stays: the live tree refers to it. */
static struct of_changeset t6041_gate;

static void __init gate_t6041_internal(void)
{
	struct device_node *nodes[T6041_NR_NODES] = {};
	struct device_node *piodma_dart = NULL;
	void __iomem *cpu;
	u32 version[3];
	unsigned int i;
	int ret = 0;

	nodes[T6041_DCP] = of_find_node_by_path("dcp");
	if (!nodes[T6041_DCP] || !of_device_is_compatible(nodes[T6041_DCP], gate_soc->dcp_compat) ||
	    !of_property_present(nodes[T6041_DCP], gate_soc->marker))
		goto out;	/* no handoff: the boot framebuffer stays */

	ret = -EINVAL;
	nodes[T6041_DISPLAY] = of_find_node_by_path("disp0");
	nodes[T6041_PIODMA] = of_get_child_by_name(nodes[T6041_DCP], "piodma");
	/* A Mac with no panel (the J575c) describes none: the DCP then runs without one. */
	nodes[T6041_PANEL] = of_get_child_by_name(nodes[T6041_DCP], "panel");
	if (!nodes[T6041_DISPLAY] || !nodes[T6041_PIODMA] ||
	    !of_device_is_compatible(nodes[T6041_DISPLAY], gate_soc->display_compat) ||
	    !gate_marked(nodes[T6041_DCP]) || !gate_marked(nodes[T6041_DISPLAY]) ||
	    !gate_marked(nodes[T6041_PIODMA]))
		goto out;

	/*
	 * The desktop IOMFB instance is written for the 26.6.2 firmware; the
	 * pinned 27.2 (26B123) T6041 DCP image uses the firmware-27 backend.
	 */
	if (!apple_t6041_dcp_v27_2(nodes[T6041_DCP]) &&
	    (of_property_count_u32_elems(nodes[T6041_DCP], "apple,firmware-compat") != 3 ||
	     of_property_read_u32_array(nodes[T6041_DCP], "apple,firmware-compat", version, 3) ||
	     version[0] != 26 || version[1] != 6 || version[2] != 2))
		goto out;

	nodes[T6041_DCP_DART] = gate_target(nodes[T6041_DCP], "iommus", "#iommu-cells",
					    1, T6041_DCP_SID, "apple,t8110-dart");
	nodes[T6041_DISP_DART] = gate_target(nodes[T6041_DISPLAY], "iommus", "#iommu-cells",
					     1, T6041_DISP_SID, "apple,t8110-dart");
	piodma_dart = gate_target(nodes[T6041_PIODMA], "iommus", "#iommu-cells",
				  1, T6041_PIODMA_SID, "apple,t8110-dart");
	nodes[T6041_DCP_MBOX] = gate_target(nodes[T6041_DCP], "mboxes", "#mbox-cells",
					    0, 0, "apple,asc-mailbox-v4");
	if (!nodes[T6041_DCP_DART] || !nodes[T6041_DISP_DART] || !nodes[T6041_DCP_MBOX] ||
	    piodma_dart != nodes[T6041_DISP_DART] ||
	    nodes[T6041_DCP_DART] == nodes[T6041_DISP_DART])
		goto out;

	for (i = 0; i < ARRAY_SIZE(t6041_enable); i++) {
		if (nodes[t6041_enable[i]] && !gate_disabled(nodes[t6041_enable[i]])) {
			ret = -EBUSY;
			goto out;
		}
	}

	/* The handoff describes a DCP that iBoot left running. */
	cpu = of_iomap(nodes[T6041_DCP], 0);
	if (!cpu) {
		ret = -ENOMEM;
		goto out;
	}
	ret = readl(cpu + ASC_CPU_CONTROL) & ASC_CPU_CONTROL_RUN ? 0 : -EBUSY;
	iounmap(cpu);
	if (ret)
		goto out;

	of_changeset_init(&t6041_gate);
	for (i = 0; i < ARRAY_SIZE(t6041_enable) && !ret; i++)
		if (nodes[t6041_enable[i]])
			ret = of_changeset_update_prop_string(&t6041_gate, nodes[t6041_enable[i]],
							      "status", "okay");
	if (!ret && gate_disabled(nodes[T6041_PIODMA]))
		ret = of_changeset_update_prop_string(&t6041_gate, nodes[T6041_PIODMA],
						      "status", "okay");
	if (!ret)
		ret = of_changeset_apply(&t6041_gate);
	if (ret)
		of_changeset_destroy(&t6041_gate);
	else
		gate_info("display handoff accepted\n");
out:
	of_node_put(piodma_dart);
	for (i = 0; i < ARRAY_SIZE(nodes); i++)
		of_node_put(nodes[i]);
	if (ret)
		gate_info("display handoff refused: %d; keeping the boot framebuffer\n", ret);
}

/*
 * The external chain is powered up from work items, after the init sections
 * are gone, so its messages keep their own prefix.
 */
static const char *staged_prefix = "";
#define staged_info(fmt, ...) pr_info("%s" fmt, staged_prefix, ##__VA_ARGS__)
#define staged_warn(fmt, ...) pr_warn("%s" fmt, staged_prefix, ##__VA_ARGS__)
#define staged_err(fmt, ...) pr_err("%s" fmt, staged_prefix, ##__VA_ARGS__)

/*
 * External displays (HDMI behind dcpext0, Type-C behind dcpext1). The
 * device tree describes the whole chain disabled; it is enabled here once the
 * boot loader has given each external display processor its firmware memory
 * (the memory-region nodes of the dcpext are available, or they stay disabled
 * placeholders). Before any device exists only the Type-C routes are enabled
 * (the port controllers then wait for dcpext1's mode switches) and the
 * display subsystem is held back. The power-up waits for the PMP firmware,
 * whose acknowledgement the DISPEXT domains need: HDMI chain, Type-C chain,
 * then both processors and the display subsystem together, so the display
 * master is created once with every DART in its iommus.
 *
 * The PMP can bind long after the boot: on an encrypted root its driver
 * (apple-pmp.ko) loads only after the passphrase. Nothing that drives a
 * display can come up before it, as appledrm needs apple-pmp's symbols, so
 * the display subsystem stays held back until the PMP binds, however late,
 * and then the whole chain comes up. Only the Type-C ports cannot wait for
 * it: after STAGED_PMP_WAIT_MS their controllers are let go with the USB
 * muxes only, and they take the display routes after a late power-up (see
 * below). The internal panel alone, for the rest of the boot, is left for a
 * PMP whose probe failed and that is still unbound at the deadline, or
 * STAGED_PMP_WAIT_MS after a failure past it (a deferral looks the same, so
 * it gets that long to bind), and for a power-up that fails.
 */

/*
 * Two stages, each with its own display DART (a DART still disabled in the
 * display subsystem's iommus would make of_iommu drop its whole fwspec): the
 * HDMI chain, then the Type-C chain. Run at the same time the two processors
 * crashed (dcpext0: axi_rd_err), as they never did one after the other.
 * Parents first; the genpd links in the tree do the real ordering.
 */
struct gate_staged {
	const char *dart;		/* display DART of this stage */
	const char *const *nodes;
	unsigned int nr;
	/*
	 * If set, the processor (the last of @nodes) whose typec-routes children
	 * belong to the chain too: one per Type-C port of the board, as its
	 * device tree describes them.
	 */
	bool dt_routes;
};

/* The typec-routes node of the processor that ends @st, or NULL. */
static struct device_node *staged_routes(const struct gate_staged *st)
{
	struct device_node *dcp, *routes;

	if (!st->dt_routes)
		return NULL;
	dcp = of_find_node_by_path(st->nodes[st->nr - 1]);
	routes = dcp ? of_get_child_by_name(dcp, "typec-routes") : NULL;
	of_node_put(dcp);
	return routes;
}

static const char *const t6041_hdmi_nodes[] = {
	/* ATC3 power, PMP DISPEXT0 request, DISPEXT0, PHY, crossbar, DARTs, mailbox, dcpext0 */
	"/power-management@502800000/power-controller@408",
	"/power-management@508300000/power-controller@e0",
	"/power-management@508300000/power-controller@168",
	"/power-management@508300000/power-controller@b8",
	"/power-management@508300000/power-controller@148",
	"/pmp-report@5003c0000/report@11",
	"/power-management@502800000/power-controller@340",
	"/power-management@502800000/power-controller@348",
	"/mailbox@39b148000",
	"/phy@39aa90000",
	"/mux@39b24c000",
	"/iommu@3a2340000",
	"/iommu@3a2300000",
	"/mailbox@3a2e08000",
	"/dcp@3a2e00000/typec-routes/route@0",
	"/dcp@3a2e00000/typec-routes/route@1",
	"/dcp@3a2e00000/typec-routes/route@2",
	"/dcp@3a2e00000",
};

static const char *const t6041_usbc_nodes[] = {
	/* PMP DISPEXT1 request, FAB7_SOC, DISPEXT1, crossbars, DARTs, mailbox, routes, dcpext1 */
	"/pmp-report@5003c0000/report@12",
	"/power-management@502800000/power-controller@488",
	"/power-management@502800000/power-controller@490",
	"/power-management@502800000/power-controller@498",
	"/mux@38324c000",
	"/mux@38b24c000",
	"/mux@39324c000",
	"/iommu@602340000",
	"/iommu@602300000",
	"/mailbox@602e08000",
	"/dcp@602e00000/typec-routes/route@0",
	"/dcp@602e00000/typec-routes/route@1",
	"/dcp@602e00000/typec-routes/route@2",
	"/dcp@602e00000",
};

static const char *const t6041_usbc2_nodes[] = {
	/*
	 * Second USB-C processor (dcpext2, J773s): PMP DISPEXT2 request,
	 * DISPEXT2 power states, DARTs, mailbox, routes, dcpext2. Shares
	 * FAB7_SOC and the ATC0-2 crossbars with dcpext1.
	 */
	"/pmp-report@5003c0000/report@13",
	"/power-management@502800000/power-controller@4e0",
	"/power-management@502800000/power-controller@4e8",
	"/iommu@606340000",
	"/iommu@606300000",
	"/mailbox@606e08000",
	"/dcp@606e00000/typec-routes/route@0",
	"/dcp@606e00000/typec-routes/route@1",
	"/dcp@606e00000/typec-routes/route@2",
	"/dcp@606e00000",
};

static bool staged_is_route_path(const char *path)
{
	return strstr(path, "/typec-routes/");
}

/*
 * Alternative T6040 HDMI chain behind dcpext2 (t6040-j614s-extdisp-hdmi.dtsi):
 * J614s ships with two display-pipe harvesting layouts — dcpext0 + dcpext1 or
 * dcpext1 + dcpext2. On dcpext1 + dcpext2 units, dcpext0 is absent from the
 * ADT and DISPEXT0 power states are virtual (no_ps), so HDMI and the hybrid
 * Type-C routes live on dcpext2 behind the DISPEXT2 block instead, sharing the
 * same ATC3 PHY, crossbar and converter.
 */
static const char *const t6041_hdmi_dcpext2_nodes[] = {
	/*
	 * ATC3 power, PMP DISPEXT2 request, FAB7_SOC, DISPEXT2, PHY, crossbar,
	 * DARTs, mailbox, routes, dcpext2
	 */
	"/power-management@502800000/power-controller@408",
	"/power-management@508300000/power-controller@e0",
	"/power-management@508300000/power-controller@168",
	"/power-management@508300000/power-controller@b8",
	"/power-management@508300000/power-controller@148",
	"/pmp-report@5003c0000/report@13",
	"/power-management@502800000/power-controller@488",
	"/power-management@502800000/power-controller@4e0",
	"/power-management@502800000/power-controller@4e8",
	"/mailbox@39b148000",
	"/phy@39aa90000",
	"/mux@39b24c000",
	"/iommu@606340000",
	"/iommu@606300000",
	"/mailbox@606e08000",
	"/dcp@606e00000/typec-routes/route@0",
	"/dcp@606e00000/typec-routes/route@1",
	"/dcp@606e00000/typec-routes/route@2",
	"/dcp@606e00000",
};

/*
 * HDMI through the LPDPTX PHY (t604x-j575-j773-hdmi.dtsi) on an M4 Pro whose
 * ATC3 is a USB port (J773s): the PHY's power, the PMP DISPEXT0 request,
 * DISPEXT0, the PHY, then dcpext0's chain. dcpext0 drives HDMI only there: no
 * Type-C routes, no crossbars. The converter's hotplug pin controller is a
 * supplier (staged_enable_hpd_supplier()), not part of the chain: the J773s
 * enables it for its USB4 routers.
 */
#define T6041_LPDPTX_PHY "/phy@51c200000"

static const char *const t6041_lpdptx_hdmi_nodes[] = {
	"/power-management@502280000/power-controller@360",
	"/pmp-report@5003c0000/report@11",
	"/power-management@502800000/power-controller@340",
	"/power-management@502800000/power-controller@348",
	T6041_LPDPTX_PHY,
	"/iommu@3a2340000",
	"/iommu@3a2300000",
	"/mailbox@3a2e08000",
	"/dcp@3a2e00000",
};

/*
 * Candidate T6040 HDMI chains, sharing the fixed ATC3 HDMI output.
 * t6041_select_hdmi_stage() picks whichever processor the boot loader gave
 * firmware memory from the machine's live ADT.
 */
static const struct gate_staged t6041_hdmi_candidates[] = {
	{ "/iommu@3a2300000", t6041_hdmi_nodes, ARRAY_SIZE(t6041_hdmi_nodes) },
	{ "/iommu@606300000", t6041_hdmi_dcpext2_nodes, ARRAY_SIZE(t6041_hdmi_dcpext2_nodes) },
};

enum { STAGED_HDMI, STAGED_USBC, STAGED_USBC2 };

/* STAGED_HDMI is chosen from t6041_hdmi_candidates (or LPDPTX) in gate_t6041_staged(). */
static struct gate_staged t6041_stages[] = {
	[STAGED_HDMI] = { "/iommu@3a2300000", t6041_hdmi_nodes, ARRAY_SIZE(t6041_hdmi_nodes) },
	[STAGED_USBC] = { "/iommu@602300000", t6041_usbc_nodes, ARRAY_SIZE(t6041_usbc_nodes) },
	[STAGED_USBC2] = { "/iommu@606300000", t6041_usbc2_nodes, ARRAY_SIZE(t6041_usbc2_nodes) },
};

/*
 * The chains this boot enables: each one whose processor the boot loader gave
 * firmware memory. The loader hands the processors over separately, so one
 * missing processor must not keep the other off. Set once by
 * gate_t6041_staged().
 */
static unsigned long staged_on;

static bool staged_stage_on(unsigned int i)
{
	return test_bit(i, &staged_on);
}

/*
 * The HDMI processor's Type-C routes (dcpext0's, or J614s's dcpext2's hybrid
 * DP outputs) switch the Type-C crossbars, which are the USB-C chain's.
 * Without that chain they stay disabled and the processor drives HDMI only;
 * the crossbars are enabled for it, as its mux-controls name them. An HDMI
 * processor without mux-controls (behind the LPDPTX PHY) needs none.
 */
static const char *const t6041_hdmi_only_muxes[] = {
	"/mux@38324c000",
	"/mux@38b24c000",
	"/mux@39324c000",
};

static bool staged_dcp_has_muxes(const struct gate_staged *st)
{
	struct device_node *np = of_find_node_by_path(st->nodes[st->nr - 1]);
	bool muxes = np && of_property_present(np, "mux-controls");

	of_node_put(np);
	return muxes;
}

static bool staged_path_on(unsigned int i, const char *path)
{
	if (!staged_stage_on(i))
		return false;
	return !(i == STAGED_HDMI && staged_is_route_path(path) && !staged_stage_on(STAGED_USBC));
}

/* A display processor (a direct child of the root) and a Type-C display route. */
static bool staged_is_dcp(const char *path)
{
	return !strncmp(path, "/dcp@", 5) && !strchr(path + 5, '/');
}

static bool staged_is_route(const char *path)
{
	return strstr(path, "/typec-routes/");
}

/*
 * The processor's firmware memory must be described: every memory-region of
 * the dcpext node (the stage's last node) must be an available reserved-memory
 * node. A loader that fills the regions from the ADT (m4-loader
 * m4_dcpext_fixup) leaves disabled placeholders when it refuses, and an older
 * loader leaves them all disabled; enabling the processor then would only
 * make its driver fail. /chosen m4,dcpext is that loader's record (0 filled,
 * 2 static memory), printed when the check fails.
 */
static bool staged_has_firmware_memory(const char *dcp)
{
	struct device_node *np, *region;
	int i, n;

	np = of_find_node_by_path(dcp);
	if (!np)
		return false;
	n = of_count_phandle_with_args(np, "memory-region", NULL);
	for (i = 0; i < n; i++) {
		region = of_parse_phandle(np, "memory-region", i);
		if (region && of_device_is_available(region) &&
		    of_device_is_compatible(region, "apple,asc-mem")) {
			of_node_put(region);
			continue;
		}
		of_node_put(region);
		n = -ENODEV;
		break;
	}
	of_node_put(np);
	return n > 0;
}

static bool staged_firmware_memory(const char *dcp)
{
	struct device_node *np;
	u32 record[2];

	if (staged_has_firmware_memory(dcp))
		return true;
	np = of_find_node_by_path("/chosen");
	if (np && !of_property_read_u32_array(np, "m4,dcpext", record, 2))
		staged_err("%s: no firmware memory (loader record <%u %u>), nothing enabled\n", dcp,
		       record[0], record[1]);
	else
		staged_err("%s: no firmware memory, nothing enabled\n", dcp);
	of_node_put(np);
	return false;
}

/*
 * Select the T6040 HDMI stage whose processor received firmware memory from
 * the boot loader. Boards with both dcpext0 and dcpext2 placeholders in the DT
 * (J614s) then match whichever display pipe the booting Mac's ADT carries.
 */
static const struct gate_staged * __init t6041_select_hdmi_stage(void)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(t6041_hdmi_candidates); i++) {
		const struct gate_staged *cand = &t6041_hdmi_candidates[i];

		if (staged_has_firmware_memory(cand->nodes[cand->nr - 1]))
			return cand;
	}
	return NULL;
}

/* Every node of @st is there and still disabled, and its processor has firmware memory. */
static bool staged_ready(const struct gate_staged *st)
{
	struct device_node *np;
	unsigned int i;

	if (!staged_firmware_memory(st->nodes[st->nr - 1]))
		return false;
	for (i = 0; i < st->nr; i++) {
		np = of_find_node_by_path(st->nodes[i]);
		if (!np) {
			staged_err("%s: no such node, nothing enabled\n", st->nodes[i]);
			return false;
		}
		if (of_device_is_available(np)) {
			staged_err("%s: already enabled, nothing changed\n", st->nodes[i]);
			of_node_put(np);
			return false;
		}
		of_node_put(np);
	}
	if (st->dt_routes) {
		struct device_node *route;
		unsigned int nr_routes = 0;

		np = staged_routes(st);
		if (!np) {
			staged_err("%s/typec-routes: no such node, nothing enabled\n",
				   st->nodes[st->nr - 1]);
			return false;
		}
		for_each_child_of_node(np, route) {
			if (of_device_is_available(route)) {
				staged_err("%pOF: already enabled, nothing changed\n", route);
				of_node_put(route);
				of_node_put(np);
				return false;
			}
			nr_routes++;
		}
		of_node_put(np);
		if (!nr_routes) {
			staged_err("%s/typec-routes: no routes, nothing enabled\n",
				   st->nodes[st->nr - 1]);
			return false;
		}
	}
	return true;
}

/*
 * The pin controller of the HDMI converter's hotplug input (the processor's
 * hdmi-hpd-gpios; the processor is the stage's last node) is a supplier the
 * chain shares, not part of the handover: on the T6040 the AOP pin controller
 * also has the USB4 routers' LSTX pins, and a board that enables the routers
 * enables it in its device tree. Its probe writes no pin register; each
 * consumer configures only its own pins. So it is not in the chain's
 * must-be-disabled check: already enabled it stays as it is, disabled it is
 * enabled in the chain's changeset.
 */
static int staged_enable_hpd_supplier(struct of_changeset *cs, const struct gate_staged *st)
{
	struct device_node *dcp, *np;
	int ret = 0;

	dcp = of_find_node_by_path(st->nodes[st->nr - 1]);
	np = dcp ? of_parse_phandle(dcp, "hdmi-hpd-gpios", 0) : NULL;
	of_node_put(dcp);
	if (np && !of_device_is_available(np))
		ret = of_changeset_update_prop_string(cs, np, "status", "okay");
	of_node_put(np);
	return ret;
}

/* Enable @st's nodes and put its display DART into the display subsystem's iommus. */
static int staged_apply(const struct gate_staged *st, struct device_node *display)
{
	bool hdmi_only = st == &t6041_stages[STAGED_HDMI] && !staged_stage_on(STAGED_USBC) &&
			 staged_dcp_has_muxes(st);
	struct device_node *np;
	struct of_changeset *cs;
	unsigned int i;
	int ret;

	cs = kzalloc(sizeof(*cs), GFP_KERNEL);
	if (!cs)
		return -ENOMEM;
	of_changeset_init(cs);

	np = of_find_node_by_path(st->dart);
	ret = np ? __gate_iommus_append(cs, display, np, true) : -ENODEV;
	of_node_put(np);
	if (!ret)
		ret = staged_enable_hpd_supplier(cs, st);
	for (i = 0; !ret && i < st->nr; i++) {
		if (staged_is_dcp(st->nodes[i]) || staged_is_route(st->nodes[i]))
			continue;
		np = of_find_node_by_path(st->nodes[i]);
		ret = np ? of_changeset_update_prop_string(cs, np, "status", "okay") : -ENODEV;
		of_node_put(np);
	}
	/* The Type-C crossbars the HDMI processor's mux-controls name. */
	for (i = 0; !ret && hdmi_only && i < ARRAY_SIZE(t6041_hdmi_only_muxes); i++) {
		np = of_find_node_by_path(t6041_hdmi_only_muxes[i]);
		ret = np ? of_changeset_update_prop_string(cs, np, "status", "okay") : -ENODEV;
		of_node_put(np);
	}
	if (!ret)
		ret = of_changeset_apply(cs);
	if (ret) {
		of_changeset_destroy(cs);
		kfree(cs);
	}
	/* Applied, it stays: the live tree refers to it. */
	return ret;
}

#define STAGED_PMP_WAIT_MS 20000

/* A tether boot reserves ATC0 for the debug link. Its DP PHY is disabled,
 * so exposing a route@0 would make its DCP (dcpext1, or the dcpext0 hybrid)
 * defer on that missing supplier and take the usable ATC1/2 display routes
 * (and dcpext0's HDMI) down with it.
 */
static bool staged_route_phy_available(struct device_node *route)
{
	struct device_node *routes, *dcp;
	struct of_phandle_args phy;
	char name[16];
	u32 index;
	int match;
	bool available = false;

	if (of_property_read_u32(route, "reg", &index))
		return false;
	routes = of_get_parent(route);
	dcp = routes ? of_get_parent(routes) : NULL;
	of_node_put(routes);
	if (!dcp)
		return false;
	/* The fabric takes a route's PHY by name ("typecN"), not by position. */
	snprintf(name, sizeof(name), "typec%u", index);
	match = of_property_match_string(dcp, "phy-names", name);
	if (match >= 0)
		index = match;
	if (!of_parse_phandle_with_args(dcp, "phys", "#phy-cells", index, &phy)) {
		available = of_device_is_available(phy.np);
		of_node_put(phy.np);
	}
	of_node_put(dcp);
	return available;
}

/* Set the status of the processors (externals) or the routes, and the display subsystem, in one changeset. */
static int staged_set(struct device_node *display, bool dcps, const char *dcp_status, bool routes,
		    const char *route_status, const char *display_status)
{
	struct device_node *np;
	struct of_changeset *cs;
	unsigned int i, j;
	int ret = 0;

	cs = kzalloc(sizeof(*cs), GFP_KERNEL);
	if (!cs)
		return -ENOMEM;
	of_changeset_init(cs);
	for (i = 0; !ret && i < ARRAY_SIZE(t6041_stages); i++)
		for (j = 0; !ret && j < t6041_stages[i].nr; j++) {
			const char *path = t6041_stages[i].nodes[j];

			if (!(dcps && staged_is_dcp(path)) && !(routes && staged_is_route(path)))
				continue;
			if (!staged_path_on(i, path))
				continue;
			np = of_find_node_by_path(path);
			if (np && staged_is_route(path) && route_status &&
			    !strcmp(route_status, "okay") && !staged_route_phy_available(np)) {
				staged_info("%s remains disabled: DP PHY unavailable\n", path);
				of_node_put(np);
				continue;
			}
			ret = np ? of_changeset_update_prop_string(cs, np, "status",
								   staged_is_dcp(path) ? dcp_status :
								   route_status) : -ENODEV;
			of_node_put(np);
		}
	if (!ret && display_status)
		ret = of_changeset_update_prop_string(cs, display, "status", display_status);
	if (!ret)
		ret = of_changeset_apply(cs);
	if (ret) {
		of_changeset_destroy(cs);
		kfree(cs);
	}
	return ret;
}

/*
 * The Type-C core passes over a mode switch inside a disabled node, so a port
 * controller that probes before dcpext1 is enabled only takes the USB muxes.
 * Taking the display ones afterwards means probing it again, and that tears
 * its USB host down while the devices behind it are being enumerated. Instead,
 * each port controller wired to a route waits for the processor that registers
 * the route: a supplier link from the controller to that processor makes it
 * probe once, when it can take every mux it is wired to.
 *
 * The device link that fw_devlink makes of it is a managed one, and has to
 * be. A port controller holds one mux handle for all of its muxes, and once
 * one of them is unregistered every later transaction on that handle fails
 * with -ENODEV, the USB and safe states included. So a processor that is
 * unbound takes its port controllers with it, and they probe again when it
 * is bound again, instead of staying bound to ports they cannot switch.
 *
 * The deferred probe timeout cannot reorder this. Until the processor has a
 * device the wait is a fwnode link, which the timeout leaves alone. The
 * device is created with its node enabled, so a controller that the timeout
 * lets go before the processor binds finds the routes not yet registered and
 * defers in the Type-C core, which never gives up on a mux. A processor that
 * gives up on its routes disables them (dcp_typec_routes_disable()), and its
 * controllers then probe without them.
 *
 * The wait ends at STAGED_PMP_WAIT_MS, PMP or not: USB must work while the
 * PMP driver is still on an encrypted root, behind its passphrase prompt.
 * The routes are disabled again and the controllers probe with the USB
 * muxes only. A PMP that binds later enables the routes again, together with
 * the processors. Once every processor that still has an enabled route is
 * bound, so that every route mode switch is registered, staged_take_routes()
 * gives each released controller that is still wired to an enabled route
 * the managed link it would have had, and probes it again, and only those.
 * That takes their USB hosts down once, after the PMP has bound, and the
 * devices behind them enumerate again. A controller whose routes its
 * processor gave up on keeps its USB-only probe.
 */

/* A port controller and the processor whose routes it is wired to. */
struct staged_port_ctrl {
	struct fwnode_handle *ctrl, *dcp;
};

/* Guards the port controller lists, staged_routes_off and staged_late's writers. */
static DEFINE_MUTEX(staged_lock);
/* Held by a fwnode link until the processors are bound or the deadline. */
static struct staged_port_ctrl staged_held[ARRAY_SIZE(t6041_usbc_nodes)];
static unsigned int staged_nr_held;
/* Let go at the deadline with the USB muxes only, for a late power-up. */
static struct staged_port_ctrl staged_released[ARRAY_SIZE(t6041_usbc_nodes)];
static unsigned int staged_nr_released;
static bool staged_routes_off;	/* the deadline disabled the routes */
static bool staged_late;	/* a late power-up waits for the processors */

/* The port controller wired to a route (the parent of the connector at its far end). */
static struct device_node *staged_route_port_ctrl(struct device_node *route)
{
	struct device_node *ep, *connector, *ctrl;

	ep = of_graph_get_next_endpoint(route, NULL);
	connector = ep ? of_graph_get_remote_port_parent(ep) : NULL;
	ctrl = connector ? of_get_parent(connector) : NULL;
	of_node_put(connector);
	of_node_put(ep);
	return ctrl;
}

static void __init staged_hold_port_controllers(void)
{
	struct device_node *route, *routes, *dcp, *ctrl;
	unsigned int i, k;

	/* Only dcpext1's routes are held for; without its chain nothing waits. */
	if (!staged_stage_on(STAGED_USBC))
		return;

	for (i = 0; i < ARRAY_SIZE(t6041_usbc_nodes); i++) {
		if (!staged_is_route(t6041_usbc_nodes[i]))
			continue;
		route = of_find_node_by_path(t6041_usbc_nodes[i]);
		if (!route)
			continue;
		routes = of_get_parent(route);
		dcp = routes ? of_get_parent(routes) : NULL;
		ctrl = staged_route_port_ctrl(route);
		of_node_put(routes);
		of_node_put(route);
		for (k = 0; ctrl && k < staged_nr_held; k++)
			if (staged_held[k].ctrl == of_fwnode_handle(ctrl))
				break;
		/*
		 * A disabled port controller never gets a device: a link from it
		 * would land on its bound bus controller as a sync-state-only
		 * link, which the device core refuses.
		 */
		if (ctrl && dcp && k == staged_nr_held && of_device_is_available(ctrl) &&
		    !fwnode_link_add(of_fwnode_handle(ctrl), of_fwnode_handle(dcp), 0)) {
			staged_held[k].ctrl = fwnode_handle_get(of_fwnode_handle(ctrl));
			staged_held[k].dcp = fwnode_handle_get(of_fwnode_handle(dcp));
			staged_nr_held++;
		}
		of_node_put(dcp);
		of_node_put(ctrl);
	}
}

static void staged_forget(struct staged_port_ctrl *list, unsigned int *nr)
{
	while (*nr) {
		struct staged_port_ctrl *pc = &list[--*nr];

		fwnode_handle_put(pc->dcp);
		fwnode_handle_put(pc->ctrl);
	}
}

/*
 * The processors are not on (yet): drop the wait, so that the port
 * controllers probe now, with the USB muxes only, and keep them for a late
 * power-up. By this time the controllers' other suppliers are device links;
 * what is left are links to nodes without a device.
 */
static void staged_release_port_controllers(void)
{
	struct device *dev;

	lockdep_assert_held(&staged_lock);
	while (staged_nr_held) {
		struct staged_port_ctrl *pc = &staged_held[--staged_nr_held];

		fwnode_links_purge(pc->ctrl);
		dev = get_device(READ_ONCE(pc->ctrl->dev));
		if (dev && !READ_ONCE(dev->driver) && device_attach(dev) < 0)
			dev_err(dev, "probe without the display routes failed\n");
		put_device(dev);
		staged_released[staged_nr_released++] = *pc;
	}
}

/* @ctrl is wired to a route of dcpext1 that is still enabled. */
static bool staged_ctrl_routed(struct fwnode_handle *ctrl)
{
	struct device_node *route, *np;
	bool routed = false;
	unsigned int i;

	for (i = 0; !routed && i < ARRAY_SIZE(t6041_usbc_nodes); i++) {
		if (!staged_is_route(t6041_usbc_nodes[i]))
			continue;
		route = of_find_node_by_path(t6041_usbc_nodes[i]);
		np = route && of_device_is_available(route) ? staged_route_port_ctrl(route) : NULL;
		routed = np && of_fwnode_handle(np) == ctrl;
		of_node_put(np);
		of_node_put(route);
	}
	return routed;
}

static struct device_node *staged_dcps[ARRAY_SIZE(t6041_stages)];

/* Every processor with an enabled route is bound: all route mode switches are registered. */
static bool staged_processors_bound(void)
{
	struct device_node *routes, *route;
	struct device *dev;
	bool bound = true;
	unsigned int i;

	for (i = 0; bound && i < ARRAY_SIZE(staged_dcps); i++) {
		routes = of_get_child_by_name(staged_dcps[i], "typec-routes");
		route = routes ? of_get_next_available_child(routes, NULL) : NULL;
		dev = route ? READ_ONCE(staged_dcps[i]->fwnode.dev) : NULL;
		bound = !route || (dev && device_is_bound(dev));
		of_node_put(route);
		of_node_put(routes);
	}
	return bound;
}

/* After a late power-up: the released port controllers take the display routes. */
static void staged_take_routes(struct work_struct *work)
{
	struct device *ctrl, *dcp;
	unsigned int n = 0;

	mutex_lock(&staged_lock);
	if (!staged_late || !staged_processors_bound()) {
		mutex_unlock(&staged_lock);
		return;
	}
	WRITE_ONCE(staged_late, false);
	while (staged_nr_released) {
		struct staged_port_ctrl *pc = &staged_released[--staged_nr_released];

		ctrl = get_device(READ_ONCE(pc->ctrl->dev));
		dcp = get_device(READ_ONCE(pc->dcp->dev));
		if (ctrl && dcp && staged_ctrl_routed(pc->ctrl)) {
			/* What fw_devlink makes of a held controller's fwnode link. */
			if (!device_link_add(ctrl, dcp, DL_FLAG_AUTOPROBE_CONSUMER))
				dev_warn(ctrl, "no link to %s, keeping the USB muxes only\n",
					 dev_name(dcp));
			else if (device_reprobe(ctrl))
				dev_err(ctrl, "probe with the display routes failed\n");
			else
				n++;
		}
		put_device(dcp);
		put_device(ctrl);
		fwnode_handle_put(pc->dcp);
		fwnode_handle_put(pc->ctrl);
	}
	mutex_unlock(&staged_lock);
	if (n)
		staged_info("%u Type-C port controllers probed again with the display routes\n", n);
}
static DECLARE_WORK(staged_take_routes_work, staged_take_routes);

/*
 * Where the power-up is. Only staged_move() changes it, so each step is
 * taken once: the first of the PMP's bind, its failure and, before either,
 * the deadline wins.
 */
enum staged_state {
	STAGED_WAITING,		/* routes on, port controllers held, display subsystem off */
	STAGED_RELEASED,	/* past the deadline: routes off, port controllers on USB only */
	STAGED_STARTED,		/* the PMP is bound: the power-up runs or has run */
	STAGED_FALLBACK,	/* internal panel only, for the rest of the boot */
};

enum staged_event {
	STAGED_PMP_BOUND,
	STAGED_DEADLINE,
	STAGED_PMP_FAILED,
};

static enum staged_state staged_next(enum staged_state state, enum staged_event event)
{
	if (state != STAGED_WAITING && state != STAGED_RELEASED)
		return state;
	switch (event) {
	case STAGED_PMP_BOUND:
		return STAGED_STARTED;
	case STAGED_DEADLINE:
		return STAGED_RELEASED;
	case STAGED_PMP_FAILED:
		return STAGED_FALLBACK;
	}
	return state;
}

static struct device_node *staged_display;
static struct device_node *staged_pmp;
static atomic_t staged_state = ATOMIC_INIT(STAGED_WAITING);
static atomic_t staged_pmp_tried = ATOMIC_INIT(0);

/* Take the step @event leads to; false if it leads nowhere from here. */
static bool staged_move(enum staged_event event)
{
	int from = atomic_read(&staged_state);
	int to;

	do {
		to = staged_next(from, event);
		if (to == from)
			return false;
	} while (!atomic_try_cmpxchg(&staged_state, &from, to));
	return true;
}

/* Internal panel only: the routes go again, so the port controllers probe without mode switches. */
static void staged_fallback(const char *why)
{
	int ret = staged_set(staged_display, false, NULL, true, "disabled", "okay");

	atomic_set(&staged_state, STAGED_FALLBACK);
	staged_err("%s: external displays stay off, internal panel only (%d)\n", why, ret);
	mutex_lock(&staged_lock);
	WRITE_ONCE(staged_late, false);
	staged_release_port_controllers();
	staged_forget(staged_released, &staged_nr_released);
	mutex_unlock(&staged_lock);
}

/*
 * A processor that finds its crossbar or DP PHY without a driver is given up
 * for good (the deferred probe timeout is 0 here), and those drivers are
 * modules that load only once the stage has created their devices. Wait until
 * every such device of the enabled infrastructure has its driver. Returns the
 * first path still without one, or NULL.
 */
static const char *staged_unbound_infra(void)
{
	unsigned int i, j;

	for (i = 0; i < ARRAY_SIZE(t6041_stages); i++)
		for (j = 0; staged_stage_on(i) && j < t6041_stages[i].nr; j++) {
			const char *path = t6041_stages[i].nodes[j];
			struct device_node *np;
			struct device *dev;

			/* Power domains are the genpd core's to wait for; the modules are the point here. */
			if (staged_is_dcp(path) || staged_is_route(path) ||
			    !strncmp(path, "/power-management@", 18))
				continue;
			np = of_find_node_by_path(path);
			dev = np ? READ_ONCE(np->fwnode.dev) : NULL;
			of_node_put(np);
			if (dev && !READ_ONCE(dev->driver))
				return path;
		}
	return NULL;
}

#define STAGED_DRIVER_WAIT_MS 10000

static void staged_wait_for_drivers(void)
{
	const char *path = NULL;
	unsigned int tries;

	for (tries = 0; tries < STAGED_DRIVER_WAIT_MS / 10; tries++) {
		path = staged_unbound_infra();
		if (!path)
			return;
		msleep(10);
	}
	staged_warn("%s has no driver after " __stringify(STAGED_DRIVER_WAIT_MS) " ms, enabling the processors anyway\n",
		path);
}

static void staged_timeout(struct work_struct *work);
static DECLARE_DELAYED_WORK(staged_timeout_work, staged_timeout);

static void staged_power_up(struct work_struct *work)
{
	unsigned int i;
	bool late;
	int ret = 0;

	/* Let a deadline that is letting the port controllers go finish first. */
	cancel_delayed_work_sync(&staged_timeout_work);
	mutex_lock(&staged_lock);
	late = staged_routes_off || staged_nr_released;
	WRITE_ONCE(staged_late, late);
	mutex_unlock(&staged_lock);

	for (i = 0; !ret && i < ARRAY_SIZE(t6041_stages); i++) {
		if (!staged_stage_on(i))
			continue;
		ret = staged_apply(&t6041_stages[i], staged_display);
		if (!ret)
			staged_info("stage %u enabled\n", i);
	}
	if (!ret)
		staged_wait_for_drivers();
	/*
	 * Both processors and the display subsystem together: the master binds
	 * once, with all DCPs. Past the deadline the routes come back in the
	 * same changeset, so each processor finds them when it probes.
	 */
	if (!ret)
		ret = staged_set(staged_display, true, "okay", late, "okay", "okay");
	if (ret) {
		staged_fallback("could not enable the external displays");
		return;
	}
	staged_info("processors and display subsystem enabled\n");
	mutex_lock(&staged_lock);
	staged_routes_off = false;
	/* Held ones probe through their supplier links. */
	staged_forget(staged_held, &staged_nr_held);
	mutex_unlock(&staged_lock);
	if (late)
		queue_work(system_long_wq, &staged_take_routes_work);
}
static DECLARE_WORK(staged_power_up_work, staged_power_up);

/* The PMP's probe failed, as a deferral's does too, and it is neither bound nor probing now. */
static bool staged_pmp_failed(void)
{
	struct platform_device *pdev;
	bool failed;

	if (!atomic_read(&staged_pmp_tried))
		return false;
	pdev = of_find_device_by_node(staged_pmp);
	failed = pdev && !READ_ONCE(pdev->dev.driver);
	platform_device_put(pdev);
	return failed;
}

static void staged_timeout(struct work_struct *work)
{
	int ret;

	if (staged_pmp_failed() && staged_move(STAGED_PMP_FAILED)) {
		staged_fallback("the PMP did not bind");
		return;
	}
	if (!staged_move(STAGED_DEADLINE))
		return;
	mutex_lock(&staged_lock);
	ret = staged_set(staged_display, false, NULL, true, "disabled", NULL);
	staged_routes_off = !ret;
	staged_release_port_controllers();
	mutex_unlock(&staged_lock);
	staged_info("no PMP within " __stringify(STAGED_PMP_WAIT_MS) " ms: Type-C ports on USB only, external displays wait for it (%d)\n",
		    ret);
}

static bool staged_is_processor(const struct device_node *np)
{
	unsigned int i;

	for (i = 0; np && i < ARRAY_SIZE(staged_dcps); i++)
		if (np == staged_dcps[i])
			return true;
	return false;
}

/*
 * The PMP's driver is bound: DISPEXT can be acknowledged now, before or after
 * the deadline. A failed probe of the PMP (a deferral too) past the deadline
 * gives it STAGED_PMP_WAIT_MS more before the internal panel fallback; before
 * the deadline, the deadline decides. After a late power-up, each processor's
 * probe may be the last the port controllers wait for.
 */
static int staged_bus_notify(struct notifier_block *nb, unsigned long action, void *data)
{
	struct device *dev = data;

	if (action != BUS_NOTIFY_BOUND_DRIVER && action != BUS_NOTIFY_DRIVER_NOT_BOUND)
		return NOTIFY_DONE;
	if (dev->of_node == staged_pmp) {
		if (action == BUS_NOTIFY_BOUND_DRIVER) {
			if (!staged_move(STAGED_PMP_BOUND))
				return NOTIFY_DONE;
			cancel_delayed_work(&staged_timeout_work);
			queue_work(system_long_wq, &staged_power_up_work);
			return NOTIFY_OK;
		}
		atomic_set(&staged_pmp_tried, 1);
		if (atomic_read(&staged_state) == STAGED_RELEASED)
			schedule_delayed_work(&staged_timeout_work,
					      msecs_to_jiffies(STAGED_PMP_WAIT_MS));
		return NOTIFY_DONE;
	}
	if (READ_ONCE(staged_late) && staged_is_processor(dev->of_node))
		queue_work(system_long_wq, &staged_take_routes_work);
	return NOTIFY_DONE;
}
static struct notifier_block staged_nb = { .notifier_call = staged_bus_notify };

static void __init gate_t6041_staged(void)
{
	const struct gate_staged *hdmi;
	struct device_node *np;
	unsigned int i;
	int ret;

	staged_prefix = gate_soc->prefix;

	hdmi = t6041_select_hdmi_stage();
	if (hdmi)
		t6041_stages[STAGED_HDMI] = *hdmi;

	/* A board that describes the LPDPTX PHY has its HDMI port behind it, not behind ATC3. */
	np = of_find_node_by_path(T6041_LPDPTX_PHY);
	if (np)
		t6041_stages[STAGED_HDMI] = (struct gate_staged){
			"/iommu@3a2300000", t6041_lpdptx_hdmi_nodes,
			ARRAY_SIZE(t6041_lpdptx_hdmi_nodes) };
	of_node_put(np);

	/*
	 * Each chain must be all there and disabled, with firmware memory,
	 * before anything of it is changed; a chain that is not stays as it is
	 * and does not keep the other one off.
	 */
	for (i = 0; i < ARRAY_SIZE(t6041_stages); i++) {
		if (i == STAGED_USBC2) {
			const char *dcp2 = t6041_stages[i].nodes[t6041_stages[i].nr - 1];
			bool usbc2;

			/*
			 * The second USB-C chain shares FAB7_SOC and the ATC0-2
			 * crossbars with STAGED_USBC; on boards whose dcpext2 is
			 * wired for HDMI (J614s) or absent (J616s), leave it alone.
			 */
			if (!staged_stage_on(STAGED_USBC))
				continue;
			np = of_find_node_by_path(dcp2);
			usbc2 = np &&
				of_property_match_string(np, "apple,connector-type", "USB-C") >= 0;
			of_node_put(np);
			if (!usbc2)
				continue;
		}
		if (staged_ready(&t6041_stages[i]))
			__set_bit(i, &staged_on);
	}
	if (!staged_on)
		return;
	if (!staged_stage_on(STAGED_USBC))
		staged_info("Type-C chain not handed over: HDMI only, HDMI Type-C routes stay disabled\n");
	else if (!staged_stage_on(STAGED_HDMI))
		staged_info("HDMI chain not handed over: Type-C displays only\n");
	staged_display = of_find_node_by_path("/display-subsystem");
	staged_pmp = of_find_node_by_path("/pmp@500700000");
	if (!staged_display || !staged_pmp || !of_device_is_available(staged_display) ||
	    !of_device_is_available(staged_pmp)) {
		staged_err("no display subsystem or PMP, nothing enabled\n");
		return;
	}
	/* staged_ready() found them. */
	for (i = 0; i < ARRAY_SIZE(t6041_stages); i++) {
		const struct gate_staged *st = &t6041_stages[i];

		if (staged_stage_on(i))
			staged_dcps[i] = of_find_node_by_path(st->nodes[st->nr - 1]);
	}

	/* No device exists yet: routes on, display subsystem held back until the power-up. */
	ret = staged_set(staged_display, false, NULL, true, "okay", "disabled");
	if (ret) {
		staged_err("could not prepare the tree: %d, nothing enabled\n", ret);
		return;
	}
	staged_hold_port_controllers();
	ret = bus_register_notifier(&platform_bus_type, &staged_nb);
	if (ret) {
		staged_fallback("no bus notifier");
		return;
	}
	schedule_delayed_work(&staged_timeout_work, msecs_to_jiffies(STAGED_PMP_WAIT_MS));
	staged_info("routes enabled, waiting for the PMP\n");
}

static void __init gate_t6041_run(void)
{
	if (IS_ENABLED(CONFIG_VIDEO) && video_firmware_drivers_only())
		return;
	gate_t6041_internal();
	gate_t6041_staged();
}

/*
 * J616c's external chains. No PMP, so no DISPEXT power domain is described and
 * nothing is requested or waited for: the domains are on as iBoot left them.
 */
static const char *const t6041_max_hdmi_nodes[] = {
	/* ATC3 power, PHY, crossbar, DARTs, mailbox, dcpext0 */
	"/power-management@502800000/power-controller@408",
	"/power-management@508300000/power-controller@e0",
	"/power-management@508300000/power-controller@168",
	"/power-management@508300000/power-controller@b8",
	"/power-management@508300000/power-controller@148",
	"/mailbox@39b148000",
	"/phy@39aa90000",
	"/mux@39b24c000",
	"/iommu@3a2340000",
	"/iommu@3a2300000",
	"/mailbox@3a2e08000",
	"/dcp@3a2e00000",
};

static const char *const t6041_max_usbc_nodes[] = {
	/*
	 * ATC0-2 crossbars, DARTs, mailbox, a route per port, dcpext1, as the
	 * M4 Pro's. The ATC mailboxes are the PHYs', on for USB3 whatever the
	 * display does.
	 */
	"/mux@38324c000",
	"/mux@38b24c000",
	"/mux@39324c000",
	"/iommu@602340000",
	"/iommu@602300000",
	"/mailbox@602e08000",
	"/dcp@602e00000/typec-routes/route@0",
	"/dcp@602e00000/typec-routes/route@1",
	"/dcp@602e00000/typec-routes/route@2",
	"/dcp@602e00000",
};

/*
 * The second USB-C processor of the J614c/J616c: DARTs, mailbox, a route per
 * port, dcpext2. It shares the ATC0-2 crossbars with dcpext1, whose chain
 * enables them, so they are not part of this one.
 */
static const char *const t6041_max_usbc2_nodes[] = {
	"/iommu@606340000",
	"/iommu@606300000",
	"/mailbox@606e08000",
	"/dcp@606e00000/typec-routes/route@0",
	"/dcp@606e00000/typec-routes/route@1",
	"/dcp@606e00000/typec-routes/route@2",
	"/dcp@606e00000",
};

/*
 * The third USB-C processor of the M4 Max boards, dcpext3, as dcpext2's chain.
 * Its routes are the ones the device tree gives it, one per Type-C port: three
 * on the J614c/J616c, four on the J575c.
 */
static const char *const t6041_max_usbc3_nodes[] = {
	"/iommu@306340000",
	"/iommu@306300000",
	"/mailbox@306e08000",
	"/dcp@306e00000",
};

static const struct gate_staged t6041_max_stages[] = {
	{ "/iommu@3a2300000", t6041_max_hdmi_nodes, ARRAY_SIZE(t6041_max_hdmi_nodes) },
	{ "/iommu@602300000", t6041_max_usbc_nodes, ARRAY_SIZE(t6041_max_usbc_nodes) },
	{ "/iommu@606300000", t6041_max_usbc2_nodes, ARRAY_SIZE(t6041_max_usbc2_nodes) },
	{ "/iommu@306300000", t6041_max_usbc3_nodes, ARRAY_SIZE(t6041_max_usbc3_nodes), true },
};

/*
 * The J575c's USB-C chain: the crossbars of its four back Type-C ports
 * (ATC0-3), DARTs, mailbox, a route per port, dcpext1. The ports are also
 * USB3 ports, so the device tree enables the ATC PHYs' coprocessor
 * mailboxes, as the M4 Pro boards do: they are not part of the chain here.
 */
static const char *const t6041_j575c_usbc_nodes[] = {
	"/mux@38324c000",
	"/mux@38b24c000",
	"/mux@39324c000",
	"/mux@39b24c000",
	"/iommu@602340000",
	"/iommu@602300000",
	"/mailbox@602e08000",
	"/dcp@602e00000/typec-routes/route@0",
	"/dcp@602e00000/typec-routes/route@1",
	"/dcp@602e00000/typec-routes/route@2",
	"/dcp@602e00000/typec-routes/route@3",
	"/dcp@602e00000",
};

static const struct gate_staged t6041_j575c_usbc = {
	"/iommu@602300000", t6041_j575c_usbc_nodes, ARRAY_SIZE(t6041_j575c_usbc_nodes),
};

/*
 * The J575c's second USB-C processor, as the J614c/J616c's, with a route to
 * the fourth port too. It shares the crossbars with dcpext1's chain.
 */
static const char *const t6041_j575c_usbc2_nodes[] = {
	"/iommu@606340000",
	"/iommu@606300000",
	"/mailbox@606e08000",
	"/dcp@606e00000/typec-routes/route@0",
	"/dcp@606e00000/typec-routes/route@1",
	"/dcp@606e00000/typec-routes/route@2",
	"/dcp@606e00000/typec-routes/route@3",
	"/dcp@606e00000",
};

static const struct gate_staged t6041_j575c_usbc2 = {
	"/iommu@606300000", t6041_j575c_usbc2_nodes, ARRAY_SIZE(t6041_j575c_usbc2_nodes),
};

/*
 * The J575c's HDMI chain. Its ATC3 is a USB-C port, and its HDMI port runs
 * through the LPDPTX PHY instead (t604x-j575-j773-hdmi.dtsi): that PHY's power,
 * the PHY, then dcpext0's chain.
 */
static const char *const t6041_j575c_hdmi_nodes[] = {
	"/power-management@502280000/power-controller@360",
	"/phy@51c200000",
	"/iommu@3a2340000",
	"/iommu@3a2300000",
	"/mailbox@3a2e08000",
	"/dcp@3a2e00000",
};

static const struct gate_staged t6041_j575c_hdmi = {
	"/iommu@3a2300000", t6041_j575c_hdmi_nodes, ARRAY_SIZE(t6041_j575c_hdmi_nodes),
};

static const struct gate_staged *t6041_max_stage(unsigned int i)
{
	if (i == 0 && of_machine_is_compatible("apple,j575c"))
		return &t6041_j575c_hdmi;
	if (i == 1 && of_machine_is_compatible("apple,j575c"))
		return &t6041_j575c_usbc;
	if (i == 2 && of_machine_is_compatible("apple,j575c"))
		return &t6041_j575c_usbc2;
	return &t6041_max_stages[i];
}

/* Applied, they stay: the live tree refers to them. Only the KUnit test reverts them. */
static struct of_changeset t6041_max_cs[ARRAY_SIZE(t6041_max_stages)];

/*
 * Whether @np needs a power domain that stays disabled: neither enabled nor one of the nodes
 * stage @st enables.
 */
static bool __init t6041_max_needs_off_domain(const struct gate_staged *st, struct device_node *np)
{
	struct of_phandle_args args;
	bool off = false;
	unsigned int n;
	int i;

	for (i = 0; !off && !of_parse_phandle_with_args(np, "power-domains", "#power-domain-cells",
							i, &args); i++) {
		off = !of_device_is_available(args.np);
		for (n = 0; off && n < st->nr; n++) {
			struct device_node *dn = of_find_node_by_path(st->nodes[n]);

			off = dn != args.np;
			of_node_put(dn);
		}
		of_node_put(args.np);
	}
	return off;
}

/* Enable each typec-routes child of @st's processor in @cs, if @st takes its routes from the DT. */
static int __init t6041_max_enable_routes(struct of_changeset *cs, const struct gate_staged *st)
{
	struct device_node *routes, *route;
	unsigned int nr_routes = 0;
	int ret = 0;

	if (!st->dt_routes)
		return 0;
	routes = staged_routes(st);
	if (!routes)
		return -ENODEV;
	for_each_child_of_node(routes, route) {
		ret = of_changeset_update_prop_string(cs, route, "status", "okay");
		if (ret) {
			of_node_put(route);
			break;
		}
		nr_routes++;
	}
	of_node_put(routes);
	if (!ret && !nr_routes)
		return -ENODEV;
	return ret;
}

/*
 * Enable every node of stage @i and put its display DART into the display subsystem's iommus.
 * The in-tree trees give the chains no DISPEXT power domain: they are on as iBoot left them. A
 * tree that does describe them (the J616c's bring-up EL2 tree: dispextN_fe, and PMP report
 * entries above them, all disabled) loses the property on the chain's nodes here, or each
 * device would wait for a domain provider that never comes and give up at the deferred probe
 * timeout, and the display subsystem with them.
 */
static int __init t6041_max_apply(unsigned int i, struct device_node *display)
{
	const struct gate_staged *st = t6041_max_stage(i);
	struct of_changeset *cs = &t6041_max_cs[i];
	struct device_node *np;
	unsigned int n;
	int ret;

	of_changeset_init(cs);
	np = of_find_node_by_path(st->dart);
	ret = np ? gate_iommus_append(cs, display, np) : -ENODEV;
	of_node_put(np);
	if (!ret)
		ret = staged_enable_hpd_supplier(cs, st);
	for (n = 0; !ret && n < st->nr; n++) {
		/* The routes go in just before their processor, the last node. */
		if (n == st->nr - 1)
			ret = t6041_max_enable_routes(cs, st);
		if (ret)
			break;
		np = of_find_node_by_path(st->nodes[n]);
		ret = np ? of_changeset_update_prop_string(cs, np, "status", "okay") : -ENODEV;
		if (!ret && t6041_max_needs_off_domain(st, np))
			ret = of_changeset_remove_property(cs, np,
							   of_find_property(np, "power-domains", NULL));
		of_node_put(np);
	}
	if (!ret)
		ret = of_changeset_apply(cs);
	if (ret)
		of_changeset_destroy(cs);
	return ret;
}

static bool __init gate_t6041_v27_unapproved(const struct device_node *np,
					     bool external)
{
	u32 compat[3];

	if (!np ||
	    of_property_count_u32_elems(np, "apple,firmware-compat") !=
		    ARRAY_SIZE(compat) ||
	    of_property_read_u32_array(np, "apple,firmware-compat",
				       compat, ARRAY_SIZE(compat)) ||
	    compat[0] != 27)
		return false;

	return external ? !apple_t6041_dcpext_v27_2(np) :
			  !apple_t6041_dcp_v27_2(np);
}

/*
 * The internal display first, as on the M4 Pro: an accepted handoff enables
 * the display subsystem with the DCP. Then each external chain is enabled in
 * one changeset, once its processor has firmware memory. A chain that has
 * none, or is not all there and disabled (a boot loader that enabled it
 * itself), stays as it is, and the other chain does not depend on it. The
 * chains need the display subsystem enabled, by the handoff or by the boot
 * loader, and only add their DARTs to it: its status is not written here.
 */
static void __init gate_t6041_max_run(void)
{
	struct device_node *display, *internal;
	unsigned int i;
	int ret;

	if (IS_ENABLED(CONFIG_VIDEO) && video_firmware_drivers_only())
		return;

	gate_t6041_internal();
	staged_prefix = gate_soc->prefix;
	display = of_find_node_by_path("/display-subsystem");
	if (!display) {
		staged_err("no display subsystem, nothing enabled\n");
		return;
	}
	if (!of_device_is_available(display)) {
		staged_info("display subsystem not enabled, external displays left off\n");
		of_node_put(display);
		return;
	}
	/*
	 * T6041 external display processors support the desktop 26.x firmware
	 * and the pinned 27.2 (26B123) firmware-27 image; leave external chains
	 * disabled on any unapproved firmware-27 build.
	 */
	internal = of_find_node_by_path("dcp");
	if (!internal)
		internal = of_find_compatible_node(NULL, NULL, gate_soc->dcp_compat);
	if (gate_t6041_v27_unapproved(internal, false)) {
		staged_info("unapproved firmware 27 on internal dcp, external displays left off\n");
		of_node_put(internal);
		of_node_put(display);
		return;
	}
	of_node_put(internal);
	for (i = 0; i < ARRAY_SIZE(t6041_max_stages); i++) {
		const struct gate_staged *st = t6041_max_stage(i);
		const char *dcp = st->nodes[st->nr - 1];
		struct device_node *ext;

		if (!staged_ready(st))
			continue;
		ext = of_find_node_by_path(dcp);
		if (gate_t6041_v27_unapproved(ext, true)) {
			staged_info("%s: unapproved firmware 27, chain left off\n", dcp);
			of_node_put(ext);
			continue;
		}
		of_node_put(ext);
		ret = t6041_max_apply(i, display);
		if (ret)
			staged_err("%s: could not enable the chain: %d\n", dcp, ret);
		else
			staged_info("%s enabled\n", dcp);
	}
	of_node_put(display);
}

/*
 * M4: the dcpext Type-C routes are disabled in the device tree,
 * as on J613, because a USB-C port controller waits for the mode switch of
 * every available route. Enable them only for a dcpext the boot loader handed
 * over (apple,t8132-dcpext-firmware-ready = 1). A handed-over dcpext that is
 * not adopted then disables them again, see dcp_platform_probe_t8132_ext().
 * Only the T8132 display driver binds a dcpext and can do that, so without it,
 * or with nomodeset, the routes stay disabled: the ports would wait for mode
 * switches that never register. Only the device tree changes here; no
 * register is touched.
 */
static void __init gate_j713_dcpext_routes(void)
{
	struct of_changeset *cs;
	struct device_node *np;
	unsigned int n = 0;
	bool has_m4 = false;
	int ret = 0;

	for_each_compatible_node(np, NULL, "apple,t8132-dcpext") {
		if (of_device_is_available(np) && apple_t8132_dcpext_m4_ready(np)) {
			has_m4 = true;
			of_node_put(np);
			break;
		}
	}
	if (!has_m4)
		return;

	if (!IS_ENABLED(CONFIG_DRM_APPLE_DCP_T8132)) {
		pr_info("apple-j713-display: dcpext Type-C routes left disabled: the T8132 display driver is not built\n");
		return;
	}
	if (IS_ENABLED(CONFIG_VIDEO) && video_firmware_drivers_only()) {
		pr_info("apple-j713-display: dcpext Type-C routes left disabled: nomodeset is on the command line\n");
		return;
	}

	cs = gate_cs_alloc();
	if (!cs)
		return;
	for_each_compatible_node(np, NULL, "apple,t8132-dcpext") {
		if (!of_device_is_available(np) || !apple_t8132_dcpext_m4_ready(np))
			continue;
		ret = gate_ext_routes(cs, np, "okay");
		if (ret) {
			of_node_put(np);
			break;
		}
		n++;
	}
	if (!ret && n)
		ret = of_changeset_apply(cs);
	if (ret)
		pr_err("apple-j713-display: dcpext Type-C routes left disabled: %d\n", ret);
	else if (n)
		pr_info("apple-j713-display: Type-C routes enabled for %u handed-over dcpext(s)\n",
			n);
	/* Applied, it stays: the live tree refers to it. */
	if (ret || !n)
		gate_cs_free(cs);
}

static bool __init gate_t8132_v27_memory(struct device_node *dcp)
{
	struct device_node *region;
	int i, n;

	/* text, data and heap first; the loader may add more after them */
	n = of_count_phandle_with_args(dcp, "memory-region", NULL);
	if (n < 3)
		return false;
	for (i = 0; i < 3; i++) {
		bool ok;

		region = of_parse_phandle(dcp, "memory-region", i);
		ok = region && of_device_is_available(region) &&
		     of_device_is_compatible(region, "apple,asc-mem");
		of_node_put(region);
		if (!ok)
			return false;
	}
	return true;
}

static bool __init gate_has_typec_routes(struct device_node *dcp)
{
	struct device_node *routes = of_get_child_by_name(dcp, "typec-routes");
	bool has = routes && of_get_child_count(routes);

	of_node_put(routes);
	return has;
}

/*
 * Every pipe scans out on the same stream. A laptop keeps its existing
 * scanout DARTs. Without the internal pipe, replace its unusable mapping
 * with exactly the DARTs of the admitted external pipes.
 */
static int __init gate_t8132_v27_display_iommus(struct of_changeset *cs,
						struct device_node *display,
						struct device_node *const *darts, unsigned int n,
						bool keep_scanout)
{
	bool present[2] = {};
	struct of_phandle_args args;
	unsigned int add = 0, i, k, nr = 0;
	struct property *old, *prop;
	__be32 *value;
	u32 sid = 0;
	int ret;

	if (n > ARRAY_SIZE(present))
		return -E2BIG;
	old = of_find_property(display, "iommus", NULL);
	if (!old)
		return -EINVAL;
	for (i = 0; !of_parse_phandle_with_args(display, "iommus", "#iommu-cells", i, &args); i++) {
		bool one_cell = args.args_count == 1;

		if (one_cell && !i)
			sid = args.args[0];
		for (k = 0; k < n; k++)
			if (keep_scanout && args.np == darts[k])
				present[k] = true;
		of_node_put(args.np);
		if (!one_cell)
			return -EINVAL;
		nr++;
	}
	/*
	 * Every entry parsed, one-cell each, and nothing after them: a
	 * malformed entry is refused, not dropped from the copy below.
	 */
	if (!nr || of_count_phandle_with_args(display, "iommus", "#iommu-cells") != (int)nr ||
	    old->length != 2 * nr * sizeof(*value))
		return -EINVAL;
	if (!keep_scanout)
		nr = 0;
	for (k = 0; k < n; k++) {
		if (!darts[k]->phandle)
			return -EINVAL;
		/* Two dcpexts never share a display DART; count each once. */
		for (i = 0; i < k; i++)
			if (darts[i] == darts[k])
				present[k] = true;
		if (!present[k])
			add++;
	}
	if (!add)
		return 0;

	prop = kzalloc_obj(*prop);
	value = kmalloc_array(2 * (nr + add), sizeof(*value), GFP_KERNEL);
	if (!prop || !value) {
		kfree(prop);
		kfree(value);
		return -ENOMEM;
	}
	memcpy(value, old->value, 2 * nr * sizeof(*value));
	for (i = 2 * nr, k = 0; k < n; k++) {
		if (present[k])
			continue;
		value[i++] = cpu_to_be32(darts[k]->phandle);
		value[i++] = cpu_to_be32(sid);
	}
	prop->name = "iommus";
	prop->length = 2 * (nr + add) * sizeof(*value);
	prop->value = value;
	ret = of_changeset_update_property(cs, display, prop);
	/*
	 * Once in the changeset, an applied or reverted update leaves it on the
	 * node's dead properties, as the of_changeset_update_prop_*() helpers do.
	 */
	if (ret) {
		kfree(prop);
		kfree(value);
	}
	return ret;
}

/*
 * A panel-less Stage 2 leaves each external chain disabled. Laptops can
 * supply an already enabled Type-C processor and providers. In both cases
 * its PIODMA and routes become usable only with the scanout domain.
 */
static int __init gate_t8132_pipe(struct of_changeset *cs, struct device_node *dcp,
				  struct device_node **scanout, bool typec, const char **reason)
{
	enum { FW_DART, DISP_DART, MBOX, PHY, PIODMA, DCP, NR_NODES };
	static const char *const missing_reasons[NR_NODES] = {
		[FW_DART] = "invalid or missing firmware DART",
		[DISP_DART] = "invalid or missing scanout DART",
		[MBOX] = "missing mailbox",
		[PHY] = "missing fixed dp-phy",
		[PIODMA] = "missing piodma",
		[DCP] = "missing dcp",
	};
	struct device_node *nodes[NR_NODES] = {};
	struct of_phandle_args args;
	bool available = of_device_is_available(dcp);
	int phy = of_property_match_string(dcp, "phy-names", "dp-phy");
	bool fixed_phy = !typec || phy >= 0;
	int i, j, ret = -ENODEV;

	if (!gate_t8132_v27_memory(dcp)) {
		*reason = "no firmware memory";
		return -ENODEV;
	}
	if (!of_property_present(dcp, "apple,clock-ids")) {
		*reason = "no firmware clocks";
		return -ENODEV;
	}
	if (fixed_phy) {
		if (available) {
			*reason = "fixed-DP processor already enabled";
			return -ENODEV;
		}
		if (phy < 0 ||
		    of_parse_phandle_with_args(dcp, "phys", "#phy-cells", phy, &args)) {
			*reason = "no fixed dp-phy";
			return -ENODEV;
		}
		nodes[PHY] = args.np;
	}
	if (of_parse_phandle_with_args(dcp, "mboxes", "#mbox-cells", 0, &args)) {
		*reason = "no mailbox";
		goto out;
	}
	nodes[MBOX] = args.np;
	nodes[DCP] = of_node_get(dcp);
	nodes[PIODMA] = of_get_child_by_name(dcp, "piodma");
	/* apple-dart mirrors locked roots for DARTs named by this clocked DCP. */
	nodes[FW_DART] = gate_target(dcp, "iommus", "#iommu-cells", 1, 23, "apple,t8132-dart");
	nodes[DISP_DART] = gate_target(nodes[PIODMA], "iommus", "#iommu-cells", 1, 16,
				       "apple,t8132-dart");

	for (i = 0; i < NR_NODES; i++) {
		/* Type-C PHYs also serve USB. Only a fixed PHY belongs to this chain. */
		if (i == PHY && !fixed_phy)
			continue;
		if (!nodes[i]) {
			*reason = missing_reasons[i];
			goto out;
		}
		if (!of_device_is_available(nodes[i]) &&
		    of_property_match_string(nodes[i], "status", "disabled") < 0) {
			*reason = "unexpected provider status";
			goto out;
		}
		/* A pre-enabled laptop pipe can still have its PIODMA disabled. */
		if (of_device_is_available(nodes[i]) != available && !(i == PIODMA && available)) {
			*reason = "mixed enabled state";
			goto out;
		}
		for (j = 0; j < i; j++)
			if (nodes[i] == nodes[j]) {
				*reason = "duplicate provider node";
				goto out;
			}
	}

	for (i = 0; i < NR_NODES; i++) {
		if (!nodes[i] || of_device_is_available(nodes[i]))
			continue;
		ret = of_changeset_update_prop_string(cs, nodes[i], "status", "okay");
		if (ret)
			goto out;
	}
	ret = typec ? gate_ext_routes(cs, dcp, "okay") : 0;
	if (!ret)
		*scanout = of_node_get(nodes[DISP_DART]);
out:
	for (i = 0; i < NR_NODES; i++)
		of_node_put(nodes[i]);
	return ret;
}

/* Build one changeset so no enabled pipe can precede its scanout mapping. */
static int __init gate_t8132_prepare(struct of_changeset *cs, struct device_node *display,
				     struct device_node *internal, bool legacy,
				     bool modeset, bool typec_driver)
{
	struct device_node *darts[2] = {};
	struct of_phandle_args args;
	/*
	 * On panel Macs (J713/J715, J604, J623/J624), aura always hands over
	 * the internal DCP when bringing up the 27.2 display stack; without an
	 * admitted internal DCP (e.g. headless J773g), disp0's scanout mapping
	 * is unusable and is replaced or retired.
	 */
	bool panel = legacy || (of_device_is_available(internal) &&
				apple_t8132_dcp_v27_2(internal));
	unsigned int n = 0, i;
	int ret = 0;

	if (!of_device_is_available(display))
		return 0;
	for_each_compatible_node_scoped(dcp, NULL, "apple,t8132-dcpext") {
		bool typec = gate_has_typec_routes(dcp);
		bool fixed_phy = of_property_match_string(dcp, "phy-names", "dp-phy") >= 0;
		bool enable_typec = typec && typec_driver;
		struct device_node *dart = NULL;
		const char *reason = NULL;

		if (!modeset || !apple_t8132_dcpext_v27_2(dcp) ||
		    (typec && !fixed_phy && !typec_driver) ||
		    (legacy && (!typec || !of_device_is_available(dcp))))
			continue;
		ret = gate_t8132_pipe(cs, dcp, &dart, enable_typec, &reason);
		if (ret == -ENODEV) {
			pr_info("apple-t8132-display: incomplete handoff for %pOF (%s)\n",
				dcp, reason ? reason : "unknown");
			ret = 0;
			continue;
		}
		if (ret)
			goto out;
		if (n == ARRAY_SIZE(darts)) {
			of_node_put(dart);
			ret = -E2BIG;
			goto out;
		}
		darts[n++] = dart;
	}
	if (n) {
		ret = gate_t8132_v27_display_iommus(cs, display, darts, n, panel);
	} else if (!panel) {
		ret = of_changeset_update_prop_string(cs, display, "status", "disabled");
		/* The parked internal processor can still own its PIODMA DART. */
		for (i = 0; !ret && !of_device_is_available(internal) &&
		     !of_parse_phandle_with_args(display, "iommus", "#iommu-cells", i, &args);
		     i++) {
			if (of_device_is_available(args.np))
				ret = of_changeset_update_prop_string(cs, args.np, "status",
								      "disabled");
			of_node_put(args.np);
		}
	}
out:
	for (i = 0; i < n; i++)
		of_node_put(darts[i]);
	return ret;
}

static void __init gate_t8132_run(void)
{
	struct device_node *display __free(device_node) =
		of_find_compatible_node(NULL, NULL, gate_t8132.display_compat);
	struct device_node *internal __free(device_node) =
		of_find_compatible_node(NULL, NULL, gate_t8132.dcp_compat);
	bool legacy = of_device_is_available(internal) &&
		      apple_t8132_dcp_m4_ready(internal);
	struct of_changeset *cs;
	bool modeset;
	int ret;

	gate_j713_dcpext_routes();
	if (!of_device_is_available(display))
		return;
	cs = gate_cs_alloc();
	if (!cs)
		return;
	modeset = IS_ENABLED(CONFIG_DRM_APPLE) &&
		  !(IS_ENABLED(CONFIG_VIDEO) && video_firmware_drivers_only());
	ret = gate_t8132_prepare(cs, display, internal, legacy, modeset,
				 IS_ENABLED(CONFIG_DRM_APPLE_DCP_T8132));
	if (ret && modeset && !legacy) {
		pr_err("apple-t8132-display: could not prepare display handoff (%d), retiring display\n",
		       ret);
		gate_cs_free(cs);
		cs = gate_cs_alloc();
		if (!cs)
			return;
		ret = gate_t8132_prepare(cs, display, internal, false, false, false);
	}
	if (!ret && !list_empty(&cs->entries))
		ret = of_changeset_apply(cs);
	if (ret)
		pr_err("apple-t8132-display: could not apply display handoff: %d\n", ret);
	if (ret || list_empty(&cs->entries))
		gate_cs_free(cs);
}

static void __init apple_display_gate_soc(void)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(gate_socs) && !gate_soc; i++)
		if (of_machine_is_compatible(gate_socs[i]->machine))
			gate_soc = gate_socs[i];
	if (!gate_soc)
		return;

	/* The exact 25G83 tree (J613; J615 experimental) has its own firmware and PMP admission gate. */
	if (of_machine_is_compatible("apple,j613") || of_machine_is_compatible("apple,j615")) {
		struct device_node *dcp = of_find_node_by_path("/soc/dcp@28ec00000");
		bool native = dcp && of_property_present(dcp, "apple,j613-25g83-profile");

		of_node_put(dcp);
		if (native)
			return;
	}

	if (gate_soc->run)
		gate_soc->run();
	else
		gate_run(IS_ENABLED(CONFIG_DRM_APPLE));
}

/* Runs before of_platform_default_populate_init() at arch_initcall_sync. */
static int __init apple_display_gate(void)
{
	apple_display_gate_soc();
	return 0;
}
arch_initcall(apple_display_gate);

#if IS_ENABLED(CONFIG_APPLE_DISPLAY_GATE_KUNIT_TEST)
#include "display-gate-test.c"
#endif
