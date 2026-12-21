#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Exercise pcie-apple hibernation freeze/thaw/restore callbacks and cold-port recovery."""
import argparse
import re
import resource
import subprocess
import sys
import tempfile
from pathlib import Path

resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
ROOT = Path(__file__).resolve().parents[2]
SRC = (ROOT / "drivers/pci/controller/pcie-apple.c").read_text()


def extract_function(src: str, name: str) -> str:
    m = re.search(rf"^(?:static\s+)?(?:void|int|bool|u32)\s+{name}\s*\([^;]*\)\s*\n\{{", src, re.M)
    if not m:
        raise RuntimeError(f"function {name} not found")
    start = m.start()
    brace = src.index("{", start)
    depth = 1
    pos = brace + 1
    while depth:
        ch = src[pos]
        if ch == "{":
            depth += 1
        elif ch == "}":
            depth -= 1
        pos += 1
    return src[start:pos]


def extract_pm_ops(src: str) -> str:
    m = re.search(
        r"^static const struct dev_pm_ops apple_pcie_pm_ops\s*=\s*\{.*?\};",
        src,
        re.M | re.S,
    )
    if not m:
        raise RuntimeError("apple_pcie_pm_ops not found")
    return m.group(0)


def check_pm_ops_wiring(src: str) -> None:
    pm_ops = extract_pm_ops(src)
    for field, fn in (
        (".freeze_noirq", "apple_pcie_freeze_noirq"),
        (".thaw_noirq", "apple_pcie_thaw_noirq"),
        (".restore_noirq", "apple_pcie_restore_noirq"),
        (".restore", "apple_pcie_restore"),
    ):
        if not re.search(rf"{re.escape(field)}\s*=\s*{fn}\b", pm_ops):
            print(f"FAIL line 1: apple_pcie_pm_ops missing {field} = {fn}", file=sys.stderr)
            sys.exit(1)


def build_production(src: str) -> str:
    fns = [
        "apple_pcie_s2r_reinit",
        "apple_pcie_rc_running",
        "apple_pcie_hib_save",
        "apple_pcie_hib_restore_noirq",
        "apple_pcie_hib_port_failed",
        "apple_pcie_hib_ports_up_noirq",
        "apple_pcie_hib_resume",
        "apple_pcie_resume",
        "apple_pcie_freeze_noirq",
        "apple_pcie_thaw_noirq",
        "apple_pcie_restore_noirq",
        "apple_pcie_restore",
    ]
    return "\n\n".join(extract_function(src, f) for f in fns)


FIXTURE = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef uint32_t u32;

#define U32_MAX ((u32)~0U)

#define CORE_RC_CTL 0x50
#define CORE_RC_CTL_RUN (1U << 0)
#define CORE_RC_STAT 0x58
#define CORE_RC_STAT_READY (1U << 0)

#define PORT_INTSTAT 0x100
#define PORT_INTMSK 0x104
#define PORT_PERST 0x108
#define PORT_LINKSTS 0x208
#define PORT_LINKSTS_UP (1U << 0)
#define PORT_APPCLK 0x800
#define PORT_APPCLK_EN (1U << 0)

#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, val) do { (x) = (val); } while (0)

#define container_of(ptr, type, member) \
	((type *)((char *)(ptr) - offsetof(type, member)))

struct list_head {
	struct list_head *next, *prev;
};

static inline void INIT_LIST_HEAD(struct list_head *list)
{
	list->next = list;
	list->prev = list;
}

static inline void list_add_tail(struct list_head *new_entry, struct list_head *head)
{
	struct list_head *prev = head->prev;

	head->prev = new_entry;
	new_entry->next = head;
	new_entry->prev = prev;
	prev->next = new_entry;
}

static inline void list_del(struct list_head *entry)
{
	entry->next->prev = entry->prev;
	entry->prev->next = entry->next;
}

#define list_entry(ptr, type, member) container_of(ptr, type, member)
#define list_first_entry(ptr, type, member) list_entry((ptr)->next, type, member)
#define list_next_entry(pos, member) list_entry((pos)->member.next, typeof(*(pos)), member)
#define list_entry_is_head(pos, head, member) (&(pos)->member == (head))
#define list_for_each_entry(pos, head, member) \
	for (pos = list_first_entry(head, typeof(*pos), member); \
	     !list_entry_is_head(pos, head, member); \
	     pos = list_next_entry(pos, member))
#define list_for_each_entry_safe(pos, n, head, member) \
	for (pos = list_first_entry(head, typeof(*pos), member), \
	     n = list_next_entry(pos, member); \
	     !list_entry_is_head(pos, head, member); \
	     pos = n, n = list_next_entry(n, member))

#define for_each_set_bit(bit, addr, size) \
	for ((bit) = 0; (bit) < (int)(size); (bit)++) \
		if ((*(addr)) & (1UL << (bit)))

struct device {
	int id;
};

struct device_node {
	const char *name;
};

struct mutex {
	int locked;
};

static void mutex_lock(struct mutex *m) { m->locked++; }
static void mutex_unlock(struct mutex *m) { assert(m->locked > 0); m->locked--; }

struct pci_bus {
	bool is_root;
};

struct pci_dev {
	struct pci_bus *bus;
	int id;
};

struct pci_host_bridge {
	struct pci_bus *bus;
	void *priv;
};

struct hw_info {
	bool tunneled;
	bool root_bus_only;
	bool s2r_noirq;
	bool pipe_rst;
	u32 port_perst;
};

struct apple_pcie_port {
	struct list_head entry;
	struct device_node *np;
	int idx;
	bool irq_disabled;
	bool sleep_clock_failed;
	bool hib_link_up;
	bool hib_cold;
	bool hib_config_blocked;
	bool hib_retrained;
	struct device *cold_dart;
	u32 reg_linksts;
	u32 reg_appclk;
	u32 reg_intmsk;
	u32 reg_intstat;
	u32 saved_intmask;
	unsigned long sid_map[1];
	int sid_map_sz;
	u32 hw_rid2sid[4];
	u32 saved_rid2sid[4];
	int disable_irq_calls;
	int enable_irq_calls;
	int tunnel_irq_hw_calls;
	int rid2sid_calls;
	int port_up_calls;
	int port_up_ret;
	int disconnect_calls;
	int dart_resume_calls;
};

struct apple_pcie_hib_fn {
	struct list_head entry;
	struct pci_dev *pdev;
	struct apple_pcie_port *port;
};

struct apple_pcie {
	struct device *dev;
	uint8_t *base;
	const struct hw_info *hw;
	struct pci_host_bridge *bridge;
	struct mutex lock;
	struct list_head ports;
	struct list_head hib_fns;
	bool managed_sids;
	void *piodma_supplier;
	bool hib_saved;
};

static struct apple_pcie *g_pcie;
static uint8_t g_rc_regs[0x100];
static bool g_fw_resume;
static int g_walk_calls;
static int g_free_fns_calls;
static int g_msleep_100_calls;
static int g_links_no_l1_2_calls;
static int g_phased_calls;
static bool g_phased_ok;
static int g_dev_warn_calls;
static int g_restore_order_idx;
static int g_restore_order[8];
static struct apple_pcie_hib_fn g_fake_root_fn;
static struct apple_pcie_hib_fn g_fake_ep_fn;
static struct pci_bus g_root_bus = { .is_root = true };
static struct pci_bus g_child_bus = { .is_root = false };
static struct pci_dev g_root_dev = { .bus = &g_root_bus, .id = 1 };
static struct pci_dev g_ep_dev = { .bus = &g_child_bus, .id = 2 };

static struct apple_pcie *apple_pcie_lookup(struct device *dev)
{
	(void)dev;
	return g_pcie;
}

static struct pci_host_bridge *pci_host_bridge_from_priv(struct apple_pcie *pcie)
{
	return pcie->bridge;
}

static bool pm_resume_via_firmware(void)
{
	return g_fw_resume;
}

static bool pci_is_root_bus(struct pci_bus *bus)
{
	return bus && bus->is_root;
}

static void set_rc_regs(u32 ctl, u32 stat)
{
	memcpy(g_rc_regs + CORE_RC_CTL, &ctl, sizeof(ctl));
	memcpy(g_rc_regs + CORE_RC_STAT, &stat, sizeof(stat));
}

static void set_rc_running(bool running)
{
	set_rc_regs(running ? CORE_RC_CTL_RUN : 0,
		    running ? CORE_RC_STAT_READY : 0);
}

static u32 readl(const void *addr)
{
	u32 val;

	memcpy(&val, addr, sizeof(val));
	return val;
}

static u32 port_rid2sid_offset(struct apple_pcie_port *port, int idx)
{
	(void)port;
	return 0x828 + idx * 4;
}

static u32 apple_pcie_port_readl(struct apple_pcie_port *port, u32 off)
{
	if (off == PORT_LINKSTS)
		return port->reg_linksts;
	if (off == PORT_APPCLK)
		return port->reg_appclk;
	if (off == PORT_INTMSK)
		return port->reg_intmsk;
	if (off >= 0x828 && off < 0x838)
		return port->hw_rid2sid[(off - 0x828) / 4];
	return 0;
}

static void apple_pcie_port_writel(struct apple_pcie_port *port, u32 val, u32 off)
{
	if (off == PORT_INTMSK)
		port->reg_intmsk = val;
	else if (off == PORT_INTSTAT)
		port->reg_intstat = val;
}

static void apple_pcie_port_disable_irq(struct apple_pcie_port *port)
{
	port->irq_disabled = true;
	port->disable_irq_calls++;
}

static void apple_pcie_port_enable_irq(struct apple_pcie_port *port)
{
	port->irq_disabled = false;
	port->enable_irq_calls++;
}

static void apple_pcie_tunnel_restore_irq_hw(struct apple_pcie_port *port)
{
	port->reg_intmsk = ~0U;
	port->tunnel_irq_hw_calls++;
}

static void apple_pcie_hib_rid2sid(struct apple_pcie *pcie, struct apple_pcie_port *port)
{
	int i;

	(void)pcie;
	for (i = 0; i < port->sid_map_sz; i++)
		port->hw_rid2sid[i] = (port->sid_map[0] & (1UL << i)) ?
				      port->saved_rid2sid[i] : 0;
	port->rid2sid_calls++;
}

static int apple_pcie_hib_port_up(struct apple_pcie *pcie, struct apple_pcie_port *port)
{
	(void)pcie;
	port->port_up_calls++;
	if (!port->port_up_ret) {
		port->reg_linksts = PORT_LINKSTS_UP;
		port->reg_appclk = PORT_APPCLK_EN;
	}
	return port->port_up_ret;
}

static void apple_pcie_hib_disconnect_port(struct apple_pcie *pcie,
					   struct apple_pcie_port *port)
{
	(void)pcie;
	port->disconnect_calls++;
}

static void apple_dart_host_resume(struct device *dart)
{
	struct apple_pcie_port *port;

	list_for_each_entry(port, &g_pcie->ports, entry) {
		if (port->cold_dart == dart)
			port->dart_resume_calls++;
	}
}

static void apple_pcie_hib_free_fns(struct apple_pcie *pcie)
{
	struct apple_pcie_hib_fn *fn, *tmp;

	g_free_fns_calls++;
	list_for_each_entry_safe(fn, tmp, &pcie->hib_fns, entry)
		list_del(&fn->entry);
}

static int apple_pcie_hib_keep_fn(struct pci_dev *pdev, void *data)
{
	(void)pdev;
	(void)data;
	return 0;
}

static void pci_walk_bus(struct pci_bus *bus,
			 int (*cb)(struct pci_dev *, void *), void *data)
{
	struct apple_pcie *pcie = data;
	struct apple_pcie_port *port;

	(void)bus;
	assert(cb == apple_pcie_hib_keep_fn);
	g_walk_calls++;
	list_for_each_entry(port, &pcie->ports, entry) {
		if (!port->hib_cold)
			continue;
		g_fake_root_fn.pdev = &g_root_dev;
		g_fake_root_fn.port = port;
		g_fake_ep_fn.pdev = &g_ep_dev;
		g_fake_ep_fn.port = port;
		list_add_tail(&g_fake_root_fn.entry, &pcie->hib_fns);
		list_add_tail(&g_fake_ep_fn.entry, &pcie->hib_fns);
		break;
	}
}

static int apple_pcie_hib_restore_bridge(struct apple_pcie_hib_fn *fn, const char *what)
{
	(void)what;
	assert(g_restore_order_idx < 8);
	g_restore_order[g_restore_order_idx++] = fn->pdev->id;
	return 0;
}

static int apple_pcie_hib_restore_fn(struct apple_pcie_hib_fn *fn)
{
	assert(g_restore_order_idx < 8);
	g_restore_order[g_restore_order_idx++] = fn->pdev->id;
	return 0;
}

static void apple_pcie_hib_links_no_l1_2(struct apple_pcie *pcie)
{
	struct apple_pcie_port *port;

	g_links_no_l1_2_calls++;
	list_for_each_entry(port, &pcie->ports, entry)
		port->hib_retrained = false;
}

static void msleep(unsigned int ms)
{
	if (ms == 100)
		g_msleep_100_calls++;
}

static bool apple_pcie_hib_phased_ok(struct apple_pcie *pcie)
{
	(void)pcie;
	return g_phased_ok;
}

static void apple_pcie_hib_port_failed(struct apple_pcie *pcie,
				       struct apple_pcie_port *port, int ret);

static void apple_pcie_hib_ports_phased(struct apple_pcie *pcie)
{
	struct apple_pcie_port *port;

	g_phased_calls++;
	list_for_each_entry(port, &pcie->ports, entry) {
		if (!port->hib_cold)
			continue;
		if (port->port_up_ret) {
			apple_pcie_hib_port_failed(pcie, port, port->port_up_ret);
			continue;
		}
		port->reg_linksts = PORT_LINKSTS_UP;
		port->reg_appclk = PORT_APPCLK_EN;
		port->hib_retrained = true;
	}
}

#define dev_dbg(dev, fmt, ...) do { (void)(dev); } while (0)
#define dev_info(dev, fmt, ...) do { (void)(dev); } while (0)
#define dev_warn(dev, fmt, ...) do { (void)(dev); g_dev_warn_calls++; } while (0)
#define dev_err(dev, fmt, ...) do { (void)(dev); } while (0)
#define pci_err(pdev, fmt, ...) do { (void)(pdev); } while (0)
#define pci_warn(pdev, fmt, ...) do { (void)(pdev); } while (0)

/* PRODUCTION_CODE */

static void reset_globals(void)
{
	g_fw_resume = false;
	g_walk_calls = 0;
	g_free_fns_calls = 0;
	g_msleep_100_calls = 0;
	g_links_no_l1_2_calls = 0;
	g_phased_calls = 0;
	g_phased_ok = false;
	g_dev_warn_calls = 0;
	g_restore_order_idx = 0;
	memset(g_restore_order, 0, sizeof(g_restore_order));
}

static void init_host(struct apple_pcie *pcie, struct device *dev,
		      struct hw_info *hw, struct pci_host_bridge *bridge,
		      struct apple_pcie_port *port, struct device_node *np)
{
	memset(pcie, 0, sizeof(*pcie));
	memset(dev, 0, sizeof(*dev));
	memset(bridge, 0, sizeof(*bridge));
	memset(port, 0, sizeof(*port));
	memset(np, 0, sizeof(*np));
	np->name = "pci@0,0";
	bridge->bus = &g_root_bus;
	bridge->priv = pcie;
	memset(g_rc_regs, 0, sizeof(g_rc_regs));
	set_rc_running(true);
	pcie->dev = dev;
	pcie->base = g_rc_regs;
	pcie->hw = hw;
	pcie->bridge = bridge;
	INIT_LIST_HEAD(&pcie->ports);
	INIT_LIST_HEAD(&pcie->hib_fns);
	port->np = np;
	port->reg_linksts = PORT_LINKSTS_UP;
	port->reg_appclk = PORT_APPCLK_EN;
	port->reg_intmsk = 0x55aaU;
	port->sid_map[0] = 0x3UL;
	port->sid_map_sz = 2;
	port->hw_rid2sid[0] = 0x101U;
	port->hw_rid2sid[1] = 0x202U;
	list_add_tail(&port->entry, &pcie->ports);
	g_pcie = pcie;
}

int main(void)
{
	struct apple_pcie pcie;
	struct device dev;
	struct device cold_dart = { .id = 99 };
	struct pci_host_bridge bridge;
	struct apple_pcie_port port;
	struct device_node np;
	struct hw_info hw;

	/* 1. Cold hibernation restore on s2r_noirq=true host (T6040/T6030) */
	reset_globals();
	hw = (struct hw_info){ .s2r_noirq = true };
	init_host(&pcie, &dev, &hw, &bridge, &port, &np);

	assert(apple_pcie_freeze_noirq(&dev) == 0);
	assert(pcie.hib_saved == true);
	assert(port.irq_disabled == true);
	assert(port.hib_link_up == true);
	assert(port.saved_intmask == 0x55aaU);
	assert(port.saved_rid2sid[0] == 0x101U);
	assert(port.saved_rid2sid[1] == 0x202U);

	/* Resume kernel did not probe pcie0: link is down */
	port.reg_linksts = 0;
	port.hw_rid2sid[0] = 0;
	port.hw_rid2sid[1] = 0;
	g_fw_resume = false;

	assert(apple_pcie_restore_noirq(&dev) == 0);
	assert(port.hib_cold == true);
	assert(port.hib_config_blocked == false);
	/* Must snapshot PCI config in restore_noirq even though s2r_noirq=true */
	assert(g_walk_calls == 1);
	assert(port.port_up_calls == 0);

	assert(apple_pcie_restore(&dev) == 0);
	assert(pcie.hib_saved == false);
	assert(port.hib_cold == false);
	assert(port.hib_config_blocked == false);
	assert(port.port_up_calls == 1);
	assert(port.irq_disabled == false);
	assert(g_msleep_100_calls == 1);
	assert(g_restore_order_idx == 2);
	assert(g_restore_order[0] == g_root_dev.id);
	assert(g_restore_order[1] == g_ep_dev.id);
	assert(g_links_no_l1_2_calls == 1);

	/* 2. Warm hibernation restore: link already up, MSI/RID2SID/INTMSK restored */
	reset_globals();
	hw = (struct hw_info){ .s2r_noirq = true };
	init_host(&pcie, &dev, &hw, &bridge, &port, &np);

	port.cold_dart = &cold_dart;
	assert(apple_pcie_freeze_noirq(&dev) == 0);
	port.hw_rid2sid[0] = 0xdeadU;
	port.reg_intmsk = 0x1234U;
	g_fw_resume = false;

	assert(apple_pcie_restore_noirq(&dev) == 0);
	assert(port.hib_cold == false);
	assert(g_walk_calls == 0);

	assert(apple_pcie_restore(&dev) == 0);
	assert(port.port_up_calls == 0);
	assert(port.tunnel_irq_hw_calls == 1);
	assert(port.rid2sid_calls == 1);
	assert(port.dart_resume_calls == 1);
	assert(port.hw_rid2sid[0] == 0x101U);
	assert(port.reg_intmsk == 0x55aaU);
	assert(port.irq_disabled == false);
	assert(pcie.hib_saved == false);

	/* 3. Thaw / snapshot abort clears hib_saved and re-enables port IRQ */
	reset_globals();
	hw = (struct hw_info){ .s2r_noirq = true };
	init_host(&pcie, &dev, &hw, &bridge, &port, &np);

	assert(apple_pcie_freeze_noirq(&dev) == 0);
	assert(pcie.hib_saved == true);
	assert(port.irq_disabled == true);

	assert(apple_pcie_thaw_noirq(&dev) == 0);
	assert(pcie.hib_saved == false);
	assert(port.irq_disabled == false);
	assert(port.port_up_calls == 0);

	/* 4. S2R non-regression: s2r_noirq=true does not defer keep_fn walk; refused S2R skips bring-up */
	reset_globals();
	hw = (struct hw_info){ .s2r_noirq = true };
	init_host(&pcie, &dev, &hw, &bridge, &port, &np);
	apple_pcie_hib_save(&pcie);
	port.reg_linksts = 0;
	apple_pcie_hib_restore_noirq(&pcie, "S2R", !pcie.hw->s2r_noirq);
	assert(port.hib_cold == true);
	assert(g_walk_calls == 0);

	g_fw_resume = false;
	assert(apple_pcie_resume(&dev) == 0);
	assert(port.port_up_calls == 0);
	assert(port.irq_disabled == false);

	/* 5. Tunneled host is ignored by hibernation callbacks */
	reset_globals();
	hw = (struct hw_info){ .tunneled = true };
	init_host(&pcie, &dev, &hw, &bridge, &port, &np);
	assert(apple_pcie_freeze_noirq(&dev) == 0);
	assert(pcie.hib_saved == false);
	assert(port.disable_irq_calls == 0);
	assert(apple_pcie_restore_noirq(&dev) == 0);
	assert(apple_pcie_restore(&dev) == 0);
	assert(port.port_up_calls == 0);

	/* 6. Stopped RC keeps cold ports blocked and disconnects them */
	reset_globals();
	hw = (struct hw_info){ .s2r_noirq = true };
	init_host(&pcie, &dev, &hw, &bridge, &port, &np);
	assert(apple_pcie_freeze_noirq(&dev) == 0);
	set_rc_running(false);
	assert(apple_pcie_restore_noirq(&dev) == 0);
	assert(port.hib_cold == true);
	assert(port.hib_config_blocked == true);
	assert(apple_pcie_restore(&dev) == 0);
	assert(port.port_up_calls == 0);
	assert(port.hib_cold == false);
	assert(port.hib_config_blocked == true);
	assert(port.disconnect_calls == 1);

	/* 7. Cold port link failure keeps ECAM blocked and disconnects the port */
	reset_globals();
	hw = (struct hw_info){ .s2r_noirq = true };
	init_host(&pcie, &dev, &hw, &bridge, &port, &np);
	assert(apple_pcie_freeze_noirq(&dev) == 0);
	port.reg_linksts = 0;
	port.port_up_ret = -ETIMEDOUT;
	assert(apple_pcie_restore_noirq(&dev) == 0);
	assert(apple_pcie_restore(&dev) == 0);
	assert(port.port_up_calls == 1);
	assert(port.hib_cold == false);
	assert(port.hib_config_blocked == true);
	assert(port.disconnect_calls == 1);
	assert(port.irq_disabled == false);

	/* 8. T8103/T600x/T8112 S2R: RC ready via CORE_RC_STAT_READY with CORE_RC_CTL == 0 */
	reset_globals();
	hw = (struct hw_info){ .s2r_noirq = false };
	init_host(&pcie, &dev, &hw, &bridge, &port, &np);
	set_rc_regs(0, CORE_RC_STAT_READY);
	apple_pcie_hib_save(&pcie);
	assert(pcie.hib_saved == true);
	assert(port.hib_link_up == true);
	assert(port.saved_intmask == 0x55aaU);
	assert(port.saved_rid2sid[0] == 0x101U);

	port.reg_linksts = 0;
	g_fw_resume = true;
	apple_pcie_hib_restore_noirq(&pcie, "S2R", !pcie.hw->s2r_noirq);
	assert(port.hib_cold == true);
	assert(port.hib_config_blocked == false);
	assert(g_walk_calls == 1);

	assert(apple_pcie_resume(&dev) == 0);
	assert(pcie.hib_saved == false);
	assert(port.port_up_calls == 1);
	assert(port.hib_cold == false);
	assert(port.hib_config_blocked == false);
	assert(port.disconnect_calls == 0);
	assert(port.irq_disabled == false);
	assert(g_msleep_100_calls == 1);
	assert(g_restore_order_idx == 2);
	assert(g_restore_order[0] == g_root_dev.id);
	assert(g_restore_order[1] == g_ep_dev.id);

	/* 8b. T8152 pipe_rst deferred bring-up still blocks ECAM until apple_pcie_resume() */
	reset_globals();
	hw = (struct hw_info){ .s2r_noirq = false, .pipe_rst = true };
	init_host(&pcie, &dev, &hw, &bridge, &port, &np);
	set_rc_running(true);
	apple_pcie_hib_save(&pcie);
	port.reg_linksts = 0;
	g_fw_resume = true;
	apple_pcie_hib_restore_noirq(&pcie, "S2R", !pcie.hw->s2r_noirq);
	assert(port.hib_cold == true);
	assert(port.hib_config_blocked == true);
	assert(apple_pcie_resume(&dev) == 0);
	assert(port.hib_cold == false);
	assert(port.hib_config_blocked == false);

	/* 9. Power-gated (U32_MAX) and stopped (0/0) RC checks */
	set_rc_regs(0, 0);
	assert(apple_pcie_rc_running(&pcie) == false);
	set_rc_regs(U32_MAX, U32_MAX);
	assert(apple_pcie_rc_running(&pcie) == false);
	set_rc_regs(U32_MAX, CORE_RC_STAT_READY);
	assert(apple_pcie_rc_running(&pcie) == false);
	set_rc_regs(CORE_RC_CTL_RUN, U32_MAX);
	assert(apple_pcie_rc_running(&pcie) == false);
	set_rc_regs(CORE_RC_CTL_RUN, 0);
	assert(apple_pcie_rc_running(&pcie) == true);
	set_rc_regs(0, CORE_RC_STAT_READY);
	assert(apple_pcie_rc_running(&pcie) == true);
	set_rc_regs(CORE_RC_CTL_RUN, CORE_RC_STAT_READY);
	assert(apple_pcie_rc_running(&pcie) == true);

	/*
	 * 10. s2r_noirq=true with stopped RC fails closed in noirq bring-up:
	 *     does not train ports or sleep 100 ms, disconnects cold ports, and
	 *     clears hib_saved and hib_link_up so apple_pcie_resume() skips the
	 *     stopped complex without a duplicate RC-stopped warning or warm-path
	 *     restoration.
	 */
	reset_globals();
	hw = (struct hw_info){ .s2r_noirq = true };
	init_host(&pcie, &dev, &hw, &bridge, &port, &np);
	port.cold_dart = &cold_dart;
	set_rc_running(true);
	apple_pcie_hib_save(&pcie);
	set_rc_running(false);
	g_fw_resume = true;
	apple_pcie_hib_restore_noirq(&pcie, "S2R", !pcie.hw->s2r_noirq);
	assert(port.hib_cold == true);
	assert(port.hib_config_blocked == true);
	apple_pcie_hib_ports_up_noirq(&pcie);
	assert(port.port_up_calls == 0);
	assert(g_phased_calls == 0);
	assert(g_msleep_100_calls == 0);
	assert(port.disconnect_calls == 1);
	assert(port.hib_cold == false);
	assert(port.hib_link_up == false);
	assert(port.hib_config_blocked == true);
	assert(pcie.hib_saved == false);
	assert(g_dev_warn_calls == 1);
	assert(apple_pcie_resume(&dev) == 0);
	assert(g_dev_warn_calls == 1);
	assert(port.disconnect_calls == 1);
	assert(port.irq_disabled == true);

	/* Even if RC runs again before .resume, cleared hib_saved prevents warm-path unmask */
	reset_globals();
	hw = (struct hw_info){ .s2r_noirq = true };
	init_host(&pcie, &dev, &hw, &bridge, &port, &np);
	port.cold_dart = &cold_dart;
	set_rc_running(true);
	apple_pcie_hib_save(&pcie);
	set_rc_running(false);
	g_fw_resume = true;
	apple_pcie_hib_restore_noirq(&pcie, "S2R", !pcie.hw->s2r_noirq);
	apple_pcie_hib_ports_up_noirq(&pcie);
	assert(pcie.hib_saved == false);
	set_rc_running(true);
	port.reg_intmsk = ~0U;
	assert(apple_pcie_resume(&dev) == 0);
	assert(port.rid2sid_calls == 0);
	assert(port.dart_resume_calls == 0);
	assert(port.enable_irq_calls == 0);
	assert(port.reg_intmsk == ~0U);
	assert(port.hib_config_blocked == true);

	/*
	 * 11. s2r_noirq=true with running RC and cold port brings link up in
	 *     noirq before normal resume, then apple_pcie_resume() only
	 *     reprograms RID2SID and disables L1.2 without re-training.
	 */
	reset_globals();
	hw = (struct hw_info){ .s2r_noirq = true };
	init_host(&pcie, &dev, &hw, &bridge, &port, &np);
	set_rc_running(true);
	apple_pcie_hib_save(&pcie);
	port.reg_linksts = 0;
	g_fw_resume = true;
	g_phased_ok = true;
	apple_pcie_hib_restore_noirq(&pcie, "S2R", !pcie.hw->s2r_noirq);
	assert(port.hib_cold == true);
	assert(g_walk_calls == 0);
	apple_pcie_hib_ports_up_noirq(&pcie);
	assert(g_phased_calls == 1);
	assert(g_msleep_100_calls == 1);
	assert(port.hib_retrained == true);
	assert(port.hib_cold == false);
	assert(apple_pcie_resume(&dev) == 0);
	assert(port.port_up_calls == 0);
	assert(port.rid2sid_calls == 1);
	assert(g_links_no_l1_2_calls == 1);

	/* 12. s2r_noirq=true with all ports warm is a no-op in noirq bring-up */
	reset_globals();
	hw = (struct hw_info){ .s2r_noirq = true };
	init_host(&pcie, &dev, &hw, &bridge, &port, &np);
	set_rc_running(true);
	apple_pcie_hib_save(&pcie);
	g_fw_resume = true;
	g_phased_ok = true;
	apple_pcie_hib_restore_noirq(&pcie, "S2R", !pcie.hw->s2r_noirq);
	assert(port.hib_cold == false);
	apple_pcie_hib_ports_up_noirq(&pcie);
	assert(g_phased_calls == 0);
	assert(port.port_up_calls == 0);
	assert(g_msleep_100_calls == 0);

	/*
	 * 13. s2r_noirq=true cold port failure in noirq (fallback path):
	 *     apple_pcie_hib_port_failed() masks INTMSK/INTSTAT, blocks ECAM,
	 *     disconnects the port, and clears hib_link_up/hib_cold before the
	 *     PCI core runs; apple_pcie_resume() then takes the !hib_link_up
	 *     branch, keeping interrupts masked and skipping RID2SID/DART resume.
	 */
	reset_globals();
	hw = (struct hw_info){ .s2r_noirq = true };
	init_host(&pcie, &dev, &hw, &bridge, &port, &np);
	port.cold_dart = &cold_dart;
	set_rc_running(true);
	apple_pcie_hib_save(&pcie);
	port.reg_linksts = 0;
	port.port_up_ret = -ETIMEDOUT;
	g_fw_resume = true;
	g_phased_ok = false;
	apple_pcie_hib_restore_noirq(&pcie, "S2R", !pcie.hw->s2r_noirq);
	assert(port.hib_cold == true);
	assert(port.hib_config_blocked == false);
	apple_pcie_hib_ports_up_noirq(&pcie);
	assert(port.port_up_calls == 1);
	assert(g_phased_calls == 0);
	assert(g_msleep_100_calls == 0);
	assert(port.hib_retrained == false);
	assert(port.hib_cold == false);
	assert(port.hib_link_up == false);
	assert(port.hib_config_blocked == true);
	assert(port.disconnect_calls == 1);
	assert(port.reg_intmsk == ~0U);
	assert(port.reg_intstat == ~0U);
	assert(port.irq_disabled == true);
	assert(apple_pcie_resume(&dev) == 0);
	assert(pcie.hib_saved == false);
	assert(port.port_up_calls == 1);
	assert(port.rid2sid_calls == 0);
	assert(port.dart_resume_calls == 0);
	assert(port.reg_intmsk == ~0U);
	assert(port.reg_intstat == ~0U);
	assert(port.hib_config_blocked == true);
	assert(port.disconnect_calls == 1);
	assert(port.irq_disabled == false);
	/* Next suspend sees hib_config_blocked and keeps hib_link_up false */
	apple_pcie_hib_save(&pcie);
	assert(port.hib_link_up == false);

	/*
	 * 14. s2r_noirq=true cold port failure in noirq (phased path):
	 *     same post-noirq and post-resume invariants.
	 */
	reset_globals();
	hw = (struct hw_info){ .s2r_noirq = true };
	init_host(&pcie, &dev, &hw, &bridge, &port, &np);
	port.cold_dart = &cold_dart;
	set_rc_running(true);
	apple_pcie_hib_save(&pcie);
	port.reg_linksts = 0;
	port.port_up_ret = -ETIMEDOUT;
	g_fw_resume = true;
	g_phased_ok = true;
	apple_pcie_hib_restore_noirq(&pcie, "S2R", !pcie.hw->s2r_noirq);
	assert(port.hib_cold == true);
	assert(port.hib_config_blocked == false);
	apple_pcie_hib_ports_up_noirq(&pcie);
	assert(g_phased_calls == 1);
	assert(g_msleep_100_calls == 0);
	assert(port.hib_retrained == false);
	assert(port.hib_cold == false);
	assert(port.hib_link_up == false);
	assert(port.hib_config_blocked == true);
	assert(port.disconnect_calls == 1);
	assert(port.reg_intmsk == ~0U);
	assert(port.reg_intstat == ~0U);
	assert(apple_pcie_resume(&dev) == 0);
	assert(port.rid2sid_calls == 0);
	assert(port.dart_resume_calls == 0);
	assert(port.reg_intmsk == ~0U);
	assert(port.hib_config_blocked == true);
	assert(port.disconnect_calls == 1);
	assert(port.irq_disabled == false);

	printf("pcie-apple-hibernate-tests: all assertions passed\n");
	return 0;
}
'''


def apply_mutation(src: str, mutation: str | None) -> str:
    if not mutation:
        return src
    if mutation == "drop-pm-ops":
        old = "\t.restore_noirq = apple_pcie_restore_noirq,\n\t.restore = apple_pcie_restore,"
        assert old in src
        return src.replace(old, "", 1)
    if mutation == "no-defer-on-s2r-noirq":
        old = 'apple_pcie_hib_restore_noirq(pcie, "hibernation", true);'
        assert old in src
        return src.replace(
            old,
            'apple_pcie_hib_restore_noirq(pcie, "hibernation", !pcie->hw->s2r_noirq);',
            1,
        )
    if mutation == "require-fw-resume":
        old = 'return apple_pcie_hib_resume(dev, "hibernation", false);'
        assert old in src
        return src.replace(old, 'return apple_pcie_hib_resume(dev, "hibernation", true);', 1)
    if mutation == "skip-warm-irq-hw":
        old = "\t\t\tif (!require_fw_resume)\n\t\t\t\tapple_pcie_tunnel_restore_irq_hw(port);"
        assert old in src
        return src.replace(old, "", 1)
    if mutation == "rc-ctl-only":
        old = "\treturn (ctl & CORE_RC_CTL_RUN) || (stat & CORE_RC_STAT_READY);"
        assert old in src
        return src.replace(old, "\treturn ctl & CORE_RC_CTL_RUN;", 1)
    if mutation == "block-non-pipe-rst":
        old = "\t\tif ((pcie->hw->pipe_rst && defer_bringup) || !rc_up)"
        assert old in src
        return src.replace(old, "\t\tif (defer_bringup || !rc_up)", 1)
    if mutation == "noirq-skip-rc-check":
        old = "\tif (!apple_pcie_rc_running(pcie)) {"
        assert old in src
        return src.replace(old, "\tif (false && !apple_pcie_rc_running(pcie)) {", 1)
    if mutation == "noirq-port-failed-no-disconnect":
        old = (
            "\tWRITE_ONCE(port->hib_config_blocked, true);\n"
            "\tapple_pcie_hib_disconnect_port(pcie, port);\n"
            "\tport->hib_link_up = false;\n"
            "\tport->hib_cold = false;"
        )
        assert old in src
        return src.replace(old, "\tport->hib_cold = false;", 1)
    if mutation == "noirq-rc-stopped-keep-hib-saved":
        old = "\t\tapple_pcie_hib_free_fns(pcie);\n\t\tpcie->hib_saved = false;\n\t\treturn;"
        assert old in src
        return src.replace(old, "\t\tapple_pcie_hib_free_fns(pcie);\n\t\treturn;", 1)
    raise ValueError(f"unknown mutation: {mutation}")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--mutation", default=None)
    args = ap.parse_args()

    src = apply_mutation(SRC, args.mutation)
    check_pm_ops_wiring(src)

    code = FIXTURE.replace("/* PRODUCTION_CODE */", build_production(src))
    with tempfile.TemporaryDirectory() as td:
        c_path = Path(td) / "test.c"
        bin_path = Path(td) / "test"
        c_path.write_text(code)
        cc = subprocess.run(
            ["cc", "-O2", "-Wall", "-Werror", "-Wno-unused-function", str(c_path), "-o", str(bin_path)],
            capture_output=True,
            text=True,
        )
        if cc.returncode != 0:
            print(cc.stderr, file=sys.stderr)
            return cc.returncode
        run = subprocess.run([str(bin_path)], capture_output=True, text=True)
        sys.stdout.write(run.stdout)
        sys.stderr.write(run.stderr)
        return run.returncode


if __name__ == "__main__":
    sys.exit(main())
