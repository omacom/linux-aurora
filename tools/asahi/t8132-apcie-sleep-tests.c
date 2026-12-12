// SPDX-License-Identifier: GPL-2.0-only
/* The T8132 host's own sleep and wake code, on two modelled ports. */
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uint32_t u32;
typedef uint16_t u16;
#define __iomem
#define BIT(n) (1U << (n))
#define GENMASK(h, l) ((~0U << (l)) & (~0U >> (31 - (h))))
#define FIELD_PREP(m, v) (((u32)(v) << __builtin_ctz(m)) & (m))
#define FIELD_GET(m, v) (((v) & (m)) >> __builtin_ctz(m))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define PCI_SLOT(d) ((d) >> 3)
#define PCI_DEVFN(s, f) (((s) << 3) | (f))
#define PCIE_ECAM_OFFSET(b, d, w) (((b) << 20) | ((d) << 12) | (w))
#define PCIE_T_PVPERL_MS 100
#define PCIE_RESET_CONFIG_WAIT_MS 100
#define PCI_EXP_LNKCAP_SLS 0xf
#define PCI_EXP_LNKCAP_MLW GENMASK(9, 4)
#define PCI_EXP_LNKCTL2_TLS 0xf
#define PORT_LTSSMCTL 0x80
#define PORT_LTSSMCTL_START BIT(0)
#define PORT_INTSTAT 0x100
#define PORT_INTMSK 0x104
#define PORT_MSICFG 0x124
#define PORT_MSICFG_EN BIT(0)
#define PORT_MSIBASE 0x128
#define PORT_LINKSTS 0x208
#define PORT_LINKSTS_UP BIT(0)
#define PORT_LINKSTS_BUSY BIT(2)
#define PORT_APPCLK 0x800
#define PORT_APPCLK_EN BIT(0)
#define PORT_APPCLK_CGDIS BIT(8)
#define PORT_STATUS 0x804
#define PORT_STATUS_READY BIT(0)
#define PORT_PERST_OFF BIT(0)
#define PHY_LANE_CFG 0
#define PHY_LANE_CFG_REFCLK0REQ BIT(0)
#define PHY_LANE_CFG_REFCLK1REQ BIT(1)
#define PHY_LANE_CFG_REFCLK0ACK BIT(2)
#define PHY_LANE_CFG_REFCLK1ACK BIT(3)
#define PHY_LANE_CFG_REFBUF_OFF BIT(4)
#define PHY_LANE_CFG_REFCLKEN (BIT(9) | BIT(10))
#define PHY_LANE_CFG_REFCLKCGEN (BIT(30) | BIT(31))
#define NEO_PHY_POLL_US 50000
#define NEO_RC_POLL_US 250000
#define NEO_DBI_CAP_LNKCAP 0x7c
#define NEO_DBI_CAP_LNKCAP2 0x9c
#define NEO_DBI_LNKCAP2_SLS GENMASK(6, 1)
#define NEO_DBI_CAP_LNKCTL2 0xa0
#define NEO_DBI_PORT_LINK_CONTROL 0x710
#define NEO_DBI_PORT_LINK_MODE GENMASK(21, 16)
#define NEO_DBI_WIDTH_SPEED_CONTROL 0x80c
#define NEO_DBI_LINK_WIDTH GENMASK(12, 8)
#define NEO_DBI_SPEED_CHANGE BIT(17)
#define NEO_DBI_RO_WR 0x8bc
#define NEO_DBI_RO_WR_EN BIT(0)
#define PORTS 2
#define VECS 4
#define RIDS 8
#define RID2SID 0x3000
#define MSIMAP 0x3800
#define MSIADDR 0x168
#define MSIADDR_HI 0x16c

struct apple_pcie_reset_reg {
	u16 offset;
	u32 value;
};

struct device {
	bool awake_path, gated, fails;
	int resumed;
};

struct gpio_desc {
	int port;
	bool asserted, stuck;
};

struct apple_tunable {
	int unused;
};

struct pci_bus;
struct pci_dev {
	unsigned int devfn;
	bool disconnected, restored;
	struct pci_bus *subordinate;
};

struct pci_bus {
	struct pci_bus *parent;
	struct pci_dev *self;
	int index;
};

struct pci_host_bridge {
	struct pci_bus *bus;
};

struct pci_config_window {
	char *win;
};

struct hw_info {
	u32 port_msiaddr, port_msiaddr_hi, port_msimap, port_perst;
};

struct apple_pcie {
	struct device *dev;
	const struct hw_info *hw;
	struct pci_config_window *cfg;
	int nvecs;
	bool t8132_sleep_down;
};

struct apple_pcie_port {
	struct apple_pcie *pcie;
	char *base, *phy;
	int idx, sid_map_sz;
	bool link_failed, irq_disabled;
	u32 saved_intmask, saved_rid2sid[RIDS];
	struct gpio_desc *sleep_perst, *sleep_clkreq;
	struct device *sleep_dart;
	struct apple_tunable *sleep_tables[4];
	u32 *saved_msimap;
	u32 saved_appclk, saved_msicfg, saved_msibase, saved_msiaddr, saved_msiaddr_hi;
	u32 saved_link_mode, saved_link_width, saved_lnkcap;
};

static u32 regs[PORTS][0x4000 / 4], phys[PORTS][1];
static u32 ecam[3 * 0x8000 / 4];
static unsigned int reads[PORTS], writes[PORTS], dbi_writes[PORTS], ups[PORTS];
/* The first poll of this number (from 1) that times out, on this port */
static int fail_port, fail_poll, polls;
static bool via_firmware;

static struct device host, darts[PORTS];
static struct gpio_desc perst[PORTS], clkreq;
static u32 msimaps[PORTS][VECS];
static struct pci_config_window cfg = { .win = (char *)ecam };
static const struct hw_info hw = { MSIADDR, MSIADDR_HI, MSIMAP, 0x82c };
static struct apple_pcie pcie = { .dev = &host, .hw = &hw, .cfg = &cfg, .nvecs = VECS };
static struct apple_pcie_port ports[PORTS];
static struct pci_bus root_bus, child_bus[PORTS], far_bus;
static struct pci_dev rps[PORTS], fns[PORTS], bridge_below;
static struct pci_host_bridge host_bridge = { &root_bus };

#define list_for_each_entry(p, head, member) \
	for (p = ports; p < ports + PORTS ; p++)
#define pci_host_bridge_from_priv(p) ((void)(p), &host_bridge)
#define dev_err(d, ...) ((void)(d), printf(__VA_ARGS__))
#define dev_info(d, ...) ((void)(d), printf(__VA_ARGS__))

static int port_of(const char *p)
{
	for (int i = 0; i < PORTS; i++)
		if (p >= (char *)regs[i] && p < (char *)regs[i] + sizeof(regs[i]))
			return i;
	return -1;
}

static int phy_of(const char *p)
{
	for (int i = 0; i < PORTS; i++)
		if (p == (char *)phys[i])
			return i;
	return -1;
}

static u32 readl(const void *p)
{
	int i = port_of(p);

	if (i >= 0)
		reads[i]++;
	else if (phy_of(p) >= 0)
		reads[phy_of(p)]++;
	return *(const u32 *)p;
}

static u16 readw(const void *p)
{
	return *(const u16 *)p;
}

static void writel(u32 v, void *p)
{
	int i = port_of(p);

	if (i >= 0) {
		u32 off = (char *)p - (char *)regs[i];

		writes[i]++;
		if (off == hw.port_perst && (v & PORT_PERST_OFF))
			regs[i][PORT_STATUS / 4] = PORT_STATUS_READY;
		if (off == PORT_LTSSMCTL && (v & PORT_LTSSMCTL_START)) {
			/* Nothing behind the port runs before its DART and its routes are back. */
			assert(!darts[i].gated && !perst[i].asserted);
			assert(regs[i][RID2SID / 4] == ports[i].saved_rid2sid[0]);
			regs[i][PORT_LINKSTS / 4] |= PORT_LINKSTS_UP;
		}
		if (off == PORT_INTMSK && v != ~0U)
			assert(regs[i][PORT_LINKSTS / 4] & PORT_LINKSTS_UP);
	} else if (phy_of(p) >= 0) {
		v &= ~(PHY_LANE_CFG_REFCLK0ACK | PHY_LANE_CFG_REFCLK1ACK);
		v |= (v & (PHY_LANE_CFG_REFCLK0REQ | PHY_LANE_CFG_REFCLK1REQ)) << 2;
		writes[phy_of(p)]++;
	} else {
		size_t off = (char *)p - (char *)ecam;

		assert(off < sizeof(ecam));
		for (i = 0; i < PORTS; i++)
			if (off / 0x8000 == (size_t)ports[i].idx) {
				/* Only a core that's ready answers. */
				assert(regs[i][PORT_STATUS / 4] & PORT_STATUS_READY);
				dbi_writes[i]++;
			}
	}
	*(u32 *)p = v;
}

static void writew(u16 v, void *p)
{
	*(u16 *)p = v;
}

static void rmw_set(u32 set, void *p)
{
	writel(readl(p) | set, p);
}

static void rmw_clear(u32 clr, void *p)
{
	writel(readl(p) & ~clr, p);
}

static bool poll_fails(const char *p)
{
	int i = port_of(p) >= 0 ? port_of(p) : phy_of(p);

	if (i != fail_port)
		return false;
	polls++;
	return polls == fail_poll;
}

#define readl_poll_timeout(p, v, cond, delay, us)                      \
	({                                                              \
		char *_p = (char *)(p);                                 \
		(void)(delay);                                          \
		(void)(us);                                             \
		(v) = readl(_p);                                        \
		poll_fails(_p) ? -ETIMEDOUT : (cond) ? 0 : -ETIMEDOUT;  \
	})

static u32 apple_pcie_port_readl(struct apple_pcie_port *port, u32 off)
{
	return readl(port->base + off);
}

static void apple_pcie_port_writel(struct apple_pcie_port *port, u32 v, u32 off)
{
	writel(v, port->base + off);
}

static void apple_pcie_port_rmw_set(struct apple_pcie_port *port, u32 set, u32 off)
{
	rmw_set(set, port->base + off);
}

static void apple_pcie_port_rmw_clear(struct apple_pcie_port *port, u32 clr, u32 off)
{
	rmw_clear(clr, port->base + off);
}

static u32 port_rid2sid_offset(struct apple_pcie_port *port, int i)
{
	(void)port;
	return RID2SID + 4 * i;
}

static u32 apple_pcie_rid2sid_write(struct apple_pcie_port *port, int i, u32 v)
{
	apple_pcie_port_writel(port, v, port_rid2sid_offset(port, i));
	return v;
}

static void apple_pcie_port_disable_irq(struct apple_pcie_port *port)
{
	port->irq_disabled = true;
}

static void apple_pcie_port_enable_irq(struct apple_pcie_port *port)
{
	port->irq_disabled = false;
}

static int gpiod_direction_output(struct gpio_desc *g, int v)
{
	if (g->stuck)
		return -EIO;
	g->asserted = v;
	if (v)
		regs[g->port][PORT_LINKSTS / 4] &= ~PORT_LINKSTS_UP;
	return 0;
}

static int gpiod_set_value(struct gpio_desc *g, int v)
{
	return gpiod_direction_output(g, v);
}

static int gpiod_direction_input(struct gpio_desc *g)
{
	(void)g;
	return 0;
}

static int apple_dart_host_resume(struct device *dart)
{
	assert(dart->gated);
	if (dart->fails)
		return -EIO;
	dart->gated = false;
	dart->resumed++;
	return 0;
}

static void apple_tunable_apply(void *base, struct apple_tunable *t)
{
	(void)base;
	(void)t;
}

static bool pm_resume_via_firmware(void)
{
	return via_firmware;
}

static bool s2idle_apcie_lowered;
static bool s2idle_ans_failed;

static bool apple_sleep_s2idle_apcie_lowered(void)
{
	return s2idle_apcie_lowered;
}

static bool apple_sleep_s2idle_ans_failed(void)
{
	return s2idle_ans_failed;
}

static void device_set_awake_path(struct device *dev)
{
	dev->awake_path = true;
}

static void apple_sleep_apcie_port_up(unsigned int idx)
{
	for (int i = 0; i < PORTS; i++)
		if (ports[i].idx == (int)idx)
			ups[i]++;
}

static struct pci_dev *pci_get_slot(struct pci_bus *bus, unsigned int devfn)
{
	assert(bus == &root_bus);
	for (int i = 0; i < PORTS; i++)
		if (rps[i].devfn == devfn)
			return &rps[i];
	return NULL;
}

static void pci_dev_put(struct pci_dev *dev)
{
	(void)dev;
}

static void pci_restore_state(struct pci_dev *dev)
{
	dev->restored = true;
}

static int pci_dev_set_disconnected(struct pci_dev *dev, void *data)
{
	(void)data;
	dev->disconnected = true;
	return 0;
}

static void pci_walk_bus(struct pci_bus *bus, int (*fn)(struct pci_dev *, void *), void *data)
{
	fn(&fns[bus->index], data);
}

static bool pci_is_root_bus(struct pci_bus *bus)
{
	return !bus->parent;
}

static void msleep(unsigned int ms)
{
	(void)ms;
}

/* ACTUAL_FUNCTIONS */

static u32 *ecam_reg(int i, u32 off)
{
	return &ecam[(ports[i].idx * 0x8000 + off) / 4];
}

static void boot(void)
{
	memset(regs, 0, sizeof(regs));
	memset(phys, 0, sizeof(phys));
	memset(ecam, 0, sizeof(ecam));
	memset(ports, 0, sizeof(ports));
	memset(darts, 0, sizeof(darts));
	memset(perst, 0, sizeof(perst));
	memset(rps, 0, sizeof(rps));
	memset(fns, 0, sizeof(fns));
	memset(ups, 0, sizeof(ups));
	fail_port = -1;
	for (int i = 0; i < PORTS; i++) {
		struct apple_pcie_port *p = &ports[i];

		perst[i].port = i;
		p->pcie = &pcie;
		p->base = (char *)regs[i];
		p->phy = (char *)phys[i];
		p->idx = 2 * i;
		p->sid_map_sz = RIDS;
		p->sleep_perst = &perst[i];
		p->sleep_clkreq = i ? NULL : &clkreq;
		p->sleep_dart = &darts[i];
		p->saved_msimap = msimaps[i];
		rps[i].devfn = PCI_DEVFN(p->idx, 0);
		child_bus[i] = (struct pci_bus){ &root_bus, &rps[i], i };
		rps[i].subordinate = &child_bus[i];
		regs[i][PORT_INTMSK / 4] = 0xfb512f0 + i;
		regs[i][PORT_APPCLK / 4] = PORT_APPCLK_EN | (i ? PORT_APPCLK_CGDIS : 0);
		regs[i][PORT_MSICFG / 4] = PORT_MSICFG_EN | 0x50;
		regs[i][PORT_MSIBASE / 4] = 0x40 + i;
		regs[i][MSIADDR / 4] = 0xfffff000;
		regs[i][MSIADDR_HI / 4] = 0x7;
		regs[i][PORT_LINKSTS / 4] = PORT_LINKSTS_UP;
		regs[i][PORT_STATUS / 4] = PORT_STATUS_READY;
		for (int j = 0; j < RIDS; j++)
			regs[i][(RID2SID + 4 * j) / 4] = 0x80000000 + 0x100 * i + j;
		for (int j = 0; j < VECS; j++)
			regs[i][(MSIMAP + 4 * j) / 4] = 0x80000010 + 0x100 * i + j;
		*ecam_reg(i, NEO_DBI_CAP_LNKCAP) = 0x10 | (i ? 1 : 2);
		*ecam_reg(i, NEO_DBI_PORT_LINK_CONTROL) = FIELD_PREP(NEO_DBI_PORT_LINK_MODE, 1);
		*ecam_reg(i, NEO_DBI_WIDTH_SPEED_CONTROL) = FIELD_PREP(NEO_DBI_LINK_WIDTH, 1);
	}
}

/* What the deep sleep takes: every register, the link, and what the DARTs can answer. */
static void lose_power(void)
{
	memset(regs, 0, sizeof(regs));
	memset(phys, 0, sizeof(phys));
	memset(ecam, 0, sizeof(ecam));
	for (int i = 0; i < PORTS; i++) {
		darts[i].gated = true;
		rps[i].restored = false;
		*ecam_reg(i, NEO_DBI_CAP_LNKCAP) = 0x44;
	}
	polls = 0;
	memset(reads, 0, sizeof(reads));
	memset(writes, 0, sizeof(writes));
	memset(dbi_writes, 0, sizeof(dbi_writes));
	via_firmware = true;
}

static void check_up(int i)
{
	struct apple_pcie_port *p = &ports[i];

	assert(!p->link_failed && !p->irq_disabled && !perst[i].asserted);
	assert(darts[i].resumed && !darts[i].gated && rps[i].restored);
	assert(!rps[i].disconnected && !fns[i].disconnected);
	assert(regs[i][PORT_LINKSTS / 4] & PORT_LINKSTS_UP);
	assert(regs[i][PORT_INTMSK / 4] == 0xfb512f0u + i);
	assert(regs[i][PORT_MSICFG / 4] == (PORT_MSICFG_EN | 0x50));
	assert(regs[i][PORT_MSIBASE / 4] == 0x40u + i);
	assert(regs[i][MSIADDR / 4] == 0xfffff000 && regs[i][MSIADDR_HI / 4] == 0x7);
	for (int j = 0; j < RIDS; j++)
		assert(regs[i][(RID2SID + 4 * j) / 4] == 0x80000000u + 0x100 * i + j);
	for (int j = 0; j < VECS; j++)
		assert(regs[i][(MSIMAP + 4 * j) / 4] == 0x80000010u + 0x100 * i + j);
	assert(!!(regs[i][PORT_APPCLK / 4] & PORT_APPCLK_CGDIS) == !!i);
	/* The loader's width and speed, and not the reset values 4 and x4 */
	assert(*ecam_reg(i, NEO_DBI_CAP_LNKCAP) == (0x10u | (i ? 1 : 2)));
	assert(*ecam_reg(i, NEO_DBI_CAP_LNKCAP2) == (i ? 0x2u : 0x6u));
	assert(FIELD_GET(NEO_DBI_PORT_LINK_MODE, *ecam_reg(i, NEO_DBI_PORT_LINK_CONTROL)) == 1);
	assert(FIELD_GET(NEO_DBI_LINK_WIDTH, *ecam_reg(i, NEO_DBI_WIDTH_SPEED_CONTROL)) == 1);
	assert(!(*ecam_reg(i, NEO_DBI_RO_WR) & NEO_DBI_RO_WR_EN));
	assert(!apple_pcie_t8132_port_lost(&pcie, &root_bus, rps[i].devfn));
	assert(!apple_pcie_t8132_port_lost(&pcie, &child_bus[i], 0));
}

static void check_lost(int i)
{
	assert(ports[i].link_failed && ports[i].irq_disabled);
	assert(rps[i].disconnected && fns[i].disconnected);
	assert(!(regs[i][PORT_LTSSMCTL / 4] & PORT_LTSSMCTL_START));
	assert(!(regs[i][PORT_LINKSTS / 4] & PORT_LINKSTS_UP));
	assert(apple_pcie_t8132_port_lost(&pcie, &root_bus, rps[i].devfn));
	assert(apple_pcie_t8132_port_lost(&pcie, &child_bus[i], PCI_DEVFN(3, 1)));
	bridge_below.devfn = PCI_DEVFN(5, 0);
	far_bus = (struct pci_bus){ &child_bus[i], &bridge_below, 0 };
	assert(apple_pcie_t8132_port_lost(&pcie, &far_bus, 0));
}

static void sleep_and_wake(void)
{
	assert(!apple_pcie_t8132_suspend_noirq(&pcie));
	assert(pcie.t8132_sleep_down && host.awake_path);
	lose_power();
	assert(!apple_pcie_t8132_resume_noirq(&pcie));
	assert(!pcie.t8132_sleep_down);
}

int main(void)
{
	unsigned int before;

	/* Three good cycles */
	boot();
	for (unsigned int n = 1; n <= 3; n++) {
		sleep_and_wake();
		for (int i = 0; i < PORTS; i++) {
			check_up(i);
			assert(ups[i] == n);
		}
	}

	/* A refused sleep: nothing was lost and nothing is written */
	boot();
	assert(!apple_pcie_t8132_suspend_noirq(&pcie));
	memset(writes, 0, sizeof(writes));
	via_firmware = false;
	assert(!apple_pcie_t8132_resume_noirq(&pcie));
	for (int i = 0; i < PORTS; i++)
		assert(!ports[i].irq_disabled && !writes[i] && !ups[i] && !darts[i].resumed);

	/*
	 * Either port failing at each wait: both clock acks, ready, not busy, link up. The other
	 * one comes back, and the DART is only restored under a port that's clocked.
	 */
	for (int bad = 0; bad < PORTS; bad++)
		for (int poll = 1; poll <= 5; poll++) {
			u32 rid2sid[RIDS], msimap[VECS];

			boot();
			fail_port = bad;
			fail_poll = poll;
			sleep_and_wake();
			check_lost(bad);
			check_up(!bad);
			assert(perst[bad].asserted && !ups[bad] && ups[!bad] == 1);
			assert(darts[bad].resumed == (poll == 5));
			assert(!!dbi_writes[bad] == (poll == 5));

			/* The next sleep keeps the good copy and leaves the lost port alone. */
			memcpy(rid2sid, ports[bad].saved_rid2sid, sizeof(rid2sid));
			memcpy(msimap, ports[bad].saved_msimap, sizeof(msimap));
			before = ports[bad].saved_intmask;
			fail_port = -1;
			sleep_and_wake();
			check_lost(bad);
			check_up(!bad);
			assert(!writes[bad] && !dbi_writes[bad] && !ups[bad] && ups[!bad] == 2);
			assert(!memcmp(rid2sid, ports[bad].saved_rid2sid, sizeof(rid2sid)));
			assert(!memcmp(msimap, ports[bad].saved_msimap, sizeof(msimap)));
			assert(before == 0xfb512f0u + bad && before == ports[bad].saved_intmask);
		}

	/* A DART that can't be restored: no link is trained over it. */
	boot();
	darts[0].fails = true;
	sleep_and_wake();
	check_lost(0);
	check_up(1);
	assert(perst[0].asserted && darts[0].gated);

	/* PERST# that can't be driven */
	boot();
	perst[1].stuck = true;
	sleep_and_wake();
	check_lost(1);
	check_up(0);

	/* s2idle APCIe power-cycle restores both ports without pm_resume_via_firmware() */
	boot();
	assert(!apple_pcie_t8132_suspend_noirq(&pcie));
	lose_power();
	via_firmware = false;
	s2idle_apcie_lowered = true;
	s2idle_ans_failed = false;
	assert(!apple_pcie_t8132_resume_noirq(&pcie));
	for (int i = 0; i < PORTS; i++) {
		check_up(i);
		assert(ups[i] == 1);
	}

	/* s2idle APCIe raise failure disconnects every port without MMIO */
	boot();
	assert(!apple_pcie_t8132_suspend_noirq(&pcie));
	lose_power();
	via_firmware = false;
	s2idle_apcie_lowered = true;
	s2idle_ans_failed = true;
	assert(!apple_pcie_t8132_resume_noirq(&pcie));
	for (int i = 0; i < PORTS; i++) {
		check_lost(i);
		assert(perst[i].asserted && !reads[i] && !writes[i] && !dbi_writes[i]);
		assert(!ups[i] && !darts[i].resumed);
	}
	s2idle_apcie_lowered = false;
	s2idle_ans_failed = false;

	puts("PASS: T8132 APCIe deep sleep, failed restores and the sleep after them");
	return 0;
}
