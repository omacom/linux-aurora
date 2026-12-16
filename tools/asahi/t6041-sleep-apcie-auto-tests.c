// SPDX-License-Identifier: GPL-2.0-only
/* Host regression test for T6041 sleep APCIe auto-PM wake before GP PCIe save/stop/restore. */
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;

#define __iomem
#define BIT(n) (1U << (n))
#define GENMASK(h, l) ((~0U << (l)) & (~0U >> (31 - (h))))
#define FIELD_GET(m, v) (((v) & (m)) >> __builtin_ctz(m))
#define FIELD_PREP(m, v) (((u32)(v) << __builtin_ctz(m)) & (m))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))

#define PS_AUTO_ENABLE		BIT(28)
#define PS_AUTO_STATE		GENMASK(27, 24)
#define PS_BUSY			BIT(11)
#define PS_FLAGS		GENMASK(9, 8)
#define PS_ACTUAL		GENMASK(7, 4)
#define PS_TARGET		GENMASK(3, 0)

#define SPMI_NOTIFY_MASK	0x40
#define AMCC_MAX_GROUPS		8
#define AMCC_PLANE_STRIDE	0x40000
#define AOP_PS_WORDS		44
#define WAKE_WORDS		9
#define WAKE_MASK_OFF		0x0c

#define T6041_GP_PORTS		4
#define APCIE_PORT_L2		0x088
#define APCIE_PORT_L2_ENTER	0x11
#define APCIE_PORT_L2_BUSY	BIT(0)
#define APCIE_PORT_INTSTAT	0x100
#define APCIE_PORT_INTMSK	0x104
#define APCIE_PORT_INT_LINK	GENMASK(7, 4)
#define APCIE_PORT_PERST_GUARD	0x13c
#define APCIE_PORT_LINKSTS	0x208
#define APCIE_PORT_LINKSTS_UP	BIT(0)
#define APCIE_PORT_LINKSTS_L2	BIT(6)
#define APCIE_PORT_APPCLK	0x800
#define APCIE_PORT_APPCLK_EN	BIT(0)
#define APCIE_PORT_APPCLK_CGDIS	BIT(8)
#define APCIE_PORT_STATUS	0x804
#define APCIE_PORT_STATUS_READY	BIT(0)
#define APCIE_PORT_PERST	0x82c
#define APCIE_PHY_CLK0REQ	BIT(0)
#define APCIE_PHY_CLK1REQ	BIT(1)
#define APCIE_PHY_CLK0ACK	BIT(2)
#define APCIE_PHY_CLK1ACK	BIT(3)
#define APCIE_PHY_RESET		BIT(4)
#define APCIE_PHY_EN0		BIT(9)
#define APCIE_PHY_EN1		BIT(10)
#define APCIE_PHY_REFCLKCGEN	(BIT(30) | BIT(31))
#define APCIE_PORT_STOP_US	5000
#define APCIE_PORT_L2_WAIT_US	50000
#define APCIE_PERST_HOLD_US	1000
#define GPIO_PIN_DATA		BIT(0)

#define read_sysreg(r) (sizeof(#r) ? 0ULL : 0ULL)
#define read_sysreg_s(r) (sizeof(#r) ? 0ULL : 0ULL)
#define udelay(us) ((void)(us))
#define t6041_spin_us(us) ((void)(us))

static bool test_bit(unsigned int bit, const unsigned long *addr)
{
	return !!(addr[bit / (sizeof(unsigned long) * 8)] &
		  (1UL << (bit % (sizeof(unsigned long) * 8))));
}

/* ACTUAL_ENUM */

struct t6041_sleep {
	void __iomem **ps_restore;
	unsigned int n_restore;
	unsigned long ps_memory[1];
	unsigned long ps_auto_pending[1];
	void __iomem *ps_spmi_a0;
	void __iomem *ps_apcie[T6041_APCIE_PS_COUNT];
	void __iomem *cluster;
	void __iomem *clkgen;
	void __iomem *spmi;
	void __iomem *spmi_a0;
	void __iomem *pmc;
	unsigned int ngroups;
	void __iomem *amccb[AMCC_MAX_GROUPS];
	void __iomem *wake;
	void __iomem *perf;
	void __iomem *aop_ps;
	void __iomem *gpio;
	unsigned int npins;
	unsigned long gpio_skip[8];
	u32 *gpio_pre;
	void __iomem *gp_port[T6041_GP_PORTS];
	void __iomem *gp_phy[T6041_GP_PORTS];
	int gp_perst[T6041_GP_PORTS];
	bool gp_perst_low[T6041_GP_PORTS];
	u32 gp_phy_pre[T6041_GP_PORTS];
	u32 gp_app_pre[T6041_GP_PORTS];
	u32 gp_perst_pre[T6041_GP_PORTS];
	unsigned int gp_up;
	bool gp_saved;
	unsigned int apcie_wake_late;
	unsigned int gp_stop_late;
	u64 cntkctl;
	u64 siq_cfg;
	u32 *ps_pre;
	u32 pre_perf[2];
	u32 pre_pmc[5];
	u32 pre_clk[4];
	u32 pre_mask[2];
	u32 pre_wake[WAKE_WORDS];
	u32 pre_votes[5];
	u32 pre_disp_cluster[2];
	u32 pre_ways[4 * AMCC_MAX_GROUPS];
	u32 pre_cache[4 * AMCC_MAX_GROUPS];
	bool mcc_restore_pending;
	bool pre_a0;
	u32 aop_pre[AOP_PS_WORDS];
};

static u32 ps_apcie_regs[T6041_APCIE_PS_COUNT];
static unsigned int ps_apcie_writes[T6041_APCIE_PS_COUNT];
static unsigned int ps_apcie_pending[T6041_APCIE_PS_COUNT];
static u32 ps_apcie_pending_actual[T6041_APCIE_PS_COUNT];
static bool ps_apcie_stuck[T6041_APCIE_PS_COUNT];
static u32 ps_spmi_a0_reg;
static u32 gp_phy_regs[2];
static u32 gp_port_regs[2][0x900 / 4];
static u32 gpio_regs[16];
static u32 pmc_regs[0xb0000 / 4];
static u32 cluster_regs[0x20 / 4];
static u32 perf_regs[0x500 / 4];
static u32 clkgen_regs[0x100 / 4];
static u32 spmi_regs[0x100 / 4];
static u32 wake_regs[0x100 / 4];
static u32 aop_ps_regs[AOP_PS_WORDS * 2];

static int find_ps_apcie_idx(const void *addr)
{
	unsigned int i;

	for (i = 0; i < T6041_APCIE_PS_COUNT; i++)
		if (addr == &ps_apcie_regs[i])
			return (int)i;
	return -1;
}

static bool addr_in_gp_block(const void *addr, int *port_out, bool *is_phy)
{
	unsigned int i;

	for (i = 0; i < 2; i++) {
		if (addr == &gp_phy_regs[i]) {
			*port_out = (int)i;
			*is_phy = true;
			return true;
		}
		if ((const char *)addr >= (const char *)gp_port_regs[i] &&
		    (const char *)addr < (const char *)gp_port_regs[i] + sizeof(gp_port_regs[i])) {
			*port_out = (int)i;
			*is_phy = false;
			return true;
		}
	}
	return false;
}

static bool apcie_parents_active(int idx)
{
	switch (idx) {
	case T6041_APCIE_SYS_GP:
		return FIELD_GET(PS_ACTUAL, ps_apcie_regs[T6041_APCIE_GP]) == 0xf;
	case T6041_APCIE_SYS_ST0:
		return FIELD_GET(PS_ACTUAL, ps_apcie_regs[T6041_APCIE_ST0]) == 0xf;
	case T6041_APCIE_SYS_ST1:
		return FIELD_GET(PS_ACTUAL, ps_apcie_regs[T6041_APCIE_ST1]) == 0xf;
	case T6041_APCIE_PHY_SW:
		return FIELD_GET(PS_ACTUAL, ps_apcie_regs[T6041_APCIE_SYS_GP]) == 0xf &&
		       FIELD_GET(PS_ACTUAL, ps_apcie_regs[T6041_APCIE_SYS_ST0]) == 0xf &&
		       FIELD_GET(PS_ACTUAL, ps_apcie_regs[T6041_APCIE_SYS_ST1]) == 0xf;
	default:
		return true;
	}
}

static void update_port_ready(int p)
{
	bool clk_ok = (gp_phy_regs[p] & APCIE_PHY_CLK0ACK) &&
		      (gp_phy_regs[p] & APCIE_PHY_CLK1ACK) &&
		      !(gp_phy_regs[p] & APCIE_PHY_RESET) &&
		      (gp_phy_regs[p] & APCIE_PHY_EN0) &&
		      (gp_phy_regs[p] & APCIE_PHY_EN1) &&
		      (gp_port_regs[p][APCIE_PORT_APPCLK / 4] & APCIE_PORT_APPCLK_EN) &&
		      (gp_port_regs[p][APCIE_PORT_PERST / 4] & BIT(0));

	if (clk_ok)
		gp_port_regs[p][APCIE_PORT_STATUS / 4] |= APCIE_PORT_STATUS_READY;
	else
		gp_port_regs[p][APCIE_PORT_STATUS / 4] &= ~APCIE_PORT_STATUS_READY;
}

static u32 readl(const void __iomem *addr)
{
	int idx = find_ps_apcie_idx(addr);
	int p;
	bool is_phy;

	if (idx >= 0 && ps_apcie_pending[idx] > 0) {
		ps_apcie_pending[idx]--;
		if (ps_apcie_pending[idx] == 0)
			ps_apcie_regs[idx] = (ps_apcie_regs[idx] & ~PS_ACTUAL) |
					     FIELD_PREP(PS_ACTUAL, ps_apcie_pending_actual[idx]);
	}

	if (addr_in_gp_block(addr, &p, &is_phy)) {
		assert(FIELD_GET(PS_ACTUAL, ps_apcie_regs[T6041_APCIE_GP]) == 0xf);
		assert(FIELD_GET(PS_ACTUAL, ps_apcie_regs[T6041_APCIE_SYS_GP]) == 0xf);
	}
	return *(const u32 *)addr;
}

static void writel(u32 val, void __iomem *addr)
{
	int idx = find_ps_apcie_idx(addr);
	int p;
	bool is_phy;

	if (idx >= 0) {
		u32 target = FIELD_GET(PS_TARGET, val);
		u32 actual = FIELD_GET(PS_ACTUAL, ps_apcie_regs[idx]);

		ps_apcie_writes[idx]++;
		ps_apcie_pending[idx] = 0;
		if (!(val & PS_AUTO_ENABLE) && !ps_apcie_stuck[idx]) {
			if (target == 0) {
				actual = 0;
			} else if (target == 0xf && apcie_parents_active(idx)) {
				if (actual != target) {
					ps_apcie_pending[idx] = 2;
					ps_apcie_pending_actual[idx] = target;
				}
			}
		}
		ps_apcie_regs[idx] = (val & ~PS_ACTUAL) | FIELD_PREP(PS_ACTUAL, actual);
		return;
	}

	if (addr_in_gp_block(addr, &p, &is_phy)) {
		assert(FIELD_GET(PS_ACTUAL, ps_apcie_regs[T6041_APCIE_GP]) == 0xf);
		assert(FIELD_GET(PS_ACTUAL, ps_apcie_regs[T6041_APCIE_SYS_GP]) == 0xf);
		if (is_phy) {
			if (val & APCIE_PHY_CLK0REQ)
				val |= APCIE_PHY_CLK0ACK;
			else
				val &= ~APCIE_PHY_CLK0ACK;
			if (val & APCIE_PHY_CLK1REQ)
				val |= APCIE_PHY_CLK1ACK;
			else
				val &= ~APCIE_PHY_CLK1ACK;
			gp_phy_regs[p] = val;
			update_port_ready(p);
			return;
		}
		size_t off = (const char *)addr - (const char *)gp_port_regs[p];

		*(u32 *)addr = val;
		if (off == APCIE_PORT_L2 && val == APCIE_PORT_L2_ENTER) {
			gp_port_regs[p][APCIE_PORT_L2 / 4] &= ~APCIE_PORT_L2_BUSY;
			gp_port_regs[p][APCIE_PORT_LINKSTS / 4] &= ~APCIE_PORT_LINKSTS_UP;
			gp_port_regs[p][APCIE_PORT_LINKSTS / 4] |= APCIE_PORT_LINKSTS_L2;
		}
		update_port_ready(p);
		return;
	}

	*(u32 *)addr = val;
}

#define t6041_poll_until_us(reg, val, cond, timeout_us) ({ \
	int __ret = -110; \
	(void)(timeout_us); \
	for (int __i = 0; __i < 4; __i++) { \
		(val) = readl(reg); \
		if (cond) { \
			__ret = 0; \
			break; \
		} \
	} \
	__ret; \
})

#define readl_poll_timeout_atomic(reg, val, cond, sleep_us, timeout_us) \
	((void)(sleep_us), t6041_poll_until_us(reg, val, cond, timeout_us))

/* One word covers all registers of the model. */
#define __set_bit(bit, addr) ((addr)[0] |= BIT(bit))

static inline bool __test_and_clear_bit(unsigned int bit, unsigned long *addr)
{
	bool was_set = test_bit(bit, addr);

	addr[0] &= ~BIT(bit);
	return was_set;
}

static bool held;
static int wake_checks, wake_on_check;
static int enclave_error, enclave_calls, mcc_calls;

#define dev_err(...) ((void)0)
#define spin_table_hold_parked() (assert(!held), held = true, 0)
#define spin_table_unhold_parked() (assert(held), held = false)
#define apple_sleep_coprocs_check_all() 0
#define pm_wakeup_pending() (++wake_checks == wake_on_check)
#define apple_sleep_enclave_stop_all() (enclave_calls++, enclave_error)

static inline void t6041_mcc_active(struct t6041_sleep *s)
{
	for (unsigned int i = 0; i < s->n_restore; i++) {
		if (!test_bit(i, s->ps_auto_pending))
			continue;
		assert(!(ps_apcie_regs[i] & PS_AUTO_ENABLE));
		assert((ps_apcie_regs[i] & PS_ACTUAL) == PS_ACTUAL);
	}
	mcc_calls++;
}

/* ACTUAL_FUNCTIONS */

static void *ps_restore_arr[T6041_APCIE_PS_COUNT];
static u32 ps_pre_arr[T6041_APCIE_PS_COUNT];
static u32 gpio_pre_arr[16];

static void init_sleep(struct t6041_sleep *s)
{
	unsigned int i;

	held = false;
	wake_checks = 0;
	wake_on_check = 0;
	enclave_error = 0;
	enclave_calls = 0;
	mcc_calls = 0;
	memset(s, 0, sizeof(*s));
	memset(ps_apcie_regs, 0, sizeof(ps_apcie_regs));
	memset(ps_apcie_writes, 0, sizeof(ps_apcie_writes));
	memset(ps_apcie_pending, 0, sizeof(ps_apcie_pending));
	memset(ps_apcie_pending_actual, 0, sizeof(ps_apcie_pending_actual));
	memset(ps_apcie_stuck, 0, sizeof(ps_apcie_stuck));
	memset(gp_phy_regs, 0, sizeof(gp_phy_regs));
	memset(gp_port_regs, 0, sizeof(gp_port_regs));
	memset(gpio_regs, 0, sizeof(gpio_regs));
	memset(ps_pre_arr, 0, sizeof(ps_pre_arr));

	for (i = 0; i < T6041_APCIE_PS_COUNT; i++) {
		s->ps_apcie[i] = &ps_apcie_regs[i];
		ps_restore_arr[i] = &ps_apcie_regs[i];
	}
	s->ps_restore = ps_restore_arr;
	s->n_restore = T6041_APCIE_PS_COUNT;
	s->ps_pre = ps_pre_arr;
	s->ps_spmi_a0 = &ps_spmi_a0_reg;
	s->cluster = cluster_regs;
	s->clkgen = clkgen_regs;
	s->spmi = spmi_regs;
	s->spmi_a0 = spmi_regs;
	s->pmc = pmc_regs;
	s->wake = wake_regs;
	s->perf = perf_regs;
	s->aop_ps = aop_ps_regs;
	s->gpio = gpio_regs;
	s->npins = 8;
	s->gpio_pre = gpio_pre_arr;

	for (i = 0; i < T6041_GP_PORTS; i++)
		s->gp_perst[i] = -1;
	for (i = 0; i < 2; i++) {
		s->gp_port[i] = gp_port_regs[i];
		s->gp_phy[i] = &gp_phy_regs[i];
		s->gp_perst[i] = (int)(4 + i);
		s->gp_perst_low[i] = true;
	}
}

static void setup_live_gp_ports(void)
{
	for (int p = 0; p < 2; p++) {
		gp_phy_regs[p] = APCIE_PHY_CLK0REQ | APCIE_PHY_CLK1REQ |
				 APCIE_PHY_CLK0ACK | APCIE_PHY_CLK1ACK |
				 APCIE_PHY_EN0 | APCIE_PHY_EN1 |
				 APCIE_PHY_REFCLKCGEN;
		gp_port_regs[p][APCIE_PORT_APPCLK / 4] = APCIE_PORT_APPCLK_EN;
		gp_port_regs[p][APCIE_PORT_PERST / 4] = BIT(0);
		gp_port_regs[p][APCIE_PORT_LINKSTS / 4] = APCIE_PORT_LINKSTS_UP;
		gp_port_regs[p][APCIE_PORT_STATUS / 4] = APCIE_PORT_STATUS_READY;
		gpio_regs[4 + p] = GPIO_PIN_DATA;
	}
}

/*
 * Case 1: sleep #2 with apcie_sys_gp and apcie_phy_sw auto-clock-gated
 * (ACTUAL=4, TARGET=f, AUTO_ENABLE=1), as measured on J616c after wake #1.
 */
static void test_sleep2_clkgated_sys_gp(void)
{
	struct t6041_sleep s;

	init_sleep(&s);
	setup_live_gp_ports();

	ps_apcie_regs[T6041_APCIE_ANS] = 0x1f00004f;
	ps_apcie_regs[T6041_APCIE_GP] = 0x000002ff;
	ps_apcie_regs[T6041_APCIE_SYS_GP] = 0x1f00034f;
	ps_apcie_regs[T6041_APCIE_ST0] = 0x1f0000ff;
	ps_apcie_regs[T6041_APCIE_SYS_ST0] = 0x1f00004f;
	ps_apcie_regs[T6041_APCIE_ST1] = 0x1f0000ff;
	ps_apcie_regs[T6041_APCIE_SYS_ST1] = 0x1f00004f;
	ps_apcie_regs[T6041_APCIE_PHY_SW] = 0x1f00024f;

	t6041_save(&s);

	/* Pre-sleep auto-PM snapshot must stay intact for wake restore. */
	assert(s.ps_pre[T6041_APCIE_SYS_GP] == 0x1f00034f);
	assert(s.ps_pre[T6041_APCIE_PHY_SW] == 0x1f00024f);

	/* Active APCIe domains must be woken out of auto-PM before saving GP ports. */
	assert(FIELD_GET(PS_ACTUAL, ps_apcie_regs[T6041_APCIE_SYS_GP]) == 0xf);
	assert(!(ps_apcie_regs[T6041_APCIE_SYS_GP] & PS_AUTO_ENABLE));
	assert(FIELD_GET(PS_ACTUAL, ps_apcie_regs[T6041_APCIE_PHY_SW]) == 0xf);
	assert(!(ps_apcie_regs[T6041_APCIE_PHY_SW] & PS_AUTO_ENABLE));

	assert(s.apcie_wake_late == 0);
	assert(s.gp_saved);
	assert(s.gp_up == 0x3);
	assert(s.gp_app_pre[0] == APCIE_PORT_APPCLK_EN);
	assert(s.gp_perst_pre[0] == BIT(0));

	/* Stopping the GP ports must now run instead of skipping on clkgated PHY_SW. */
	t6041_gp_ports_stop(&s);
	assert(s.gp_stop_late == 0);
	for (int p = 0; p < 2; p++) {
		assert(!(gp_port_regs[p][APCIE_PORT_APPCLK / 4] & APCIE_PORT_APPCLK_EN));
		assert(gp_port_regs[p][APCIE_PORT_PERST / 4] == 0);
		assert(gp_phy_regs[p] & APCIE_PHY_RESET);
		assert(!(gp_phy_regs[p] & APCIE_PHY_CLK0REQ));
		assert(!(gpio_regs[4 + p] & GPIO_PIN_DATA));
	}
}

/*
 * Case 2: wake-side t6041_gp_pcie_clk() when both apcie_gp and apcie_sys_gp
 * are auto-clock-gated (e.g. if t6041_ps_restore() restored auto-PM without
 * t6041_apcie_raise()), exercising parent-before-child wake on wake.
 */
static void test_wake_clkgated_sys_gp(void)
{
	struct t6041_sleep s;
	unsigned int late;

	init_sleep(&s);
	s.gp_saved = true;
	s.gp_up = 0x3;
	for (int p = 0; p < 2; p++) {
		s.gp_phy_pre[p] = APCIE_PHY_CLK0REQ | APCIE_PHY_CLK1REQ |
				  APCIE_PHY_EN0 | APCIE_PHY_EN1;
		s.gp_app_pre[p] = APCIE_PORT_APPCLK_EN;
		s.gp_perst_pre[p] = BIT(0);
		/* Post-sleep hardware reset state: PHY in reset, APPCLK off, PERST 0. */
		gp_phy_regs[p] = APCIE_PHY_RESET;
		gp_port_regs[p][APCIE_PORT_APPCLK / 4] = APCIE_PORT_APPCLK_CGDIS;
		gp_port_regs[p][APCIE_PORT_PERST / 4] = 0;
		gp_port_regs[p][APCIE_PORT_STATUS / 4] = 0;
	}

	ps_apcie_regs[T6041_APCIE_GP] = 0x1f00024f;
	ps_apcie_regs[T6041_APCIE_SYS_GP] = 0x1f00034f;

	late = t6041_gp_pcie_clk(&s);
	assert(late == 0);
	assert(FIELD_GET(PS_ACTUAL, ps_apcie_regs[T6041_APCIE_GP]) == 0xf);
	assert(!(ps_apcie_regs[T6041_APCIE_GP] & PS_AUTO_ENABLE));
	assert(FIELD_GET(PS_ACTUAL, ps_apcie_regs[T6041_APCIE_SYS_GP]) == 0xf);
	assert(ps_apcie_regs[T6041_APCIE_SYS_GP] & PS_AUTO_ENABLE);
	assert(FIELD_GET(PS_AUTO_STATE, ps_apcie_regs[T6041_APCIE_SYS_GP]) == 0xf);
	for (int p = 0; p < 2; p++) {
		assert(gp_port_regs[p][APCIE_PORT_APPCLK / 4] & APCIE_PORT_APPCLK_EN);
		assert(gp_port_regs[p][APCIE_PORT_PERST / 4] == BIT(0));
		assert(!(gp_phy_regs[p] & APCIE_PHY_RESET));
		assert(gp_port_regs[p][APCIE_PORT_STATUS / 4] & APCIE_PORT_STATUS_READY);
	}
}

/*
 * Case 3: genuinely off APCIe domains (TARGET=0) must never be written or raised.
 */
static void test_off_domains_untouched(void)
{
	struct t6041_sleep s;

	init_sleep(&s);
	ps_apcie_regs[T6041_APCIE_GP] = 0x000002ff;
	ps_apcie_regs[T6041_APCIE_SYS_GP] = 0x00000000;
	ps_apcie_regs[T6041_APCIE_PHY_SW] = 0x10000000;

	t6041_save(&s);

	assert(ps_apcie_writes[T6041_APCIE_SYS_GP] == 0);
	assert(ps_apcie_writes[T6041_APCIE_PHY_SW] == 0);
	assert(!s.gp_saved);
	assert(s.gp_up == 0);
}

/*
 * Case 4: parent-before-child ordering when every APCIe parent and child starts
 * in hardware auto-clock-gate (ACTUAL=4, TARGET=f, AUTO_ENABLE=1).
 */
static void test_parent_before_child_wake(void)
{
	struct t6041_sleep s;
	unsigned int i;

	init_sleep(&s);
	setup_live_gp_ports();

	for (i = 0; i < T6041_APCIE_PS_COUNT; i++)
		ps_apcie_regs[i] = 0x1f00024f;

	t6041_save(&s);

	for (i = 0; i < T6041_APCIE_PS_COUNT; i++) {
		assert(FIELD_GET(PS_ACTUAL, ps_apcie_regs[i]) == 0xf);
		assert(!(ps_apcie_regs[i] & PS_AUTO_ENABLE));
	}
	assert(s.apcie_wake_late == 0);
	assert(s.gp_saved);
	assert(s.gp_up == 0x3);
}

/*
 * Case 5: a domain that fails to reach ACTUAL=f within the poll budget must
 * report its failure via apcie_wake_late on save and late on wake.
 */
static void test_wake_timeout_reported(void)
{
	struct t6041_sleep s;
	unsigned int late;

	init_sleep(&s);
	setup_live_gp_ports();
	ps_apcie_regs[T6041_APCIE_GP] = 0x000002ff;
	ps_apcie_regs[T6041_APCIE_SYS_GP] = 0x1f00034f;
	ps_apcie_stuck[T6041_APCIE_SYS_GP] = true;

	t6041_save(&s);
	assert(s.apcie_wake_late == BIT(T6041_APCIE_SYS_GP));
	assert(!s.gp_saved);
	assert(s.gp_up == 0);

	init_sleep(&s);
	s.gp_saved = true;
	s.gp_up = 0x3;
	ps_apcie_regs[T6041_APCIE_GP] = 0x000002ff;
	ps_apcie_regs[T6041_APCIE_SYS_GP] = 0x1f00034f;
	ps_apcie_stuck[T6041_APCIE_SYS_GP] = true;

	late = t6041_gp_pcie_clk(&s);
	assert(late == 0x3);
	assert(ps_apcie_regs[T6041_APCIE_SYS_GP] & PS_AUTO_ENABLE);
}

#ifdef TEST_MEMORY_PREPARE
/* Reuse three model words for memory domains, including a fused-off channel. */
static void test_memory_refusal_and_retry(void)
{
	static u32 planes[4 * AMCC_PLANE_STRIDE / sizeof(u32)];
	struct t6041_sleep s;
	unsigned int first = T6041_APCIE_ANS, second = T6041_APCIE_GP;
	unsigned int fused = T6041_APCIE_SYS_GP;
	u32 first_pre = PS_TARGET | PS_AUTO_ENABLE;
	u32 second_pre = first_pre | FIELD_PREP(PS_AUTO_STATE, 4) | FIELD_PREP(PS_ACTUAL, 4);

	init_sleep(&s);
	s.ngroups = 1;
	s.amccb[0] = planes;
	planes[0x2800 / 4] = 7;
	planes[0x2804 / 4] = 5;
	s.ps_apcie[first] = NULL;
	s.ps_apcie[second] = NULL;
	s.ps_apcie[fused] = NULL;
	s.gp_port[0] = NULL;
	s.ps_memory[0] = BIT(first) | BIT(second) | BIT(fused);
	ps_apcie_regs[first] = first_pre;
	ps_apcie_regs[second] = second_pre;
	ps_apcie_regs[T6041_APCIE_ST0] = first_pre;
	ps_apcie_stuck[second] = true;

	wake_on_check = 1;
	assert(t6041_prepare_commit(&s) == -EBUSY);
	assert(!held && !enclave_calls && !ps_apcie_writes[first]);

	/* No SEP request and no AUTO re-arm while the PMP is live. */
	wake_on_check = 0;
	assert(t6041_prepare_commit(&s) == -ETIMEDOUT);
	assert(!held && !enclave_calls);
	assert(!(ps_apcie_regs[first] & PS_AUTO_ENABLE));
	assert(!(ps_apcie_regs[second] & PS_AUTO_ENABLE));
	assert(t6041_prepare_commit(&s) == -ETIMEDOUT);
	assert(!held && !enclave_calls);

	ps_apcie_stuck[second] = false;
	ps_apcie_regs[second] |= PS_ACTUAL;
	wake_on_check = wake_checks + 2;
	assert(t6041_prepare_commit(&s) == -EBUSY);
	assert(!held && !enclave_calls);

	enclave_error = -EBUSY;
	assert(t6041_prepare_commit(&s) == -EBUSY);
	assert(!held && enclave_calls == 1);
	assert(!ps_apcie_writes[fused]);

	/* A successful retry must retain both AUTO_STATE values, including zero. */
	enclave_error = 0;
	assert(t6041_prepare_commit(&s) == 0);
	assert(held && enclave_calls == 2);
	t6041_save(&s);
	assert(s.ps_pre[first] == first_pre && s.ps_pre[second] == second_pre);
	ps_apcie_regs[first] |= PS_AUTO_STATE | PS_AUTO_ENABLE;
	ps_apcie_regs[second] &= ~(PS_AUTO_STATE | PS_ACTUAL);
	ps_apcie_regs[T6041_APCIE_ST0] |= PS_AUTO_STATE;
	/* A late wake must not reach a gated plane. */
	assert(t6041_ps_restore(&s) == 1);
	assert(!mcc_calls && s.ps_auto_pending[0] && s.mcc_restore_pending);

	/* Another suspend must not save the unrestored cache state over the original. */
	spin_table_unhold_parked();
	planes[0x2800 / 4] = 1;
	planes[0x2804 / 4] = 0;
	ps_apcie_regs[second] |= PS_ACTUAL;
	assert(t6041_prepare_commit(&s) == 0);
	t6041_save(&s);
	assert(s.pre_ways[0] == 7 && s.pre_cache[0] == 5);
	assert(t6041_ps_restore(&s) == 0);
	assert(mcc_calls == 1 && !s.ps_auto_pending[0] && !s.mcc_restore_pending);
	assert(ps_apcie_regs[first] & PS_AUTO_ENABLE);
	assert(!(ps_apcie_regs[first] & PS_AUTO_STATE));
	assert(ps_apcie_regs[second] & PS_AUTO_ENABLE);
	assert(FIELD_GET(PS_AUTO_STATE, ps_apcie_regs[second]) == 4);
	assert(ps_apcie_regs[T6041_APCIE_ST0] & PS_AUTO_ENABLE);
	assert(!(ps_apcie_regs[T6041_APCIE_ST0] & PS_AUTO_STATE));
	assert(!ps_apcie_writes[fused]);
}
#endif

int main(void)
{
	test_sleep2_clkgated_sys_gp();
	test_wake_clkgated_sys_gp();
	test_off_domains_untouched();
	test_parent_before_child_wake();
	test_wake_timeout_reported();
#ifdef TEST_MEMORY_PREPARE
	test_memory_refusal_and_retry();
#endif
	printf("PASS: t6041-sleep auto-PM tests\n");
	return 0;
}
