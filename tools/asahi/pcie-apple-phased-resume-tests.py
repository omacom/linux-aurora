#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Exercise apple_pcie_hib_ports_phased() parallel PORT_LINKSTS polling and post-link IRQ unmask."""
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


def build_production(src: str) -> str:
    fns = [
        "apple_pcie_hib_port_failed",
        "apple_pcie_hib_port_finish_phased",
        "apple_pcie_hib_ports_phased",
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

#define BIT(nr) (1U << (nr))
#define PORT_INTSTAT 0x100
#define PORT_INTMSK 0x104
#define PORT_INT_LINK_UP 12
#define PORT_STATUS 0x204
#define PORT_STATUS_READY BIT(0)
#define PORT_LINKSTS 0x208
#define PORT_LINKSTS_UP BIT(0)
#define PORT_APPCLK 0x800
#define PORT_APPCLK_EN BIT(0)
#define PORT_PERST_OFF BIT(0)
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

#define list_entry(ptr, type, member) container_of(ptr, type, member)
#define list_first_entry(ptr, type, member) list_entry((ptr)->next, type, member)
#define list_next_entry(pos, member) list_entry((pos)->member.next, typeof(*(pos)), member)
#define list_entry_is_head(pos, head, member) (&(pos)->member == (head))
#define list_for_each_entry(pos, head, member) \
	for (pos = list_first_entry(head, typeof(*pos), member); \
	     !list_entry_is_head(pos, head, member); \
	     pos = list_next_entry(pos, member))

struct device {
	int id;
};

struct device_node {
	const char *name;
};

struct gpio_desc {
	int value;
};

struct hw_info {
	u32 port_perst;
	unsigned int pwren_on_ms;
};

struct apple_pcie_port {
	struct list_head entry;
	struct device_node *np;
	uint8_t *base;
	struct gpio_desc *perst_gpio;
	struct gpio_desc *pwren_gpio;
	bool hib_link_up;
	bool hib_cold;
	bool hib_config_blocked;
	bool hib_retrained;
	bool irq_enabled;
	bool cg_enabled;
	bool started;
	bool link_up_acked;
	bool link_up_acked_before_unmask;
	bool irq_enabled_before_link_up;
	u32 saved_intmask;
	u32 reg_intmsk;
	u32 reg_intstat;
	u32 reg_status;
	unsigned int link_up_after_polls;
	unsigned int link_polls;
	int enable_irq_calls;
	int start_calls;
	int disconnect_calls;
	int refclk_ret;
};

struct apple_pcie {
	struct device *dev;
	const struct hw_info *hw;
	struct list_head ports;
};

static unsigned long jiffies;
static int link_up_timeout = 500;
static unsigned int g_msleep_calls;
static unsigned int g_usleep_link_calls;
static uint8_t g_fake_base[3][0x1000];

static unsigned long msecs_to_jiffies(unsigned int ms)
{
	return ms;
}

static bool time_after_eq(unsigned long a, unsigned long b)
{
	return (long)(a - b) >= 0;
}

static void rmw_set(u32 set, void *addr)
{
	(void)set;
	(void)addr;
}

static int gpiod_direction_output(struct gpio_desc *g, int val)
{
	if (g)
		g->value = val;
	return 0;
}

static int gpiod_set_value_cansleep(struct gpio_desc *g, int val)
{
	if (g)
		g->value = val;
	return 0;
}

static void apple_pcie_hib_disconnect_port(struct apple_pcie *pcie,
					   struct apple_pcie_port *port)
{
	(void)pcie;
	port->disconnect_calls++;
}

static int apple_pcie_setup_refclk(struct apple_pcie *pcie, struct apple_pcie_port *port)
{
	(void)pcie;
	return port->refclk_ret;
}

static int apple_pcie_hib_port_start(struct apple_pcie *pcie, struct apple_pcie_port *port)
{
	(void)pcie;
	port->started = true;
	port->start_calls++;
	port->reg_intmsk = ~0U;
	port->reg_intstat = ~0U;
	return 0;
}

static void apple_pcie_port_enable_cg(struct apple_pcie *pcie, struct apple_pcie_port *port)
{
	(void)pcie;
	port->cg_enabled = true;
}

static u32 apple_pcie_port_readl(struct apple_pcie_port *port, u32 off)
{
	if (off == PORT_STATUS)
		return port->reg_status;
	if (off == PORT_LINKSTS) {
		port->link_polls++;
		if (port->link_up_after_polls &&
		    port->link_polls >= port->link_up_after_polls)
			return PORT_LINKSTS_UP;
		return 0;
	}
	return 0;
}

static void apple_pcie_port_writel(struct apple_pcie_port *port, u32 val, u32 off)
{
	if (off == PORT_INTSTAT) {
		port->reg_intstat = val;
		if (val & BIT(PORT_INT_LINK_UP))
			port->link_up_acked = true;
	} else if (off == PORT_INTMSK) {
		if (val == port->saved_intmask && port->link_up_acked)
			port->link_up_acked_before_unmask = true;
		port->reg_intmsk = val;
	}
}

static void apple_pcie_port_enable_irq(struct apple_pcie_port *port)
{
	bool link_up = port->link_up_after_polls &&
		       port->link_polls >= port->link_up_after_polls;

	if (!link_up)
		port->irq_enabled_before_link_up = true;
	port->irq_enabled = true;
	port->enable_irq_calls++;
}

static void msleep(unsigned int ms)
{
	g_msleep_calls++;
	jiffies += ms;
}

static void usleep_range(unsigned long min, unsigned long max)
{
	(void)min;
	if (max >= 1000) {
		g_usleep_link_calls++;
		jiffies += 1;
	}
}

#define readl_relaxed_poll_timeout(addr, val, cond, delay_us, timeout_us) ({ \
	(void)(addr); (void)(delay_us); (void)(timeout_us); \
	(val) = PORT_STATUS_READY; \
	(cond) ? 0 : -ETIMEDOUT; \
})

#define dev_err(dev, fmt, ...) do { (void)(dev); } while (0)

/* PRODUCTION_CODE */

static void init_port(struct apple_pcie *pcie, struct apple_pcie_port *port,
		      struct device_node *np, struct gpio_desc *perst,
		      struct gpio_desc *pwren, int idx, unsigned int up_after)
{
	memset(port, 0, sizeof(*port));
	memset(np, 0, sizeof(*np));
	np->name = idx == 0 ? "pci@0,0" : (idx == 1 ? "pci@1,0" : "pci@2,0");
	port->np = np;
	port->base = g_fake_base[idx];
	port->perst_gpio = perst;
	port->pwren_gpio = pwren;
	port->hib_link_up = true;
	port->hib_cold = true;
	port->saved_intmask = 0x55aaU;
	port->reg_intmsk = ~0U;
	port->reg_status = PORT_STATUS_READY;
	port->link_up_after_polls = up_after;
	list_add_tail(&port->entry, &pcie->ports);
}

int main(void)
{
	struct apple_pcie pcie;
	struct device dev = { .id = 1 };
	struct hw_info hw = { .port_perst = 0x108, .pwren_on_ms = 100 };
	struct apple_pcie_port p0, p1, p2;
	struct device_node np0, np1, np2;
	struct gpio_desc perst0, perst1, perst2, pwren0, pwren1;

	/*
	 * 1. Two cold ports train in parallel via PORT_LINKSTS_UP without any
	 *    PORT_INT_LINK_UP IRQ firing (storm-masked parent IRQ in noirq).
	 */
	memset(&pcie, 0, sizeof(pcie));
	pcie.dev = &dev;
	pcie.hw = &hw;
	INIT_LIST_HEAD(&pcie.ports);
	jiffies = 1000;
	g_msleep_calls = 0;
	g_usleep_link_calls = 0;

	init_port(&pcie, &p0, &np0, &perst0, &pwren0, 0, 2);
	init_port(&pcie, &p1, &np1, &perst1, &pwren1, 1, 3);

	apple_pcie_hib_ports_phased(&pcie);

	assert(g_msleep_calls == 1);
	assert(g_usleep_link_calls == 2);
	assert(jiffies == 1102);
	assert(p0.hib_retrained && p1.hib_retrained);
	assert(p0.cg_enabled && p1.cg_enabled);
	assert(p0.irq_enabled && p1.irq_enabled);
	assert(p0.enable_irq_calls == 1 && p1.enable_irq_calls == 1);
	assert(!p0.irq_enabled_before_link_up && !p1.irq_enabled_before_link_up);
	assert(p0.link_up_acked_before_unmask && p1.link_up_acked_before_unmask);
	assert(p0.reg_intmsk == p0.saved_intmask);
	assert(p1.reg_intmsk == p1.saved_intmask);
	assert(!p0.hib_config_blocked && p0.hib_link_up && p0.disconnect_calls == 0);
	assert(!p1.hib_config_blocked && p1.hib_link_up && p1.disconnect_calls == 0);

	/*
	 * 2. Shared deadline + sibling isolation: p0 trains immediately, p1
	 *    never raises PORT_LINKSTS_UP and fails cleanly after one timeout.
	 */
	memset(&pcie, 0, sizeof(pcie));
	pcie.dev = &dev;
	pcie.hw = &hw;
	INIT_LIST_HEAD(&pcie.ports);
	jiffies = 2000;
	g_msleep_calls = 0;
	g_usleep_link_calls = 0;

	init_port(&pcie, &p0, &np0, &perst0, &pwren0, 0, 1);
	init_port(&pcie, &p1, &np1, &perst1, &pwren1, 1, 0);

	apple_pcie_hib_ports_phased(&pcie);

	assert(g_msleep_calls == 1);
	assert(jiffies == 2000 + 100 + (unsigned long)link_up_timeout);
	assert(p0.hib_retrained && p0.irq_enabled && !p0.irq_enabled_before_link_up);
	assert(!p1.hib_retrained && !p1.hib_cold && !p1.irq_enabled);
	assert(p1.enable_irq_calls == 0);
	assert(p1.reg_intmsk == ~0U);
	assert(!p0.hib_config_blocked && p0.hib_link_up && p0.disconnect_calls == 0);
	assert(p1.hib_config_blocked && !p1.hib_link_up && p1.disconnect_calls == 1);

	/* 3. All ports failing refclk skip the link poll without sleeping. */
	memset(&pcie, 0, sizeof(pcie));
	pcie.dev = &dev;
	pcie.hw = &hw;
	INIT_LIST_HEAD(&pcie.ports);
	jiffies = 3000;
	g_usleep_link_calls = 0;

	init_port(&pcie, &p0, &np0, &perst0, &pwren0, 0, 1);
	p0.refclk_ret = -ETIMEDOUT;

	apple_pcie_hib_ports_phased(&pcie);

	assert(g_usleep_link_calls == 0);
	assert(!p0.hib_retrained && !p0.hib_cold && p0.start_calls == 0);
	assert(p0.hib_config_blocked && !p0.hib_link_up && p0.disconnect_calls == 1);

	/*
	 * 4. Mixed 3-port desktop topology (e.g. T8112 J473 / T8103 J274):
	 *    two ports with pwren-gpios and one port without pwren-gpios all
	 *    share one 100 ms power-on wait and train in parallel.
	 */
	memset(&pcie, 0, sizeof(pcie));
	pcie.dev = &dev;
	pcie.hw = &hw;
	INIT_LIST_HEAD(&pcie.ports);
	jiffies = 4000;
	g_msleep_calls = 0;
	g_usleep_link_calls = 0;
	memset(&pwren0, 0, sizeof(pwren0));
	memset(&pwren1, 0, sizeof(pwren1));

	init_port(&pcie, &p0, &np0, &perst0, &pwren0, 0, 2);
	init_port(&pcie, &p1, &np1, &perst1, &pwren1, 1, 1);
	init_port(&pcie, &p2, &np2, &perst2, NULL, 2, 3);

	apple_pcie_hib_ports_phased(&pcie);

	assert(g_msleep_calls == 1);
	assert(g_usleep_link_calls == 2);
	assert(jiffies == 4102);
	assert(pwren0.value == 1 && pwren1.value == 1);
	assert(perst0.value == 0 && perst1.value == 0 && perst2.value == 0);
	assert(p0.hib_retrained && p1.hib_retrained && p2.hib_retrained);
	assert(p0.cg_enabled && p1.cg_enabled && p2.cg_enabled);
	assert(p0.irq_enabled && p1.irq_enabled && p2.irq_enabled);
	assert(!p0.irq_enabled_before_link_up && !p1.irq_enabled_before_link_up &&
	       !p2.irq_enabled_before_link_up);
	assert(p0.link_up_acked_before_unmask && p1.link_up_acked_before_unmask &&
	       p2.link_up_acked_before_unmask);
	assert(!p0.hib_config_blocked && p0.hib_link_up && p0.disconnect_calls == 0);
	assert(!p1.hib_config_blocked && p1.hib_link_up && p1.disconnect_calls == 0);
	assert(!p2.hib_config_blocked && p2.hib_link_up && p2.disconnect_calls == 0);

	printf("pcie-apple-phased-resume-tests: all assertions passed\n");
	return 0;
}
'''


def apply_mutation(src: str, mutation: str | None) -> str:
    if not mutation:
        return src
    if mutation == "unmask-before-link-up":
        old = "\t\tret = apple_pcie_hib_port_start(pcie, port);\n\t\tif (ret)\n\t\t\tapple_pcie_hib_port_failed(pcie, port, ret);"
        new = "\t\tret = apple_pcie_hib_port_start(pcie, port);\n\t\tif (ret) {\n\t\t\tapple_pcie_hib_port_failed(pcie, port, ret);\n\t\t\tcontinue;\n\t\t}\n\t\tapple_pcie_port_enable_irq(port);"
        assert old in src
        return src.replace(old, new, 1)
    if mutation == "skip-link-up-ack":
        old = (
            "\tapple_pcie_port_writel(port, BIT(PORT_INT_LINK_UP), PORT_INTSTAT);\n"
            "\tapple_pcie_port_writel(port, port->saved_intmask, PORT_INTMSK);\n"
            "\tapple_pcie_port_enable_irq(port);"
        )
        rep = (
            "\tapple_pcie_port_writel(port, port->saved_intmask, PORT_INTMSK);\n"
            "\tapple_pcie_port_enable_irq(port);"
        )
        assert old in src
        return src.replace(old, rep, 1)
    raise ValueError(f"unknown mutation: {mutation}")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--mutation", default=None)
    args = ap.parse_args()

    src = apply_mutation(SRC, args.mutation)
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
