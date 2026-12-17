#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Exercise pcie-apple probe-time GPIO acquisition and PWREN device-link setup."""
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
SLEEP_SRC = (ROOT / "drivers/soc/apple/sleep.c").read_text()
SMC_SRC = (ROOT / "drivers/mfd/macsmc.c").read_text()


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


def extract_setup_port_branch(src: str) -> str:
    sp = extract_function(src, "apple_pcie_setup_port")
    m = re.search(
        r"(\t\tlink_stat = apple_pcie_port_readl\(port, PORT_LINKSTS\);.*?\n\t\t\}(?=\n))",
        sp,
        re.S,
    )
    if not m:
        raise RuntimeError("link_stat branch in apple_pcie_setup_port not found")
    body = m.group(1)
    return (
        "static int test_setup_port_link_branch(struct apple_pcie *pcie, "
        "struct apple_pcie_port *port, struct device_node *np)\n"
        "{\n"
        "\tu32 link_stat;\n"
        "\tint ret = 0;\n"
        + body
        + "\n\treturn 0;\n"
        "err_teardown:\n"
        "\treturn ret;\n"
        "}"
    )


def build_production(src: str) -> str:
    fns = [
        "apple_pcie_smc_gpio_key",
        "apple_pcie_get_port_gpios",
        "apple_pcie_setup_link",
        "apple_pcie_hib_dev_wakeup_check",
        "apple_pcie_hib_port_wakeup_armed",
        "apple_pcie_hib_arm_commit_pwren",
        "apple_pcie_hib_phased_ok",
    ]
    return "\n\n".join(
        [extract_function(src, f) for f in fns] + [extract_setup_port_branch(src)]
    )


FIXTURE = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

typedef uint32_t u32;
typedef int32_t s32;

#define MAX_AUX_PERST 3
#define EPROBE_DEFER 517
#define PORT_APPCLK 0x0
#define PORT_APPCLK_EN (1U << 0)
#define PORT_PERST_OFF (1U << 0)
#define PORT_T8152_PIPE_RST_STS 0x10
#define PORT_T8152_PIPE_RST_STS_LANES (1U << 0)
#define PORT_T8152_PIPE_RST (1U << 1)
#define PORT_STATUS 0x20
#define PORT_STATUS_READY (1U << 0)
#define PORT_LINKSTS 0x24
#define PORT_LINKSTS_UP (1U << 0)
#define PORT_LINKSTS_BUSY (1U << 2)

#define ERR_PTR(e) ((void *)(intptr_t)(e))
#define PTR_ERR(p) ((long)(intptr_t)(p))
#define IS_ERR(p) ((uintptr_t)(p) >= (uintptr_t)-4095)

enum gpiod_flags {
	GPIOD_ASIS = 0,
	GPIOD_OUT_HIGH = 1,
};

struct device_driver {
	const char *name;
};

struct device {
	struct device_node *of_node;
	bool may_wakeup;
};

struct device_node {
	bool wakeup_source;
};

struct fwnode_handle { int dummy; };

struct pci_bus {
	struct pci_dev *child;
};

struct pci_dev {
	struct device dev;
	struct device_driver *driver;
	struct pci_bus *subordinate;
};

struct pci_host_bridge {
	struct pci_bus *bus;
};

struct apple_sleep_pcie_pwren {
	int perst_pin;
	bool perst_active_low;
	u32 smc_key;
	u32 smc_off_val;
};

#define PCI_DEVFN(slot, func) ((((slot) & 0x1f) << 3) | ((func) & 0x07))
#define READ_ONCE(x) (x)
static const char hex_asc[] = "0123456789abcdef";
#define hex_asc_lo(x) hex_asc[((x) & 0x0f)]
#define hex_asc_hi(x) hex_asc[((x) & 0xf0) >> 4]
#define __SMC_KEY(a, b, c, d) \
	(((u32)(a) << 24) | ((u32)(b) << 16) | ((u32)(c) << 8) | ((u32)(d)))

struct gpio_desc {
	const char *name;
	enum gpiod_flags acquired_flags;
	bool is_output;
	int val;
	int dir_out_calls;
	int set_val_calls;
};

struct list_head {
	struct list_head *next, *prev;
};

#define INIT_LIST_HEAD(h) do { (h)->next = (h); (h)->prev = (h); } while (0)
#define list_add_tail(n, h) do { \
	(n)->next = (h); (n)->prev = (h)->prev; \
	(h)->prev->next = (n); (h)->prev = (n); \
} while (0)
#define container_of(ptr, type, member) \
	((type *)((char *)(ptr) - offsetof(type, member)))
#define list_for_each_entry(pos, head, member) \
	for (pos = container_of((head)->next, typeof(*pos), member); \
	     &pos->member != (head); \
	     pos = container_of(pos->member.next, typeof(*pos), member))

struct apple_pcie_hw {
	bool s2r_noirq;
	u32 port_perst;
	u32 pwren_off_ms;
	u32 pwren_on_ms;
	bool retain_clocks;
	bool pipe_rst;
};

struct apple_pcie {
	struct device *dev;
	const struct apple_pcie_hw *hw;
	struct list_head ports;
	bool managed_sids;
};

struct apple_pcie_port {
	struct list_head entry;
	char *base;
	struct device_node *np;
	struct gpio_desc *perst;
	struct gpio_desc *perst_gpio;
	struct gpio_desc *aux_reset_gpios[MAX_AUX_PERST];
	u32 num_aux_resets;
	struct gpio_desc *pwren_gpio;
	struct device_node *commit_perst_np;
	struct apple_sleep_pcie_pwren commit_pwren;
	int idx;
	bool hib_link_up;
	bool hib_cold;
	bool managed;
};

static struct fwnode_handle fake_fwnode;
static struct gpio_desc reset_desc, aux0_desc, pwren_desc;
static int reset_err, aux0_err, pwren_err, link_pwren_err;
static int get_gpiod_calls, link_pwren_calls, refclk_calls, dbg_calls, info_calls, err_calls;
static int commit_arm_calls;
static struct device_node *last_armed_perst_np;
static struct apple_sleep_pcie_pwren last_armed_pwren;
static bool fake_radio_wake_relayed;
static struct pci_host_bridge fake_bridge;
static struct pci_bus fake_root_bus, fake_sub_bus;
static struct pci_dev fake_rp, fake_ep;
static bool forbid_probe_only_calls;
static enum gpiod_flags last_reset_flags, last_pwren_flags;
static u32 reg_space[16];

static struct pci_host_bridge *pci_host_bridge_from_priv(struct apple_pcie *pcie)
{
	return &fake_bridge;
}

static struct pci_dev *pci_get_slot(struct pci_bus *bus, unsigned int devfn)
{
	return bus ? &fake_rp : NULL;
}

static void pci_dev_put(struct pci_dev *pdev)
{
}

static void pci_walk_bus(struct pci_bus *top,
			 int (*cb)(struct pci_dev *, void *), void *userdata)
{
	if (top && top->child)
		cb(top->child, userdata);
}

static bool device_may_wakeup(struct device *dev)
{
	return dev->may_wakeup;
}

static bool of_property_read_bool(const struct device_node *np, const char *prop)
{
	return np && strcmp(prop, "wakeup-source") == 0 && np->wakeup_source;
}

static bool apple_sleep_radio_wake_relayed(void)
{
	return fake_radio_wake_relayed;
}

static int apple_sleep_pcie_pwren_arm(struct device_node *perst_np,
				      const struct apple_sleep_pcie_pwren *desc)
{
	commit_arm_calls++;
	last_armed_perst_np = perst_np;
	last_armed_pwren = *desc;
	return 0;
}

static struct fwnode_handle *of_fwnode_handle(struct device_node *np)
{
	return &fake_fwnode;
}

static struct gpio_desc *devm_fwnode_gpiod_get_index(struct device *dev,
						     struct fwnode_handle *fwnode,
						     const char *con_id,
						     unsigned int idx,
						     enum gpiod_flags flags,
						     const char *label)
{
	assert(!forbid_probe_only_calls);
	get_gpiod_calls++;
	if (strcmp(con_id, "reset") == 0 && idx == 0) {
		last_reset_flags = flags;
		if (reset_err)
			return ERR_PTR(reset_err);
		reset_desc.acquired_flags = flags;
		reset_desc.is_output = (flags == GPIOD_OUT_HIGH);
		reset_desc.val = (flags == GPIOD_OUT_HIGH) ? 1 : 0;
		return &reset_desc;
	}
	if (strcmp(con_id, "reset") == 0 && idx == 1) {
		if (aux0_err)
			return ERR_PTR(aux0_err);
		aux0_desc.acquired_flags = flags;
		aux0_desc.is_output = (flags == GPIOD_OUT_HIGH);
		aux0_desc.val = (flags == GPIOD_OUT_HIGH) ? 1 : 0;
		return &aux0_desc;
	}
	if (strcmp(con_id, "reset") == 0)
		return ERR_PTR(-ENOENT);
	if (strcmp(con_id, "pwren") == 0) {
		last_pwren_flags = flags;
		if (pwren_err)
			return ERR_PTR(pwren_err);
		pwren_desc.acquired_flags = flags;
		return &pwren_desc;
	}
	return ERR_PTR(-ENOENT);
}

static struct gpio_desc *devm_fwnode_gpiod_get(struct device *dev,
					       struct fwnode_handle *fwnode,
					       const char *con_id,
					       enum gpiod_flags flags,
					       const char *label)
{
	return devm_fwnode_gpiod_get_index(dev, fwnode, con_id, 0, flags, label);
}

static int apple_pcie_link_pwren(struct apple_pcie *pcie, struct gpio_desc *pwren)
{
	assert(!forbid_probe_only_calls);
	assert(pwren == &pwren_desc);
	link_pwren_calls++;
	return link_pwren_err;
}

static int gpiod_direction_output(struct gpio_desc *desc, int value)
{
	if (!desc)
		return 0;
	desc->is_output = true;
	desc->val = value;
	desc->dir_out_calls++;
	return 0;
}

static int gpiod_set_value_cansleep(struct gpio_desc *desc, int value)
{
	if (!desc)
		return 0;
	desc->val = value;
	desc->set_val_calls++;
	return 0;
}

static void rmw_set(u32 set, void *addr) { *(u32 *)addr |= set; }
static void rmw_clear(u32 clear, void *addr) { *(u32 *)addr &= ~clear; }
static u32 fake_linksts;
static u32 apple_pcie_port_readl(struct apple_pcie_port *port, u32 reg)
{
	assert(reg == PORT_LINKSTS);
	return fake_linksts;
}
static int apple_pcie_radio_check_cold(struct apple_pcie_port *port) { return 0; }
static int apple_pcie_setup_refclk(struct apple_pcie *pcie, struct apple_pcie_port *port)
{
	refclk_calls++;
	return 0;
}
static void msleep(unsigned int ms) {}
static void usleep_range(unsigned long min, unsigned long max) {}

#define readl_relaxed_poll_timeout(addr, val, cond, delay, timeout) \
	({ (val) = *(u32 *)(addr); (cond) ? 0 : -ETIMEDOUT; })

#define dev_dbg(...) (dbg_calls++)
#define dev_info(...) (info_calls++)
#define dev_err(...) (err_calls++)

/*PRODUCTION*/

static void reset_env(void)
{
	memset(&reset_desc, 0, sizeof(reset_desc));
	memset(&aux0_desc, 0, sizeof(aux0_desc));
	memset(&pwren_desc, 0, sizeof(pwren_desc));
	memset(reg_space, 0, sizeof(reg_space));
	reg_space[PORT_STATUS / 4] = PORT_STATUS_READY;
	reset_err = 0;
	aux0_err = -ENOENT;
	pwren_err = 0;
	link_pwren_err = 0;
	get_gpiod_calls = 0;
	link_pwren_calls = 0;
	refclk_calls = 0;
	dbg_calls = 0;
	info_calls = 0;
	err_calls = 0;
	commit_arm_calls = 0;
	last_armed_perst_np = NULL;
	memset(&last_armed_pwren, 0, sizeof(last_armed_pwren));
	fake_radio_wake_relayed = false;
	memset(&fake_bridge, 0, sizeof(fake_bridge));
	memset(&fake_root_bus, 0, sizeof(fake_root_bus));
	memset(&fake_sub_bus, 0, sizeof(fake_sub_bus));
	memset(&fake_rp, 0, sizeof(fake_rp));
	memset(&fake_ep, 0, sizeof(fake_ep));
	fake_bridge.bus = &fake_root_bus;
	fake_rp.subordinate = &fake_sub_bus;
	forbid_probe_only_calls = false;
	last_reset_flags = (enum gpiod_flags)-1;
	last_pwren_flags = (enum gpiod_flags)-1;
}

static void init_pcie(struct apple_pcie *pcie, struct apple_pcie_hw *hw,
		      struct device *dev, struct apple_pcie_port *port)
{
	memset(pcie, 0, sizeof(*pcie));
	memset(port, 0, sizeof(*port));
	pcie->dev = dev;
	pcie->hw = hw;
	INIT_LIST_HEAD(&pcie->ports);
	port->base = (char *)reg_space;
	list_add_tail(&port->entry, &pcie->ports);
}

int main(void)
{
	struct device dev = {0};
	struct device_node np = {0};
	struct apple_pcie_hw hw = { .s2r_noirq = true, .port_perst = 0x4 };
	struct apple_pcie pcie;
	struct apple_pcie_port port;

	/* 1. Bootloader-trained port acquires GPIOs with GPIOD_ASIS and links PWREN at probe */
	reset_env();
	fake_linksts = PORT_LINKSTS_UP;
	init_pcie(&pcie, &hw, &dev, &port);
	assert(test_setup_port_link_branch(&pcie, &port, &np) == 0);
	assert(last_reset_flags == GPIOD_ASIS);
	assert(last_pwren_flags == GPIOD_ASIS);
	assert(!reset_desc.is_output && reset_desc.val == 0);
	assert(port.perst_gpio == &reset_desc);
	assert(port.perst == &reset_desc);
	assert(port.pwren_gpio == &pwren_desc);
	assert(port.num_aux_resets == 0);
	assert(get_gpiod_calls == 3);
	assert(link_pwren_calls == 1);
	assert(dbg_calls == 0);
	assert(info_calls == 0);

	/* 2. Resume after deep sleep uses cached GPIOs, sets output direction, never links PWREN again */
	forbid_probe_only_calls = true;
	assert(apple_pcie_setup_link(&pcie, &port, &np) == 0);
	assert(reset_desc.is_output);
	assert(reset_desc.dir_out_calls == 1);
	assert(reset_desc.val == 0);
	assert(pwren_desc.val == 1);
	assert(refclk_calls == 1);
	assert(link_pwren_calls == 1);

	/* 3. Phased resume is eligible on the first wake for a bootloader-trained single-reset port */
	port.hib_cold = true;
	assert(apple_pcie_hib_phased_ok(&pcie) == true);

	/* 4. Auxiliary reset port is NOT eligible for phased resume, and setup_link drives aux PERST# */
	reset_env();
	aux0_err = 0;
	init_pcie(&pcie, &hw, &dev, &port);
	assert(apple_pcie_get_port_gpios(&pcie, &port, &np, GPIOD_ASIS) == 0);
	assert(port.num_aux_resets == 1);
	assert(port.perst_gpio == &reset_desc);
	assert(port.perst == NULL);
	assert(port.aux_reset_gpios[0] == &aux0_desc);
	assert(link_pwren_calls == 1);
	port.hib_cold = true;
	assert(apple_pcie_hib_phased_ok(&pcie) == false);
	forbid_probe_only_calls = true;
	assert(apple_pcie_setup_link(&pcie, &port, &np) == 0);
	assert(reset_desc.is_output && aux0_desc.is_output);
	assert(aux0_desc.dir_out_calls == 1 && aux0_desc.val == 0);

	/* 5. Bootloader-trained port without reset-gpios still succeeds and links PWREN */
	reset_env();
	reset_err = -ENOENT;
	init_pcie(&pcie, &hw, &dev, &port);
	assert(apple_pcie_get_port_gpios(&pcie, &port, &np, GPIOD_ASIS) == 0);
	assert(port.perst_gpio == NULL);
	assert(port.pwren_gpio == &pwren_desc);
	assert(link_pwren_calls == 1);
	forbid_probe_only_calls = true;
	assert(apple_pcie_setup_link(&pcie, &port, &np) == -ENOENT);
	port.hib_cold = true;
	assert(apple_pcie_hib_phased_ok(&pcie) == false);

	/* 6. Cold port fails on missing reset-gpios, and both paths propagate -EPROBE_DEFER */
	reset_env();
	reset_err = -ENOENT;
	init_pcie(&pcie, &hw, &dev, &port);
	assert(apple_pcie_get_port_gpios(&pcie, &port, &np, GPIOD_OUT_HIGH) == -ENOENT);

	reset_env();
	pwren_err = -EPROBE_DEFER;
	init_pcie(&pcie, &hw, &dev, &port);
	assert(apple_pcie_get_port_gpios(&pcie, &port, &np, GPIOD_ASIS) == -EPROBE_DEFER);
	assert(link_pwren_calls == 0);

	/* 7. Non-s2r_noirq host does not register a PWREN device link */
	reset_env();
	hw.s2r_noirq = false;
	init_pcie(&pcie, &hw, &dev, &port);
	assert(apple_pcie_get_port_gpios(&pcie, &port, &np, GPIOD_OUT_HIGH) == 0);
	assert(last_reset_flags == GPIOD_OUT_HIGH);
	assert(reset_desc.is_output && reset_desc.val == 1);
	assert(link_pwren_calls == 0);
	assert(dbg_calls == 1);
	assert(info_calls == 0);

	/* 8. Active non-wakeup reinit port arms commit-only PWREN without touching HW in suspend_noirq */
	reset_env();
	hw.s2r_noirq = false;
	init_pcie(&pcie, &hw, &dev, &port);
	struct device_node perst_np = {};
	struct device_node ep_np = {};
	struct device_driver brcm_drv = { .name = "brcmfmac" };
	struct device_driver other_drv = { .name = "nvme" };
	port.hib_link_up = true;
	port.commit_perst_np = &perst_np;
	port.commit_pwren.perst_pin = 152;
	port.commit_pwren.perst_active_low = true;
	port.commit_pwren.smc_key = 0x67503064U;
	port.commit_pwren.smc_off_val = 0x01000000U;
	fake_sub_bus.child = &fake_ep;
	fake_ep.dev.may_wakeup = true;
	fake_ep.dev.of_node = &ep_np;
	fake_ep.driver = &brcm_drv;
	apple_pcie_hib_arm_commit_pwren(&pcie);
	assert(commit_arm_calls == 1);
	assert(last_armed_perst_np == &perst_np);
	assert(last_armed_pwren.perst_pin == 152);
	assert(last_armed_pwren.smc_key == 0x67503064U);
	assert(last_armed_pwren.smc_off_val == 0x01000000U);
	assert(reset_desc.dir_out_calls == 0 && pwren_desc.set_val_calls == 0);

	/* 9. Armed deep-sleep wakeup (brcmfmac with wakeup-source + SMC relay, or non-brcmfmac) skips arming */
	commit_arm_calls = 0;
	ep_np.wakeup_source = true;
	fake_radio_wake_relayed = false;
	apple_pcie_hib_arm_commit_pwren(&pcie);
	assert(commit_arm_calls == 1);

	commit_arm_calls = 0;
	fake_radio_wake_relayed = true;
	apple_pcie_hib_arm_commit_pwren(&pcie);
	assert(commit_arm_calls == 0);

	commit_arm_calls = 0;
	fake_ep.driver = &other_drv;
	fake_radio_wake_relayed = false;
	apple_pcie_hib_arm_commit_pwren(&pcie);
	assert(commit_arm_calls == 0);

	/* 10. Inactive port does not arm commit-only PWREN */
	commit_arm_calls = 0;
	fake_ep.dev.may_wakeup = false;
	port.hib_link_up = false;
	apple_pcie_hib_arm_commit_pwren(&pcie);
	assert(commit_arm_calls == 0);

	/* 11. SMC GPIO key encoding matches macsmc_gpio_key() across pins 0..63 */
	assert(apple_pcie_smc_gpio_key(0) == 0x67503030U);  /* gP00 */
	assert(apple_pcie_smc_gpio_key(9) == 0x67503039U);  /* gP09 */
	assert(apple_pcie_smc_gpio_key(10) == 0x67503061U); /* gP0a */
	assert(apple_pcie_smc_gpio_key(13) == 0x67503064U); /* gP0d */
	assert(apple_pcie_smc_gpio_key(15) == 0x67503066U); /* gP0f */
	assert(apple_pcie_smc_gpio_key(16) == 0x67503130U); /* gP10 */
	assert(apple_pcie_smc_gpio_key(63) == 0x67503366U); /* gP3f */
	for (u32 pin = 0; pin < 64; pin++) {
		char expect[5];
		u32 got = apple_pcie_smc_gpio_key(pin);
		u32 want;

		snprintf(expect, sizeof(expect), "gP%02x", pin);
		want = __SMC_KEY((unsigned char)expect[0], (unsigned char)expect[1],
				 (unsigned char)expect[2], (unsigned char)expect[3]);
		assert(got == want);
	}

	/*
	 * 12. Multi-port s2r_noirq desktop topology (e.g. T8112 J473 / T8103 J274):
	 *     two powered ports sharing smc_gpio plus one unpowered Ethernet port
	 *     all stay eligible for phased noirq bring-up.
	 */
	reset_env();
	hw.s2r_noirq = true;
	init_pcie(&pcie, &hw, &dev, &port);
	struct apple_pcie_port port1 = {}, port2 = {};
	list_add_tail(&port1.entry, &pcie.ports);
	list_add_tail(&port2.entry, &pcie.ports);
	assert(apple_pcie_get_port_gpios(&pcie, &port, &np, GPIOD_ASIS) == 0);
	assert(apple_pcie_get_port_gpios(&pcie, &port1, &np, GPIOD_ASIS) == 0);
	pwren_err = -ENOENT;
	assert(apple_pcie_get_port_gpios(&pcie, &port2, &np, GPIOD_ASIS) == 0);
	assert(link_pwren_calls == 2);
	assert(port.pwren_gpio == &pwren_desc && port1.pwren_gpio == &pwren_desc);
	assert(port2.pwren_gpio == NULL && port2.perst_gpio == &reset_desc);
	port.hib_cold = true;
	port1.hib_cold = true;
	port2.hib_cold = true;
	assert(apple_pcie_hib_phased_ok(&pcie) == true);

	return 0;
}
'''


def check_setup_port_wiring(src: str, sleep_src: str, smc_src: str) -> None:
    setup_port = extract_function(src, "apple_pcie_setup_port")
    if "apple_pcie_get_port_gpios(pcie, port, np," not in setup_port:
        raise AssertionError("apple_pcie_setup_port does not call apple_pcie_get_port_gpios")
    if "apple_pcie_parse_commit_pwren(port, np);" not in setup_port:
        raise AssertionError("apple_pcie_setup_port must parse commit PWREN descriptor")
    parse_pwren = extract_function(src, "apple_pcie_parse_commit_pwren")
    if "apple_pcie_smc_gpio_key(offset)" not in parse_pwren:
        raise AssertionError("apple_pcie_parse_commit_pwren must encode key via apple_pcie_smc_gpio_key")

    phased = extract_function(src, "apple_pcie_hib_ports_phased")
    if "gpiod_direction_output(port->perst_gpio, 1)" not in phased:
        raise AssertionError("apple_pcie_hib_ports_phased must assert PERST# via gpiod_direction_output")
    reset_ep = extract_function(src, "apple_pcie_port_reset_endpoint")
    if "gpiod_direction_output(port->perst, 1)" not in reset_ep:
        raise AssertionError("apple_pcie_port_reset_endpoint must assert PERST# via gpiod_direction_output")

    suspend_noirq = extract_function(src, "apple_pcie_suspend_noirq")
    arm_fn = extract_function(src, "apple_pcie_hib_arm_commit_pwren")
    arm_quiesce_fn = extract_function(src, "apple_pcie_hib_arm_commit_quiesce")
    if "apple_pcie_hib_arm_commit_pwren(pcie);" not in suspend_noirq:
        raise AssertionError("apple_pcie_suspend_noirq must arm commit-only PWREN power-down")
    if "apple_pcie_hib_arm_commit_quiesce(pcie);" not in suspend_noirq:
        raise AssertionError("apple_pcie_suspend_noirq must arm commit-only port quiesce")
    for forbidden in ("gpiod_set_value", "gpiod_direction_output", "PORT_PERST_OFF"):
        if forbidden in arm_fn or forbidden in arm_quiesce_fn or forbidden in suspend_noirq:
            raise AssertionError(f"suspend_noirq must not perform {forbidden} before sleep commit")
    if "apple_pcie_hib_port_wakeup_armed(" in arm_quiesce_fn:
        raise AssertionError("apple_pcie_hib_arm_commit_quiesce must not skip active ports on wakeup state")

    if "#define PORT_T8103_PME_TURN_OFF\t\t0x0008c" not in src:
        raise AssertionError("PORT_T8103_PME_TURN_OFF must be defined as 0x0008c")

    t8152_hw_start = src.find("static const struct hw_info t8152_hw = {")
    t8152_hw_end = src.find("};", t8152_hw_start) if t8152_hw_start >= 0 else -1
    if t8152_hw_start < 0 or t8152_hw_end < 0:
        raise AssertionError("t8152_hw definition missing")
    t8152_hw_block = src[t8152_hw_start:t8152_hw_end]
    if ".port_pme_turn_off\t= PORT_PME_TURN_OFF," not in t8152_hw_block:
        raise AssertionError("t8152_hw must keep Gen4 PORT_PME_TURN_OFF (0x88)")

    t8103_hw_start = src.find("static const struct hw_info t8103_hw = {")
    t8103_hw_end = src.find("};", t8103_hw_start) if t8103_hw_start >= 0 else -1
    if t8103_hw_start < 0 or t8103_hw_end < 0:
        raise AssertionError("t8103_hw definition missing")
    t8103_hw_block = src[t8103_hw_start:t8103_hw_end]
    if ".port_pme_turn_off\t= PORT_T8103_PME_TURN_OFF," not in t8103_hw_block:
        raise AssertionError("t8103_hw must use legacy PORT_T8103_PME_TURN_OFF (0x8c)")

    t8103_s2r_start = src.find("static const struct hw_info t8103_s2r_hw = {")
    t8103_s2r_end = src.find("};", t8103_s2r_start) if t8103_s2r_start >= 0 else -1
    if t8103_s2r_start < 0 or t8103_s2r_end < 0:
        raise AssertionError("t8103_s2r_hw definition missing")
    t8103_s2r_block = src[t8103_s2r_start:t8103_s2r_end]
    if ".port_pme_turn_off\t= PORT_T8103_PME_TURN_OFF," not in t8103_s2r_block:
        raise AssertionError("t8103_s2r_hw must use legacy PORT_T8103_PME_TURN_OFF (0x8c)")
    if ".s2r_noirq\t\t= true," not in t8103_s2r_block:
        raise AssertionError("t8103_s2r_hw must set s2r_noirq = true")
    idx_t8103_match = src.find('{ .compatible = "apple,t8103-pcie",\t.data = &t8103_s2r_hw },')
    idx_t8112_match = src.find('{ .compatible = "apple,t8112-pcie",\t.data = &t8103_s2r_hw },')
    idx_fallback_match = src.find('{ .compatible = "apple,pcie",\t\t.data = &t8103_hw },')
    if idx_t8103_match < 0 or idx_fallback_match < 0 or idx_t8103_match > idx_fallback_match:
        raise AssertionError("apple,t8103-pcie must match t8103_s2r_hw before apple,pcie fallback")
    if idx_t8112_match < 0 or idx_t8112_match > idx_fallback_match:
        raise AssertionError("apple,t8112-pcie must match t8103_s2r_hw before apple,pcie fallback")

    quiesce_fn = extract_function(sleep_src, "apple_sleep_pcie_ports_quiesce")
    if "s->pcie_quiesce_l2_timeout++" not in quiesce_fn:
        raise AssertionError("apple_sleep_pcie_ports_quiesce must track L2 poll timeouts")

    enter_prep = extract_function(sleep_src, "apple_sleep_enter_prepare")
    idx_commit = enter_prep.find("s->entry_committed = true;")
    idx_quiesce = enter_prep.find("apple_sleep_pcie_ports_quiesce(s);")
    idx_perst = enter_prep.find("apple_sleep_pcie_pwren_perst(s);")
    idx_prep = enter_prep.find("s->soc->ops->prepare_regs(s);")
    idx_off = enter_prep.find("apple_sleep_pcie_pwren_off(s);")
    idx_notice = enter_prep.find("apple_sleep_smc_late_notice(s);", idx_prep)
    if min(idx_commit, idx_quiesce, idx_perst, idx_prep, idx_off, idx_notice) < 0:
        raise AssertionError("apple_sleep_enter_prepare missing commit PCIe quiesce/PWREN hooks")
    if not (idx_commit < idx_quiesce < idx_perst < idx_prep < idx_off < idx_notice):
        raise AssertionError("commit PCIe ordering must be entry_committed < quiesce < perst < prepare_regs < pwren_off < late_notice")

    sleep_begin = extract_function(sleep_src, "apple_sleep_begin")
    sleep_end = extract_function(sleep_src, "apple_sleep_end")
    restore_pins = extract_function(sleep_src, "apple_sleep_restore_pins")
    if "apple_sleep_pcie_pwren_clear(apple_sleep);" not in sleep_begin:
        raise AssertionError("apple_sleep_begin must clear stale commit PWREN entries")
    if "apple_sleep_pcie_port_quiesce_clear(apple_sleep);" not in sleep_begin:
        raise AssertionError("apple_sleep_begin must clear stale commit port quiesce entries")
    if "apple_sleep_pcie_pwren_clear(apple_sleep);" not in sleep_end:
        raise AssertionError("apple_sleep_end must clear commit PWREN entries")
    if "apple_sleep_pcie_port_quiesce_clear(apple_sleep);" not in sleep_end:
        raise AssertionError("apple_sleep_end must clear commit port quiesce entries")
    if "apple_sleep_pcie_port_quiesce_report(apple_sleep);" not in sleep_end:
        raise AssertionError("apple_sleep_end must report commit port quiesce L2 status")
    if "apple_sleep_pcie_pwren_hold_perst(s, pin, &perst_high)" not in restore_pins:
        raise AssertionError("apple_sleep_restore_pins must keep PERST# asserted while endpoint PWREN is still off")

    smc_write = extract_function(smc_src, "apple_smc_sleep_saved_write_u32")
    if "smc->saved_committed = true;" not in smc_write:
        raise AssertionError("apple_smc_sleep_saved_write_u32 must mark saved_committed before write")


def apply_mutation(src: str, sleep_src: str, smc_src: str, mutation: str) -> tuple[str, str, str]:
    if mutation == "drop-boot-trained-gpios":
        old = "\t\t} else {\n\t\t\tret = apple_pcie_get_port_gpios(pcie, port, np,\n\t\t\t\t\t\t\tGPIOD_ASIS);\n\t\t\tif (ret)\n\t\t\t\tgoto err_teardown;\n\t\t}"
        assert old in src
        return src.replace(old, "\t\t}", 1), sleep_src, smc_src
    if mutation == "wrong-reset-direction":
        old = "\tret = gpiod_direction_output(reset, 1);"
        assert old in src
        return src.replace(old, "\tret = gpiod_set_value_cansleep(reset, 1);", 1), sleep_src, smc_src
    if mutation == "drop-aux-phased-guard":
        old = "if (port->hib_cold && (!port->perst_gpio || port->num_aux_resets))"
        assert old in src
        return src.replace(old, "if (port->hib_cold && !port->perst_gpio)", 1), sleep_src, smc_src
    if mutation == "drop-asis-enoent":
        old = "if (reset_flags == GPIOD_ASIS && PTR_ERR(reset) == -ENOENT)"
        assert old in src
        return src.replace(old, "if (false)", 1), sleep_src, smc_src
    if mutation == "noirq-hw-teardown":
        old = "\t\tapple_sleep_pcie_pwren_arm(port->commit_perst_np,\n\t\t\t\t\t   &port->commit_pwren);"
        assert old in src
        return src.replace(old, "\t\tgpiod_set_value_cansleep(port->pwren_gpio, 0);", 1), sleep_src, smc_src
    if mutation == "drop-wakeup-check":
        old = "\t\tif (apple_pcie_hib_port_wakeup_armed(pcie, port))\n\t\t\tcontinue;"
        assert old in src
        return src.replace(old, "\t\tif (false && apple_pcie_hib_port_wakeup_armed(pcie, port))\n\t\t\tcontinue;", 1), sleep_src, smc_src
    if mutation == "pre-commit-pwren-off":
        old = "\tapple_sleep_pcie_pwren_perst(s);\n\ts->soc->ops->prepare_regs(s);"
        assert old in sleep_src
        mutated = sleep_src.replace(old, "\ts->soc->ops->prepare_regs(s);", 1)
        mutated = mutated.replace("\ts->entry_committed = true;", "\tapple_sleep_pcie_pwren_perst(s);\n\ts->entry_committed = true;", 1)
        return src, mutated, smc_src
    if mutation == "pwren-before-prepare-regs":
        old_perst = "\tapple_sleep_pcie_pwren_perst(s);\n\ts->soc->ops->prepare_regs(s);"
        old_off = "\t\tapple_sleep_pcie_pwren_off(s);\n\t\tret = apple_sleep_smc_late_notice(s);"
        assert old_perst in sleep_src and old_off in sleep_src
        mutated = sleep_src.replace(old_off, "\t\tret = apple_sleep_smc_late_notice(s);", 1)
        mutated = mutated.replace(old_perst, "\tapple_sleep_pcie_pwren_perst(s);\n\tapple_sleep_pcie_pwren_off(s);\n\ts->soc->ops->prepare_regs(s);", 1)
        return src, mutated, smc_src
    if mutation == "drop-saved-committed-flag":
        old = "\tsmc->saved_committed = true;\n\treturn apple_smc_saved_write_u32(smc, key, value);"
        assert old in smc_src
        return src, sleep_src, smc_src.replace(old, "\treturn apple_smc_saved_write_u32(smc, key, value);", 1)
    if mutation == "bad-smc-key-base":
        old = "\treturn __SMC_KEY('g', 'P', hex_asc_hi(offset), hex_asc_lo(offset));"
        assert old in src
        return src.replace(old, "\treturn __SMC_KEY('g', 'P', '0', '0') | (hex_asc_hi(offset) << 8) | hex_asc_lo(offset);", 1), sleep_src, smc_src
    if mutation == "restore-perst-high-while-unpowered":
        old = "\t\tif (apple_sleep_pcie_pwren_hold_perst(s, pin, &perst_high) ||\n\t\t    apple_sleep_pcie_wake_hold_perst(s, pin, &perst_high))\n\t\t\twant = (want & ~(PIN_MODE | PIN_MODE_HI | PIN_DATA)) |\n\t\t\t       FIELD_PREP(PIN_MODE, PIN_MODE_OUT) |\n\t\t\t       (perst_high ? PIN_DATA : 0);\n"
        assert old in sleep_src
        return src, sleep_src.replace(old, "", 1), smc_src
    if mutation == "pre-commit-port-quiesce":
        old = "\tapple_sleep_pcie_ports_quiesce(s);\n\tapple_sleep_pcie_pwren_perst(s);"
        assert old in sleep_src
        mutated = sleep_src.replace(old, "\tapple_sleep_pcie_pwren_perst(s);", 1)
        mutated = mutated.replace("\ts->entry_committed = true;", "\tapple_sleep_pcie_ports_quiesce(s);\n\ts->entry_committed = true;", 1)
        return src, mutated, smc_src
    if mutation == "quiesce-after-perst":
        old = "\tapple_sleep_pcie_ports_quiesce(s);\n\tapple_sleep_pcie_pwren_perst(s);"
        assert old in sleep_src
        return src, sleep_src.replace(old, "\tapple_sleep_pcie_pwren_perst(s);\n\tapple_sleep_pcie_ports_quiesce(s);", 1), smc_src
    if mutation == "wrong-s2r-pme-turn-off-offset":
        start = src.index("static const struct hw_info t8103_s2r_hw = {")
        old = "\t.port_pme_turn_off\t= PORT_T8103_PME_TURN_OFF,"
        idx = src.index(old, start)
        return src[:idx] + "\t.port_pme_turn_off\t= PORT_PME_TURN_OFF," + src[idx + len(old):], sleep_src, smc_src
    if mutation == "wrong-t8152-pme-turn-off-offset":
        start = src.index("static const struct hw_info t8152_hw = {")
        old = "\t.port_pme_turn_off\t= PORT_PME_TURN_OFF,"
        idx = src.index(old, start)
        return src[:idx] + "\t.port_pme_turn_off\t= PORT_T8103_PME_TURN_OFF," + src[idx + len(old):], sleep_src, smc_src
    if mutation == "wrong-pme-turn-off-offset":
        old = "\t.port_pme_turn_off\t= PORT_T8103_PME_TURN_OFF,"
        assert old in src
        return src.replace(old, "\t.port_pme_turn_off\t= PORT_PME_TURN_OFF,", 1), sleep_src, smc_src
    if mutation == "drop-t8103-s2r-noirq":
        old = '{ .compatible = "apple,t8103-pcie",\t.data = &t8103_s2r_hw },'
        assert old in src
        return src.replace(old, "", 1), sleep_src, smc_src
    if mutation == "drop-t8112-s2r-noirq":
        old = '{ .compatible = "apple,t8112-pcie",\t.data = &t8103_s2r_hw },'
        assert old in src
        return src.replace(old, "", 1), sleep_src, smc_src
    raise ValueError(f"unknown mutation {mutation}")


def extract_hw_field(src: str, hw_name: str, field: str) -> str:
    start = src.find(f"static const struct hw_info {hw_name} = {{")
    end = src.find("};", start) if start >= 0 else -1
    if start < 0 or end < 0:
        raise AssertionError(f"{hw_name} definition missing")
    m = re.search(rf"\.{field}\s*=\s*([A-Za-z0-9_]+)\s*,", src[start:end])
    if not m:
        raise AssertionError(f"{hw_name}.{field} missing")
    return m.group(1)


def resolve_port_define(src: str, name: str) -> str:
    m = re.search(rf"^#define\s+{re.escape(name)}\s+(0x[0-9a-fA-F]+|\d+)", src, re.M)
    if not m:
        raise AssertionError(f"#define {name} missing in pcie-apple.c")
    return m.group(1)


def build_quiesce_harness(src: str, sleep_src: str) -> str:
    quiesce_fn = extract_function(sleep_src, "apple_sleep_pcie_ports_quiesce")
    quiesce_fn = quiesce_fn.replace(" __iomem", "")
    t8103_sym = extract_hw_field(src, "t8103_hw", "port_pme_turn_off")
    t8103_s2r_sym = extract_hw_field(src, "t8103_s2r_hw", "port_pme_turn_off")
    t8152_sym = extract_hw_field(src, "t8152_hw", "port_pme_turn_off")
    defs = "\n".join([
        f"#define SIM_T8103_HW_PME_OFF {resolve_port_define(src, t8103_sym)}",
        f"#define SIM_T8103_S2R_PME_OFF {resolve_port_define(src, t8103_s2r_sym)}",
        f"#define SIM_T8152_HW_PME_OFF {resolve_port_define(src, t8152_sym)}",
        f"#define SIM_PORT_PME_GEN4 {resolve_port_define(src, 'PORT_PME_TURN_OFF')}",
    ])
    return QUIESCE_FIXTURE.replace("/*SIM_DEFS*/", defs).replace("/*QUIESCE_PROD*/", quiesce_fn)


QUIESCE_FIXTURE = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

typedef uint32_t u32;

#define BIT(n) (1U << (n))
#define GENMASK(h, l) (((~0U) - (1U << (l)) + 1) & (~0U >> (31 - (h))))
#define FIELD_PREP(mask, val) (((u32)(val) << __builtin_ctz(mask)) & (mask))

#define APCIE_PORT_INTSTAT		0x100
#define APCIE_PORT_INT_LINK		GENMASK(7, 4)
#define APCIE_PORT_L2_ENTER		0x11
#define APCIE_PORT_L2_BUSY		BIT(0)
#define APCIE_PORT_PERST_GUARD		0x13c
#define APCIE_PORT_LINKSTS		0x208
#define APCIE_PORT_LINKSTS_UP		BIT(0)
#define APCIE_PORT_APPCLK		0x800
#define APCIE_PORT_APPCLK_EN		BIT(0)
#define APCIE_PORT_APPCLK_CGDIS		BIT(8)
#define APCIE_PHY_CTRL_CLK0REQ		BIT(0)
#define APCIE_PHY_CTRL_CLK1REQ		BIT(1)
#define APCIE_PORT_STOP_US		5000

#define SLEEP_PCIE_L2_SETTLE_US		1300
#define SLEEP_PCIE_AXI2AF_CTRL		0x400
#define SLEEP_PCIE_AXI2AF_GUARD		BIT(16)
#define SLEEP_PCIE_PORT_INTMSKSET	0x108
#define SLEEP_PCIE_PORT_LINKSTS_L2	BIT(6)
#define SLEEP_PCIE_PORT_STATUS		0x804
#define SLEEP_PCIE_PORT_STATUS_BUSY	BIT(1)
#define SLEEP_PCIE_PORT_REFCLK_EN	BIT(0)
#define SLEEP_PCIE_PORT_REFCLK_CGDIS	BIT(8)
#define SLEEP_PCIE_PORT_PERST_OFF	BIT(0)
#define SLEEP_PCIE_PHY_LANE_CTL_CFGACC	BIT(15)

#define PIN_REG(p)			((p) * 4U)
#define PIN_DATA			BIT(0)
#define PIN_MODE			GENMASK(6, 4)
#define PIN_MODE_HI			BIT(7)
#define PIN_MODE_OUT			1

#define SLEEP_PCIE_QUIESCE_MAX		4

/*SIM_DEFS*/

struct apple_sleep_pcie_port_quiesce {
	void *port;
	void *phy;
	void *axi2af;
	unsigned int port_idx;
	u32 pme_turn_off;
	u32 port_refclk;
	u32 port_perst;
	u32 phy_lane_ctl;
	int perst_pin;
	bool perst_active_low;
	bool pipe_rst;
};

struct apple_sleep_soc {
	struct {
		u32 apcie_gp;
		u32 gpio;
	} ps;
};

struct apple_sleep {
	const struct apple_sleep_soc *soc;
	void *apcie_axi;
	void *pins;
	unsigned long *pins_skip;
	unsigned int npins;
	struct apple_sleep_pcie_port_quiesce pcie_quiesce[SLEEP_PCIE_QUIESCE_MAX];
	unsigned int npcie_quiesce;
	unsigned int pcie_quiesce_l2_ok;
	unsigned int pcie_quiesce_l2_timeout;
	u32 pcie_quiesce_l2_timeout_mask;
};

static u32 sim_port_regs[0x400];
static u32 sim_phy_regs[0x10];
static u32 sim_axi_regs[0x200];
static u32 sim_pin_regs[0x100];
static u32 sim_active_pme_off;
static u32 sim_pme_writes_88;
static u32 sim_pme_writes_8c;
static int sim_pme_polls_left;
static bool sim_l2_armed;
static bool sim_axi_unmasked_at_perst;
static u32 sim_last_perst_written;

static bool sleep_ps_on(struct apple_sleep *s, u32 offset)
{
	return true;
}

static bool test_bit(int nr, const unsigned long *addr)
{
	return (addr[nr / (8 * sizeof(unsigned long))] &
		(1UL << (nr % (8 * sizeof(unsigned long))))) != 0;
}

static void udelay(unsigned long usecs)
{
}

static u32 sim_readl(const void *addr)
{
	uintptr_t p = (uintptr_t)addr;

	if (p >= (uintptr_t)sim_port_regs &&
	    p < (uintptr_t)sim_port_regs + sizeof(sim_port_regs)) {
		u32 off = (u32)(p - (uintptr_t)sim_port_regs);

		if (off == sim_active_pme_off && sim_pme_polls_left > 0) {
			sim_pme_polls_left--;
			if (sim_pme_polls_left > 0)
				return APCIE_PORT_L2_BUSY;
			sim_port_regs[off / 4] = BIT(4);
			sim_l2_armed = true;
			return BIT(4);
		}
		if (off == APCIE_PORT_LINKSTS && sim_l2_armed) {
			sim_port_regs[off / 4] = 0x99000345U;
			sim_port_regs[APCIE_PORT_INTSTAT / 4] |= BIT(9);
		}
		return sim_port_regs[off / 4];
	}
	if (p >= (uintptr_t)sim_phy_regs &&
	    p < (uintptr_t)sim_phy_regs + sizeof(sim_phy_regs))
		return sim_phy_regs[(p - (uintptr_t)sim_phy_regs) / 4];
	if (p >= (uintptr_t)sim_axi_regs &&
	    p < (uintptr_t)sim_axi_regs + sizeof(sim_axi_regs))
		return sim_axi_regs[(p - (uintptr_t)sim_axi_regs) / 4];
	if (p >= (uintptr_t)sim_pin_regs &&
	    p < (uintptr_t)sim_pin_regs + sizeof(sim_pin_regs))
		return sim_pin_regs[(p - (uintptr_t)sim_pin_regs) / 4];
	assert(0 && "unexpected MMIO read");
	return 0;
}

static void sim_writel(u32 val, void *addr)
{
	uintptr_t p = (uintptr_t)addr;

	if (p >= (uintptr_t)sim_port_regs &&
	    p < (uintptr_t)sim_port_regs + sizeof(sim_port_regs)) {
		u32 off = (u32)(p - (uintptr_t)sim_port_regs);

		if (off == 0x88)
			sim_pme_writes_88++;
		if (off == 0x8c)
			sim_pme_writes_8c++;
		if (off == 0x88 || off == 0x8c) {
			if (off != sim_active_pme_off) {
				/* RAZ/WI: hardware ignores writes to the inactive offset */
				return;
			}
			if (val & APCIE_PORT_L2_BUSY) {
				sim_port_regs[off / 4] = APCIE_PORT_L2_BUSY;
				sim_pme_polls_left = 2;
				return;
			}
		}
		if (off == APCIE_PORT_INTSTAT) {
			sim_port_regs[off / 4] &= ~val;
			return;
		}
		if (off == 0x814 || off == 0x82c) {
			sim_last_perst_written = val;
			if (!(sim_axi_regs[SLEEP_PCIE_AXI2AF_CTRL / 4] &
			      SLEEP_PCIE_AXI2AF_GUARD))
				sim_axi_unmasked_at_perst = true;
		}
		sim_port_regs[off / 4] = val;
		if (off == APCIE_PORT_APPCLK && !(val & APCIE_PORT_APPCLK_EN))
			sim_port_regs[SLEEP_PCIE_PORT_STATUS / 4] &=
				~SLEEP_PCIE_PORT_STATUS_BUSY;
		return;
	}
	if (p >= (uintptr_t)sim_phy_regs &&
	    p < (uintptr_t)sim_phy_regs + sizeof(sim_phy_regs)) {
		sim_phy_regs[(p - (uintptr_t)sim_phy_regs) / 4] = val;
		return;
	}
	if (p >= (uintptr_t)sim_axi_regs &&
	    p < (uintptr_t)sim_axi_regs + sizeof(sim_axi_regs)) {
		sim_axi_regs[(p - (uintptr_t)sim_axi_regs) / 4] = val;
		return;
	}
	if (p >= (uintptr_t)sim_pin_regs &&
	    p < (uintptr_t)sim_pin_regs + sizeof(sim_pin_regs)) {
		sim_pin_regs[(p - (uintptr_t)sim_pin_regs) / 4] = val;
		return;
	}
	assert(0 && "unexpected MMIO write");
}

#define readl(a) sim_readl(a)
#define writel(v, a) sim_writel((v), (a))
#define readl_poll_timeout_atomic(addr, val, cond, delay_us, timeout_us) ({ \
	int __ret = -ETIMEDOUT; \
	for (unsigned int __i = 0; __i < 16; __i++) { \
		(val) = readl(addr); \
		if (cond) { \
			__ret = 0; \
			break; \
		} \
	} \
	__ret; \
})

/*QUIESCE_PROD*/

static void sim_reset(u32 active_pme_off, u32 perst_off)
{
	memset(sim_port_regs, 0, sizeof(sim_port_regs));
	memset(sim_phy_regs, 0, sizeof(sim_phy_regs));
	memset(sim_axi_regs, 0, sizeof(sim_axi_regs));
	memset(sim_pin_regs, 0, sizeof(sim_pin_regs));
	sim_active_pme_off = active_pme_off;
	sim_pme_writes_88 = 0;
	sim_pme_writes_8c = 0;
	sim_pme_polls_left = 0;
	sim_l2_armed = false;
	sim_axi_unmasked_at_perst = false;
	sim_last_perst_written = 0xffffffffU;
	sim_port_regs[APCIE_PORT_APPCLK / 4] = 0x100001U;
	sim_port_regs[SLEEP_PCIE_PORT_STATUS / 4] = 0x3U;
	sim_port_regs[0x810 / 4] = 0x1U;
	sim_port_regs[perst_off / 4] = 0x1U;
	sim_port_regs[APCIE_PORT_LINKSTS / 4] = 0x9900021dU;
	sim_phy_regs[0] = 0x60fU;
	sim_phy_regs[1] = 0x35U;
	sim_axi_regs[SLEEP_PCIE_AXI2AF_CTRL / 4] = 0x40010001U;
}

int main(void)
{
	struct apple_sleep_soc soc = { .ps = { .apcie_gp = 0x3e8, .gpio = 0x130 } };
	unsigned long skip[4] = {};
	struct apple_sleep s;

	/* 1. T8103 s2r_hw uses +0x8c on legacy T8103 MMIO and reaches L2 */
	sim_reset(0x8c, 0x814);
	memset(&s, 0, sizeof(s));
	s.soc = &soc;
	s.pins = sim_pin_regs;
	s.pins_skip = skip;
	s.npins = 212;
	s.npcie_quiesce = 1;
	s.pcie_quiesce[0] = (struct apple_sleep_pcie_port_quiesce){
		.port = sim_port_regs,
		.phy = sim_phy_regs,
		.axi2af = sim_axi_regs,
		.port_idx = 0,
		.pme_turn_off = SIM_T8103_S2R_PME_OFF,
		.port_refclk = 0x810,
		.port_perst = 0x814,
		.phy_lane_ctl = 0x4,
		.perst_pin = -1,
	};
	apple_sleep_pcie_ports_quiesce(&s);
	assert(s.pcie_quiesce_l2_ok == 1);
	assert(s.pcie_quiesce_l2_timeout == 0);
	assert(s.pcie_quiesce_l2_timeout_mask == 0);
	assert(sim_pme_writes_8c == 1 && sim_pme_writes_88 == 0);
	assert(sim_port_regs[0x8c / 4] == BIT(4));
	assert(sim_axi_unmasked_at_perst);
	assert(sim_axi_regs[SLEEP_PCIE_AXI2AF_CTRL / 4] & SLEEP_PCIE_AXI2AF_GUARD);
	assert(!(sim_port_regs[APCIE_PORT_APPCLK / 4] & APCIE_PORT_APPCLK_EN));
	assert(!(sim_port_regs[0x810 / 4] & SLEEP_PCIE_PORT_REFCLK_EN));
	assert(!(sim_phy_regs[0] & (APCIE_PHY_CTRL_CLK0REQ | APCIE_PHY_CTRL_CLK1REQ)));

	/* 2. Legacy fallback t8103_hw also uses +0x8c and reaches L2 */
	sim_reset(0x8c, 0x814);
	memset(&s, 0, sizeof(s));
	s.soc = &soc;
	s.npcie_quiesce = 1;
	s.pcie_quiesce[0] = (struct apple_sleep_pcie_port_quiesce){
		.port = sim_port_regs,
		.phy = sim_phy_regs,
		.axi2af = sim_axi_regs,
		.port_idx = 0,
		.pme_turn_off = SIM_T8103_HW_PME_OFF,
		.port_refclk = 0x810,
		.port_perst = 0x814,
		.phy_lane_ctl = 0x4,
		.perst_pin = -1,
	};
	apple_sleep_pcie_ports_quiesce(&s);
	assert(s.pcie_quiesce_l2_ok == 1);
	assert(s.pcie_quiesce_l2_timeout == 0);
	assert(sim_pme_writes_8c == 1 && sim_pme_writes_88 == 0);

	/* 3. Negative control: writing +0x88 on T8103 RAZ/WI reproduces L2 timeout on port0 */
	sim_reset(0x8c, 0x814);
	memset(&s, 0, sizeof(s));
	s.soc = &soc;
	s.npcie_quiesce = 1;
	s.pcie_quiesce[0] = (struct apple_sleep_pcie_port_quiesce){
		.port = sim_port_regs,
		.phy = sim_phy_regs,
		.axi2af = sim_axi_regs,
		.port_idx = 0,
		.pme_turn_off = SIM_PORT_PME_GEN4,
		.port_refclk = 0x810,
		.port_perst = 0x814,
		.phy_lane_ctl = 0x4,
		.perst_pin = -1,
	};
	apple_sleep_pcie_ports_quiesce(&s);
	assert(s.pcie_quiesce_l2_ok == 0);
	assert(s.pcie_quiesce_l2_timeout == 1);
	assert(s.pcie_quiesce_l2_timeout_mask == BIT(0));
	assert(sim_pme_writes_88 == 1 && sim_pme_writes_8c == 0);

	/* 4. Gen4 T8152 keeps +0x88 and reaches L2 with PIPE reset */
	sim_reset(0x88, 0x82c);
	memset(&s, 0, sizeof(s));
	s.soc = &soc;
	s.npcie_quiesce = 1;
	s.pcie_quiesce[0] = (struct apple_sleep_pcie_port_quiesce){
		.port = sim_port_regs,
		.phy = sim_phy_regs,
		.port_idx = 2,
		.pme_turn_off = SIM_T8152_HW_PME_OFF,
		.port_refclk = 0,
		.port_perst = 0x82c,
		.perst_pin = -1,
		.pipe_rst = true,
	};
	apple_sleep_pcie_ports_quiesce(&s);
	assert(s.pcie_quiesce_l2_ok == 1);
	assert(s.pcie_quiesce_l2_timeout == 0);
	assert(sim_pme_writes_88 == 1 && sim_pme_writes_8c == 0);
	assert(sim_last_perst_written == BIT(16));

	return 0;
}
'''


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--mutation", choices=[
        "drop-boot-trained-gpios",
        "wrong-reset-direction",
        "drop-aux-phased-guard",
        "drop-asis-enoent",
        "noirq-hw-teardown",
        "drop-wakeup-check",
        "pre-commit-pwren-off",
        "pwren-before-prepare-regs",
        "drop-saved-committed-flag",
        "bad-smc-key-base",
        "restore-perst-high-while-unpowered",
        "pre-commit-port-quiesce",
        "quiesce-after-perst",
        "wrong-s2r-pme-turn-off-offset",
        "wrong-t8152-pme-turn-off-offset",
        "wrong-pme-turn-off-offset",
        "drop-t8103-s2r-noirq",
        "drop-t8112-s2r-noirq",
    ])
    args = ap.parse_args()

    src, sleep_src, smc_src = (
        (SRC, SLEEP_SRC, SMC_SRC)
        if not args.mutation
        else apply_mutation(SRC, SLEEP_SRC, SMC_SRC, args.mutation)
    )
    try:
        check_setup_port_wiring(src, sleep_src, smc_src)
        prod = build_production(src)
        with tempfile.TemporaryDirectory() as td:
            c_file = Path(td) / "test.c"
            exe = Path(td) / "test"
            c_file.write_text(FIXTURE.replace("/*PRODUCTION*/", prod))
            subprocess.run(
                ["clang", "-std=gnu11", "-Wall", "-Werror", "-Wno-unused-parameter", str(c_file), "-o", str(exe)],
                check=True,
            )
            r = subprocess.run([str(exe)], capture_output=True, text=True)
            if r.returncode != 0:
                raise AssertionError(f"test binary failed: {r.stderr.strip()}")
            qc_file = Path(td) / "quiesce_test.c"
            qexe = Path(td) / "quiesce_test"
            qc_file.write_text(build_quiesce_harness(src, sleep_src))
            subprocess.run(
                ["clang", "-std=gnu11", "-Wall", "-Werror", "-Wno-unused-parameter", str(qc_file), "-o", str(qexe)],
                check=True,
            )
            qr = subprocess.run([str(qexe)], capture_output=True, text=True)
            if qr.returncode != 0:
                raise AssertionError(f"quiesce test binary failed: {qr.stderr.strip()}")
            print("4 pcie-apple commit-quiesce L2 tests PASS")
    except AssertionError as e:
        print(f"Assertion failed: {e}", file=sys.stderr)
        return 1

    print("12 pcie-apple PWREN probe-link and commit-powerdown tests PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
