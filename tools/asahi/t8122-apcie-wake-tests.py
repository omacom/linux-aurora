#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Exercise T8122 extra-port wake with simulated PHY and port timeouts."""

from pathlib import Path
import re
import resource
import subprocess
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sleep_test_utils import function  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
SLEEP = (ROOT / "drivers/soc/apple/sleep.c").read_text()
T8122 = (ROOT / "drivers/soc/apple/sleep-t8122.h").read_text()
DART = (ROOT / "drivers/iommu/apple-dart.c").read_text()
PCIE = (ROOT / "drivers/pci/controller/pcie-apple.c").read_text()

DEFINES = re.findall(
    r"^#define (?:APCIE_PHY_CTRL_CLK\w+|APCIE_PHY_CTRL_RESET|"
    r"APCIE_PORT_PHY_EN\d|APCIE_PORT_APPCLK|APCIE_PORT_INTMSK|APCIE_PORT_INTSTAT|"
    r"APCIE_PORT_PERST|APCIE_POLL_US|T8122_APCIE_PORTS|T8122_APCIE_PORT_INTR2AXI)\b.*$",
    SLEEP + T8122, re.M,
)
PORT_WORDS = re.search(r"^static const u16 t8122_port_words\[\].*?^\};", T8122, re.M | re.S)

FIXTURE = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uint32_t u32;
typedef uint16_t u16;
#define __iomem
#define BIT(n) (1UL << (n))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define WARN_ON_ONCE(x) (x)
#define guard(type) fake_guard
#define fake_guard(lock) ((void)(lock))
#define PCI_SLOT(devfn) (((devfn) >> 3) & 31)
#define set_bit(n, p) (*(p) |= BIT(n))
#define dev_err(dev, ...) ((void)(dev))

/* CONSTANTS */

struct apple_dart {
    bool host_resumes, commands_gated;
    int lock;
};
struct device { struct apple_dart *dart; };
struct apple_sleep { struct device *dev; };
struct apple_pcie { bool t8122_native; };
struct pci_dev { unsigned int devfn; };
struct pci_bus { struct pci_bus *parent; struct pci_dev *self; };
struct {
    struct {
        void *port, *phy;
        struct device *dart;
        bool saved;
        u32 port_saved[ARRAY_SIZE(t8122_port_words)];
    } apcie_port[T8122_APCIE_PORTS];
    unsigned long apcie_failed;
} t8122;

static u32 port[3][0x4024 / 4], phy[3];
static unsigned int port_reads[3], port_writes[3];
static unsigned long missing_phy_ack, missing_ready;
static struct apple_dart darts[3];
static struct device devices[3];
static struct apple_sleep sleep_state;

static u32 readl(void *addr)
{
    for (unsigned int i = 1; i < 3; i++) {
        if (addr == &phy[i]) {
            u32 value = phy[i];
            if (!(missing_phy_ack & BIT(i))) {
                if (value & APCIE_PHY_CTRL_CLK0REQ)
                    value |= APCIE_PHY_CTRL_CLK0ACK;
                if (value & APCIE_PHY_CTRL_CLK1REQ)
                    value |= APCIE_PHY_CTRL_CLK1ACK;
            }
            return value;
        }
        if (addr == &port[i][0x804 / 4]) {
            port_reads[i]++;
            return !(missing_ready & BIT(i));
        }
    }
    assert(false && "unexpected register read");
    return 0;
}

static void writel(u32 value, void *addr)
{
    for (unsigned int i = 1; i < 3; i++) {
        if (addr == &phy[i]) {
            phy[i] = value;
            return;
        }
        if ((uintptr_t)addr >= (uintptr_t)port[i] &&
            (uintptr_t)addr < (uintptr_t)(port[i] + ARRAY_SIZE(port[i]))) {
            port_writes[i]++;
            *(u32 *)addr = value;
            return;
        }
    }
    assert(false && "unexpected register write");
}

#define readl_poll_timeout_atomic(addr, val, cond, delay, timeout) \
    ((val) = readl(addr), (cond) ? 0 : -ETIMEDOUT)
#define dev_get_drvdata(dev) ((dev)->dart)

/* ACTUAL_FUNCTIONS */

static void reset(void)
{
    memset(&t8122, 0, sizeof(t8122));
    memset(port, 0, sizeof(port));
    memset(phy, 0, sizeof(phy));
    memset(darts, 0, sizeof(darts));
    memset(port_reads, 0, sizeof(port_reads));
    memset(port_writes, 0, sizeof(port_writes));
    missing_phy_ack = missing_ready = 0;
    for (unsigned int i = 1; i < 3; i++) {
        devices[i].dart = &darts[i];
        t8122.apcie_port[i].port = port[i];
        t8122.apcie_port[i].phy = &phy[i];
        t8122.apcie_port[i].dart = &devices[i];
        t8122.apcie_port[i].saved = true;
        t8122.apcie_port[i].port_saved[0] = 0xcafe;
    }
    t8122.apcie_port[0].saved = true; /* The extra-port path never handles this slot. */
}

static void check_phy_failure(void)
{
    struct apple_pcie host = { .t8122_native = true }, other = { 0 };
    struct pci_dev root_port = { .devfn = 1 << 3 };
    struct pci_dev downstream_bridge = { .devfn = 0 };
    struct pci_bus root = { 0 }, bus = { &root, &root_port };
    struct pci_bus nested = { &bus, &downstream_bridge };

    reset();
    missing_phy_ack = BIT(1);
    t8122_extra_ports_wake(&sleep_state, 0);
    assert(port_reads[1] == 0 && port_writes[1] == 1);
    assert(darts[1].commands_gated && darts[1].host_resumes);
    assert(port_reads[2] == 1 && !darts[2].commands_gated);
    assert(port[2][t8122_port_words[0] / 4] == 0xcafe);
    assert(port[2][T8122_APCIE_PORT_INTR2AXI / 4] == 3);
    assert(apple_sleep_t8122_failed_ports() == BIT(1));
    assert(apple_pcie_t8122_config_blocked(&host, &root, 1 << 3));
    assert(apple_pcie_t8122_config_blocked(&host, &nested, 0));
    assert(!apple_pcie_t8122_config_blocked(&host, &root, 0));
    assert(!apple_pcie_t8122_config_blocked(&host, &root, 2 << 3));
    assert(!apple_pcie_t8122_config_blocked(&other, &root, 1 << 3));
}

int main(void)
{
    check_phy_failure();
    reset();
    missing_ready = BIT(2);
    t8122_extra_ports_wake(&sleep_state, 0);
    assert(port_reads[2] == 1 && port[2][T8122_APCIE_PORT_INTR2AXI / 4] == 0);
    assert(darts[2].commands_gated && apple_sleep_t8122_failed_ports() == BIT(2));
    assert(!darts[1].commands_gated);

    reset();
    t8122_extra_ports_wake(&sleep_state, -ETIMEDOUT);
    assert(!port_writes[1] && !port_writes[2] && !port_reads[1] && !port_reads[2]);
    assert(darts[1].commands_gated && darts[2].commands_gated);
    assert(apple_sleep_t8122_failed_ports() == (BIT(1) | BIT(2)));

    reset();
    t8122.apcie_port[1].saved = false;
    t8122_extra_ports_wake(&sleep_state, 0);
    assert(!port_writes[1] && !port_reads[1] && darts[1].commands_gated);
    assert(!darts[2].commands_gated && apple_sleep_t8122_failed_ports() == BIT(1));

    reset();
    t8122.apcie_port[2].port = NULL; /* Not enabled on this board. */
    t8122.apcie_port[2].saved = false;
    t8122_extra_ports_wake(&sleep_state, -ETIMEDOUT);
    assert(!darts[2].commands_gated && apple_sleep_t8122_failed_ports() == BIT(1));
    puts("T8122 PHY, ready, root-complex timeouts and an unsaved port: PASS");
    return 0;
}
"""

ACTUAL = (
    function(SLEEP, "sleep_apcie_phy_clock"),
    function(T8122, "apple_sleep_t8122_failed_ports"),
    function(DART, "apple_dart_host_wake_failed"),
    function(T8122, "t8122_extra_port_wake"),
    function(T8122, "t8122_extra_ports_wake"),
    function(PCIE, "apple_pcie_t8122_config_blocked"),
)

resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
constants = "\n".join(DEFINES) + "\n" + PORT_WORDS.group()
with tempfile.TemporaryDirectory(prefix="t8122-apcie-") as tmp:
    c_file, test = Path(tmp) / "test.c", Path(tmp) / "test"
    c_file.write_text(FIXTURE.replace("/* CONSTANTS */", constants)
                      .replace("/* ACTUAL_FUNCTIONS */", "\n".join(ACTUAL)))
    subprocess.run(["cc", "-std=gnu11", "-Wall", "-Werror", str(c_file), "-o", str(test)],
                   check=True)
    subprocess.run([str(test)], check=True)
