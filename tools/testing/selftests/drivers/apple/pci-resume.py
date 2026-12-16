#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Exercise PCI resume ownership with a parked port and a resetting endpoint."""

import argparse
from pathlib import Path
import subprocess
import tempfile

PRELUDE = r"""

#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#define PM_SUSPEND_MEM 3
static int pm_suspend_target_state = PM_SUSPEND_MEM;
#define READ_ONCE(x) (x)
#define BIT(n) (1UL << (n))
#define PCI_SLOT(x) (((x) >> 3) & 31)
#define PCI_FUNC(x) ((x) & 7)
struct pci_dev;
struct pci_bus {
  struct pci_dev *self;
};
struct pci_dev {
  struct pci_bus *bus;
  int devfn;
};
struct apple_pcie_port {
  int idx;
  bool cold_rp_state;
};
struct apple_pcie {
  struct apple_pcie_port *t6050_port;
  bool t6050_woke, t6050_warm_done, t6050_keep_alive, t6050_lost, t6050_down;
  unsigned long t6050_cold_lost;
  unsigned int t6050_retired_fns, t6050_reset_slot;
};
struct pci_host_bridge {
  struct pci_bus *bus;
  bool (*resume_config_unavailable)(struct pci_host_bridge *, struct pci_dev *);
};
static struct apple_pcie_port ports[] = {{0, false}, {1, true}};
static struct apple_pcie host;
static struct pci_host_bridge bridge;
static struct pci_host_bridge *pci_find_host_bridge(struct pci_bus *bus) {
  return &bridge;
}
static struct apple_pcie *pci_host_bridge_priv(struct pci_host_bridge *b) {
  return &host;
}
static struct apple_pcie_port *apple_pcie_port_from_root(struct apple_pcie *p,
                                                         struct pci_dev *rp) {
  return PCI_SLOT(rp->devfn) < 2 ? &ports[PCI_SLOT(rp->devfn)] : 0;
}
"""

TESTS = r"""

int main(void) {
  struct pci_bus root = {0};
  struct pci_dev port = {&root, 0}, sd = {&root, 8}, other = {&root, 16};
  struct pci_bus radio = {&port}, card = {&sd};
  struct pci_dev switchdev = {&radio, 8};
  struct pci_bus indirect = {&switchdev};
  struct pci_dev fn = {&radio, 0};
  bridge.bus = &root;
  host.t6050_port = ports;
  host.t6050_cold_lost = 2;
  assert(!pci_pm_config_unavailable(&sd));
  bridge.resume_config_unavailable = apple_pcie_t6050_config_unavailable;
  pm_suspend_target_state = 0;
  assert(!pci_pm_config_unavailable(&sd));
  pm_suspend_target_state = PM_SUSPEND_MEM;
  unsigned checked = 0, matched = 0;
  for (int v = 0; v < 128; v++) {
    host.t6050_woke = !!(v & 1);
    host.t6050_warm_done = !!(v & 2);
    host.t6050_keep_alive = !!(v & 4);
    host.t6050_down = !!(v & 8);
    host.t6050_lost = !!(v & 16);
    host.t6050_retired_fns = (v & 32) ? 6 : 0;
    host.t6050_reset_slot = (v & 64) ? 1 : 0;
    for (int i = 0; i < 256; i++) {
      fn.devfn = i;
      fn.bus = &radio;
      bool control_up = (v & 31) == 3;
      bool same_slot = (i / 8) == ((v >> 6) & 1);
      bool want =
          control_up && same_slot && (v & 32) && (i % 8 == 1 || i % 8 == 2);
      assert(pci_pm_config_unavailable(&fn) == want);
      matched += want;
      fn.bus = &card;
      assert(!pci_pm_config_unavailable(&fn));
      fn.bus = &indirect;
      assert(!pci_pm_config_unavailable(&fn));
      checked += 3;
    }
  }
  for (int mask = 0; mask < 4; mask++) {
    host.t6050_cold_lost = mask;
    for (int saved = 0; saved < 2; saved++) {
      ports[1].cold_rp_state = saved;
      assert(pci_pm_config_unavailable(&sd) == (saved && (mask & 2)));
      assert(!pci_pm_config_unavailable(&port));
      assert(!pci_pm_config_unavailable(&other));
      checked += 3;
    }
  }
  printf("PASS %u routing cases, %u matching endpoints, opt-out default "
         "preserved\n",
         checked, matched);
}
"""


def function(path, signature):
    source = path.read_text()
    start = source.index(signature)
    return source[start:source.index("\n}", start) + 2] + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, default=Path(__file__).resolve().parents[5])
    parser.add_argument("--cc", default="cc")
    args = parser.parse_args()
    pci = args.source / "drivers/pci"
    host = function(pci / "controller/pcie-apple.c",
                    "static bool apple_pcie_t6050_config_unavailable(")
    core = function(pci / "pci-driver.c", "static bool pci_pm_config_unavailable(")
    with tempfile.TemporaryDirectory() as directory:
        binary = Path(directory) / "resume"
        subprocess.run([args.cc, "-x", "c", "-std=c11", "-Wall", "-Werror", "-O2",
                        "-o", str(binary), "-"], input=PRELUDE + host + core + TESTS,
                       text=True, check=True)
        subprocess.run([str(binary)], check=True, timeout=10)


if __name__ == "__main__":
    main()
