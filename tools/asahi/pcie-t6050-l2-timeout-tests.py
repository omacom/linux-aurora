#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Verify T6050 PME_Turn_Off / L2 wait is bounded to 25 ms."""

from __future__ import annotations

import argparse
import re
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
PCIE_C = ROOT / "drivers/pci/controller/pcie-apple.c"

MUTATIONS: dict[str, tuple[str, str]] = {
    "revert-500ms": (
        "#define PORT_T6050_L2_TIMEOUT_US\t25000",
        "#define PORT_T6050_L2_TIMEOUT_US\t500000",
    ),
    "skip-l2-wait": (
        "\tret2 = apple_pcie_t6050_wait(port, port->base, PORT_LINKSTS, PORT_LINKSTS_L2,\n"
        "\t\t\t\t     PORT_LINKSTS_L2, PORT_T6050_L2_TIMEOUT_US);",
        "\tret2 = 0;",
    ),
}

HARNESS = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

typedef uint32_t u32;
#define __iomem
#define BIT(n) (1u << (n))

#define PORT_APPCLK		0x00800
#define PORT_APPCLK_CGDIS	BIT(8)
#define PORT_PME_TURN_OFF	0x00088
#define PORT_PME_TURN_OFF_SEND	BIT(0)
#define PORT_PME_TURN_OFF_BIT4	BIT(4)
#define PORT_LINKSTS		0x00208
#define PORT_LINKSTS_L2		BIT(6)

struct apple_pcie_port {
	void __iomem *base;
};

static u32 reg_appclk;
static u32 reg_pme;
static int wait_calls;
static u32 wait_offsets[4];
static unsigned int wait_timeouts[4];
static int wait_returns[4];

static u32 apple_pcie_port_readl(struct apple_pcie_port *port, u32 off)
{
	(void)port;
	return off == PORT_APPCLK ? reg_appclk : 0;
}

static void apple_pcie_port_writel(struct apple_pcie_port *port, u32 val, u32 off)
{
	(void)port;
	if (off == PORT_APPCLK)
		reg_appclk = val;
	else if (off == PORT_PME_TURN_OFF)
		reg_pme = val;
}

static int apple_pcie_t6050_wait(struct apple_pcie_port *port, void __iomem *base,
				 u32 offset, u32 mask, u32 value, unsigned int timeout_us)
{
	int idx = wait_calls++;
	(void)port; (void)base; (void)mask; (void)value;
	if (idx < 4) {
		wait_offsets[idx] = offset;
		wait_timeouts[idx] = timeout_us;
		return wait_returns[idx];
	}
	return 0;
}

%s

int main(void)
{
	struct apple_pcie_port port = {};

	/* Both waits are issued and bounded to 25 ms (<= 25000 us, >= 10000 us PCIe spec). */
	wait_calls = 0;
	wait_returns[0] = 0;
	wait_returns[1] = -ETIMEDOUT;
	assert(apple_pcie_t6050_port_l2(&port) == -ETIMEDOUT);
	assert(wait_calls == 2);
	assert(wait_offsets[0] == PORT_PME_TURN_OFF);
	assert(wait_offsets[1] == PORT_LINKSTS);
	assert(wait_timeouts[0] >= 10000 && wait_timeouts[0] <= 25000);
	assert(wait_timeouts[1] >= 10000 && wait_timeouts[1] <= 25000);
	assert(reg_appclk & PORT_APPCLK_CGDIS);
	assert(reg_pme == (PORT_PME_TURN_OFF_SEND | PORT_PME_TURN_OFF_BIT4));
	return 0;
}
"""


def extract(source: str) -> str:
    m_def = re.search(r"^#define PORT_T6050_L2_TIMEOUT_US\s+\d+", source, re.M)
    assert m_def, "missing PORT_T6050_L2_TIMEOUT_US"
    m_fn = re.search(r"^static int apple_pcie_t6050_port_l2\([^\n]*\n\{", source, re.M)
    assert m_fn, "missing apple_pcie_t6050_port_l2"
    depth = 0
    for idx in range(m_fn.start(), len(source)):
        if source[idx] == "{":
            depth += 1
        elif source[idx] == "}":
            depth -= 1
            if depth == 0:
                return m_def.group(0) + "\n\n" + source[m_fn.start() : idx + 1]
    raise AssertionError("unterminated function")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mutation", choices=sorted(MUTATIONS))
    args = parser.parse_args()

    src = PCIE_C.read_text()
    if args.mutation:
        old, new = MUTATIONS[args.mutation]
        assert old in src, f"mutation target missing: {args.mutation}"
        src = src.replace(old, new, 1)

    with tempfile.TemporaryDirectory(prefix="pcie-t6050-l2-") as d:
        c_path = Path(d) / "test.c"
        bin_path = Path(d) / "test"
        c_path.write_text(HARNESS % extract(src))
        cc_cmd = ["cc", "-Wall", "-Wextra", "-Werror", "-O2"]
        if args.mutation:
            cc_cmd.extend(["-Wno-unused-function", "-Wno-unused-parameter"])
        cc_cmd.extend([str(c_path), "-o", str(bin_path)])
        subprocess.run(cc_cmd, check=True)
        rc = subprocess.run([str(bin_path)]).returncode
        if rc != 0:
            return rc if rc > 0 else 1

    print("PASS pcie-t6050-l2-timeout: both PME_Turn_Off and L2 waits issued and bounded to 25 ms")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
