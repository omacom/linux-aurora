#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Verify primary external-output DCP S2R routing against the real helpers.

A primary DCP that drives an external output (e.g. fixed HDMI-A with dp-phy,
direct HDMI-A connector, or Type-C display routes) has no internal panel: its
pipe is powered off by dcp_poweroff() on DPMS off and DRM suspend, so deep
sleep must route it through dcp_s2r_ext_capable() rather than internal-panel
dcp_s2r_capable() (which sends set_power_state(0)/D572 and wakes with
dcp_s2r_display_on()). Internal eDP panels stay on dcp_s2r_capable(), and
dcp_s2r_pm_register() runs after fixed_phy and Type-C routes are probed.

--mutation names a production-code defect that the test matrix must kill.
"""
import argparse
import re
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DCP = "drivers/gpu/drm/apple/dcp.c"
DCP_HDR = "drivers/gpu/drm/apple/dcp-internal.h"

MUTATIONS = {
    # Old bug: primary external DCP stays on internal-panel dcp_s2r_capable().
    "keep-internal": (
        "\tif (dcp_s2r_primary_external(dcp))\n\t\treturn false;\n",
        "",
    ),
    # Drop primary external routing from dcp_s2r_ext_capable().
    "drop-ext-route": (
        "\tbool ext_hw = dcp->hw.s2r_ext ||\n"
        "\t\t      (dcp_s2r_primary_external(dcp) && dcp->hw.s2r_no_secure_port);\n",
        "\tbool ext_hw = dcp->hw.s2r_ext;\n",
    ),
    # Ignore fixed_phy / external output when classifying primary DCP.
    "ignore-ext-output": (
        "\t       (dcp_has_external_output(dcp) ||\n",
        "\t       (false ||\n",
    ),
    # Ignore HDMI-A connector without fixed_phy (e.g. direct HDMI on primary DCP).
    "ignore-hdmia": (
        "\t\tdcp->fixed_connector_type == DRM_MODE_CONNECTOR_HDMIA ||\n",
        "\t\tfalse ||\n",
    ),
    # Route secure-port primary external DCPs into ext path that lacks secure restart.
    "ignore-secure-port": (
        "(dcp_s2r_primary_external(dcp) && dcp->hw.s2r_no_secure_port);",
        "dcp_s2r_primary_external(dcp);",
    ),
    # Offer a T6020 static layout on a board without apple,sleep-tested.
    "drop-sleep-tested": (
        "\tif (hw->s2r_sleep_tested_compat &&\n",
        "\tif (false && hw->s2r_sleep_tested_compat &&\n",
    ),
    "skip-layout-gate": (
        "\tdcp_s2r_gate_static_layout(dcp);\n",
        "",
    ),
    # Register S2R PM notifier before fixed_phy/Type-C routes are probed.
    "early-pm-register": (
        "\tret = dcp_s2r_pm_register(dcp);\n\tif (ret)\n\t\treturn ret;\n\n\tif (!dcp_ext_idle_capable(dcp)) {",
        "\tif (!dcp_ext_idle_capable(dcp)) {",
    ),
}


def block(text, start):
    opening = text.index("{", start)
    depth = 0
    for end in range(opening, len(text)):
        depth += text[end] == "{"
        depth -= text[end] == "}"
        if not depth:
            return text[start:end + 1]
    raise AssertionError("unbalanced production block")


def function(text, name):
    match = re.search(r"\n((?:static (?:inline )?)?[^\n;]*\b" + name + r"\([^;{}]*\)\n)\{", text)
    assert match, name
    return block(text, match.start(1))


HARNESS = r"""
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

enum dcp_firmware_version {
	DCP_FIRMWARE_H17P = 17,
	DCP_FIRMWARE_V_26_6 = 26,
	DCP_FIRMWARE_V_27_0 = 27,
};

#define DRM_MODE_CONNECTOR_Unknown 0
#define DRM_MODE_CONNECTOR_DisplayPort 10
#define DRM_MODE_CONNECTOR_HDMIA 11
#define DRM_MODE_CONNECTOR_eDP 14
#define DRM_MODE_CONNECTOR_USB 20

enum { dcpep_unnamed_500 = 0 };

struct device_node {
	bool has_display_power;
};
struct device {
	struct device_node *of_node;
};
struct dcp_v27_method {
	char tag[8];
};
struct dcp_s2r_layout {
	int dummy;
};
struct apple_dcp_hw_data {
	bool s2r;
	bool s2r_ext;
	bool s2r_no_secure_port;
	bool s2r_v27_only;
	const char *s2r_sleep_tested_compat;
	const struct dcp_s2r_layout *s2r_layout;
};
struct apple_dcp {
	struct device *dev;
	struct apple_dcp_hw_data hw;
	int fw_compat;
	bool dcpext;
	unsigned int nr_typec_routes;
	void *fixed_phy;
	int fixed_connector_type;
	bool s2r_dt_layout_ok;
	const struct dcp_v27_method *v27_methods;
};

#define KUNIT_STATIC_STUB_REDIRECT(...) do { } while (0)

/* Whether the board's sleep controller carries apple,sleep-tested. */
static bool board_sleep_tested;

static bool apple_sleep_tested(const char *compat)
{
	assert(!strcmp(compat, "apple,t6020-sleep"));
	return board_sleep_tested;
}

static bool of_property_present(const struct device_node *np, const char *name)
{
	return np && strcmp(name, "apple,display-power") == 0 && np->has_display_power;
}
"""

TESTS = r"""
int main(void)
{
	struct device_node np_pwr = { .has_display_power = true };
	struct device_node np_nopwr = { .has_display_power = false };
	struct device dev_pwr = { .of_node = &np_pwr };
	struct device dev_nopwr = { .of_node = &np_nopwr };
	struct dcp_s2r_layout layout = { .dummy = 1 };
	struct dcp_v27_method methods_ok[1] = { { .tag = "A500" } };
	struct dcp_v27_method methods_empty[1] = { { .tag = "" } };
	int phy_tok = 1;

	/* 1. Internal eDP panel on primary DCP stays on dcp_s2r_capable(). */
	{
		struct apple_dcp dcp = {
			.dev = &dev_pwr,
			.hw = { .s2r = true, .s2r_no_secure_port = true, .s2r_layout = &layout },
			.fw_compat = DCP_FIRMWARE_V_27_0,
			.fixed_connector_type = DRM_MODE_CONNECTOR_eDP,
			.v27_methods = methods_ok,
		};
		assert(dcp_s2r_capable(&dcp));
		assert(!dcp_s2r_ext_capable(&dcp));
	}

	/* 2. Probe-time internal panel (connector still Unknown) stays internal. */
	{
		struct apple_dcp dcp = {
			.dev = &dev_pwr,
			.hw = { .s2r = true, .s2r_no_secure_port = true, .s2r_layout = &layout },
			.fw_compat = DCP_FIRMWARE_V_27_0,
			.fixed_connector_type = DRM_MODE_CONNECTOR_Unknown,
			.v27_methods = methods_ok,
		};
		assert(dcp_s2r_capable(&dcp));
		assert(!dcp_s2r_ext_capable(&dcp));
	}

	/* 3. Primary DCP with fixed HDMI-A PHY routes to dcp_s2r_ext_capable(). */
	{
		struct apple_dcp dcp = {
			.dev = &dev_pwr,
			.hw = { .s2r = true, .s2r_no_secure_port = true, .s2r_layout = &layout },
			.fw_compat = DCP_FIRMWARE_V_27_0,
			.fixed_phy = &phy_tok,
			.fixed_connector_type = DRM_MODE_CONNECTOR_HDMIA,
			.v27_methods = methods_ok,
		};
		assert(!dcp_s2r_capable(&dcp));
		assert(dcp_s2r_ext_capable(&dcp));
	}

	/* 4. Primary DCP with fixed PHY even before connector type is set routes to ext. */
	{
		struct apple_dcp dcp = {
			.dev = &dev_pwr,
			.hw = { .s2r = true, .s2r_no_secure_port = true, .s2r_layout = &layout },
			.fw_compat = DCP_FIRMWARE_V_27_0,
			.fixed_phy = &phy_tok,
			.fixed_connector_type = DRM_MODE_CONNECTOR_Unknown,
			.v27_methods = methods_ok,
		};
		assert(!dcp_s2r_capable(&dcp));
		assert(dcp_s2r_ext_capable(&dcp));
	}

	/* 5. Primary DCP with direct HDMI-A (no fixed_phy) routes to dcp_s2r_ext_capable(). */
	{
		struct apple_dcp dcp = {
			.dev = &dev_pwr,
			.hw = { .s2r = true, .s2r_no_secure_port = true, .s2r_layout = &layout },
			.fw_compat = DCP_FIRMWARE_V_27_0,
			.fixed_connector_type = DRM_MODE_CONNECTOR_HDMIA,
			.v27_methods = methods_ok,
		};
		assert(!dcp_s2r_capable(&dcp));
		assert(dcp_s2r_ext_capable(&dcp));
	}

	/* 6. Primary DCP with Type-C routes goes to dcp_s2r_ext_capable(). */
	{
		struct apple_dcp dcp = {
			.dev = &dev_pwr,
			.hw = { .s2r = true, .s2r_no_secure_port = true, .s2r_layout = &layout },
			.fw_compat = DCP_FIRMWARE_V_27_0,
			.nr_typec_routes = 2,
			.fixed_connector_type = DRM_MODE_CONNECTOR_Unknown,
			.v27_methods = methods_ok,
		};
		assert(!dcp_s2r_capable(&dcp));
		assert(dcp_s2r_ext_capable(&dcp));
	}

	/* 7. Primary external DCP with a secure port stays out of ext path (no secure restart). */
	{
		struct apple_dcp dcp = {
			.dev = &dev_pwr,
			.hw = { .s2r = true, .s2r_no_secure_port = false, .s2r_layout = &layout },
			.fw_compat = DCP_FIRMWARE_V_27_0,
			.fixed_phy = &phy_tok,
			.fixed_connector_type = DRM_MODE_CONNECTOR_HDMIA,
			.v27_methods = methods_ok,
		};
		assert(!dcp_s2r_capable(&dcp));
		assert(!dcp_s2r_ext_capable(&dcp));
	}

	/* 8. Missing A500 method tag or apple,display-power disables both paths. */
	{
		struct apple_dcp dcp = {
			.dev = &dev_pwr,
			.hw = { .s2r = true, .s2r_no_secure_port = true, .s2r_layout = &layout },
			.fw_compat = DCP_FIRMWARE_V_27_0,
			.fixed_phy = &phy_tok,
			.fixed_connector_type = DRM_MODE_CONNECTOR_HDMIA,
			.v27_methods = methods_empty,
		};
		assert(!dcp_s2r_capable(&dcp));
		assert(!dcp_s2r_ext_capable(&dcp));

		dcp.v27_methods = methods_ok;
		dcp.dev = &dev_nopwr;
		assert(!dcp_s2r_capable(&dcp));
		assert(!dcp_s2r_ext_capable(&dcp));
	}

	/* 9. Native external DCP (hw.s2r_ext) unchanged. */
	{
		struct apple_dcp dcp = {
			.dev = &dev_pwr,
			.hw = { .s2r_ext = true, .s2r_no_secure_port = true, .s2r_layout = &layout },
			.fw_compat = DCP_FIRMWARE_V_27_0,
			.dcpext = true,
			.v27_methods = methods_ok,
		};
		assert(!dcp_s2r_capable(&dcp));
		assert(dcp_s2r_ext_capable(&dcp));
	}

	/* 10. A static layout tied to apple,sleep-tested (T6020 dcpext) follows the board. */
	{
		struct apple_dcp dcp = {
			.dev = &dev_pwr,
			.hw = { .s2r_ext = true, .s2r_no_secure_port = true, .s2r_layout = &layout,
				.s2r_sleep_tested_compat = "apple,t6020-sleep" },
			.fw_compat = DCP_FIRMWARE_V_27_0,
			.dcpext = true,
			.v27_methods = methods_ok,
		};
		board_sleep_tested = false;
		dcp_s2r_gate_static_layout(&dcp);
		assert(!dcp_s2r_ext_capable(&dcp));
		board_sleep_tested = true;
		assert(!dcp_s2r_ext_capable(&dcp));
		dcp.hw.s2r_ext = true;
		dcp_s2r_gate_static_layout(&dcp);
		board_sleep_tested = false;
		assert(dcp_s2r_ext_capable(&dcp));
	}

	return 0;
}
"""


def check_probe_order(source):
    probe = function(source, "dcp_platform_probe_pipe")
    phy_pos = probe.find("dcp->fixed_phy = dcp->phy;")
    routes_pos = probe.find("dcp_register_typec_routes(dcp)")
    pm_pos = probe.find("dcp_s2r_pm_register(dcp)")
    init_pos = probe.find("dcp_s2r_t6020_ext_init(dcp)")
    gate_pos = probe.find("dcp_s2r_gate_static_layout(dcp)")
    if not 0 <= init_pos < gate_pos < pm_pos:
        print("FAIL line 1: gate static layouts after index selection and before PM registration",
              file=sys.stderr)
        sys.exit(1)
    assert phy_pos >= 0 and routes_pos >= 0, "probe missing fixed_phy or route setup"
    if pm_pos < 0 or pm_pos < phy_pos or pm_pos < routes_pos:
        print("FAIL line 1: dcp_s2r_pm_register() must run after fixed_phy and Type-C routes",
              file=sys.stderr)
        sys.exit(1)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--mutation", choices=sorted(MUTATIONS))
    args = parser.parse_args()

    source = (ROOT / DCP).read_text()
    header = (ROOT / DCP_HDR).read_text()
    if args.mutation:
        old, new = MUTATIONS[args.mutation]
        assert source.count(old) == 1, f"mutation {args.mutation!r} did not match once"
        source = source.replace(old, new, 1)

    check_probe_order(source)

    code = "\n".join([
        HARNESS,
        function(header, "dcp_has_external_output"),
        function(source, "dcp_s2r_sleep_tested"),
        function(source, "dcp_s2r_gate_static_layout"),
        function(source, "dcp_s2r_primary_external"),
        function(source, "dcp_s2r_capable"),
        function(source, "dcp_s2r_ext_capable"),
        TESTS,
    ])

    with tempfile.TemporaryDirectory() as directory:
        c_path = Path(directory) / "s2r_primary_ext.c"
        exe_path = c_path.with_suffix("")
        c_path.write_text(code)
        subprocess.run(
            ["clang", "-std=gnu11", "-Wall", "-Werror", "-Wno-unused-function",
             "-fsanitize=address,undefined", str(c_path), "-o", str(exe_path)],
            check=True,
        )
        result = subprocess.run([str(exe_path)])
        if result.returncode:
            sys.exit(1)

    print("PASS dcp_s2r_primary_ext: internal eDP kept on s2r; primary fixed-PHY/HDMI-A/Type-C "
          "routed to s2r_ext; secure-port guarded; PM notifier registered after route probe")


if __name__ == "__main__":
    main()
