#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Build and run, from the driver's own code, the deep sleep veto for a charger a deep sleep loses.

A port with apple,charger-lost-in-deep-sleep vetoes a deep sleep while a charger supplies the Mac
through it (a partner, the Mac the sink), and only then. Without the property nothing registers.
"""
from pathlib import Path
import argparse
import re
import resource
import subprocess
import sys
import tempfile

# python3 -I, as run-host-tests.py runs it, leaves this directory off sys.path.
sys.path.insert(0, str(Path(__file__).resolve().parent))
from sleep_test_utils import function  # noqa: E402

APPLE = "drivers/usb/typec/tipd/core.c"
J415 = "arch/arm64/boot/dts/apple/t8112-j415.dts"
J415_FW27 = "arch/arm64/boot/dts/apple/t8112-j415-fw27.dts"
J413 = "arch/arm64/boot/dts/apple/t8112-j413.dts"
J413_FW27 = "arch/arm64/boot/dts/apple/t8112-j413-fw27.dts"
J314C = "arch/arm64/boot/dts/apple/t6001-j314c.dts"
PROPERTY = "apple,charger-lost-in-deep-sleep"

BOTH = "TPS_POWER_STATUS_CONNECTION(pwr_status) &&\n\t       TPS_POWER_STATUS_SOURCESINK(pwr_status)"
ANSWER = "sleeping lightly\\n\");\n\treturn "

MUTATIONS = {
    # A partner the Mac powers counts as a charger.
    "role-ignored": (APPLE, BOTH, "TPS_POWER_STATUS_CONNECTION(pwr_status)"),
    # A sink bit on an empty port counts as a charger.
    "connection-ignored": (APPLE, BOTH, "TPS_POWER_STATUS_SOURCESINK(pwr_status)"),
    # The veto never answers.
    "never-vetoes": (APPLE, ANSWER + "true;", ANSWER + "false;"),
    # The driver data is read before the probe set it.
    "drvdata-unchecked": (APPLE, "if (!tps || !tipd_charger_attached(", "if (!tipd_charger_attached("),
    # Every port registers, with or without the property.
    "property-ignored": (APPLE, 'if (!device_property_read_bool(tps->dev, "' + PROPERTY + '"))',
                         "if (false)"),
    # The probe never registers it.
    "not-registered": (APPLE, "ret = cd321x_charger_veto_init(tps);", "ret = 0;"),
    # J415's MagSafe port doesn't carry the property.
    "dt-missing": (J415, "\t\t" + PROPERTY + ";\n", ""),
    # J415 on 27.2 keeps the veto it has no evidence for.
    "fw27-kept": (J415_FW27, "\t/delete-property/ " + PROPERTY + ";\n", ""),
    # J413's MagSafe port, the same controller and wiring as J415's, doesn't carry the property.
    "j413-dt-missing": (J413, "\t\t" + PROPERTY + ";\n", ""),
    # J413 on 27.2 keeps the veto.
    "j413-fw27-kept": (J413_FW27, "\t/delete-property/ " + PROPERTY + ";\n", ""),
    # The 14-inch M1 Max's MagSafe port (a CD321x, hpm5) doesn't carry the property.
    "j314c-dt-missing": (J314C, "\t" + PROPERTY + ";\n", ""),
}

parser = argparse.ArgumentParser()
parser.add_argument("--mutation", choices=sorted(MUTATIONS))
args = parser.parse_args()

resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
root = Path(__file__).resolve().parents[2]
files = {name: (root / name).read_text() for name in (APPLE, J415, J415_FW27, J413, J413_FW27, J314C)}
if args.mutation:
    path, old, new = MUTATIONS[args.mutation]
    assert files[path].count(old) == 1, args.mutation
    files[path] = files[path].replace(old, new)
apple, j415, j415_fw27 = files[APPLE], files[J415], files[J415_FW27]
j413, j413_fw27 = files[J413], files[J413_FW27]
j314c = files[J314C]

failed = False


def check(ok, what):
    global failed
    if not ok:
        # The runner counts a mutation as caught by "Assertion" or "FAIL line N" in the output.
        print("Assertion failed: " + what)
        failed = True


# The probe's last step registers it; J415's MagSafe port (hpm5) carries the property.
check("ret = cd321x_charger_veto_init(tps);" in function(apple, "cd321x_ready"),
      "cd321x_ready() doesn't register the charger veto")
hpm5 = re.search(r"hpm5: usb-pd@3a \{(.*?)\n\t\};", j415, re.S)
check(hpm5 and re.search(r"^\s*" + re.escape(PROPERTY) + ";", hpm5[1], re.M),
      "J415's MagSafe port lacks " + PROPERTY)
# Not on 27.2, which includes the 13.5 tree: the drop was seen on 13.5.0 only.
hpm5_fw27 = re.search(r"^&hpm5 \{(.*?)^\};", j415_fw27, re.S | re.M)
check(hpm5_fw27 and re.search(r"^\s*/delete-property/ " + re.escape(PROPERTY) + ";", hpm5_fw27[1], re.M),
      "J415 on 27.2 doesn't drop " + PROPERTY)
# J413 the same: its MagSafe port carries it on 13.5, and the 27.2 tree drops it.
hpm5_j413 = re.search(r"hpm5: usb-pd@3a \{(.*?)\n\t\};", j413, re.S)
check(hpm5_j413 and re.search(r"^\s*" + re.escape(PROPERTY) + ";", hpm5_j413[1], re.M),
      "J413's MagSafe port lacks " + PROPERTY)
hpm5_j413_fw27 = re.search(r"^&hpm5 \{(.*?)^\};", j413_fw27, re.S | re.M)
check(hpm5_j413_fw27 and re.search(r"^\s*/delete-property/ " + re.escape(PROPERTY) + ";",
                                   hpm5_j413_fw27[1], re.M),
      "J413 on 27.2 doesn't drop " + PROPERTY)
# J314c: its MagSafe port is a CD321x on i2c (hpm5), set up in t600x-j314-j316.dtsi; the board's
# own tree adds the property.
hpm5_j314c = re.search(r"^&hpm5 \{(.*?)^\};", j314c, re.S | re.M)
check(hpm5_j314c and re.search(r"^\s*" + re.escape(PROPERTY) + ";", hpm5_j314c[1], re.M),
      "J314c's MagSafe port lacks " + PROPERTY)

actual = "".join(function(apple, name) for name in (
    "tipd_charger_attached", "cd321x_deep_sleep_loses_charger", "cd321x_deep_veto_register",
    "cd321x_charger_veto_init"))

fixture = r'''
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint16_t u16;
#define BIT(n) (1u << (n))
#define TPS_POWER_STATUS_CONNECTION(x) (!!((x) & BIT(0)))
#define TPS_POWER_STATUS_SOURCESINK(x) (!!((x) & BIT(1)))
#define VISIBLE_IF_KUNIT static
#define READ_ONCE(x) (x)
#define KUNIT_STATIC_STUB_REDIRECT(...) do { } while (0)
#define dev_info(dev, ...) (infos++)
struct device { void *drvdata; bool property; };
struct tps6598x { struct device *dev; u16 pwr_status; };
static int infos, registered;
static struct device *registered_dev;
static bool (*registered_veto)(struct device *);
static void *dev_get_drvdata(struct device *dev) { return dev->drvdata; }
static __attribute__((unused)) bool device_property_read_bool(struct device *dev, const char *name)
{
	return !strcmp(name, "apple,charger-lost-in-deep-sleep") && dev->property;
}
static int devm_apple_sleep_deep_veto(struct device *dev, bool (*vetoes)(struct device *))
{
	registered++;
	registered_dev = dev;
	registered_veto = vetoes;
	return 0;
}
/* ACTUAL_FUNCTIONS */
#define CHECK(x) do { \
	if (!(x)) { printf("FAIL line %d: %s\n", __LINE__, #x); return 1; } \
} while (0)
int main(void)
{
	struct device plain = {}, port = { .property = true };
	struct tps6598x tps = { .dev = &port };

	/* A charger: a partner and the Mac the sink. */
	CHECK(tipd_charger_attached(BIT(0) | BIT(1)));
	CHECK(!tipd_charger_attached(BIT(0)));
	CHECK(!tipd_charger_attached(BIT(1)));
	CHECK(!tipd_charger_attached(0));

	/* Before the probe sets the driver data: no veto, no crash. */
	CHECK(!cd321x_deep_sleep_loses_charger(&port));
	port.drvdata = &tps;
	tps.pwr_status = BIT(0) | BIT(1);
	CHECK(cd321x_deep_sleep_loses_charger(&port) && infos == 1);
	tps.pwr_status = BIT(0);
	CHECK(!cd321x_deep_sleep_loses_charger(&port) && infos == 1);
	tps.pwr_status = 0;
	CHECK(!cd321x_deep_sleep_loses_charger(&port));

	/* Only a port with the property registers, with this veto. */
	tps.dev = &plain;
	CHECK(cd321x_charger_veto_init(&tps) == 0 && registered == 0);
	tps.dev = &port;
	CHECK(cd321x_charger_veto_init(&tps) == 0 && registered == 1);
	CHECK(registered_dev == &port && registered_veto == cd321x_deep_sleep_loses_charger);
	return 0;
}
'''

with tempfile.TemporaryDirectory(prefix="tipd-charger-veto-") as tmp:
    c, exe = Path(tmp) / "test.c", Path(tmp) / "test"
    c.write_text(fixture.replace("/* ACTUAL_FUNCTIONS */", actual))
    subprocess.run(["cc", "-std=gnu11", "-Wall", "-Werror", str(c), "-o", str(exe)], check=True)
    # A failed check prints its line; the exit status says it failed. A crash (the driver data
    # read before it is set) is a failure too.
    rc = subprocess.run([str(exe)]).returncode
    if rc < 0:
        print(f"Assertion failed: the test died of signal {-rc}")
    if rc:
        failed = True
sys.exit(1 if failed else 0)
