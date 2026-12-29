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
J813 = "arch/arm64/boot/dts/apple/t8142-j813.dts"
J815 = "arch/arm64/boot/dts/apple/t8142-j815.dts"
J314C = "arch/arm64/boot/dts/apple/t6001-j314c.dts"
J316C = "arch/arm64/boot/dts/apple/t6001-j316c.dts"
SN_BINDING = "Documentation/devicetree/bindings/usb/apple,sn201202x.yaml"
# The SN201202x variant's ops up to its ready hook (the CD321x variant has the same hook).
SN_READY = ("\t.tps_struct_size = sizeof(struct sn201202x),\n\t.apple_pd_contract = true,\n"
            "\t.remove = cd321x_remove,\n"
            "\t.register_port = cd321x_register_port,\n\t.unregister_port = cd321x_unregister_port,\n"
            "\t.ready = cd321x_ready,\n")
PROPERTY = "apple,charger-lost-in-deep-sleep"
# The 27.2 trees' last include, and the block that would take the property out again.
FW27_LAST = '#include "t8112-ane-fw27.dtsi"\n'
FW27_DROP = "\n&hpm5 {\n\t/delete-property/ " + PROPERTY + ";\n};\n"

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
    # J415 on 27.2 drops the veto it takes from the 13.5 tree.
    "fw27-dropped": (J415_FW27, FW27_LAST, FW27_LAST + FW27_DROP),
    # J413's MagSafe port, the same controller and wiring as J415's, doesn't carry the property.
    "j413-dt-missing": (J413, "\t\t" + PROPERTY + ";\n", ""),
    # J413 on 27.2 drops it.
    "j413-fw27-dropped": (J413_FW27, FW27_LAST, FW27_LAST + FW27_DROP),
    # The M5 Airs' MagSafe port (an SN201202x, hpm5) doesn't carry the property.
    "j815-dt-missing": (J815, "\t" + PROPERTY + ";\n", ""),
    "j813-dt-missing": (J813, "\t" + PROPERTY + ";\n", ""),
    # The 14-inch M1 Max's MagSafe port (a CD321x, hpm5) doesn't carry the property.
    "j314c-dt-missing": (J314C, "\t" + PROPERTY + ";\n", ""),
    # The 16-inch M1 Max's MagSafe port (the same CD321x, hpm5) doesn't carry the property.
    "j316c-dt-missing": (J316C, "\t" + PROPERTY + ";\n", ""),
    # The SN201202x binding doesn't allow it, so those trees fail the schema check.
    "sn-binding-missing": (SN_BINDING, "  " + PROPERTY + ":\n", "  apple,charger-lost-in-deep-sleep-x:\n"),
    # The SN201202x probe no longer reaches cd321x_ready(), which registers the veto.
    "sn-ready-dropped": (APPLE, SN_READY, SN_READY.replace("\t.ready = cd321x_ready,\n", "")),
}

parser = argparse.ArgumentParser()
parser.add_argument("--mutation", choices=sorted(MUTATIONS))
args = parser.parse_args()

resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
root = Path(__file__).resolve().parents[2]
files = {name: (root / name).read_text()
         for name in (APPLE, J415, J415_FW27, J413, J413_FW27, J813, J815, J314C, J316C,
                      SN_BINDING)}
if args.mutation:
    path, old, new = MUTATIONS[args.mutation]
    assert files[path].count(old) == 1, args.mutation
    files[path] = files[path].replace(old, new)
apple, j415, j415_fw27 = files[APPLE], files[J415], files[J415_FW27]
j413, j413_fw27 = files[J413], files[J413_FW27]
j813, j815, sn_binding = files[J813], files[J815], files[SN_BINDING]
j314c, j316c = files[J314C], files[J316C]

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
# On 27.2 too: that tree includes the 13.5 one and keeps the property (the M5 Airs drop the
# charger on 27.2).
check('#include "t8112-j415.dts"' in j415_fw27 and "/delete-property/ " + PROPERTY not in j415_fw27,
      "J415 on 27.2 doesn't keep " + PROPERTY)
# J413 the same: its MagSafe port carries it on 13.5, and the 27.2 tree keeps it.
hpm5_j413 = re.search(r"hpm5: usb-pd@3a \{(.*?)\n\t\};", j413, re.S)
check(hpm5_j413 and re.search(r"^\s*" + re.escape(PROPERTY) + ";", hpm5_j413[1], re.M),
      "J413's MagSafe port lacks " + PROPERTY)
check('#include "t8112-j413.dts"' in j413_fw27 and "/delete-property/ " + PROPERTY not in j413_fw27,
      "J413 on 27.2 doesn't keep " + PROPERTY)
# The M5 Airs: their MagSafe port is an SN201202x on SPMI (hpm5), whose probe ends in the same
# cd321x_ready(). There is one tree, 27.2, and it carries the property.
sn_data = re.search(r"^static const struct tipd_data tipd_sn201202x_data = \{(.*?)^\};", apple, re.S | re.M)
check(sn_data and re.search(r"^\t\.ready = cd321x_ready,$", sn_data[1], re.M),
      "the SN201202x variant doesn't end its probe in cd321x_ready()")
check(re.search(r"^  " + re.escape(PROPERTY) + r":\n    type: boolean$", sn_binding, re.M),
      "the SN201202x binding doesn't allow " + PROPERTY)
for name, tree in (("J813", j813), ("J815", j815)):
    hpm5_m5 = re.search(r"^&hpm5 \{(.*?)^\};", tree, re.S | re.M)
    check(hpm5_m5 and re.search(r"^\s*" + re.escape(PROPERTY) + ";", hpm5_m5[1], re.M),
          name + "'s MagSafe port lacks " + PROPERTY)
# J314c and J316c: their MagSafe port is a CD321x on i2c (hpm5), set up in t600x-j314-j316.dtsi;
# each board's own tree adds the property.
for name, tree in (("J314c", j314c), ("J316c", j316c)):
    hpm5_m1 = re.search(r"^&hpm5 \{(.*?)^\};", tree, re.S | re.M)
    check(hpm5_m1 and re.search(r"^\s*" + re.escape(PROPERTY) + ";", hpm5_m1[1], re.M),
          name + "'s MagSafe port lacks " + PROPERTY)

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
