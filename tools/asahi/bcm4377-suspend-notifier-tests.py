#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Verify bcm4377_probe() disables the core PM suspend notifier before registration."""

import argparse
from pathlib import Path
import re
import subprocess
import tempfile

PREFIX = r'''
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

enum {
	HCI_QUIRK_BROKEN_MWS_TRANSPORT_CONFIG,
	HCI_QUIRK_BROKEN_EXT_SCAN,
	HCI_QUIRK_BROKEN_LE_CODED,
	HCI_QUIRK_FIXUP_LE_EXT_ADV_REPORT_PHY,
	HCI_QUIRK_NO_SUSPEND_NOTIFIER,
};

struct notifier_block {
	int (*notifier_call)(struct notifier_block *nb, unsigned long action, void *data);
};

struct hci_dev {
	unsigned long quirks;
	struct notifier_block suspend_notifier;
};

struct bcm4377_hw {
	bool broken_mws_transport_config;
	bool broken_ext_scan;
	bool broken_le_coded;
	bool broken_le_ext_adv_report_phy;
};

struct bcm4377_data {
	const struct bcm4377_hw *hw;
};

static unsigned int pm_notifier_registrations;

static void hci_set_quirk(struct hci_dev *hdev, unsigned long bit)
{
	hdev->quirks |= 1UL << bit;
}

static bool hci_test_quirk(struct hci_dev *hdev, unsigned long bit)
{
	return !!(hdev->quirks & (1UL << bit));
}

static int hci_suspend_notifier(struct notifier_block *nb, unsigned long action, void *data)
{
	(void)nb;
	(void)action;
	(void)data;
	return 0;
}

static int register_pm_notifier(struct notifier_block *nb)
{
	assert(nb && nb->notifier_call == hci_suspend_notifier);
	pm_notifier_registrations++;
	return 0;
}
'''

SUFFIX = r'''
int main(void)
{
	static const struct bcm4377_hw variants[] = {
		{ false, false, false, false },
		{ true, true, true, true },
	};

	for (size_t i = 0; i < sizeof(variants) / sizeof(variants[0]); i++) {
		struct bcm4377_data data = { .hw = &variants[i] };
		struct bcm4377_data *bcm4377 = &data;
		struct hci_dev dev = {};
		struct hci_dev *hdev = &dev;

		pm_notifier_registrations = 0;
		/* QUIRKS */
		assert(hci_register_suspend_notifier(hdev) == 0);
		assert(pm_notifier_registrations == 0);
		assert(hdev->suspend_notifier.notifier_call == NULL);
	}
	puts("PASS: bcm4377 disables hci_suspend_notifier before hci_register_dev");
	return 0;
}
'''


def extract_fn(source, name):
    match = re.search(
        r"^(?:static )?int " + name + r"\([^;]*?\)\n\{", source, re.M | re.S
    )
    assert match, name
    pos = source.index("{", match.start()) + 1
    depth = 1
    while depth:
        depth += (source[pos] == "{") - (source[pos] == "}")
        pos += 1
    return source[match.start():pos] + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mutation", choices=["drop-quirk"])
    args = parser.parse_args()

    root = Path(__file__).resolve().parents[2]
    driver = (root / "drivers/bluetooth/hci_bcm4377.c").read_text()
    hci_core = (root / "net/bluetooth/hci_core.c").read_text()

    probe_match = re.search(
        r"(\tif \(bcm4377->hw->broken_mws_transport_config\).*?)\n\thci_set_brcm_capable\(hdev\);.*?\n\tret = hci_register_dev\(hdev\);",
        driver,
        re.M | re.S,
    )
    assert probe_match, "could not locate quirk block before hci_register_dev()"
    quirks = probe_match.group(1)

    if args.mutation == "drop-quirk":
        target = "\thci_set_quirk(hdev, HCI_QUIRK_NO_SUSPEND_NOTIFIER);\n"
        assert target in quirks, "HCI_QUIRK_NO_SUSPEND_NOTIFIER not set in probe"
        quirks = quirks.replace(target, "", 1)

    register_fn = extract_fn(hci_core, "hci_register_suspend_notifier")
    code = PREFIX + register_fn + SUFFIX.replace("/* QUIRKS */", quirks)

    with tempfile.TemporaryDirectory() as tmp:
        src = Path(tmp) / "test.c"
        exe = Path(tmp) / "test"
        src.write_text(code)
        subprocess.run(
            ["cc", "-std=gnu11", "-Wall", "-Wextra", "-Werror", str(src), "-o", str(exe)],
            check=True,
        )
        raise SystemExit(subprocess.run([str(exe)]).returncode)


if __name__ == "__main__":
    main()
