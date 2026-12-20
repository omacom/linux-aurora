#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Build and run the T8132 deep-sleep refusal, with the host's probe that lifts it."""
from pathlib import Path
import re
import resource
import subprocess
import sys
import tempfile

# python3 -I, as run-host-tests.py runs it, leaves this directory off sys.path.
sys.path.insert(0, str(Path(__file__).resolve().parent))
from sleep_test_utils import function  # noqa: E402

resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
root = Path(__file__).resolve().parents[2]
sleep = (root / "drivers/soc/apple/sleep.c").read_text()
pcie = (root / "drivers/pci/controller/pcie-apple.c").read_text()

actual = [
    function(sleep, name)
    for name in (
        "sleep_apcie_ports_orphaned",
        "apple_sleep_apcie_ports_owned",
        "sleep_enclave_missing_for",
        "sleep_enclave_missing",
        "apple_sleep_reset_wake_state",
        "apple_sleep_begin",
        "apple_sleep_end",
    )
] + [
    function(pcie, name)
    for name in ("apple_pcie_t8132_disown", "apple_pcie_t8132_sleep_probe")
]

# What the user, or the command line, chose stays chosen.
assert "mem_sleep" not in function(sleep, "apple_sleep_apcie_ports_owned")

# Only T8132's wake leaves the ports down for a host to find.
socs = re.findall(r"^static const struct apple_sleep_soc (\w+) = \{(.*?)^\};", sleep, re.M | re.S)
assert len(socs) > 1
assert [name for name, body in socs if ".apcie_ports_host = true," in body] == ["t8132_sleep_soc"]
for path in (root / "drivers/soc/apple").glob("*.h"):
    assert ".apcie_ports_host" not in path.read_text(), path.name

# A host with the managed radio contract has its own recovery, and its own refusal.
assert re.search(
    r'apcie_ports_unowned = !of_property_present\(np, "apple,managed-sids"\);',
    function(sleep, "apple_sleep_map_apcie"),
)

fixture = Path(__file__).with_suffix(".c").read_text()
with tempfile.TemporaryDirectory(prefix="t8132-refuse-") as tmp:
    c, exe = Path(tmp) / "test.c", Path(tmp) / "test"
    c.write_text(fixture.replace("/* ACTUAL_FUNCTIONS */", "\n".join(actual)))
    subprocess.run(
        ["cc", "-std=gnu11", "-Wall", "-Werror", str(c), "-o", str(exe)],
        check=True,
    )
    subprocess.run([str(exe)], check=True)
