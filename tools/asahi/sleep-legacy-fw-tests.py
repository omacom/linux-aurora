#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Build and run the legacy GPU/DCP firmware check in apple_sleep_undescribed()."""
from pathlib import Path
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
t8103 = (root / "drivers/soc/apple/sleep-t8103.h").read_text()
t8112 = (root / "drivers/soc/apple/sleep-t8112.h").read_text()

# T8103 and T8112 both support legacy GPU and 13.5.0 DCP S2R (gated on
# apple,display-power); stubs older than 13.5.0 stay demoted to s2idle.
assert "s->gpu_np = np;" not in t8103
assert ".display_power_dt = true," in t8103
assert ".display_legacy_no_wake = true," in t8103
assert ".display_13_5_wake = true," in t8103
assert ".display_13_5_ext_untested = true," not in t8103
assert "s->gpu_np = np;" not in t8112
assert ".display_power_dt = true," in t8112
assert ".display_legacy_no_wake = true," in t8112
assert ".display_13_5_wake = true," in t8112
assert ".display_13_5_ext_untested = true," in t8112

actual = [
    function(sleep, "sleep_dcp_is_13_5"),
    function(sleep, "apple_sleep_undescribed"),
]
fixture = Path(__file__).with_suffix(".c").read_text()

with tempfile.TemporaryDirectory(prefix="sleep-legacy-fw-") as tmp:
    c, exe = Path(tmp) / "test.c", Path(tmp) / "test"
    c.write_text(fixture.replace("/* ACTUAL_FUNCTIONS */", "\n".join(actual)))
    subprocess.run(
        ["cc", "-std=gnu11", "-Wall", "-Werror", str(c), "-o", str(exe)],
        check=True,
    )
    subprocess.run([str(exe)], check=True)
