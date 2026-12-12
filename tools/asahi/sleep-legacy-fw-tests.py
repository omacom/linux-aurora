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

# Both T8103 and T8112 record their GPU DT node for apple_sleep_undescribed().
assert "s->gpu_np = np;" in t8103
assert "s->gpu_np = np;" in t8112

actual = [function(sleep, "apple_sleep_undescribed")]
fixture = Path(__file__).with_suffix(".c").read_text()

with tempfile.TemporaryDirectory(prefix="sleep-legacy-fw-") as tmp:
    c, exe = Path(tmp) / "test.c", Path(tmp) / "test"
    c.write_text(fixture.replace("/* ACTUAL_FUNCTIONS */", "\n".join(actual)))
    subprocess.run(
        ["cc", "-std=gnu11", "-Wall", "-Werror", str(c), "-o", str(exe)],
        check=True,
    )
    subprocess.run([str(exe)], check=True)
