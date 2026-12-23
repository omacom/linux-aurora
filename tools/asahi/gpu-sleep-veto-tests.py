#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""The GPU backends that can never take a deep sleep register a deep-sleep veto at probe."""
from pathlib import Path
import argparse
import re
import sys

MUTATIONS = {
    # The M3 backend no longer vetoes when its firmware profile can't take a deep sleep.
    "m3-no-veto": (
        "probe_t8122",
        "        if !backend.deep_sleep_supported() {\n            veto_deep_sleep(pdev);\n        }\n",
        "",
    ),
    # The M5 backend no longer vetoes.
    "m5-no-veto": ("probe_m5", "            veto_deep_sleep(pdev);\n", ""),
    # The G15 driver no longer vetoes, or vetoes only after its firmware has started.
    "g15-no-veto": ("probe_g15", "        veto_deep_sleep(pdev);\n", ""),
    # The veto asks nothing at sleep time: it counts only while a callback says so.
    "veto-with-callback": ("veto_deep_sleep", "None", "Some(always)"),
}


def rust_fn(src, name):
    """The body of fn `name`, up to the closing brace at its own indent."""
    m = re.search(r"^( *)(?:pub(?:\([a-z]+\))? )?fn " + name + r"\b.*?^\1\}\n", src, re.M | re.S)
    return m[0] if m else ""


def check(ok, what):
    if not ok:
        print(f"FAIL line {sys._getframe(1).f_lineno}: {what}")
        sys.exit(1)


parser = argparse.ArgumentParser()
parser.add_argument("--mutation", choices=sorted(MUTATIONS))
args = parser.parse_args()

root = Path(__file__).resolve().parents[2]
driver = (root / "drivers/gpu/drm/asahi/driver.rs").read_text()
fns = {name: rust_fn(driver, name) for name, _, _ in MUTATIONS.values()}
for name, body in fns.items():
    check(body, f"fn {name} not found in driver.rs")
if args.mutation:
    name, old, new = MUTATIONS[args.mutation]
    assert fns[name].count(old) == 1, args.mutation
    fns[name] = fns[name].replace(old, new)

# A veto with no callback: the sleep driver turns every deep sleep into s2idle while bound.
check(
    re.search(r"devm_apple_sleep_deep_veto\([^;]*,\s*None\)", fns["veto_deep_sleep"]),
    "veto_deep_sleep() doesn't register an unconditional veto",
)

# M3: only where .prepare would refuse, from the same check, once the firmware is up.
check(
    re.search(
        r"if !backend\.deep_sleep_supported\(\) \{\s*veto_deep_sleep\(pdev\);\s*\}",
        fns["probe_t8122"],
    ),
    "probe_t8122() doesn't veto when the backend can't take a deep sleep",
)

# M5: its backend has no deep-sleep support at all.
check(
    re.search(r"crate::m5::probe\(.*?\)\?;.*?veto_deep_sleep\(pdev\);", fns["probe_m5"], re.S),
    "probe_m5() doesn't veto after the backend probes",
)
# G15: no firmware restart, so no deep sleep; vetoed before the firmware starts, so a probe
# that fails after the start (and keeps the device bound) keeps the veto too.
check(
    re.search(r"sleep_pd_init\(pdev\.as_ref\(\)\)\?;.*?veto_deep_sleep\(pdev\);", fns["probe_g15"], re.S),
    "probe_g15() doesn't veto after its power domain is set up",
)
print("ok - GPU deep-sleep vetoes at probe")
