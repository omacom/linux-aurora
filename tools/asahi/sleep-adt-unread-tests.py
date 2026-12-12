#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Build and run the sleep driver's ADT power-word read on boards whose ADT can't give the lists.

A missing, unmappable or malformed ADT, or one that marks no word for a list, keeps the
driver bound and refuses deep sleep only: s2idle stays offered and becomes what "mem" means.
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

MUTATIONS = {
    # The old behaviour: an ADT that can't be read fails the whole probe.
    "unread-fails-probe": ("adt", "s->ps_unread = true;", "return ret;"),
    # Deep sleep is still offered without the lists.
    "deep-still-offered": ("apple_sleep_valid", "apple_sleep->ps_unread", "false"),
    # Nothing says why deep sleep went away.
    "unread-silent": ("adt", "dev_warn(s->dev,", "dev_info(s->dev,"),
    # A list the ADT marks no word for is taken as an empty list.
    "empty-list-kept": ("adt", "ret = -ENODATA;", "continue;"),
}

parser = argparse.ArgumentParser()
parser.add_argument("--mutation", choices=sorted(MUTATIONS))
args = parser.parse_args()

resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
root = Path(__file__).resolve().parents[2]
apple = root / "drivers/soc/apple"
sleep = (apple / "sleep.c").read_text()
core = (root / "kernel/power/suspend.c").read_text()
internal = (apple / "adt-sysfs-internal.h").read_text()

include = '#include "adt-sysfs-internal.h"\n'
adt = (apple / "sleep-adt.h").read_text()
assert adt.count(include) == 1
pieces = {
    "sleep_ps_find": function(sleep, "sleep_ps_find"),
    "adt": adt.replace(include, ""),
    "apple_sleep_alloc_books": function(sleep, "apple_sleep_alloc_books"),
    "apple_sleep_valid": function(sleep, "apple_sleep_valid"),
    "valid_state": function(core, "valid_state"),
    "suspend_set_ops": function(core, "suspend_set_ops"),
}

if args.mutation:
    name, old, new = MUTATIONS[args.mutation]
    assert pieces[name].count(old) == 1, args.mutation
    pieces[name] = pieces[name].replace(old, new)

# The probe goes on whenever the books step does.
assert re.search(
    r"ret = apple_sleep_alloc_books\(s\);\s*if \(ret\)\s*return ret;",
    function(sleep, "apple_sleep_probe"),
)
# Both of the driver's tables ask apple_sleep_valid(), and the PM core refuses a state it
# says isn't valid, except s2idle, which it never asks about.
for table in ("apple_sleep_ops", "apple_sleep_early_ops"):
    body = re.search(
        r"^static const struct platform_suspend_ops " + table + r" = \{(.*?)^\};",
        sleep,
        re.M | re.S,
    )
    assert body and ".valid = apple_sleep_valid," in body[1], table
assert re.search(
    r"if \(state == PM_SUSPEND_TO_IDLE\) \{.*?\} else if \(!valid_state\(state\)\) \{\s*"
    r"return -EINVAL;",
    function(core, "enter_state"),
    re.S,
)
# s2idle reads no list: its ops, and whether the probe installs them, don't depend on them.
for name in (
    "apple_sleep_s2idle_prepare_late",
    "apple_sleep_s2idle_restore_early",
    "apple_sleep_s2idle_end",
):
    assert not re.search(r"ps_unread|ps_all|ps_aon_all|ps_commit", function(sleep, name)), name
install = re.search(
    r"if \(([^;]*?)\)\s*s2idle_set_ops\(&apple_sleep_s2idle_ops\);",
    function(sleep, "apple_sleep_probe"),
)
assert install and "ps_" not in install[1].replace("s2idle_ps_", "")

constants = "".join(re.findall(r"(?m)^#define APPLE_ADT_\w+\s.*\n", internal))
assert "APPLE_ADT_PROP_SIZE_MASK" in constants
fixture = Path(__file__).with_suffix(".c").read_text()
fixture = fixture.replace("/* ADT_CONSTANTS */", constants)
fixture = fixture.replace("/* ACTUAL_FUNCTIONS */", "\n".join(pieces.values()))
with tempfile.TemporaryDirectory(prefix="sleep-adt-unread-") as tmp:
    c, exe = Path(tmp) / "test.c", Path(tmp) / "test"
    c.write_text(fixture)
    subprocess.run(
        ["cc", "-std=gnu11", "-O1", "-g", "-Wall", "-Werror", "-fsanitize=address,undefined",
         "-fno-sanitize-recover=all", str(c), "-o", str(exe)],
        check=True,
    )
    # A failed check prints its line; the exit status says it failed.
    sys.exit(1 if subprocess.run([str(exe)]).returncode else 0)
