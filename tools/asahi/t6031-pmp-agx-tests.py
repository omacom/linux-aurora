#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Host controls for the M3 Max (T6031/T6034) AGX request of the PMP report.

apple_pmp_report_t6031_gfx(), apple_pmp_report_set_state(), the T6031 and T6034
offsets and the soc-device lookup and validator are extracted from the source and
compiled against host models of OF, the report list, locks and the PTD registers.
Each mutant changes one guard of the production text and must fail.
"""
import argparse
import hashlib
import json
import os
import re
import resource
import shlex
import signal
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
REPORT = "drivers/pmdomain/apple/pmp-report.c"
VALIDATION = "drivers/pmdomain/apple/pmp-report-validation.h"
FIXTURE = "tools/asahi/t6031-pmp-agx-tests.c"


def function(source, signature):
    pos = 0
    while True:
        start = source.index(signature, pos)
        brace = source.index("{", start)
        semi = source.find(";", start, brace)
        if semi == -1:
            break
        pos = semi + 1
    end = brace + 1
    depth = 1
    while depth:
        depth += (source[end] == "{") - (source[end] == "}")
        end += 1
    return source[start:end] + "\n"


def block(source, pattern):
    match = re.search(pattern, source, re.S)
    assert match, pattern
    return match.group() + "\n"


def no_core():
    resource.setrlimit(resource.RLIMIT_CORE, (0, 0))


def run(out, name, code, types, compiler):
    dest = out / name
    dest.mkdir()
    (dest / "t6031-pmp-production.h").write_text(code)
    (dest / "t6031-pmp-production-types.h").write_text(types)
    binary = dest / "test"
    command = compiler + ["-std=gnu11", "-g", "-O1", "-Wall", "-Wextra", "-Werror",
                          "-Wno-unused-function", "-fsanitize=address,undefined",
                          "-fno-sanitize-recover=undefined", "-fno-omit-frame-pointer",
                          "-I", str(dest), str(ROOT / FIXTURE), "-o", str(binary)]
    built = subprocess.run(command, capture_output=True, text=True)
    (dest / "build.log").write_text(built.stdout + built.stderr)
    ran = None
    if built.returncode == 0:
        ran = subprocess.run([str(binary)], capture_output=True, text=True, preexec_fn=no_core)
        (dest / "run.log").write_text(ran.stdout + ran.stderr)
    return {"name": name, "build_rc": built.returncode,
            "run_rc": ran.returncode if ran else None,
            "sanitizer": bool(ran and ("AddressSanitizer" in ran.stderr or
                                       "runtime error:" in ran.stderr)),
            "stdout": ran.stdout if ran else built.stderr[-2000:]}


MUTATIONS = [
    ("skip-clear-then-set",
     "ret = apple_pmp_report_t6031_step(found, bit, false);\n\t\tif (!ret && enable)",
     "ret = 0;\n\t\tif (enable)"),
    ("duplicate-report", "\t\tif (found)\n\t\t\tgoto out;", "\t\tif (false)\n\t\t\tgoto out;"),
    ("offsets-scope", "if (rep->offsets != &apple_pmp_offsets_t6031 &&\n\t\t    rep->offsets != &apple_pmp_offsets_t6034)",
     "if (false)"),
    ("offsets-no-t6034", " &&\n\t\t    rep->offsets != &apple_pmp_offsets_t6034)", ")"),
    ("supplier-compat", 'pmp && (of_device_is_compatible(pmp, "apple,t6031-pmp-v2") ||\n'
     '\t\t    of_device_is_compatible(pmp, "apple,t6034-pmp-v2"))', "pmp"),
    ("supplier-no-t6034", ' ||\n\t\t    of_device_is_compatible(pmp, "apple,t6034-pmp-v2"))', ")"),
    ("agx-by-index", 'bit = apple_pmp_record_of_name(table, len, "AGX\\0\\0\\0\\0\\0");', "bit = 13;"),
    ("record-id-unchecked", "\tif (bit < 0 || bit > 63 ||\n\t    !apple_pmp_devices_valid(table, len, BIT_ULL(bit), BIT_ULL(bit), true)) {",
     "\tif (bit < 0 || bit > 63) {"),
    ("ack-required", "BIT_ULL(bit), BIT_ULL(bit), true)", "BIT_ULL(bit), 0, true)"),
    ("ready-required", "\t\t   status != PMP_REPORT_READY) {", "\t\t   false) {"),
    ("no-rollback", "if (ret && enable)\n", "if (false)\n"),
    ("crash-admitted", "!READ_ONCE(rep->crashed) && ", ""),
    ("deferral-admitted", "!READ_ONCE(rep->defer) && ", ""),
    ("sram-unguarded", " && apple_sleep_pmp_sram_ok()", ""),
    ("read-unguarded", "\tif (!apple_pmp_report_t6031_live(rep))\n\t\treturn -EAGAIN;\n\t*val", "\t*val"),
    ("step-unguarded",
     "\tif (!apple_pmp_report_t6031_live(rep))\n\t\treturn -EAGAIN;\n\tret = apple_pmp_report_set_state",
     "\tret = apple_pmp_report_set_state"),
    ("rollback-unguarded", "apple_pmp_report_t6031_live(rep) ?\n\t      apple_pmp_report_set_state(rep, bit, false, false) : -EAGAIN;",
     "apple_pmp_report_set_state(rep, bit, false, false);"),
    ("rollback-unreported", "\tif (err)\n\t\tdev_warn(", "\tif (err)\n\t\tdev_info("),
    ("unconfirmed-step", "\tif (status != PMP_REPORT_READY || !!(ack & BIT_ULL(bit)) != enable ||\n"
     "\t    !!(req & BIT_ULL(bit)) != enable)\n\t\treturn -EIO;\n", ""),
    ("unlatched-step", " != enable ||\n\t    !!(req & BIT_ULL(bit)) != enable)", " != enable)"),
    ("rollback-trusted", "(req | ack) & BIT_ULL(bit))", "(req | ack) & 0)"),
    ("node-reference", "\tof_node_put(pmp);\nout:", "out:"),
]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True, type=Path,
                        help="new directory for generated sources, logs and receipt")
    parser.add_argument("--mutations", action="store_true")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    report = (ROOT / REPORT).read_text()
    validation = (ROOT / VALIDATION).read_text()
    types = block(report, r"struct apple_pmp_report_offsets \{.*?\n\};")
    gfx = "".join(function(report, f) for f in (
        "static bool apple_pmp_report_t6031_live(",
        "static int apple_pmp_report_t6031_read(",
        "static int apple_pmp_report_t6031_step(",
        "static void apple_pmp_report_t6031_rollback(",
        "int apple_pmp_report_t6031_gfx("))
    code = "".join([
        block(validation, r"#define PMP_SOC_DEVICE_SIZE[^\n]*\n#define PMP_SOC_DEVICE_ACK[^\n]*"
                          r"\n#define PMP_SOC_DEVICE_NAME[^\n]*"),
        function(validation, "static inline bool apple_pmp_devices_valid("),
        function(validation, "static inline int apple_pmp_record_of_name("),
        block(report, r"static const struct apple_pmp_report_offsets apple_pmp_offsets_t6031 = \{.*?\n\};"),
        block(report, r"static const struct apple_pmp_report_offsets apple_pmp_offsets_t6034 = \{.*?\n\};"),
        function(report, "static bool apple_pmp_report_fw_valid("),
        function(report, "static bool apple_pmp_report_running("),
        block(report, r"struct apple_pmp_entry_snap \{.*?\n\};"),
        function(report, "static int apple_pmp_report_set_state_snap("),
        function(report, "static int apple_pmp_report_set_state("),
        "@GFX@",
    ])
    compiler = shlex.split(os.environ.get("CC", "cc"))
    version = subprocess.check_output(compiler + ["--version"], text=True).splitlines()[0]
    variants = [("control-before", gfx)]
    if args.mutations:
        for name, old, new in MUTATIONS:
            assert gfx.count(old) == 1, (name, gfx.count(old))
            variants.append((name, gfx.replace(old, new)))
        variants.append(("control-after", gfx))
    results = [run(args.output, name, code.replace("@GFX@", text), types, compiler)
               for name, text in variants]
    passed = True
    for item in results:
        control = item["name"].startswith("control-")
        ok = item["run_rc"] == 0 and not item["sanitizer"]
        killed = item["run_rc"] in (-signal.SIGABRT, 1) or item["sanitizer"]
        item["verdict"] = ("PASS" if ok else "INVALID") if control else (
            "NOBUILD" if item["build_rc"] else "KILLED" if killed else "SURVIVED")
        passed &= item["verdict"] == ("PASS" if control else "KILLED")
    receipt = {"passed": passed, "compiler": version,
               "production_sha256": hashlib.sha256(code.replace("@GFX@", gfx).encode()).hexdigest(),
               "fixture_sha256": hashlib.sha256((ROOT / FIXTURE).read_bytes()).hexdigest(),
               "results": results}
    (args.output / "receipt.json").write_text(json.dumps(receipt, indent=2) + "\n")
    print(json.dumps({"passed": passed, "variants": [{"name": x["name"], "verdict": x["verdict"]}
                                                       for x in results]}))
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
