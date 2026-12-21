#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Execute the actual report probe -> entry seed -> DCP -> PMP -> G15 graph.

The actual overlay supplies the report entries. OF storage, allocation, MMIO,
workqueue execution, DRAM parsing, sysfs registration and PMP hardware operations
are typed host boundaries. The DRAM parser itself has firmware-property KUnit
coverage; this suite checks its probe integration and the actual sysfs readers.
The production probe, descriptor validation, startup, waiter and supplier/command
bodies are extracted verbatim. This is not a firmware or hardware test.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import shlex
import subprocess
from importlib.machinery import SourceFileLoader
ROOT = Path(__file__).resolve().parents[2]
extract = SourceFileLoader('supplier_test', str(ROOT / 'tools/asahi/t6030-pmp-supplier-tests.py')).load_module()

def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--ref', help='read report source at a Git ref (negative control)')
    p.add_argument('--mutations', action='store_true')
    p.add_argument('--output', required=True, type=Path)
    args = p.parse_args(); args.output.mkdir(parents=True, exist_ok=False)
    def read_source(path):
        if args.ref:
            return subprocess.check_output(['git', '-C', str(ROOT), 'show', args.ref + ':' + path], text=True)
        return (ROOT / path).read_text()

    source = read_source(extract.REPORT)
    if '#include "pmp-floor.c"' in source:
        source = source + '\n' + read_source('drivers/pmdomain/apple/pmp-floor.c')
    overlay = (ROOT / 'drivers/soc/apple/t6030-pmp.dtso').read_text()
    entries = []
    gpu_requests = []
    # The engines' own requests (ANE0, ISP, AVE, AVD, the scaler, JPEG): soc-device records 5, 6, 0xa-0xd.
    engine_regs = {0x5, 0x6, 0xa, 0xb, 0xc, 0xd}
    engine_requests = []
    for node in re.findall(r'report@[0-9a-f]+\s*\{(.*?)\n\s*\};', overlay, re.S):
        reg = int(re.search(r'reg = <(0x[0-9a-f]+|[0-9]+)>', node)[1], 0)
        # The GPU's AGX request (reg 4) is made by the GPU driver through
        # apple_pmp_report_entry_request(), never by the PMP start: keep it out
        # of the startup graph, and require it to stay out of the seed.
        if 'label = "pmp-agx";' in node:
            gpu_requests.append(node)
            assert reg == 4
            assert not any(p in node for p in ('apple,always-on;', 'apple,no-ack;',
                                               'apple,defer-startup-ack;', 'apple,irq-safe;'))
            continue
        # The engines request their soc-device through genpd while their drivers run them, never through
        # the PMP start: keep them out of the startup graph as well, and require that none can seed a
        # request or hold the start. Only ANE0's record has the ACK flag.
        if reg in engine_regs:
            engine_requests.append(reg)
            assert not any(p in node for p in ('apple,always-on;', 'apple,defer-startup-ack;', 'apple,irq-safe;'))
            assert ('apple,no-ack;' in node) == (reg != 0x5)
            continue
        entries.append((reg, 'apple,always-on;' in node, 'apple,no-ack;' in node, 'apple,defer-startup-ack;' in node,
                        'apple,irq-safe;' in node))
    assert len(entries) == 4
    assert len(gpu_requests) == 1
    assert sorted(engine_requests) == sorted(engine_regs)
    entry_data = ',\n'.join('{%d, %d, %d, %d, %d}' % e for e in entries)
    set_state = re.search(r'static int apple_pmp_report_set_state\([^;]*?\n\{', source)[0]
    names = ['static int apple_pmp_report_record(', 'static int apple_pmp_report_bit(', 'static int apple_pmp_start_check_layout(',
             'static int apple_pmp_start_describe(', 'static void apple_pmp_start_finish(',
             'static bool apple_pmp_start_stopping(', 'static void apple_pmp_start_work(',
             'static void apple_pmp_start_drain(', 'static int apple_pmp_start_init(',
             'static int apple_pmp_start_wait(', 'int apple_pmp_report_wait_ready(',
             set_state,
             'static int apple_pmp_report_entry_set_state(',
             'static int apple_pmp_report_entry_power_on(', 'static int apple_pmp_report_entry_power_off(',
             'static void apple_pmp_report_entry_free(', 'static int apple_pmp_report_entry_probe(',
             'static int apple_pmp_report_probe(', 'static struct device_node *apple_pmp_report_t6030_entry(',
             'static int apple_pmp_report_wait_t6030_14(', 'int apple_pmp_report_wait_supplier_ready(']
    if 'static bool apple_pmp_report_fw_valid(' in source:
        names[:0] = ['static bool apple_pmp_report_fw_valid(',
                     'static bool apple_pmp_report_ready_ack(']
    if 'static u64 apple_pmp_report_replay_word_locked(' in source:
        names.insert(names.index('static void apple_pmp_start_finish('),
                     'static u64 apple_pmp_report_replay_word_locked(')
    if 'static int apple_pmp_report_set_state_snap(' in source:
        names.insert(names.index(set_state), 'static int apple_pmp_report_set_state_snap(')
    if 'static void apple_pmp_report_entry_restore(' in source:
        at = names.index('static int apple_pmp_report_entry_set_state(')
        names[at:at] = ['static void apple_pmp_report_entry_restore(',
                        'static int apple_pmp_report_entry_transition(']
    if 'static resource_size_t\napple_pmp_report_min_size(' in source:
        names.insert(names.index('static int apple_pmp_report_probe('),
                     'static resource_size_t\napple_pmp_report_min_size(')
    if 'static void apple_pmp_report_replay_dvfs(' in source:
        names[:0] = ['static void apple_pmp_report_write_dvfs(',
                     'static void apple_pmp_report_replay_dvfs(',
                     'static void apple_pmp_report_entry_dvfs(',
                     'static int apple_pmp_report_parse_dvfs(']
    else:
        names.insert(0, 'static void apple_pmp_report_dvfs_write(')
    # Skip the forward declaration of the seed check.
    seed = re.search(r'static bool apple_pmp_start_holding_nonseed\([^;]*?\n\{', source)[0]
    names.extend(['static bool apple_pmp_report_of(', seed,
                  'void apple_pmp_report_sleep(', 'void apple_pmp_report_wake('])
    entry_type = re.search(r'struct apple_pmp_report_entry \{.*?\n\};', source, re.S)[0]
    snap_match = re.search(r'struct apple_pmp_entry_snap \{.*?\n\};', source, re.S)
    if snap_match:
        entry_type += '\n' + snap_match[0]
    if 'static bool apple_pmp_report_running(' in source:
        at = names.index('static bool apple_pmp_report_ready_ack(') + 1 if 'static bool apple_pmp_report_ready_ack(' in names else 0
        names.insert(at, 'static bool apple_pmp_report_running(')
    if 'static struct apple_pmp_report *\napple_pmp_report_find_rcu(' in source:
        names.insert(0, 'static struct apple_pmp_report *\napple_pmp_report_find_rcu(')
    if 'static int apple_pmp_report_wait_disp_14(' in source:
        names.insert(names.index('static int apple_pmp_report_wait_t6030_14('),
                     'static int apple_pmp_report_wait_disp_14(')
    # Deferred-request acknowledgement (T8112), where the source has it.
    if 'static int apple_pmp_report_defer_ready(' in source:
        names.insert(names.index('int apple_pmp_report_wait_ready('), 'static int apple_pmp_report_defer_ready(')
    if 'static int apple_pmp_report_wait_t6030_bound(' in source:
        names.insert(names.index('static struct device_node *apple_pmp_report_t6030_entry('), 'static int apple_pmp_report_wait_t6030_bound(')
    # System sleep (apple,release-for-sleep), where the source has it.
    sleep = 'static int apple_pmp_report_entry_sleep(' in source
    if sleep:
        at = names.index('static int apple_pmp_report_entry_power_on(')
        names[at:at] = ['static int apple_pmp_report_entry_sleep(',
                        'static int apple_pmp_report_entry_suspend_noirq(',
                        'static int apple_pmp_report_entry_resume_noirq(']
    offsets = re.search(r'static const struct apple_pmp_report_offsets apple_pmp_offsets_t6030 = \{.*?\n\};', source, re.S)[0]
    start_stop = re.search(r'static void apple_pmp_start_stop\([^;]*?\n\{', source)
    if start_stop:
        names.insert(names.index('static void apple_pmp_start_drain('),
                     start_stop[0])
    if 'static void apple_pmp_put_node(' in source:
        names.insert(names.index('static int apple_pmp_report_probe('),
                     'static void apple_pmp_put_node(')
    handoff = ''
    handoff_fn = 'static bool apple_pmp_report_pmp_handed_over('
    if handoff_fn in source:
        names.insert(names.index('static int apple_pmp_report_probe('), handoff_fn)
        header = read_source('drivers/pmdomain/apple/pmp-handoff.h')
        handoff = ('#define HOST_HAS_PMP_HANDOFF 1\n' +
                   extract.function(header, 'static inline bool apple_pmp_has_board_values('))
    functions = handoff + '\n'.join(extract.function(source, n) for n in names)
    # The T8122 14.x wait (CONFIG_APPLE_T8122_GPU_PMP_LINK=0 here) precedes the dispatch; it is
    # added after the mutations are placed, so they target the T6030 path only.
    t8122 = extract.function(source, 'static int apple_pmp_report_wait_t8122_14(') + '\n'
    dispatch = 'int apple_pmp_report_wait_supplier_ready('
    def with_t8122(text):
        return text.replace(dispatch, t8122 + dispatch, 1)
    floor_gov = re.sub(r'^#include .*\n', '', (ROOT / 'drivers/pmdomain/apple/pmp-floor-gov.h').read_text(), flags=re.M)
    validation = floor_gov + '\n' + re.sub(r'^#include .*\n', '', (ROOT / 'drivers/pmdomain/apple/pmp-report-validation.h').read_text(), flags=re.M)
    dram_type = re.search(r'struct apple_pmp_dram \{.*?\n\};',
                          (ROOT / 'drivers/pmdomain/apple/pmp-dram.h').read_text(), re.S)[0]
    has_dram = 'ret = apple_pmp_dram_parse(' in source
    assert has_dram or args.ref, 'DRAM probe hook missing from production source'
    (args.output / 'dram-type.h').write_text(f'#define HOST_HAS_DRAM {int(has_dram)}\n' + dram_type + '\n')
    # Keep the real readers, modes and group wired into the extracted probe.
    dram_attrs = source[source.index('static ssize_t type_show('):
                        source.index('static const struct apple_pmp_report_offsets apple_pmp_offsets_t6030;')] if has_dram else ''
    # Kernel sysfs callbacks intentionally leave the attribute argument unused.
    # Match the kernel warning policy only around those verbatim callbacks.
    dram_attrs = ('#pragma GCC diagnostic push\n'
                  '#pragma GCC diagnostic ignored "-Wunused-parameter"\n' +
                  dram_attrs + '#pragma GCC diagnostic pop\n')
    ptd_macro = re.search(r'#define PMP_PTD_OFFSETS\([^\n]*\n(?:\t[^\n]*\n)*\t[^\n]*', source)
    ptd_def = (ptd_macro[0] + '\n') if ptd_macro else ''
    code = (('#define HAVE_SLEEP_RELEASE 1\n' if sleep else '') +
            ('#define HAVE_START_BEFORE_RELEASE 1\n' if start_stop else '') +
            entry_type + '\n' +
            validation + '\n' +
            ptd_def +
            offsets + '\n' +
            dram_attrs + '\n' + functions)
    # The actual overlay must still describe a halted supplier and disabled DMA/mailbox.
    assert overlay.count('status = \"disabled\";') >= 3
    (args.output / 'production.h').write_text(with_t8122(code))
    (args.output / 'overlay.h').write_text('static const struct overlay_entry overlay_entries[] = {\n' + entry_data + '\n};\n')
    compiler = shlex.split(os.environ.get('CC', 'clang'))
    command = compiler + ['-std=gnu11', '-g', '-O1', '-Wall', '-Wextra', '-Werror',
                          '-fsanitize=address,undefined', '-fno-omit-frame-pointer',
                          '-I', str(args.output), str(ROOT / 'tools/asahi/t6030-pmp-graph-tests.c'),
                          '-o', str(args.output / 'graph')]
    result = subprocess.run(command, capture_output=True, text=True)
    (args.output / 'build.log').write_text(result.stdout + result.stderr)
    if result.returncode:
        print(result.stderr); return 1
    result = subprocess.run([str(args.output / 'graph')], capture_output=True, text=True)
    (args.output / 'run.log').write_text(result.stdout + result.stderr)
    print(result.stdout + result.stderr)
    mutations = []
    if args.mutations:
        dram_controls = [
            ('no-dram-parse', 'ret = apple_pmp_dram_parse(dev_fwnode(dev), &rep->dram);',
             'ret = -ENODATA; (void)apple_pmp_dram_parse; (void)dev_fwnode;'),
            ('reject-absent-dram', 'ret && ret != -ENODATA', 'ret'),
            ('ignore-invalid-dram', 'ret && ret != -ENODATA', 'false'),
            ('no-dram-group', 'ret = devm_device_add_group(dev, &apple_pmp_dram_group);',
             'ret = 0; (void)devm_device_add_group; (void)apple_pmp_dram_group;'),
            ('ignore-dram-group-error', 'ret = devm_device_add_group(dev, &apple_pmp_dram_group);',
             '(void)devm_device_add_group(dev, &apple_pmp_dram_group); ret = 0;'),
            ('dram-group-without-metadata', 'if (!ret) {\n\t\tret = devm_device_add_group',
             'if (ret == -ENODATA) {\n\t\tret = devm_device_add_group'),
            ('dram-wrong-rate-reader', 'APPLE_PMP_DRAM_ATTR(max_data_rate, max_rate,',
             'APPLE_PMP_DRAM_ATTR(max_data_rate, peak_bandwidth,'),
        ]
        no_child_old = (
            'ret = apple_pmp_report_entry_transition(rep, ent, true,\n'
            '\t\t\t\t\t\t\t\tent->no_ack || defer_ack,\n'
            '\t\t\t\t\t\t\t\t&probe_snap);'
            if 'apple_pmp_report_entry_transition(' in code
            else 'apple_pmp_report_entry_set_state(&ent->genpd, true);'
        )
        no_child_new = (
            'ret = 0; (void)defer_ack; (void)probe_snap;'
            if 'apple_pmp_report_entry_transition(' in code
            else '0;'
        )
        ignore_ack_old = (
            'return (tgt & bit) && (actual & bit);'
            if 'apple_pmp_report_ready_ack(' in code
            else 'status == PMP_REPORT_READY && (ack & BIT_ULL(id))'
        )
        ignore_ack_new = (
            'return ((void)actual, (tgt & bit) != 0);'
            if 'apple_pmp_report_ready_ack(' in code
            else '((void)ack, status == PMP_REPORT_READY)'
        )
        no_storage_old = (
            'ent->no_ack = of_property_read_bool(node, "apple,no-ack");\n\t} else {'
            if 'ent->no_ack = of_property_read_bool(node, "apple,no-ack");\n\t} else {' in code
            else 'ent->no_ack = of_property_read_bool(node, "apple,no-ack");'
        )
        no_storage_new = (
            'ent->no_ack = false;\n\t} else {'
            if 'ent->no_ack = of_property_read_bool(node, "apple,no-ack");\n\t} else {' in code
            else 'ent->no_ack = false;'
        )
        controls = (dram_controls if has_dram else []) + [
            ('no-managed-owner', '.starts_pmp = IS_ENABLED(CONFIG_APPLE_T6030_GPU_PMP_LINK)', '.starts_pmp = false'),
            ('no-managed-probe', 'ret = apple_pmp_start_init(rep);', 'ret = 0; (void)apple_pmp_start_init;'),
            ('no-child-seeding', no_child_old, no_child_new),
            ('no-storage-policy', no_storage_old, no_storage_new),
            ('external-startup-ack', '!of_property_read_bool(child, "apple,defer-startup-ack")', 'true'),
            ('ignore-seeded-state', 'status || request != st->seed', 'status'),
            ('ignore-halted-state', 'status || request != st->seed', 'request != st->seed'),
            ('ignore-safety-check', 'ret = st->ops->check(st, &image);', 'ret = 0; (void)image;'),
            ('ignore-startup-ack', '(ack & st->startup_ack) != st->startup_ack', 'false'),
            ('ignore-entry-ack', ignore_ack_old, ignore_ack_new),
            ('storage-ack-layout', 'st->ack & ~st->record_seed,', 'st->seed & ~st->record_seed,'),
            ('ignore-irq-safe', 'ent->genpd.flags |= GENPD_FLAG_IRQ_SAFE;', '(void)0;'),
            ('irq-safe-without-property', 'of_property_read_bool(node, "apple,irq-safe")', 'true'),
            ('skip-supplier-wait', 'apple_pmp_report_wait_ready(entry, msecs_to_jiffies(timeout_ms))', '((void)timeout_ms, 0)'),
        ]
        if 'static void apple_pmp_report_replay_dvfs(' in source:
            controls += [
                ('release-invalid', 'ent->dvfs_on : PMP_DVFS_VALID', 'ent->dvfs_on : 0'),
                ('replay-empty', 'if (rep->dvfs_shadow[i])', 'if (true)'),
                ('skip-wake-replay', 'apple_pmp_report_replay_dvfs(rep);\n\t\t\twant',
                 '(void)0;\n\t\t\twant'),
            ]
        if sleep:
            sleep_unacked_old = (
                '!apple_pmp_report_ready_ack(rep, ent->id, false, false)'
                if 'apple_pmp_report_ready_ack(' in code
                else '!(readq(rep->base + rep->offsets->actual) & BIT_ULL(ent->id))'
            )
            controls += [
                ('sleep-releases-unacked', sleep_unacked_old, 'false'),
                ('sleep-not-reasserted', 'ret = apple_pmp_report_entry_sleep(ent, false);', 'ret = 0;'),
                ('sleep-ignores-mark', '!ent->sleep_release ||', ''),
                ('sleep-not-rewritten', '++tries < 3', '++tries < 1'),
            ]
        for name, old, new in controls:
            assert code.count(old) == 1, (name, code.count(old))
            (args.output / 'production.h').write_text(with_t8122(code.replace(old, new)))
            built = subprocess.run(command, capture_output=True, text=True)
            # A mutant must compile; compilation failure is not regression evidence.
            ran = subprocess.run([str(args.output / 'graph')], capture_output=True, text=True) if not built.returncode else None
            (args.output / (name + '.log')).write_text(built.stdout + built.stderr + (ran.stdout + ran.stderr if ran else ''))
            mutations.append({'name': name, 'build_rc': built.returncode, 'run_rc': ran.returncode if ran else None})
        (args.output / 'production.h').write_text(with_t8122(code))
        assert all(m['build_rc'] == 0 and m['run_rc'] != 0 for m in mutations), mutations
    (args.output / 'receipt.json').write_text(json.dumps({'source_ref': args.ref, 'source_sha256': hashlib.sha256(code.encode()).hexdigest(),
         'overlay_sha256': hashlib.sha256(overlay.encode()).hexdigest(), 'overlay_entries': entries,
         'command': command, 'returncode': result.returncode, 'mutations': mutations}, indent=2) + '\n')
    return bool(result.returncode)
if __name__ == '__main__':
    raise SystemExit(main())
