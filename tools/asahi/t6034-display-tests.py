#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Check both M3 Max displays against the gate, PMP and DRM driver tables."""

import argparse
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
DTS = ROOT / 'arch/arm64/boot/dts/apple'


def check_tree(dtc, directory, soc, suffix, size):
    name = f'{soc}-j{size}{suffix}'
    dtb = directory / (name + '.dtb')
    data = subprocess.check_output([
        'cpp', '-nostdinc', '-undef', '-D__DTS__',
        '-I', ROOT / 'scripts/dtc/include-prefixes', '-x', 'assembler-with-cpp',
        DTS / (name + '.dts'),
    ])
    subprocess.run([dtc, '-@', '-q', '-I', 'dts', '-O', 'dtb', '-o', dtb], input=data, check=True)

    def values(path, prop):
        return subprocess.check_output(['fdtget', '-ts', dtb, path, prop], text=True).split()

    def node(label):
        return values('/__symbols__', label)[0]

    assert f'apple,{soc}' in values('/', 'compatible')
    for label, compat in [('dcp', f'{soc}-dcp'), ('display', f'{soc}-display-subsystem'),
                          ('pmp', f'{soc}-pmp-v2'), ('pmp_report', f'{soc}-pmp-v2-report'),
                          ('gpu', f'agx-{soc}')]:
        assert values(node(label), 'compatible')[0] == 'apple,' + compat, (name, label)
    for label in ('dcp', 'display', 'pmp'):
        assert values(node(label), 'status') == ['disabled'], (name, label)
    assert values(node('dcp') + '/panel', 'compatible')[0] == f'apple,panel-j{size}'
    # The JPEG fabric request is a SOC-DEV-DVFS vote: only the T6031 report
    # layout has that range. On T6034 the engines keep their PMGR domain alone.
    def cells(path, prop):
        return [int(v) for v in subprocess.check_output(['fdtget', '-tu', dtb, path, prop], text=True).split()]

    ps_jpg = cells(node('ps_jpg'), 'phandle')
    report_jpg = node('pmp_report_jpg')
    for engine in ('jpeg0', 'jpeg1'):
        domains = cells(node(engine), 'power-domains')
        if soc == 't6034':
            assert domains == ps_jpg, (name, engine, domains)
        else:
            assert domains == ps_jpg + cells(report_jpg, 'phandle'), (name, engine, domains)
    report_status = subprocess.run(['fdtget', '-ts', dtb, report_jpg, 'status'],
                                   capture_output=True, text=True).stdout.split()
    assert report_status == (['disabled'] if soc == 't6034' else []), (name, report_status)
    print(name, 'display and PMP topology: PASS')


def item(source, marker):
    start = source.index(marker)
    return source[start:source.index('\n}', start) + 2]


def exercise(suite, source, mutants):
    with tempfile.TemporaryDirectory(prefix='t6034-') as directory:
        for name, code in {'control': source, **mutants}.items():
            assert name == 'control' or code != source, name
            exe = Path(directory) / name
            subprocess.run(['cc', '-std=gnu11', '-Wall', '-Wextra', '-Werror',
                            '-Wno-unused-parameter', '-I', str(ROOT / 'drivers/pmdomain/apple'), '-x', 'c', '-', '-o', exe],
                           input=code, text=True, check=True)
            result = subprocess.run([exe], capture_output=True)
            assert (result.returncode == 0) == (name == 'control'), (name, result.stderr)
            print(suite, name, 'pass' if name == 'control' else 'caught')


parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--dtc', default='dtc')
with tempfile.TemporaryDirectory(prefix='t6034-dt-') as directory:
    dtc = parser.parse_args().dtc
    for size in (514, 516):
        check_tree(dtc, Path(directory), 't6034', 'm', size)
        check_tree(dtc, Path(directory), 't6031', 'c', size)

gate = (ROOT / 'drivers/soc/apple/display-gate.c').read_text()
assert '&gate_t6034,' in item(gate, 'static const struct gate_soc *const gate_socs[]')
prefix = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#define __init
#define __initconst
#define ARRAY_SIZE(a) (sizeof(a)/sizeof((a)[0]))
#define BIT_ULL(n) (1ULL << (n))
typedef uint32_t u32;
typedef uint64_t u64;
typedef uint8_t u8;
'''
gate_source = '\n'.join([
    prefix,
    'enum { PMP_PS_DISP_SYS, PMP_PS_DISP_FE, PMP_PS_DISP_CPU };',
    'static const char gate_t6031_pmp_uuid[] = "expected";',
    item(gate, 'struct gate_soc {') + ';',
    item(gate, 'static const struct gate_soc gate_t6034 ') + ';',
    r'''
static const struct gate_soc *gate_soc = &gate_t6034;
struct device_node { const char *key; u32 value; };
static int of_property_read_u32(const struct device_node *np, const char *key, u32 *value)
{
    if (strcmp(np->key, key))
        return -1;
    *value = np->value;
    return 0;
}
''',
    item(gate, 'static bool __init gate_marked('),
    r'''
int main(void)
{
    struct device_node np = { "apple,t6034-handoff", 1 };

    assert(!strcmp(gate_soc->machine, "apple,t6034"));
    assert(!strcmp(gate_soc->dcp_compat, "apple,t6034-dcp"));
    assert(!strcmp(gate_soc->display_compat, "apple,t6034-display-subsystem"));
    assert(!strcmp(gate_soc->pmp_values, "t6034-pmp"));
    assert(!strcmp(gate_soc->fw_uuids, "t6034-fw-uuids"));
    assert(!strcmp(gate_soc->pmp_compat, "apple,t6034-pmp-v2"));
    assert(!strcmp(gate_soc->report_compat, "apple,t6034-pmp-v2-report"));
    assert(gate_soc->reuse_pmp && !gate_soc->pmp_uuid_alt && !gate_soc->dcpext);
    assert(gate_marked(&np));
    np.value = 0;
    assert(!gate_marked(&np));
    np.value = 2;
    assert(!gate_marked(&np));
    np.value = 1;
    np.key = "apple,t6031-handoff";
    assert(!gate_marked(&np));
    return 0;
}
'''])
exercise('gate', gate_source, {
    'wrong-marker': gate_source.replace('.marker = "apple,t6034-handoff"', '.marker = "apple,t6031-handoff"'),
    'nonzero-marker': gate_source.replace('val == 1', 'val != 0'),
    'wrong-pmp-values': gate_source.replace('.pmp_values = "t6034-pmp"', '.pmp_values = "t6031-pmp"'),
})

# Compile the production report layout records and OF match table. Matching
# T6034 through its generic T6020 fallback binds a report that never creates
# the halted-PMP startup owner; wait_ready() then correctly returns -ENODEV.
pmp = (ROOT / 'drivers/pmdomain/apple/pmp-report.c').read_text()
pmp_type = item(pmp, 'struct apple_pmp_report_offsets {') + ';'
pmp_tables = pmp[
    pmp.index('#define PMP_PTD_OFFSETS('):
    pmp.index('static struct platform_driver apple_pmp_report_driver = {')
]
pmp_main = r'''
static const struct apple_pmp_report_offsets *report(const char *specific)
{
    const char *compatibles[] = {specific, "apple,t6020-pmp-v2-report"};
    for (unsigned i = 0; i < ARRAY_SIZE(compatibles); i++)
        for (unsigned j = 0; apple_pmp_report_of_match[j].compatible; j++)
            if (!strcmp(compatibles[i], apple_pmp_report_of_match[j].compatible))
                return apple_pmp_report_of_match[j].data;
    return NULL;
}
int main(void)
{
    const struct apple_pmp_report_offsets *o = report("apple,t6034-pmp-v2-report");
    assert(o && o->starts_pmp);
    assert(!strcmp(o->name, "T6034"));
    assert(!strcmp(o->fallback, "chosen.aurora,t6034-dcp=0 in the boot loader's configuration"));
    assert(!strcmp(o->pwrstate, "apple,t6031-pmgr-pwrstate"));
    assert(o->tgt_read == 0x2000 && o->tgt_write == 0x11000 && o->actual == 0x2080 &&
           o->status == 0x10);
    assert(o->devices_ordered);
    o = report("apple,t6031-pmp-v2-report");
    assert(o && o->starts_pmp &&
           !strcmp(o->fallback, "chosen.aurora,t6031-dcp=0 in the boot loader's configuration"));
    o = report("apple,t6020-pmp-v2-report");
    assert(o && !o->starts_pmp);
    return 0;
}
'''
pmp_source = '\n'.join([
    prefix,
    '#define IS_ENABLED(x) 0',
    '#include "pmp-floor-gov.h"',
    pmp_type,
    'struct of_device_id {const char *compatible; const struct apple_pmp_report_offsets *data;};',
    pmp_tables,
    pmp_main,
])
exercise('PMP', pmp_source, {
    'missing-t6034-match': pmp_source.replace('.compatible = "apple,t6034-pmp-v2-report"',
                                              '.compatible = "apple,missing-t6034-report"'),
    'lost-halted-pmp-owner': pmp_source.replace('.starts_pmp = true,\n\t.name = "T6034"',
                                                '.starts_pmp = false,\n\t.name = "T6034"'),
    'wrong-ack-aperture': pmp_source.replace('.actual = 0x2080,', '.actual = 0x2088,'),
})

# The platform drivers can both match while the master sees no component.
# Exercise its production enumeration and platform probe, plus both OF tables.
master = (ROOT / 'drivers/gpu/drm/apple/apple_drv.c').read_text()
dcp_driver = (ROOT / 'drivers/gpu/drm/apple/dcp.c').read_text()
component_table = item(master, 'static const struct of_device_id apple_dcp_id_tbl[] = {') + ';'
master_table = (item(master, 'static const struct of_device_id of_match[] = {') + ';').replace('of_match[]', 'master_of_match[]')
dcp_table = (item(dcp_driver, 'static const struct of_device_id of_match[] = {') + ';').replace('of_match[]', 'dcp_of_match[]')
data_names = sorted(set(re.findall(r'\.data = &(\w+)', dcp_table)))
component_prefix = r'''
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>
#define IS_ENABLED(x) 0
#define device_enable_async_suspend(dev) ((void)(dev))
#define ENODEV 19
#define EPROBE_DEFER 517
static bool pm_hibernate_resume_pending(void) { return false; }
struct device_node {
    const char *compatible;
    bool available;
};
struct device {
    struct device_node *of_node;
};
struct platform_device {
    struct device dev;
};
struct component_match {
    struct device_node *nodes[4];
    int count;
};
struct of_device_id {
    const char *compatible;
    const void *data;
};
static struct device_node *nodes[4];
static struct component_match matches;
static int masters;
static bool of_device_is_available(const struct device_node *n) { return n && n->available; }
static bool of_device_is_compatible(const struct device_node *n, const char *s)
{
    return n && !strcmp(n->compatible, s);
}
static bool of_property_present(struct device_node *n, const char *s) { return false; }
static bool apple_t8132_dcp_m4_ready(struct device_node *n) { return false; }
static bool apple_t8132_dcp_v27_2(struct device_node *n) { return false; }
static bool apple_t8132_dcpext_v27_2(struct device_node *n) { return false; }
static bool dcp_t6030_ext_native(struct device_node *n)
{
    (void)n;
    return false;
}
static bool dcp_h17p_external_supported(struct device_node *n)
{
    (void)n;
    return false;
}
static bool dcp_h17p_external_v27(struct device_node *n)
{
    (void)n;
    return false;
}
static bool dcp_t6041_ext_enabled(void) { return true; }
static void pm_vt_switch_required(struct device *d, bool required)
{
    (void)d;
    (void)required;
}
static bool table_has(const struct of_device_id *table, const char *compatible)
{
    for (; table->compatible; table++)
        if (!strcmp(table->compatible, compatible))
            return true;
    return false;
}
static struct device_node *next_node(struct device_node *previous, const struct of_device_id *table)
{
    unsigned i = 0;
    if (previous) {
        while (nodes[i] && nodes[i] != previous)
            i++;
        if (nodes[i])
            i++;
    }
    for (; nodes[i]; i++)
        if (table_has(table, nodes[i]->compatible))
            return nodes[i];
    return NULL;
}
#define for_each_matching_node(np, table)                                                          \
    for (np = next_node(NULL, table); np; np = next_node(np, table))
#define for_each_endpoint_of_node(np, ep) for (ep = NULL; ep; ep = NULL)
static struct device_node *of_graph_get_remote_port_parent(struct device_node *n)
{
    (void)n;
    return NULL;
}
static void of_node_put(struct device_node *n) { (void)n; }
static int component_compare_of(struct device *d, void *p)
{
    (void)d;
    (void)p;
    return 1;
}
static void drm_of_component_match_add(struct device *d, struct component_match **m,
                                       int (*compare)(struct device *, void *),
                                       struct device_node *n)
{
    (void)d;
    (void)compare;
    *m = &matches;
    assert(matches.count < 4);
    matches.nodes[matches.count++] = n;
}
static int apple_drm_ops;
static int component_master_add_with_match(struct device *d, int *ops, struct component_match *m)
{
    (void)d;
    assert(ops == &apple_drm_ops && m && m->count > 0);
    masters++;
    return 0;
}
'''
component_functions = '\n'.join(item(master, marker) for marker in [
    'static bool apple_dcp_usable(struct device_node *np)',
    'static int add_dcp_components(struct device *dev,',
    'static int apple_platform_probe(struct platform_device *pdev)',
])
component_main = r'''
int main(void)
{
    struct device_node dcp = {"apple,t6034-dcp", true};
    struct device_node ext = {"apple,t6034-dcpext", true};
    struct device_node display = {"apple,t6034-display-subsystem", true};
    struct platform_device platform = {{&display}};
    assert(table_has(master_of_match, display.compatible));
    assert(table_has(dcp_of_match, dcp.compatible));
    nodes[0] = &dcp;
    nodes[1] = &ext;
    assert(apple_platform_probe(&platform) == 0 && masters == 1);
    assert(matches.count == 1 && matches.nodes[0] == &dcp);
    matches.count = 0;
    masters = 0;
    dcp.available = false;
    assert(apple_platform_probe(&platform) == -ENODEV && !masters && !matches.count);
    dcp.available = true;
    dcp.compatible = "apple,t6031-dcp";
    assert(apple_platform_probe(&platform) == 0 && matches.count == 1);
    matches.count = 0;
    masters = 0;
    dcp.compatible = "apple,t6034-dcpext";
    nodes[1] = NULL;
    assert(apple_platform_probe(&platform) == -ENODEV && !masters && !matches.count);
    return 0;
}
'''
component_source = '\n'.join([
    component_prefix,
    '\n'.join('static const char ' + n + ' __attribute__((unused));' for n in data_names),
    component_table,
    master_table,
    dcp_table,
    component_functions,
    component_main,
])


def remove_match(table, compatible):
    broken = table.replace('"' + compatible + '"', '"apple,missing-match"')
    return component_source.replace(table, broken)


exercise('component', component_source, {
    'missing-master-dcp': remove_match(component_table, 'apple,t6034-dcp'),
    'missing-master-binding': remove_match(master_table, 'apple,t6034-display-subsystem'),
    'missing-dcp-binding': remove_match(dcp_table, 'apple,t6034-dcp'),
    'lost-disabled-filter': component_source.replace('return of_device_is_available(np) &&',
                                                     'return true &&'),
})
