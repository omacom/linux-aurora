#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Exercise the actual DAPF parser's optional-description and rejection contract.

The host dependencies model DT metadata, allocation and mapping counts only.
No filter register or firmware is accessed; this cannot qualify hardware replay.
"""
import argparse
from pathlib import Path
import re
import resource
import subprocess


def function(text):
    match = re.search(r'^static int apple_dart_dapf_parse\(', text, re.M)
    if not match:
        raise RuntimeError('production DAPF parser not found')
    start = text.index('{', match.start())
    end, depth = start + 1, 1
    while depth:
        depth += (text[end] == '{') - (text[end] == '}')
        end += 1
    return text[match.start():end]


PREFIX = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <stdio.h>
typedef uint32_t u32;
typedef uint64_t u64;
#define IORESOURCE_MEM 0
#define GFP_KERNEL 0
#define IS_ERR(p) ((uintptr_t)(p) >= (uintptr_t)-4095)
#define PTR_ERR(p) ((int)(intptr_t)(p))
struct device_node { int unused; };
struct device { struct device_node *of_node; };
struct platform_device { struct device dev; };
struct resource { size_t size; };
struct apple_dart {
    unsigned dapf_count;
    bool dapf_has_ctrl;
    void *dapf;
    u64 *dapf_ranges;
    u32 *dapf_ctrl, *dapf_r20;
};
static bool has_ranges, has_r20, force_replay, map_failure;
static bool has_window = true;
static int count, ctrl_count, maps, allocations;
static int r0_count = -1;
static struct resource region;
static struct resource *platform_get_resource_byname(struct platform_device *p, int type, const char *name)
{ return has_window ? &region : NULL; }
static size_t resource_size(struct resource *r) { return r->size; }
static bool of_property_present(struct device_node *n, const char *name)
{
    if (!strcmp(name, "apple,dapf-ranges"))
        return has_ranges;
    if (!strcmp(name, "apple,dapf-ctrl"))
        return ctrl_count >= 0;
    if (!strcmp(name, "apple,dapf-r0"))
        return r0_count >= 0;
    assert(!strcmp(name, "apple,dapf-r20"));
    return has_r20;
}
static bool of_property_read_bool(struct device_node *n, const char *name)
{ assert(!strcmp(name,"apple,restore-on-power-up")); return force_replay; }
static int of_property_count_u64_elems(struct device_node *n, const char *name)
{ assert(!strcmp(name,"apple,dapf-ranges")); return has_ranges ? count : -EINVAL; }
static int dev_err_probe(struct device *d, int error, const char *format, ...) { return error; }
static void *devm_platform_ioremap_resource_byname(struct platform_device *p, const char *name)
{ ++maps; return map_failure ? (void *)(intptr_t)-EIO : &region; }
static void *devm_kcalloc(struct device *d, size_t n, size_t size, int flags)
{ ++allocations; return calloc(n ? n : 1,size); }
static int of_property_read_u64_array(struct device_node *n, const char *name, u64 *values, int nr)
{ for (int i=0;i<nr;++i) values[i]=0x1000u+0x1000u*(unsigned)i; return 0; }
static int of_property_count_u32_elems(struct device_node *n, const char *name)
{
    if (!strcmp(name, "apple,dapf-ctrl"))
        return ctrl_count;
    if (!strcmp(name, "apple,dapf-r0"))
        return r0_count;
    assert(!strcmp(name, "apple,dapf-r20"));
    return has_r20 ? count / 2 : -EINVAL;
}
static int of_property_read_u32_array(struct device_node *n, const char *name, u32 *values, int nr)
{
    bool ctrl = !strcmp(name, "apple,dapf-ctrl");
    bool r0 = !strcmp(name, "apple,dapf-r0");

    assert(ctrl || r0 || !strcmp(name, "apple,dapf-r20"));
    for (int i = 0; i < nr; ++i)
        values[i] = ctrl ? 0x33u + 2 * i : (r0 ? 0x35u : 3u);
    return 0;
}
'''

CASES = r'''
static void row(const char *name, bool ranges, int nr, bool r20, int ctrl, bool force,
                size_t bytes, bool bad_map, int expected, int expected_maps)
{
    struct device_node node={0};
    struct platform_device p={.dev={.of_node=&node}};
    struct apple_dart dart={0};
    has_ranges=ranges;count=nr;has_r20=r20;ctrl_count=ctrl;force_replay=force;
    region.size=bytes;map_failure=bad_map;maps=allocations=0;
    int result=apple_dart_dapf_parse(&p,&dart);
    if (result!=expected || maps!=expected_maps) fprintf(stderr,"DAPF case: %s\n",name);
    assert(result==expected);
    assert(maps==expected_maps);
    if (!ranges && !expected) {
        assert(dart.dapf_count==0 && !dart.dapf && allocations==0);
    }
    if (!expected && ranges) {
        if (!has_window) {
            assert(dart.dapf_count == 0 && !dart.dapf && allocations == 0);
        } else {
            assert(dart.dapf_count==(unsigned)nr/2 && allocations==3);
            assert(dart.dapf_ranges[0]==0x1000);
            assert(dart.dapf_r20[0]==(r20 ? 3u : 1u));
            for (unsigned int i = 0; i < dart.dapf_count; ++i) {
                u32 expected_ctrl = r0_count == nr / 2 ? 0x35u : 0x31u;
                if (ctrl >= 0)
                    expected_ctrl = 0x33u + 2 * i;
                assert(dart.dapf_ctrl[i] == expected_ctrl);
            }
        }
    }
    free(dart.dapf_ranges);
    free(dart.dapf_ctrl);
    free(dart.dapf_r20);
}
int main(void)
{
    /* The actual M5 cold nodes name a DAPF window without replay properties. */
    row("inherited cold state", false, 0, false, -1, false, 0x100, false, 0, 0);
    row("orphan r20", false, 0, true, -1, false, 0x100, false, -EINVAL, 0);
    row("orphan ctrl", false, 0, false, 1, false, 0x100, false, -EINVAL, 0);
    row("explicit replay without ranges", false, 0, false, -1, true, 0x100, false, -EINVAL, 0);
    row("present empty", true, 0, false, -1, false, 0x100, false, -EINVAL, 0);
    row("present truncated", true, -EOVERFLOW, false, -1, false, 0x100, false, -EINVAL, 0);
    row("present odd", true, 3, false, -1, false, 0x100, false, -EINVAL, 0);
    row("region too small", true, 4, false, -1, false, 0x40, false, -EINVAL, 0);
    row("map failure", true, 2, false, -1, false, 0x100, true, -EIO, 1);
    row("one normal range", true, 2, false, -1, false, 0x100, false, 0, 1);
    row("two normal ranges", true, 4, true, -1, false, 0x100, false, 0, 1);
    row("custom ctrl words", true, 4, true, 2, false, 0x100, false, 0, 1);
    row("short ctrl array", true, 4, false, 1, false, 0x100, false, -EINVAL, 1);
    row("long ctrl array", true, 4, false, 3, false, 0x100, false, -EINVAL, 1);
    row("explicit replay with valid data", true, 2, false, -1, true, 0x100, false, 0, 1);
    r0_count = 1;
    row("orphan r0", false, 0, false, -1, false, 0x100, false, -EINVAL, 0);
    row("short r0 keeps default", true, 4, false, -1, false, 0x100, false, 0, 1);
    r0_count = 2;
    row("r0 config words", true, 4, false, -1, false, 0x100, false, 0, 1);
    row("ctrl overrides r0", true, 4, false, 2, false, 0x100, false, 0, 1);
    has_window = false;
    r0_count = -1;
    row("mapping-only without window", true, 4, false, -1, false, 0, false, 0, 0);
    row("no window with r20", true, 4, true, -1, false, 0, false, -EINVAL, 0);
    row("no window with ctrl", true, 4, false, 2, false, 0, false, -EINVAL, 0);
    row("no window with replay", true, 4, false, -1, true, 0, false, -EINVAL, 0);
    r0_count = 2;
    row("no window with r0", true, 4, false, -1, false, 0, false, -EINVAL, 0);
    r0_count = -1;
    has_window = true;
    puts("DAPF parser optional/rejection controls passed");
    return 0;
}
'''


NO_RANGES_BLOCK = r'\tif \(!of_property_present\(np, "apple,dapf-ranges"\)\) \{\n.*?\n\t\}'
NO_WINDOW_BLOCK = r'\tif \(!res\) \{\n.*?\n\t\}'

MUTATIONS = {
    'ignore-replay': (NO_RANGES_BLOCK,
                      'of_property_read_bool(np, "apple,restore-on-power-up")', 'false'),
    'ignore-orphan': (NO_RANGES_BLOCK,
                      'of_property_present(np, "apple,dapf-r20")', 'false'),
    'ignore-orphan-r0': (NO_RANGES_BLOCK,
                         'of_property_present(np, "apple,dapf-r0") ||', 'false ||'),
    'ignore-r0': (None,
                  'of_property_count_u32_elems(np, "apple,dapf-r0") == dart->dapf_count', 'false'),
    'ignore-orphan-ctrl': (NO_RANGES_BLOCK,
                           'of_property_present(np, "apple,dapf-ctrl") ||', 'false ||'),
    'ignore-no-window-replay': (NO_WINDOW_BLOCK,
                                'of_property_read_bool(np, "apple,restore-on-power-up")', 'false'),
    'ignore-no-window-r20': (NO_WINDOW_BLOCK,
                             'of_property_present(np, "apple,dapf-r20")', 'false'),
    'ignore-no-window-r0': (NO_WINDOW_BLOCK,
                            'of_property_present(np, "apple,dapf-r0") ||', 'false ||'),
    'ignore-no-window-ctrl': (NO_WINDOW_BLOCK,
                              'of_property_present(np, "apple,dapf-ctrl") ||', 'false ||'),
    'reject-mapping-only': (NO_WINDOW_BLOCK, 'return 0;', 'return -EINVAL;'),
    'skip-ctrl-length': (None,
                         'of_property_count_u32_elems(np, "apple,dapf-ctrl") != dart->dapf_count',
                         'false'),
    'ignore-ctrl': (None, 'if (dart->dapf_has_ctrl)', 'if (false)'),
    'wrong-default-ctrl': (None, 'dart->dapf_ctrl[i] = DART_DAPF_CONFIG;',
                           'dart->dapf_ctrl[i] = 0;'),
}


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--source', type=Path, default=Path(__file__).resolve().parents[2])
    ap.add_argument('--mutation', choices=['missing-guard', *MUTATIONS])
    a = ap.parse_args()
    resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
    source = (a.source/'drivers/iommu/apple-dart.c').read_text()
    body = function(source)
    if a.mutation == 'missing-guard':
        body, count = re.subn(r'\tif \(!of_property_present\(np, "apple,dapf-ranges"\)\) \{\n.*?\n\t\}', '', body, flags=re.S)
        if count != 1:
            raise RuntimeError('missing-guard mutation did not apply exactly once')
    elif a.mutation:
        scope, old, new = MUTATIONS[a.mutation]
        if scope is None:
            if body.count(old) != 1:
                raise RuntimeError('mutation did not apply exactly once')
            body = body.replace(old, new)
        else:
            matches = list(re.finditer(scope, body, flags=re.S))
            if len(matches) != 1:
                raise RuntimeError('mutation scope did not match exactly once')
            block = matches[0].group(0)
            if block.count(old) != 1:
                raise RuntimeError('mutation did not apply exactly once inside scope')
            body = body[:matches[0].start()] + block.replace(old, new) + body[matches[0].end():]
    constants = re.findall(r'^#define DART_DAPF_(?:STRIDE|CONFIG)\s+[^\n]+', source, re.M)
    if len(constants) != 2:
        raise RuntimeError('production DAPF definitions not found')
    a.out.mkdir(parents=True, exist_ok=True)
    c, binary = a.out/'control.c', a.out/'control'
    c.write_text('\n'.join([PREFIX, *constants, body, CASES]))
    # Retain the production int/unsigned count comparison and its warning.
    # Only that diagnostic is nonfatal here; all other -Werror checks remain.
    subprocess.run(['cc','-std=gnu11','-Wall','-Wextra','-Werror','-Wno-error=sign-compare','-Wno-unused-parameter',
                    '-Wno-unused-function',str(c),'-o',str(binary)], check=True)
    raise SystemExit(subprocess.run([str(binary)],check=False).returncode)


if __name__ == '__main__':
    main()
