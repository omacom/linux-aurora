#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""List every firmware-version-dependent table in the kernel (and aura) with its status.

Each rule below names where a kind of firmware-dependent value is defined
and how it is (or is not) produced:

  GENERATED  a generator's --check in this directory binds it to a facts file
             (the value is proven equal to what fwabi computes)
  COMPUTED   fwabi computes it from the restore image, but the driver still
             carries a hand copy (no generator binds it yet)
  PLANNED    no fwabi stage yet; the owner column says who builds it
  CANNOT     not derivable from a restore image; the reason column says why

Each rule also names the input its facts come from: 'ipsw' (the restore image
alone: kernelcaches, firmware images, ADT), 'kdk' (also needs that build's
debug kit for kext symbols), 'live' (only a running machine has it) or
'none' (a version gate in code: behaviour, not a firmware value). The
summary counts the rows that an IPSW alone covers. An aura version gate stays
CANNOT ('none'); its note also gives the status of the src/firmware.c release
it names (fold_gates).

GENERATED is never asserted by hand: it comes from the generators' own
bindings (gpu-fw-gen.py BINDINGS, the source files whose #[ver] fields gpu-ver-layout-check.py proves, the AVE/ANE facts files, the DCP method
tables of dcp-fw-gen.py BINDINGS and the backend labels its --labels binds, the ANE staged-loader pins ane-pin-check.py binds, the sleep power-state lists of
sleep-dt-check.py and sleep-adt-check.py BINDINGS, and the named power-state
words sleep-dt-check.py and sleep-adt-check.py bind) and from the identity
constants ipsw-sweep-check.py binds to ipsw-sweep.json (DCP/PMP UUIDs, GPU
digests and AVE keys the sweep computed from the build they name, verdict
MATCH; per-board loaded-image digests only warn there, so they stay COMPUTED).
With --aura, the aura
release rows that aura's tools/fwabi/aura_fw_gen.py checks against a restore
image's iBoot string are GENERATED too.

A row DRIVER_OWN names is CANNOT ('none'): the size or place of a buffer the
driver allocates for itself, which no restore image holds.

A rule whose symbol group is empty counts the lines it matches as one row per
file; a line a symbol rule already claimed is not counted again there.

Usage: tools/aurora-fwabi/inventory.py [--aura DIR] [--out FILE]

The inventory is not committed (every PR that moved a row conflicted on it):
print it, or write it with --out wherever you want it.
"""
import argparse
import importlib.util
import json
import re
import subprocess
import sys
from collections import defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent
OWNER = 'FW-ABI-COMPUTE'


def module(name):
    spec = importlib.util.spec_from_file_location(name.replace('-', '_'), HERE / f'{name}.py')
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def generated():
    """Symbols a generator's --check proves, as (path, symbol) pairs or whole paths."""
    syms, paths = set(), set()
    gpu = module('gpu-fw-gen')
    for path, name, *_ in gpu.BINDINGS:
        syms.add((f'drivers/gpu/drm/asahi/{path}', name))
    for path, name in module('gpu-struct-check').BINDINGS:
        syms.add((f'drivers/gpu/drm/asahi/{path}', name))
    for path, name in module('gpu-cluster-check').BINDINGS:
        syms.add((f'drivers/gpu/drm/asahi/{path}', name))
    for path, name in module('gpu-g14-records-check').BINDINGS:
        syms.add((f'drivers/gpu/drm/asahi/{path}', name))
    for path, name in module('gpu-g14-objects-check').BINDINGS:
        syms.add((f'drivers/gpu/drm/asahi/{path}', name))
    for path, name in module('gpu-struct-layout-check').BINDINGS:
        syms.add((f'drivers/gpu/drm/asahi/{path}', name))
    for path, name in module('gpu-fw-access-check').BINDINGS:
        syms.add((f'drivers/gpu/drm/asahi/{path}', name))
    for path, name in module('gpu-g14-commands-check').BINDINGS:
        syms.add((f'drivers/gpu/drm/asahi/{path}', name))
    for path, name in module('gpu-initdata-shapes-check').BINDINGS:
        syms.add((f'drivers/gpu/drm/asahi/{path}', name))
    for path, name in module('gpu-g14-queues-check').BINDINGS:
        syms.add((f'drivers/gpu/drm/asahi/{path}', name))
    for path, name in module('gpu-g14-values-check').BINDINGS:
        syms.add((f'drivers/gpu/drm/asahi/{path}', name))
    for path, name in module('gpu-m5-layout-check').BINDINGS:
        syms.add((f'drivers/gpu/drm/asahi/{path}', name))
    for path, name in module('gpu-ver-layout-check').BINDINGS:
        syms.add((f'drivers/gpu/drm/asahi/{path}', name))
    ave = json.loads((ROOT / 'drivers/media/platform/apple/ave/ave-fw-facts.json').read_text())
    preloads = module('ave-fw-gen').FIXED_PRELOADS
    for e in ave['builds']:
        key = f"AVE_FW_TEXT_CRC_{e['soc'].upper()}_{e['build'].upper()}"
        if key in preloads:
            syms.add(('drivers/media/platform/apple/ave/ave-drv.c', preloads[key]))
        else:
            syms.add(('drivers/media/platform/apple/ave/ave.h', key))
    dcp = module('dcp-fw-gen')
    for source, table, _ in dcp.BINDINGS:
        syms.add((f'drivers/gpu/drm/apple/{source}', table))
    for label, *_ in dcp.tree_labels()[0]:
        syms.add(('drivers/gpu/drm/apple/version_utils.h', label))
    isp = module('isp-fw-gen')
    rules = isp.version_rules((ROOT / 'drivers/media/platform/apple/isp/isp-drv.c').read_text())
    for r in json.loads((ROOT / 'drivers/media/platform/apple/isp/isp-fw-facts.json').read_text())['set_file_load']:
        e = isp.admitted(rules, r['release'])
        if e:
            syms.add(('drivers/media/platform/apple/isp/isp-drv.h', e))
    paths.add('drivers/accel/ane/ane_fw_platform.c')
    for r in json.loads((ROOT / 'drivers/accel/ane/ane-h16-preload-facts.json').read_text())['rules']:
        syms.add(('drivers/accel/ane/ane_h16_boot_data.h', r['rule']))
    for name in module('ane-pin-check').check(ROOT)[1]:
        syms.add(('drivers/accel/ane/ane_fw_validate.h', name))
    for check in ('sleep-dt-check', 'sleep-adt-check'):
        for header, name, *_ in module(check).BINDINGS:
            syms.add((f'drivers/soc/apple/{header}', name))
    for header, name in module('sleep-dt-check').check_m2_geometry(ROOT)[1]:
        syms.add((f'drivers/soc/apple/{header}', name))
    if not module('sleep-dt-check').check_nco(ROOT):
        syms.add(('drivers/soc/apple/sleep-t6020.h', 'T6020_NCO_CHANS'))
    for header, name, *_ in module('sleep-adt-check').ADT_WORDS:
        syms.add((f'drivers/soc/apple/{header}', name))
    for check in ('sleep-dt-check', 'sleep-adt-check'):
        for header, name in module(check).named(ROOT)[1]:
            syms.add((f'drivers/soc/apple/{header}', name))
    adt = module('sleep-adt-check')
    boards = json.loads((ROOT / adt.DATA).read_text())['boards']
    if not adt.check_t6040_topology(ROOT, boards):
        for name in (*adt.CPU_TABLES, 't6040_atc_words', 't6040_atc_common'):
            syms.add(('drivers/soc/apple/sleep-t6040.h', name))
    if not adt.check_t6040_wake(ROOT, boards):
        syms.add(('drivers/soc/apple/sleep-t6040.h', 't6040_wake_mask'))
    if not adt.check_t6020_table(ROOT, boards):
        syms.add((f'drivers/soc/apple/{adt.T6020_TABLES}', 't6020_ps_words'))
    return syms, paths


def sweep_bound(sweep=None, have=None):
    """(path, symbol) of each identity constant ipsw-sweep-check.py binds: the sweep computed its value from the
    restore image of the build it names (verdict MATCH, not a per-board LOADED digest), and the tree carries exactly
    that value, so changing it fails the check. GPU digests are named by their FirmwareBuild name (the inventory
    drops the 'Apple GFX ' prefix), UUIDs and AVE keys by their constant."""
    sweep = sweep or json.loads((HERE / 'ipsw-sweep.json').read_text())
    have = module('ipsw-sweep-check').identity(ROOT) if have is None else have
    match = defaultdict(set)
    for e in sweep['identity']:
        if e['verdict'] == 'MATCH' and e['kind'] in ('uuid', 'gpu-sha256', 'ave-crc'):
            match[(e['kind'], e['file'], e['name'])].add(e['value'])
    out = set()
    for key, vals in have.items():
        if key in match and vals <= match[key]:
            kind, path, name = key
            out.add((path, name[len('Apple GFX '):] if name.startswith('Apple GFX ') else name))
    return out


# aura's C handoff sources and the version mentions aura_handoff_classes() sorts (the handoff rule's own regex).
AURA_HANDOFF_C = ('src/kboot_gpu.c', 'src/kboot_display_handoff.c', 'src/kboot.c')
AURA_HANDOFF_TOKEN = r'\b(V\d+_\d+(?:_\d+)?|\d\dG\d+|2\d[A-C]\d{3,4})\b'
AURA_HANDOFF_AREA = 'aura: GPU / display handoffs'
AURA_OS_AREA = 'aura: OS firmware version table'
# aura fw_versions rows whose iBoot string no restore image gives (checked 2026-12-09): no full restore image was
# published, and the OTA either has an encrypted iBoot or is no longer offered. Their string is read on a running Mac.
AURA_NO_IMAGE = {
    'V11_0': 'shipped preinstalled (20A2411); no restore image in the public list',
    'V12_0': 'never released as a restore image (12.0.1 was the first)',
    'V12_6_8': 'security update, OTA only; Apple no longer offers the OTA',
    'V12_7_1': 'security update, OTA only; Apple no longer offers the OTA',
    'V13_6_1': 'security update, OTA only; Apple no longer offers the OTA',
    'V14_7': 'OTA only (23H124) and its iBoot image is encrypted',
    'V14_8_3': 'OTA only (23J220) and its iBoot image is encrypted',
}
AURA_GATE_FOLD = ('a version gate in aura (switch case, comparison or a profile\'s admitted release): behaviour '
                  'chosen per release; the release it names is')
AURA_GATE = ('a version gate in aura (switch case, comparison or a profile\'s admitted release): behaviour '
             'chosen per release, not a value a restore image holds')



# (area, root, path regex, line regex (group 1 = symbol), status for an unbound match, owner/reason, input).
RULES = [
    ('GPU table model: allocation sizes, version words, secondary kind', 'linux',
     r'drivers/gpu/drm/asahi/.*\.rs$',
     r'const (\w*(?:ALLOCATION_SIZES|VERSION_WORD|SECONDARY_KIND|INTERFACE_VERSION)\w*)\b(?!: usize)',
     'COMPUTED', f'{OWNER}: add the build to gpu-fw-facts.json (kernelcache scan, no debug kit)', 'ipsw'),
    ('GPU table model: InitData field offsets and sizes', 'linux',
     r'drivers/gpu/drm/asahi/(?:g17/fw/m5/initdata|g18/fw/initdata|m5/initdata|g17/fw/initdata/v\w+)\.rs$',
     r'^(?:pub\(crate\) )?const (\w+): usize = 0x',
     'PLANNED', f'{OWNER}: struct stage on the table-model builders (field offsets inside the InitData '
     'objects; the object sizes are already bound through the allocation tables)', 'ipsw'),
    ('GPU struct model: InitData layout version words', 'linux',
     r'drivers/gpu/drm/asahi/g16/fw/initdata\.rs$', r'^pub\(crate\) const (\w+): Layout = Layout \{',
     'COMPUTED', f"{OWNER}: add the GPU's root version word to gpu-fw-facts.json (struct model, kernelcache scan)",
     'ipsw'),
    ('GPU table model: fixed-size firmware objects', 'linux',
     r'drivers/gpu/drm/asahi/g17/fw/initdata/v\w+\.rs$',
     r'(?:struct (\w+)\(pub\(crate\) \[u8; 0x|static_assert!\(size_of::<(\w+)>\(\) == 0x)',
     'PLANNED', f'{OWNER}: struct stage; these are field layouts inside HW_DATA, POLICY and REGION_C, '
     'not allocation sizes', 'ipsw'),
    ('GPU struct model: per-version fields (#[ver])', 'linux',
     r'drivers/gpu/drm/asahi/.*\.rs$', r'(#\[ver\()',
     'PLANNED', f'{OWNER}: struct stage (shift runs) -> generated field layouts', 'ipsw'),
    ('GPU G14 27.2 runtime: firmware record offsets and sizes', 'linux',
     r'drivers/gpu/drm/asahi/(?:g14_v27_2(?:_abi|_render)?|gpu/v27_2)\.rs$',
     r'^\s*(?:pub\(crate\) )?const ([A-Z][A-Z0-9_]+): (?:usize|u64|u32|u16|u8) = 0x[0-9a-fA-F_]+;',
     'PLANNED', f'{OWNER}: struct stage on the 27.2 G14 kext (kernelcache), then bind these offsets', 'ipsw'),
    # Decimal firmware-side values in the same files: ring and channel indices, ring geometry, command and stream
    # opcodes, register-list and stamp layouts, aux P-state table layout and InitData controller words. Driver
    # policy (timeouts, retries, quarantine limit, pool size, test-only constants) is left out on purpose.
    ('GPU G14 27.2 runtime: firmware-side decimal values', 'linux',
     r'drivers/gpu/drm/asahi/(?:g14_v27_2(?:_abi|_render)?|gpu/v27_2)\.rs$',
     r'^\s*(?:pub\(crate\) )?const (COMPUTE|PRIORITY_GROUP|PRIORITY_ROW|RENDER_GROUP|TILER|FRAGMENT|EVENT_RING|LOG_RINGS|TRACE_RING|STATISTICS_RING|TRACE_RECORDS|RING_RECORDS|FILTER_STAGES|ALARM_ENABLE|GROW_REPLY|RENDER_STAMP_PAIR|COMPUTE_QUEUE_INDEX|EVENT_SLOTS|COMPUTE_COMMAND|START_COMPUTE|TIMESTAMP|FINISH_COMPUTE|WORD_OP_BYTES|REGISTER_LIST_ENTRIES|REGISTER_WRITE_BYTES|PARAMETERS_UNK_58|AUX_PSTATE_ROWS|AUX_PSTATE_LANES|AUX_PSTATE_TOP|AUX_PSTATE_CAP|AUX_PSTATE_FREQUENCY): (?:usize|u64|u32|u16|u8) = [0-9][0-9_]*;',
     'PLANNED', f'{OWNER}: struct stage on the 27.2 G14 kext (kernelcache), then bind these values', 'ipsw'),
    ('GPU identity: qualified firmware builds', 'linux',
     r'drivers/gpu/drm/asahi/(hw/t\d{4}\.rs|g1\d/hw\.rs)$',
     r'"(?:Apple GFX )?(\d\d[A-Z]\d+\w* (?:for T\d{4}|G1\d[A-Z] \(|\()[^"]*)"',
     'COMPUTED', f'{OWNER}: identity stage emits the key; admitting it is a hardware-row call', 'ipsw'),
    ('GPU classic (g16) loaded-image behaviour per build (segment flags, start, PPL words, power byte)', 'linux',
     r'drivers/gpu/drm/asahi/g16/hw\.rs$', r'const (\w+): FwLayout = FwLayout \{',
     'PLANNED', f'{OWNER}: the sizes and segment VAs are bound by gpu-image-check.py (own rows); the rest is '
     'firmware behaviour, from the image\'s start path', 'ipsw'),
    ('DCP / PMP firmware image UUIDs', 'linux',
     r'(include/linux/soc/apple/display\.h|drivers/soc/apple/display-gate\.c|drivers/gpu/drm/apple/.*\.[ch])$',
     r'(?:#define (\w*UUID\w*)\s+|\bchar (\w*uuid\w*)\[\] __initconst = )"',
     'COMPUTED', f'{OWNER}: identity stage emits the key; admitting it is a hardware-row call', 'ipsw'),
    ('DCP method tables', 'linux', r'drivers/gpu/drm/apple/[\w-]+\.(?:c|h|inc)$',
     r'static const struct dcp_method_entry (\w+)\[',
     'COMPUTED', f'{OWNER}: DCP stage on that release\'s kernelcache, then add the interface to dcp-fw-facts.json', 'ipsw'),
    ('DCP firmware interface versions', 'linux', r'drivers/gpu/drm/apple/version_utils\.h$',
     r'\b(DCP_FIRMWARE_V_\w+)\b\s*[,=]',
     'CANNOT', 'a driver backend label: dcp_check_firmware_version() picks it in code per SoC and handoff; '
     'dcp-fw-gen.py --labels binds it once its backend has a method table bound to an interface of its release',
     'none'),
    ('AVE firmware build keys', 'linux', r'drivers/media/platform/apple/ave/ave\.h$',
     r'#define (AVE_FW_TEXT_CRC_\w+)\b',
     'COMPUTED', f'{OWNER}: add the build to ave-fw-facts.json', 'ipsw'),
    ('AVE fixed preload sizes and CRCs', 'linux', r'drivers/media/platform/apple/ave/ave-drv\.c$',
     r'struct ave_variant (' + '|'.join(module('ave-fw-gen').FIXED_PRELOADS.values()) + r')\s*=',
     'COMPUTED', f'{OWNER}: add the build to ave-fw-facts.json', 'ipsw'),
    ('AVE command layouts', 'linux', r'drivers/media/platform/apple/ave/ave-layout\.c$',
     r'(?:static )?const struct \w+ (\w+)\s*=',
     'PLANNED', f'{OWNER}: AVE field-offset stage on the encoder kext as shipped in the kernelcache', 'ipsw'),
    ('ANE code pins and preload windows', 'linux', r'drivers/accel/ane/ane_fw_platform\.c$',
     r'static const u8 (ane_\w+_code_\w+)\[\]',
     'COMPUTED', f'{OWNER}: add the build to ane-fw-facts.json', 'ipsw'),
    ('ANE H16 preload identity rules', 'linux', r'drivers/accel/ane/ane_h1\d_boot_data\.h$',
     r'static const struct ane_h1\d_preload_rule (\w+)\s*=',
     'COMPUTED', f'{OWNER}: H16 preload stage (iBoot-filled ranges zeroed); add the rule to ane-h16-preload-facts.json', 'ipsw'),
    ('ANE staged-loader image pins (13.5 stub)', 'linux', r'drivers/accel/ane/ane_fw_validate\.h$',
     r'static const struct ane_fw_image (\w+)\s*=',
     'COMPUTED', f'{OWNER}: add the image to ane-legacy-facts.json (ane-pin-check.py)', 'ipsw'),
    ('ISP firmware interface versions', 'linux', r'drivers/media/platform/apple/isp/isp-drv\.h$',
     r'\b(ISP_FIRMWARE_V_(?!UNKNOWN\b)\w+)\b\s*[,=]',
     'COMPUTED', f'{OWNER}: add the release to isp-fw-facts.json (its camera driver\'s set-file-load size)', 'ipsw'),
    ('Sleep: shared M2 Pro and Max power-word locations', 'linux', r'drivers/soc/apple/sleep-t6020-tables\.h$',
     r'^static const struct t6020_ps_word (t6020_ps_words)\[\]',
     'COMPUTED', f'{OWNER}: check the four banks against sleep-adt.json, excluding order and power flags', 'ipsw'),
    ('GPU firmware 27.2 register tables', 'linux', r'drivers/gpu/drm/asahi/hw/t\w+\.rs$',
     r'const (REGISTERS_V27_2\w*): &\[RegisterV27_2\]',
     'COMPUTED', f'{OWNER}: SGX-relative, physical and host-placed SGX slots bound by '
     'gpu-regslot-check.py; only the active MCC set comes from the ADT at boot (live)', 'ipsw'),
    ('Sleep: PMGR power-state lists', 'linux', r'drivers/soc/apple/sleep(?:-t\d+[\w-]*)?\.[ch]$',
     r'^static const u32 (t\d+\w*_ps\w*_all)\[\]',
     'PLANNED', f'{OWNER}: bind in sleep-adt-check.py (add the SoC\'s boards to sleep-adt.json) or sleep-dt-check.py',
     'ipsw'),
    ('Sleep: M2 memory controllers', 'linux', r'drivers/soc/apple/sleep-t(?:8112|6020)\.h$',
     r'^#define (T8112_MCC_(?:PLANES_BASE|PLANE_STRIDE|NPLANES)|T602[01]_AMCC_PLANES|T6021_MCC(?:3|_STRIDE|_EXTRA))\b',
     'COMPUTED', f'{OWNER}: check the controller and error-handler windows in sleep-dt-check.py', 'ipsw'),
    ('Sleep: named PMGR power-state words', 'linux', r'drivers/soc/apple/sleep-t\d+\w*\.h$',
     # not the values written to a word (sleep-dt-check.py VALUES)
     r'^#define (?!T8122_PS_AUTO_IDLE\b|T6030_PS_GPU_AFR_(?:ON|AUTO)\b)(T\d+_(?:PS[A-Z]?|AON)_[A-Z0-9_]+)[ \t]+0x[0-9a-fA-F]+[ \t]*$',
     'PLANNED', f'{OWNER}: bind in sleep-dt-check.py NAMED (DT label ps_<name>), or in sleep-adt-check.py NAMED '
     '(restore-image ADT /arm-io/pmgr devices by name) where the DT has no node', 'ipsw'),
    ('Sleep: named PMGR power-state words', 'linux', r'drivers/soc/apple/sleep-t6040\.h$',
     r'^#define (PS_(?!ACTIVE\b|APCIE_(?:GP|PHY_SW)_CLKGATED\b)[A-Z0-9_]+)[ \t]+0x[0-9a-fA-F]+[ \t]*(?:/\*.*\*/)?$',
     'PLANNED', f'{OWNER}: bind the T6040 block and device name in sleep-adt-check.py NAMED', 'ipsw'),
    ('Sleep: CPU slots and ATC power words', 'linux', r'drivers/soc/apple/sleep-t6040\.h$',
     r'^\s*static const u(?:8|16) (t6040_(?:cluster_first_bit|cluster_slots|cpu_start_first_bit|atc_words|atc_common)|slots)\[',
     'COMPUTED', f'{OWNER}: check the CPU start masks and SOC bank of the restore tree', 'ipsw'),
    ('Sleep: AP wake masks', 'linux', r'drivers/soc/apple/sleep-t6040\.h$',
     r'^static const u32 (t6040_wake_mask)\[',
     'COMPUTED', f'{OWNER}: check all mask words against the PMGR AP wake IDs in sleep-adt.json', 'ipsw'),
    ('Sleep: audio clock capacity', 'linux', r'drivers/soc/apple/sleep-t6020\.h$',
     r'^#define (T6020_NCO_CHANS)\b',
     'COMPUTED', f'{OWNER}: check the NCO channel count against the DT resource in sleep-dt-check.py', 'ipsw'),
    ('Sleep: audio clock layout', 'linux', r'drivers/soc/apple/sleep-t6020\.h$',
     r'^#define (T6020_NCO_(?:COMPATIBLE|REGSIZE|STRIDE|CTRL|DIV|INC[12]|ACCINIT|CTRL_EN))\b',
     'CANNOT', 'Linux device match and register layout, checked against the DT and clk-apple-nco.c', 'none'),
    ('Sleep / PMGR restore values', 'linux', r'drivers/soc/apple/sleep-t\d+\w*\.h$',
     r'^(?:static const(?! u32 t\d+\w*_ps\w*_all\[)|#define)()',
     'CANNOT', 'register values captured from a running macOS; not in the restore image', 'live'),
    (AURA_OS_AREA, 'aura', r'src/firmware\.c$',
     r'\b(V\d+_\d+(?:_\d+)?)\b',
     'COMPUTED', f'{OWNER}: add the release to aura tools/fwabi/firmware-facts.json (its restore image\'s '
     'iBoot string); betas have no public restore image in the sweep', 'ipsw'),
    (AURA_HANDOFF_AREA, 'aura',
     r'(src/kboot_gpu\.c|src/kboot_display_handoff\.c|src/kboot\.c|rust/src/gpu/initdata\.rs)$',
     AURA_HANDOFF_TOKEN,
     'PLANNED', f'{OWNER}: bind the row to a restore-image check in aura tools/fwabi/aura_fw_gen.py; '
     'GPU #[ver] field layouts come from the struct stage',
     'ipsw'),
]


# Sizes and places the driver chooses for its own buffers, and which queues it uses: no restore image holds the value.
# {path: {reason: symbols}}
OWN_PLACE = 'the driver places this in a buffer of its own and hands the firmware its address'
OWN_SIZE = 'the driver\'s own buffer size: room for what it writes, not a size the firmware reads'
OWN_TEST = 'a test buffer size'
OWN_QUEUE = 'which of the firmware\'s queues or priorities the driver uses, or how much it queues'
DRIVER_OWN = {
    'drivers/gpu/drm/asahi/g14_v27_2_abi.rs': {
        OWN_SIZE: ('COMMAND_BUFFER_GRANULE', 'CONTROL_WORD_BYTES', 'VERTEX_STREAM_BYTES', 'FRAGMENT_STREAM_BYTES'),
        OWN_PLACE: ('LATCH_IN_TIMESTAMPS', 'RENDER_STAMP_PAIR'),
        OWN_QUEUE: ('COMPUTE_QUEUE_INDEX',),
        OWN_TEST: ('SLACK', 'POOL_COMMAND_STRIDE', 'POOL_STREAM_STRIDE'),
    },
    'drivers/gpu/drm/asahi/gpu/v27_2.rs': {
        OWN_SIZE: ('COMMAND_STRIDE', 'STREAM_STRIDE'),
        OWN_PLACE: ('QUEUE_RECORDS',),
        OWN_QUEUE: ('PRIORITY_GROUP', 'PRIORITY_ROW', 'RENDER_GROUP', 'QUEUE_CAPACITY'),
    },
    'drivers/gpu/drm/asahi/g14_v27_2_render.rs': {
        OWN_PLACE: ('INITBUF_AT', 'OWN_BARRIER_AT'),
        OWN_SIZE: ('OWN_BARRIER_SIZE',),
    },
    'drivers/gpu/drm/asahi/m5/initdata.rs': {
        OWN_PLACE: ('SECONDARY_EXTRA_VIEW_OFFSET',), OWN_SIZE: ('HW_DATA_BUNDLE_MIN_ALLOC',)},
    'drivers/gpu/drm/asahi/g17/fw/m5/initdata.rs': {
        OWN_PLACE: ('SECONDARY_EXTRA_VIEW_OFFSET',), OWN_SIZE: ('HW_DATA_BUNDLE_MIN_ALLOC',)},
    'drivers/gpu/drm/asahi/g18/fw/initdata.rs': {
        OWN_PLACE: ('SECONDARY_EXTRA_VIEW_OFFSET',), OWN_SIZE: ('HW_DATA_BUNDLE_MIN_ALLOC', 'HW_DATA_BUNDLE_SIZE')},
}

IMAGE_AREA = 'GPU loaded-image sizes and segment VAs (per driver block)'


def join_rows(root):
    """One MT7932 image table, including the shared 27.2 image."""
    join = module('mt7932-join-gen')
    directory = root / join.DRIVER
    firmware = (directory / 'firmware.h').read_text()
    try:
        join.check(json.loads(join.FACTS.read_text()), (directory / 'protocol.h').read_text(), firmware)
    except ValueError as error:
        status, note = 'COMPUTED', str(error)
    else:
        status, note = 'GENERATED', 'bound by mt7932-join-gen.py'
    lines = [i for i, line in enumerate(firmware.splitlines(), 1) if 'mt7932_join_length(' in line]
    return [{'area': 'MT7932 station request', 'repo': 'linux', 'path': f'{join.DRIVER}/firmware.h',
             'symbol': 'mt7932_join_length', 'lines': lines, 'input': 'ipsw', 'status': status, 'note': note}]


def pmp_rows(root):
    """Report each explicit sleep range under its own driver profile."""
    pmp = module('pmp-window-check')
    src, trees = pmp.sources(root)
    _, bound = pmp.check(src, trees, json.loads(pmp.FACTS.read_text()))
    rows = []
    for name, line, _ in pmp.profiles(src):
        done = name in bound
        rows.append({'area': 'PMP SRAM keep windows', 'repo': 'linux', 'path': pmp.DRIVER,
                     'symbol': name, 'lines': [line], 'input': 'ipsw',
                     'status': 'GENERATED' if done else 'COMPUTED',
                     'note': 'bound by pmp-window-check.py' if done else
                     f'{OWNER}: compare the fallback with the PMP data window for each release'})
    return rows


def mt7932_config_row(root):
    cfg = module('mt7932-config-gen')
    src = (root / cfg.DRIVER).read_text()
    try:
        cfg.check(src, json.loads(cfg.FACTS.read_text()))
    except ValueError as error:
        status, note = 'COMPUTED', str(error)
    else:
        status, note = 'GENERATED', 'bound by mt7932-config-gen.py'
    lines = [n for n, line in enumerate(src.splitlines(), 1)
             if 'config-original.bin' in line and 'mt_request_input' in line]
    return {'area': 'MT7932 configuration', 'repo': 'linux', 'path': cfg.DRIVER,
            'symbol': 'mt_stock_config', 'lines': lines, 'input': 'ipsw', 'status': status, 'note': note}


def image_rows():
    """One row per driver block with a hand-written text_size; GENERATED when gpu-image-check.py binds it."""
    chk = module('gpu-image-check')
    bound = {(p, l) for p, l, *_ in chk.BINDINGS}
    rows = []
    asahi = ROOT / 'drivers/gpu/drm/asahi'
    for path, locs, line in chk.sites(asahi):
        if any((path, l) in chk.IGNORE for l in locs):
            continue
        done = any((path, l) in bound for l in locs)
        loc = locs[-1]
        rows.append({'area': IMAGE_AREA, 'repo': 'linux', 'path': f'drivers/gpu/drm/asahi/{path}',
                     'symbol': loc.strip('"'), 'lines': [line],
                     'status': 'GENERATED' if done else 'COMPUTED', 'input': 'ipsw',
                     'note': 'bound by a generator --check' if done else
                     f'{OWNER}: bind it in gpu-image-check.py (gpu-fw-images.json has every image)'})
    return rows


def files(root):
    out = subprocess.run(['git', '-C', str(root), 'ls-files'], capture_output=True, text=True, check=True).stdout
    return out.split()


def aura_module(aura):
    """aura's tools/fwabi/aura_fw_gen.py and its facts, or (None, None) when the checkout has no checker."""
    gen, facts = aura / 'tools/fwabi/aura_fw_gen.py', aura / 'tools/fwabi/firmware-facts.json'
    if not gen.exists() or not facts.exists():
        return None, None
    spec = importlib.util.spec_from_file_location('aura_fw_gen', gen)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m, m.load(facts)


def aura_generated(aura):
    """(path, enum symbol) of each aura fw_versions row whose release aura_fw_gen.py checks against a
    restore image: the row's release is in firmware-facts.json, so its iBoot string must equal the image's."""
    m, data = aura_module(aura)
    if not m:
        return set()
    source = (aura / 'src/firmware.c').read_text()
    vers, _, _ = m.rows(source)
    errors, _, _ = m.check(data, source)
    if errors:
        return set()
    released = {r['release'] for r in data['os_releases']}
    enums = {sym for sym, name, *_ in vers if name in released}
    return {('src/firmware.c', sym) for sym in enums}


def aura_handoff_classes(aura):
    """{path: {(line, symbol): class}} for the version mentions of aura's handoff sources (C files only).

    A mention in a comment or in a call's string argument (log text) is no table entry: it has no class and the
    inventory drops it. A mention in an initializer is 'pin' when that initializer holds a DCP image pin whose
    release aura_fw_gen.py's DCP check proves against the restore images, or is a two-image GPU build row its
    GPU digest check proves (and that check passes), else 'data'.
    A bare release in an initializer that holds no image value (no pin, no UUID string) only selects which
    releases a profile admits; it is 'gate' too, like any other mention: code that picks behaviour per release
    (a switch case, a comparison), which no restore image holds. A profile's .name string is a label and is
    dropped. Returns None when the checkout has no checker with these helpers."""
    m, data = aura_module(aura)
    need = ('c_strip', 'literal_sites', 'enclosing', 'pin_sites', 'dcp_check', 'rows', 'DCP_SOURCES')
    if not m or not all(hasattr(m, n) for n in need):
        return None
    sources = {p: (aura / p).read_text() for p in AURA_HANDOFF_C if (aura / p).exists()}
    try:
        vers, _, _ = m.rows((aura / 'src/firmware.c').read_text())
    except AssertionError:
        vers = []
    dcp = {p: s for p, s in sources.items() if p in m.DCP_SOURCES}
    errors, _, _ = m.dcp_check(data, dcp, vers)
    out = {}
    for path, source in sources.items():
        text = m.c_strip(source)
        lits = m.literal_sites(text)
        masked = list(text)
        for a, b, _ in lits:
            masked[a + 1:b - 1] = ' ' * (b - a - 2)
        masked = re.sub(r'(?m)^[ \t]*#.*$', lambda x: ' ' * len(x[0]), ''.join(masked))
        starts = [0]
        for i, c in enumerate(text):
            if c == '\n':
                starts.append(i + 1)
        pins = []
        if path in dcp and not errors:
            pins = [(line, rel) for line, _, rel, why in m.pin_sites(source) if why and rel]
        if path == getattr(m, 'GPU_DIGEST_SOURCE', None) and hasattr(m, 'gpu_digest_check'):
            gerr, grows = m.gpu_digest_check(data, source)
            if not gerr:
                pins += [(line, {build}) for line, build in grows]
        classes = {}
        for x in re.finditer(AURA_HANDOFF_TOKEN, text):
            pos, sym = x.start(), x[1]
            line = text.count('\n', 0, pos) + 1
            lit = next(((a, b) for a, b, _ in lits if a < pos < b), None)
            brace = m.enclosing(masked, pos, '{', '}')
            paren = m.enclosing(masked, pos, '(', ')')
            if lit and paren > brace:
                continue                        # log text: a string argument of a call
            before = masked[:brace].rstrip() if brace >= 0 else ''
            init = brace >= 0 and paren < brace and before[-1:] in ('=', '{', ',')
            if lit and not init:
                continue
            if lit and re.search(r'\.name\s*=\s*$', masked[max(0, lit[0] - 64):lit[0]]):
                continue                        # a profile's name: a label, not a value
            if not init:
                cls = 'gate'
            else:
                depth, j = 1, brace + 1
                while j < len(masked) and depth:
                    depth += {'{': 1, '}': -1}.get(masked[j], 0)
                    j += 1
                first, last = masked.count('\n', 0, brace) + 1, masked.count('\n', 0, j) + 1
                checked = any(first <= pl <= last and sym in rel for pl, rel in pins)
                # a bare release in an initializer that pins no image selects which releases a profile admits:
                # behaviour like a gate (admitting a release is a hardware-row call), no restore-image value
                holds = any(first <= pl <= last for pl, _ in pins) or any(
                    brace < a < j and re.fullmatch(r'[0-9A-Fa-f-]{36}', body) for a, _, body in lits)
                cls = 'pin' if checked else 'data' if lit or holds else 'gate'
            prev = classes.get((line, sym))
            if prev is None or (prev, cls) in (('data', 'pin'), ('gate', 'data'), ('gate', 'pin')):
                classes[(line, sym)] = cls
        out[path] = classes
    return out


def scan(roots):
    syms, paths = generated()
    swept = sweep_bound()   # names only the sweep knows (e.g. unnamed constants) match no row and are ignored
    aura_syms = aura_generated(roots['aura']) if roots.get('aura') else set()
    handoff = aura_handoff_classes(roots['aura']) if roots.get('aura') else None
    # aura C sources are read without comments (aura's own c_strip keeps line numbers): a release named only in a
    # comment ("no V27_0_1 exists") is no table row
    strip = getattr(aura_module(roots['aura'])[0], 'c_strip', None) if roots.get('aura') else None
    rows = []
    listing = {k: files(v) for k, v in roots.items() if v}
    claimed = set()
    for area, which, path_re, line_re, status, owner, source in RULES:
        if which not in listing:
            continue
        hits = defaultdict(list)
        for path in listing[which]:
            if not re.search(path_re, path):
                continue
            try:
                text = (roots[which] / path).read_text(errors='replace')
                if which == 'aura' and strip and path.endswith(('.c', '.h')):
                    text = strip(text)
            except (IsADirectoryError, FileNotFoundError):
                continue
            for n, line in enumerate(text.splitlines(), 1):
                for m in re.finditer(line_re, line):
                    sym = next((g for g in m.groups() if g is not None), '')
                    if not sym and (which, path, n) in claimed:
                        continue
                    if sym:
                        claimed.add((which, path, n))
                    cls = None
                    if area == AURA_HANDOFF_AREA and handoff is not None and path in handoff:
                        cls = handoff[path].get((n, sym))
                        if cls is None:
                            continue            # a comment or log text, not a table entry
                    hits[(path, sym, cls)].append(n)
        for (path, sym, cls), lines in sorted(hits.items(), key=lambda kv: (kv[0][0], kv[0][1], kv[0][2] or '')):
            sym = sym or f'{len(lines)} values'
            done = ((which == 'linux' and ((path, sym) in syms or (path, sym) in swept or path in paths))
                    or (which == 'aura' and (path, sym) in aura_syms) or cls == 'pin')
            st, note, inp = ('GENERATED', 'bound by a generator --check', source) if done else (status, owner, source)
            if cls == 'gate':
                st, note, inp = 'CANNOT', AURA_GATE, 'none'
            if area == AURA_OS_AREA and not done and sym in AURA_NO_IMAGE:
                st, note, inp = 'CANNOT', f'iBoot string read on a running Mac: {AURA_NO_IMAGE[sym]}', 'live'
            own = next((why for why, names in DRIVER_OWN.get(path, {}).items() if which == 'linux' and sym in names), None)
            if own and not done:
                st, note, inp = 'CANNOT', own, 'none'
            rows.append({'area': area, 'repo': which, 'path': path, 'symbol': sym, 'lines': lines,
                         'status': st, 'input': inp, 'note': note})
    fold_gates(rows)
    if 'linux' in listing:
        rows.append(mt7932_config_row(roots['linux']))
        rows += image_rows()
        rows += pmp_rows(roots['linux'])
        rows += join_rows(roots['linux'])
    return rows


def fold_gates(rows):
    """An aura version gate names a release of src/firmware.c. The gate stays CANNOT (behaviour, no
    generator checks it); its note adds the status of the release it names, so a reader sees whether
    that release is generated. A gate on a release with no definition row keeps its plain reason."""
    defs = {r['symbol']: r for r in rows if r['area'] == AURA_OS_AREA and r['path'] == 'src/firmware.c'}
    for r in rows:
        d = defs.get(r['symbol']) if r['note'] == AURA_GATE else None
        if d is not None:
            r['note'] = f"{AURA_GATE_FOLD} {d['status']} at src/firmware.c:{d['lines'][0]}"


def render(rows, refs):
    out = ['# Firmware-version-dependent tables: inventory', '',
           'Generated by `tools/aurora-fwabi/inventory.py` on ' + ', '.join(f'{k} {v}' for k, v in refs.items()) + '.',
           'GENERATED = a generator --check proves it equal to the computed facts; COMPUTED = fwabi computes it, '
           'the driver still carries a hand copy; PLANNED = no stage yet (owner given); CANNOT = not in a '
           'restore image (reason given).', '']
    total = defaultdict(int)
    for r in rows:
        total[r['status']] += 1
    out.append('| status | entries |')
    out.append('|---|---|')
    for s in ('GENERATED', 'COMPUTED', 'PLANNED', 'CANNOT'):
        out.append(f'| {s} | {total[s]} |')
    out.append('')
    inputs = defaultdict(int)
    for r in rows:
        inputs[r['input']] += 1
    out += ['| input | entries |', '|---|---|',
            f"| restore image alone (ipsw) | {inputs['ipsw']} |",
            f"| needs the build's debug kit (kdk) | {inputs['kdk']} |",
            f"| running machine only (live) | {inputs['live']} |",
            f"| none: behaviour, not a firmware value | {inputs['none']} |", '',
            f"Coverage: generated {total['GENERATED']}/{len(rows)}, IPSW-only {inputs['ipsw']}/{len(rows)}.", '']
    by_area = defaultdict(list)
    for r in rows:
        by_area[r['area']].append(r)
    for area, rs in by_area.items():
        out += [f'## {area}', '', '| where | symbol | status | owner / reason |', '|---|---|---|---|']
        for r in rs:
            ln = r['lines']
            where = f"{r['repo']}:{r['path']}:{ln[0]}" + (f' (+{len(ln) - 1})' if len(ln) > 1 else '')
            out.append(f"| `{where}` | `{r['symbol']}` | {r['status']} | {r['note']} |")
        out.append('')
    return '\n'.join(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--aura', type=Path, help='an aura checkout (adds the aura rows)')
    ap.add_argument('--out', type=Path, help='write the inventory here instead of printing it')
    a = ap.parse_args()
    roots = {'linux': ROOT, 'aura': a.aura}
    refs = {k: subprocess.run(['git', '-C', str(v), 'rev-parse', '--short=12', 'HEAD'],
                              capture_output=True, text=True).stdout.strip() for k, v in roots.items() if v}
    text = render(scan(roots), refs)
    if a.out:
        a.out.write_text(text + '\n')
    else:
        print(text)
    return 0


if __name__ == '__main__':
    sys.exit(main())
