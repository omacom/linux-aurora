#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""The classic GPU firmware structs' #[ver] fields must match the kext and firmware facts.

Control: gpu-ver-layout-check.py passes on the tree, binds fw/workqueue.rs, fw/microseq.rs,
fw/vertex.rs, fw/fragment.rs, fw/compute.rs, fw/event.rs, fw/channels.rs and fw/initdata.rs, and needs QueueInfo's
unk_84_0 gate, the microseq op gates, the Run* command gates and the channel gates. Mutations prove
it reads both sides. Each of these must fail:
- a narrower gate; a gate removed (also a Run* gate that only a pointer load proves);
- a G14X-only gate change (only the G14X firmware facts see it);
- a wider field (in a kext object and in a firmware op);
- an access no field starts (kext and firmware); a pointer load onto scalar fields;
- a Default-impl statement gate that differs from its field's gate;
- a removed enum-variant gate; a const arm that overlaps the other arm;
- an init-data gate, version const or pointer gate that moves the fields after it;
- a per-version pad that applies to another version; a ring stride the layout does not give;
- a kext access to the listed tail field; a stale UNMATCHED entry;
- a missing instantiated combination.

Usage: tools/aurora-fwabi/gpu-ver-layout-check-tests.py [--mutation NAME]
"""
import argparse
import importlib.util
import json
import shutil
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('chk', ROOT / 'tools/aurora-fwabi/gpu-ver-layout-check.py')
chk = importlib.util.module_from_spec(spec)
spec.loader.exec_module(chk)

WQ = 'drivers/gpu/drm/asahi/fw/workqueue.rs'
MS = 'drivers/gpu/drm/asahi/fw/microseq.rs'
VX = 'drivers/gpu/drm/asahi/fw/vertex.rs'
EV = 'drivers/gpu/drm/asahi/fw/event.rs'
EV_STMT = '            #[ver(V >= V13_0B4)]\n            s.unk_buf ='
CH = 'drivers/gpu/drm/asahi/fw/channels.rs'
CH_VARIANT = '    #[ver(V >= V13_3)]\n    Unk0d('
CH_ARM = '    #[ver(V >= V13_2 && G == G14)]\n    {\n        0x3c'
CH_PAD = '    #[ver(V >= V13_2 && G == G14)]\n    pub(crate) __pad: Pad<0x2b>,'
RV_GATE = '        #[ver(V >= V13_0B4)]\n        pub(crate) counter: U64,\n\n        pub(crate) vm_slot: u32,\n'
FC_GATE = '    #[ver(V < V13_0B4)]\n    pub(crate) unk_18: u32,\n    pub(crate) job_params2:'
SV_G14X = "    pub(crate) job_params1: Option<GpuWeakPointer<vertex::raw::JobParameters1::ver<'a>>>,\n" \
          '    #[ver(G >= G14X)]\n'
SV_GATE = '    #[ver(V >= V13_0B4)]\n    pub(crate) counter: U64,\n\n    #[ver(V >= V13_0B4)]\n' \
          '    pub(crate) notifier_buf: GpuWeakPointer<Array<0x8, u8>>,\n\n    pub(crate) unk_178'
GATE = '        #[ver(V >= V13_2 && G < G14X)]\n        pub(crate) unk_84_0: u32,\n'
BF = 'drivers/gpu/drm/asahi/fw/buffer.rs'
BF_INFO = '#[ver(V < V13_0B4 || G >= G14X)]\n        pub(crate) unk_1c'
BF_SCENE = '#[ver(V >= V13_3)]\n        pub(crate) unk_28'
DB = 'drivers/gpu/drm/asahi/buffer.rs'
DB_INFO = '#[ver(V < V13_0B4 || G >= G14X)]\n                    unk_1c: 0x0,'
ID = 'drivers/gpu/drm/asahi/fw/initdata.rs'
ID_A = '#[ver(V >= V13_0B4)]\n        pub(crate) clocks_per_period_2'
ID_ROOT = '#[ver(V >= V13_0B4)]\n        pub(crate) ver_info'
ID_PTR = '#[ver(G < G14X)]\n        pub(crate) unkptr_1c0'
ID_IO = '#[ver(V >= V13_5)]\n        {\n            0x19'
ID_CORES = '#[ver(G >= G14X)]\n        {\n            16'
# name -> (file, old, new)
SOURCE_MUTATIONS = {
    'hand-gate': (WQ, GATE, GATE.replace('G < G14X', 'G < G14')),
    'hand-no-gate': (WQ, GATE, '        pub(crate) unk_84_0: u32,\n'),
    'hand-width': (WQ, '        pub(crate) unk_8c: u32,\n', '        pub(crate) unk_8c: u64,\n'),
    'op-no-gate': (MS, FC_GATE, FC_GATE.replace('    #[ver(V < V13_0B4)]\n', '')),
    'op-gate': (MS, SV_GATE, SV_GATE.replace('V >= V13_0B4)]\n    pub(crate) counter', 'G >= G14)]\n    pub(crate) counter')),
    'op-g14x': (MS, SV_G14X, SV_G14X.replace('G >= G14X', 'G >= G14X && V < V13_5')),
    'op-width': (MS, '    pub(crate) buffer_slot: u32,\n    pub(crate) unk_44: u32,\n',
                 '    pub(crate) buffer_slot: u32,\n    pub(crate) unk_44: U64,\n'),
    'enum-variant-gate': (CH, CH_VARIANT, '    Unk0d('),
    'const-arm': (CH, CH_ARM, CH_ARM.replace('G == G14', 'G >= G14')),
    'dup-pad-gate': (CH, CH_PAD, CH_PAD.replace('V >= V13_2 && G == G14', 'G == G14')),
    'initdata-hwdata-gate': (ID, ID_A, ID_A.replace('V13_0B4', 'V13_3 && G < G14X')),
    'initdata-root-gate': (ID, ID_ROOT, ID_ROOT.replace('V >= V13_0B4', 'G >= G14X')),
    'initdata-ptr-gate': (ID, ID_PTR, ID_PTR.replace('G < G14X', 'G < G14')),
    'initdata-io-count': (ID, ID_IO, ID_IO.replace('0x19', '0x18')),
    'initdata-cores': (ID, ID_CORES, ID_CORES.replace('16', '12')),
    'stmt-gate': (EV, EV_STMT, EV_STMT.replace('V13_0B4', 'V13_3')),
    'buffer-info-gate': (BF, BF_INFO, BF_INFO.replace('G >= G14X', 'G >= G14')),
    'buffer-scene-gate': (BF, BF_SCENE, BF_SCENE.replace('V13_3', 'V13_0B4 && G < G14X')),
    'driver-gate': (DB, DB_INFO, DB_INFO.replace('V13_0B4', 'V13_3')),
    'run-no-gate': (VX, RV_GATE, RV_GATE.replace('        #[ver(V >= V13_0B4)]\n', '', 1)),
}


def access(facts, combo, off, width, obj='QueueInfo', kind='st'):
    facts['objects'][obj][combo]['access'].append([hex(off), width, kind])


FACT_MUTATIONS = {
    'fact-access': lambda f: access(f, 'G13 V12_3', 0x3, 4),
    'fact-tail-stored': lambda f: access(f, 'G13 V13_5', 0xb4, 4),
    'fact-op-access': lambda f: access(f, 'G13 V12_3', 0x2, 4, 'microseq::StartCompute', 'ld'),
    'fact-ring-size': lambda f: f['objects']['channels::StatsMsg']['G13 V12_3'].__setitem__('size', '0x40'),
    'fact-ptr-scalar': lambda f: access(f, 'G13 V12_3', 0x4, 8, 'vertex::RunVertex', 'ptr'),
    'fact-unmatched-stale': lambda f: [c['access'].remove(a) for c in f['objects']['microseq::FinalizeCompute'].values()
                                       for a in list(c['access']) if a[0] == '0x5d'],
    'fact-initdata-root': lambda f: access(f, 'G13 V13_5', 0x14, 8, 'initdata::InitData', 'ptr'),
    'fact-combo': lambda f: f.__setitem__('combos', [c for c in f['combos'] if c['gen'] != 'G14X']),
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mutation', choices=sorted(SOURCE_MUTATIONS | FACT_MUTATIONS))
    a = ap.parse_args()
    facts = json.loads((ROOT / chk.FACTS).read_text())
    root, tmp = ROOT, None
    if a.mutation in FACT_MUTATIONS:
        FACT_MUTATIONS[a.mutation](facts)
    if a.mutation in SOURCE_MUTATIONS:
        rel, old, new = SOURCE_MUTATIONS[a.mutation]
        tmp = tempfile.TemporaryDirectory()
        root = Path(tmp.name)
        shutil.copytree(ROOT / chk.FW, root / chk.FW)
        (root / chk.MACRO).parent.mkdir(parents=True)
        shutil.copy(ROOT / chk.MACRO, root / chk.MACRO)
        for rel_extra in chk.EXTRA + [f'drivers/gpu/drm/asahi/{p}' for p in chk.DRIVER_FILES]:
            (root / rel_extra).parent.mkdir(parents=True, exist_ok=True)
            shutil.copy(ROOT / rel_extra, root / rel_extra)
        path = root / rel
        text = path.read_text()
        assert text.count(old) == 1, f'mutation {a.mutation} did not apply'
        path.write_text(text.replace(old, new))
    errors, n, proven = chk.check(root, facts)
    print('\n'.join(errors))
    assert not errors, 'the classic GPU firmware structs differ from the kext/firmware facts'
    assert n >= 6243, f'only {n} kext/firmware accesses checked'
    assert proven >= 173, f'only {proven} #[ver] gates needed by the facts'
    bound = chk.bindings(root)
    for rs in ('workqueue', 'microseq', 'vertex', 'fragment', 'compute', 'event', 'channels', 'initdata'):
        assert (f'fw/{rs}.rs', '#[ver(') in bound, bound
    for rs in chk.DRIVER_FILES:
        assert (rs, '#[ver(') in bound, bound
    gens, vers, combos = chk.agx_versions(ROOT)
    assert len(combos) == 5 and ('G14X', 'V13_5') in combos, combos
    print(f'PASS: {n} kext/firmware accesses, {proven} gates needed; {len(bound)} files bound')
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except AssertionError as e:
        tb = e.__traceback__
        while tb.tb_next:
            tb = tb.tb_next
        print(f'FAIL line {tb.tb_lineno} ({Path(tb.tb_frame.f_code.co_filename).name}): {e}')
        sys.exit(1)
