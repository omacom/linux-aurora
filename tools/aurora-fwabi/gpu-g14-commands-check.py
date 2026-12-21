#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Check the G14 27.2 command layouts in drivers/gpu/drm/asahi/g14_v27_2_abi.rs and g14_v27_2_render.rs against
drivers/gpu/drm/asahi/gpu-g14-commands.json.

The facts list, for the G14G and G14X macOS 27.2 GPU drivers, the command type and the fields the driver stores to in
its compute, vertex and fragment commands, the G14G job parameters, and the G14X register lists. This check proves:

  TYPE       COMPUTE_COMMAND is the compute command's type
  COMPUTE    every member of COMPUTE_G14G and COMPUTE_G14X in MEMBERS lies in a field of the macOS command
  TAIL       each G14G compute field from job_parameters2 on is COMPUTE_G14X_TAIL bytes later in the G14X command
  PARAMETERS COMPUTE_JOB_PARAMETERS1, VERTEX_JOB_PARAMETERS1, VERTEX_TILING, FRAGMENT_JOB_PARAMETERS1 and _2 are where a
             run of the G14G job parameters begins
  MAPS       each G14G vertex or fragment field that a `shift` run of RENDER_G14X covers is a G14X field where the run
             puts it
  LISTS      the G14X register lists lie at the layouts' offsets, with REGISTER_WRITE_BYTES a write, the address at
             REGISTER_LIST_SELF and the count at REGISTER_LIST_COUNT; compute_registers, G14X_VERTEX_REGISTERS and
             G14X_FRAGMENT_REGISTERS write the same registers in the same order

Usage: tools/aurora-fwabi/gpu-g14-commands-check.py
"""
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DRIVER = ROOT / 'drivers/gpu/drm/asahi'
FACTS = DRIVER / 'gpu-g14-commands.json'
ABI, RENDER = 'g14_v27_2_abi.rs', 'g14_v27_2_render.rs'
COMPUTE = {'G14G': 'COMPUTE_G14G', 'G14X': 'COMPUTE_G14X'}
# (ComputeLayout member, offset from it, width) of the words encode_compute writes or names.
MEMBERS = [('job_parameters2', 0, 4), ('preempt', 0, 8), ('preempt', 8, 8), ('encoder_mask', 0, 4), ('samplers', 0, 8),
           ('samplers', 8, 4), ('samplers', 12, 4), ('job_meta', 0, 8), ('job_meta', 8, 8), ('job_meta', 0x10, 4),
           ('flush_stamps', 0, 4), ('command_time', 0, 8), ('timestamps', 0, 8), ('timestamps', 8, 8),
           ('user_timestamps', 0, 8), ('user_timestamps', 8, 8), ('finish_word', 0, 8), ('latch', 0, 8),
           ('latch', 8, 4), ('start_flag', 0, 4)]
# Constants that name a G14G compute word which MEMBERS reaches through a member: (constant, member, offset from it).
NAMED = [('COMPUTE_USER_TIMESTAMPS', 'user_timestamps', 0), ('COMPUTE_FLUSH_STAMPS', 'flush_stamps', 0),
         ('COMPUTE_SAMPLER_HEAP', 'samplers', 0), ('COMPUTE_SAMPLER_COUNT', 'samplers', 8),
         ('COMPUTE_SAMPLER_MAX', 'samplers', 12)]
PARAMETERS = [(ABI, 'COMPUTE_JOB_PARAMETERS1', 'compute'), (RENDER, 'VERTEX_JOB_PARAMETERS1', 'vertex'),
              (RENDER, 'VERTEX_TILING', 'vertex'), (RENDER, 'FRAGMENT_JOB_PARAMETERS1', 'fragment'),
              (RENDER, 'FRAGMENT_JOB_PARAMETERS2', 'fragment')]
RENDER_LISTS = [('vertex', 'G14X_VERTEX_REGISTERS'), ('fragment', 'G14X_FRAGMENT_REGISTERS')]
LIST = [('REGISTER_WRITE_BYTES', 'stride'), ('REGISTER_LIST_SELF', 'address'), ('REGISTER_LIST_COUNT', 'count')]
REGISTERS = ('CDM_PREEMPT_BUFFER', 'CDM_CONTROL_STREAM_BASE', 'USC_EXEC_BASE_CP', 'CDM_HELPER_PROGRAM',
             'CDM_HELPER_ARGUMENT', 'CDM_HELPER_CONFIG', 'CDM_CONFIG', 'CDM_HELPER_UNK')
BINDINGS = sorted({(ABI, n) for n, *_ in NAMED + LIST} | {(ABI, n) for n in REGISTERS} | {(f, n) for f, n, _ in PARAMETERS} |
                  {(ABI, 'COMPUTE_COMMAND'), (ABI, 'COMPUTE_G14X_TAIL'), (ABI, 'JOB_PARAMETERS2_CDM_CONFIG')})


def die(what):
    raise SystemExit(f'gpu-g14-commands-check: {what}')


def num(v):
    return v if isinstance(v, int) else int(v.replace('_', ''), 0)


class Driver:
    def __init__(self, sources):
        self.text = {p: re.sub(r'//[^\n]*', '', s) for p, s in sources.items()}

    def const(self, name):
        for text in self.text.values():
            m = re.search(rf'const {name}: (?:usize|u32|u64) = (\w+);', text)
            if m:
                return self.value(m[1])
        die(f'no constant {name}')

    def array(self, name):
        m = re.search(rf'const {name}: \[u32; \w+\] = \[(.*?)\];', self.text[ABI], re.S)
        return [num(x) for x in re.findall(r'\w+', m[1])] if m else die(f'no array {name}')

    def block(self, name):
        m = re.search(rf'const {name}: \w+ = \w+ \{{\n(.*?)^\}};', self.text[ABI], re.S | re.M)
        return m[1] if m else die(f'no layout {name}')

    def value(self, text):
        """An integer, a constant, `COMPUTE_G14G.member`, `g14x(x)` or a sum of them."""
        total = 0
        for part in text.split(' + '):
            part = part.strip()
            if m := re.fullmatch(r'g14x\((.*)\)', part):
                total += self.value(m[1]) + self.const('COMPUTE_G14X_TAIL')
            elif m := re.fullmatch(r'(COMPUTE_G14G)\.(\w+)', part):
                total += self.member(m[1], m[2])
            elif re.fullmatch(r'\d\w*', part):
                total += num(part)
            elif re.fullmatch(r'[A-Z]\w*', part):
                total += self.const(part)
            else:
                die(f'cannot read {part!r}')
        return total

    def member(self, block, name):
        m = re.search(rf'\b{name}: ([^,{{]+),', self.block(block))
        return self.value(m[1]) if m else die(f'no {block}.{name}')

    def render(self, command):
        """(list offset, [(start, end, delta)]) of RENDER_G14X.<command>."""
        m = re.search(rf'{command}: RenderCommand \{{(.*?)\n    \}},', self.block('RENDER_G14X'), re.S)
        at = re.search(r'registers: Some\((\w+)\)', m[1])
        runs = re.findall(r'shift\((\w+), (\w+), (\w+)\)', re.search(r'map: &\[(.*?)\]', m[1], re.S)[1])
        return num(at[1]), [tuple(num(x) for x in r) for r in runs]

    def compute_registers(self):
        m = re.search(r'fn compute_registers\(.*?\{(.*?)\n\}', self.text[ABI], re.S)
        out = []
        for name, index in re.findall(r'\(([A-Z]\w*)(?:\[(\d)\])?, ', m[1]):
            out.append(self.array(name)[int(index)] if index else self.const(name))
        return out


def fields(command, key='fields'):
    return [(int(o, 16), w) for o, w in command[key]]


def inside(ff, at, width):
    """A field starts at `at` and holds `width` bytes, or a wider store puts an aligned part of it there."""
    return any(o <= at and at + width <= o + w and (at - o) % width == 0 for o, w in ff)


def check(sources, facts):
    """(errors, number of facts compared)."""
    drv, errors, compared = Driver(sources), [], 0
    cmd = {b['gpu']: b['commands'] for b in facts['builds']}

    def need(ok, message):
        nonlocal compared
        compared += 1
        if not ok:
            errors.append(message)

    for gpu in COMPUTE:
        need(drv.const('COMPUTE_COMMAND') == cmd[gpu]['compute']['type'], f'COMPUTE_COMMAND is not the {gpu} command type')
        ff = fields(cmd[gpu]['compute'])
        for name, extra, width in MEMBERS:
            at = drv.member(COMPUTE[gpu], name) + extra
            need(inside(ff, at, width), f'{COMPUTE[gpu]} {name}+{extra:#x}: {at:#x} is not a {width}-byte {gpu} command word')
    for name, member, extra in NAMED:
        need(drv.const(name) == drv.member('COMPUTE_G14G', member) + extra,
             f'{name} differs from COMPUTE_G14G.{member}+{extra:#x}')
    gx = fields(cmd['G14X']['compute'])
    tail, first = drv.const('COMPUTE_G14X_TAIL'), drv.member('COMPUTE_G14G', 'job_parameters2')
    for at, width in fields(cmd['G14G']['compute']):
        if at >= first:
            need(inside(gx, at + tail, min(width, 8)), f'COMPUTE_G14X_TAIL: G14G {at:#x} is not a G14X word at {at + tail:#x}')

    for _, name, command in PARAMETERS:
        pp = fields(cmd['G14G'][command], 'parameters')
        starts = {o for o, _ in pp if not any(p + w == o for p, w in pp)}
        need(drv.const(name) in starts, f'{name} is not the start of a run of {command} job parameters')

    for name, key in LIST:
        for command in cmd['G14X'].values():
            need(drv.const(name) == num(command['register_list'][key]), f'{name} differs from the macOS register list')
    ll = {n: c['register_list'] for n, c in cmd['G14X'].items()}
    for name, at in (('compute', drv.member('COMPUTE_G14X', 'registers')), ('vertex', drv.render('vertex')[0]),
                     ('fragment', drv.render('fragment')[0])):
        need(at == num(ll[name]['offset']), f'the G14X {name} register list is at {at:#x}, the macOS one at {ll[name]["offset"]}')
    for name, have in [('compute', drv.compute_registers())] + [(n, drv.array(a)) for n, a in RENDER_LISTS]:
        need(have == [num(r) for r in ll[name]['registers']], f'the G14X {name} registers differ from the macOS list')
    for name, width in (('helper_config', 8), ('cdm_config', 8)):
        at = drv.member('COMPUTE_G14X', name)
        need(inside(gx, at, width), f'COMPUTE_G14X {name}: {at:#x} is not a {width}-byte G14X command word')

    for command, _ in RENDER_LISTS:
        to = fields(cmd['G14X'][command])
        for at, width in fields(cmd['G14G'][command]):
            for start, end, delta in drv.render(command)[1]:
                if start <= at < end:
                    need(inside(to, at + delta, min(width, 8)) or inside(to, at + delta, 4),
                         f'RENDER_G14X {command}: G14G {at:#x} is not a G14X word at {at + delta:#x}')
    return errors, compared


def load():
    return {p: (DRIVER / p).read_text() for p in (ABI, RENDER)}


def main():
    errors, compared = check(load(), json.loads(FACTS.read_text()))
    for e in errors:
        print(f'FAIL: {e}')
    print(f'{"FAIL" if errors else "PASS"}: {compared} G14 27.2 command words against the macOS driver')
    return bool(errors)


if __name__ == '__main__':
    sys.exit(main())
