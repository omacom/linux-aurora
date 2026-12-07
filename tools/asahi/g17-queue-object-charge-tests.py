#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Kernel objects a client's QUEUE_CREATE builds are charged to that client.

The G17 code builds per-queue firmware objects through an `Allocator` that
names the client whose queue they are for. QUEUE_CREATE builds the context
(scheduler storage, work state) in the client's ioctl, where a failure comes
back from the ioctl, so that Allocator names the client and its objects are
charged to it.

Everything else is built at publication, after SUBMIT accepted the job: render
pairs, rings, generations, tiler heaps, compute state, timestamps. A failure
there would cost the client its device, so these stay uncharged (`client:
None`, plain `KernelObject::backing`) until they are built at QUEUE_CREATE or
SUBMIT. That work then charges them and empties PUBLICATION below. This test
fails when the split moves:

- every `Allocator { .. }` literal sets `client`, exactly one (QUEUE_CREATE's,
  in `Backend::new`) names the client, and all others say None;
- `KernelObject::backing`, `KernelObject::new` and `gem::new_kernel_object*`
  appear only in object.rs, the global boot files and the PUBLICATION files;
- an object charged to a client has its pages charged to that client's memory
  cgroup whichever task builds it: `client_backing` (tiler heap growth and M5
  render targets, built in workers) goes through `charged`, which populates
  inside `client.charging(..)`. A worker has no memory cgroup of its own, so
  pages populated there otherwise land in the root cgroup.

--mutation drop-client / uncharged-backing / none-client / uncharged-pages /
root-populate inject each fault and must be caught.
"""
import argparse
import re
import sys
from pathlib import Path

G17 = Path(__file__).resolve().parents[2] / 'drivers/gpu/drm/asahi/g17'
GLOBAL = {'object.rs', 'initdata.rs', 'initdata/m5.rs', 'mod.rs'}
# Built at publication; uncharged until they are built at QUEUE_CREATE or SUBMIT.
PUBLICATION = {'buffer.rs', 'buffer/target.rs', 'completion.rs'}
UNCHARGED = re.compile(r'KernelObject::(backing|new)\(|gem::new_kernel_object(_wc)?\(')
LITERAL = re.compile(r'Allocator\s*\{(?P<body>[^{}]*)\}', re.S)


def sources(mutation):
    files = {str(p.relative_to(G17)): p.read_text() for p in sorted(G17.rglob('*.rs'))}
    if mutation == 'drop-client':
        k = 'runtime.rs'
        files[k] = files[k].replace('client: vm.memory_client(),', '', 1)
    elif mutation == 'uncharged-backing':
        k = 'queue/render/memory.rs'
        files[k] = files[k].replace('alloc.backing(size, CpuMap::WriteCombined)',
                                    'KernelObject::backing(alloc.dev, size, CpuMap::WriteCombined)', 1)
    elif mutation == 'none-client':
        k = 'runtime.rs'
        files[k] = files[k].replace('client: vm.memory_client(),', 'client: None,', 1)
    elif mutation == 'uncharged-pages':
        # client_backing populates in the calling task again, as before the fix.
        k = 'object.rs'
        files[k] = files[k].replace('        Self::charged(dev, size, CpuMap::WriteCombined, client, commit)\n',
                                    '        Self::with_object(gem::new_kernel_object_wc_user_charged(dev, size)?, size)\n', 1)
    elif mutation == 'root-populate':
        k = 'object.rs'
        files[k] = files[k].replace('client.charging(|| Self::with_object(obj, size))?',
                                    'Self::with_object(obj, size)?', 1)
    return files


def fn_body(code, name):
    """The text of `fn name` up to the next `fn` at the same indent (good enough for these short functions)."""
    m = re.search(r'\n([ \t]*)(pub\(crate\) )?fn ' + name + r'\(', code)
    if not m:
        return None
    end = re.search(r'\n' + m.group(1) + r'(pub\(crate\) )?fn ', code[m.end():])
    return code[m.end():m.end() + end.start()] if end else code[m.end():]


def line(text, pos):
    return text.count('\n', 0, pos) + 1


def check(files):
    failures = []
    named = []
    literals = 0
    for name, text in files.items():
        code = '\n'.join(l.split('//')[0] for l in text.split('\n'))
        for m in LITERAL.finditer(code):
            body = m.group('body')
            if 'dev' not in body or 'uat' not in body:
                continue  # the struct definition or an unrelated type
            if name == 'object.rs' and 'pub(crate) dev' in body:
                continue
            literals += 1
            if 'client' not in body:
                failures.append(f'FAIL line {line(code, m.start())}: {name}: Allocator without a client')
            elif not re.search(r'client:\s*None', body):
                named.append((name, code[m.end():m.end() + 200]))
        if name not in GLOBAL | PUBLICATION:
            for m in UNCHARGED.finditer(code):
                failures.append(f'FAIL line {line(code, m.start())}: {name}: uncharged kernel object '
                                f'{m.group(0)} outside the global boot and publication files')
    # Client-charged pages go to the client's memory cgroup whatever task populates them.
    obj = '\n'.join(l.split('//')[0] for l in files['object.rs'].split('\n'))
    cb, charged = fn_body(obj, "client_backing"), fn_body(obj, "charged")
    if cb is None or charged is None:
        failures.append('FAIL line 0: object.rs: client_backing or charged not found; the scan is broken')
    else:
        if 'Self::charged(' not in cb or 'with_object(' in cb:
            failures.append('FAIL line 0: object.rs: client_backing populates its pages outside charged(), '
                            "so a worker's population is charged to the root memory cgroup")
        if not re.search(r'client\.charging\(\s*\|\|\s*Self::with_object\(', charged) \
                or charged.count('with_object(') != 1:
            failures.append('FAIL line 0: object.rs: charged() populates outside client.charging()')
    # QUEUE_CREATE's context is the only allocator that names a client.
    if len(named) != 1 or named[0][0] != 'runtime.rs' or 'owner_pid' not in named[0][1]:
        failures.append(f'FAIL line 0: allocators naming a client {[n for n, _ in named]}, '
                        "expected only QUEUE_CREATE's context (Backend::new)")
    if literals < 10:
        failures.append(f'FAIL line 0: only {literals} Allocator literals found; the scan is broken')
    return failures


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mutation', choices=['drop-client', 'uncharged-backing', 'none-client',
                                                       'uncharged-pages', 'root-populate'])
    args = parser.parse_args()
    failures = check(sources(args.mutation))
    for f in failures:
        print(f)
    if failures:
        sys.exit(1)
    print("ok: QUEUE_CREATE's context objects are charged to the client, publication's are not yet; "
          "client-charged pages go to the client's memory cgroup")


if __name__ == '__main__':
    main()
