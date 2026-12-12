#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Exercise the client-resident VM overhead helpers in asahi-residency.

Extracts bound_overhead(), resident_objects_bytes(), and resident_objects()
from tools/testing/selftests/drivers/gpu/asahi-residency/residency.c and tests
them against the unreclaimable VM page-table + GPUVA overhead model (including
the exact 164,176-byte J616s T6040 overhead: 10 x 16 KiB tables + 2 x 168 B
GPUVA records) and negative mutation controls.
"""
import argparse
from pathlib import Path
import re
import resource
import subprocess


FUNCTIONS = (
    'bound_overhead',
    'resident_objects_bytes',
    'resident_objects',
)


def extract_function(text, name):
    match = re.search(rf'^static [^\n]*\b{re.escape(name)}\(', text, re.M)
    if not match:
        raise RuntimeError(f'production helper {name} not found')
    start = text.index('{', match.start())
    end, depth = start + 1, 1
    while depth:
        depth += (text[end] == '{') - (text[end] == '}')
        end += 1
    return text[match.start():end]


PREFIX = r'''
#include <assert.h>
#include <stdio.h>
'''

CASES = r'''
int main(void)
{
	/* Exact J616s observed case 1: 10 x 16 KiB page tables + 2 x 168 B GPUVAs = 164,176 B. */
	const long long page = 16384;
	const long long gpuva = 168;
	const long long vm_overhead = 10 * page + 2 * gpuva;
	const long long objs1 = 33914880;
	const long long objs2 = 46678016;
	long long overhead;

	assert(vm_overhead == 164176);

	/* J616s case 1: root page table charged at VM create, 9 more + 2 GPUVAs at bind. */
	overhead = bound_overhead(page, objs1 + vm_overhead, objs1);
	assert(overhead == vm_overhead);
	assert(resident_objects_bytes(objs1 + vm_overhead, overhead) == objs1);
	/* After drop_caches=2 releases both objects, VM tables + GPUVAs remain resident. */
	assert(resident_objects_bytes(vm_overhead, overhead) == 0);
	/* Failed eviction (one object still resident) stays non-zero. */
	assert(resident_objects_bytes(vm_overhead + 1024 * page, overhead) == 1024 * page);

	/* J616s case 2: different own_pages() size, same 164,176 B VM overhead. */
	overhead = bound_overhead(page, objs2 + vm_overhead, objs2);
	assert(overhead == vm_overhead);
	assert(resident_objects_bytes(objs2 + vm_overhead, overhead) == objs2);
	assert(resident_objects_bytes(vm_overhead, overhead) == 0);

	/* Zero-overhead kernel (no VM table/GPUVA accounting): overhead stays 0. */
	overhead = bound_overhead(0, objs1, objs1);
	assert(overhead == 0);
	assert(resident_objects_bytes(objs1, overhead) == objs1);
	assert(resident_objects_bytes(0, overhead) == 0);

	/* Missing backing on bind (after < before + objects) must be rejected. */
	assert(bound_overhead(page, page + objs1 - page, objs1) == -1);
	assert(bound_overhead(vm_overhead, objs1, objs1) == -1);
	assert(bound_overhead(-1, objs1 + vm_overhead, objs1) == -1);
	assert(bound_overhead(page, -1, objs1) == -1);
	assert(bound_overhead(page, page, -1) == -1);

	/* Unreadable fdinfo or drop below overhead must return -1. */
	assert(resident_objects_bytes(-1, vm_overhead) == -1);
	assert(resident_objects_bytes(vm_overhead, -1) == -1);
	assert(resident_objects_bytes(vm_overhead - page, vm_overhead) == -1);

	/* Three-object mask decoding under non-zero VM overhead. */
	{
		const long long sizes[3] = { 100 * page, 64 * page, 37 * page };
		const long long total_objs = sizes[0] + sizes[1] + sizes[2];
		const long long ov = 14 * page + 3 * gpuva;
		int mask;

		assert(bound_overhead(page, total_objs + ov, total_objs) == ov);
		for (mask = 0; mask < 8; mask++) {
			long long sum = 0;
			int i;

			for (i = 0; i < 3; i++)
				if (mask & (1 << i))
					sum += sizes[i];
			assert(resident_objects(resident_objects_bytes(ov + sum, ov), sizes) == mask);
		}
		/* Without subtracting ov, the raw total does not match any object subset. */
		assert(resident_objects(ov + total_objs, sizes) == -1);
		/* Falling below overhead yields -1, never mask 0. */
		assert(resident_objects(resident_objects_bytes(ov - gpuva, ov), sizes) == -1);
	}

	return 0;
}
'''

MUTATIONS = {
    'ignore-before-floor': (
        'after - objects < before',
        'after < objects',
    ),
    'drop-overhead-subtract': (
        'return total - overhead;',
        'return total;',
    ),
    'allow-underflow': (
        'total < overhead',
        'false',
    ),
}


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--source', type=Path, default=Path(__file__).resolve().parents[2])
    ap.add_argument('--mutation', choices=sorted(MUTATIONS))
    args = ap.parse_args()

    resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
    source = (args.source / 'tools/testing/selftests/drivers/gpu/asahi-residency/residency.c').read_text()
    body = '\n\n'.join(extract_function(source, name) for name in FUNCTIONS)
    if args.mutation:
        old, new = MUTATIONS[args.mutation]
        if body.count(old) != 1:
            raise RuntimeError(f'mutation {args.mutation} did not match once')
        body = body.replace(old, new)

    args.out.mkdir(parents=True, exist_ok=True)
    c_path = args.out / 'control.c'
    bin_path = args.out / 'control'
    c_path.write_text('\n'.join([PREFIX, '#include <stdbool.h>\n', body, CASES]))
    subprocess.run(
        ['cc', '-std=gnu11', '-Wall', '-Wextra', '-Werror', str(c_path), '-o', str(bin_path)],
        check=True,
    )
    raise SystemExit(subprocess.run([str(bin_path)], check=False).returncode)


if __name__ == '__main__':
    main()
