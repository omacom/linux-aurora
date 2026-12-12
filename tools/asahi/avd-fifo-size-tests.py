#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Check the AVD VP->PP FIFO size against measured hardware use.

The VP writes the parsed picture to the instruction FIFO buffer and the PP
reads it back. The hardware gets only the buffer's base address, so a picture
whose parse output is larger than the buffer makes the VP write past its end
(a DART fault, then a frame timeout). A fixed 12 MiB buffer did that for
every 7680x4320 AV1 stream tried, and for 3840x2160 keyframes at high
bitrates.

The table below is the largest FIFO use seen per picture size, measured on
the hardware (T6050) by scanning the FIFO buffer for its last written word
after each frame, over the AV1 clips that exercise it hardest: keyframes of
noise coded just under the default OUTPUT buffer size (width x height bytes).
The test compiles the production avd_fifo_size() and checks that it covers
every measured use with the margin below, that 1920x1080 keeps the 12 MiB
floor and no picture gets less, and that the largest advertised picture
(16384x16384) does not wrap.

With --ref the FIFO size of that revision is tested instead (the negative
control: the fixed 12 MiB size does not cover 7680x4320).
"""
from pathlib import Path
import argparse
import re
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
INST = 'drivers/media/platform/apple/avd/avd-inst.h'

# width, height, largest FIFO use in bytes (T6050, 7.3.0, 2026-12-02)
MEASURED = [
    (1920, 1080, 0x37c620),
    (3840, 2160, 0xd9f040),
    (7680, 4320, 0x366e130),
]
# The measured use moves with content: require this much headroom on top.
MARGIN_NUM, MARGIN_DEN = 3, 2

PRELUDE = r'''
#include <stdint.h>
#include <stdio.h>
typedef uint32_t u32;
typedef uint64_t u64;
#define SZ_1M 0x00100000
#define ALIGN(x, a) (((x) + ((a) - 1)) & ~((u64)(a) - 1))
#define max_t(t, a, b) ({ t __a = (a); t __b = (b); __a > __b ? __a : __b; })
'''

MAIN = r'''
static const struct { u32 w, h; u64 used; } measured[] = { %(measured)s };

int main(void)
{
	int failures = 0;

	for (unsigned int i = 0; i < sizeof(measured) / sizeof(measured[0]); i++) {
		u64 size = FIFO_SIZE(measured[i].w, measured[i].h);
		u64 need = measured[i].used * %(num)d / %(den)d;

		printf("%%ux%%u: FIFO 0x%%llx, measured 0x%%llx, with margin 0x%%llx\n",
		       measured[i].w, measured[i].h, (unsigned long long)size,
		       (unsigned long long)measured[i].used, (unsigned long long)need);
		if (size < need) {
			printf("FAIL line %%d: %%ux%%u FIFO too small\n", __LINE__,
			       measured[i].w, measured[i].h);
			failures++;
		}
	}
	/* Small pictures keep the old size. */
	if (FIFO_SIZE(1920, 1080) != 12 * SZ_1M || FIFO_SIZE(4096, 2304) < 12 * SZ_1M) {
		printf("FAIL line %%d: floor changed\n", __LINE__);
		failures++;
	}
	/* The largest advertised picture must not wrap the u32 size. */
	if (FIFO_SIZE(16384, 16384) < FIFO_SIZE(7680, 4320) ||
	    FIFO_SIZE(16384, 16384) < (u64)16384 * 16384) {
		printf("FAIL line %%d: 16384x16384 FIFO wraps\n", __LINE__);
		failures++;
	}
	printf("%%s\n", failures ? "FAILED" : "ok");
	return failures ? 1 : 0;
}
'''


def read(ref, path):
    if ref:
        return subprocess.check_output(['git', '-C', str(ROOT), 'show', f'{ref}:{path}'], text=True)
    return (ROOT / path).read_text()


def function(source, name):
    match = re.search(r'^static inline u32 ' + name + r'\(.*?^}\n', source, re.M | re.S)
    if not match:
        sys.exit(f'{name}() not found')
    return match.group(0)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--ref', help='test the FIFO size of this revision instead')
    args = parser.parse_args()
    inst = read(args.ref, INST)
    defines = re.findall(r'^#define AVD_FIFO_\w+\s.*$', inst, re.M)
    if 'avd_fifo_size(' in inst:
        body = function(inst, 'avd_fifo_size')
        size = '#define FIFO_SIZE(w, h) ((u64)avd_fifo_size(w, h))\n'
    else:
        body = function(inst, 'fifo_size')
        size = '#define FIFO_SIZE(w, h) ((void)(w), (void)(h), (u64)fifo_size())\n'
    rows = ', '.join(f'{{ {w}, {h}, {used:#x} }}' for w, h, used in MEASURED)
    code = (PRELUDE + '\n'.join(defines) + '\n' + body + size +
            MAIN % {'measured': rows, 'num': MARGIN_NUM, 'den': MARGIN_DEN})
    with tempfile.TemporaryDirectory(prefix='avd-fifo-size-') as tmp:
        src = Path(tmp) / 'production.c'
        binary = Path(tmp) / 'production'
        src.write_text(code)
        subprocess.run(['cc', '-std=gnu11', '-O1', '-g', '-Wall', '-Werror', '-Wno-unused-function',
                        '-fsanitize=address,undefined', str(src), '-o', str(binary)], check=True)
        run = subprocess.run([str(binary)], capture_output=True, text=True)
        sys.stdout.write(run.stdout + run.stderr)
    sys.exit(run.returncode)


if __name__ == '__main__':
    main()
