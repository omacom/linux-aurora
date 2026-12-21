#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Exercise SMC restore and the PMP rail cache with a mock transport."""
import argparse
from pathlib import Path
import subprocess
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sleep_test_utils import function  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]

STUBS = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>

typedef uint32_t __le32;
struct device_node { int dummy; };
struct device { bool driver; };
struct platform_device { struct device dev; };
struct apple_smc { uint64_t bind_gen; int boot_stage; };
struct apple_smc_key_info { int size, type_code, flags; };

static struct platform_device supplier = { .dev.driver = true };
static struct device_node node;
static struct apple_smc chip;
static struct { uint64_t validated_smc_gen; } pmp_thermal;
static uint64_t apple_smc_bind_gen;
static bool apple_smc_handed_over, bad_type;
static int count_error, start_error;
static unsigned int queries, reads;
static const unsigned int apple_pmp_power_keys[] = { 0, 1, 2 };

#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define EPROBE_DEFER 517
#define APPLE_SMC_BOOTING 0
#define APPLE_SMC_INITIALIZED 1
#define APPLE_SMC_READABLE 1
#define _SMC_KEY(key) 1
#define atomic64_inc_return(p) (++*(p))
#define dev_err_probe(dev, err, ...) (err)
#define dev_err(...) ((void)0)
#define dev_get_drvdata(dev) ((void)(dev), &chip)
#define apple_rtkit_reinit(rtk) 0
#define apple_rtkit_wake(rtk) 0
#define apple_rtkit_start_ep(rtk, ep) start_error
#define reinit_completion(done) ((void)0)
#define apple_rtkit_send_message(...) 0
#define wait_for_completion_timeout(...) (chip.boot_stage = APPLE_SMC_INITIALIZED)
#define apple_smc_read_key_count(smc) count_error
#define apple_smc_write_flag(...) ((void)0)
#define of_find_compatible_node(...) (&node)
#define of_find_device_by_node(np) (&supplier)
#define of_node_put(np) ((void)0)
#define device_lock(dev) ((void)0)
#define device_unlock(dev) ((void)0)
#define put_device(dev) ((void)0)
#define le32_to_cpu(x) (x)
#define apple_pmp_power_decode(bits, dest) (*(dest) = (bits), true)

static int apple_smc_get_key_info(struct apple_smc *smc, unsigned int key,
				  struct apple_smc_key_info *info)
{
	assert(smc == &chip);
	queries++;
	info->size = 4;
	info->type_code = bad_type && key == 2 ? 0 : _SMC_KEY("flt ");
	info->flags = APPLE_SMC_READABLE;
	return 0;
}

static int apple_smc_read(struct apple_smc *smc, unsigned int key, __le32 *bits, unsigned int size)
{
	assert(smc == &chip && size == sizeof(*bits));
	reads++;
	*bits = key + 1;
	return size;
}
'''

CASES = r'''
int main(void)
{
	unsigned int mw[3];

	/* The image contains a bound supplier and a warm cache. */
	chip.bind_gen = ++apple_smc_bind_gen;
	assert(apple_pmp_power_read_rails(mw) == 0);
	assert(apple_smc_thaw(&supplier.dev) == 0);
	assert(apple_pmp_power_read_rails(mw) == 0);
	assert(queries == 3 && reads == 6);

	/* Same key count, but one key changed type in the next session. */
	bad_type = true;
	assert(apple_smc_restore(&supplier.dev) == 0);
	assert(apple_pmp_power_read_rails(mw) == -EINVAL);
	assert(queries == 6 && reads == 6);
	bad_type = false;
	assert(apple_pmp_power_read_rails(mw) == 0);
	assert(apple_pmp_power_read_rails(mw) == 0);
	assert(queries == 9 && reads == 12);

	/* Thaw after handover starts a new session, unlike ordinary thaw. */
	apple_smc_handed_over = true;
	assert(apple_smc_thaw(&supplier.dev) == 0);
	assert(apple_smc_thaw(&supplier.dev) == 0);
	assert(apple_pmp_power_read_rails(mw) == 0);
	assert(queries == 12 && reads == 15);

	/* A failed key count read does not bring the previous session back. */
	count_error = -EIO;
	assert(apple_smc_restore(&supplier.dev) == -EIO);
	assert(apple_pmp_power_read_rails(mw) == 0);
	assert(queries == 15 && reads == 18);
	start_error = -ETIMEDOUT;
	assert(apple_smc_restore(&supplier.dev) == -ETIMEDOUT);
	assert(chip.bind_gen == 0);
	return 0;
}
'''


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', type=Path)
    parser.add_argument('--mutation', choices=['stale-generation', 'skip-rail-check'])
    args = parser.parse_args()
    smc = (ROOT / 'drivers/mfd/macsmc.c').read_text()
    thermal = (ROOT / 'drivers/thermal/apple-pmp-thermal.c').read_text()
    body = ''.join(function(smc, name) for name in
                   ('apple_smc_start', 'apple_smc_restore', 'apple_smc_thaw'))
    body += function(thermal, 'apple_pmp_power_read_rails')
    if args.mutation == 'stale-generation':
        body = body.replace('smc->bind_gen = atomic64_inc_return(&apple_smc_bind_gen);', '')
        body = body.replace('smc->bind_gen = 0;', '')
    if args.mutation == 'skip-rail-check':
        body = body.replace('smc->bind_gen != pmp_thermal.validated_smc_gen',
                            '!pmp_thermal.validated_smc_gen')

    def run(out):
        out.mkdir(parents=True, exist_ok=True)
        src, exe = out / 'session.c', out / 'session'
        src.write_text(STUBS + body + CASES)
        subprocess.run(['cc', '-std=gnu11', '-Wall', '-Wextra', '-Werror', str(src), '-o', str(exe)],
                       check=True)
        result = subprocess.run([str(exe)])
        print(f'"exit": {result.returncode}')
        return result.returncode

    if args.out:
        return run(args.out)
    with tempfile.TemporaryDirectory(prefix='macsmc-session-') as temp:
        return run(Path(temp))


if __name__ == '__main__':
    sys.exit(main())
