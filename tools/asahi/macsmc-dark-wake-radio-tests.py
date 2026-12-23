#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Verify apple_smc_dark_wake() promotes wifibt wakes when a radio wake is armed."""
import argparse
from pathlib import Path
import subprocess
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sleep_test_utils import function  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]

PREFIX = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef long long s64;
typedef unsigned long long u64;
typedef long long ktime_t;

#define BIT_ULL(nr) (1ULL << (nr))
#define min(a, b) ((a) < (b) ? (a) : (b))
#define SMC_DARK_WAKES_MAX 1
#define SMC_RADIO_DARK_WAKES_MAX 8
#define dev_info(dev, fmt, ...) do { (void)(dev); if (0) printf(fmt, ##__VA_ARGS__); } while (0)
#define dev_warn(dev, fmt, ...) do { (void)(dev); if (0) printf(fmt, ##__VA_ARGS__); } while (0)

static bool is_power_of_2(u64 n)
{
	return n != 0 && (n & (n - 1)) == 0;
}

struct apple_smc_wake_reason {
	unsigned char bit;
	const char *name;
};

struct apple_smc {
	void *dev;
	const struct apple_smc_wake_reason *wake_reasons;
	u64 wake_record;
	u64 dark_wake_mask;
	unsigned int dark_wakes;
	unsigned int radio_dark_wakes;
	ktime_t sleep_entry_boot;
	ktime_t sleep_entry_mono;
};

static bool fake_dark_wake;
static bool fake_smc_only;
static bool fake_radio_armed;
static unsigned int fake_wake_irq;
static unsigned int dark_wake_set_calls;
static unsigned int last_dark_wake_irq;

static bool pm_dark_wake(void) { return fake_dark_wake; }
static bool apple_sleep_wake_smc_only(void) { return fake_smc_only; }
static __attribute__((unused)) bool apple_sleep_radio_wake_armed(void) { return fake_radio_armed; }
static unsigned int apple_smc_wake_irq(struct apple_smc *smc) { (void)smc; return fake_wake_irq; }
static ktime_t ktime_get_boottime(void) { return 1000; }
static ktime_t ktime_get(void) { return 1000; }
static s64 ktime_ms_delta(ktime_t later, ktime_t earlier) { return later - earlier; }

static void pm_set_dark_wake_irq(unsigned int irq)
{
	fake_dark_wake = true;
	dark_wake_set_calls++;
	last_dark_wake_irq = irq;
}
'''

MAIN = r'''
int main(void)
{
	static const struct apple_smc_wake_reason j714s[] = {
		{ 8, "lid" },
		{ 13, "wifibt" },
		{ 42, "USB-C_plug" },
		{ 0, NULL },
	};
	struct apple_smc smc;
	unsigned int cases = 0;

	/* 1. Unarmed wifibt wake stays a dark wake. */
	memset(&smc, 0, sizeof(smc));
	smc.wake_reasons = j714s;
	smc.dark_wake_mask = BIT_ULL(13) | BIT_ULL(42);
	smc.wake_record = BIT_ULL(13);
	fake_dark_wake = false;
	fake_smc_only = true;
	fake_radio_armed = false;
	fake_wake_irq = 77;
	dark_wake_set_calls = 0;
	last_dark_wake_irq = 0;
	apple_smc_dark_wake(&smc);
	assert(fake_dark_wake);
	assert(dark_wake_set_calls == 1);
	assert(last_dark_wake_irq == 77);
	assert(smc.dark_wakes == 1 && smc.radio_dark_wakes == 1);
	cases++;

	/* 2. Armed WoWLAN or Bluetooth wake promotes wifibt to a full wake. */
	memset(&smc, 0, sizeof(smc));
	smc.wake_reasons = j714s;
	smc.dark_wake_mask = BIT_ULL(13) | BIT_ULL(42);
	smc.wake_record = BIT_ULL(13);
	fake_dark_wake = false;
	fake_smc_only = true;
	fake_radio_armed = true;
	dark_wake_set_calls = 0;
	apple_smc_dark_wake(&smc);
	assert(!fake_dark_wake);
	assert(dark_wake_set_calls == 0);
	assert(smc.dark_wakes == 0 && smc.radio_dark_wakes == 0);
	cases++;

	/* 3. Unrelated dark-wake reason (USB-C_plug) still dark-wakes while radio wake is armed. */
	smc.wake_record = BIT_ULL(42);
	apple_smc_dark_wake(&smc);
	assert(fake_dark_wake);
	assert(dark_wake_set_calls == 1);
	assert(smc.dark_wakes == 1 && smc.radio_dark_wakes == 0);
	cases++;

	/* 4. The next wake in a row is a full one, even for wifibt with its higher limit. */
	smc.wake_record = BIT_ULL(13);
	fake_dark_wake = false;
	fake_radio_armed = false;
	dark_wake_set_calls = 0;
	apple_smc_dark_wake(&smc);
	assert(!fake_dark_wake);
	assert(dark_wake_set_calls == 0);
	cases++;

	printf("%u macsmc dark-wake radio controls passed\n", cases);
	return 0;
}
'''


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', type=Path)
    parser.add_argument('--mutation', choices=['ignore-radio-armed'])
    args = parser.parse_args()
    source = (ROOT / 'drivers/mfd/macsmc.c').read_text()
    body = (function(source, 'apple_smc_wake_reason_bit') +
            function(source, 'apple_smc_dark_wake'))
    if args.mutation == 'ignore-radio-armed':
        old = '\tif (is_radio && apple_sleep_radio_wake_armed())\n\t\treturn;\n'
        assert old in body
        body = body.replace(old, '', 1)

    def run(out):
        out.mkdir(parents=True, exist_ok=True)
        src, exe = out / 'dark_wake_radio.c', out / 'dark_wake_radio'
        src.write_text(PREFIX + body + MAIN)
        subprocess.run(['cc', '-std=gnu11', '-Wall', '-Wextra', '-Werror', str(src), '-o', str(exe)],
                       check=True)
        result = subprocess.run([str(exe)], capture_output=True, text=True)
        print(result.stdout + result.stderr, end='')
        print(f'"exit": {result.returncode}')
        return result.returncode

    if args.out:
        raise SystemExit(run(args.out))
    with tempfile.TemporaryDirectory(prefix='macsmc-dark-wake-radio-') as temp:
        raise SystemExit(run(Path(temp)))


if __name__ == '__main__':
    main()
