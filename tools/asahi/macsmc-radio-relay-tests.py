#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Run macsmc's radio wake-relay decision against host stubs: only a board's own table counts."""
import argparse
from pathlib import Path
import subprocess
import sys
import tempfile

# python3 -I, as run-host-tests.py runs it, leaves this directory off sys.path.
sys.path.insert(0, str(Path(__file__).resolve().parent))
from sleep_test_utils import function  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]

PREFIX = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
struct apple_smc_wake_reason { unsigned char bit; const char *name; };
struct apple_smc { const struct apple_smc_wake_reason *wake_reasons; bool wake_reasons_described; };
'''

MAIN = r'''
int main(void)
{
	static const struct apple_smc_wake_reason fallback[] = {
		{ 0, "pwrbtn" }, { 23, "wifibt" }, { 48, "rtc" }, { 0, NULL } };
	static const struct apple_smc_wake_reason no_wifibt[] = {
		{ 8, "lid" }, { 0, NULL } };
	static const struct apple_smc_wake_reason j413[] = {
		{ 8, "lid" }, { 13, "wifibt" }, { 48, "rtc" }, { 0, NULL } };
	struct apple_smc smc = { fallback, false };
	unsigned int cases = 0;

	/* A built-in table names wifibt but describes no board: no relay. */
	assert(apple_smc_wake_reason_bit(&smc, "wifibt") == 23);
	assert(!apple_smc_radio_wake_relay(&smc)); cases++;
	/* The board's table without wifibt: no relay. */
	smc.wake_reasons = no_wifibt; smc.wake_reasons_described = true;
	assert(!apple_smc_radio_wake_relay(&smc)); cases++;
	/* The board's table with wifibt (J413: bit 13): relayed. */
	smc.wake_reasons = j413;
	assert(apple_smc_radio_wake_relay(&smc)); cases++;
	printf("%u macsmc radio wake-relay controls passed\n", cases);
	return 0;
}
'''


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', type=Path)
    parser.add_argument('--mutation', choices=['fallback-table'])
    args = parser.parse_args()
    source = (ROOT / 'drivers/mfd/macsmc.c').read_text()
    body = (function(source, 'apple_smc_wake_reason_bit') +
            function(source, 'apple_smc_radio_wake_relay'))
    if args.mutation == 'fallback-table':
        mutated = body.replace('smc->wake_reasons_described && ', '')
        assert mutated != body
        body = mutated

    def run(out):
        out.mkdir(parents=True, exist_ok=True)
        src, exe = out / 'relay.c', out / 'relay'
        src.write_text(PREFIX + body + MAIN)
        subprocess.run(['cc', '-std=gnu11', '-Wall', '-Wextra', '-Werror', str(src), '-o', str(exe)],
                       check=True)
        result = subprocess.run([str(exe)], capture_output=True, text=True)
        print(result.stdout + result.stderr, end='')
        print(f'"exit": {result.returncode}')
        return result.returncode

    if args.out:
        raise SystemExit(run(args.out))
    with tempfile.TemporaryDirectory(prefix='macsmc-relay-') as temp:
        raise SystemExit(run(Path(temp)))


if __name__ == '__main__':
    main()
