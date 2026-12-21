#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Exercise G15C's production sleep callbacks with fake GFX and ASC registers."""
import os
import re
import shlex
import subprocess

from common import kernel_root, output_dir

driver = kernel_root() / 'drivers/gpu/drm/asahi'
source = (driver / 'g17/sleep.c').read_text()
hw = (driver / 'g16/hw.rs').read_text()


# A prepare-time stop strands the firmware if another device refuses sleep.
def sleep_config(chip):
    module = hw.split(f'pub(crate) mod {chip} {{', 1)[1]
    config = module.split('const CONFIG: Config = Config {', 1)[1].split('};', 1)[0]
    stop = re.search(r'sleep_stop: super::SleepStop::(\w+),', config)[1]
    return stop, 'sleep_quiet_stop: true,' in config, 'sleep_sram: Some(' in config


assert sleep_config('t6031') == ('Commit', False, True), sleep_config('t6031')
assert sleep_config('t6030') == ('Prepare', True, True)
for chip in ('t8122', 't8132'):
    assert sleep_config(chip) == ('Commit', False, False)


def function(name):
    match = re.search(r'^static (?:int|bool) ' + name + r'\(.*?^\}', source, re.M | re.S)
    if not match:
        raise ValueError(name)
    return match[0]


def define(name):
    return re.search(r'^#define ' + name + r'\s+.*$', source, re.M)[0]


model = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#define U32_MAX UINT32_MAX
#define BIT(n) (1u << (n))
#define GENMASK(hi, lo) ((~0U >> (31 - (hi))) & (~0U << (lo)))
typedef uint32_t u32;
struct asahi_g17_commit {
    u32 *ps, *cpu[1];
    void *rtk[1], *request;
    bool ran;
    int idle[1], request_ret, lower_ret;
    unsigned int idle_us[1];
    u32 status[1], words[2], saved, lowered, entry;
};
static u32 rail, control;
static bool bad_flush;
static unsigned int reads, break_at, writes, idle, mail, request, lower;
static char events[64];
static void note(char ch)
{
    size_t n = strlen(events);

    assert(n < sizeof(events) - 1);
    events[n] = ch;
    events[n+1] = 0;
}
static u32 readl(u32 *reg)
{
    if (reg == &control) {
        assert(rail == 0x0f0003ff);
        note('r');
        if (bad_flush && !control)
            return U32_MAX;
    } else {
        assert(reg == &rail);
        if (++reads == break_at)
            rail |= BIT(11);
    }
    return *reg;
}
static void writel(u32 word, u32 *reg)
{
    if (reg == &control) {
        assert(rail == 0x0f0003ff && word == 0);
        control = word;
        note('w');
        return;
    }
    assert(reg == &rail && !control);
    if (++writes == 1) {
        assert(word == 0x0f0000ff);
        note('m');
    } else {
        assert(writes == 2 && word == 0x0f0003f0);
        rail = 0x0f000100 | lower;
        note('g');
    }
}
static int apple_rtkit_sleep_idle_polled(void *rtk, void *ctrl, unsigned int *us)
{
    assert(rtk && !ctrl);
    note('i');
    *us = 440;
    return idle ? -EIO : 0;
}
static void apple_rtkit_mailbox_recv_off(void *rtk)
{
    assert(rtk);
    note('x');
}
static u32 apple_rtkit_mailbox_status(void *rtk)
{
    assert(rtk);
    note('s');
    return mail == 2 ? U32_MAX : mail ? 0x2c : 0x2e;
}
static int apple_pmp_report_entry_withdraw_polled(void *entry)
{
    assert(entry && !control);
    note('p');
    return request ? -ETIMEDOUT : 0;
}
#define read_poll_timeout_atomic(op, v, test, delay, limit, pre, arg) \
    ({ int rc = -ETIMEDOUT; \
       assert((delay) && (limit) && !(pre)); \
       for (int k = 0; k < 4; ++k) { \
           (v) = op(arg); \
           if (test) { rc = 0; break; } \
       } \
       rc; })
#define readl_poll_timeout_atomic(addr, val, test, delay, timeout) \
    read_poll_timeout_atomic(readl, val, test, delay, timeout, false, addr)
"""

exercise = r"""
int main(void)
{
    struct asahi_g17_commit c;
    const u32 good = 0x0f0003ff;

    for (unsigned int pair = 0; pair < 256; pair++) {
        u32 v = (good & ~255u) | pair;

        assert(asahi_g15c_gfx_on(v) == (pair == 255));
        for (int b = 0; b < 32; b++) {
            if ((BIT(b) & 0x900f1c00) != 0)
                assert(!asahi_g15c_gfx_on(v | BIT(b)));
        }
    }
    for (unsigned int i = 0; i <= 14; ++i) {
        c = (struct asahi_g17_commit) {
            .ps = &rail, .cpu = { &control }, .rtk = { &control },
            .request = i == 10 ? NULL : &rail,
        };
        events[0] = 0;
        rail = i ? good : 0x0f000b00;
        control = i == 12 ? U32_MAX : 0x10;
        reads = writes = 0;
        idle = i == 1;
        mail = i == 11 ? 2 : i == 2;
        request = i == 3;
        lower = i == 4 ? PS_BUSY : i == 14 ? PS_AUTO_ENABLE : 0;
        bad_flush = i == 13;
        break_at = 0;
        assert(asahi_g15c_commit_check(&c) == (i ? 0 : -ETIMEDOUT));
        assert(!c.ran && !events[0] && !writes && control == (i == 12 ? U32_MAX : 0x10));
        reads = 0;
        if (i >= 5 && i <= 8)
            break_at = i - 4;
        int ret = asahi_g15c_commit_stop(&c);
        assert((ret == 0) == (i == 9 || i == 10));
        if (i == 11 || i == 12) {
            assert(ret == -EIO && !writes && !strchr(events, 'w'));
            assert(!strcmp(events, i == 11 ? "ixs" : "ixsr"));
        }
        if (bad_flush)
            assert(ret == -EIO && !writes && !strcmp(events, "ixsrwr"));
        if (!i || i == 5)
            assert(!events[0] && !c.ran);
        if (i == 1 || i == 2 || i == 6)
            assert(control == 0x10 && !strchr(events, 'w'));
        if (i == 3 || i == 7)
            assert(!writes);
        if (i == 8)
            assert(writes == 1);
        if (lower)
            assert(c.lower_ret == -ETIMEDOUT);
        if (i == 9 || i == 10) {
            assert(!strcmp(events, i == 9 ? "ixsrwrwpmg" : "ixsrwrwmg"));
            assert(c.ran && c.saved == good && c.lowered == 0x0f000100);
        }
    }
    puts("PASS G15C power states and 15 commit paths");
    return 0;
}
"""

program = output_dir() / 'g15c-sleep'
parts = [model]
parts += [define(n) for n in ('PS_AUTO_ENABLE', 'PS_MIN', 'PS_BUSY', 'PS_FLAGS',
                             'PS_ACTUAL', 'PS_TARGET', 'PS_TIMEOUT_US', 'G16_MBOX_STOPPED')]
parts += [function('asahi_g15c_' + n) for n in ('gfx_on', 'commit_check', 'commit_stop')]
parts.append(exercise)
cc = shlex.split(os.environ.get('CC', 'cc'))
subprocess.run([*cc, '-std=gnu11', '-O2', '-Wall', '-Wextra', '-Werror', '-x', 'c', '-',
                '-o', program], input='\n'.join(parts), text=True, check=True)
subprocess.run([program], check=True)
