#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Inject PMGR timeouts into the SIO engine-reset power sequence."""

import os
import re
import resource
import subprocess
import tempfile
from pathlib import Path

SOURCE = Path(__file__).resolve().parents[2] / "drivers/soc/apple/sleep.c"

HARNESS = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

typedef uint32_t u32;
#define __iomem
#define BIT(n) (1U << (n))
#define GENMASK(h, l) ((UINT32_MAX >> (31 - (h))) & (UINT32_MAX << (l)))
#define FIELD_GET(mask, val) (((val) & (mask)) >> __builtin_ctz(mask))
#define FIELD_MAX(mask) FIELD_GET(mask, mask)
#define FIELD_PREP(mask, val) (((val) << __builtin_ctz(mask)) & (mask))
#define KUNIT_STATIC_STUB_REDIRECT(...) do { } while (0)

/* Registers in leaf-to-root order, as passed by the power-domain list. */
static u32 regs[3];
static unsigned int polls, fail_poll, writes_after_failure, restored[3];
static bool record_writes;
static unsigned int write_count;
static struct {
	unsigned int idx;
	u32 val;
	u32 prev;
} write_log[32];

struct device { unsigned int rollback_errors; };

#define dev_err(dev, ...) ((dev)->rollback_errors++)
#define usleep_range(min, max) ((void)0)
#define readl(reg) (*(u32 *)(reg))
#define readl_poll_timeout_atomic(reg, val, cond, delay, timeout) ({ \
	(val) = readl(reg); \
	(++polls == fail_poll || !(cond)) ? -ETIMEDOUT : 0; \
})

/* DEFINES */

static void writel(u32 value, u32 *reg)
{
	u32 prev = *reg;

	if (value != PS_ENGINE_RESET_4 && value != PS_ENGINE_RESET_0)
		assert(!(value & (PS_FLAGS | PS_BUSY | PS_ACTUAL)));
	/*
	 * Synchronous PMGR reset requires the domain to be out of hardware
	 * auto-PM and clocked at full power before PS_ENGINE_RESET_4.
	 */
	if (value == PS_ENGINE_RESET_4) {
		assert(!(prev & (PS_AUTO_ENABLE | PS_BUSY)));
		assert(FIELD_GET(PS_ACTUAL, prev) == FIELD_MAX(PS_ACTUAL));
	}
	if (record_writes) {
		assert(write_count < 32);
		write_log[write_count].idx = reg - regs;
		write_log[write_count].val = value;
		write_log[write_count].prev = prev;
		write_count++;
	}
	if (fail_poll && polls >= fail_poll) {
		assert(writes_after_failure < 3);
		restored[writes_after_failure++] = reg - regs;
	}
	*reg = (value & ~(PS_FLAGS | PS_ACTUAL)) | (*reg & PS_FLAGS & ~value);
	if (!(value & PS_AUTO_ENABLE))
		*reg |= FIELD_PREP(PS_ACTUAL, FIELD_GET(PS_TARGET, value));
}

/* FUNCTIONS */

struct apple_sleep { void *ps; };
struct device_node { unsigned int id; };

static unsigned int ps_domain_calls, map_pmgr_calls;
static bool ps_domain_match;
static u32 ps_domain_offset;
static u32 ps_backing[4];
static u32 mapped_backing[4];

static bool sleep_ps_domain(struct apple_sleep *s, struct device_node *pd, u32 *offset)
{
	(void)s;
	(void)pd;
	ps_domain_calls++;
	if (!ps_domain_match)
		return false;
	*offset = ps_domain_offset;
	return true;
}

static void *sleep_power_reg(struct apple_sleep *s, u32 word)
{
	assert(s->ps != NULL);
	return (uint8_t *)s->ps + word;
}

static void *sleep_map_pmgr_domain(struct device_node *pd, void **map)
{
	map_pmgr_calls++;
	if (!pd || !pd->id)
		return NULL;
	*map = mapped_backing;
	return &mapped_backing[1];
}

/* DOMAIN_RESOLVER */

static void test_domain_resolution(void)
{
	struct apple_sleep s = { .ps = ps_backing };
	struct device_node pd = { .id = 1 };
	struct device_node invalid_pd = { .id = 0 };
	void *map;
	void *reg;

	/* 1. Bound apple_sleep with matching "ps" reuses s->ps without ioremap. */
	ps_domain_calls = map_pmgr_calls = 0;
	ps_domain_match = true;
	ps_domain_offset = sizeof(u32);
	map = NULL;
	reg = sleep_engine_reset_domain(&s, &pd, &map);
	assert(reg == &ps_backing[1]);
	assert(map == NULL);
	assert(ps_domain_calls == 1 && map_pmgr_calls == 0);

	/*
	 * 2. Bound apple_sleep without a matching "ps" reg-name (e.g. T6040
	 *    soc-east PMGR) falls back to direct PMGR domain mapping.
	 */
	ps_domain_calls = map_pmgr_calls = 0;
	ps_domain_match = false;
	map = NULL;
	reg = sleep_engine_reset_domain(&s, &pd, &map);
	assert(reg == &mapped_backing[1]);
	assert(map == mapped_backing);
	assert(ps_domain_calls == 1 && map_pmgr_calls == 1);

	/* 3. Bound apple_sleep with NULL s->ps never dereferences NULL+offset. */
	s.ps = NULL;
	ps_domain_calls = map_pmgr_calls = 0;
	ps_domain_match = true;
	map = NULL;
	reg = sleep_engine_reset_domain(&s, &pd, &map);
	assert(reg == &mapped_backing[1]);
	assert(map == mapped_backing);
	assert(ps_domain_calls == 0 && map_pmgr_calls == 1);

	/* 4. Unbound apple_sleep (e.g. T6041) maps the PMGR domain directly. */
	ps_domain_calls = map_pmgr_calls = 0;
	map = NULL;
	reg = sleep_engine_reset_domain(NULL, &pd, &map);
	assert(reg == &mapped_backing[1]);
	assert(map == mapped_backing);
	assert(ps_domain_calls == 0 && map_pmgr_calls == 1);

	/* 5. Rejected domain returns NULL without mapping. */
	s.ps = ps_backing;
	ps_domain_calls = map_pmgr_calls = 0;
	ps_domain_match = false;
	map = NULL;
	reg = sleep_engine_reset_domain(&s, &invalid_pd, &map);
	assert(reg == NULL && map == NULL);
	assert(ps_domain_calls == 1 && map_pmgr_calls == 1);
}

static void test_clock_gated_single(void)
{
	void *domains[] = { &regs[0] };
	u32 saved[ENGINE_RESET_PS] = {};
	struct device dev = {};
	int ret;

	polls = fail_poll = writes_after_failure = write_count = 0;
	record_writes = true;
	regs[0] = 0x1400024f;
	ret = sleep_engine_reset_power(&dev, domains, saved, 1);
	record_writes = false;
	assert(ret == 0);
	assert(!dev.rollback_errors);
	assert(polls == 4);
	assert(write_count == 5);
	assert(write_log[0].idx == 0 && write_log[0].val == 0x0400000f);
	assert(write_log[1].idx == 0 && write_log[1].val == PS_ENGINE_RESET_4);
	assert(write_log[2].idx == 0 && write_log[2].val == PS_ENGINE_RESET_0);
	assert(write_log[3].idx == 0 && write_log[3].val == 0);
	assert(write_log[4].idx == 0 && write_log[4].val == PS_TARGET);
	/* Auto-PM must stay disabled until sleep_engine_reset_finish(). */
	assert(!(regs[0] & PS_AUTO_ENABLE));
	assert(FIELD_GET(PS_ACTUAL, regs[0]) == FIELD_MAX(PS_ACTUAL));

	sleep_engine_reset_finish(domains, saved, 1);
	assert((regs[0] & (PS_RESET | PS_BUSY | PS_AUTO_ENABLE | PS_TARGET)) ==
	       (PS_AUTO_ENABLE | PS_TARGET));
}

int main(void)
{
	const u32 initial[] = {
		PS_TARGET | PS_ACTUAL,
		PS_TARGET | PS_ACTUAL,
		PS_TARGET | PS_AUTO_ENABLE | FIELD_PREP(PS_ACTUAL, 4),
	};
	void *domains[] = { &regs[0], &regs[1], &regs[2] };

	test_clock_gated_single();

	for (fail_poll = 0; fail_poll <= 10; fail_poll++) {
		unsigned int touched_mask;
		unsigned int expected_restored[3], nrestored = 0;
		u32 saved[ENGINE_RESET_PS] = {};
		struct device dev = {};
		int ret;

		if (fail_poll == 0)
			touched_mask = 0;
		else if (fail_poll == 1)
			touched_mask = BIT(2);
		else if (fail_poll <= 3)
			touched_mask = BIT(2) | BIT(0);
		else
			touched_mask = BIT(2) | BIT(1) | BIT(0);

		for (int i = 2; i >= 0; i--) {
			if (touched_mask & BIT(i))
				expected_restored[nrestored++] = (unsigned int)i;
		}

		polls = writes_after_failure = 0;
		for (unsigned int i = 0; i < 3; i++)
			regs[i] = initial[i] | PS_FLAGS;
		ret = sleep_engine_reset_power(&dev, domains, saved, 3);
		assert(ret == (fail_poll ? -ETIMEDOUT : 0));
		assert(!dev.rollback_errors);
		assert(writes_after_failure == nrestored);
		for (unsigned int i = 0; i < nrestored; i++)
			assert(restored[i] == expected_restored[i]);

		if (!fail_poll) {
			for (unsigned int i = 0; i < 3; i++) {
				assert(!(regs[i] & PS_AUTO_ENABLE));
				assert(FIELD_GET(PS_ACTUAL, regs[i]) == FIELD_MAX(PS_ACTUAL));
			}
			sleep_engine_reset_finish(domains, saved, 3);
		}
		for (unsigned int i = 0; i < 3; i++) {
			u32 mask = PS_RESET | PS_BUSY | PS_AUTO_ENABLE | PS_TARGET;

			assert((regs[i] & mask) == (initial[i] & mask));
			if (fail_poll && !(touched_mask & BIT(i)))
				assert(regs[i] == (initial[i] | PS_FLAGS));
		}
	}
	test_domain_resolution();
	puts("SIO engine reset: auto-PM ungate, 10 timeout points, and 5 domain-resolution cases passed");
	return 0;
}
"""


def main():
    source = SOURCE.read_text()
    names = ("PS_(?:FLAGS|ACTUAL|TARGET|BUSY|RESET|AUTO_ENABLE|ENGINE_RESET_[40])"
             "|ENGINE_RESET_PS")
    defines = re.findall(rf"^#define (?:{names})\s+[^\n]+", source, re.M)
    start = source.index("static int sleep_engine_reset_wait(")
    end = source.index("/* A domain of the PMGR block", start)
    resolver_start = source.index("static void __iomem *sleep_engine_reset_domain(")
    resolver_end = source.index("\n}\n", resolver_start) + 3
    reset_start = source.index("int apple_sleep_engine_reset(")
    reset_end = source.index("\n}\n", reset_start) + 3
    reset_body = source[reset_start:reset_end]
    assert "sleep_engine_reset_domain(s, it.node, &map)" in reset_body, (
        "apple_sleep_engine_reset must resolve power domains via sleep_engine_reset_domain"
    )
    ready_pos = reset_body.index("ASC_CPU_STATUS_READY")
    dart_pos = reset_body.index("apple_dart_state_restore(")
    finish_pos = reset_body.index("sleep_engine_reset_finish(ps_regs, saved, n)")
    assert ready_pos < dart_pos < finish_pos, (
        "apple_sleep_engine_reset must restore saved auto-PM only after ASC ready and DART restore"
    )
    functions = source[start:end]
    resolver = source[resolver_start:resolver_end]
    code = HARNESS.replace("/* DEFINES */", "\n".join(defines))
    code = code.replace("/* FUNCTIONS */", functions)
    code = code.replace("/* DOMAIN_RESOLVER */", resolver)

    def run_variant(src, label, expect_pass=True):
        with tempfile.TemporaryDirectory(prefix="sio-engine-reset-") as output:
            program = Path(output) / "engine-reset.c"
            binary = program.with_suffix("")
            program.write_text(src)
            subprocess.run([os.environ.get("CC", "cc"), "-std=gnu11", "-Wall", "-Wextra",
                            "-Werror", str(program), "-o", str(binary)], check=True)
            res = subprocess.run([str(binary)], capture_output=not expect_pass)
            if expect_pass and res.returncode != 0:
                raise SystemExit(f"{label} unexpectedly failed (rc={res.returncode})")
            if not expect_pass and res.returncode == 0:
                raise SystemExit(f"negative control {label} unexpectedly passed")

    resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
    run_variant(code, "production", expect_pass=True)

    # Negative controls:
    # 1. Skipping pre-ungate before PS_ENGINE_RESET_4 must fail.
    skip_ungate = functions.replace(
        "if (!(raw[i] & (PS_AUTO_ENABLE | PS_BUSY)) &&\n"
        "\t\t    FIELD_GET(PS_ACTUAL, raw[i]) == FIELD_MAX(PS_ACTUAL))",
        "if (1)",
    )
    assert skip_ungate != functions, "failed to construct skip-pre-ungate negative control"
    run_variant(code.replace(functions, skip_ungate), "skip-pre-ungate", expect_pass=False)

    # 2. Restoring saved[i] (with PS_AUTO_ENABLE) inside sleep_engine_reset_power() must fail.
    early_auto = functions.replace(
        "\t\tret = sleep_engine_reset_wait(ps_regs[i], FIELD_MAX(PS_ACTUAL));\n"
        "\t\tif (ret)\n"
        "\t\t\tgoto rollback;\n"
        "\t}\n\n"
        "\treturn 0;",
        "\t\tret = sleep_engine_reset_wait(ps_regs[i], FIELD_MAX(PS_ACTUAL));\n"
        "\t\tif (ret)\n"
        "\t\t\tgoto rollback;\n"
        "\t\twritel(saved[i], ps_regs[i]);\n"
        "\t}\n\n"
        "\treturn 0;",
    )
    assert early_auto != functions, "failed to construct early-auto-restore negative control"
    run_variant(code.replace(functions, early_auto), "early-auto-restore", expect_pass=False)

    # 3 & 4. Old bound-sleep no-fallback bug and missing s->ps guard must fail.
    no_fallback = (
        "static void __iomem *sleep_engine_reset_domain(struct apple_sleep *s,\n"
        "                                               struct device_node *pd,\n"
        "                                               void __iomem **map)\n"
        "{\n"
        "        u32 val;\n"
        "        if (s)\n"
        "                return sleep_ps_domain(s, pd, &val) ? sleep_power_reg(s, val) : NULL;\n"
        "        return sleep_map_pmgr_domain(pd, map);\n"
        "}\n"
    )
    run_variant(code.replace(resolver, no_fallback), "bound-sleep-no-fallback", expect_pass=False)

    no_ps_check = resolver.replace("s && s->ps && sleep_ps_domain", "s && sleep_ps_domain")
    assert no_ps_check != resolver, "failed to construct missing-s->ps negative control"
    run_variant(code.replace(resolver, no_ps_check), "missing-s-ps-guard", expect_pass=False)
    print("SIO engine reset negative controls: 4/4 killed")


if __name__ == "__main__":
    main()
