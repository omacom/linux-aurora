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

/* Registers in leaf-to-root order, as passed by the power-domain list. */
static u32 regs[3];
static unsigned int polls, fail_poll, writes_after_failure, restored[3];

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
	if (value != PS_ENGINE_RESET_4 && value != PS_ENGINE_RESET_0)
		assert(!(value & (PS_FLAGS | PS_BUSY | PS_ACTUAL)));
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

int main(void)
{
	const u32 initial[] = { PS_TARGET | PS_ACTUAL, PS_TARGET | PS_ACTUAL,
				PS_TARGET | PS_AUTO_ENABLE };
	void *domains[] = { &regs[0], &regs[1], &regs[2] };

	for (fail_poll = 0; fail_poll <= 9; fail_poll++) {
		unsigned int touched = fail_poll <= 6 ? (fail_poll + 1) / 2 : 3;
		struct device dev = {};
		int ret;

		polls = writes_after_failure = 0;
		for (unsigned int i = 0; i < 3; i++)
			regs[i] = initial[i] | PS_FLAGS;
		ret = sleep_engine_reset_power(&dev, domains, 3);
		assert(ret == (fail_poll ? -ETIMEDOUT : 0));
		assert(!dev.rollback_errors);
		assert(writes_after_failure == touched);
		for (unsigned int i = 0; i < touched; i++)
			assert(restored[i] == touched - i - 1);
		for (unsigned int i = 0; i < 3; i++) {
			u32 mask = PS_RESET | PS_BUSY | PS_AUTO_ENABLE | PS_TARGET;

			assert((regs[i] & mask) == (initial[i] & mask));
			if (fail_poll && i >= touched)
				assert(regs[i] == (initial[i] | PS_FLAGS));
		}
	}
	test_domain_resolution();
	puts("SIO engine reset: success, 9 timeout points, and 5 domain-resolution cases passed");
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
    resolver = source[resolver_start:resolver_end]
    code = HARNESS.replace("/* DEFINES */", "\n".join(defines))
    code = code.replace("/* FUNCTIONS */", source[start:end])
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

    # Negative controls: old bound-sleep no-fallback bug and missing s->ps guard must fail.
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
    print("SIO engine reset negative controls: 2/2 killed")


if __name__ == "__main__":
    main()
