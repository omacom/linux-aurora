#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host tests for ATC PHY sleep power-domain parent resolution.

Extracts atcphy_pd_label_has_role(), atcphy_find_parent_pd(), and
atcphy_probe_sleep_power() directly from drivers/phy/apple/atc.c and exercises
multi-parent power-domain hierarchies (including the T8140 atc0_common layout
where ps_afisocni2 precedes ps_atc0_usb_aon), refcount balance, and negative
mutation controls.
"""
from pathlib import Path
import re
import subprocess
import sys
import tempfile


ROOT = Path(__file__).resolve().parents[5]
ATC_C = ROOT / 'drivers/phy/apple/atc.c'
T8140_PMGR = ROOT / 'arch/arm64/boot/dts/apple/t8140-pmgr.dtsi'


def extract_function(source, signature):
    start = source.index(signature)
    start = source.rfind('\n', 0, start) + 1
    brace = source.index('{', start)
    depth, end = 1, brace + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


PRELUDE = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef uint32_t u32;
typedef unsigned int gfp_t;

#define GFP_KERNEL 0
#define ATCPHY_SLEEP_DARTS 4
#define __free(name) __attribute__((cleanup(cleanup_##name)))

static inline bool strstarts(const char *str, const char *prefix)
{
	return strncmp(str, prefix, strlen(prefix)) == 0;
}

struct device {
	const char *name;
	int refcount;
};

struct platform_device {
	struct device dev;
};

struct resource {
	uint64_t start;
	uint64_t end;
};

static inline uint64_t resource_size(const struct resource *res)
{
	return res->end - res->start + 1;
}

struct device_node {
	const char *name;
	const char *label;
	struct device_node *parents[4];
	int nparents;
	struct device_node *iommus[4];
	int niommus;
	u32 axi2af_gate[4];
	int ngate;
	struct platform_device *pdev;
	int refcount;
	bool bad_phandle;
};

static struct device_node *of_node_get(struct device_node *np)
{
	if (np)
		np->refcount++;
	return np;
}

static void of_node_put(struct device_node *np)
{
	if (!np)
		return;
	assert(np->refcount > 0);
	np->refcount--;
}

static void cleanup_device_node(struct device_node **p)
{
	of_node_put(*p);
}

static void put_device(struct device *dev)
{
	if (!dev)
		return;
	assert(dev->refcount > 0);
	dev->refcount--;
}

struct of_phandle_iterator {
	const struct device_node *parent;
	int index;
	struct device_node *node;
};

static int of_phandle_iterator_init(struct of_phandle_iterator *it,
				    const struct device_node *np,
				    const char *list_name,
				    const char *cells_name,
				    int cell_count)
{
	(void)list_name;
	(void)cells_name;
	(void)cell_count;
	it->parent = np;
	it->index = 0;
	it->node = NULL;
	return 0;
}

static int of_phandle_iterator_next(struct of_phandle_iterator *it)
{
	of_node_put(it->node);
	it->node = NULL;
	if (!it->parent)
		return -ENOENT;
	if (it->parent->bad_phandle && it->index == 0)
		return -EINVAL;
	if (it->index >= it->parent->nparents)
		return -ENOENT;
	it->node = of_node_get(it->parent->parents[it->index++]);
	return 0;
}

#define of_for_each_phandle(it, err, np, ln, cn, cc)			\
	for (of_phandle_iterator_init((it), (np), (ln), (cn), (cc)),	\
	     err = of_phandle_iterator_next(it);			\
	     err == 0;							\
	     err = of_phandle_iterator_next(it))

static int of_property_read_string(const struct device_node *np,
				   const char *propname, const char **out)
{
	assert(!strcmp(propname, "label"));
	if (!np || !np->label)
		return -EINVAL;
	*out = np->label;
	return 0;
}

static struct device_node *of_parse_phandle(const struct device_node *np,
					    const char *propname, int index)
{
	assert(!strcmp(propname, "power-domains"));
	if (!np || index < 0 || index >= np->nparents)
		return NULL;
	return of_node_get(np->parents[index]);
}

struct of_phandle_args {
	struct device_node *np;
};

static int of_count_phandle_with_args(const struct device_node *np,
				      const char *list_name,
				      const char *cells_name)
{
	(void)cells_name;
	assert(!strcmp(list_name, "iommus"));
	return np ? np->niommus : -ENOENT;
}

static int of_parse_phandle_with_args(const struct device_node *np,
				      const char *list_name,
				      const char *cells_name, int index,
				      struct of_phandle_args *out)
{
	(void)cells_name;
	assert(!strcmp(list_name, "iommus"));
	if (!np || index < 0 || index >= np->niommus)
		return -ENOENT;
	out->np = of_node_get(np->iommus[index]);
	return 0;
}

static struct platform_device *of_find_device_by_node(struct device_node *np)
{
	if (!np || !np->pdev)
		return NULL;
	np->pdev->dev.refcount++;
	return np->pdev;
}

static int of_property_count_u32_elems(const struct device_node *np,
				       const char *propname)
{
	assert(!strcmp(propname, "apple,axi2af-gate"));
	return np ? np->ngate : -EINVAL;
}

static int of_property_read_u32_array(const struct device_node *np,
				      const char *propname, u32 *out, size_t sz)
{
	assert(!strcmp(propname, "apple,axi2af-gate"));
	if (!np || (int)sz > np->ngate)
		return -EINVAL;
	memcpy(out, np->axi2af_gate, sz * sizeof(u32));
	return 0;
}

static struct device_node mock_ep;
static struct device_node *mock_ctrl;

static struct device_node *of_graph_get_endpoint_by_regs(const struct device_node *parent,
							 int port, int reg)
{
	(void)parent;
	(void)port;
	(void)reg;
	return of_node_get(&mock_ep);
}

static struct device_node *of_graph_get_remote_port_parent(const struct device_node *node)
{
	assert(node == &mock_ep);
	return of_node_get(mock_ctrl);
}

struct devm_action {
	void (*fn)(void *);
	void *data;
};

static struct devm_action devm_actions[32];
static int devm_action_count;
static void *devm_allocs[16];
static int devm_alloc_count;

static void *devm_kcalloc(struct device *dev, size_t n, size_t size, gfp_t gfp)
{
	void *p;

	(void)dev;
	(void)gfp;
	p = calloc(n, size);
	assert(p);
	assert(devm_alloc_count < 16);
	devm_allocs[devm_alloc_count++] = p;
	return p;
}

static int devm_add_action_or_reset(struct device *dev, void (*action)(void *), void *data)
{
	(void)dev;
	assert(devm_action_count < 32);
	devm_actions[devm_action_count].fn = action;
	devm_actions[devm_action_count].data = data;
	devm_action_count++;
	return 0;
}

static void devm_release_all(void)
{
	while (devm_action_count > 0) {
		devm_action_count--;
		devm_actions[devm_action_count].fn(devm_actions[devm_action_count].data);
	}
	while (devm_alloc_count > 0) {
		devm_alloc_count--;
		free(devm_allocs[devm_alloc_count]);
	}
}

#define dev_err_probe(dev, err, fmt, ...) (err)

struct apple_atcphy {
	struct device *dev;
	struct device_node *np;
	struct {
		void *pwrctl;
	} regs;
	struct {
		struct resource *axi2af;
	} res;
	u32 *bridge_gate;
	u32 *bridge_saved;
	unsigned int bridge_count;
	struct device_node *pd_usb, *pd_common, *pd_aon;
	struct device *sleep_darts[ATCPHY_SLEEP_DARTS];
	unsigned int sleep_ndarts;
	bool sleep_power;
};

static void atcphy_put_node(void *np)
{
	of_node_put(np);
}

static void atcphy_put_device(void *dev)
{
	put_device(dev);
}
'''

TESTS = r'''
static struct device phy_dev = { .name = "atcphy0" };
static struct resource axi2af_res = { .start = 0x408000000ULL, .end = 0x408007fffULL };
static int dummy_pwrctl;

static void reset_node(struct device_node *np, const char *name, const char *label)
{
	memset(np, 0, sizeof(*np));
	np->name = name;
	np->label = label;
}

static void setup_common_phy(struct apple_atcphy *atcphy, struct device_node *phy_np,
			     struct device_node *ctrl_np, struct device_node *dart_np,
			     struct platform_device *dart_pdev, struct device_node *pd_usb)
{
	memset(atcphy, 0, sizeof(*atcphy));
	memset(dart_pdev, 0, sizeof(*dart_pdev));
	dart_pdev->dev.name = "dwc3_0_dart_0";
	reset_node(&mock_ep, "ep1", NULL);
	reset_node(dart_np, "iommu", NULL);
	dart_np->pdev = dart_pdev;
	reset_node(ctrl_np, "dwc3_0", NULL);
	ctrl_np->iommus[0] = dart_np;
	ctrl_np->niommus = 1;
	mock_ctrl = ctrl_np;

	reset_node(phy_np, "atcphy0", NULL);
	phy_np->parents[0] = pd_usb;
	phy_np->nparents = 1;
	phy_np->axi2af_gate[0] = 0x104;
	phy_np->axi2af_gate[1] = 0x1;
	phy_np->axi2af_gate[2] = 0x108;
	phy_np->axi2af_gate[3] = 0x1;
	phy_np->ngate = 4;

	atcphy->dev = &phy_dev;
	atcphy->np = phy_np;
	atcphy->regs.pwrctl = &dummy_pwrctl;
	atcphy->res.axi2af = &axi2af_res;
}

int main(void)
{
	struct apple_atcphy atcphy;
	struct device_node phy_np, ctrl_np, dart_np;
	struct device_node pd_usb, pd_common, pd_aon, pd_fabric, pd_other;
	struct platform_device dart_pdev;

	/* 1. T8140 post-#1298 topology: atc0_common lists afisocni2 before atc0_usb_aon. */
	reset_node(&pd_fabric, "ps_afisocni2", "afisocni2");
	reset_node(&pd_aon, "ps_atc0_usb_aon", "atc0_usb_aon");
	reset_node(&pd_common, "ps_atc0_common", "atc0_common");
	pd_common.parents[0] = &pd_fabric;
	pd_common.parents[1] = &pd_aon;
	pd_common.nparents = 2;
	reset_node(&pd_usb, "ps_atc0_usb", "atc0_usb");
	pd_usb.parents[0] = &pd_common;
	pd_usb.nparents = 1;

	setup_common_phy(&atcphy, &phy_np, &ctrl_np, &dart_np, &dart_pdev, &pd_usb);
	assert(atcphy_probe_sleep_power(&atcphy) == 0);
	assert(atcphy.sleep_power);
	assert(atcphy.pd_usb == &pd_usb);
	assert(atcphy.pd_common == &pd_common);
	assert(atcphy.pd_aon == &pd_aon);
	assert(pd_fabric.refcount == 0);
	assert(pd_aon.refcount == 1);
	devm_release_all();
	assert(pd_usb.refcount == 0 && pd_common.refcount == 0 && pd_aon.refcount == 0);
	assert(dart_pdev.dev.refcount == 0 && dart_np.refcount == 0 && mock_ep.refcount == 0);
	printf("ok 1 - T8140 multi-parent atc0_common selects atc0_usb_aon over afisocni2\n");

	/* 2. Multi-parent pd_usb listing aon before common (T600x/T6030/T8152 style). */
	reset_node(&pd_aon, "ps_atc0_usb_aon", "atc0_usb_aon");
	reset_node(&pd_common, "ps_atc0_common", "atc0_common");
	pd_common.parents[0] = &pd_aon;
	pd_common.nparents = 1;
	reset_node(&pd_usb, "ps_atc0_usb", "atc0_usb");
	pd_usb.parents[0] = &pd_aon;
	pd_usb.parents[1] = &pd_common;
	pd_usb.nparents = 2;

	setup_common_phy(&atcphy, &phy_np, &ctrl_np, &dart_np, &dart_pdev, &pd_usb);
	assert(atcphy_probe_sleep_power(&atcphy) == 0);
	assert(atcphy.sleep_power);
	assert(atcphy.pd_common == &pd_common);
	assert(atcphy.pd_aon == &pd_aon);
	devm_release_all();
	assert(pd_usb.refcount == 0 && pd_common.refcount == 0 && pd_aon.refcount == 0);
	printf("ok 2 - Multi-parent pd_usb selects atc0_common even when aon is index 0\n");

	/* 3. Multi-die labels match _die suffix; _common_dp and nub_aon are rejected. */
	reset_node(&pd_fabric, "ps_atc0_common_dp", "atc0_common_dp");
	reset_node(&pd_other, "ps_nub_aon", "nub_aon");
	reset_node(&pd_aon, "ps_atc0_usb_aon_die1", "atc0_usb_aon_die1");
	reset_node(&pd_common, "ps_atc0_common_die1", "atc0_common_die1");
	pd_common.parents[0] = &pd_other;
	pd_common.parents[1] = &pd_aon;
	pd_common.nparents = 2;
	reset_node(&pd_usb, "ps_atc0_usb_die1", "atc0_usb_die1");
	pd_usb.parents[0] = &pd_fabric;
	pd_usb.parents[1] = &pd_common;
	pd_usb.nparents = 2;

	setup_common_phy(&atcphy, &phy_np, &ctrl_np, &dart_np, &dart_pdev, &pd_usb);
	assert(atcphy_probe_sleep_power(&atcphy) == 0);
	assert(atcphy.pd_common == &pd_common);
	assert(atcphy.pd_aon == &pd_aon);
	assert(pd_fabric.refcount == 0 && pd_other.refcount == 0);
	devm_release_all();
	assert(pd_usb.refcount == 0 && pd_common.refcount == 0 && pd_aon.refcount == 0);
	printf("ok 3 - Multi-die labels match while rejecting _common_dp and nub_aon\n");

	/* 4. Single labeled non-AON fabric parent (e.g. ps_imx) is never taken as pd_aon. */
	reset_node(&pd_fabric, "ps_imx", "imx");
	reset_node(&pd_common, "ps_atc0_common", "atc0_common");
	pd_common.parents[0] = &pd_fabric;
	pd_common.nparents = 1;
	reset_node(&pd_usb, "ps_atc0_usb", "atc0_usb");
	pd_usb.parents[0] = &pd_common;
	pd_usb.nparents = 1;

	setup_common_phy(&atcphy, &phy_np, &ctrl_np, &dart_np, &dart_pdev, &pd_usb);
	assert(atcphy_probe_sleep_power(&atcphy) == 0);
	assert(atcphy.sleep_power);
	assert(atcphy.pd_common == &pd_common);
	assert(atcphy.pd_aon == NULL);
	assert(pd_fabric.refcount == 0);
	devm_release_all();
	assert(pd_usb.refcount == 0 && pd_common.refcount == 0);
	printf("ok 4 - Labeled fabric-only parent is never misbound as pd_aon\n");

	/* 5. Legacy single unlabeled parent falls back cleanly; two unlabeled parents fail safe. */
	reset_node(&pd_aon, "ps_legacy_aon", NULL);
	reset_node(&pd_common, "ps_legacy_common", NULL);
	pd_common.parents[0] = &pd_aon;
	pd_common.nparents = 1;
	reset_node(&pd_usb, "ps_legacy_usb", NULL);
	pd_usb.parents[0] = &pd_common;
	pd_usb.nparents = 1;

	setup_common_phy(&atcphy, &phy_np, &ctrl_np, &dart_np, &dart_pdev, &pd_usb);
	assert(atcphy_probe_sleep_power(&atcphy) == 0);
	assert(atcphy.pd_common == &pd_common);
	assert(atcphy.pd_aon == &pd_aon);
	devm_release_all();
	assert(pd_usb.refcount == 0 && pd_common.refcount == 0 && pd_aon.refcount == 0);

	reset_node(&pd_other, "ps_legacy_other", NULL);
	pd_common.parents[1] = &pd_other;
	pd_common.nparents = 2;
	setup_common_phy(&atcphy, &phy_np, &ctrl_np, &dart_np, &dart_pdev, &pd_usb);
	assert(atcphy_probe_sleep_power(&atcphy) == 0);
	assert(atcphy.pd_common == &pd_common);
	assert(atcphy.pd_aon == NULL);
	devm_release_all();
	assert(pd_aon.refcount == 0 && pd_other.refcount == 0);
	printf("ok 5 - Legacy single unlabeled parent accepted; ambiguous unlabeled parents refused\n");

	/* 6. Unlabeled first parent + labeled matching second releases unlabeled refcount. */
	reset_node(&pd_fabric, "ps_unlabeled", NULL);
	reset_node(&pd_aon, "ps_atc0_usb_aon", "atc0_usb_aon");
	reset_node(&pd_common, "ps_atc0_common", "atc0_common");
	pd_common.parents[0] = &pd_fabric;
	pd_common.parents[1] = &pd_aon;
	pd_common.nparents = 2;
	reset_node(&pd_usb, "ps_atc0_usb", "atc0_usb");
	pd_usb.parents[0] = &pd_common;
	pd_usb.nparents = 1;

	setup_common_phy(&atcphy, &phy_np, &ctrl_np, &dart_np, &dart_pdev, &pd_usb);
	assert(atcphy_probe_sleep_power(&atcphy) == 0);
	assert(atcphy.pd_aon == &pd_aon);
	assert(pd_fabric.refcount == 0);
	devm_release_all();
	assert(pd_usb.refcount == 0 && pd_common.refcount == 0 && pd_aon.refcount == 0);
	printf("ok 6 - Unlabeled first parent released cleanly when later labeled parent matches\n");

	return 0;
}
'''


def build_and_run(code, tmpdir, name):
    src = tmpdir / f'{name}.c'
    exe = tmpdir / name
    src.write_text(code)
    subprocess.run(['cc', '-Wall', '-Wextra', '-Werror', '-O2', str(src), '-o', str(exe)],
                   check=True)
    return subprocess.run([str(exe)], capture_output=True, text=True)


def check_t8140_dts():
    dts = T8140_PMGR.read_text()
    m = re.search(r'ps_atc0_common:\s*power-controller@3e8\s*\{([^}]*)\}', dts)
    assert m, 'ps_atc0_common node missing from t8140-pmgr.dtsi'
    block = m.group(1)
    assert 'power-domains = <&ps_afisocni2>, <&ps_atc0_usb_aon>;' in block, block
    print('ok 7 - t8140-pmgr.dtsi confirms ps_afisocni2 precedes ps_atc0_usb_aon on ps_atc0_common')


def main():
    source = ATC_C.read_text()
    role_fn = extract_function(source, 'static bool atcphy_pd_label_has_role(')
    find_fn = extract_function(source, 'static struct device_node *atcphy_find_parent_pd(')
    probe_fn = extract_function(source, 'static int atcphy_probe_sleep_power(')

    print('TAP version 13')
    print('1..8')
    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td)
        res = build_and_run('\n'.join([PRELUDE, role_fn, find_fn, probe_fn, TESTS]),
                            tmp, 'atc_sleep_pd')
        if res.returncode != 0:
            sys.stderr.write(res.stdout + res.stderr)
            return res.returncode
        sys.stdout.write(res.stdout)

        check_t8140_dts()

        # Negative mutation control: old index-0 lookup must fail case 1.
        mutated_probe = probe_fn.replace(
            'atcphy_find_parent_pd(atcphy->pd_common, "_usb_aon")',
            'of_parse_phandle(atcphy->pd_common, "power-domains", 0)',
        )
        assert mutated_probe != probe_fn, 'mutation did not apply'
        bad = build_and_run('\n'.join([PRELUDE, role_fn, find_fn, mutated_probe, TESTS]),
                            tmp, 'atc_sleep_pd_mutated')
        assert bad.returncode != 0, 'negative mutation control unexpectedly passed'
        print('ok 8 - negative mutation control (index-0 pd_aon lookup) rejected')

    return 0


if __name__ == '__main__':
    raise SystemExit(main())
