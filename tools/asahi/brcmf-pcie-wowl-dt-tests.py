#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Verify brcmfmac takes apple,wowl-deep-hot-resume only with its DT wake source
and forgets it when the IRQ is released."""
import argparse
import json
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
PCIE = ROOT / 'drivers/net/wireless/broadcom/brcm80211/brcmfmac/pcie.c'


def function(source, name):
    match = re.search(
        r'^(?:static\s+)?(?:void|int)\s+' + name + r'\([^;]*?\)\s*\{',
        source,
        re.M,
    )
    if not match:
        raise ValueError('Missing function ' + name)
    end = source.index('{', match.start()) + 1
    depth = 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[match.start():end] + '\n'


PREFIX = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uint32_t u32;
#define EIO 5
#define IRQF_SHARED 0x80
#define PCI_D3hot 3
#define brcmf_dbg(...) ((void)0)
#define brcmf_err(...) ((void)0)

struct device_node { bool wakeup_source, interrupts, interrupts_ext, hot; };
struct device { void *drvdata; struct device_node *of_node; bool may_wakeup; };
struct pci_dev { struct device dev; int irq; bool msi_ok; };
struct brcmf_pcie_reginfo { u32 mailboxint; };
struct brcmf_pciedev_info {
	struct pci_dev *pdev;
	const struct brcmf_pcie_reginfo *reginfo;
	bool have_msi, irq_allocated, in_irq, wakeup_created, wakeup_capable;
	bool wowl_irq, wowl_deep_hot;
};
struct brcmf_bus { bool wowl_wake, wowl_s2idle_only; };

static struct brcmf_bus *dev_get_drvdata(struct device *d) { return d->drvdata; }
static void brcmf_pcie_intr_disable(struct brcmf_pciedev_info *d) { (void)d; }
static void brcmf_pcie_disable_irq_wake(struct brcmf_pciedev_info *d) { (void)d; }
static bool pci_pme_capable(struct pci_dev *p, int s) { (void)p; (void)s; return false; }
static int pci_enable_msi(struct pci_dev *p) { return p->msi_ok ? 0 : -EIO; }
static void pci_disable_msi(struct pci_dev *p) { (void)p; }
static int brcmf_pcie_quick_check_isr(int irq, void *arg) { (void)irq; (void)arg; return 0; }
static int brcmf_pcie_isr_thread(int irq, void *arg) { (void)irq; (void)arg; return 0; }
static int request_threaded_irq(int irq, int (*h)(int, void *), int (*t)(int, void *),
				unsigned long f, const char *n, void *d)
{ (void)irq; (void)h; (void)t; (void)f; (void)n; (void)d; return 0; }
static void free_irq(int irq, void *d) { (void)irq; (void)d; }
static void msleep(unsigned ms) { (void)ms; }
static bool of_property_read_bool(const struct device_node *n, const char *p)
{
	if (!strcmp(p, "wakeup-source"))
		return n->wakeup_source;
	if (!strcmp(p, "apple,wowl-deep-hot-resume"))
		return n->hot;
	assert(!"unexpected boolean property");
	return false;
}
static bool of_property_present(const struct device_node *n, const char *p)
{
	if (!strcmp(p, "interrupts"))
		return n->interrupts;
	if (!strcmp(p, "interrupts-extended"))
		return n->interrupts_ext;
	return of_property_read_bool(n, p);
}
static bool device_may_wakeup(struct device *d) { return d->may_wakeup; }
static bool device_can_wakeup(struct device *d) { (void)d; return true; }
static int device_init_wakeup(struct device *d, bool e) { d->may_wakeup = e; return 0; }
static void device_set_wakeup_capable(struct device *d, bool c) { (void)d; (void)c; }
static void device_wakeup_disable(struct device *d) { d->may_wakeup = false; }
static u32 brcmf_pcie_read_pcie32(struct brcmf_pciedev_info *d, u32 r) { (void)d; (void)r; return 0; }
static void brcmf_pcie_write_pcie32(struct brcmf_pciedev_info *d, u32 r, u32 v) { (void)d; (void)r; (void)v; }
'''

TESTS = r'''
int main(void)
{
	int n = 0;

	for (int msi = 0; msi < 2; msi++) for (int ws = 0; ws < 2; ws++)
	for (int irqs = 0; irqs < 3; irqs++) for (int hot = 0; hot < 2; hot++) {
		struct brcmf_pcie_reginfo reginfo = { 0 };
		struct device_node np = { .wakeup_source = ws, .interrupts = irqs == 1,
					  .interrupts_ext = irqs == 2, .hot = hot };
		struct brcmf_bus bus = { 0 };
		struct pci_dev pdev = { .dev = { .drvdata = &bus, .of_node = &np },
					.irq = 42, .msi_ok = msi };
		struct brcmf_pciedev_info devinfo = { .pdev = &pdev, .reginfo = &reginfo };
		bool dt_wake = msi && ws && !irqs;

		assert(brcmf_pcie_request_irq(&devinfo) == 0);
		assert(devinfo.wowl_irq == dt_wake);
		/* The property counts only for the DT wake source. */
		assert(devinfo.wowl_deep_hot == (dt_wake && hot));
		brcmf_pcie_release_irq(&devinfo);
		assert(!devinfo.wowl_irq);
		assert(!devinfo.wowl_deep_hot);
		n++;
	}
	printf("%d/%d brcmf DT deep-hot-resume cases PASS\n", n, n);
	return 0;
}
'''


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path)
    parser.add_argument('--mutation', choices=['deep-hot-any-irq', 'deep-hot-kept'])
    args = parser.parse_args()
    source = PCIE.read_text()

    request_irq = function(source, 'brcmf_pcie_request_irq')
    release_irq = function(source, 'brcmf_pcie_release_irq')

    read = ('\t\tdevinfo->wowl_deep_hot =\n\t\t\tof_property_read_bool(pdev->dev.of_node,\n'
            '\t\t\t\t\t      "apple,wowl-deep-hot-resume");\n')
    clear = '\tdevinfo->wowl_deep_hot = false;\n'
    assert read in request_irq and clear in release_irq
    if args.mutation == 'deep-hot-any-irq':
        request_irq = request_irq.replace(read, '', 1).replace(
            '\tdevinfo->irq_allocated = true;\n',
            '\tdevinfo->wowl_deep_hot = of_property_read_bool(pdev->dev.of_node,\n'
            '\t\t\t\t\t\t\t  "apple,wowl-deep-hot-resume");\n'
            '\tdevinfo->irq_allocated = true;\n', 1)
    elif args.mutation == 'deep-hot-kept':
        release_irq = release_irq.replace(clear, '', 1)

    code = PREFIX + request_irq + release_irq + TESTS

    def run(out):
        out.mkdir(parents=True, exist_ok=True)
        cfile = out / 'dt.c'
        cfile.write_text(code)
        exe = out / 'dt'
        subprocess.run(
            ['clang', '-std=gnu11', '-O1', '-g', '-fsanitize=address,undefined',
             '-fno-sanitize-recover=all', '-Wno-unused-function', str(cfile), '-o', str(exe)],
            check=True,
        )
        res = subprocess.run([str(exe)], capture_output=True, text=True)
        receipt = {'exit': res.returncode, 'stdout': res.stdout, 'stderr': res.stderr}
        (out / 'results.json').write_text(json.dumps(receipt, indent=2) + '\n')
        print(json.dumps(receipt))
        return res.returncode

    if args.out:
        raise SystemExit(run(args.out))
    with tempfile.TemporaryDirectory(prefix='brcmf-pcie-wowl-dt-') as temp:
        raise SystemExit(run(Path(temp)))


if __name__ == '__main__':
    main()
