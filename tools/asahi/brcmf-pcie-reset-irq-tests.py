#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Exercise brcmfmac PCIe reset ordering and firmware ownership during IRQ setup."""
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
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;

#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define WRITE_ONCE(x, v) ((x) = (v))
#define smp_store_release(p, v) (*(p) = (v))
#define wake_up_all(w) ((void)(w))
#define brcmf_dbg(...) ((void)0)
#define brcmf_err(...) ((void)0)
#define pci_err(...) ((void)0)
#define dev_err(...) ((void)0)

#define BRCMF_PCIE_REG_LINK_STATUS_CTRL 0xbc
#define BRCMF_PCIE_CFGREG_STATUS_CMD 0x04
#define BRCMF_PCIE_CFGREG_PM_CSR 0x4c
#define BRCMF_PCIE_CFGREG_MSI_CAP 0x58
#define BRCMF_PCIE_CFGREG_MSI_ADDR_L 0x5c
#define BRCMF_PCIE_CFGREG_MSI_ADDR_H 0x60
#define BRCMF_PCIE_CFGREG_MSI_DATA 0x64
#define BRCMF_PCIE_CFGREG_LINK_STATUS_CTRL2 0xdc
#define BRCMF_PCIE_CFGREG_RBAR_CTRL 0x228
#define BRCMF_PCIE_CFGREG_PML1_SUB_CTRL1 0x248
#define BRCMF_PCIE_CFGREG_REG_BAR2_CONFIG 0x4e0
#define BRCMF_PCIE_CFGREG_REG_BAR3_CONFIG 0x4f4
#define BRCMF_PCIE_LINK_STATUS_CTRL_ASPM_ENAB 3
#define BRCMF_PCIE_PCIE2REG_CONFIGADDR 0x120
#define BRCMF_PCIE_PCIE2REG_CONFIGDATA 0x124
#define BCMA_CORE_PCIE2 0x83c
#define BCMA_CORE_CHIPCOMMON 0x800
#define CC_WD_SSRESET_PCIE_F0_EN (1U << 28)
#define CC_WD_SSRESET_PCIE_ALL_FN_EN (1U << 29)
#define CC_WD_ENABLE_MASK 0x70000000U
#define CC_WD_COUNTER_MASK 0x0fffffffU
#define PCIE_LINK_STATE_L1 1
#define BRCMF_PCIE_L1_HOLD_UNASSOC 2
#define BRCMF_PCIE_L1_HOLD_ALL 3

enum brcmf_bus_state { BRCMF_BUS_DOWN, BRCMF_BUS_UP };
enum brcmf_pcie_state { BRCMFMAC_PCIE_STATE_DOWN, BRCMFMAC_PCIE_STATE_UP };

struct mutex { int held; };
struct work_struct { int dummy; };
struct device { void *drvdata; };
struct pci_dev {
	struct device dev;
	int irq;
	bool msi_enabled;
	bool state_saved;
};
struct brcmf_core { u32 id; u32 rev; };
struct brcmf_chip { struct brcmf_core cc; struct brcmf_core pcie2; };
struct brcmf_pcie_reginfo { u32 mailboxint; u32 mailboxmask; };
#define BRCMF_NROF_COMMON_MSGRINGS 5
struct brcmf_commonring { int dummy; };
struct ring { struct brcmf_commonring commonring; };
struct firmware { const u8 *data; u32 size; };
struct brcmf_pciedev_info {
	bool fw_dead;
	struct {
		struct ring *commonrings[BRCMF_NROF_COMMON_MSGRINGS], *flowrings;
		u32 rx_dataoffset, max_rxbufpost, max_flowrings;
	} shared;
	enum brcmf_pcie_state state;
	struct pci_dev *pdev;
	struct brcmf_chip *ci;
	const struct brcmf_pcie_reginfo *reginfo;
	bool irq_allocated;
	bool in_irq;
	bool wakeup_created;
	bool wakeup_capable;
	bool wowl_irq;
	bool wowl_deep_hot;
	bool reset_wanted;
	bool setup_complete;
	bool setup_failed;
	int setup_wait;
	struct work_struct l1_hold_work;
	bool link_active;
	const struct firmware *clm_fw;
	const struct firmware *txcap_fw;
	void *settings;
};
struct brcmf_pciedev { struct brcmf_pciedev_info *devinfo; };
struct brcmf_msgbuf {
	struct brcmf_commonring *commonrings[BRCMF_NROF_COMMON_MSGRINGS], **flowrings;
	u32 rx_dataoffset, max_rxbufpost, max_flowrings;
};
struct brcmf_pub { struct mutex proto_block; };
struct brcmf_bus {
	struct brcmf_pub *drvr;
	struct brcmf_msgbuf *msgbuf;
	bool wowl_s2idle_only;
	struct { struct brcmf_pciedev *pcie; } bus_priv;
};
struct brcmf_fw_request {
	struct {
		const struct firmware *binary;
		struct { void *data; u32 len; } nv_data;
	} items[5];
};

enum ev_kind {
	EV_FREE_IRQ,
	EV_DISABLE_MSI,
	EV_WD_WRITE,
	EV_PCI_SAVE,
	EV_PCI_RESTORE,
	EV_DETACH,
	EV_FREE,
	EV_FW_REQ,
};

struct event {
	enum ev_kind kind;
	bool msi_enabled;
	bool detached;
};

static struct event log_ev[64];
static unsigned log_n;
static bool detached_state;
static bool reset_work_cancelled;
static bool pci_lsc_written;
static u32 cc_watchdog;
static u32 cc_intstatus;

static void record(enum ev_kind k, struct pci_dev *pdev)
{
	assert(log_n < ARRAY_SIZE(log_ev));
	log_ev[log_n].kind = k;
	log_ev[log_n].msi_enabled = pdev ? pdev->msi_enabled : false;
	log_ev[log_n].detached = detached_state;
	log_n++;
}

static struct brcmf_bus *dev_get_drvdata(struct device *d) { return d->drvdata; }
static void dev_set_drvdata(struct device *d, void *p) { d->drvdata = p; }
static void mutex_lock(struct mutex *m) { m->held++; }
static void mutex_unlock(struct mutex *m) { m->held--; }
static void msleep(unsigned ms) { (void)ms; }
static void kfree(const void *p) { (void)p; }
static bool apple_radio_sleep_owned(struct device *d) { (void)d; return false; }

static void brcmf_pcie_bus_console_read(struct brcmf_pciedev_info *d, bool e) { (void)d; (void)e; }
static void brcmf_pcie_fwcon_timer(struct brcmf_pciedev_info *d, bool a) { (void)d; (void)a; }
static void brcmf_pcie_intr_disable(struct brcmf_pciedev_info *d) { (void)d; }
static void brcmf_pcie_disable_irq_wake(struct brcmf_pciedev_info *d) { (void)d; }
static void synchronize_irq(int irq) { (void)irq; }
static void device_wakeup_disable(struct device *d) { (void)d; }
static void device_set_wakeup_capable(struct device *d, bool c) { (void)d; (void)c; }
static void brcmf_bus_change_state(struct brcmf_bus *b, enum brcmf_bus_state s) { (void)b; (void)s; }
static void brcmf_bus_cancel_reset_work(struct brcmf_bus *b) { (void)b; reset_work_cancelled = true; }
static bool cancel_work_sync(struct work_struct *w) { (void)w; return false; }
static int brcmf_pcie_l1_hold_update(struct brcmf_pciedev_info *d, unsigned int m, bool h) { (void)d; (void)m; (void)h; return 0; }
static void brcmf_pcie_release_scratchbuffers(struct brcmf_pciedev_info *d) { (void)d; }
static void brcmf_pcie_release_ringbuffers(struct brcmf_pciedev_info *d) { (void)d; }
static void brcmf_pcie_release_resource(struct brcmf_pciedev_info *d) { (void)d; }
static const struct firmware code, sig, clm, txcap;
static u8 nvram;
static unsigned int code_puts, sig_puts, nvram_puts, crashes, unbinds;
static int ram_error, irq_error;

static void release_firmware(const struct firmware *fw)
{
	if (fw == &code)
		code_puts++;
	else if (fw == &sig)
		sig_puts++;
	else
		assert(!fw);
}

static void brcmf_fw_nvram_free(void *data)
{
	if (data) {
		assert(data == &nvram);
		nvram_puts++;
	}
}
static void brcmf_chip_detach(struct brcmf_chip *ci) { (void)ci; }
static void brcmf_release_module_param(void *s) { (void)s; }
static void brcmf_pcie_select_core(struct brcmf_pciedev_info *d, u32 id) { (void)d; (void)id; }
static u32 brcmf_pcie_read_pcie32(struct brcmf_pciedev_info *d, u32 r) { (void)d; (void)r; return 0; }
static void brcmf_pcie_write_pcie32(struct brcmf_pciedev_info *d, u32 r, u32 v) { (void)d; (void)r; (void)v; }
static struct brcmf_core *brcmf_chip_get_chipcommon(struct brcmf_chip *ci) { return &ci->cc; }
static struct brcmf_core *brcmf_chip_get_core(struct brcmf_chip *ci, u32 id) { (void)id; return &ci->pcie2; }
static int pci_read_config_dword(struct pci_dev *p, int w, u32 *v) { (void)p; (void)w; *v = 2; return 0; }
static int pci_write_config_dword(struct pci_dev *p, int w, u32 v) { (void)p; (void)w; (void)v; pci_lsc_written = true; return 0; }

static void free_irq(int irq, void *dev_id)
{
	struct brcmf_pciedev_info *d = dev_id;
	(void)irq;
	record(EV_FREE_IRQ, d->pdev);
}

static void pci_disable_msi(struct pci_dev *pdev)
{
	pdev->msi_enabled = false;
	record(EV_DISABLE_MSI, pdev);
}

static int pci_save_state(struct pci_dev *pdev)
{
	pdev->state_saved = true;
	record(EV_PCI_SAVE, pdev);
	return 0;
}

static void pci_restore_state(struct pci_dev *pdev)
{
	pdev->state_saved = false;
	record(EV_PCI_RESTORE, pdev);
}

#define READCC32(d, reg) ((void)(d), cc_##reg)
#define WRITECC32(d, reg, val) do { \
	cc_##reg = (val); \
	if (strcmp(#reg, "watchdog") == 0) \
		record(EV_WD_WRITE, (d)->pdev); \
} while (0)

static void brcmf_detach(struct device *dev)
{
	struct brcmf_bus *bus = dev_get_drvdata(dev);
	detached_state = true;
	record(EV_DETACH, bus ? bus->bus_priv.pcie->devinfo->pdev : NULL);
}

static void brcmf_free(struct device *dev)
{
	struct brcmf_bus *bus = dev_get_drvdata(dev);
	record(EV_FREE, bus ? bus->bus_priv.pcie->devinfo->pdev : NULL);
}

static struct brcmf_fw_request fw_req_stub;
static struct brcmf_fw_request *brcmf_pcie_prepare_fw_request(struct brcmf_pciedev_info *d)
{
	(void)d;
	return &fw_req_stub;
}

#define brcmf_pcie_attach(d) ((void)(d))
#define brcmf_chip_get_raminfo(ci) ram_error
#define brcmf_pcie_adjust_ramsize(d, data, size) ((void)(d))
#define brcmf_pcie_request_irq(d) irq_error
#define brcmf_fw_crashed(dev) (crashes++)
#define device_release_driver(dev) (unbinds++)
#define brcmf_pcie_init_ringbuffers(d) (abort(), 0)
#define brcmf_pcie_init_scratchbuffers(d) (abort(), 0)
#define kzalloc_objs(obj, count) calloc(count, sizeof(obj))
#define init_waitqueue_head(q) ((void)0)
#define brcmf_attach(dev) (abort(), 0)

/* Download consumes all three inputs even if firmware boot times out. */
static int brcmf_pcie_download_fw_nvram(struct brcmf_pciedev_info *d,
					const struct firmware *fw,
					const struct firmware *signature,
					void *data, u32 len)
{
	assert(!ram_error && !irq_error && !code_puts && !sig_puts && !nvram_puts);
	release_firmware(fw);
	release_firmware(signature);
	brcmf_fw_nvram_free(data);
	return -ETIMEDOUT;
}

static int brcmf_fw_get_firmwares(struct device *d, struct brcmf_fw_request *f,
				  void (*cb)(struct device *, int, struct brcmf_fw_request *))
{
	struct brcmf_bus *bus = dev_get_drvdata(d);
	(void)f; (void)cb;
	record(EV_FW_REQ, bus ? bus->bus_priv.pcie->devinfo->pdev : NULL);
	return 0;
}
'''

TESTS = r'''
static int find_event(enum ev_kind k)
{
	for (unsigned i = 0; i < log_n; i++)
		if (log_ev[i].kind == k)
			return (int)i;
	return -1;
}

static void reset_log(void)
{
	log_n = 0;
	detached_state = false;
	reset_work_cancelled = false;
	pci_lsc_written = false;
	cc_watchdog = 0;
	cc_intstatus = 0;
}

static void check_remove(u32 cc_rev, bool has_ci)
{
	struct brcmf_pcie_reginfo reginfo = { .mailboxint = 0x10, .mailboxmask = 0x14 };
	struct brcmf_chip chip = { .cc = { BCMA_CORE_CHIPCOMMON, cc_rev },
				   .pcie2 = { BCMA_CORE_PCIE2, 66 } };
	struct pci_dev pdev = { .irq = 42, .msi_enabled = true };
	struct brcmf_pub drvr = { 0 };
	struct brcmf_msgbuf msgbuf = { 0 };
	struct brcmf_pciedev_info devinfo = {
		.state = BRCMFMAC_PCIE_STATE_UP,
		.pdev = &pdev,
		.ci = has_ci ? &chip : NULL,
		.reginfo = &reginfo,
		.irq_allocated = true,
	};
	struct brcmf_pciedev buspub = { .devinfo = &devinfo };
	struct brcmf_bus bus = {
		.drvr = &drvr,
		.msgbuf = &msgbuf,
		.bus_priv = { .pcie = &buspub },
	};

	reset_log();
	pdev.dev.drvdata = &bus;
	brcmf_pcie_remove(&pdev);

	assert(reset_work_cancelled);
	assert(!devinfo.irq_allocated);
	assert(!pdev.msi_enabled);

	int idx_msi = find_event(EV_DISABLE_MSI);
	int idx_detach = find_event(EV_DETACH);
	assert(idx_msi >= 0);
	assert(idx_detach >= 0);

	if (has_ci) {
		int idx_wd = find_event(EV_WD_WRITE);
		assert(idx_wd >= 0);
		assert(idx_msi < idx_wd);
		assert(idx_wd < idx_detach);
		for (unsigned i = 0; i < log_n; i++) {
			if (log_ev[i].kind == EV_WD_WRITE) {
				assert(!log_ev[i].msi_enabled);
				assert(!log_ev[i].detached);
			}
			if (log_ev[i].kind == EV_PCI_RESTORE)
				assert(!log_ev[i].msi_enabled);
		}
	} else {
		assert(find_event(EV_WD_WRITE) < 0);
	}
}

static void check_reset(u32 cc_rev)
{
	struct brcmf_pcie_reginfo reginfo = { .mailboxint = 0x10, .mailboxmask = 0x14 };
	struct brcmf_chip chip = { .cc = { BCMA_CORE_CHIPCOMMON, cc_rev },
				   .pcie2 = { BCMA_CORE_PCIE2, 66 } };
	struct pci_dev pdev = { .irq = 42, .msi_enabled = true };
	struct brcmf_pub drvr = { 0 };
	struct brcmf_msgbuf msgbuf = { 0 };
	struct brcmf_pciedev_info devinfo = {
		.state = BRCMFMAC_PCIE_STATE_UP,
		.pdev = &pdev,
		.ci = &chip,
		.reginfo = &reginfo,
		.irq_allocated = true,
	};
	struct brcmf_pciedev buspub = { .devinfo = &devinfo };
	struct brcmf_bus bus = {
		.drvr = &drvr,
		.msgbuf = &msgbuf,
		.bus_priv = { .pcie = &buspub },
	};

	reset_log();
	pdev.dev.drvdata = &bus;
	assert(brcmf_pcie_reset(&pdev.dev) == 0);

	assert(!devinfo.irq_allocated);
	assert(!pdev.msi_enabled);

	int idx_msi = find_event(EV_DISABLE_MSI);
	int idx_wd = find_event(EV_WD_WRITE);
	int idx_detach = find_event(EV_DETACH);
	int idx_fw = find_event(EV_FW_REQ);

	assert(idx_msi >= 0 && idx_wd >= 0 && idx_detach >= 0 && idx_fw >= 0);
	assert(idx_msi < idx_wd);
	assert(idx_wd < idx_detach);
	assert(idx_detach < idx_fw);

	for (unsigned i = 0; i < log_n; i++) {
		if (log_ev[i].kind == EV_WD_WRITE) {
			assert(!log_ev[i].msi_enabled);
			assert(!log_ev[i].detached);
		}
		if (log_ev[i].kind == EV_PCI_RESTORE)
			assert(!log_ev[i].msi_enabled);
	}
}

static void check_setup(int ram, int irq)
{
	struct pci_dev pdev = {};
	struct brcmf_pciedev_info info = { .pdev = &pdev };
	struct brcmf_pciedev link = { .devinfo = &info };
	struct brcmf_bus bus = { .bus_priv.pcie = &link };
	struct brcmf_fw_request req = {};

	pdev.dev.drvdata = &bus;
	req.items[BRCMF_PCIE_FW_CODE].binary = &code;
	req.items[BRCMF_PCIE_FW_SIG].binary = &sig;
	req.items[BRCMF_PCIE_FW_NVRAM].nv_data.data = &nvram;
	req.items[BRCMF_PCIE_FW_CLM].binary = &clm;
	req.items[BRCMF_PCIE_FW_TXCAP].binary = &txcap;
	ram_error = ram;
	irq_error = irq;
	code_puts = sig_puts = nvram_puts = crashes = unbinds = 0;
	brcmf_pcie_setup(&pdev.dev, 0, &req);
	assert(info.setup_failed && unbinds == 1);
	assert(info.clm_fw == &clm && info.txcap_fw == &txcap);
	assert(crashes == (!ram && !irq));
	assert(code_puts == 1 && sig_puts == 1 && nvram_puts == 1);
}

int main(void)
{
	check_remove(68, true);
	check_remove(54, true);
	check_remove(68, false);
	check_reset(68);
	check_reset(54);
	check_setup(-EINVAL, 0);
	check_setup(0, -EIO);
	check_setup(0, 0);
	printf("8/8 brcmf PCIe reset, remove and firmware setup controls PASS\n");
	return 0;
}
'''


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path)
    parser.add_argument(
        '--mutation',
        choices=['remove-irq-after-reset', 'reset-irq-after-reset', 'remove-reset-after-detach'],
    )
    args = parser.parse_args()
    source = PCIE.read_text()

    reset_device = function(source, 'brcmf_pcie_reset_device')
    release_irq = function(source, 'brcmf_pcie_release_irq')
    pcie_reset = function(source, 'brcmf_pcie_reset')
    pcie_remove = function(source, 'brcmf_pcie_remove')

    if args.mutation == 'remove-irq-after-reset':
        assert '\tbrcmf_pcie_release_irq(devinfo);\n' in pcie_remove
        pcie_remove = pcie_remove.replace('\tbrcmf_pcie_release_irq(devinfo);\n', '', 1)
        pcie_remove = pcie_remove.replace(
            '\tbrcmf_free(&pdev->dev);\n',
            '\tbrcmf_free(&pdev->dev);\n\tbrcmf_pcie_release_irq(devinfo);\n',
            1,
        )
    elif args.mutation == 'reset-irq-after-reset':
        assert '\tbrcmf_pcie_release_irq(devinfo);\n' in pcie_reset
        pcie_reset = pcie_reset.replace('\tbrcmf_pcie_release_irq(devinfo);\n', '', 1)
        pcie_reset = pcie_reset.replace(
            '\tbrcmf_detach(dev);\n',
            '\tbrcmf_detach(dev);\n\tbrcmf_pcie_release_irq(devinfo);\n',
            1,
        )
    elif args.mutation == 'remove-reset-after-detach':
        assert '\tbrcmf_pcie_reset_device(devinfo);\n' in pcie_remove
        pcie_remove = pcie_remove.replace('\tbrcmf_pcie_reset_device(devinfo);\n', '', 1)
        pcie_remove = pcie_remove.replace(
            '\tbrcmf_detach(&pdev->dev);\n',
            '\tbrcmf_detach(&pdev->dev);\n\tbrcmf_pcie_reset_device(devinfo);\n',
            1,
        )

    items = re.findall(r'^#define BRCMF_PCIE_FW_(?:CODE|NVRAM|CLM|TXCAP|SIG)\s+\d+$',
                       source, re.M)
    setup = '\n'.join(items) + '\n' + function(source, 'brcmf_pcie_setup')
    code = PREFIX + setup + reset_device + release_irq + pcie_reset + pcie_remove + TESTS

    def run(out):
        out.mkdir(parents=True, exist_ok=True)
        cfile = out / 'controls.c'
        cfile.write_text(code)
        exe = out / 'controls'
        subprocess.run(
            ['clang', '-std=gnu11', '-O1', '-g', '-fsanitize=address,undefined',
             '-fno-sanitize-recover=all', str(cfile), '-o', str(exe)],
            check=True,
        )
        res = subprocess.run([str(exe)], capture_output=True, text=True)
        receipt = {'exit': res.returncode, 'stdout': res.stdout, 'stderr': res.stderr}
        (out / 'results.json').write_text(json.dumps(receipt, indent=2) + '\n')
        print(json.dumps(receipt))
        return res.returncode

    if args.out:
        raise SystemExit(run(args.out))
    with tempfile.TemporaryDirectory(prefix='brcmf-pcie-reset-irq-') as temp:
        raise SystemExit(run(Path(temp)))


if __name__ == '__main__':
    main()
