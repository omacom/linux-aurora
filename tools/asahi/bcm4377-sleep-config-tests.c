// SPDX-License-Identifier: GPL-2.0-only
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <setjmp.h>
#include <stdio.h>
#include <string.h>
typedef uint32_t u32;
#define U32_MAX UINT32_MAX
#define BIT(n) (1U << (n))
#define dev_info(...) ((void)0)
#define dev_err(...) ((void)0)
#define WRITE_ONCE(x, v) ((x) = (v))
static int pcibios_err_to_errno(int err)
{
	return err ? -EIO : 0;
}
struct device {
	int unused;
};
struct pci_dev {
	int unused;
};
struct hardware {
	u32 bar0_window1, bar0_window2, bar0_core2_window2;
	bool has_bar0_core2_window2, clear_pciecfg_subsystem_ctrl_bit19;
};
struct bcm4377_data {
	struct pci_dev *pdev;
	struct hardware *hw;
	uint64_t dma_window_base;
	bool irq_blocked;
	bool windows_reset;
};
static struct pci_dev pci;
static struct hardware hw = { 0x18002000, 0x18109000, 0x18106000, true, false };
static struct bcm4377_data data = { .pdev = &pci, .hw = &hw };
static bool owned, physical, ignore_window;
static unsigned int ops, writes, fail;
static u32 cfg[64];
static jmp_buf fatal;
static struct pci_dev *to_pci_dev(struct device *d)
{
	(void)d;
	return &pci;
}
static struct bcm4377_data *pci_get_drvdata(struct pci_dev *d)
{
	(void)d;
	return &data;
}
static bool apple_radio_sleep_owned(struct device *d)
{
	(void)d;
	return owned;
}
static bool pm_resume_via_firmware(void)
{
	return physical;
}
static int pci_read_config_dword(struct pci_dev *d, unsigned int off, u32 *v)
{
	(void)d;
	if (++ops == fail)
		return 0x87;
	*v = cfg[off / 4];
	return 0;
}
static int pci_write_config_dword(struct pci_dev *d, unsigned int off, u32 v)
{
	(void)d;
	writes++;
	if (++ops == fail)
		return 0x87;
	if (!(ignore_window && off == 0x80))
		cfg[off / 4] = v;
	return 0;
}
#define panic(...) longjmp(fatal, 1)
/* ACTUAL */
static void fresh(void)
{
	owned = physical = true;
	ignore_window = false;
	data.dma_window_base = 0;
	data.irq_blocked = false;
	data.windows_reset = false;
	ops = writes = fail = 0;
	memset(cfg, 0, sizeof(cfg));
	cfg[0x88 / 4] = BIT(19) | 0x80;
}
int main(void)
{
	struct device dev = {};

	fresh();

	assert(!bcm4377_resume_noirq(&dev));
	/* Pending MSIs stay out until normal resume verifies the boot ROM. */
	assert(data.irq_blocked && !data.windows_reset);
	assert(cfg[0x80 / 4] == hw.bar0_window1);
	assert(cfg[0x70 / 4] == hw.bar0_window2);
	assert(cfg[0x74 / 4] == 0x18011000);
	assert(cfg[0x78 / 4] == hw.bar0_core2_window2);
	assert(cfg[0x84 / 4] == 0x19000000);
	assert(cfg[0x88 / 4] == (BIT(19) | BIT(16) | 0x80));
	unsigned int count = ops;

	fresh();

	owned = false;
	assert(!bcm4377_resume_noirq(&dev));
	assert(!ops && data.irq_blocked && !data.windows_reset);

	/* Retained s2idle keeps BAR0_WINDOW1 programmed: no writes, no MSI block. */
	fresh();
	physical = false;
	cfg[0x80 / 4] = hw.bar0_window1;
	assert(!bcm4377_resume_noirq(&dev));
	assert(ops == 1 && !writes && !data.irq_blocked && !data.windows_reset);

	/* Absent PCIe endpoint on s2idle (0xffffffff or config read error): skip writes. */
	fresh();
	physical = false;
	cfg[0x80 / 4] = U32_MAX;
	assert(!bcm4377_resume_noirq(&dev));
	assert(ops == 1 && !writes && !data.irq_blocked && !data.windows_reset);
	fresh();
	physical = false;
	fail = 1;
	assert(!bcm4377_resume_noirq(&dev));
	assert(ops == 1 && !writes && !data.irq_blocked && !data.windows_reset);

	/* s2idle that reset the radio (BAR0_WINDOW1 == 0): restore windows and arm ROM check. */
	fresh();
	owned = false;
	physical = false;
	data.dma_window_base = 1ULL << 40;
	assert(!bcm4377_resume_noirq(&dev));
	assert(data.irq_blocked && data.windows_reset && ops == count);
	assert(cfg[0x80 / 4] == hw.bar0_window1);
	assert(cfg[0x70 / 4] == hw.bar0_window2);
	assert(cfg[0x74 / 4] == 0x18011000);
	assert(cfg[0x78 / 4] == hw.bar0_core2_window2);
	assert(cfg[0x84 / 4] == 0x19000000);
	assert(cfg[0x88 / 4] == (BIT(19) | BIT(16) | 0x80));

	/* Unmanaged high-window firmware sleep with reset windows: restore and arm ROM check. */
	fresh();
	owned = false;
	physical = true;
	data.dma_window_base = 1ULL << 40;
	assert(!bcm4377_resume_noirq(&dev));
	assert(data.irq_blocked && data.windows_reset && ops == count);
	assert(cfg[0x80 / 4] == hw.bar0_window1);

	/* Unmanaged window restore failure returns -EIO without panicking. */
	for (unsigned int i = 2; i <= count; i++) {
		fresh();
		owned = false;
		physical = false;
		fail = i;
		assert(bcm4377_resume_noirq(&dev) == -EIO);
		assert(ops == i && data.irq_blocked && !data.windows_reset);
	}
	fresh();
	owned = false;
	physical = false;
	ignore_window = true;
	assert(bcm4377_resume_noirq(&dev) == -EIO);
	assert(data.irq_blocked && !data.windows_reset);

	/* The managed shared high-window radio keeps its firmware: no ROM check follows. */
	fresh();
	data.dma_window_base = 1ULL << 40;
	assert(!bcm4377_resume_noirq(&dev));
	assert(!data.irq_blocked && !data.windows_reset && ops == count);
	for (unsigned int i = 1; i <= count; i++) {
		fresh();
		fail = i;
		if (!setjmp(fatal)) {
			bcm4377_resume_noirq(&dev);
			assert(0);
		}
		assert(ops == i);
	}
	fresh();
	ignore_window = true;
	if (!setjmp(fatal)) {
		bcm4377_resume_noirq(&dev);
		assert(0);
	}
	puts("PASS: private PCI windows, MSI guard, s2idle reset, retained skip and failures");
	return 0;
}
