// SPDX-License-Identifier: GPL-2.0-only
/* Host test of apple_pciec_msi_slice(): the T6030 PCIe-C MSI slice shapes. */
#include <assert.h>
#include <stdbool.h>
#include <stdio.h>
#include "../../drivers/pci/controller/pcie-apple-t8122.h"

int main(void)
{
	unsigned int irq, n;

	/* Legacy boot DT: no base, the global window. Corrected to the bridge's slice. */
	irq = 1342; n = 512;
	assert(apple_pciec_msi_slice(false, 0, 32, 1342, &irq, &n) == 1);
	assert(irq == 1374 && n == 32);
	irq = 1342; n = 512;
	assert(apple_pciec_msi_slice(false, 0, 96, 1342, &irq, &n) == 1 && irq == 1438);
	/* Per-slice description: accepted as is. */
	irq = 1374; n = 32;
	assert(apple_pciec_msi_slice(true, 32, 32, 1342, &irq, &n) == 0 && irq == 1374 && n == 32);
	/* Global window with a base (42d2e45a's shape): refused. */
	irq = 1342; n = 512;
	assert(apple_pciec_msi_slice(true, 32, 32, 1342, &irq, &n) < 0);
	/* A base that is not this aperture's, or a misplaced line: refused. */
	irq = 1406; n = 32;
	assert(apple_pciec_msi_slice(true, 64, 32, 1342, &irq, &n) < 0);
	irq = 1375; n = 32;
	assert(apple_pciec_msi_slice(true, 32, 32, 1342, &irq, &n) < 0);
	/* No base outside T6030's legacy shape: refused. */
	irq = 2103; n = 32;
	assert(apple_pciec_msi_slice(false, 0, 32, 2071, &irq, &n) < 0);
	/* T6040's per-slice shape still accepted. */
	irq = 2103; n = 32;
	assert(apple_pciec_msi_slice(true, 32, 32, 2071, &irq, &n) == 0);
	/* T6031 multi-die AIC (window 1854, slices 0x20/0x40/0x60) via generic window helper. */
	assert(apple_t8122_msi_window(32, 1886, 32) == 1854);
	assert(apple_t8122_msi_window(64, 1918, 32) == 1854);
	assert(apple_t8122_msi_window(96, 1950, 32) == 1854);
	irq = 1886; n = 32;
	assert(apple_pciec_msi_slice(true, 32, 32, 1854, &irq, &n) == 0 && irq == 1886);
	irq = 1918; n = 32;
	assert(apple_pciec_msi_slice(true, 64, 64, 1854, &irq, &n) == 0 && irq == 1918);
	irq = 1950; n = 32;
	assert(apple_pciec_msi_slice(true, 96, 96, 1854, &irq, &n) == 0 && irq == 1950);
	/* Interrupt specifier parsing: single-die and per-die MSI windows. */
	assert(apple_pciec_msi_irq_index(3, 0, 1374, 1, 0, 1, -1) == 1);
	assert(apple_pciec_msi_irq_index(3, 0, 1374, 1, 0, 1, 0) == 1);
	assert(apple_pciec_msi_irq_index(4, 0, 0, 1886, 1, 1, 0) == 2);
	/* J575d front ports use the same slices as the first two rear ports, on die 1. */
	assert(apple_pciec_msi_irq_index(4, 0, 1, 1886, 1, 1, 1) == 2);
	assert(apple_pciec_msi_irq_index(4, 0, 1, 1918, 1, 1, 1) == 2);
	/* J775d reuses the first two rear MSI slices on the front die. */
	assert(apple_pciec_msi_irq_index(4, 0, 0, 1952, 1, 1, 0) == 2);
	assert(apple_pciec_msi_irq_index(4, 0, 1, 1952, 1, 1, 1) == 2);
	assert(apple_pciec_msi_irq_index(4, 0, 1, 1984, 1, 1, 1) == 2);
	assert(apple_pciec_msi_irq_index(4, 0, 0, 1952, 1, 1, 1) < 0);
	assert(apple_pciec_msi_irq_index(4, 0, 1, 1984, 1, 1, 0) < 0);
	/* Disallowed multi-die, mismatched die, wrong type/flags or wrong cell count. */
	assert(apple_pciec_msi_irq_index(4, 0, 0, 1886, 1, 1, 1) < 0);
	assert(apple_pciec_msi_irq_index(4, 0, 0, 1886, 1, 1, -1) < 0);
	assert(apple_pciec_msi_irq_index(4, 0, 1, 1886, 1, 1, 0) < 0);
	assert(apple_pciec_msi_irq_index(4, 1, 0, 1886, 1, 1, 0) < 0);
	assert(apple_pciec_msi_irq_index(4, 0, 0, 1886, 4, 1, 0) < 0);
	assert(apple_pciec_msi_irq_index(3, 1, 1374, 1, 0, 1, 0) < 0);
	assert(apple_pciec_msi_irq_index(3, 0, 1374, 4, 0, 1, 0) < 0);
	assert(apple_pciec_msi_irq_index(2, 0, 1374, 1, 0, 1, 0) < 0);
	assert(apple_pciec_msi_irq_index(5, 0, 0, 1886, 1, 1, 0) < 0);
	puts("pcie-apple-msi-slice-tests: OK");
	return 0;
}
