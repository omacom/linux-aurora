/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef ASAHI_G17_FABRIC_SLEEP_H
#define ASAHI_G17_FABRIC_SLEEP_H

#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/types.h>

/*
 * AGX fabric (GFXCAXI2AF) window inside the GPU "sgx" MMIO region (sgx + 0x1000000).
 *
 * iBoot programs credit/QoS, timeout, bridge, and auto-gating tunables here at
 * boot. When ps_gfx powers off at deep-sleep commit these registers reset to
 * hardware defaults; in particular, losing +0x600 pins ps_gfx PS_AUTO at 0xf
 * and breaks firmware-managed idle power-off until reboot (same hardware
 * mechanism as AGX_FABRIC save/restore in sleep-t8103.h / sleep-t8112.h).
 *
 * The boot-programmed values are snapshotted once from the live machine while
 * ps_gfx is held active and restored on wake (write-on-diff) right after
 * asahi_g17_power_raise() brings ps_gfx active, before auto-PM is re-enabled
 * and before GPU firmware restarts. +0x000 is restored last so global control
 * takes effect only after all credit tables, timeouts, and gating settings are
 * in place.
 */
#define SGX_AGX_FABRIC		0x1000000
#define SGX_AGX_FABRIC_SIZE	0x1000

static const u16 asahi_g16_fabric_offs[] = {
	/* Credit / QoS tables */
	0x200, 0x204, 0x208, 0x20c, 0x210,
	0x240, 0x244, 0x248, 0x24c, 0x250, 0x254,
	0x280, 0x284, 0x288, 0x28c, 0x290,
	0x2c0, 0x2c4, 0x2c8, 0x2cc, 0x2d0, 0x2d4,
	/* Timeouts & bridge enables */
	0x034, 0x038, 0x104, 0x108,
	/* Auto-gating & PM control */
	0x600, 0xc00,
	/* Global control last */
	0x000,
};

struct asahi_g16_fabric_snapshot {
	u32 saved[ARRAY_SIZE(asahi_g16_fabric_offs)];
	bool valid;
};

static inline void asahi_g16_fabric_snapshot_capture(struct asahi_g16_fabric_snapshot *snap,
						     void __iomem *io)
{
	size_t i;

	for (i = 0; i < ARRAY_SIZE(asahi_g16_fabric_offs); i++)
		snap->saved[i] = readl(io + asahi_g16_fabric_offs[i]);
	snap->valid = true;
}

static inline unsigned int
asahi_g16_fabric_snapshot_restore(const struct asahi_g16_fabric_snapshot *snap,
				  void __iomem *io)
{
	unsigned int restored = 0;
	size_t i;

	if (!snap->valid)
		return 0;

	for (i = 0; i < ARRAY_SIZE(asahi_g16_fabric_offs); i++) {
		u16 off = asahi_g16_fabric_offs[i];

		if (readl(io + off) != snap->saved[i]) {
			writel(snap->saved[i], io + off);
			restored++;
		}
	}

	if (restored)
		(void)readl(io + asahi_g16_fabric_offs[ARRAY_SIZE(asahi_g16_fabric_offs) - 1]);

	return restored;
}

#endif /* ASAHI_G17_FABRIC_SLEEP_H */
