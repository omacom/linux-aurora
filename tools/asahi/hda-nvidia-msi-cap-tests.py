#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host tests for azx_init_pci() PCI capability overlap guards in snd-hda-intel."""
from pathlib import Path
import argparse
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / 'sound/hda/controllers/intel.c'


def extract_azx_init_pci(source, mutation=None):
    start = source.index('static void update_pci_byte(')
    end = source.index('\n/*\n * In BXT-P A0,', start)
    code = source[start:end]
    if mutation == 'drop-nvidia-cap-guard':
        target = 'if (snoop_type == AZX_SNOOP_TYPE_NVIDIA &&\n\t    !azx_pci_reg_in_std_cap(chip->pci, NVIDIA_HDA_OSTRM_COH, 3))'
        assert target in code, 'mutation target missing'
        code = code.replace(target, 'if (snoop_type == AZX_SNOOP_TYPE_NVIDIA)', 1)
    elif mutation == 'drop-tcsel-cap-guard':
        target = 'if (!(chip->driver_caps & AZX_DCAPS_NO_TCSEL) &&\n\t    !azx_pci_reg_in_std_cap(chip->pci, AZX_PCIREG_TCSEL, 1))'
        assert target in code, 'mutation target missing'
        code = code.replace(target, 'if (!(chip->driver_caps & AZX_DCAPS_NO_TCSEL))', 1)
    elif mutation == 'drop-msi-read-fallback':
        target = 'unsigned int msi_len = 24;'
        assert target in code, 'mutation target missing'
        code = code.replace(target, 'unsigned int msi_len = 0;', 1)
    elif mutation is not None:
        raise SystemExit(f'unknown mutation: {mutation}')
    return code


HARNESS_PREFIX = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;

#define PCI_PM_SIZEOF			8
#define PCI_MSI_FLAGS			0x02
#define PCI_MSI_FLAGS_64BIT		0x0080
#define PCI_MSI_FLAGS_MASKBIT		0x0100
#define PCI_CAP_MSIX_SIZEOF		12
#define PCI_EXP_FLAGS_VERS		0x000f
#define PCI_EXP_FLAGS_TYPE		0x00f0
#define PCI_EXP_TYPE_RC_END		0x9
#define PCI_CAP_EXP_RC_ENDPOINT_SIZEOF_V1 12
#define PCI_CAP_EXP_ENDPOINT_SIZEOF_V1	20
#define PCI_CAP_EXP_RC_ENDPOINT_SIZEOF_V2 0x2c
#define PCI_CAP_EXP_ENDPOINT_SIZEOF_V2	0x34

#define AZX_PCIREG_TCSEL		0x44
#define ATI_SB450_HDAUDIO_MISC_CNTR2_ADDR 0x42
#define ATI_SB450_HDAUDIO_ENABLE_SNOOP	0x02
#define NVIDIA_HDA_TRANSREG_ADDR	0x4e
#define NVIDIA_HDA_ENABLE_COHBITS	0x0f
#define NVIDIA_HDA_ISTRM_COH		0x4d
#define NVIDIA_HDA_OSTRM_COH		0x4c
#define NVIDIA_HDA_ENABLE_COHBIT	0x01
#define INTEL_SCH_HDA_DEVC		0x78
#define INTEL_SCH_HDA_DEVC_NOSNOOP	(1 << 11)

#define AZX_DCAPS_NO_TCSEL		(1 << 0)

enum {
	AZX_SNOOP_TYPE_NONE,
	AZX_SNOOP_TYPE_SCH,
	AZX_SNOOP_TYPE_ATI,
	AZX_SNOOP_TYPE_NVIDIA,
};

struct device { int dummy; };
struct snd_card { struct device *dev; };
struct pci_dev {
	u8 cfg[256];
	u8 ro_mask[256];
	u8 pm_cap;
	u8 msi_cap;
	u8 msix_cap;
	u8 pcie_cap;
	u16 pcie_flags_reg;
	int read_word_err;
};

struct azx {
	struct pci_dev *pci;
	struct snd_card *card;
	unsigned int driver_caps;
	int snoop_type;
	bool snoop;
};

#define dev_dbg(dev, fmt, ...) do { (void)(dev); } while (0)

static inline u16 pcie_caps_reg(const struct pci_dev *dev)
{
	return dev->pcie_flags_reg;
}

static inline int pci_pcie_type(const struct pci_dev *dev)
{
	return (pcie_caps_reg(dev) & PCI_EXP_FLAGS_TYPE) >> 4;
}

static int azx_get_snoop_type(struct azx *chip) { return chip->snoop_type; }
static bool azx_snoop(struct azx *chip) { return chip->snoop; }

static int pci_read_config_byte(struct pci_dev *dev, int pos, u8 *val)
{
	*val = dev->cfg[pos];
	return 0;
}

static int pci_write_config_byte(struct pci_dev *dev, int pos, u8 val)
{
	u8 ro = dev->ro_mask[pos];

	dev->cfg[pos] = (dev->cfg[pos] & ro) | (val & ~ro);
	return 0;
}

static int pci_read_config_word(struct pci_dev *dev, int pos, u16 *val)
{
	if (dev->read_word_err)
		return dev->read_word_err;
	*val = (u16)dev->cfg[pos] | ((u16)dev->cfg[pos + 1] << 8);
	return 0;
}

static int pci_write_config_word(struct pci_dev *dev, int pos, u16 val)
{
	pci_write_config_byte(dev, pos, val & 0xff);
	pci_write_config_byte(dev, pos + 1, val >> 8);
	return 0;
}
'''

HARNESS_TESTS = r'''
static u32 read_le32(const u8 *p)
{
	return (u32)p[0] | ((u32)p[1] << 8) | ((u32)p[2] << 16) | ((u32)p[3] << 24);
}

static void write_le32(u8 *p, u32 v)
{
	p[0] = v & 0xff;
	p[1] = (v >> 8) & 0xff;
	p[2] = (v >> 16) & 0xff;
	p[3] = (v >> 24) & 0xff;
}

static void write_le16(u8 *p, u16 v)
{
	p[0] = v & 0xff;
	p[1] = (v >> 8) & 0xff;
}

int main(void)
{
	struct device dev = { };
	struct snd_card card = { .dev = &dev };

	/* 1. RTX 5070 GB205 HDA (10de:2f80): PM@0x40, 64-bit maskable MSI@0x48,
	 * PCI_MSI_ADDRESS_LO at 0x4c..0x4f restored to 0xfffff000 before resume.
	 */
	{
		struct pci_dev pci = {
			.pm_cap = 0x40,
			.msi_cap = 0x48,
			.pcie_cap = 0x60,
			.pcie_flags_reg = 0x0002,
		};
		struct azx chip = {
			.pci = &pci,
			.card = &card,
			.snoop_type = AZX_SNOOP_TYPE_NVIDIA,
			.snoop = true,
		};

		pci.cfg[0x44] = 0x03; /* PMCSR bits 1:0 nonzero sentinel */
		write_le16(&pci.cfg[0x48 + PCI_MSI_FLAGS],
			   PCI_MSI_FLAGS_64BIT | PCI_MSI_FLAGS_MASKBIT);
		write_le32(&pci.cfg[0x4c], 0xfffff000U);
		pci.ro_mask[0x4c] = 0x03; /* PCI MSI address low alignment bits */

		azx_init_pci(&chip);

		assert(read_le32(&pci.cfg[0x4c]) == 0xfffff000U);
		assert(pci.cfg[0x44] == 0x03);
	}

	/* 2. Legacy NVIDIA MCP HDA: no standard caps overlapping 0x4c..0x4e
	 * (PM cap sits at 0x50, MSI cap at 0x58). Legacy snoop bits and TCSEL
	 * must still be written.
	 */
	{
		struct pci_dev pci = {
			.pm_cap = 0x50,
			.msi_cap = 0x58,
		};
		struct azx chip = {
			.pci = &pci,
			.card = &card,
			.snoop_type = AZX_SNOOP_TYPE_NVIDIA,
			.snoop = true,
		};

		pci.cfg[0x44] = 0x57;
		azx_init_pci(&chip);

		assert(pci.cfg[0x44] == 0x50);
		assert(pci.cfg[NVIDIA_HDA_TRANSREG_ADDR] == NVIDIA_HDA_ENABLE_COHBITS);
		assert(pci.cfg[NVIDIA_HDA_ISTRM_COH] == NVIDIA_HDA_ENABLE_COHBIT);
		assert(pci.cfg[NVIDIA_HDA_OSTRM_COH] == NVIDIA_HDA_ENABLE_COHBIT);
	}

	/* 3. Config read error on PCI_MSI_FLAGS must conservatively protect 24B. */
	{
		struct pci_dev pci = {
			.msi_cap = 0x48,
			.read_word_err = -5,
		};
		struct azx chip = {
			.pci = &pci,
			.card = &card,
			.snoop_type = AZX_SNOOP_TYPE_NVIDIA,
			.snoop = true,
		};

		write_le32(&pci.cfg[0x4c], 0xfffff000U);
		azx_init_pci(&chip);
		assert(read_le32(&pci.cfg[0x4c]) == 0xfffff000U);
	}

	/* 4. 32-bit non-maskable MSI@0x40 spans 0x40..0x4b (protects 0x44, not 0x4c). */
	{
		struct pci_dev pci = {
			.msi_cap = 0x40,
		};
		struct azx chip = {
			.pci = &pci,
			.card = &card,
			.snoop_type = AZX_SNOOP_TYPE_NVIDIA,
			.snoop = true,
		};

		write_le16(&pci.cfg[0x40 + PCI_MSI_FLAGS], 0);
		pci.cfg[0x44] = 0x05;
		azx_init_pci(&chip);

		assert(pci.cfg[0x44] == 0x05);
		assert(pci.cfg[NVIDIA_HDA_TRANSREG_ADDR] == NVIDIA_HDA_ENABLE_COHBITS);
		assert(pci.cfg[NVIDIA_HDA_ISTRM_COH] == NVIDIA_HDA_ENABLE_COHBIT);
		assert(pci.cfg[NVIDIA_HDA_OSTRM_COH] == NVIDIA_HDA_ENABLE_COHBIT);
	}

	/* 5. 64-bit non-maskable MSI@0x40 spans 0x40..0x4f (protects both 0x44 and 0x4c..0x4e). */
	{
		struct pci_dev pci = {
			.msi_cap = 0x40,
		};
		struct azx chip = {
			.pci = &pci,
			.card = &card,
			.snoop_type = AZX_SNOOP_TYPE_NVIDIA,
			.snoop = true,
		};

		write_le16(&pci.cfg[0x40 + PCI_MSI_FLAGS], PCI_MSI_FLAGS_64BIT);
		pci.cfg[0x44] = 0x05;
		write_le32(&pci.cfg[0x4c], 0x12345600U);
		azx_init_pci(&chip);

		assert(pci.cfg[0x44] == 0x05);
		assert(read_le32(&pci.cfg[0x4c]) == 0x12345600U);
	}

	/* 6. PCIe v1 RCiEP@0x40 spans 0x40..0x4b (protects 0x44, not 0x4c..0x4e). */
	{
		struct pci_dev pci = {
			.pcie_cap = 0x40,
			.pcie_flags_reg = 0x0001 | (PCI_EXP_TYPE_RC_END << 4),
		};
		struct azx chip = {
			.pci = &pci,
			.card = &card,
			.snoop_type = AZX_SNOOP_TYPE_NVIDIA,
			.snoop = true,
		};

		pci.cfg[0x44] = 0x05;
		azx_init_pci(&chip);

		assert(pci.cfg[0x44] == 0x05);
		assert(pci.cfg[NVIDIA_HDA_TRANSREG_ADDR] == NVIDIA_HDA_ENABLE_COHBITS);
		assert(pci.cfg[NVIDIA_HDA_ISTRM_COH] == NVIDIA_HDA_ENABLE_COHBIT);
		assert(pci.cfg[NVIDIA_HDA_OSTRM_COH] == NVIDIA_HDA_ENABLE_COHBIT);
	}

	return 0;
}
'''


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mutation',
                        choices=('drop-nvidia-cap-guard',
                                 'drop-tcsel-cap-guard',
                                 'drop-msi-read-fallback'))
    args = parser.parse_args()
    body = extract_azx_init_pci(SOURCE.read_text(), args.mutation)
    with tempfile.TemporaryDirectory(prefix='hda-nvidia-msi-cap-') as directory:
        src = Path(directory) / 'test.c'
        exe = Path(directory) / 'test'
        src.write_text(HARNESS_PREFIX + '\n' + body + '\n' + HARNESS_TESTS)
        subprocess.run(['cc', '-std=gnu11', '-Wall', '-Wextra', '-Werror',
                        '-Wno-unused-function', '-Wno-unused-parameter',
                        str(src), '-o', str(exe)], check=True)
        result = subprocess.run([str(exe)], check=False)
        if result.returncode:
            raise SystemExit(result.returncode)
    print('hda-nvidia-msi-cap: PASS')


if __name__ == '__main__':
    main()
