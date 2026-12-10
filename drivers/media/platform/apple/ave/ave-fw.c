// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple AVE video encoder: firmware lifecycle
 *
 * The bootloader leaves the coprocessor firmware in two reserved, DART-mapped
 * segments: TEXT and DATA. Running the firmware changes DATA, so the driver
 * keeps a copy of DATA taken before the first boot and puts it back before
 * every later boot. That lets the coprocessor lose power (runtime PM, system
 * sleep) and start again from the same state as the first time.
 *
 * Copyright The Aurora Silicon Contributors
 */
#include <linux/crc32.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/hex.h>
#include <linux/io.h>
#include <linux/iommu.h>
#include <linux/iopoll.h>
#include <linux/limits.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/seq_file.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <linux/vmalloc.h>

#include "ave.h"
#include "ave-regs.h"

static bool ave_allow_unqualified_t6031;
module_param_named(allow_unqualified_t6031, ave_allow_unqualified_t6031, bool, 0444);
MODULE_PARM_DESC(allow_unqualified_t6031,
		 "Owner opt-in: boot and encode on the unqualified T6031 27.2 (26B123/26B131) build; default 0 keeps it probe-only");

/*
 * Only the exact pinned 27.2 build: ave_t6031 pins its TEXT/DATA sizes and
 * TEXT CRC, and pre-27.2 builds chain to ave_t6031_probe_only.
 */
bool ave_boot_qualified_for(const struct ave_dev *ave, bool allow_t6031)
{
	return ave->variant->boot_qualified ||
	       (allow_t6031 && ave->variant == &ave_t6031);
}

static bool ave_boot_qualified(const struct ave_dev *ave)
{
	return ave_boot_qualified_for(ave, ave_allow_unqualified_t6031);
}

/*
 * Legacy TEXT CRCs accepted at T8140 probe. Encoding separately requires
 * a layout from ave_layout_for_crc(); command formats change between builds.
 */
static const u32 ave_known_text_crc[] = {
	0x2ce7359e, /* encoder firmware 9003.78.0 */
	0x69c54454, /* encoder firmware 9003.78.0 (macOS 26.0.x) */
	AVE_FW_TEXT_CRC_T6040_25G83, /* encoder firmware 9003.78.0 / T6040 */
	AVE_FW_TEXT_CRC_T6041_25G83, /* encoder firmware 9003.78.0 / M4 Max */
	AVE_FW_TEXT_CRC_T8132_25G83, /* encoder firmware 9003.78.0 / T8132 */
	AVE_FW_TEXT_CRC_T6041_26B123, /* encoder firmware macOS 27.2 26B123 / M4 Max */
	AVE_FW_TEXT_CRC_T6040_26B123, /* encoder firmware macOS 27.2 26B123 / M4 Pro */
	AVE_FW_TEXT_CRC_T6050_26A428, /* encoder firmware macOS 27.0 26A428 / T6050 */
	AVE_FW_TEXT_CRC_T6050_26B123, /* encoder firmware 27.2 26B123 / T6050 */
	AVE_FW_TEXT_CRC_T6050_26C5035, /* encoder firmware macOS 27.3 26C5035r / T6050 */
	AVE_FW_TEXT_CRC_T6050_26B8125, /* encoder firmware macOS 27.2 26B8125 / T6050 */
	AVE_FW_TEXT_CRC_T8142_26A428, /* encoder firmware 9013.45.1, macOS 27.0 26A428 / T8142 */
	AVE_FW_TEXT_CRC_T8122_26B123, /* encoder firmware macOS 27.2 26B123 / T8122 */
	AVE_FW_TEXT_CRC_T6030_26B123, /* encoder firmware macOS 27.2 26B123 / T6030 */
	AVE_FW_TEXT_CRC_T6031_26B123, /* encoder firmware 9013.55.1, macOS 27.2 26B123 / T6031 */
	AVE_FW_TEXT_CRC_T8112_26B123, /* encoder firmware macOS 27.2 26B123 / T8112 */
	AVE_FW_TEXT_CRC_T8103_26B123, /* encoder firmware 9013.55.1, macOS 27.2 / T8103 */
	AVE_FW_TEXT_CRC_T6000_26B123, /* encoder firmware macOS 27.2 26B123 / T6000 */
	AVE_FW_TEXT_CRC_T6001_26B123, /* encoder firmware macOS 27.2 26B123 / T6001 */
	AVE_FW_TEXT_CRC_T8132_26B123, /* encoder firmware macOS 27.2 26B123 / T8132 */
	AVE_FW_TEXT_CRC_T8142_26B123, /* encoder firmware 9013.55.1, macOS 27.2 26B123 / T8142 */
	AVE_FW_TEXT_CRC_T8140_26B123, /* encoder firmware macOS 27.2 26B123 / T8140 */
	AVE_FW_TEXT_CRC_T8152_26B123, /* encoder firmware macOS 27.2 26B123 / T8152 */
	AVE_FW_TEXT_CRC_T8152_26B7124, /* encoder firmware macOS 27.2 26B7124 / T8152 J804 */
	0x460c7a7c, /* encoder firmware 6070.11.1 / T6000 */
	AVE_FW_TEXT_CRC_T6001_6070, /* encoder firmware 6070.11.1 / T6001 */
	0x25bfd039, /* encoder firmware 6070.11.1 / T8112 */
	AVE_FW_TEXT_CRC_T6020_6070, /* encoder firmware 6070.11.1 / T6020 */
	AVE_FW_TEXT_CRC_T6021_6070, /* encoder firmware 6070.11.1 / T6021 */
	AVE_FW_TEXT_CRC_T6022_6070, /* encoder firmware 6070.11.1 / T6022 */
};

/*
 * The binding allows exactly one string of 1-8 hex digits per encoder node.
 * kstrtou32() would also take a sign, a 0x prefix, a newline or extra leading
 * zeroes, and of_property_read_string() stops at the first NUL.
 */
static int ave_fw_parse_node_crc(const struct property *prop, u32 *crc)
{
	const char *str = prop->value;
	int i, digit, len = prop->length;
	u32 val = 0;

	if (!len || !str)
		return -ENODATA;
	if (str[len - 1])
		return -EILSEQ;
	if (len - 1 > 8)
		return -ERANGE;
	if (len < 2)
		return -EINVAL;

	for (i = 0; i < len - 1; i++) {
		digit = hex_to_bin(str[i]);
		if (digit < 0)
			return -EINVAL;
		val = val << 4 | digit;
	}
	*crc = val;
	return 0;
}

int ave_fw_read_crc(const struct device_node *np,
		    const struct device_node *chosen,
		    const char *name, u32 *crc)
{
	const struct property *prop = of_find_property(np, name, NULL);
	const char *str;
	int ret;

	if (prop)
		return ave_fw_parse_node_crc(prop, crc);

	if (!chosen)
		return -ENOENT;
	ret = of_property_read_string(chosen, name, &str);
	if (ret)
		return ret;
	return kstrtou32(str, 16, crc);
}

int ave_fw_read_variant_crc(const struct ave_variant *variant,
			    const struct device_node *np,
			    const struct device_node *chosen,
			    const char *name, u32 *crc)
{
	return ave_fw_read_crc(np,
			       variant && variant->require_local_crc ? NULL : chosen,
			       name, crc);
}

static int ave_fw_dt_crc(struct ave_dev *ave, const char *name, u32 *crc)
{
	struct device_node *chosen;
	int ret;

	ret = ave_fw_read_variant_crc(ave->variant, ave->dev->of_node, NULL,
				      name, crc);
	if (ret != -ENOENT || ave->variant->require_local_crc)
		return ret;

	chosen = of_find_node_by_path("/chosen");
	if (!chosen)
		return -ENOENT;
	ret = ave_fw_read_crc(NULL, chosen, name, crc);
	of_node_put(chosen);
	return ret;
}

/*
 * The iommu-addresses tuple <&dev iova-hi iova-lo size-hi size-lo> for
 * @phandle. A reservation shared by several encoders has one tuple each;
 * none, or two for the same device, is an error.
 */
static const __be32 *ave_fw_iommu_tuple(const __be32 *prop, int len,
					u32 phandle)
{
	const unsigned int cells = 5;
	const __be32 *match = NULL;

	if (!prop || len <= 0 || len % (cells * sizeof(u32)))
		return NULL;
	for (unsigned int i = 0; i < len / sizeof(u32); i += cells) {
		if (be32_to_cpup(prop + i) != phandle)
			continue;
		if (match)
			return NULL;
		match = prop + i;
	}
	return match;
}

static int ave_fw_segment(struct ave_dev *ave, unsigned int index,
			  struct ave_fw_segment *seg)
{
	struct device_node *np;
	struct resource res;
	const __be32 *prop;
	int len = 0, ret;

	np = of_parse_phandle(ave->dev->of_node, "memory-region", index);
	if (!np)
		return -ENOENT;
	if (!of_node_name_eq(np->parent, "reserved-memory") ||
	    !of_device_is_compatible(np, "apple,asc-mem") ||
	    !of_property_read_bool(np, "no-map")) {
		ret = -EINVAL;
		goto out;
	}
	ret = of_address_to_resource(np, 0, &res);
	if (ret)
		goto out;

	/*
	 * iommu-addresses = <&ave iova-hi iova-lo size-hi size-lo>, one tuple
	 * per encoder that shares the reservation.
	 */
	prop = of_get_property(np, "iommu-addresses", &len);
	prop = ave_fw_iommu_tuple(prop, len, ave->dev->of_node->phandle);
	if (!prop) {
		ret = -EINVAL;
		goto out;
	}
	seg->phys = res.start;
	seg->size = resource_size(&res);
	seg->iova = of_read_number(prop + 1, 2);
	if (!seg->size || seg->phys > PHYS_ADDR_MAX - seg->size ||
	    seg->iova > U64_MAX - seg->size ||
	    of_read_number(prop + 3, 2) != seg->size ||
	    !IS_ALIGNED(seg->phys, SZ_16K) || !IS_ALIGNED(seg->iova, SZ_16K))
		ret = -EINVAL;
out:
	of_node_put(np);
	return ret;
}

static int ave_fw_check_mapping(struct ave_dev *ave,
				const struct ave_fw_segment *seg)
{
	for (size_t off = 0; off < seg->size; off += SZ_16K)
		if (iommu_iova_to_phys(ave->domain, seg->iova + off) !=
		    seg->phys + off)
			return -EIO;
	return 0;
}

static int ave_fw_crc(const struct ave_fw_segment *seg, u32 *crc, void *copy)
{
	void *va = memremap(seg->phys, seg->size, MEMREMAP_WB);

	if (!va)
		return -ENOMEM;
	*crc = crc32_le(~0U, va, seg->size) ^ ~0U;
	if (copy)
		memcpy(copy, va, seg->size);
	memunmap(va);
	return 0;
}

/*
 * The firmware build is identified by its image CRC. The loader links TEXT
 * to DATA by writing the DATA address into one cell that is zero in the
 * image, so hash TEXT with that cell as the image has it. Any other value
 * in the cell means TEXT is not the build this variant expects.
 */
int ave_fw_text_id_crc(const void *text, size_t size, u32 cell_off,
		       u64 data_iova, u32 *crc)
{
	static const u8 zero[sizeof(u64)];
	u64 cell;

	if (cell_off > size || size - cell_off < sizeof(zero))
		return -EINVAL;
	/*
	 * The cell holds the firmware's own alias of DATA, which has the low
	 * 32 bits of DATA's DART address.
	 */
	cell = get_unaligned_le64(text + cell_off);
	if (cell && lower_32_bits(cell) != lower_32_bits(data_iova))
		return -ENODEV;
	*crc = crc32_le(~0U, text, cell_off);
	*crc = crc32_le(*crc, zero, sizeof(zero));
	*crc = crc32_le(*crc, text + cell_off + sizeof(zero),
			size - cell_off - sizeof(zero));
	*crc ^= ~0U;
	return 0;
}

bool ave_fw_known_crc(u32 crc)
{
	for (unsigned int i = 0; i < ARRAY_SIZE(ave_known_text_crc); i++)
		if (crc == ave_known_text_crc[i])
			return true;
	return false;
}

/* The TEXT CRC with the loader's per-boot word at @word_off zeroed. */
int ave_fw_text_boot_crc(const void *text, size_t size, u32 word_off,
			 u32 *crc)
{
	static const u8 zero[sizeof(u32)];

	if (word_off > size || size - word_off < sizeof(zero))
		return -EINVAL;
	*crc = crc32_le(~0U, text, word_off);
	*crc = crc32_le(*crc, zero, sizeof(zero));
	*crc = crc32_le(*crc, text + word_off + sizeof(zero),
			size - word_off - sizeof(zero));
	*crc ^= ~0U;
	return 0;
}

/*
 * A known TEXT CRC (the M4 Pro build) stays as it is; any other is retried
 * with the build's per-boot word at @word_off zeroed.
 */
static int ave_fw_text_boot_id(struct ave_dev *ave, u32 word_off, u32 *crc)
{
	void *va;
	int ret;

	if (ave_fw_known_crc(*crc))
		return 0;
	va = memremap(ave->text.phys, ave->text.size, MEMREMAP_WB);
	if (!va)
		return -ENOMEM;
	ret = ave_fw_text_boot_crc(va, ave->text.size, word_off, crc);
	memunmap(va);
	return ret;
}

static bool ave_fw_range_valid(u64 start, size_t size)
{
	return start && size && start <= U64_MAX - (size - 1);
}

/*
 * Whether the coprocessor's CPU reaches DATA through its DART's address
 * filter, at the alias the loader writes into the TEXT link cell (the M1's
 * encoder, behind the filter its DART names). Firmware without a link cell
 * addresses DATA at its DART address, which the filter does not pass on:
 * on the M5 Pro and Max the encoder DART's filter admits only register
 * windows.
 */
bool ave_fw_needs_data_alias(const struct ave_dev *ave)
{
	return ave->variant->text_link_cell &&
	       (ave->dapf || ave->variant->vcbar_text_phys);
}

/*
 * The TEXT CRC with both the 64-bit DATA link cell at @cell_off and the
 * 32-bit per-boot word at @word_off zeroed.
 */
int ave_fw_text_id_boot_crc(const void *text, size_t size, u32 cell_off,
			    u32 word_off, u32 *crc)
{
	static const u8 zero[sizeof(u64)];
	u32 a_off, a_len, b_off, b_len, c;

	if (word_off < cell_off) {
		a_off = word_off;
		a_len = sizeof(u32);
		b_off = cell_off;
		b_len = sizeof(u64);
	} else {
		a_off = cell_off;
		a_len = sizeof(u64);
		b_off = word_off;
		b_len = sizeof(u32);
	}
	if (a_off > size || size - a_off < a_len ||
	    b_off < a_off + a_len || b_off > size || size - b_off < b_len)
		return -EINVAL;
	c = crc32_le(~0U, text, a_off);
	c = crc32_le(c, zero, a_len);
	c = crc32_le(c, text + a_off + a_len, b_off - (a_off + a_len));
	c = crc32_le(c, zero, b_len);
	c = crc32_le(c, text + b_off + b_len, size - (b_off + b_len));
	*crc = c ^ ~0U;
	return 0;
}

static int ave_fw_text_id(struct ave_dev *ave, const struct ave_fw_build *build,
			  u32 *crc)
{
	u32 boot_word = build && build->text_boot_word ?
				build->text_boot_word :
				ave->variant->text_boot_word;
	void *va;
	int ret;

	if (!ave->variant->text_link_cell)
		return boot_word ? ave_fw_text_boot_id(ave, boot_word, crc) : 0;
	va = memremap(ave->text.phys, ave->text.size, MEMREMAP_WB);
	if (!va)
		return -ENOMEM;
	ret = ave_fw_text_id_crc(va, ave->text.size,
				 ave->variant->text_link_cell, ave->data.iova,
				 crc);
	if (!ret && boot_word && !ave_fw_known_crc(*crc))
		ret = ave_fw_text_id_boot_crc(va, ave->text.size,
					      ave->variant->text_link_cell,
					      boot_word, crc);
	/* The cell is in bounds once the identity accepted it. */
	if (!ret)
		ave->data_alias = get_unaligned_le64(va + ave->variant->text_link_cell);
	memunmap(va);
	return ret;
}

/*
 * The variant's build with these segment sizes and, unless crc is 0, this
 * TEXT CRC, or NULL. Builds may share segment sizes; the CRC tells them apart.
 */
static const struct ave_fw_build *ave_fw_find_build(const struct ave_variant *v,
						    size_t text, size_t data, u32 crc)
{
	for (unsigned int i = 0; i < v->build_count; i++)
		if (text == v->builds[i].text_size && data == v->builds[i].data_size &&
		    (!crc || crc == v->builds[i].text_crc))
			return &v->builds[i];
	return NULL;
}

/*
 * Whether TEXT/DATA segments of these sizes are a build the variant pins.
 * ave_fw_probe() refuses the firmware when they are not.
 */
bool ave_fw_sizes_match(const struct ave_variant *v, size_t text, size_t data)
{
	if (v->build_count)
		return ave_fw_find_build(v, text, data, 0);
	return text == v->fw_text_size && data == v->fw_data_size;
}

/*
 * The variant for the build the bootloader preloaded: the matched one, or
 * the first of its later builds whose segment sizes these are. Sizes alone
 * pick the variant; ave_fw_probe() then refuses a TEXT CRC that is not the
 * picked build's, so later builds of one encoder need sizes of their own.
 */
const struct ave_variant *ave_fw_select_build(const struct ave_variant *v,
					      size_t text, size_t data)
{
	for (const struct ave_variant *n = v; n; n = n->next_build)
		if (ave_fw_sizes_match(n, text, data))
			return n;
	return v;
}

/*
 * T6034 inherits the T6031 peripheral nodes (compatible = "apple,t6031-ave")
 * but runs a distinct firmware build and device ID. Keep T6034 and any
 * non-T6031 root strictly probe-only.
 */
const struct ave_variant *ave_fw_guard_variant(const struct ave_variant *v,
					       bool is_t6031_compat,
					       bool is_t6031_machine,
					       bool is_t6034_machine)
{
	if (is_t6031_compat && (is_t6034_machine || !is_t6031_machine))
		return &ave_m3;
	return v;
}

int ave_t6031_engine_index(u64 codec_base)
{
	switch (codec_base) {
	case AVE_T6031_AVE0_CODEC_BASE:
		return 0;
	case AVE_T6031_AVE1_CODEC_BASE:
		return 1;
	default:
		return -ENODEV;
	}
}

bool ave_t6031_dart_matches_engine(int engine, u64 dart_phys)
{
	if (engine == 0)
		return dart_phys == AVE_T6031_AVE0_DART0_BASE ||
		       dart_phys == AVE_T6031_AVE0_DART1_BASE;
	if (engine == 1)
		return dart_phys == AVE_T6031_AVE1_DART0_BASE ||
		       dart_phys == AVE_T6031_AVE1_DART1_BASE;
	return false;
}

int ave_t6031_check_resources(u64 codec_base, unsigned int n_darts,
			      const phys_addr_t *dart_phys, bool dart_map_err)
{
	int engine = ave_t6031_engine_index(codec_base);

	if (engine < 0)
		return engine;
	if (dart_map_err || n_darts != 2)
		return -EINVAL;
	if (dart_phys[0] == dart_phys[1])
		return -EINVAL;
	for (unsigned int d = 0; d < n_darts; d++)
		if (!ave_t6031_dart_matches_engine(engine, dart_phys[d]))
			return -EINVAL;
	return engine;
}

/*
 * Find the firmware, check that it is a build we speak to and that DATA is
 * still as the bootloader left it, and keep a copy of DATA for restarts.
 */
int ave_fw_probe(struct ave_dev *ave)
{
	struct device *dev = ave->dev;
	const struct ave_fw_build *build = NULL;
	u32 text_crc, data_crc, want, want_crc;
	bool known;
	int ret;

	ave->variant = ave_fw_guard_variant(ave->variant,
					    of_device_is_compatible(dev->of_node,
								    "apple,t6031-ave"),
					    of_machine_is_compatible("apple,t6031") &&
					    !of_machine_is_compatible("apple,t6032") &&
					    (of_machine_is_compatible("apple,j514c") ||
					     of_machine_is_compatible("apple,j516c")),
					    of_machine_is_compatible("apple,t6034"));
	if (ave->variant == &ave_t6031) {
		struct platform_device *pdev = to_platform_device(dev);
		struct resource *codec_res =
			platform_get_resource_byname(pdev, IORESOURCE_MEM, "codec");

		if (!codec_res)
			return dev_err_probe(dev, -ENODEV,
					     "missing T6031 codec resource\n");
		ret = ave_t6031_check_resources(codec_res->start, ave->n_darts,
						ave->dart_phys,
						ave->dart_map_err);
		if (ret < 0)
			return dev_err_probe(dev, ret,
					     "unexpected T6031 engine resources (codec %pa, %u DARTs)\n",
					     &codec_res->start, ave->n_darts);
		ave->engine_index = ret;
	}

	if (of_count_phandle_with_args(dev->of_node, "memory-region", NULL) !=
	    2)
		return dev_err_probe(dev, -ENODEV, "no preloaded firmware\n");

	ret = ave_fw_segment(ave, 0, &ave->text);
	if (!ret)
		ret = ave_fw_segment(ave, 1, &ave->data);
	if (ret)
		return dev_err_probe(dev, ret, "bad firmware reservation\n");

	ave->variant = ave_fw_select_build(ave->variant, ave->text.size,
					   ave->data.size);
	want_crc = ave->variant->text_crc;
	known = !ave->variant->boot_qualified;
	if (ave->variant->build_count) {
		build = ave_fw_find_build(ave->variant, ave->text.size,
					  ave->data.size, 0);
		if (!build)
			return dev_err_probe(dev, -EINVAL,
					     "unexpected firmware segment sizes (TEXT %#zx DATA %#zx)\n",
					     ave->text.size, ave->data.size);
		want_crc = build->text_crc;
	} else if (!ave->variant->boot_qualified && !ave->variant->fw_text_size) {
		/* A probe-only variant that pins no build takes any segment sizes. */
	} else if (!ave_fw_sizes_match(ave->variant, ave->text.size,
				       ave->data.size)) {
		return dev_err_probe(dev, -EINVAL,
				     "unexpected firmware segment sizes (TEXT %#zx DATA %#zx)\n",
				     ave->text.size, ave->data.size);
	}
	if ((ave->text.phys < ave->data.phys + ave->data.size &&
	     ave->data.phys < ave->text.phys + ave->text.size) ||
	    (ave->text.iova < ave->data.iova + ave->data.size &&
	     ave->data.iova < ave->text.iova + ave->text.size))
		return dev_err_probe(dev, -EINVAL,
				     "overlapping firmware segments\n");

	if (ave_fw_check_mapping(ave, &ave->text) ||
	    ave_fw_check_mapping(ave, &ave->data))
		return dev_err_probe(
			dev, -EIO,
			"firmware is not mapped where it was loaded\n");

	/*
	 * TEXT starts the DART window: at address 0 on T6000, at the DART's
	 * vm-base (0x800000000) on T8112, where iBoot points the code base.
	 * DATA follows TEXT.
	 */
	if (ave->variant->text_link_cell &&
	    (lower_32_bits(ave->text.iova) ||
	     ave->data.iova != ave->text.iova + ave->text.size))
		return dev_err_probe(dev, -EINVAL,
				     "firmware must start its DART window (TEXT %#llx, DATA %#llx)\n",
				     (u64)ave->text.iova, (u64)ave->data.iova);

	ret = ave_fw_crc(&ave->text, &text_crc, NULL);
	if (ret)
		return ret;
	ret = ave_fw_dt_crc(ave, "aurora,ave-text-crc32", &want);
	if (ret || text_crc != want)
		return dev_err_probe(dev, -ENODEV,
				     "firmware text differs from loader CRC\n");
	ret = ave_fw_text_id(ave, build, &text_crc);
	if (ret)
		return dev_err_probe(dev, ret,
				     "firmware text link cell is not the DATA address\n");
	if (ave_fw_needs_data_alias(ave) &&
	    !ave_fw_range_valid(ave->data_alias, ave->data.size))
		return dev_err_probe(dev, -ENODEV,
				     "firmware DATA alias is missing or invalid\n");
	known |= ave_fw_known_crc(text_crc);
	if (build) {
		const struct ave_fw_build *same_size =
			ave_fw_find_build(ave->variant, ave->text.size,
					  ave->data.size, text_crc);

		if (same_size) {
			build = same_size;
			want_crc = build->text_crc;
		}
	}
	if (!known || (want_crc && text_crc != want_crc))
		return dev_err_probe(dev, -ENODEV,
				     "unsupported firmware (text CRC %08x)\n",
				     text_crc);
	ave->text_crc = text_crc;
	ave->layout = ave_layout_for_crc(text_crc);
	if (build)
		dev_info(dev, "firmware build %s (TEXT %#zx CRC %08x, DATA %#zx)\n",
			 build->name, ave->text.size, text_crc, ave->data.size);

	ave->data_pristine = vmalloc(ave->data.size);
	if (!ave->data_pristine)
		return -ENOMEM;
	ret = ave_fw_crc(&ave->data, &data_crc, ave->data_pristine);
	if (ret)
		goto free_data;

	/*
	 * The loader records the DATA checksum before anything runs. If it
	 * differs, the firmware already ran and there is no clean copy left.
	 */
	ret = ave_fw_dt_crc(ave, "aurora,ave-data-crc32", &want);
	if (ret || data_crc != want) {
		ret = dev_err_probe(dev, -ENODEV,
				    "firmware data is not in its boot state\n");
		goto free_data;
	}

	ave->data_crc = data_crc;
	ave->fw_state = AVE_FW_OFF;
	if (ave_boot_qualified(ave) && !ave->variant->boot_qualified && ave->layout)
		dev_warn(dev, "owner opt-in: unqualified T6031 27.2 boot and encode enabled\n");
	if (!ave_boot_qualified(ave) || !ave->layout)
		dev_info(
			dev,
			"probe only: firmware TEXT %#zx CRC %08x, DATA %#zx CRC %08x needs qualification\n",
			ave->text.size, text_crc, ave->data.size, data_crc);
	else if (!ave->layout->encode_ready)
		dev_info(
			dev,
			"%s: TEXT %08x pristine DATA %08x; encoding disabled\n",
			ave->layout->name, text_crc, data_crc);
	return 0;

free_data:
	vfree(ave->data_pristine);
	ave->data_pristine = NULL;
	return ret;
}

static int ave_fw_restore_data(struct ave_dev *ave)
{
	void *va;

	if (!ave->data_dirty && !ave->variant->restore_data_first)
		return 0;
	va = memremap(ave->data.phys, ave->data.size, MEMREMAP_WC);
	if (!va)
		return -ENOMEM;
	memcpy(va, ave->data_pristine, ave->data.size);
	/* The restored image must be in memory before the coprocessor starts. */
	wmb();
	memunmap(va);
	if (ave->layout && ave->layout->abi->transport->scratch_halt) {
		u32 crc;
		int ret = ave_fw_crc(&ave->data, &crc, NULL);

		if (ret || crc != ave->data_crc)
			return ret ?: -EIO;
		dev_dbg(ave->dev, "restored DATA CRC %08x\n", ave->data_crc);
	}
	ave->data_dirty = false;
	return 0;
}

void ave_free(struct ave_dev *ave, struct ave_buf *b)
{
	if (b->cpu)
		dma_free_attrs(ave->dev, b->alloc, b->cpu, b->dma, b->attrs);
	b->cpu = NULL;
}

/*
 * Firmware-visible memory, zeroed and 16 KiB aligned in the encoder's DART.
 * @size is what the firmware is told; @alloc (at least @size) is mapped.
 */
int ave_alloc_padded(struct ave_dev *ave, struct ave_buf *b, size_t size,
		     size_t alloc, unsigned long attrs)
{
	if (b->cpu)
		return 0;
	b->size = size;
	b->alloc = PAGE_ALIGN(max(size, alloc));
	b->attrs = attrs;
	b->cpu =
		dma_alloc_attrs(ave->dev, b->alloc, &b->dma, GFP_KERNEL, attrs);
	if (!b->cpu)
		return -ENOMEM;
	if (!IS_ALIGNED(b->dma, SZ_16K)) {
		ave_free(ave, b);
		return -EINVAL;
	}
	return 0;
}

int ave_alloc(struct ave_dev *ave, struct ave_buf *b, size_t size,
	      unsigned long attrs)
{
	return ave_alloc_padded(ave, b, size, size, attrs);
}

/*
 * Lifecycle support and streaming qualification are independent: a known
 * transport is not enough to send unqualified Start/Process payloads.
 */
int ave_fw_check_boot_for(struct ave_dev *ave, bool allow_t6031)
{
	if (ave_boot_qualified_for(ave, allow_t6031) && ave->variant->regs &&
	    ave->layout && ave->layout == ave_layout_for_crc(ave->text_crc))
		return 0;
	return -EOPNOTSUPP;
}

int ave_fw_check_boot(struct ave_dev *ave)
{
	return ave_fw_check_boot_for(ave, ave_allow_unqualified_t6031);
}

int ave_fw_check_build_for(struct ave_dev *ave, bool allow_t6031)
{
	if (!ave_fw_check_boot_for(ave, allow_t6031) && ave->layout->encode_ready)
		return 0;
	return -EOPNOTSUPP;
}

int ave_fw_check_build(struct ave_dev *ave)
{
	int ret = ave_fw_check_build_for(ave, ave_allow_unqualified_t6031);

	if (ret)
		dev_info(ave->dev,
			 "encoding refused: firmware TEXT %08x DATA %08x has no qualified command payload\n",
			 ave->text_crc, ave->data_crc);
	return ret;
}

/* Only after confirmed Halt, or before the firmware was ever started. */
void ave_fw_release_boot(struct ave_dev *ave)
{
	if (ave->extra0_mapped) {
		dma_unmap_resource(ave->dev, ave->extra0_dma,
				   ave->extra0_map_size, DMA_BIDIRECTIONAL, 0);
		ave->extra0_mapped = false;
	}
	ave_free(ave, &ave->config_shared);
	ave_free(ave, &ave->heap);
	ave_free(ave, &ave->log);
	ave_free(ave, &ave->boot_cfg);
	ave_free(ave, &ave->ipc);
	if (ave->module_pinned) {
		ave->module_pinned = false;
		module_put(THIS_MODULE);
	}
}

static int ave_fw_map_extra0(struct ave_dev *ave)
{
	struct platform_device *pdev = to_platform_device(ave->dev);
	struct resource *res;

	if (ave->extra0_mapped)
		return 0;
	if (ave->variant->map_power_control) {
		res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "power-control");
	} else {
		if (!ave->variant->extra0_size)
			return 0;
		res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "extra0");
		if (!res)
			res = platform_get_resource(pdev, IORESOURCE_MEM, 3);
	}
	/*
	 * The window need not be 16 KiB aligned: check that the resource
	 * covers the required register span and pass only that span to
	 * dma_map_resource(), which aligns the IOVA mapping once after
	 * accounting for res->start's page offset.
	 */
	if (!res || res->end < res->start || !resource_size(res) ||
	    resource_size(res) < ave->variant->extra0_size)
		return dev_err_probe(
			ave->dev, -EINVAL,
			"missing or invalid extra0 register resource\n");
	/* The platform resource supplies the translated physical address. */
	ave->extra0_map_size = ave->variant->map_power_control ? resource_size(res) :
			       ave->variant->extra0_size;
	ave->extra0_dma = dma_map_resource(ave->dev, res->start,
					   ave->extra0_map_size,
					   DMA_BIDIRECTIONAL, 0);
	if (dma_mapping_error(ave->dev, ave->extra0_dma))
		return -EIO;
	ave->extra0_mapped = true;
	return 0;
}

void ave_fw_remove(struct ave_dev *ave)
{
	ave_fw_release_boot(ave);
	vfree(ave->data_pristine);
	ave->data_pristine = NULL;
}

u64 ave_fw_vcbar(const struct ave_variant *variant, u64 text_iova)
{
	return (text_iova & variant->vcbar_mask) | variant->vcbar_flags;
}

/* The code base the loader left: TEXT's DART or, on the M1, physical address. */
static u64 ave_fw_code_base(struct ave_dev *ave)
{
	return ave_fw_vcbar(ave->variant, ave->variant->vcbar_text_phys ?
						  ave->text.phys : ave->text.iova);
}

/*
 * Whether one programmed entry of the filter admits all of [first, last].
 * An entry the loader never wrote reads zero. A deep sleep clears the low
 * control bits and keeps the range: the J313 reads 0x11 and 0x33 after boot,
 * 0x10 and 0x30 after a wake, and a coprocessor started then reset the SoC.
 * The low two bits of an end may not read back as written, so the end is
 * compared with them set.
 */
bool ave_dapf_admits(const struct ave_dapf_entry *e, unsigned int n, u64 first,
		     u64 last)
{
	if (last < first)
		return false;
	for (unsigned int i = 0; i < n; i++)
		if ((e[i].ctrl & AVE_DAPF_CTRL_ENABLE) && e[i].start <= first &&
		    (e[i].end | 3) >= last)
			return true;
	return false;
}

static void ave_fw_read_dapf(struct ave_dev *ave, struct ave_dapf_entry *e)
{
	for (unsigned int i = 0; i < AVE_DAPF_ENTRIES; i++) {
		void __iomem *r = ave->dapf + i * AVE_DAPF_STRIDE;

		e[i].ctrl = readl(r + AVE_DAPF_CTRL);
		e[i].start = readq(r + AVE_DAPF_START);
		e[i].end = readq(r + AVE_DAPF_END);
	}
}

static bool ave_fw_filter_admits(const struct ave_dapf_entry *e, u64 start,
				 size_t size, u64 *first, u64 *last)
{
	*first = start;
	if (!ave_fw_range_valid(start, size)) {
		*last = start;
		return false;
	}
	*last = start + size - 1;
	return ave_dapf_admits(e, AVE_DAPF_ENTRIES, *first, *last);
}

/* The firmware range the filter leaves out, with its bounds, or NULL. */
const char *ave_fw_filter_gap(struct ave_dev *ave,
			      const struct ave_dapf_entry *e, u64 *first,
			      u64 *last)
{
	if (ave->variant->vcbar_text_phys &&
	    !ave_fw_filter_admits(e, ave->text.phys, ave->text.size, first, last))
		return "TEXT";
	if (ave_fw_needs_data_alias(ave) &&
	    !ave_fw_filter_admits(e, ave->data_alias, ave->data.size, first, last))
		return "DATA";
	return NULL;
}

/*
 * The coprocessor's CPU reaches memory through its DART's address filter:
 * on the M1 the loader points the code base at TEXT's physical address, and
 * the firmware's own alias of DATA is in the window the filter passes on to
 * the DART. Only the bootloader programs that filter, from the ADT. A core
 * started behind a filter that does not admit its code cannot fetch its
 * first instruction. Check the filter, read-only, before anything is
 * written to start the coprocessor. Firmware that reaches neither TEXT nor
 * DATA through the filter (ave_fw_needs_data_alias()) has nothing to check.
 */
int ave_fw_check_filter(struct ave_dev *ave)
{
	struct ave_dapf_entry e[AVE_DAPF_ENTRIES];
	const char *missing;
	u64 first = 0, last = 0;

	if (!ave->dapf) {
		if (ave->variant->vcbar_text_phys) {
			dev_err(ave->dev,
				"CPU DART filter is unavailable; not starting the coprocessor\n");
			return -ENODEV;
		}
		return 0;
	}
	ave_fw_read_dapf(ave, e);
	missing = ave_fw_filter_gap(ave, e, &first, &last);
	if (!missing)
		return 0;
	dev_err(ave->dev,
		"CPU DART filter at %pa does not admit the firmware's %s (%#llx-%#llx); not starting the coprocessor\n",
		&ave->dapf_phys, missing, first, last);
	for (unsigned int i = 0; i < AVE_DAPF_ENTRIES; i++)
		if (e[i].ctrl || e[i].start || e[i].end)
			dev_err(ave->dev, "  filter %2u: ctrl %#x %#llx-%#llx\n",
				i, e[i].ctrl, e[i].start, e[i].end);
	return -ENODEV;
}

static bool ave_fw_idle(struct ave_dev *ave)
{
	if (readq(ave->coproc + ave->variant->regs->vcbar) !=
	    ave_fw_code_base(ave))
		return false;
	if (readl(ave->coproc + ave->variant->regs->ctrl) ||
	    readl(ave->mbox + AVE_MBOX_STATUS))
		return false;
	for (unsigned int i = 0; i < AVE_MBOX_SCRATCH_COUNT; i++)
		if (readl(ave->mbox + AVE_MBOX_SCRATCH(i)))
			return false;
	return true;
}

/*
 * After a Halt the firmware is restarted from a power cycle, as macOS does
 * for every session: the encoder must have been runtime suspended in
 * between, which puts the coprocessor back in reset. Hardware runs showed
 * that a restart while it kept power gets no answer, so that is refused
 * (-EAGAIN) and the state stays halted until the power really went. The
 * 9003 code base register must still be set: that ABI uses the loader value.
 */
static int ave_fw_prepare_restart(struct ave_dev *ave)
{
	u32 status;

	if (!ave->layout->abi->transport->boot_config) {
		if (ave->fw_state == AVE_FW_HALTED)
			return -EAGAIN; /* A runtime PM suspend/resume must intervene. */
		if (readl(ave->coproc + ave->variant->regs->ctrl))
			return -EBUSY;
		/*
		 * Halt clears CTRL in software. Runtime resume can take us out
		 * of HALTED while the DARTs still hold the shared VENC domain
		 * on. If our boot argument survived, retry the power cycle
		 * before reaping sessions or touching the mailbox. The first
		 * boot has no driver-written argument to check.
		 */
		if (ave->fw_ever_ran &&
		    ave_witness_armed(readl(ave->coproc + ave->variant->regs->boot_arg)))
			return -EAGAIN;

		ave_sess_reap(ave);
		status = readl(ave->mbox + AVE_MBOX_STATUS);
		if (status)
			writel(status, ave->mbox + AVE_MBOX_STATUS);
		for (unsigned int i = 0; i < AVE_MBOX_SCRATCH_COUNT; i++)
			writel(0, ave->mbox + AVE_MBOX_SCRATCH(i));
		return 0;
	}
	if (readq(ave->coproc + ave->variant->regs->vcbar) !=
	    ave_fw_code_base(ave)) {
		dev_err(ave->dev,
			"coprocessor lost its code base (vcbar %#llx)\n",
			readq(ave->coproc + ave->variant->regs->vcbar));
		return -EIO;
	}
	if (ave->fw_state == AVE_FW_RECOVERING) {
		/*
		 * Recovery cleared CTRL itself and re-armed BOOT_ARG as a
		 * reset witness with control off: require it to have lost
		 * power too, before reusing DMA memory or restoring DATA. DARTs
		 * sharing VENC power may suspend later than the consumer.
		 */
		if (readl(ave->coproc + ave->variant->regs->ctrl) ||
		    readl(ave->coproc + ave->variant->regs->boot_arg))
			return -EAGAIN;
		ave_sess_reap(ave);
		ave->fw_state = AVE_FW_HALTED;
		ave->inject_wedge = false;
		dev_info(ave->dev, "firmware recovery power cycle confirmed\n");
	}
	if (ave->fw_state != AVE_FW_HALTED)
		return 0;

	/*
	 * Boot left CTRL running and BOOT_ARG set; only a power loss clears
	 * both. Until then stopped sessions' memory stays, and so does the
	 * coprocessor: retry once it suspends.
	 */
	dev_dbg(ave->dev, "restart: CTRL %#x BOOT_ARG %#x\n",
		readl(ave->coproc + ave->variant->regs->ctrl),
		readl(ave->coproc + ave->variant->regs->boot_arg));
	if (readl(ave->coproc + ave->variant->regs->ctrl) ||
	    (!ave->witness_unusable &&
	     readl(ave->coproc + ave->variant->regs->boot_arg))) {
		dev_dbg(ave->dev,
			"coprocessor kept power after its halt; retry once it suspends\n");
		return -EAGAIN;
	}
	/* The coprocessor and its engines were reset: stopped sessions' memory can go. */
	ave_sess_reap(ave);
	status = readl(ave->mbox + AVE_MBOX_STATUS);
	if (status)
		writel(status, ave->mbox + AVE_MBOX_STATUS);
	for (unsigned int i = 0; i < AVE_MBOX_SCRATCH_COUNT; i++)
		writel(0, ave->mbox + AVE_MBOX_SCRATCH(i));
	return 0;
}

/*
 * Read-only audit of every stream of the encoder's DARTs (T8110 layout).
 * The AVE DMA window (0x100_0000_4000..0x100_ffff_ffff) is numerically the
 * first 4 GiB of DRAM, so a stream that bypasses the DART, or translates
 * through tables that are not Linux's, turns our IOVAs into physical writes
 * to memory Linux owns. Refuse to start the firmware if any stream does.
 */
static void ave_dart_read_own(void __iomem *r, u32 own, u32 sids,
			      u32 *own_tcr, u32 *own_ttbr)
{
	if (own < sids) {
		*own_tcr = readl(r + AVE_DART_TCR(own));
		*own_ttbr = readl(r + AVE_DART_TTBR(own));
	} else {
		*own_tcr = 0;
		*own_ttbr = 0;
	}
}

static const u64 *ave_dart_map_table(phys_addr_t phys, void *ctx)
{
	return memremap(phys, SZ_16K, MEMREMAP_WB);
}

static void ave_dart_unmap_table(const u64 *tbl, void *ctx)
{
	memunmap((void *)tbl);
}

static int ave_dart_check_buf(struct ave_dev *ave, phys_addr_t root_phys,
			      bool four_level, const struct ave_buf *b)
{
	size_t len = ALIGN(b->size, SZ_16K);

	if (!ave->domain || !len)
		return -EPERM;
	for (size_t off = 0; off < len; off += SZ_16K) {
		phys_addr_t pa = iommu_iova_to_phys(ave->domain, b->dma + off);

		if (!pa || ave_dart2_walk_segment(root_phys, four_level,
						  b->dma + off, pa, SZ_16K,
						  false, ave_dart_map_table,
						  ave_dart_unmap_table, NULL))
			return -EPERM;
	}
	return 0;
}

int ave_dart_audit(struct ave_dev *ave, const char *when)
{
	unsigned int expected = ave->variant ? ave->variant->expected_darts : 0;
	u32 ref_ttbr = 0, ref_depth = 0;
	bool have_ref = false;
	int ret = 0;

	if (expected && (ave->dart_map_err || ave->n_darts != expected)) {
		dev_err(ave->dev,
			"DART audit %s: mapped %u DARTs (err %d), expected %u; refusing to run the firmware\n",
			when, ave->n_darts, ave->dart_map_err, expected);
		return -EPERM;
	}

	for (unsigned int d = 0; d < ave->n_darts; d++) {
		void __iomem *r = ave->dart_regs[d];
		u32 own = ave->dart_sid[d];
		u32 sids = min_t(u32, readl(r + AVE_DART_PARAMS4) & 0x1ff, 256);
		u32 own_tcr, own_ttbr;
		unsigned int live = 0, bad = 0, len = 0;
		char line[160];

		ave_dart_read_own(r, own, sids, &own_tcr, &own_ttbr);
		if (expected) {
			u32 enabled = readl(r + AVE_DART_ENABLE);
			bool bank_ok = true;

			if (!ave_dart_bank_ready(sids, own, own_tcr, own_ttbr)) {
				dev_err(ave->dev,
					"DART%u %s: owning stream %u not ready (sids %u tcr %#x ttbr %#x)\n",
					d, when, own, sids, own_tcr, own_ttbr);
				ret = -EPERM;
				bank_ok = false;
			} else if (!ave_dart_mask_in_range(sids, ave->dart_sid_mask[d])) {
				dev_err(ave->dev,
					"DART%u %s: attached stream mask %#x outside %u sids\n",
					d, when, ave->dart_sid_mask[d], sids);
				ret = -EPERM;
				bank_ok = false;
			} else if (!ave_dart_mask_enabled(enabled, ave->dart_sid_mask[d])) {
				dev_err(ave->dev,
					"DART%u %s: attached stream mask %#x not enabled (%#x)\n",
					d, when, ave->dart_sid_mask[d], enabled);
				ret = -EPERM;
				bank_ok = false;
			} else if (!have_ref) {
				ref_ttbr = own_ttbr;
				ref_depth = own_tcr & AVE_DART_TCR_FOUR_LEVEL;
				have_ref = true;
			} else if (own_ttbr != ref_ttbr ||
				   (own_tcr & AVE_DART_TCR_FOUR_LEVEL) != ref_depth) {
				dev_err(ave->dev,
					"DART%u %s: owning stream %u root/depth %#x/%#x differs from DART0 %#x/%#x\n",
					d, when, own, own_ttbr,
					own_tcr & AVE_DART_TCR_FOUR_LEVEL,
					ref_ttbr, ref_depth);
				ret = -EPERM;
				bank_ok = false;
			}
			if (bank_ok) {
				phys_addr_t root_phys =
					ave_dart_ttbr_phys(own_ttbr);
				bool four_level =
					!!(own_tcr & AVE_DART_TCR_FOUR_LEVEL);

				if (!ave->text.size ||
				    ave_dart2_walk_segment(root_phys, four_level,
							   ave->text.iova,
							   ave->text.phys,
							   ave->text.size, true,
							   ave_dart_map_table,
							   ave_dart_unmap_table,
							   NULL)) {
					dev_err(ave->dev,
						"DART%u %s: TEXT mapping is missing, misrouted, or writable\n",
						d, when);
					ret = -EPERM;
				} else if (!ave->data.size ||
					   ave_dart2_walk_segment(root_phys,
								  four_level,
								  ave->data.iova,
								  ave->data.phys,
								  ave->data.size,
								  false,
								  ave_dart_map_table,
								  ave_dart_unmap_table,
								  NULL)) {
					dev_err(ave->dev,
						"DART%u %s: DATA mapping is missing, misrouted, or read-only\n",
						d, when);
					ret = -EPERM;
				} else if (!ave->ipc.size ||
					   ave_dart_check_buf(ave, root_phys,
							      four_level,
							      &ave->ipc)) {
					dev_err(ave->dev,
						"DART%u %s: IPC buffer is missing, misrouted, or read-only\n",
						d, when);
					ret = -EPERM;
				} else if (ave->boot_cfg.size &&
					   ave_dart_check_buf(ave, root_phys,
							      four_level,
							      &ave->boot_cfg)) {
					dev_err(ave->dev,
						"DART%u %s: boot config is missing, misrouted, or read-only\n",
						d, when);
					ret = -EPERM;
				}
			}
		}
		line[0] = 0;
		for (u32 sid = 0; sid < sids; sid++) {
			u32 tcr = readl(r + AVE_DART_TCR(sid));
			u32 ttbr = readl(r + AVE_DART_TTBR(sid));
			enum ave_dart_stream k = ave_dart_classify(tcr, ttbr, sid == own,
								   own, own_tcr, own_ttbr);

			if (k == AVE_DART_STREAM_OFF) {
				if (sid < 32 && (ave->dart_sid_mask[d] & BIT(sid))) {
					if (expected) {
						dev_err(ave->dev,
							"DART%u %s: attached stream %u is off; refusing to run the firmware\n",
							d, when, sid);
						ret = -EPERM;
					} else {
						dev_warn(ave->dev,
							 "DART%u %s: attached stream %u is off\n",
							 d, when, sid);
					}
				}
				continue;
			}
			live++;
			if (k == AVE_DART_STREAM_UNSAFE)
				bad++;
			if (len < sizeof(line) - 32)
				len += scnprintf(line + len, sizeof(line) - len,
						 " %u:%x/%x%s", sid, tcr, ttbr,
						 k == AVE_DART_STREAM_UNSAFE ? "!" : "");
		}
		dev_dbg(ave->dev,
			"DART%u %s: lock %#x, %u streams, %u live, %u unsafe:%s\n",
			d, when, readl(r + AVE_DART_PROTECT), sids, live, bad, line);
		if (bad) {
			dev_err(ave->dev, "DART%u %s: lock %#x, %u streams:%s\n",
				d, when, readl(r + AVE_DART_PROTECT), sids, line);
			dev_err(ave->dev,
				"DART%u has %u streams outside the encoder's domain; refusing to run the firmware\n",
				d, bad);
			ret = -EPERM;
		}
	}
	return ret;
}

#define AVE_DART_PARAMS1	0x00
#define AVE_DART_PARAMS2	0x04
#define AVE_DART_PARAMS3	0x08
#define AVE_DART_ERROR		0x100
#define AVE_DART_ERROR_ADDR_LO	0x170
#define AVE_DART_ERROR_ADDR_HI	0x174
#define AVE_DART_PROTECT_LOCK	0x208

/*
 * Raw, read-only register dump of the encoder's DARTs for debugfs: base,
 * PARAMS1-4 (PARAMS2 bit 0 is bypass support), PROTECT and its lock, the
 * error state, the stream-enable words, and TCR/TTBR of every stream that
 * is not off, with the audit's verdict. Caller holds hw_lock and keeps the
 * DARTs powered.
 */
void ave_dart_dump(struct ave_dev *ave, struct seq_file *m)
{
	seq_printf(m, "coprocessor ctrl %#x boot_arg %#x fw_state %d\n",
		   readl(ave->coproc + ave->variant->regs->ctrl),
		   readl(ave->coproc + ave->variant->regs->boot_arg), ave->fw_state);
	if (ave->dapf) {
		struct ave_dapf_entry e[AVE_DAPF_ENTRIES];
		const char *missing;
		u64 first = 0, last = 0;

		ave_fw_read_dapf(ave, e);
		missing = ave_fw_filter_gap(ave, e, &first, &last);
		if (!ave->variant->vcbar_text_phys && !ave_fw_needs_data_alias(ave))
			seq_printf(m, "CPU DART filter %pa: the firmware's memory is not behind it\n",
				   &ave->dapf_phys);
		else if (missing)
			seq_printf(m, "CPU DART filter %pa: does NOT admit the firmware's %s (%#llx-%#llx)\n",
				   &ave->dapf_phys, missing, first, last);
		else
			seq_printf(m, "CPU DART filter %pa: admits the firmware\n",
				   &ave->dapf_phys);
		for (unsigned int i = 0; i < AVE_DAPF_ENTRIES; i++)
			if (e[i].ctrl || e[i].start || e[i].end)
				seq_printf(m, "  filter %2u: ctrl %#x %#llx-%#llx\n",
					   i, e[i].ctrl, e[i].start, e[i].end);
	}
	for (unsigned int d = 0; d < ave->n_darts; d++) {
		void __iomem *r = ave->dart_regs[d];
		u32 own = ave->dart_sid[d];
		u32 sids = min_t(u32, readl(r + AVE_DART_PARAMS4) & 0x1ff, 256);
		u32 own_tcr, own_ttbr;

		ave_dart_read_own(r, own, sids, &own_tcr, &own_ttbr);
		seq_printf(m, "DART%u base %pa attached sid %u\n", d, &ave->dart_phys[d], own);
		seq_printf(m, "  params %08x %08x %08x %08x (bypass support %u, %u sids)\n",
			   readl(r + AVE_DART_PARAMS1), readl(r + AVE_DART_PARAMS2),
			   readl(r + AVE_DART_PARAMS3), readl(r + AVE_DART_PARAMS4),
			   readl(r + AVE_DART_PARAMS2) & 1, sids);
		seq_printf(m, "  protect %08x lock %08x error %08x addr %08x%08x\n",
			   readl(r + AVE_DART_PROTECT), readl(r + AVE_DART_PROTECT_LOCK),
			   readl(r + AVE_DART_ERROR), readl(r + AVE_DART_ERROR_ADDR_HI),
			   readl(r + AVE_DART_ERROR_ADDR_LO));
		seq_puts(m, "  enable");
		for (u32 w = 0; w < DIV_ROUND_UP(sids, 32); w++)
			seq_printf(m, " %08x", readl(r + AVE_DART_ENABLE + 4 * w));
		seq_puts(m, "\n");
		for (u32 sid = 0; sid < sids; sid++) {
			u32 tcr = readl(r + AVE_DART_TCR(sid));
			u32 ttbr = readl(r + AVE_DART_TTBR(sid));
			enum ave_dart_stream k = ave_dart_classify(tcr, ttbr, sid == own,
								   own, own_tcr, own_ttbr);

			if (k == AVE_DART_STREAM_OFF && !ttbr)
				continue;
			seq_printf(m, "  sid %3u tcr %08x ttbr %08x %s\n", sid, tcr, ttbr,
				   k == AVE_DART_STREAM_OURS ? "ours" :
				   k == AVE_DART_STREAM_UNSAFE ? "UNSAFE" : "off (ttbr set)");
		}
	}
}

/* Boot the coprocessor and bring up its command rings. Caller holds hw_lock. */
static int ave_fw_boot(struct ave_dev *ave)
{
	const struct ave_fw_transport *t = ave->layout->abi->transport;
	struct iommu_domain *domain;
	__le32 *cfg, *log;
	u32 status, hello[4];
	int ret;

	ave->boot_unanswered = false;
	ret = ave_alloc(ave, &ave->ipc, t->ipc_bytes, 0);
	if (!ret && t->boot_config)
		ret = ave_alloc(ave, &ave->boot_cfg, SZ_16K, 0);
	if (!ret && t->boot_config)
		ret = ave_alloc(ave, &ave->log, AVE_LOG_BYTES, 0);
	if (!ret)
		ret = ave_fw_map_extra0(ave);
	/* Config's shared area is allocated once and kept until release. */
	if (!ret && ave->variant->config_shared)
		ret = ave_alloc(ave, &ave->config_shared, SZ_64K, 0);
	if (ret)
		return ret;

	if (ave_fw_check_mapping(ave, &ave->text) ||
	    ave_fw_check_mapping(ave, &ave->data)) {
		dev_err(ave->dev, "firmware segments are no longer mapped\n");
		return -EIO;
	}

	/* Before any coprocessor or mailbox write. */
	ret = ave_fw_check_filter(ave);
	if (ret)
		return ret;

	ret = ave_fw_prepare_restart(ave);
	if (ret)
		return ret;

	/*
	 * The bootloader leaves the coprocessor stopped with its code base
	 * set. Do not start it from any other state.
	 */
	if (t->boot_config && !ave_fw_idle(ave)) {
		dev_err(ave->dev,
			"coprocessor is not in its reset state (vcbar %#llx ctrl %#x status %#x scratch0 %#x)\n",
			readq(ave->coproc + ave->variant->regs->vcbar),
			readl(ave->coproc + ave->variant->regs->ctrl),
			readl(ave->mbox + AVE_MBOX_STATUS),
			readl(ave->mbox + AVE_MBOX_SCRATCH(0)));
		return -EIO;
	}

	/*
	 * No AVE DART stream may bypass or translate outside our domain. Check
	 * before the first mailbox write so a refused start leaves the core in
	 * the reset state the next attempt requires.
	 */
	ret = ave_dart_audit(ave, "before start");
	if (ret)
		return ret;

	/* Clear the SVE idle word first: the codec clocks stay gated otherwise. */
	if (ave->variant->mbox_idle) {
		writel(0, ave->mbox + ave->variant->mbox_idle);
		if (readl(ave->mbox + ave->variant->mbox_idle)) {
			dev_err(ave->dev, "SVE idle word did not clear\n");
			return -EIO;
		}
		wmb();
	}

	memset(ave->ring, 0, sizeof(ave->ring));
	ave->unacked = 0;
	memset(ave->want, 0, sizeof(ave->want));
	ave_complete_pending_reset(&ave->complete_pending);
	ave->reply_err = 0;
	ave->scalar_next = 0;

	ret = ave_fw_restore_data(ave);
	if (ret)
		return ret;
	/* Nothing from an earlier firmware lifetime may be read as ring state. */
	memset(ave->ipc.cpu, 0, ave->ipc.alloc);
	if (ave->heap.cpu)
		memset(ave->heap.cpu, 0, ave->heap.alloc);

	if (t->boot_config) {
		cfg = ave->boot_cfg.cpu;
		log = ave->log.cpu;
		memset(cfg, 0, AVE_BOOT_CFG_BYTES);
		memset(log, 0, ave->log.size);
		cfg[AVE_BOOT_CFG_DEVICE] =
			cpu_to_le32(ave->variant->boot_device_id);
		cfg[AVE_BOOT_CFG_UNITS] = cpu_to_le32(1);
		cfg[AVE_BOOT_CFG_GROUPS] = cpu_to_le32(1);
		cfg[AVE_BOOT_CFG_SUBID_MASK] = cpu_to_le32(1);
		cfg[AVE_BOOT_CFG_LOG_LO] =
			cpu_to_le32(lower_32_bits(ave->log.dma));
		cfg[AVE_BOOT_CFG_LOG_HI] =
			cpu_to_le32(upper_32_bits(ave->log.dma));
		cfg[AVE_BOOT_CFG_LOG_BYTES] = cpu_to_le32(AVE_LOG_BYTES);
		cfg[AVE_BOOT_CFG_OPTIONS] =
			cpu_to_le32(AVE_BOOT_CFG_OPTIONS_VALUE);
		log[0] = cpu_to_le32(AVE_LOG_HDR_USED);
		log[1] = cpu_to_le32(AVE_LOG_HDR_BYTES);
		log[2] = cpu_to_le32(AVE_LOG_RING_BYTES);
		if (ave->fw_log_level) {
			memset((u8 *)log + 0x0c, ave->fw_log_level, 0x100);
			put_unaligned_le32(25, (u8 *)log + 0x10c);
			put_unaligned_le32(20000, (u8 *)log + 0x110);
		}
		dma_wmb();

		writel(AVE_BOOT_MAGIC, ave->mbox + AVE_MBOX_SCRATCH(0));
		writel(lower_32_bits(ave->boot_cfg.dma),
		       ave->mbox + AVE_MBOX_SCRATCH(1));
		writel(upper_32_bits(ave->boot_cfg.dma),
		       ave->mbox + AVE_MBOX_SCRATCH(2));

	} else {
		writel(AVE_BOOT_MAGIC, ave->mbox + AVE_MBOX_SCRATCH(0));
		writel(0, ave->mbox + AVE_MBOX_SCRATCH(1));
		writel(ave->variant->boot_device_id,
		       ave->mbox + AVE_MBOX_SCRATCH(2));
	}
	if (!t->boot_config) {
		/*
		 * The bootloader preloads the 6070 firmware and sets its code
		 * base. Leave that register alone: any write to it, even of
		 * the value it already holds, lets the core build its boot
		 * page tables and then stop before the first device access,
		 * so it never answers.
		 */
		dev_dbg(ave->dev, "code base %#llx (bootloader) boot argument %#x\n",
			readq(ave->coproc + ave->variant->regs->vcbar),
			ave->variant->boot_arg_value);
	}

	if (!t->boot_config && !ave->module_pinned) {
		if (!try_module_get(THIS_MODULE))
			return -ENODEV;
		ave->module_pinned = true;
	}
	/* The coprocessor is in reset: drop every cached translation before it runs. */
	domain = iommu_get_domain_for_dev(ave->dev);
	if (domain)
		iommu_flush_iotlb_all(domain);
	ave->data_dirty = true;
	ave->fw_ever_ran = true;
	writel(1, ave->coproc + ave->variant->regs->keep_mappings);
	writel(0, ave->coproc + ave->variant->regs->ctrl);
	writel(ave->variant->boot_arg_value,
	       ave->coproc + ave->variant->regs->boot_arg);
	writel(AVE_COPROC_CTRL_RUN, ave->coproc + ave->variant->regs->ctrl);

	ret = readl_poll_timeout(ave->mbox + AVE_MBOX_STATUS, status,
				 status & AVE_MBOX_STATUS_PENDING, 50,
				 AVE_MBOX_TIMEOUT_US);
	if (ret) {
		dev_err(ave->dev, "firmware did not answer (status %#x)\n",
			readl(ave->coproc + ave->variant->regs->status));
		ave->boot_unanswered = true;
		return ret;
	}
	for (unsigned int i = 0; i < 4; i++)
		hello[i] = readl(ave->mbox + AVE_MBOX_SCRATCH(i));
	dma_rmb();

	/*
	 * The reset witness: BOOT_ARG is nonzero while the coprocessor has
	 * power (the firmware adds bit 10 to what boot wrote: 0x10000 reads
	 * 0x10400) and zero after a power loss. A zero here proves nothing.
	 */
	status = readl(ave->coproc + ave->variant->regs->boot_arg);
	dev_dbg(ave->dev, "BOOT_ARG after start %#x (wrote %#x)\n", status,
		ave->variant->boot_arg_value);
	if (t->boot_config && !ave_witness_armed(status) && !ave->witness_unusable) {
		ave->witness_unusable = true;
		dev_warn(ave->dev,
			 "BOOT_ARG reads %#x after start: no reset proof, stopped sessions keep their memory\n",
			 status);
	}

	/* The firmware may program its own DART streams: check again now. */
	ret = ave_dart_audit(ave, "after start");
	if (ret) {
		ave_fw_mark_broken(ave, ret, "DART stream outside the domain");
		return ret;
	}

	ret = ave_ipc_negotiate(ave, hello);
	if (ret) {
		dev_err(ave->dev, "firmware start-up failed: %d\n", ret);
		return ret;
	}

	ave->fw_state = AVE_FW_RUNNING;
	ret = ave_cmd_config(ave);
	if (ret)
		return ret;

	dev_dbg(ave->dev, "firmware running, %u/%u ring slots\n",
		ave->ring[0].slots, ave->ring[1].slots);
	return 0;
}

/*
 * A 6070 restart that reached RUN without the firmware posting its hello has
 * no rings, no session and no command in flight: the core never got as far
 * as the IPC set-up. Stop the core and, once CTRL reads back zero, treat it
 * like a confirmed Halt, so the next attempt starts again from a VENC power
 * cycle instead of leaving the encoder broken until reboot. Seen on the
 * M1 Pro and M2 roughly once in a few dozen restarts. Caller holds hw_lock.
 */
static int ave_fw_stop_unanswered(struct ave_dev *ave)
{
	u32 ctrl;
	int ret;

	writel(0, ave->coproc + ave->variant->regs->ctrl);
	ret = readl_poll_timeout(ave->coproc + ave->variant->regs->ctrl, ctrl,
				 !ctrl, 100, AVE_MBOX_TIMEOUT_US);
	if (ret)
		return ret;
	ave->fw_state = AVE_FW_HALTED;
	memset(ave->ring, 0, sizeof(ave->ring));
	ave->ipc_fw_base = 0;
	dev_warn(ave->dev, "stopped the unanswered firmware; restarting it from a power cycle\n");
	return 0;
}

/*
 * A 6070 firmware that stopped answering in the middle of a session (a
 * Process or Close timeout) keeps its power, because a halt the firmware
 * did not confirm proves nothing about its DMA. Once every session is gone
 * it gets one more Halt; whether or not that is confirmed, the core is then
 * stopped and must read back stopped, and the engines get a settle interval
 * before the power goes. That makes it a halted firmware like any other:
 * every buffer a session handed it stays quarantined, runtime PM cycles the
 * VENC power (genpd drops the DARTs after the encoder), and the next session
 * cold-starts the firmware and reaps that memory. Without this the encoder
 * stayed broken until reboot after a single hung frame. Recoveries count
 * against the history; a clean session end clears it. Caller holds hw_lock.
 */
static int ave_fw_stop_hung(struct ave_dev *ave)
{
	u32 val;
	int ret = -EIO;

	for (unsigned int i = 0; i < AVE_MAX_SESSIONS; i++)
		if (ave->sessions[i])
			return -EBUSY;
	if (!ave_recovery_allow(&ave->recovery, jiffies)) {
		dev_err_ratelimited(ave->dev,
				    "firmware recovery limit: 3 attempts per 10 minutes without a clean session end\n");
		return -EBUSY;
	}
	ave->recovery_count++;
	dev_warn(ave->dev, "firmware recovery %u: stopping the hung firmware and cycling VENC power\n",
		 ave->recovery_count);

	if (ave->ipc_fw_base && ave->ring[0].slots && !ave->inject_wedge) {
		writel(0, ave->mbox + AVE_MBOX_SCRATCH(0));
		ave->fw_state = AVE_FW_RUNNING;
		ret = ave_cmd_halt(ave);
		if (!ret)
			ret = readl_poll_timeout(ave->mbox + AVE_MBOX_SCRATCH(0), val,
						 val == AVE_BOOT_MAGIC, 100,
						 AVE_HUNG_HALT_TIMEOUT_US);
		ave->fw_state = AVE_FW_BROKEN;
	}
	if (ret)
		dev_warn(ave->dev, "hung firmware did not confirm its Halt (%d); stopping its core\n",
			 ret);
	writel(0, ave->coproc + ave->variant->regs->ctrl);
	ret = readl_poll_timeout(ave->coproc + ave->variant->regs->ctrl, val,
				 !val, 100, AVE_MBOX_TIMEOUT_US);
	if (ret) {
		dev_err(ave->dev, "hung firmware core did not stop (CTRL %#x)\n", val);
		return -EIO;
	}
	/* Engine traffic already issued drains before the power gate. */
	msleep(AVE_HALT_SETTLE_MS);
	ave->fw_state = AVE_FW_HALTED;
	ave->inject_wedge = false;
	memset(ave->ring, 0, sizeof(ave->ring));
	ave->ipc_fw_base = 0;
	return 0;
}

/* Caller holds hw_lock. */
int ave_fw_ensure_running(struct ave_dev *ave)
{
	enum ave_fw_state prev;
	int ret;

	lockdep_assert_held(&ave->hw_lock);
	ret = ave_fw_check_boot(ave);
	if (ret)
		return ret;
	switch (ave->fw_state) {
	case AVE_FW_RUNNING:
		return 0;
	case AVE_FW_BROKEN:
		dev_err_ratelimited(ave->dev, "firmware recovery is waiting for idle runtime suspend\n");
		return -EIO;
	case AVE_FW_OFF:
	case AVE_FW_HALTED:
	case AVE_FW_RECOVERING:
		break;
	}

	/* A boot that reached RUN must use the same recovery as a session fault. */
	prev = ave->fw_state;
	ret = ave_fw_boot(ave);
	if (ret == -ETIMEDOUT && ave->boot_unanswered &&
	    ave->layout->abi->transport->scratch_halt &&
	    !ave_fw_stop_unanswered(ave))
		return -EAGAIN;
	if (ret && ret != -EAGAIN) {
		if (ave->layout->abi->transport->scratch_halt &&
		    (ave->module_pinned ||
		     readl(ave->coproc + ave->variant->regs->ctrl))) {
			if (!ave->module_pinned && try_module_get(THIS_MODULE))
				ave->module_pinned = true;
			ave_fw_mark_broken(ave, ret, "boot");
			return ret;
		}
		if (readl(ave->coproc + ave->variant->regs->ctrl))
			ave_fw_mark_broken(ave, ret, "boot");
		else
			ave->fw_state = prev;
	}
	return ret;
}

/*
 * Tell the firmware to stop, once every session is closed. Halt gets no
 * ring reply. 6070 confirms quiescence through scratch0 before the host
 * stops the IOP; 9003 retains its existing settle interval.
 * Caller holds hw_lock.
 */
void ave_fw_halt(struct ave_dev *ave)
{
	lockdep_assert_held(&ave->hw_lock);
	if (ave->fw_state != AVE_FW_RUNNING)
		return;
	if (ave->layout->abi->transport->scratch_halt) {
		for (unsigned int i = 0; i < AVE_MAX_SESSIONS; i++)
			if (ave->sessions[i] &&
			    ave->sessions[i]->sess->fw_open) {
				ave->fw_state = AVE_FW_BROKEN;
				return;
			}
		writel(0, ave->mbox + AVE_MBOX_SCRATCH(0));
	}
	if (ave_cmd_halt(ave)) {
		dev_err(ave->dev, "cannot send Halt; firmware treated as stuck\n");
		ave_fw_mark_broken(ave, -EIO, "Halt");
		return;
	}
	if (ave->layout->abi->transport->scratch_halt) {
		u32 status;
		int ret;

		ret = readl_poll_timeout(ave->mbox + AVE_MBOX_SCRATCH(0),
					 status, status == AVE_BOOT_MAGIC, 100,
					 AVE_MBOX_TIMEOUT_US);
		if (ret) {
			dev_err(ave->dev,
				"Halt not confirmed; retaining firmware mappings and power\n");
			ave->fw_state = AVE_FW_BROKEN;
			return;
		}
		dev_dbg(ave->dev, "Halt confirmed: scratch0 %#x\n", status);
		/* Scratch confirmation establishes quiescence; stop and read back the IOP.
		 */
		writel(0, ave->coproc + ave->variant->regs->ctrl);
		ret = readl_poll_timeout(ave->coproc + ave->variant->regs->ctrl,
					 status, !status, 100,
					 AVE_MBOX_TIMEOUT_US);
		if (ret) {
			ave->fw_state = AVE_FW_BROKEN;
			return;
		}
	} else {
		msleep(AVE_HALT_SETTLE_MS);
	}
	ave->fw_state = AVE_FW_HALTED;
	memset(ave->ring, 0, sizeof(ave->ring));
	ave->ipc_fw_base = 0;
	ave_recovery_reset(&ave->recovery);
}

/*
 * Stop the firmware before its power goes away. Caller holds hw_lock.
 *
 * Sessions keep the device runtime active, so the firmware has normally
 * been halted already. A firmware that stopped answering keeps its power:
 * system sleep must not silently force-stop a potentially live DMA engine.
 * Runtime recovery is separate and only runs after all owners have gone.
 */
int ave_fw_shutdown(struct ave_dev *ave)
{
	lockdep_assert_held(&ave->hw_lock);
	switch (ave->fw_state) {
	case AVE_FW_RUNNING:
		ave_fw_halt(ave);
		return ave->fw_state == AVE_FW_HALTED ? 0 : -EBUSY;
	case AVE_FW_BROKEN:
		/* 6070: a hung firmware with no session left is stopped and power cycled. */
		if (ave->layout && ave->layout->abi->transport->scratch_halt)
			return ave_fw_stop_hung(ave);
		return -EBUSY;
	case AVE_FW_RECOVERING:
		return -EBUSY;
	default:
		return 0;
	}
}

/*
 * Dump the firmware log ring buffer (128 KiB: 0x200-byte header with
 * read_idx at +0x154 and write_idx at +0x198, followed by ring data).
 * Caller holds hw_lock.
 */
#define AVE_LOG_READ_IDX_OFF	0x154
#define AVE_LOG_WRITE_IDX_OFF	0x198

void ave_fw_log_show(struct ave_dev *ave, struct seq_file *m)
{
	const u8 *base, *ring;
	u32 rd, wr, start, len;

	if (!ave->log.cpu) {
		seq_puts(m, "(log buffer not allocated)\n");
		return;
	}
	dma_rmb();
	base = ave->log.cpu;
	rd = get_unaligned_le32(base + AVE_LOG_READ_IDX_OFF);
	wr = get_unaligned_le32(base + AVE_LOG_WRITE_IDX_OFF);
	seq_printf(m, "fw_log: rd=%#x wr=%#x hdr={%#x, %#x, %#x}\n", rd, wr,
		   get_unaligned_le32(base + 0),
		   get_unaligned_le32(base + 4),
		   get_unaligned_le32(base + 8));
	if (!wr)
		return;
	ring = base + AVE_LOG_HDR_BYTES;
	len = min_t(u32, wr, AVE_LOG_RING_BYTES);
	start = (wr > AVE_LOG_RING_BYTES) ? (wr % AVE_LOG_RING_BYTES) : 0;
	for (u32 i = 0; i < len; i++) {
		u8 c = ring[(start + i) % AVE_LOG_RING_BYTES];

		if (c == '\n' || (c >= 0x20 && c < 0x7f))
			seq_putc(m, c);
		else if (c == 0)
			seq_putc(m, '\n');
	}
	seq_putc(m, '\n');
}

static void ave_fw_dump_log(struct ave_dev *ave)
{
	const u8 *base, *ring;
	u32 wr, len, start;
	char line[160];
	unsigned int n = 0, lines = 0;

	if (!ave->log.cpu)
		return;
	dma_rmb();
	base = ave->log.cpu;
	wr = get_unaligned_le32(base + AVE_LOG_WRITE_IDX_OFF);
	if (!wr)
		return;
	dev_warn(ave->dev, "fw_log at fault: rd=%#x wr=%#x\n",
		 get_unaligned_le32(base + AVE_LOG_READ_IDX_OFF), wr);
	ring = base + AVE_LOG_HDR_BYTES;
	len = min_t(u32, wr, 8192U);
	start = (wr - len) % AVE_LOG_RING_BYTES;
	for (u32 i = 0; i < len && lines < 64; i++) {
		u8 c = ring[(start + i) % AVE_LOG_RING_BYTES];

		if (c == '\n' || c == 0) {
			if (n) {
				line[n] = '\0';
				dev_warn(ave->dev, "fw: %s\n", line);
				n = 0;
				lines++;
			}
		} else if (c >= 0x20 && c < 0x7f && n < sizeof(line) - 1) {
			line[n++] = c;
		}
	}
	if (n && lines < 64) {
		line[n] = '\0';
		dev_warn(ave->dev, "fw: %s\n", line);
	}
}

/* Caller holds hw_lock. Wake even idle sessions so none pins a broken boot. */
void ave_fw_mark_broken(struct ave_dev *ave, int err, const char *what)
{
	lockdep_assert_held(&ave->hw_lock);
	if (ave->fw_state != AVE_FW_BROKEN) {
		dev_err(ave->dev, "firmware failed (%s: %d); scheduling recovery\n", what, err);
		ave_fw_dump_log(ave);
	}
	ave->fw_state = AVE_FW_BROKEN;
	for (unsigned int i = 0; i < AVE_MAX_SESSIONS; i++)
		if (ave->sessions[i])
			mod_delayed_work(ave->wq, &ave->sessions[i]->poll_work, 0);
}

/*
 * Only runtime PM may force-stop a broken firmware, with no session owners
 * and no runtime references. genpd and the IOMMU's PM device links then drop
 * the VENC domains and DARTs; AVE must not reset or reprogram the DART itself.
 * System sleep continues to use the strict ave_fw_shutdown() above.
 */
int ave_fw_runtime_suspend(struct ave_dev *ave)
{
	int ret;

	lockdep_assert_held(&ave->hw_lock);
	/* 6070 requires scratch-confirmed Halt; never force its power gate. */
	if (ave->layout && ave->layout->abi->transport->scratch_halt)
		return ave_fw_shutdown(ave);
	if (ave->fw_state != AVE_FW_BROKEN && ave->fw_state != AVE_FW_RECOVERING)
		return ave_fw_shutdown(ave);
	for (unsigned int i = 0; i < AVE_MAX_SESSIONS; i++)
		if (ave->sessions[i])
			return -EBUSY;
	if (ave->fw_state == AVE_FW_RECOVERING)
		return 0;
	if (!ave_recovery_allow(&ave->recovery, jiffies)) {
		dev_err_ratelimited(ave->dev, "firmware recovery limit: 3 attempts per 10 minutes\n");
		return -EBUSY;
	}
	ave->recovery_count++;
	dev_warn(ave->dev, "firmware recovery %u: stopping coprocessor and cycling VENC power\n",
		 ave->recovery_count);

	/* A ring may not exist after a failed boot. Never wait for Halt's reply. */
	ret = ave->inject_wedge ? -ETIMEDOUT : -EIO;
	if (ave->ipc_fw_base && ave->ring[0].slots && !ave->inject_wedge) {
		ave->fw_state = AVE_FW_RUNNING;
		ret = ave_cmd_halt(ave);
	}
	if (ret)
		dev_warn(ave->dev, "recovery Halt failed: %d; forcing control off\n", ret);
	else
		msleep(AVE_HALT_SETTLE_MS);
	writel(0, ave->coproc + ave->variant->regs->ctrl);
	if (readl(ave->coproc + ave->variant->regs->ctrl)) {
		ave->fw_state = AVE_FW_BROKEN;
		return -EIO;
	}
	/* CTRL=0 must not masquerade as power loss on the next attach. */
	writel(AVE_COPROC_BOOT_ARG_VALUE, ave->coproc + ave->variant->regs->boot_arg);
	if (readl(ave->coproc + ave->variant->regs->boot_arg) != AVE_COPROC_BOOT_ARG_VALUE) {
		ave->fw_state = AVE_FW_BROKEN;
		return -EIO;
	}
	ave->fw_state = AVE_FW_RECOVERING;
	return 0;
}

/* The coprocessor lost power behind the firmware's back. Caller holds hw_lock. */
void ave_fw_lost(struct ave_dev *ave)
{
	lockdep_assert_held(&ave->hw_lock);
	ave->fw_state = AVE_FW_OFF;
	memset(ave->ring, 0, sizeof(ave->ring));
	ave->ipc_fw_base = 0;
}

/* Explicit lifecycle-only validation, without allocating encoder surfaces. */
int ave_fw_lifecycle_test(struct ave_dev *ave, enum ave_codec codec)
{
	struct ave_ctx *ctx;
	struct ave_session *sess;
	int ret;

	if (!ave->layout || ave->layout->abi != &ave_abi_6070)
		return -EOPNOTSUPP;
	ctx = kzalloc_obj(*ctx);
	sess = kzalloc_obj(*sess);
	if (!ctx || !sess) {
		ret = -ENOMEM;
		goto free;
	}
	ctx->ave = ave;
	ctx->sess = sess;
	sess->p.codec = codec;
	ret = pm_runtime_resume_and_get(ave->dev);
	if (ret < 0)
		goto free;
	mutex_lock(&ave->hw_lock);
	for (unsigned int i = 0; i < AVE_MAX_SESSIONS; i++)
		if (ave->sessions[i]) {
			ret = -EBUSY;
			goto unlock;
		}
	ret = ave_fw_ensure_running(ave);
	if (!ret)
		ret = ave_cmd_open(ctx);
	if (!ret)
		ret = ave_cmd_close(ctx);
	if (!ret) {
		ave_fw_halt(ave);
		if (ave->fw_state != AVE_FW_HALTED)
			ret = -EIO;
	} else if (ave->fw_state == AVE_FW_RUNNING) {
		/* Unconfirmed client lifetime: do not Halt or free anything it may own. */
		ave->fw_state = AVE_FW_BROKEN;
	}
unlock:
	mutex_unlock(&ave->hw_lock);
	/* Runtime suspend refuses broken firmware, retaining its DMA and power. */
	if (ave->fw_state != AVE_FW_BROKEN) {
		int err = pm_runtime_put_sync_suspend(ave->dev);

		if (!ret && err < 0)
			ret = err;
	} else {
		dev_err(ave->dev,
			"lifecycle failed (%d); retaining runtime power reference\n",
			ret);
	}
	dev_info(ave->dev, "6070 lifecycle codec %u: %d\n", codec, ret);
free:
	kfree(sess);
	kfree(ctx);
	return ret;
}
