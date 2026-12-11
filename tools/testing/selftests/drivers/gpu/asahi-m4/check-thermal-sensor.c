// SPDX-License-Identifier: GPL-2.0-only OR MIT
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <linux/soc/apple/pmp-temps.h>

static void store32(u8 *p, u32 word)
{
	for (unsigned int i = 0; i < 4; i++)
		p[i] = word >> (8 * i);
}

static void selftest(void)
{
	u8 *sram = calloc(1, PMP_TEMP_SRAM_SIZE);
	long mc = 0;
	int channel = -1;

	assert(sram);
	for (unsigned int i = 0; i < PMP_TEMP_CHANNELS; i++) {
		u8 *record = sram + apple_pmp_temp_records[i].offset;

		memcpy(record, apple_pmp_temp_records[i].name, 7);
		store32(record + PMP_TEMP_SAMPLE_OFFSET, (90 + i) * 64);
		store32(record + PMP_TEMP_VALID_OFFSET, 1);
	}
	assert(!apple_pmp_temp_hotspot_channel(sram, &mc, &channel));
	assert(mc == 95000 && channel == 5);
	store32(sram + apple_pmp_temp_records[5].offset + PMP_TEMP_VALID_OFFSET, 0);
	assert(!apple_pmp_temp_hotspot(sram, &mc) && mc == 94000);
	for (unsigned int i = 0; i < PMP_TEMP_CHANNELS; i++)
		store32(sram + apple_pmp_temp_records[i].offset + PMP_TEMP_VALID_OFFSET, 0);
	assert(apple_pmp_temp_hotspot(sram, &mc) == -ENODATA);
	sram[apple_pmp_temp_records[0].offset] = '?';
	assert(apple_pmp_temp_hotspot(sram, &mc) == -EIO);
	free(sram);
}

/* Records moved in a later firmware are found by name. */
static void locate_selftest(void)
{
	u8 *sram = calloc(1, PMP_TEMP_SRAM_SIZE);
	struct apple_pmp_temp_map map, old;
	const u32 shift = 0x1140;
	long mc = 0;
	int channel = -1;

	assert(sram);
	apple_pmp_temp_map_default(&map);
	assert(apple_pmp_temp_locate(sram, 0x3d000, PMP_TEMP_SRAM_SIZE, &map) == -ENOENT);
	for (unsigned int i = 0; i < PMP_TEMP_CHANNELS; i++) {
		u8 *record = sram + apple_pmp_temp_records[i].offset + shift;

		memcpy(record, apple_pmp_temp_records[i].name, 7);
		store32(record + PMP_TEMP_SAMPLE_OFFSET, (80 + i) * 64);
		store32(record + PMP_TEMP_VALID_OFFSET, 1);
	}
	/* The 25G83 offsets no longer hold the records. */
	assert(apple_pmp_temp_hotspot(sram, &mc) == -EIO);
	assert(!apple_pmp_temp_locate(sram, 0x3d000, PMP_TEMP_SRAM_SIZE, &map));
	for (unsigned int i = 0; i < PMP_TEMP_CHANNELS; i++)
		assert(map.offset[i] == apple_pmp_temp_records[i].offset + shift);
	assert(!apple_pmp_temp_hotspot_channel_map(sram, &map, &mc, &channel));
	assert(mc == 85000 && channel == 5);
	/* A name outside a plausible record (validity word > 1) is no candidate. */
	memcpy(sram + 0x40000, "te001m", 7);
	store32(sram + 0x40000 + PMP_TEMP_VALID_OFFSET, 7);
	old = map;
	assert(!apple_pmp_temp_locate(sram, 0x3d000, PMP_TEMP_SRAM_SIZE, &map));
	assert(!memcmp(&map, &old, sizeof(map)));
	/* A second plausible copy: the one in step with the first record wins. */
	store32(sram + 0x40000 + PMP_TEMP_VALID_OFFSET, 0);
	assert(!apple_pmp_temp_locate(sram, 0x3d000, PMP_TEMP_SRAM_SIZE, &map));
	assert(map.offset[2] == apple_pmp_temp_records[2].offset + shift);
	/* Two copies of the first record: ambiguous, and the map is kept. */
	memcpy(sram + 0x41000, "ta000m", 7);
	assert(apple_pmp_temp_locate(sram, 0x3d000, PMP_TEMP_SRAM_SIZE, &map) == -EEXIST);
	assert(map.offset[2] == apple_pmp_temp_records[2].offset + shift);
	/* The search stays inside the range it is given. */
	assert(apple_pmp_temp_locate(sram, 0x69800, PMP_TEMP_SRAM_SIZE, &map) == -ENOENT);
	assert(apple_pmp_temp_locate(sram, 0x3d001, PMP_TEMP_SRAM_SIZE, &map) == -EINVAL);
	free(sram);
}

/* Five-record PMP firmwares (e.g. T8140 without tp002m) locate cleanly. */
static void locate_five_record_selftest(void)
{
	const size_t t8140_size = 0xa0000;
	const u32 base = 0x74f94;
	u8 *sram = calloc(1, t8140_size);
	struct apple_pmp_temp_map map;
	long mc = 0;
	int channel = -1;

	assert(sram);
	assert(apple_pmp_temp_locate_count(sram, 0x3c000, t8140_size, 0, &map) == -EINVAL);
	assert(apple_pmp_temp_locate_count(sram, 0x3c000, t8140_size,
					   PMP_TEMP_CHANNELS + 1, &map) == -EINVAL);
	/* String-table names with a plausible valid=0 word on tp001m. */
	for (unsigned int i = 0; i < 5; i++) {
		u8 *entry = sram + 0x732ec + i * 0x14;

		memcpy(entry, apple_pmp_temp_records[i].name, 7);
		store32(entry + PMP_TEMP_VALID_OFFSET, i == 4 ? 0 : 27952 + i);
	}
	for (unsigned int i = 0; i < 5; i++) {
		u8 *record = sram + base + i * PMP_TEMP_RECORD_STRIDE;

		memcpy(record, apple_pmp_temp_records[i].name, 7);
		store32(record + PMP_TEMP_SAMPLE_OFFSET, i == 4 ? 0 : (45 + i * 3) * 64);
		store32(record + PMP_TEMP_VALID_OFFSET, i == 4 ? 0 : 1);
	}
	/* Full 6-record search still fails because tp002m is absent. */
	assert(apple_pmp_temp_locate(sram, 0x3c000, t8140_size, &map) == -ENOENT);
	/* 5-record search locates ta000m..tp001m and marks tp002m absent. */
	assert(!apple_pmp_temp_locate_count(sram, 0x3c000, t8140_size, 5, &map));
	for (unsigned int i = 0; i < 5; i++)
		assert(map.offset[i] == base + i * PMP_TEMP_RECORD_STRIDE);
	assert(map.offset[5] == PMP_TEMP_OFFSET_NONE);
	assert(apple_pmp_temp_sample_map(sram, &map, 4, &mc) == -ENODATA);
	assert(apple_pmp_temp_sample_map(sram, &map, 5, &mc) == -ENODATA);
	assert(!apple_pmp_temp_hotspot_channel_map(sram, &map, &mc, &channel));
	assert(mc == 54000 && channel == 3);
	free(sram);
}

int main(int argc, char **argv)
{
	int raw;
	u32 valid;
	unsigned int actual, expected;

	(void)argv;
	if (argc > 1) {
		selftest();
		locate_selftest();
		locate_five_record_selftest();
		puts("Production PMP hotspot, missing-record and record-location checks passed");
		return 0;
	}
	while (scanf("%d %u %u %u", &raw, &valid, &actual, &expected) == 4) {
		u8 record[PMP_TEMP_RECORD_SIZE] = { 0 };
		long value = 0;
		int ret;

		if (actual >= PMP_TEMP_CHANNELS || expected >= PMP_TEMP_CHANNELS)
			return 1;
		memcpy(record, apple_pmp_temp_records[actual].name, 7);
		store32(record + PMP_TEMP_SAMPLE_OFFSET, raw);
		store32(record + PMP_TEMP_VALID_OFFSET, valid);
		ret = apple_pmp_temp_decode(record, apple_pmp_temp_records[expected].name, &value);
		printf("%d %ld\n", ret, value);
	}
	return ferror(stdin) ? 1 : 0;
}
