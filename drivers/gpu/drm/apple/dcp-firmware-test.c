// SPDX-License-Identifier: GPL-2.0-only
/* Included by dcp.c to exercise probe's firmware admission without hardware. */
#include <kunit/test.h>

static void dcp_firmware_13_5_compat(struct kunit *test)
{
	static const char primary[] = "apple,t8112-dcp\0apple,dcp";
	static const char external[] = "apple,t8112-dcpext\0apple,dcpext";
	__be32 firmware[] = { cpu_to_be32(13), cpu_to_be32(5), 0 };
	__be32 compat[] = { cpu_to_be32(13), cpu_to_be32(3), 0 };
	struct property properties[] = {
		{ .name = "apple,firmware-compat", .length = sizeof(compat),
		  .value = compat, .next = &properties[1] },
		{ .name = "apple,firmware-version", .length = sizeof(firmware),
		  .value = firmware, .next = &properties[2] },
		{ .name = "compatible", .length = sizeof(primary), .value = (void *)primary },
	};
	struct device_node node = { .properties = properties };
	struct device dev = {
		.init_name = "dcp-firmware-test",
		.of_node = &node,
		.driver = &apple_platform_driver.driver,
	};

	/* The 13.5 stub can advertise 13.3 IOMFB compatibility. */
	KUNIT_ASSERT_NOT_NULL(test, of_device_get_match_data(&dev));
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&dev), DCP_FIRMWARE_V_13_5);
	firmware[1] = cpu_to_be32(3);
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&dev), DCP_FIRMWARE_UNKNOWN);
	firmware[1] = cpu_to_be32(5);

	properties[2].length = sizeof(external);
	properties[2].value = (void *)external;
	KUNIT_ASSERT_NOT_NULL(test, of_device_get_match_data(&dev));
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&dev), DCP_FIRMWARE_V_13_5);
	compat[1] = cpu_to_be32(5);
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&dev), DCP_FIRMWARE_V_13_5);
}

static void dcp_firmware_27_method_admission(struct kunit *test)
{
	struct device dev = { .init_name = "dcp-firmware-test" };
	const struct dcp_method_entry *methods = iomfb_v27_methods("27.2.0");
	const struct dcp_method_entry *earlier = iomfb_v27_methods("27.0.0");
	struct dcp_method_entry *incomplete;
	unsigned int missing;

	KUNIT_ASSERT_NOT_NULL(test, methods);
	KUNIT_ASSERT_NOT_NULL(test, earlier);
	KUNIT_EXPECT_PTR_NE(test, methods, earlier);
	KUNIT_EXPECT_NE(test, memcmp(methods[dcpep_swap_submit].tag,
				     earlier[dcpep_swap_submit].tag,
				     sizeof(methods[dcpep_swap_submit].tag)), 0);
	KUNIT_EXPECT_EQ(test, dcp_v27_method_table(&dev, "27.2.0"), DCP_FIRMWARE_V_27_0);
	KUNIT_EXPECT_EQ(test, dcp_v27_method_table(&dev, "27.3.0"), DCP_FIRMWARE_UNKNOWN);
	KUNIT_EXPECT_EQ(test, dcp_v27_method_table(&dev, "27.2.1"), DCP_FIRMWARE_UNKNOWN);

	incomplete = kunit_kmalloc(test, sizeof(*methods) * dcpep_num_methods, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, incomplete);
	memcpy(incomplete, methods, sizeof(*methods) * dcpep_num_methods);
	memset(incomplete[dcpep_dfb_ready_query].tag, 0,
	       sizeof(incomplete[dcpep_dfb_ready_query].tag));
	KUNIT_EXPECT_NULL(test, iomfb_v27_missing_method(incomplete, &missing));
	KUNIT_EXPECT_EQ(test, missing, 0U);
	memset(incomplete[dcpep_swap_submit].tag, 0, sizeof(incomplete[dcpep_swap_submit].tag));
	KUNIT_EXPECT_STREQ(test, iomfb_v27_missing_method(incomplete, &missing),
			   methods[dcpep_swap_submit].name);
	KUNIT_EXPECT_EQ(test, missing, 1U);
}

/*
 * Firmware 27 provider clocks on a T602x display processor: the 27.2 ADT
 * lists none (an empty /arm-io/disp0 and dispext<n> clock-ids), and the
 * node keeps its display clock.
 */
static void dcp_firmware_27_empty_clock_table(struct kunit *test)
{
	static const char primary[] = "apple,t6020-dcp\0apple,dcp";
	__be32 display = cpu_to_be32(1);
	struct property properties[] = {
		{ .name = "apple,clock-ids", .length = 0, .value = &display,
		  .next = &properties[1] },
		{ .name = "clocks", .length = sizeof(display), .value = &display,
		  .next = &properties[2] },
		{ .name = "compatible", .length = sizeof(primary), .value = (void *)primary },
	};
	struct device_node node = { .properties = properties };
	struct device dev = { .init_name = "dcp-firmware-test", .of_node = &node };
	struct apple_dcp *dcp = kunit_kzalloc(test, sizeof(*dcp), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, dcp);
	dcp->dev = &dev;
	dcp->num_firmware_clocks = 3;
	KUNIT_EXPECT_EQ(test, dcp_firmware_clocks_v27(dcp), 0);
	KUNIT_EXPECT_EQ(test, dcp->num_firmware_clocks, 0U);
	KUNIT_EXPECT_NULL(test, dcp->firmware_clocks);

	/* Without the table the firmware's clocks are unknown: refused. */
	properties[0].name = "apple,unrelated";
	KUNIT_EXPECT_EQ(test, dcp_firmware_clocks_v27(dcp), -EINVAL);
}

/*
 * Explicit match-data and image-UUID pins stay ahead of generic firmware-27
 * admission: T8122 wrong/missing 27.2 UUIDs and internal T8142 unknown 27.x
 * builds are terminally refused rather than using generic v27 or H17P,
 * while generic refmac DCPs (T6030, T8112) take firmware 27 on complete 27.x
 * method tables and refuse incomplete ones.
 */
static void dcp_firmware_27_pin_precedence(struct kunit *test)
{
	static const char t6030[] = "apple,t6030-dcp";
	static const char t6041[] = "apple,t6041-dcp\0apple,dcp";
	static const char t6041_ext[] = "apple,t6041-dcpext\0apple,dcpext";
	static const char t8122[] = "apple,t8122-dcp\0apple,dcp";
	static const char t8122_ext[] = "apple,t8122-dcpext\0apple,dcpext";
	static const char t8142[] = "apple,t8142-dcp";
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T8132)
	static const char t8132[] = "apple,t8132-dcp";
#endif
	static const char bad_uuid[] = "00000000-0000-0000-0000-000000000000";
	__be32 compat_26_6[] = { cpu_to_be32(26), cpu_to_be32(6), cpu_to_be32(2) };
	__be32 compat_27_0[] = { cpu_to_be32(27), 0, 0 };
	__be32 compat_27_1[] = { cpu_to_be32(27), cpu_to_be32(1), 0 };
	__be32 compat_27_2[] = { cpu_to_be32(27), cpu_to_be32(2), 0 };
	__be32 compat_27_3[] = { cpu_to_be32(27), cpu_to_be32(3), 0 };
	struct dcp_pin_precedence_fixture {
		struct property props[4];
		struct property ext_props[3];
		struct device_node node;
		struct device_node ext_node;
		struct device dev;
	} *fx;

	fx = kunit_kzalloc(test, sizeof(*fx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, fx);

	fx->props[0] = (struct property) {
		.name = "apple,firmware-compat",
		.length = sizeof(compat_27_2),
		.value = compat_27_2,
		.next = &fx->props[1],
	};
	fx->props[1] = (struct property) {
		.name = "apple,firmware-version",
		.length = sizeof(compat_27_2),
		.value = compat_27_2,
		.next = &fx->props[2],
	};
	fx->props[2] = (struct property) {
		.name = "apple,firmware-uuid",
		.length = sizeof(bad_uuid),
		.value = (void *)bad_uuid,
		.next = &fx->props[3],
	};
	fx->props[3] = (struct property) {
		.name = "compatible",
		.length = sizeof(t6030),
		.value = (void *)t6030,
	};
	fx->ext_props[0] = (struct property) {
		.name = "apple,firmware-compat",
		.length = sizeof(compat_27_2),
		.value = compat_27_2,
		.next = &fx->ext_props[1],
	};
	fx->ext_props[1] = (struct property) {
		.name = "apple,firmware-version",
		.length = sizeof(compat_27_2),
		.value = compat_27_2,
		.next = &fx->ext_props[2],
	};
	fx->ext_props[2] = (struct property) {
		.name = "compatible",
		.length = sizeof(t8122_ext),
		.value = (void *)t8122_ext,
	};
	fx->node.properties = fx->props;
	fx->ext_node.properties = fx->ext_props;
	fx->dev.init_name = "dcp-firmware-test";
	fx->dev.of_node = &fx->node;
	fx->dev.driver = &apple_platform_driver.driver;

	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_V_27_0);

	fx->props[0].value = compat_27_3;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_UNKNOWN);
	fx->props[0].value = compat_27_2;

	/* T6041 internal and external UUID pins remain enforced on 27.2. */
	fx->props[3].length = sizeof(t6041);
	fx->props[3].value = (void *)t6041;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_UNKNOWN);

	fx->props[2].length = sizeof(APPLE_T6041_DCP_26B123_UUID);
	fx->props[2].value = (void *)APPLE_T6041_DCP_26B123_UUID;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_V_27_0);

	fx->props[3].length = sizeof(t6041_ext);
	fx->props[3].value = (void *)t6041_ext;
	fx->props[2].length = sizeof(bad_uuid);
	fx->props[2].value = (void *)bad_uuid;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_UNKNOWN);

	fx->props[2].name = "apple,unrelated";
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_UNKNOWN);

	fx->props[2].name = "apple,firmware-uuid";
	fx->props[2].length = sizeof(APPLE_T6041_DCP_26B123_UUID);
	fx->props[2].value = (void *)APPLE_T6041_DCP_26B123_UUID;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_V_27_0);

	/* T8122 wrong or missing 27.2 UUID is terminally refused (never takes generic v27). */
	fx->props[3].length = sizeof(t8122);
	fx->props[3].value = (void *)t8122;
	fx->props[2].name = "apple,firmware-uuid";
	fx->props[2].length = sizeof(bad_uuid);
	fx->props[2].value = (void *)bad_uuid;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_UNKNOWN);
	KUNIT_EXPECT_FALSE(test,
			   apple_t8122_dcpext_v27_2_for_internal(&fx->ext_node, &fx->node));

	fx->props[2].name = "apple,unrelated";
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_UNKNOWN);
	KUNIT_EXPECT_FALSE(test,
			   apple_t8122_dcpext_v27_2_for_internal(&fx->ext_node, &fx->node));

	fx->props[2].name = "apple,firmware-uuid";
	fx->props[2].length = sizeof(APPLE_T8122_DCP_26B123_UUID);
	fx->props[2].value = (void *)APPLE_T8122_DCP_26B123_UUID;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_V_27_0);
	KUNIT_EXPECT_TRUE(test,
			  apple_t8122_dcpext_v27_2_for_internal(&fx->ext_node, &fx->node));

	/* T8122 external with mismatched version is terminally refused regardless of live tree. */
	fx->ext_props[1].value = compat_27_0;
	KUNIT_EXPECT_FALSE(test,
			   apple_t8122_dcpext_v27_2_for_internal(&fx->ext_node, &fx->node));
	fx->dev.of_node = &fx->ext_node;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_UNKNOWN);
	fx->ext_props[1].value = compat_27_2;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			apple_t8122_dcpext_v27_2(&fx->ext_node) ?
			DCP_FIRMWARE_V_27_0 : DCP_FIRMWARE_UNKNOWN);
	fx->dev.of_node = &fx->node;

	/* Internal T8142: known 27.x takes v27, unknown 27.x is refused (never takes H17P). */
	fx->props[3].length = sizeof(t8142);
	fx->props[3].value = (void *)t8142;
	fx->props[0].value = compat_27_0;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_V_27_0);
	fx->props[0].value = compat_27_2;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_V_27_0);
	fx->props[0].value = compat_27_1;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_UNKNOWN);
	fx->props[0].value = compat_27_3;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_UNKNOWN);
	fx->props[0].value = compat_26_6;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_H17P);
	fx->props[0].value = compat_27_2;

#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T8132)
	/*
	 * T8132 on 27.2 without clocks or an M4 handoff is refused regardless
	 * of machine or global /chosen version (never falls back to M4 or v27).
	 */
	fx->props[3].length = sizeof(t8132);
	fx->props[3].value = (void *)t8132;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_UNKNOWN);
#endif
}

#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T8132)
/*
 * T8132 internal and external DCP backend selection keys on each DCP node's
 * own handoff properties (apple,clock-ids + UUID for v27;
 * apple,t8132-dcp-firmware-ready or 26.6.2 fallback for internal M4;
 * apple,t8132-dcpext-firmware-ready for external M4), never on board checks.
 */
static void dcp_firmware_t8132_per_node_handoff(struct kunit *test)
{
	static const char t8132[] = "apple,t8132-dcp";
	static const char t8132_ext[] = "apple,t8132-dcpext";
	__be32 fw_26_5[] = { cpu_to_be32(26), cpu_to_be32(5), cpu_to_be32(1) };
	__be32 fw_26_6[] = { cpu_to_be32(26), cpu_to_be32(6), cpu_to_be32(2) };
	__be32 fw_27_2[] = { cpu_to_be32(27), cpu_to_be32(2), 0 };
	__be32 ready_1 = cpu_to_be32(1);
	__be32 ready_0 = cpu_to_be32(0);
	__be32 clk_ids[] = { cpu_to_be32(1), cpu_to_be32(2) };
	struct t8132_handoff_fixture {
		struct property compat;
		struct property fw_ver;
		struct property fw_compat;
		struct property uuid;
		struct property ready;
		struct property clocks;
		struct device_node node;
		struct device dev;
	} *fx;

	fx = kunit_kzalloc(test, sizeof(*fx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, fx);

	fx->compat = (struct property) {
		.name = "compatible",
		.length = sizeof(t8132),
		.value = (void *)t8132,
		.next = &fx->fw_ver,
	};
	fx->fw_ver = (struct property) {
		.name = "apple,firmware-version",
		.length = sizeof(fw_27_2),
		.value = fw_27_2,
		.next = &fx->fw_compat,
	};
	fx->fw_compat = (struct property) {
		.name = "apple,firmware-compat",
		.length = sizeof(fw_27_2),
		.value = fw_27_2,
		.next = &fx->uuid,
	};
	fx->uuid = (struct property) {
		.name = "apple,firmware-uuid",
		.length = sizeof(APPLE_T8132_DCP_26B123_UUID),
		.value = (void *)APPLE_T8132_DCP_26B123_UUID,
		.next = &fx->ready,
	};
	fx->ready = (struct property) {
		.name = "apple,t8132-dcp-firmware-ready",
		.length = sizeof(ready_1),
		.value = &ready_1,
		.next = &fx->clocks,
	};
	fx->clocks = (struct property) {
		.name = "apple,clock-ids",
		.length = sizeof(clk_ids),
		.value = clk_ids,
	};
	fx->node.properties = &fx->compat;
	fx->dev.init_name = "dcp-t8132-handoff-test";
	fx->dev.of_node = &fx->node;
	fx->dev.driver = &apple_platform_driver.driver;

	/* Internal 27.2 with clocks + UUID + ready=1 -> v27 backend. */
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_V_27_0);
	/* Internal 27.2 with explicit ready=0 -> refused. */
	fx->ready.value = &ready_0;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_UNKNOWN);
	/* Internal 27.2 with clocks + UUID and absent marker (older loader) -> v27. */
	fx->uuid.next = &fx->clocks;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_V_27_0);
	/* Internal 27.2 without clocks and without marker -> refused. */
	fx->uuid.next = NULL;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_UNKNOWN);

	/* Internal M4 handoff: ready=1 without clocks -> DCP_FIRMWARE_M4. */
	fx->fw_ver.value = fw_26_6;
	fx->fw_compat.value = fw_26_6;
	fx->ready.value = &ready_1;
	fx->uuid.next = &fx->ready;
	fx->ready.next = NULL;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_M4);
	/* Internal M4: explicit ready=0 refuses even on 26.6.2. */
	fx->ready.value = &ready_0;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_UNKNOWN);
	/* Internal M4: clockless 26.5.1 with ready=1 is refused. */
	fx->ready.value = &ready_1;
	fx->fw_ver.value = fw_26_5;
	fx->fw_compat.value = fw_26_5;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_UNKNOWN);
	fx->fw_ver.value = fw_26_6;
	fx->fw_compat.value = fw_26_6;
	/* Internal M4: absent marker falls back to 26.6.2. */
	fx->uuid.next = NULL;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_M4);

	/* External DCP: ready=1 without clocks -> DCP_FIRMWARE_M4. */
	fx->compat.length = sizeof(t8132_ext);
	fx->compat.value = (void *)t8132_ext;
	fx->ready.name = "apple,t8132-dcpext-firmware-ready";
	fx->ready.value = &ready_1;
	fx->uuid.next = &fx->ready;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_M4);
	/* External DCP: clockless 26.5.1 with ready=1 is refused. */
	fx->fw_ver.value = fw_26_5;
	fx->fw_compat.value = fw_26_5;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_UNKNOWN);
	fx->fw_ver.value = fw_26_6;
	fx->fw_compat.value = fw_26_6;
	/* External DCP: absent marker is refused even on 26.6.2. */
	fx->uuid.next = NULL;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_UNKNOWN);
	/* External DCP: 27.2 UUID selects v27 backend. */
	fx->fw_ver.value = fw_27_2;
	fx->fw_compat.value = fw_27_2;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_V_27_0);
}
#endif

/*
 * The T6030 internal panel on firmware 27 (a J516s's catalogue): the profile
 * keeps it at the timing iBoot left it at, as on T6050.  Its external
 * processors run the same image and keep every mode.
 */
static void dcp_firmware_27_t6030_boot_rate(struct kunit *test)
{
	static const struct {
		int clock, vsync_start, vsync_end, vtotal, rate;
	} timings[] = {
		{ 1042130, 2352, 2360, 2456, 120 },
		{ 521065, 2352, 2360, 2456, 60 },
		{ 520544, 2352, 2360, 2456, 60 },
		{ 520853, 2842, 2850, 2946, 50 },
		{ 416852, 2352, 2360, 2456, 48 },
		{ 416435, 2352, 2360, 2456, 48 },
	};
	static const char internal[] = "apple,t6030-dcp";
	static const char external[] = "apple,t6030-dcpext\0apple,dcpext";
	struct property compatible = {
		.name = "compatible", .length = sizeof(internal), .value = (void *)internal,
	};
	struct device_node node = { .properties = &compatible };
	struct device dev = {
		.init_name = "dcp-firmware-test",
		.of_node = &node,
		.driver = &apple_platform_driver.driver,
	};
	struct platform_device *pipeline = kunit_kzalloc(test, sizeof(*pipeline), GFP_KERNEL);
	struct apple_connector *connector = kunit_kzalloc(test, sizeof(*connector), GFP_KERNEL);
	struct apple_dcp *dcp = kunit_kzalloc(test, sizeof(*dcp), GFP_KERNEL);
	const struct apple_dcp_hw_data *hw = of_device_get_match_data(&dev);
	struct dcp_display_mode *catalog;
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, pipeline);
	KUNIT_ASSERT_NOT_NULL(test, connector);
	KUNIT_ASSERT_NOT_NULL(test, dcp);
	KUNIT_ASSERT_NOT_NULL(test, hw);
	catalog = kunit_kcalloc(test, ARRAY_SIZE(timings), sizeof(*catalog), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, catalog);
	for (i = 0; i < ARRAY_SIZE(timings); i++) {
		struct drm_display_mode *m = &catalog[i].mode;

		m->clock = timings[i].clock;
		m->hdisplay = 3456;
		m->hsync_start = 3464;
		m->hsync_end = 3496;
		m->htotal = 3536;
		m->vdisplay = 2234;
		m->vsync_start = timings[i].vsync_start;
		m->vsync_end = timings[i].vsync_end;
		m->vtotal = timings[i].vtotal;
		m->type = DRM_MODE_TYPE_DRIVER | (i ? 0 : DRM_MODE_TYPE_PREFERRED);
		KUNIT_ASSERT_EQ(test, drm_mode_vrefresh(m), timings[i].rate);
	}
	dcp->hw = *hw;
	dcp->fw_compat = DCP_FIRMWARE_V_27_0;
	dcp_modes_init(dcp);
	spin_lock_init(&dcp->metadata.lock);
	mutex_init(&dcp->dcpavserv.lock);
	mutex_init(&dcp->hpd_mutex);
	dcp->connector = connector;
	dcp->modes = catalog;
	dcp->nr_modes = ARRAY_SIZE(timings);
	dcp->modes_admitted = true;
	connector->dcp = pipeline;
	platform_set_drvdata(pipeline, dcp);

	/* No rate in the log: the native 120 Hz timing alone. */
	for (i = 0; i < ARRAY_SIZE(timings); i++)
		KUNIT_EXPECT_EQ(test, dcp_mode_valid(&connector->base, &catalog[i].mode),
				timings[i].rate == 120 ? MODE_OK : MODE_BAD);

	/* iBoot left it at 60 Hz: no mode set to 120 Hz either. */
	dcp_rtk_syslog_boot_rate(dcp, "IOMFB update_rr_index syncrate 60");
	for (i = 0; i < ARRAY_SIZE(timings); i++)
		KUNIT_EXPECT_EQ(test, dcp_mode_valid(&connector->base, &catalog[i].mode),
				timings[i].rate == 60 ? MODE_OK : MODE_BAD);

	compatible.length = sizeof(external);
	compatible.value = (void *)external;
	hw = of_device_get_match_data(&dev);
	KUNIT_ASSERT_NOT_NULL(test, hw);
	KUNIT_EXPECT_FALSE(test, hw->only_120hz_modes);

	/* T6031 exposes all fixed ProMotion rates after the 5-window ADT layout fix. */
	{
		static const char t6031[] = "apple,t6031-dcp";

		compatible.length = sizeof(t6031);
		compatible.value = (void *)t6031;
		hw = of_device_get_match_data(&dev);
		KUNIT_ASSERT_NOT_NULL(test, hw);
		KUNIT_EXPECT_FALSE(test, hw->only_120hz_modes);
	}

	/* The catalogue is the test's. */
	dcp->modes = NULL;
	dcp->nr_modes = 0;
	dcp_modes_release(dcp);
}

static void dcp_typec_routes_available_children(struct kunit *test)
{
	static const char disabled[] = "disabled";
	static const char okay[] = "okay";
	struct property child_status = {
		.name = "status", .length = sizeof(disabled), .value = (void *)disabled,
	};
	struct device_node child = {
		.name = "route", .full_name = "route@0", .properties = &child_status,
	};
	struct device_node routes = {
		.name = "typec-routes", .full_name = "typec-routes",
	};
	struct device_node parent = {
		.name = "dcp", .full_name = "dcp", .child = &routes,
	};

	/* Empty typec-routes container has no available route children. */
	KUNIT_EXPECT_FALSE(test, dcp_has_available_typec_routes(&parent));

	/* Container with only disabled child routes has no available routes. */
	routes.child = &child;
	KUNIT_EXPECT_FALSE(test, dcp_has_available_typec_routes(&parent));

	/* Available child route activates Type-C route detection. */
	child_status.length = sizeof(okay);
	child_status.value = (void *)okay;
	KUNIT_EXPECT_TRUE(test, dcp_has_available_typec_routes(&parent));
}

static void dcp_test_ext_idle_cleanup(void *data)
{
	struct apple_dcp *dcp = data;

	cancel_delayed_work_sync(&dcp->ext_idle_wq);
}

/*
 * With T8020 dark-DART save and wake ordering fixes in place, runtime idle-off
 * is enabled and armed on s2r_disp_dart_with_dcp pipelines as well as
 * non-coupled pipelines.
 */
static void dcp_ext_idle_s2r_disp_dart_gate(struct kunit *test)
{
	static const char compat[] = "apple,t8103-dcpext";
	struct property props[] = {
		{ .name = "apple,display-power", .next = &props[1] },
		{ .name = "compatible", .length = sizeof(compat),
		  .value = (void *)compat },
	};
	struct device_node node = {
		.name = "dcpext",
		.full_name = "dcpext",
		.properties = props,
	};
	struct device dev = {
		.init_name = "dcp-ext-idle-test",
		.of_node = &node,
	};
	struct apple_dcp *dcp = kunit_kzalloc(test, sizeof(*dcp), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, dcp);
	dcp->dev = &dev;
	dcp->hw = apple_dcp_hw_t8103_dcpext;
	dcp->fw_compat = DCP_FIRMWARE_V_27_0;
	dcp->v27_methods = iomfb_v27_methods("27.2.0");
	KUNIT_ASSERT_NOT_NULL(test, dcp->v27_methods);
	dcp->fixed_connector_type = DRM_MODE_CONNECTOR_USB;
	mutex_init(&dcp->hpd_mutex);
	mutex_init(&dcp->ext_idle_lock);
	INIT_DELAYED_WORK(&dcp->ext_idle_wq, dcp_ext_idle_off_work);
	dcp->ext_idle_initialized = true;
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, dcp_test_ext_idle_cleanup, dcp),
			0);

	KUNIT_EXPECT_TRUE(test, dcp_s2r_ext_capable(dcp));
	KUNIT_EXPECT_TRUE(test, dcp_ext_idle_capable(dcp));
	dcp_ext_idle_open(dcp);
	KUNIT_EXPECT_EQ(test, (int)dcp->ext_idle_state, (int)DCP_EXT_IDLE_ON);
	dcp_ext_idle_kick(dcp);
	KUNIT_EXPECT_TRUE(test, dcp->ext_idle_armed);
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&dcp->ext_idle_wq));
	dcp_ext_idle_close(dcp, false);
	KUNIT_EXPECT_FALSE(test, dcp->ext_idle_armed);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&dcp->ext_idle_wq));

	dcp->hw.s2r_disp_dart_with_dcp = false;
	KUNIT_EXPECT_TRUE(test, dcp_ext_idle_capable(dcp));
	dcp_ext_idle_open(dcp);
	KUNIT_EXPECT_EQ(test, (int)dcp->ext_idle_state, (int)DCP_EXT_IDLE_ON);
	dcp_ext_idle_kick(dcp);
	KUNIT_EXPECT_TRUE(test, dcp->ext_idle_armed);
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&dcp->ext_idle_wq));
	dcp_ext_idle_close(dcp, false);
	KUNIT_EXPECT_FALSE(test, dcp->ext_idle_armed);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&dcp->ext_idle_wq));

	dcp->hw.no_ext_idle = true;
	KUNIT_EXPECT_TRUE(test, dcp_s2r_ext_capable(dcp));
	KUNIT_EXPECT_FALSE(test, dcp_ext_idle_capable(dcp));
}

/*
 * Open DP audio DMA users keep an idle-capable external DCP eligible-blocked
 * and re-arm idle power-off once released, while non-DCP test devices no-op.
 */
static void dcp_ext_idle_audio_dma_pin(struct kunit *test)
{
	static const char compat[] = "apple,t8142-dcpext";
	struct property props[] = {
		{ .name = "apple,display-power", .next = &props[1] },
		{ .name = "compatible", .length = sizeof(compat),
		  .value = (void *)compat },
	};
	struct device_node node = {
		.name = "dcpext",
		.full_name = "dcpext",
		.properties = props,
	};
	struct device dev = {
		.init_name = "dcp-ext-idle-audio-test",
		.of_node = &node,
	};
	struct apple_dcp *dcp = kunit_kzalloc(test, sizeof(*dcp), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, dcp);
	dcp->dev = &dev;
	dcp->hw = apple_dcp_hw_t8142_dcpext;
	dcp->hw.s2r_untested = false;
	dcp->fw_compat = DCP_FIRMWARE_V_27_0;
	dcp->v27_methods = iomfb_v27_methods("27.2.0");
	KUNIT_ASSERT_NOT_NULL(test, dcp->v27_methods);
	dcp->fixed_connector_type = DRM_MODE_CONNECTOR_USB;
	dcp->rtk = (void *)1;
	mutex_init(&dcp->hpd_mutex);
	mutex_init(&dcp->ext_idle_lock);
	INIT_DELAYED_WORK(&dcp->ext_idle_wq, dcp_ext_idle_off_work);
	dcp->ext_idle_initialized = true;
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, dcp_test_ext_idle_cleanup, dcp),
			0);

	/* Non-apple_dcp device (as used in standalone audio KUnit tests) is a no-op. */
	KUNIT_EXPECT_EQ(test, dcp_audio_dma_get(&dev), 0);
	dcp_audio_dma_put(&dev);

	dev.driver = &apple_platform_driver.driver;
	dev_set_drvdata(&dev, dcp);
	dcp_ext_idle_open(dcp);
	KUNIT_EXPECT_TRUE(test, dcp_ext_idle_eligible(dcp));

	KUNIT_EXPECT_EQ(test, dcp_audio_dma_get(&dev), 0);
	KUNIT_EXPECT_EQ(test, dcp->ext_idle_audio_users, 1U);
	KUNIT_EXPECT_FALSE(test, dcp->ext_idle_armed);
	KUNIT_EXPECT_FALSE(test, dcp_ext_idle_eligible(dcp));

	dcp_audio_dma_put(&dev);
	KUNIT_EXPECT_EQ(test, dcp->ext_idle_audio_users, 0U);
	KUNIT_EXPECT_TRUE(test, dcp_ext_idle_eligible(dcp));
	KUNIT_EXPECT_TRUE(test, dcp->ext_idle_armed);
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&dcp->ext_idle_wq));

	dcp_ext_idle_close(dcp, false);
	KUNIT_EXPECT_EQ(test, dcp_audio_dma_get(&dev), -ENODEV);
}

static struct kunit_case dcp_firmware_cases[] = {
	KUNIT_CASE(dcp_firmware_13_5_compat),
	KUNIT_CASE(dcp_firmware_27_method_admission),
	KUNIT_CASE(dcp_firmware_27_empty_clock_table),
	KUNIT_CASE(dcp_firmware_27_pin_precedence),
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T8132)
	KUNIT_CASE(dcp_firmware_t8132_per_node_handoff),
#endif
	KUNIT_CASE(dcp_firmware_27_t6030_boot_rate),
	KUNIT_CASE(dcp_typec_routes_available_children),
	KUNIT_CASE(dcp_ext_idle_s2r_disp_dart_gate),
	KUNIT_CASE(dcp_ext_idle_audio_dma_pin),
	{}
};

static struct kunit_suite dcp_firmware_suite = {
	.name = "apple-dcp-firmware",
	.test_cases = dcp_firmware_cases,
};

kunit_test_suite(dcp_firmware_suite);
