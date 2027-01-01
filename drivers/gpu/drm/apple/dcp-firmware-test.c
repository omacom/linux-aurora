// SPDX-License-Identifier: GPL-2.0-only
/* Included by dcp.c to exercise probe's firmware admission without hardware. */
#include <kunit/device.h>
#include <kunit/of.h>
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
 * Explicit match-data and firmware-27.2 version gates stay ahead of generic
 * firmware-27 admission: T6041, T8122, T6031 and T6030 admit any 27.2-compat
 * image regardless of build UUID (including point-release and absent UUIDs),
 * while unsupported 27.x versions and internal T8142 unknown 27.x builds are
 * terminally refused rather than using generic v27 or H17P.
 */
static void dcp_firmware_27_pin_precedence(struct kunit *test)
{
	static const char t6030[] = "apple,t6030-dcp";
	static const char t6041[] = "apple,t6041-dcp\0apple,dcp";
	static const char t6041_ext[] = "apple,t6041-dcpext\0apple,dcpext";
	static const char t6031[] = "apple,t6031-dcp";
	static const char t6031_ext[] = "apple,t6031-dcpext";
	static const char t8122[] = "apple,t8122-dcp\0apple,dcp";
	static const char t8122_ext[] = "apple,t8122-dcpext\0apple,dcpext";
	static const char t8142[] = "apple,t8142-dcp";
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T8132)
	static const char t8132[] = "apple,t8132-dcp";
#endif
	static const char other_uuid[] = "11111111-2222-3333-4444-555555555555";
	__be32 compat_26_6[] = { cpu_to_be32(26), cpu_to_be32(6), cpu_to_be32(2) };
	__be32 compat_27_0[] = { cpu_to_be32(27), 0, 0 };
	__be32 compat_27_1[] = { cpu_to_be32(27), cpu_to_be32(1), 0 };
	__be32 compat_27_2[] = { cpu_to_be32(27), cpu_to_be32(2), 0 };
	__be32 fw_27_2_1[] = { cpu_to_be32(27), cpu_to_be32(2), cpu_to_be32(1) };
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
		.length = sizeof(other_uuid),
		.value = (void *)other_uuid,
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

	/* T6041 internal and external admit 27.2-compat builds regardless of UUID. */
	fx->props[3].length = sizeof(t6041);
	fx->props[3].value = (void *)t6041;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_V_27_0);

	fx->props[2].length = sizeof(APPLE_T6041_DCP_26B123_UUID);
	fx->props[2].value = (void *)APPLE_T6041_DCP_26B123_UUID;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_V_27_0);

	/* Newer 27.2.x/27.3.0 firmware reporting 27.2.0 compat is admitted; 27.0 is not. */
	fx->props[1].value = fw_27_2_1;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_V_27_0);
	fx->props[1].value = compat_27_3;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_V_27_0);
	fx->props[1].value = compat_27_0;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_UNKNOWN);
	fx->props[1].value = compat_27_2;

	/* Desktop 26.6.2 still routes to DCP_FIRMWARE_V_26_6_DESKTOP. */
	fx->props[0].value = compat_26_6;
	fx->props[1].value = compat_26_6;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_V_26_6_DESKTOP);
	fx->props[0].value = compat_27_2;
	fx->props[1].value = compat_27_2;

	fx->props[3].length = sizeof(t6041_ext);
	fx->props[3].value = (void *)t6041_ext;
	fx->props[2].length = sizeof(other_uuid);
	fx->props[2].value = (void *)other_uuid;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_V_27_0);

	fx->props[2].name = "apple,unrelated";
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_V_27_0);

	fx->props[0].value = compat_27_3;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_UNKNOWN);
	fx->props[0].value = compat_27_2;

	fx->props[2].name = "apple,firmware-uuid";
	fx->props[2].length = sizeof(APPLE_T6041_DCP_26B123_UUID);
	fx->props[2].value = (void *)APPLE_T6041_DCP_26B123_UUID;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_V_27_0);

	/* T8122 admits known, point-release, and absent UUIDs on 27.2.0 compat. */
	fx->props[3].length = sizeof(t8122);
	fx->props[3].value = (void *)t8122;
	fx->props[2].name = "apple,firmware-uuid";
	fx->props[2].length = sizeof(other_uuid);
	fx->props[2].value = (void *)other_uuid;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_V_27_0);
	KUNIT_EXPECT_TRUE(test,
			  apple_t8122_dcpext_v27_2_for_internal(&fx->ext_node, &fx->node));

	fx->props[2].name = "apple,unrelated";
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_V_27_0);
	KUNIT_EXPECT_TRUE(test,
			  apple_t8122_dcpext_v27_2_for_internal(&fx->ext_node, &fx->node));

	/* Non-27.2.0 firmware-27 builds remain terminally refused on T8122. */
	fx->props[0].value = compat_27_0;
	fx->props[1].value = compat_27_0;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_UNKNOWN);
	KUNIT_EXPECT_FALSE(test,
			   apple_t8122_dcpext_v27_2_for_internal(&fx->ext_node, &fx->node));
	fx->props[0].value = compat_27_2;
	fx->props[1].value = compat_27_2;

	fx->props[2].name = "apple,firmware-uuid";
	fx->props[2].length = sizeof(APPLE_T8122_DCP_26B123_UUID);
	fx->props[2].value = (void *)APPLE_T8122_DCP_26B123_UUID;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_V_27_0);
	KUNIT_EXPECT_TRUE(test,
			  apple_t8122_dcpext_v27_2_for_internal(&fx->ext_node, &fx->node));

	/* The 27.2.1 (26B131) image speaks the same 27.2.0 protocol. */
	fx->props[2].length = sizeof(APPLE_T8122_DCP_26B131_UUID);
	fx->props[2].value = (void *)APPLE_T8122_DCP_26B131_UUID;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_V_27_0);
	KUNIT_EXPECT_TRUE(test,
			  apple_t8122_dcpext_v27_2_for_internal(&fx->ext_node, &fx->node));
	fx->props[2].length = sizeof(APPLE_T8122_DCP_26B123_UUID);
	fx->props[2].value = (void *)APPLE_T8122_DCP_26B123_UUID;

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

	/* T6031 shares its internal 27.2 handoff regardless of UUID; versions must match. */
	fx->props[3].length = sizeof(t6031);
	fx->props[3].value = (void *)t6031;
	fx->ext_props[2].length = sizeof(t6031_ext);
	fx->ext_props[2].value = (void *)t6031_ext;
	fx->props[2].length = sizeof(other_uuid);
	fx->props[2].value = (void *)other_uuid;
	KUNIT_EXPECT_TRUE(test,
			  apple_t6031_dcpext_v27_2_for_internal(&fx->ext_node, &fx->node));
	fx->props[2].length = sizeof(APPLE_T6031_DCP_26B123_UUID);
	fx->props[2].value = (void *)APPLE_T6031_DCP_26B123_UUID;
	KUNIT_EXPECT_TRUE(test,
			  apple_t6031_dcpext_v27_2_for_internal(&fx->ext_node, &fx->node));
	fx->props[2].length = sizeof(APPLE_T6031_DCP_26B131_UUID);
	fx->props[2].value = (void *)APPLE_T6031_DCP_26B131_UUID;
	KUNIT_EXPECT_TRUE(test,
			  apple_t6031_dcpext_v27_2_for_internal(&fx->ext_node, &fx->node));
	fx->props[0].value = compat_27_0;
	KUNIT_EXPECT_FALSE(test,
			   apple_t6031_dcpext_v27_2_for_internal(&fx->ext_node, &fx->node));
	fx->props[0].value = compat_27_2;
	fx->ext_props[0].length = 2 * sizeof(__be32);
	KUNIT_EXPECT_FALSE(test,
			   apple_t6031_dcpext_v27_2_for_internal(&fx->ext_node, &fx->node));
	fx->ext_props[0].length = sizeof(compat_27_2);

	/* T6030 external on 27.2: requires compat 27.2.0, memory-ready=1, disp-0, and !idle. */
	{
		static const char t6030_ext[] = "apple,t6030-dcpext\0apple,dcpext";
		static const char reg_names_disp[] = "coproc\0disp-0";
		static const char reg_names_only[] = "coproc";
		static __be32 one = cpu_to_be32(1);
		struct property p[6] = {
			{ .name = "compatible", .length = sizeof(t6030_ext),
			  .value = (void *)t6030_ext },
			{ .name = "apple,t6030-dcpext-memory-ready", .length = sizeof(one),
			  .value = &one },
			{ .name = "apple,firmware-compat", .length = sizeof(compat_27_2),
			  .value = compat_27_2 },
			{ .name = "apple,firmware-uuid",
			  .length = sizeof(APPLE_T6030_DCP_26B123_UUID),
			  .value = (void *)APPLE_T6030_DCP_26B123_UUID },
			{ .name = "reg-names", .length = sizeof(reg_names_disp),
			  .value = (void *)reg_names_disp },
			{ .name = "apple,unrelated", .length = sizeof(one),
			  .value = &one },
		};
		struct device_node ext6 = { .properties = &p[0] };

		p[0].next = &p[1];
		p[1].next = &p[2];
		p[2].next = &p[3];
		p[3].next = &p[4];
		p[4].next = &p[5];
		KUNIT_EXPECT_TRUE(test, apple_t6030_dcpext_v27_2(&ext6));

		/* 26B131, newer point-release UUIDs, and absent UUID are all admitted. */
		p[3].length = sizeof(APPLE_T6030_DCP_26B131_UUID);
		p[3].value = (void *)APPLE_T6030_DCP_26B131_UUID;
		KUNIT_EXPECT_TRUE(test, apple_t6030_dcpext_v27_2(&ext6));
		p[3].length = sizeof(other_uuid);
		p[3].value = (void *)other_uuid;
		KUNIT_EXPECT_TRUE(test, apple_t6030_dcpext_v27_2(&ext6));
		p[3].name = "apple,unrelated";
		KUNIT_EXPECT_TRUE(test, apple_t6030_dcpext_v27_2(&ext6));
		p[3].name = "apple,firmware-uuid";
		p[3].length = sizeof(APPLE_T6030_DCP_26B123_UUID);
		p[3].value = (void *)APPLE_T6030_DCP_26B123_UUID;

		/* Missing disp-0 window (older bootloader) is not native 27.2. */
		p[4].length = sizeof(reg_names_only);
		p[4].value = (void *)reg_names_only;
		KUNIT_EXPECT_FALSE(test, apple_t6030_dcpext_v27_2(&ext6));
		p[4].length = sizeof(reg_names_disp);
		p[4].value = (void *)reg_names_disp;

		/* Idle-only marker keeps it out of the native 27.2 path. */
		p[5].name = "apple,t6030-dcpext-272-idle";
		KUNIT_EXPECT_FALSE(test, apple_t6030_dcpext_v27_2(&ext6));
		p[5].name = "apple,unrelated";

		/* Non-27.2.0 firmware-compat is refused. */
		p[2].value = compat_27_0;
		KUNIT_EXPECT_FALSE(test, apple_t6030_dcpext_v27_2(&ext6));
		p[2].value = compat_27_3;
		KUNIT_EXPECT_FALSE(test, apple_t6030_dcpext_v27_2(&ext6));
	}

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
	static const char other_uuid[] = "11111111-2222-3333-4444-555555555555";
	__be32 fw_26_5[] = { cpu_to_be32(26), cpu_to_be32(5), cpu_to_be32(1) };
	__be32 fw_26_6[] = { cpu_to_be32(26), cpu_to_be32(6), cpu_to_be32(2) };
	__be32 fw_27_2[] = { cpu_to_be32(27), cpu_to_be32(2), 0 };
	__be32 fw_27_2_1[] = { cpu_to_be32(27), cpu_to_be32(2), cpu_to_be32(1) };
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

	/* Internal 27.2 with clocks + ready=1 -> v27 (known, point-release, or absent UUID). */
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_V_27_0);
	fx->uuid.length = sizeof(APPLE_T8132_DCP_26B131_UUID);
	fx->uuid.value = (void *)APPLE_T8132_DCP_26B131_UUID;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_V_27_0);
	fx->uuid.length = sizeof(other_uuid);
	fx->uuid.value = (void *)other_uuid;
	fx->fw_ver.value = fw_27_2_1;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_V_27_0);
	fx->uuid.name = "apple,unrelated";
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_V_27_0);
	fx->uuid.name = "apple,firmware-uuid";
	fx->fw_ver.value = fw_27_2;
	fx->uuid.length = sizeof(APPLE_T8132_DCP_26B123_UUID);
	fx->uuid.value = (void *)APPLE_T8132_DCP_26B123_UUID;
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
	/* External DCP: 27.2-compat selects v27 backend regardless of UUID. */
	fx->fw_ver.value = fw_27_2;
	fx->fw_compat.value = fw_27_2;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_V_27_0);
	fx->uuid.length = sizeof(APPLE_T8132_DCP_26B131_UUID);
	fx->uuid.value = (void *)APPLE_T8132_DCP_26B131_UUID;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_V_27_0);
	fx->uuid.length = sizeof(other_uuid);
	fx->uuid.value = (void *)other_uuid;
	fx->fw_ver.value = fw_27_2_1;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_V_27_0);
	fx->uuid.name = "apple,unrelated";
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

	of_node_init(&child);
	of_node_init(&routes);
	of_node_init(&parent);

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

#if IS_ENABLED(CONFIG_APPLE_SOC_SLEEP)
struct dcp_test_v27_wake_ctx {
	struct apple_dcp dcp;
	struct dcp_v27_sleep sleep;
	int a500_ret;
	int round_ret;
	int again_ret;
	int a489_ret;
	int a484_ret;
	int a115_ret;
	unsigned int a500_calls;
	unsigned int round_calls;
	unsigned int idle_cycle_calls;
	enum dcp_v27_ext_wake_mode last_round_mode;
	unsigned int a489_calls;
	unsigned int a484_calls;
	unsigned int a115_calls;
};

static unsigned long dcp_test_v27_ext_round_stub(struct apple_dcp *dcp,
						 enum dcp_v27_ext_wake_mode mode, int *err_out)
{
	struct dcp_test_v27_wake_ctx *ctx =
		container_of(dcp, struct dcp_test_v27_wake_ctx, dcp);

	ctx->round_calls++;
	ctx->last_round_mode = mode;
	if (err_out)
		*err_out = ctx->round_ret;
	return 0;
}

static int dcp_test_v27_ext_idle_cycle_stub(struct apple_dcp *dcp)
{
	struct dcp_test_v27_wake_ctx *ctx =
		container_of(dcp, struct dcp_test_v27_wake_ctx, dcp);

	ctx->idle_cycle_calls++;
	return ctx->round_ret;
}

static int dcp_test_iomfb_sleep_rpc_stub(struct apple_dcp *dcp, bool a500, bool on)
{
	struct dcp_test_v27_wake_ctx *ctx =
		container_of(dcp, struct dcp_test_v27_wake_ctx, dcp);

	if (a500)
		return ctx->a500_calls++ ? ctx->again_ret : ctx->a500_ret;
	ctx->a484_calls++;
	return ctx->a484_ret;
}

static int dcp_test_iomfb_sleep_call_stub(struct apple_dcp *dcp, const char *tag,
					  const void *in, u32 in_len, u32 out_len)
{
	struct dcp_test_v27_wake_ctx *ctx =
		container_of(dcp, struct dcp_test_v27_wake_ctx, dcp);

	ctx->a489_calls++;
	return ctx->a489_ret;
}

static int dcp_test_iomfb_sleep_a115_stub(struct apple_dcp *dcp, bool awake)
{
	struct dcp_test_v27_wake_ctx *ctx =
		container_of(dcp, struct dcp_test_v27_wake_ctx, dcp);

	ctx->a115_calls++;
	return ctx->a115_ret;
}

static bool dcp_test_v27_rtkit_live_stub(struct apple_dcp *dcp)
{
	return true;
}

static int dcp_test_v27_sessions_checked_stub(struct apple_dcp *dcp, bool open)
{
	return 0;
}

static unsigned int dcp_test_v27_sleep_register_calls;

static int dcp_test_v27_sleep_register_stub(struct apple_dcp *dcp,
					    struct dcp_v27_sleep *s)
{
	dcp_test_v27_sleep_register_calls++;
	return 0;
}

static void dcp_test_clear_of_node(void *data)
{
	struct device *dev = data;

	dev->of_node = NULL;
}

static void dcp_test_reset_wake_ctx(struct dcp_test_v27_wake_ctx *ctx)
{
	ctx->a500_ret = 0;
	ctx->round_ret = 0;
	ctx->again_ret = 0;
	ctx->a489_ret = 0;
	ctx->a484_ret = 0;
	ctx->a115_ret = 0;
	ctx->a500_calls = 0;
	ctx->round_calls = 0;
	ctx->idle_cycle_calls = 0;
	ctx->last_round_mode = DCP_V27_EXT_WAKE_SYSTEM;
	ctx->a489_calls = 0;
	ctx->a484_calls = 0;
	ctx->a115_calls = 0;
	ctx->sleep.cycle_failed = false;
	ctx->sleep.closed = 0;
}
#endif

/*
 * Strict idle wake must bail early if the initial A500 RPC fails, propagate
 * A489/A115 transport errors without issuing a trailing A500 round, and not
 * swallow A484 -EREMOTEIO replies.
 */
static void dcp_v27_ext_wake_transport_errors(struct kunit *test)
{
#if IS_ENABLED(CONFIG_APPLE_SOC_SLEEP)
	struct device dev = { .init_name = "dcp-v27-wake-test" };
	struct dcp_test_v27_wake_ctx *ctx;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);

	ctx->dcp.dev = &dev;
	ctx->sleep.dcp = &ctx->dcp;
	kunit_activate_static_stub(test, dcp_v27_ext_round, dcp_test_v27_ext_round_stub);
	kunit_activate_static_stub(test, iomfb_v27_sleep_rpc, dcp_test_iomfb_sleep_rpc_stub);
	kunit_activate_static_stub(test, iomfb_v27_sleep_call, dcp_test_iomfb_sleep_call_stub);
	kunit_activate_static_stub(test, iomfb_v27_sleep_a115, dcp_test_iomfb_sleep_a115_stub);
	kunit_activate_static_stub(test, dcp_v27_rtkit_live, dcp_test_v27_rtkit_live_stub);

	/* Full success runs one A500 + round with v27_ext_a500_again frozen false. */
	dcp_test_reset_wake_ctx(ctx);
	KUNIT_EXPECT_EQ(test, dcp_v27_ext_wake_calls(&ctx->sleep, DCP_V27_EXT_WAKE_IDLE), 0);
	KUNIT_EXPECT_EQ(test, ctx->a500_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->round_calls, 1U);
	KUNIT_EXPECT_EQ(test, (int)ctx->last_round_mode, (int)DCP_V27_EXT_WAKE_IDLE);
	KUNIT_EXPECT_EQ(test, ctx->a489_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->a484_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->a115_calls, 1U);

	/* Early bail if the opening A500 RPC fails. */
	dcp_test_reset_wake_ctx(ctx);
	ctx->a500_ret = -ETIMEDOUT;
	KUNIT_EXPECT_EQ(test, dcp_v27_ext_wake_calls(&ctx->sleep, DCP_V27_EXT_WAKE_IDLE),
			-ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, ctx->a500_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->round_calls, 0U);
	KUNIT_EXPECT_EQ(test, ctx->a489_calls, 0U);
	KUNIT_EXPECT_EQ(test, ctx->a484_calls, 0U);
	KUNIT_EXPECT_EQ(test, ctx->a115_calls, 0U);

	/* Early bail if the opening mid-wake round/cycle fails. */
	dcp_test_reset_wake_ctx(ctx);
	ctx->round_ret = -EIO;
	KUNIT_EXPECT_EQ(test, dcp_v27_ext_wake_calls(&ctx->sleep, DCP_V27_EXT_WAKE_IDLE), -EIO);
	KUNIT_EXPECT_EQ(test, ctx->a500_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->round_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->a489_calls, 0U);
	KUNIT_EXPECT_EQ(test, ctx->a484_calls, 0U);
	KUNIT_EXPECT_EQ(test, ctx->a115_calls, 0U);

	/* A489 failure propagates cleanly. */
	dcp_test_reset_wake_ctx(ctx);
	ctx->a489_ret = -EIO;
	KUNIT_EXPECT_EQ(test, dcp_v27_ext_wake_calls(&ctx->sleep, DCP_V27_EXT_WAKE_IDLE), -EIO);
	KUNIT_EXPECT_EQ(test, ctx->a500_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->a489_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->a484_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->a115_calls, 1U);

	/* A115 failure propagates cleanly. */
	dcp_test_reset_wake_ctx(ctx);
	ctx->a115_ret = -ETIMEDOUT;
	KUNIT_EXPECT_EQ(test, dcp_v27_ext_wake_calls(&ctx->sleep, DCP_V27_EXT_WAKE_IDLE),
			-ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, ctx->a500_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->a489_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->a484_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->a115_calls, 1U);

	/* Strict idle wake does not ignore -EREMOTEIO from A484. */
	dcp_test_reset_wake_ctx(ctx);
	ctx->a484_ret = -EREMOTEIO;
	KUNIT_EXPECT_EQ(test, dcp_v27_ext_wake_calls(&ctx->sleep, DCP_V27_EXT_WAKE_IDLE),
			-EREMOTEIO);
	KUNIT_EXPECT_EQ(test, ctx->a500_calls, 1U);

	/* Runtime idle wake dispatches the mid-wake RTKit cycle; rollback does not. */
	kunit_deactivate_static_stub(test, dcp_v27_ext_round);
	kunit_activate_static_stub(test, dcp_v27_ext_idle_cycle,
				   dcp_test_v27_ext_idle_cycle_stub);
	kunit_activate_static_stub(test, dcp_v27_sessions_checked,
				   dcp_test_v27_sessions_checked_stub);
	ctx->dcp.sleep_v27 = &ctx->sleep;
	dcp_test_reset_wake_ctx(ctx);
	{
		int round_err = 0;

		KUNIT_EXPECT_EQ(test,
				dcp_v27_ext_round(&ctx->dcp, DCP_V27_EXT_WAKE_IDLE, &round_err),
				0UL);
		KUNIT_EXPECT_EQ(test, round_err, 0);
		KUNIT_EXPECT_EQ(test, ctx->idle_cycle_calls, 1U);

		ctx->round_ret = -ETIMEDOUT;
		KUNIT_EXPECT_EQ(test,
				dcp_v27_ext_round(&ctx->dcp, DCP_V27_EXT_WAKE_IDLE, &round_err),
				0UL);
		KUNIT_EXPECT_EQ(test, round_err, -ETIMEDOUT);
		KUNIT_EXPECT_EQ(test, ctx->idle_cycle_calls, 2U);

		round_err = 0;
		KUNIT_EXPECT_EQ(test,
				dcp_v27_ext_round(&ctx->dcp, DCP_V27_EXT_WAKE_ROLLBACK,
						  &round_err),
				0UL);
		KUNIT_EXPECT_EQ(test, round_err, 0);
		KUNIT_EXPECT_EQ(test, ctx->idle_cycle_calls, 2U);
	}
#else
	kunit_skip(test, "CONFIG_APPLE_SOC_SLEEP disabled");
#endif
}

/*
 * A failed idle wake whose domains and DARTs are already powered off must not
 * permanently veto subsequent system suspend attempts, and resume across both
 * s2r_ext and v27 sleep paths must keep the failed DCP dark without powering it
 * back on.
 */
static void dcp_ext_idle_failed_suspend(struct kunit *test)
{
	struct device dev = { .init_name = "dcp-ext-idle-suspend-test" };
	struct apple_dcp *dcp = kunit_kzalloc(test, sizeof(*dcp), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, dcp);
	dcp->dev = &dev;
	mutex_init(&dcp->ext_idle_lock);
	INIT_DELAYED_WORK(&dcp->ext_idle_wq, dcp_ext_idle_off_work);
	dcp->ext_idle_initialized = true;
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, dcp_test_ext_idle_cleanup, dcp),
			0);

	dcp->ext_idle_state = DCP_EXT_IDLE_FAILED;
	dcp->ext_idle_domains_off = true;
	dcp->ext_idle_power = DCP_EXT_POWER_OFF;
	dcp->ext_idle_err = -ETIMEDOUT;
	KUNIT_EXPECT_EQ(test, dcp_ext_idle_suspend(dcp), 0);

	/* s2r_ext suspend/resume keeps the failed DCP dark with domains off. */
	dcp->hw = apple_dcp_hw_t8142_dcpext;
	dcp->rtk = (void *)1;
	dcp->crashed = true;
	dcp->s2r_fw_down = true;
	dcp->s2r_domains_up = false;
	KUNIT_EXPECT_EQ(test, dcp_s2r_ext_suspend(dcp), 0);
	KUNIT_EXPECT_TRUE(test, dcp->s2r_stopped);
	KUNIT_EXPECT_TRUE(test, dcp->ext_idle_domains_off);
	KUNIT_EXPECT_EQ(test, dcp_s2r_resume(dcp), 0);
	KUNIT_EXPECT_FALSE(test, dcp->s2r_stopped);
	KUNIT_EXPECT_EQ(test, (int)dcp->ext_idle_state, (int)DCP_EXT_IDLE_FAILED);
	KUNIT_EXPECT_TRUE(test, dcp->ext_idle_domains_off);
	KUNIT_EXPECT_EQ(test, (int)dcp->ext_idle_power, (int)DCP_EXT_POWER_OFF);
	KUNIT_EXPECT_TRUE(test, dcp->crashed);
	KUNIT_EXPECT_TRUE(test, dcp->s2r_fw_down);
	KUNIT_EXPECT_EQ(test, dcp_s2r_restart(dcp, true), 0);
	KUNIT_EXPECT_EQ(test, dcp_s2r_restart(dcp, false), 0);
	KUNIT_EXPECT_TRUE(test, dcp->ext_idle_domains_off);
	KUNIT_EXPECT_TRUE(test, dcp->crashed);
	KUNIT_EXPECT_TRUE(test, dcp->s2r_fw_down);

	dcp->ext_idle_state = DCP_EXT_IDLE_ON;
	dcp->ext_idle_err = -EIO;
	KUNIT_EXPECT_EQ(test, dcp_ext_idle_suspend(dcp), -EIO);

	/*
	 * Positive off confirmation is required: DCP_EXT_POWER_ON with
	 * ext_idle_domains_off set is not dark, and DCP_EXT_POWER_UNCERTAIN
	 * propagates the saved error across both s2r_ext and v27.
	 */
	dcp->ext_idle_state = DCP_EXT_IDLE_FAILED;
	dcp->ext_idle_domains_off = true;
	dcp->ext_idle_power = DCP_EXT_POWER_ON;
	dcp->ext_idle_err = -EIO;
	KUNIT_EXPECT_FALSE(test, dcp_ext_idle_failed_dark(dcp));
	KUNIT_EXPECT_EQ(test, dcp_ext_idle_suspend(dcp), -EIO);
	KUNIT_EXPECT_EQ(test, dcp_s2r_ext_suspend(dcp), -EIO);

	dcp->ext_idle_state = DCP_EXT_IDLE_FAILED;
	dcp->ext_idle_domains_off = true;
	dcp->ext_idle_power = DCP_EXT_POWER_UNCERTAIN;
	dcp->ext_idle_err = -ETIMEDOUT;
	KUNIT_EXPECT_FALSE(test, dcp_ext_idle_failed_dark(dcp));
	KUNIT_EXPECT_EQ(test, dcp_ext_idle_suspend(dcp), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, dcp_s2r_ext_suspend(dcp), -ETIMEDOUT);

#if IS_ENABLED(CONFIG_APPLE_SOC_SLEEP)
	{
		static const char compat[] = "apple,t6050-dcpext";
		struct property props[] = {
			{ .name = "compatible", .length = sizeof(compat),
			  .value = (void *)compat },
		};
		struct device_node node = {
			.name = "dcpext",
			.full_name = "dcpext",
			.properties = props,
		};
		struct device *v27_dev = kunit_device_register(test, "dcp-v27-idle-suspend-test");
		struct apple_dcp *v27_dcp = kunit_kzalloc(test, sizeof(*v27_dcp), GFP_KERNEL);

		KUNIT_ASSERT_NOT_ERR_OR_NULL(test, v27_dev);
		KUNIT_ASSERT_NOT_NULL(test, v27_dcp);
		v27_dev->of_node = &node;
		KUNIT_ASSERT_EQ(test,
				kunit_add_action_or_reset(test, dcp_test_clear_of_node, v27_dev),
				0);

		v27_dcp->dev = v27_dev;
		v27_dcp->hw.external_processor = true;
		mutex_init(&v27_dcp->ext_idle_lock);
		INIT_DELAYED_WORK(&v27_dcp->ext_idle_wq, dcp_ext_idle_off_work);
		v27_dcp->ext_idle_initialized = true;
		KUNIT_ASSERT_EQ(test,
				kunit_add_action_or_reset(test, dcp_test_ext_idle_cleanup,
							  v27_dcp),
				0);
		v27_dcp->ext_idle_state = DCP_EXT_IDLE_FAILED;
		v27_dcp->ext_idle_domains_off = true;
		v27_dcp->ext_idle_power = DCP_EXT_POWER_OFF;
		v27_dcp->ext_idle_err = -ETIMEDOUT;
		v27_dcp->crashed = true;
		v27_dcp->s2r_fw_down = true;

		dcp_test_v27_sleep_register_calls = 0;
		kunit_activate_static_stub(test, dcp_v27_sleep_register,
					   dcp_test_v27_sleep_register_stub);

		/* Committed v27 deep sleep skips refuse/RPCs and resumes dark. */
		KUNIT_EXPECT_EQ(test, dcp_v27_sleep_suspend(v27_dcp), 0);
		KUNIT_EXPECT_EQ(test, dcp_test_v27_sleep_register_calls, 1U);
		KUNIT_ASSERT_NOT_NULL(test, v27_dcp->sleep_v27);
		KUNIT_EXPECT_TRUE(test, dcp_v27_sleep_active(v27_dcp));
		KUNIT_EXPECT_EQ(test, (int)v27_dcp->sleep_v27->phase, (int)V27_PREPARED);
		KUNIT_EXPECT_TRUE(test, v27_dcp->sleep_v27->ext_failed_dark);
		KUNIT_EXPECT_EQ(test, dcp_v27_late_arm(v27_dcp->sleep_v27), 0);
		KUNIT_EXPECT_EQ(test, (int)v27_dcp->sleep_v27->phase, (int)V27_ARMED);
		KUNIT_EXPECT_EQ(test, dcp_v27_late_check(v27_dcp->sleep_v27, true), 0);
		KUNIT_EXPECT_EQ(test, dcp_v27_late_stop(v27_dcp->sleep_v27), 0);
		KUNIT_EXPECT_EQ(test, (int)v27_dcp->sleep_v27->phase, (int)V27_STOPPED);
		KUNIT_EXPECT_EQ(test, dcp_v27_late_disarm(v27_dcp->sleep_v27, true), 0);
		KUNIT_EXPECT_EQ(test, dcp_v27_sleep_resume(v27_dcp), 0);
		KUNIT_EXPECT_FALSE(test, dcp_v27_sleep_active(v27_dcp));
		KUNIT_EXPECT_EQ(test, (int)v27_dcp->sleep_v27->phase, (int)V27_LIVE);
		KUNIT_EXPECT_FALSE(test, v27_dcp->sleep_v27->ext_failed_dark);
		KUNIT_EXPECT_EQ(test, (int)v27_dcp->ext_idle_state, (int)DCP_EXT_IDLE_FAILED);
		KUNIT_EXPECT_TRUE(test, v27_dcp->ext_idle_domains_off);
		KUNIT_EXPECT_EQ(test, (int)v27_dcp->ext_idle_power, (int)DCP_EXT_POWER_OFF);
		KUNIT_EXPECT_TRUE(test, v27_dcp->crashed);
		KUNIT_EXPECT_TRUE(test, v27_dcp->s2r_fw_down);

		/* Refused v27 deep sleep before stop also resumes cleanly dark. */
		KUNIT_EXPECT_EQ(test, dcp_v27_sleep_suspend(v27_dcp), 0);
		KUNIT_EXPECT_EQ(test, dcp_v27_late_arm(v27_dcp->sleep_v27), 0);
		KUNIT_EXPECT_EQ(test, dcp_v27_late_disarm(v27_dcp->sleep_v27, false), 0);
		KUNIT_EXPECT_EQ(test, (int)v27_dcp->sleep_v27->phase, (int)V27_PREPARED);
		KUNIT_EXPECT_EQ(test, dcp_v27_sleep_resume(v27_dcp), 0);
		KUNIT_EXPECT_FALSE(test, dcp_v27_sleep_active(v27_dcp));
		KUNIT_EXPECT_TRUE(test, v27_dcp->ext_idle_domains_off);
		KUNIT_EXPECT_TRUE(test, v27_dcp->crashed);

		v27_dcp->ext_idle_state = DCP_EXT_IDLE_FAILED;
		v27_dcp->ext_idle_domains_off = true;
		v27_dcp->ext_idle_power = DCP_EXT_POWER_UNCERTAIN;
		v27_dcp->ext_idle_err = -ETIMEDOUT;
		KUNIT_EXPECT_FALSE(test, dcp_ext_idle_failed_dark(v27_dcp));
		KUNIT_EXPECT_EQ(test, dcp_ext_idle_suspend(v27_dcp), -ETIMEDOUT);
		KUNIT_EXPECT_EQ(test, dcp_v27_sleep_suspend(v27_dcp), -ETIMEDOUT);
		KUNIT_EXPECT_FALSE(test, dcp_v27_sleep_active(v27_dcp));

		/*
		 * Clean V27 idle-off external DCP stays dark across committed and
		 * refused deep sleeps without waking firmware, and preserves its
		 * closed-session bitmap for a future runtime hotplug wake.
		 */
		v27_dcp->ext_idle_state = DCP_EXT_IDLE_OFF;
		v27_dcp->ext_idle_v27 = true;
		v27_dcp->ext_idle_domains_off = true;
		v27_dcp->ext_idle_power = DCP_EXT_POWER_OFF;
		v27_dcp->ext_idle_err = 0;
		v27_dcp->crashed = false;
		v27_dcp->s2r_fw_down = true;
		v27_dcp->sleep_v27->closed = GENMASK(ARRAY_SIZE(v27_sleep_endpoints) - 1, 0);

		KUNIT_EXPECT_TRUE(test, dcp_v27_ext_idle_dark(v27_dcp));
		KUNIT_EXPECT_EQ(test, dcp_v27_sleep_suspend(v27_dcp), 0);
		KUNIT_EXPECT_TRUE(test, dcp_v27_sleep_active(v27_dcp));
		KUNIT_EXPECT_TRUE(test, v27_dcp->sleep_v27->ext_idle_dark);
		KUNIT_EXPECT_FALSE(test, v27_dcp->sleep_v27->ext_failed_dark);
		KUNIT_EXPECT_EQ(test, v27_dcp->sleep_v27->closed,
				GENMASK(ARRAY_SIZE(v27_sleep_endpoints) - 1, 0));
		KUNIT_EXPECT_EQ(test, dcp_v27_late_arm(v27_dcp->sleep_v27), 0);
		KUNIT_EXPECT_EQ(test, dcp_v27_late_check(v27_dcp->sleep_v27, true), 0);
		KUNIT_EXPECT_EQ(test, dcp_v27_late_stop(v27_dcp->sleep_v27), 0);
		KUNIT_EXPECT_EQ(test, dcp_v27_late_disarm(v27_dcp->sleep_v27, true), 0);
		KUNIT_EXPECT_EQ(test, dcp_v27_sleep_resume(v27_dcp), 0);
		KUNIT_EXPECT_FALSE(test, dcp_v27_sleep_active(v27_dcp));
		KUNIT_EXPECT_FALSE(test, v27_dcp->sleep_v27->ext_idle_dark);
		KUNIT_EXPECT_EQ(test, (int)v27_dcp->ext_idle_state, (int)DCP_EXT_IDLE_OFF);
		KUNIT_EXPECT_TRUE(test, v27_dcp->ext_idle_v27);
		KUNIT_EXPECT_TRUE(test, v27_dcp->ext_idle_domains_off);
		KUNIT_EXPECT_EQ(test, (int)v27_dcp->ext_idle_power, (int)DCP_EXT_POWER_OFF);
		KUNIT_EXPECT_TRUE(test, v27_dcp->s2r_fw_down);
		KUNIT_EXPECT_EQ(test, v27_dcp->sleep_v27->closed,
				GENMASK(ARRAY_SIZE(v27_sleep_endpoints) - 1, 0));

		/* Refused sleep before stop also resumes cleanly in idle-off state. */
		KUNIT_EXPECT_EQ(test, dcp_v27_sleep_suspend(v27_dcp), 0);
		KUNIT_EXPECT_EQ(test, dcp_v27_late_arm(v27_dcp->sleep_v27), 0);
		KUNIT_EXPECT_EQ(test, dcp_v27_late_disarm(v27_dcp->sleep_v27, false), 0);
		KUNIT_EXPECT_EQ(test, dcp_v27_sleep_resume(v27_dcp), 0);
		KUNIT_EXPECT_EQ(test, (int)v27_dcp->ext_idle_state, (int)DCP_EXT_IDLE_OFF);
		KUNIT_EXPECT_EQ(test, v27_dcp->sleep_v27->closed,
				GENMASK(ARRAY_SIZE(v27_sleep_endpoints) - 1, 0));
	}
#endif
}

struct dcp_test_legacy_wake_ctx {
	struct apple_dcp dcp;
	struct device dev;
	struct device dcp_dart;
	struct device disp_dart;
	int gapf_ret;
	int domains_on_ret;
	int power_dark_ret;
	int streams_ret;
	unsigned int gapf_calls;
	unsigned int domains_on_calls;
	unsigned int power_dark_calls;
	unsigned int streams_calls;
	u32 fail_poll_offset;
	u32 poll_offsets[4];
	unsigned int poll_calls;
};

static struct dcp_test_legacy_wake_ctx *dcp_test_legacy_wake_cur;

static void dcp_test_legacy_find_darts(struct apple_dcp *dcp)
{
}

static void dcp_test_legacy_put_darts(struct apple_dcp *dcp)
{
}

static int dcp_test_legacy_gapf_ready(struct device *dev)
{
	struct dcp_test_legacy_wake_ctx *ctx = dcp_test_legacy_wake_cur;

	ctx->gapf_calls++;
	return ctx->gapf_ret;
}

static int dcp_test_legacy_ext_domains_on(struct apple_dcp *dcp)
{
	struct dcp_test_legacy_wake_ctx *ctx = dcp_test_legacy_wake_cur;

	ctx->domains_on_calls++;
	if (!ctx->domains_on_ret) {
		dcp->s2r_domains_up = true;
		dcp->ext_idle_power = DCP_EXT_POWER_ON;
		dcp->ext_idle_domains_off = false;
	} else if (ctx->domains_on_ret != -ENODEV) {
		dcp->ext_idle_power = DCP_EXT_POWER_UNCERTAIN;
		dcp->ext_idle_domains_off = true;
	}
	return ctx->domains_on_ret;
}

static int dcp_test_legacy_poll_domain_off(struct apple_dcp *dcp, void __iomem *ps, u32 offset,
					   bool ext_bits, bool member, u32 *val)
{
	struct dcp_test_legacy_wake_ctx *ctx = dcp_test_legacy_wake_cur;

	if (ctx->poll_calls < ARRAY_SIZE(ctx->poll_offsets))
		ctx->poll_offsets[ctx->poll_calls] = offset;
	ctx->poll_calls++;
	if (offset == ctx->fail_poll_offset) {
		*val = 0xf0;
		return -ETIMEDOUT;
	}
	*val = ext_bits && !member ? BIT(8) : 0;
	return 0;
}

static int dcp_test_legacy_power_dark(struct device *dev, bool dark)
{
	struct dcp_test_legacy_wake_ctx *ctx = dcp_test_legacy_wake_cur;

	ctx->power_dark_calls++;
	return ctx->power_dark_ret;
}

static int dcp_test_legacy_display_streams(struct device *dev, u32 streams, bool on, bool flush)
{
	struct dcp_test_legacy_wake_ctx *ctx = dcp_test_legacy_wake_cur;

	ctx->streams_calls++;
	return ctx->streams_ret;
}

static void dcp_test_legacy_wake_init(struct kunit *test,
				      struct dcp_test_legacy_wake_ctx *ctx,
				      void __iomem *coproc_reg)
{
	memset(ctx, 0, sizeof(*ctx));
	ctx->dev.init_name = "dcp-legacy-wake-test";
	ctx->dcp_dart.init_name = "dcp-legacy-dcp-dart";
	ctx->disp_dart.init_name = "dcp-legacy-disp-dart";
	ctx->dcp.dev = &ctx->dev;
	ctx->dcp.hw = apple_dcp_hw_t8142_dcpext;
	ctx->dcp.rtk = (void *)1;
	ctx->dcp.coproc_reg = coproc_reg;
	ctx->dcp.s2r_dcp_dart = &ctx->dcp_dart;
	ctx->dcp.s2r_disp_dart = &ctx->disp_dart;
	ctx->dcp.s2r_fw_down = true;
	ctx->dcp.s2r_domains_up = false;
	mutex_init(&ctx->dcp.ext_idle_lock);
	INIT_DELAYED_WORK(&ctx->dcp.ext_idle_wq, dcp_ext_idle_off_work);
	ctx->dcp.ext_idle_initialized = true;
	ctx->dcp.ext_idle_state = DCP_EXT_IDLE_OFF;
	ctx->dcp.ext_idle_power = DCP_EXT_POWER_OFF;
	ctx->dcp.ext_idle_domains_off = true;
}

/*
 * Legacy s2r_ext idle-wake failures must never report a timed-out domain
 * power-on or a DART restore failure after domain power-on as confirmed off.
 */
static void dcp_ext_idle_legacy_wake_failures(struct kunit *test)
{
	struct dcp_test_legacy_wake_ctx *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	void __iomem *coproc_reg = (void __iomem *)kunit_kzalloc(test, 0x100, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	KUNIT_ASSERT_NOT_NULL(test, coproc_reg);
	dcp_test_legacy_wake_cur = ctx;

	kunit_activate_static_stub(test, dcp_s2r_find_darts, dcp_test_legacy_find_darts);
	kunit_activate_static_stub(test, dcp_s2r_put_darts, dcp_test_legacy_put_darts);
	kunit_activate_static_stub(test, dcp_s2r_dart_gapf_ready, dcp_test_legacy_gapf_ready);
	kunit_activate_static_stub(test, dcp_s2r_ext_domains_on, dcp_test_legacy_ext_domains_on);
	kunit_activate_static_stub(test, dcp_s2r_dart_power_dark, dcp_test_legacy_power_dark);
	kunit_activate_static_stub(test, dcp_s2r_dart_display_streams,
				   dcp_test_legacy_display_streams);

	/* 1. Legacy power-on timeout marks power uncertain and blocks dark suspend. */
	dcp_test_legacy_wake_init(test, ctx, coproc_reg);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, dcp_test_ext_idle_cleanup, &ctx->dcp),
			0);
	ctx->domains_on_ret = -ETIMEDOUT;
	scoped_guard(mutex, &ctx->dcp.ext_idle_lock)
		KUNIT_EXPECT_EQ(test, dcp_ext_idle_wake_locked(&ctx->dcp), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, ctx->domains_on_calls, 1U);
	KUNIT_EXPECT_EQ(test, (int)ctx->dcp.ext_idle_state, (int)DCP_EXT_IDLE_FAILED);
	KUNIT_EXPECT_EQ(test, (int)ctx->dcp.ext_idle_power, (int)DCP_EXT_POWER_UNCERTAIN);
	KUNIT_EXPECT_TRUE(test, ctx->dcp.ext_idle_domains_off);
	KUNIT_EXPECT_FALSE(test, dcp_ext_idle_failed_dark(&ctx->dcp));
	KUNIT_EXPECT_EQ(test, dcp_ext_idle_suspend(&ctx->dcp), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, dcp_s2r_ext_suspend(&ctx->dcp), -ETIMEDOUT);

	/* 2. DART power-dark restore failure after domain power-on leaves power ON. */
	dcp_test_legacy_wake_init(test, ctx, coproc_reg);
	ctx->power_dark_ret = -EIO;
	ctx->streams_ret = -EIO;
	scoped_guard(mutex, &ctx->dcp.ext_idle_lock)
		KUNIT_EXPECT_EQ(test, dcp_ext_idle_wake_locked(&ctx->dcp), -EIO);
	KUNIT_EXPECT_EQ(test, ctx->domains_on_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->power_dark_calls, 1U);
	KUNIT_EXPECT_EQ(test, (int)ctx->dcp.ext_idle_state, (int)DCP_EXT_IDLE_FAILED);
	KUNIT_EXPECT_EQ(test, (int)ctx->dcp.ext_idle_power, (int)DCP_EXT_POWER_ON);
	KUNIT_EXPECT_FALSE(test, ctx->dcp.ext_idle_domains_off);
	KUNIT_EXPECT_TRUE(test, ctx->dcp.s2r_domains_up);
	KUNIT_EXPECT_FALSE(test, dcp_ext_idle_failed_dark(&ctx->dcp));
	KUNIT_EXPECT_EQ(test, dcp_ext_idle_suspend(&ctx->dcp), 0);
	/* Suspend must take the active s2r_fw_down DART-stop path, not failed-dark. */
	KUNIT_EXPECT_EQ(test, dcp_s2r_ext_suspend(&ctx->dcp), -EIO);
	KUNIT_EXPECT_EQ(test, ctx->streams_calls, 1U);

	/* 3. DART stream restore failure after domain power-on also leaves power ON. */
	dcp_test_legacy_wake_init(test, ctx, coproc_reg);
	ctx->streams_ret = -EIO;
	scoped_guard(mutex, &ctx->dcp.ext_idle_lock)
		KUNIT_EXPECT_EQ(test, dcp_ext_idle_wake_locked(&ctx->dcp), -EIO);
	KUNIT_EXPECT_EQ(test, ctx->domains_on_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->power_dark_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->streams_calls, 1U);
	KUNIT_EXPECT_EQ(test, (int)ctx->dcp.ext_idle_state, (int)DCP_EXT_IDLE_FAILED);
	KUNIT_EXPECT_EQ(test, (int)ctx->dcp.ext_idle_power, (int)DCP_EXT_POWER_ON);
	KUNIT_EXPECT_FALSE(test, ctx->dcp.ext_idle_domains_off);
	KUNIT_EXPECT_FALSE(test, dcp_ext_idle_failed_dark(&ctx->dcp));
	KUNIT_EXPECT_EQ(test, dcp_ext_idle_suspend(&ctx->dcp), 0);
	KUNIT_EXPECT_EQ(test, dcp_s2r_ext_suspend(&ctx->dcp), -EIO);
	KUNIT_EXPECT_EQ(test, ctx->streams_calls, 2U);

	/* 4. GAPF preflight failure skips domain power-on and preserves confirmed OFF. */
	dcp_test_legacy_wake_init(test, ctx, coproc_reg);
	ctx->gapf_ret = -EIO;
	scoped_guard(mutex, &ctx->dcp.ext_idle_lock)
		KUNIT_EXPECT_EQ(test, dcp_ext_idle_wake_locked(&ctx->dcp), -EIO);
	KUNIT_EXPECT_EQ(test, ctx->gapf_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->domains_on_calls, 0U);
	KUNIT_EXPECT_EQ(test, (int)ctx->dcp.ext_idle_state, (int)DCP_EXT_IDLE_FAILED);
	KUNIT_EXPECT_EQ(test, (int)ctx->dcp.ext_idle_power, (int)DCP_EXT_POWER_OFF);
	KUNIT_EXPECT_TRUE(test, ctx->dcp.ext_idle_domains_off);
	KUNIT_EXPECT_TRUE(test, dcp_ext_idle_failed_dark(&ctx->dcp));
	KUNIT_EXPECT_EQ(test, dcp_ext_idle_suspend(&ctx->dcp), 0);

	/* 5. GAPF preflight failure also preserves prior UNCERTAIN power state. */
	dcp_test_legacy_wake_init(test, ctx, coproc_reg);
	ctx->dcp.ext_idle_power = DCP_EXT_POWER_UNCERTAIN;
	ctx->gapf_ret = -EIO;
	scoped_guard(mutex, &ctx->dcp.ext_idle_lock)
		KUNIT_EXPECT_EQ(test, dcp_ext_idle_wake_locked(&ctx->dcp), -EIO);
	KUNIT_EXPECT_EQ(test, ctx->gapf_calls, 1U);
	KUNIT_EXPECT_EQ(test, ctx->domains_on_calls, 0U);
	KUNIT_EXPECT_EQ(test, (int)ctx->dcp.ext_idle_power, (int)DCP_EXT_POWER_UNCERTAIN);
	KUNIT_EXPECT_FALSE(test, dcp_ext_idle_failed_dark(&ctx->dcp));
	KUNIT_EXPECT_EQ(test, dcp_ext_idle_suspend(&ctx->dcp), -EIO);
}

/*
 * Legacy domain power-off (both layout and fixed-offset paths) must confirm
 * off across CPU, FE, and SYS (when present) before recording DCP_EXT_POWER_OFF,
 * and retain DCP_EXT_POWER_UNCERTAIN when any required domain check fails.
 */
static void dcp_ext_idle_legacy_domains_off(struct kunit *test)
{
	struct dcp_test_legacy_wake_ctx *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	u32 *ps = kunit_kcalloc(test, 0x500 / sizeof(u32), sizeof(u32), GFP_KERNEL);
	u32 *pmc = kunit_kzalloc(test, sizeof(*pmc), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	KUNIT_ASSERT_NOT_NULL(test, ps);
	KUNIT_ASSERT_NOT_NULL(test, pmc);
	dcp_test_legacy_wake_cur = ctx;

	kunit_activate_static_stub(test, dcp_s2r_dart_power_dark, dcp_test_legacy_power_dark);
	kunit_activate_static_stub(test, dcp_s2r_poll_domain_off, dcp_test_legacy_poll_domain_off);

	/* 1. Layout path with SYS (T8142 dcpext): all three must confirm off. */
	dcp_test_legacy_wake_init(test, ctx, NULL);
	ctx->dcp.s2r_disp_dart = NULL;
	ctx->dcp.ext_idle_power = DCP_EXT_POWER_ON;
	ctx->dcp.ext_idle_domains_off = false;
	KUNIT_EXPECT_EQ(test, dcp_s2r_domains_off_regs(&ctx->dcp, ps, NULL, NULL), 0);
	KUNIT_EXPECT_EQ(test, ctx->poll_calls, 3U);
	KUNIT_EXPECT_EQ(test, ctx->poll_offsets[0], dcp_s2r_t8142_ext[0].disp_cpu);
	KUNIT_EXPECT_EQ(test, ctx->poll_offsets[1], dcp_s2r_t8142_ext[0].disp_fe);
	KUNIT_EXPECT_EQ(test, ctx->poll_offsets[2], dcp_s2r_t8142_ext[0].disp_sys);
	KUNIT_EXPECT_EQ(test, (int)ctx->dcp.ext_idle_power, (int)DCP_EXT_POWER_OFF);

	dcp_test_legacy_wake_init(test, ctx, NULL);
	ctx->dcp.s2r_disp_dart = NULL;
	ctx->dcp.ext_idle_power = DCP_EXT_POWER_ON;
	ctx->fail_poll_offset = dcp_s2r_t8142_ext[0].disp_fe;
	KUNIT_EXPECT_EQ(test, dcp_s2r_domains_off_regs(&ctx->dcp, ps, NULL, NULL), 0);
	KUNIT_EXPECT_EQ(test, (int)ctx->dcp.ext_idle_power, (int)DCP_EXT_POWER_UNCERTAIN);

	dcp_test_legacy_wake_init(test, ctx, NULL);
	ctx->dcp.s2r_disp_dart = NULL;
	ctx->dcp.ext_idle_power = DCP_EXT_POWER_ON;
	ctx->fail_poll_offset = dcp_s2r_t8142_ext[0].disp_sys;
	KUNIT_EXPECT_EQ(test, dcp_s2r_domains_off_regs(&ctx->dcp, ps, NULL, NULL), 0);
	KUNIT_EXPECT_EQ(test, (int)ctx->dcp.ext_idle_power, (int)DCP_EXT_POWER_UNCERTAIN);

	dcp_test_legacy_wake_init(test, ctx, NULL);
	ctx->dcp.s2r_disp_dart = NULL;
	ctx->dcp.ext_idle_power = DCP_EXT_POWER_ON;
	ctx->fail_poll_offset = dcp_s2r_t8142_ext[0].disp_cpu;
	KUNIT_EXPECT_EQ(test, dcp_s2r_domains_off_regs(&ctx->dcp, ps, NULL, NULL), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, (int)ctx->dcp.ext_idle_power, (int)DCP_EXT_POWER_UNCERTAIN);

	/* 2. Layout path without SYS (T8103 dcpext): CPU and FE must confirm off. */
	dcp_test_legacy_wake_init(test, ctx, NULL);
	ctx->dcp.hw = apple_dcp_hw_t8103_dcpext;
	ctx->dcp.s2r_disp_dart = NULL;
	ctx->dcp.ext_idle_power = DCP_EXT_POWER_ON;
	KUNIT_EXPECT_EQ(test, dcp_s2r_domains_off_regs(&ctx->dcp, ps, NULL, NULL), 0);
	KUNIT_EXPECT_EQ(test, ctx->poll_calls, 2U);
	KUNIT_EXPECT_EQ(test, ctx->poll_offsets[0], dcp_s2r_t8103_ext.disp_cpu);
	KUNIT_EXPECT_EQ(test, ctx->poll_offsets[1], dcp_s2r_t8103_ext.disp_fe);
	KUNIT_EXPECT_EQ(test, (int)ctx->dcp.ext_idle_power, (int)DCP_EXT_POWER_OFF);

	dcp_test_legacy_wake_init(test, ctx, NULL);
	ctx->dcp.hw = apple_dcp_hw_t8103_dcpext;
	ctx->dcp.s2r_disp_dart = NULL;
	ctx->dcp.ext_idle_power = DCP_EXT_POWER_ON;
	ctx->fail_poll_offset = dcp_s2r_t8103_ext.disp_fe;
	KUNIT_EXPECT_EQ(test, dcp_s2r_domains_off_regs(&ctx->dcp, ps, NULL, NULL), 0);
	KUNIT_EXPECT_EQ(test, (int)ctx->dcp.ext_idle_power, (int)DCP_EXT_POWER_UNCERTAIN);

	/* 3. Fixed-offset path (T8140 external): CPU, FE, and SYS must all confirm off. */
	dcp_test_legacy_wake_init(test, ctx, NULL);
	ctx->dcp.hw = apple_dcp_hw_t8140_external;
	ctx->dcp.s2r_disp_dart = NULL;
	ctx->dcp.ext_idle_power = DCP_EXT_POWER_ON;
	KUNIT_EXPECT_EQ(test, dcp_s2r_ext_domains_off_regs(&ctx->dcp, ps, pmc), 0);
	KUNIT_EXPECT_EQ(test, ctx->poll_calls, 3U);
	KUNIT_EXPECT_EQ(test, ctx->poll_offsets[0], 0x328U);
	KUNIT_EXPECT_EQ(test, ctx->poll_offsets[1], 0x320U);
	KUNIT_EXPECT_EQ(test, ctx->poll_offsets[2], 0x288U);
	KUNIT_EXPECT_EQ(test, (int)ctx->dcp.ext_idle_power, (int)DCP_EXT_POWER_OFF);

	dcp_test_legacy_wake_init(test, ctx, NULL);
	ctx->dcp.hw = apple_dcp_hw_t8140_external;
	ctx->dcp.s2r_disp_dart = NULL;
	ctx->dcp.ext_idle_power = DCP_EXT_POWER_ON;
	ctx->fail_poll_offset = 0x320;
	KUNIT_EXPECT_EQ(test, dcp_s2r_ext_domains_off_regs(&ctx->dcp, ps, pmc), 0);
	KUNIT_EXPECT_EQ(test, (int)ctx->dcp.ext_idle_power, (int)DCP_EXT_POWER_UNCERTAIN);

	dcp_test_legacy_wake_init(test, ctx, NULL);
	ctx->dcp.hw = apple_dcp_hw_t8140_external;
	ctx->dcp.s2r_disp_dart = NULL;
	ctx->dcp.ext_idle_power = DCP_EXT_POWER_ON;
	ctx->fail_poll_offset = 0x288;
	KUNIT_EXPECT_EQ(test, dcp_s2r_ext_domains_off_regs(&ctx->dcp, ps, pmc), 0);
	KUNIT_EXPECT_EQ(test, (int)ctx->dcp.ext_idle_power, (int)DCP_EXT_POWER_UNCERTAIN);

	dcp_test_legacy_wake_init(test, ctx, NULL);
	ctx->dcp.hw = apple_dcp_hw_t8140_external;
	ctx->dcp.s2r_disp_dart = NULL;
	ctx->dcp.ext_idle_power = DCP_EXT_POWER_ON;
	ctx->fail_poll_offset = 0x328;
	KUNIT_EXPECT_EQ(test, dcp_s2r_ext_domains_off_regs(&ctx->dcp, ps, pmc), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, (int)ctx->dcp.ext_idle_power, (int)DCP_EXT_POWER_UNCERTAIN);
}

/*
 * The probe flags behind the opaque-X property: which primaries offer only
 * alpha formats and which panels send it, per SoC and firmware, and the id
 * that follows from them (0x4f on 27.2, none on 27.0).
 */
static void dcp_firmware_xrgb_alpha_flags(struct kunit *test)
{
	static const struct {
		const char *name;
		const struct apple_dcp_hw_data *hw;
		enum dcp_iomfb_method_profile profile;
		enum dcp_firmware_version fw;
		const char *table;
		bool alpha_only, x_alpha;
		u32 id;
	} rows[] = {
#define DEF DCP_IOMFB_METHODS_DEFAULT
#define V27 DCP_FIRMWARE_V_27_0
		/* T8142 on firmware 27 runs the default profile. */
		{ "t8142", &apple_dcp_hw_t8142, DEF, V27, "27.2.0", true, true, 0x4f },
		{ "t8142", &apple_dcp_hw_t8142, DEF, V27, "27.0.0", true, true, 0 },
		/* T8142 on its H17P 26.x firmware: H17G, alpha only, no property. */
		{ "t8142", &apple_dcp_hw_t8142, DCP_IOMFB_METHODS_H17G,
		  DCP_FIRMWARE_H17P, NULL, true, true, 0 },
		{ "t6041", &apple_dcp_hw_t6041, DEF, V27, "27.2.0", true, true, 0x4f },
		{ "t6041", &apple_dcp_hw_t6041, DEF, V27, "27.0.0", true, true, 0 },
		/* T6041 on its desktop 26.x firmware: neither. */
		{ "t6041", &apple_dcp_hw_t6041, DEF, DCP_FIRMWARE_V_26_6_DESKTOP, NULL,
		  false, false, 0 },
		/* T6050: XRGB offered, property sent on 27.2. */
		{ "t6050", &apple_dcp_hw_t6050, DEF, V27, "27.2.0", false, true, 0x4f },
		{ "t6050", &apple_dcp_hw_t6050, DEF, V27, "27.0.0", false, true, 0 },
		/* T8152: as T6050. */
		{ "t8152", &apple_dcp_hw_t8152, DEF, V27, "27.2.0", false, true, 0x4f },
		{ "t8152", &apple_dcp_hw_t8152, DEF, V27, "27.0.0", false, true, 0 },
		/* Other 27.2 panels: untouched. */
		{ "t8122", &apple_dcp_hw_t8122, DEF, V27, "27.2.0", false, false, 0 },
		{ "t8112", &apple_dcp_hw_t8112, DEF, V27, "27.2.0", false, false, 0 },
#undef V27
#undef DEF
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(rows); i++) {
		struct apple_dcp *dcp = kunit_kzalloc(test, sizeof(*dcp), GFP_KERNEL);

		KUNIT_ASSERT_NOT_NULL(test, dcp);
		dcp->hw = *rows[i].hw;
		dcp->hw.iomfb_method_profile = rows[i].profile;
		dcp->fw_compat = rows[i].fw;
		dcp->v27_methods = rows[i].table ? iomfb_v27_methods(rows[i].table) : NULL;
		dcp->panel_identity = kunit_kzalloc(test, sizeof(*dcp->panel_identity),
						    GFP_KERNEL);
		KUNIT_ASSERT_NOT_NULL(test, dcp->panel_identity);
		dcp_set_xrgb_alpha(dcp, rows[i].fw);
		KUNIT_EXPECT_EQ_MSG(test, dcp->xrgb_alpha_only, rows[i].alpha_only,
				    "%s row %u", rows[i].name, i);
		KUNIT_EXPECT_EQ_MSG(test, dcp->xrgb_x_alpha, rows[i].x_alpha,
				    "%s row %u", rows[i].name, i);
		KUNIT_EXPECT_EQ_MSG(test, iomfb_v27_opaque_x_id(dcp), rows[i].id,
				    "%s row %u", rows[i].name, i);
		/* XRGB is offered where the id is known; only 27.2 has one, verified. */
		KUNIT_EXPECT_EQ_MSG(test, iomfb_v27_opaque_x_offers_xrgb(dcp),
				    rows[i].id != 0, "%s row %u", rows[i].name, i);
		/* The panel is what sends it. */
		dcp->panel_identity = NULL;
		KUNIT_EXPECT_EQ(test, iomfb_v27_opaque_x_id(dcp), 0U);
	}
}

/*
 * The H17P display processor (T8140) keeps its pinned interface on the 26.x
 * firmware it was written for and runs firmware 27 with its own method
 * variant on 27.2; a 27 build without an H17P table is refused, never driven
 * through the pinned interface or the common 27.x table.
 */
static void dcp_firmware_27_h17p_variant(struct kunit *test)
{
	static const char t8140[] = "apple,t8140-dcp\0apple,dcp";
	static const char t8140_ext[] = "apple,t8140-dcpext";
	__be32 compat_26_6[] = { cpu_to_be32(26), cpu_to_be32(6), cpu_to_be32(2) };
	__be32 compat_27_0[] = { cpu_to_be32(27), 0, 0 };
	__be32 compat_27_2[] = { cpu_to_be32(27), cpu_to_be32(2), 0 };
	__be32 compat_27_3[] = { cpu_to_be32(27), cpu_to_be32(3), 0 };
	struct {
		struct property props[3];
		struct device_node node;
		struct device dev;
	} *fx;

	fx = kunit_kzalloc(test, sizeof(*fx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, fx);
	fx->props[0] = (struct property) {
		.name = "apple,firmware-compat",
		.length = sizeof(compat_26_6),
		.value = compat_26_6,
		.next = &fx->props[1],
	};
	fx->props[1] = (struct property) {
		.name = "apple,firmware-version",
		.length = sizeof(compat_26_6),
		.value = compat_26_6,
		.next = &fx->props[2],
	};
	fx->props[2] = (struct property) {
		.name = "compatible",
		.length = sizeof(t8140),
		.value = (void *)t8140,
	};
	fx->node.properties = fx->props;
	fx->dev.init_name = "dcp-firmware-test";
	fx->dev.of_node = &fx->node;
	fx->dev.driver = &apple_platform_driver.driver;

	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_H17P);

	fx->props[0].value = compat_27_2;
	fx->props[1].value = compat_27_2;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_V_27_0);

	fx->props[0].value = compat_27_0;
	fx->props[1].value = compat_27_0;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_UNKNOWN);

	fx->props[0].value = compat_27_3;
	fx->props[1].value = compat_27_3;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_UNKNOWN);

	/*
	 * The external processor keeps its pin on 26.6, runs firmware 27 with
	 * the H17P method table on 27.2, and refuses 27.x builds without one.
	 */
	fx->props[2].length = sizeof(t8140_ext);
	fx->props[2].value = (void *)t8140_ext;
	fx->props[0].value = compat_26_6;
	fx->props[1].value = compat_26_6;
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_H17P);
	KUNIT_EXPECT_FALSE(test, dcp_h17p_external_v27(&fx->node));

	fx->props[0].value = compat_27_2;
	fx->props[1].value = compat_27_2;
	KUNIT_EXPECT_TRUE(test, dcp_h17p_external_v27(&fx->node));
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_V_27_0);

	fx->props[0].value = compat_27_0;
	fx->props[1].value = compat_27_0;
	KUNIT_EXPECT_FALSE(test, dcp_h17p_external_v27(&fx->node));
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_UNKNOWN);

	fx->props[0].value = compat_27_3;
	fx->props[1].value = compat_27_3;
	KUNIT_EXPECT_FALSE(test, dcp_h17p_external_v27(&fx->node));
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&fx->dev),
			DCP_FIRMWARE_UNKNOWN);

	/* Mismatched firmware-version and firmware-compat are refused. */
	fx->props[0].value = compat_27_2;
	fx->props[1].value = compat_27_3;
	KUNIT_EXPECT_FALSE(test, dcp_h17p_external_v27(&fx->node));
}

#if IS_ENABLED(CONFIG_APPLE_SOC_SLEEP)
/*
 * Unbinding a native T6030 27.2 external DCP releases dcp->rtk while the
 * platform device stays registered. Tying ext272->running to bind lifetime
 * and guarding suspend/resume on dcp->rtk/coproc_reg ensures PM callbacks
 * never dereference a cleared RTKit handle.
 */
static void dcp_ext272_unbound_native_skips_pm(struct kunit *test)
{
	struct apple_dcp *dcp = kunit_kzalloc(test, sizeof(*dcp), GFP_KERNEL);
	struct dcp_ext272 *x = kunit_kzalloc(test, sizeof(*x), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, dcp);
	KUNIT_ASSERT_NOT_NULL(test, x);
	dcp->ext272 = x;

	/* Native pipe: unbind clears running/stopped; idle-only keeps them. */
	dcp->external = false;
	dcp_ext272_mark_running(dcp);
	KUNIT_EXPECT_TRUE(test, x->running);
	x->stopped = true;
	dcp_ext272_unbind_native(dcp);
	KUNIT_EXPECT_FALSE(test, x->running);
	KUNIT_EXPECT_FALSE(test, x->stopped);

	/* Idle-only session owns RTKit for platform lifetime: unbind is a no-op. */
	dcp->external = true;
	dcp_ext272_mark_running(dcp);
	dcp_ext272_unbind_native(dcp);
	KUNIT_EXPECT_TRUE(test, x->running);

	/* Absent RTKit/coproc skips suspend and resume without dereferencing rtk. */
	dcp->external = false;
	dcp->rtk = NULL;
	dcp->coproc_reg = NULL;
	x->running = true;
	x->stopped = false;
	KUNIT_EXPECT_EQ(test, dcp_ext272_suspend(dcp), 0);
	x->stopped = true;
	KUNIT_EXPECT_EQ(test, dcp_ext272_resume(dcp), 0);
}

/*
 * On a dark wake, dcp_ext272_resume() keeps the firmware stopped and marks
 * dark_held; the dark re-suspend skips teardown while keeping wakeup_path set
 * so genpd leaves the powered-down domains alone.
 */
static void dcp_ext272_dark_wake_keeps_stopped(struct kunit *test)
{
	struct apple_dcp *dcp = kunit_kzalloc(test, sizeof(*dcp), GFP_KERNEL);
	struct dcp_ext272 *x = kunit_kzalloc(test, sizeof(*x), GFP_KERNEL);
	struct device *dev = kunit_kzalloc(test, sizeof(*dev), GFP_KERNEL);
	unsigned long dummy_rtk = 1;
	u32 dummy_reg = 0;

	KUNIT_ASSERT_NOT_NULL(test, dcp);
	KUNIT_ASSERT_NOT_NULL(test, x);
	KUNIT_ASSERT_NOT_NULL(test, dev);
	dcp->dev = dev;
	dcp->ext272 = x;
	dcp->rtk = (struct apple_rtkit *)&dummy_rtk;
	dcp->coproc_reg = (void __iomem *)&dummy_reg;
	x->running = true;
	x->stopped = true;

	/* Dark wake: resume holds the firmware off without touching hardware. */
	pm_suspend_clear_flags();
	pm_set_dark_wake();
	KUNIT_EXPECT_EQ(test, dcp_ext272_resume(dcp), 0);
	KUNIT_EXPECT_TRUE(test, x->dark_held);
	KUNIT_EXPECT_TRUE(test, x->stopped);

	/* While still in dark wake, dark_finish() is a no-op. */
	dcp_ext272_dark_finish(dcp);
	KUNIT_EXPECT_TRUE(test, x->dark_held);

	/* Dark re-suspend: still stopped, re-arms wakeup_path for genpd. */
	pm_suspend_clear_flags();
	dev->power.wakeup_path = false;
	KUNIT_EXPECT_EQ(test, dcp_ext272_suspend(dcp), 0);
	KUNIT_EXPECT_TRUE(test, dev->power.wakeup_path);
	KUNIT_EXPECT_TRUE(test, x->stopped);

	/* Unbind clears dark_held. */
	dcp_ext272_unbind_native(dcp);
	KUNIT_EXPECT_FALSE(test, x->dark_held);
}

/*
 * Through suspend-to-idle the firmware keeps running and keeps driving the PHY
 * of its output, so the PHY's device goes on the wakeup path with the DCP's.
 */
static void dcp_ext272_s2idle_holds_phy(struct kunit *test)
{
	struct apple_dcp *dcp = kunit_kzalloc(test, sizeof(*dcp), GFP_KERNEL);
	struct dcp_ext272 *x = kunit_kzalloc(test, sizeof(*x), GFP_KERNEL);
	struct device *dev = kunit_kzalloc(test, sizeof(*dev), GFP_KERNEL);
	struct device *provider = kunit_kzalloc(test, sizeof(*provider), GFP_KERNEL);
	struct phy *phy = kunit_kzalloc(test, sizeof(*phy), GFP_KERNEL);
	unsigned long dummy_rtk = 1;
	u32 dummy_reg = 0;

	KUNIT_ASSERT_NOT_NULL(test, dcp);
	KUNIT_ASSERT_NOT_NULL(test, x);
	KUNIT_ASSERT_NOT_NULL(test, dev);
	KUNIT_ASSERT_NOT_NULL(test, provider);
	KUNIT_ASSERT_NOT_NULL(test, phy);
	phy->dev.parent = provider;
	dcp->dev = dev;
	dcp->phy = phy;
	dcp->ext272 = x;
	dcp->rtk = (struct apple_rtkit *)&dummy_rtk;
	dcp->coproc_reg = (void __iomem *)&dummy_reg;
	x->running = true;

	pm_suspend_clear_flags();
	KUNIT_EXPECT_EQ(test, dcp_ext272_suspend(dcp), 0);
	KUNIT_EXPECT_FALSE(test, x->stopped);
	KUNIT_EXPECT_TRUE(test, dev->power.wakeup_path);
	KUNIT_EXPECT_TRUE(test, provider->power.wakeup_path);
}
#endif

/*
 * When an H17P external DCP rejects an unsupported firmware release (such as
 * 27.3), it must disable its Type-C display routes so port controllers naming
 * them as their mode-switch do not defer indefinitely.
 */
static void dcp_h17p_external_refusal_disables_routes(struct kunit *test)
{
	struct platform_device pdev = {
		.dev = {
			.init_name = "dcp-h17p-ext-route-test",
			.driver = &apple_platform_driver.driver,
		},
	};
	struct device_node *dcp_np, *route_np;
	struct property *status;
	unsigned int refs;

	KUNIT_ASSERT_EQ(test, of_overlay_apply_kunit(test, dcp_h17p_ext_route_test), 0);
	dcp_np = of_find_node_by_path("/dcp-h17p-ext-route-test/dcpext");
	KUNIT_ASSERT_NOT_NULL(test, dcp_np);
	of_node_put_kunit(test, dcp_np);

	route_np = of_find_node_by_path("/dcp-h17p-ext-route-test/dcpext/typec-routes/route@0");
	KUNIT_ASSERT_NOT_NULL(test, route_np);
	of_node_put_kunit(test, route_np);

	KUNIT_ASSERT_TRUE(test, of_device_is_available(route_np));
	status = of_find_property(route_np, "status", NULL);
	KUNIT_ASSERT_NOT_NULL(test, status);
	refs = kref_read(&route_np->kobj.kref);

	pdev.dev.of_node = dcp_np;
	KUNIT_ASSERT_NOT_NULL(test, of_device_get_match_data(&pdev.dev));
	KUNIT_EXPECT_EQ(test, dcp_platform_probe_pipe(&pdev), -ENODEV);
	KUNIT_EXPECT_FALSE(test, of_device_is_available(route_np));
	KUNIT_EXPECT_EQ(test, kref_read(&route_np->kobj.kref), refs);

	/* The overlay owns the original status object and removes it by identity. */
	if (of_find_property(route_np, "status", NULL) != status) {
		struct of_changeset cs;

		of_changeset_init(&cs);
		KUNIT_EXPECT_EQ(test, of_changeset_update_property(&cs, route_np, status), 0);
		KUNIT_EXPECT_EQ(test, of_changeset_apply(&cs), 0);
		of_changeset_destroy(&cs);
	}
	KUNIT_EXPECT_TRUE(test, of_device_is_available(route_np));
}

/*
 * A processor whose clock aperture comes from match data (hw.firmware_clock,
 * e.g. T8140) must still populate disp_firmware_base[] for every display
 * window and the appended bandwidth scratch window so firmware 27 map_reg
 * and D003 RT-bandwidth callbacks report real physical bases instead of 0.
 */
static void dcp_firmware_clock_disp_bases(struct kunit *test)
{
	static const struct resource fw_clock = DEFINE_RES_MEM(0x302800000ULL, 0xbc000);
	static const char reg_names[] =
		"coproc\0disp-0\0disp-1\0disp-2\0disp-3\0disp-4";
	struct {
		struct platform_device pdev;
		struct resource res[6];
		struct property prop;
		struct device_node node;
		struct apple_dcp dcp;
	} *fx;
	unsigned int i;

	fx = kunit_kzalloc(test, sizeof(*fx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, fx);

	fx->res[0] = (struct resource)DEFINE_RES_MEM_NAMED(0x412e00000ULL, 0x10000, "coproc");
	fx->res[1] = (struct resource)DEFINE_RES_MEM_NAMED(0x410000000ULL, 0x200000, "disp-0");
	fx->res[2] = (struct resource)DEFINE_RES_MEM_NAMED(0x410200000ULL, 0x100000, "disp-1");
	fx->res[3] = (struct resource)DEFINE_RES_MEM_NAMED(0x410300000ULL, 0x100000, "disp-2");
	fx->res[4] = (struct resource)DEFINE_RES_MEM_NAMED(0x410400000ULL, 0x100000, "disp-3");
	fx->res[5] = (struct resource)DEFINE_RES_MEM_NAMED(0x410500000ULL, 0x100000, "disp-4");

	fx->prop = (struct property) {
		.name = "reg-names",
		.length = sizeof(reg_names),
		.value = (void *)reg_names,
	};
	fx->node.properties = &fx->prop;

	fx->pdev.num_resources = ARRAY_SIZE(fx->res);
	fx->pdev.resource = fx->res;
	fx->pdev.dev.of_node = &fx->node;

	fx->dcp.dev = &fx->pdev.dev;
	fx->dcp.hw.firmware_clock = &fw_clock;
	fx->dcp.hw.firmware_display_windows = 5;
	fx->dcp.hw.firmware_scratch = 0x20000;
	fx->dcp.hw.firmware_request = 0x68000;

	KUNIT_ASSERT_EQ(test, dcp_get_disp_regs(&fx->dcp), 0);
	KUNIT_EXPECT_EQ(test, fx->dcp.nr_disp_registers, 6U);
	KUNIT_EXPECT_EQ(test, fx->dcp.disp_bw_scratch_index, 5U);
	KUNIT_EXPECT_EQ(test, fx->dcp.disp_bw_scratch_offset, 0x20000U);

	for (i = 0; i < 5; i++)
		KUNIT_EXPECT_EQ(test, fx->dcp.disp_firmware_base[i],
				(u64)fx->res[i + 1].start);

	KUNIT_EXPECT_EQ(test, fx->dcp.disp_firmware_base[5],
			(u64)fw_clock.start);
	KUNIT_EXPECT_EQ(test,
			fx->dcp.disp_firmware_base[fx->dcp.disp_bw_scratch_index] +
			fx->dcp.disp_bw_scratch_offset,
			0x302820000ULL);
}

/*
 * T8140 external DCP on firmware 27.2 uses the H17P 27.2 method table,
 * the 4-window + firmware_clock bandwidth aperture (0x302828000), failsafe
 * degradation, and the static DISPEXT0 S2R power layout so deep sleep can
 * stop and restart it cleanly.
 */
static void dcp_firmware_27_t8140_external_profile(struct kunit *test)
{
	static const char reg_names[] =
		"coproc\0disp-0\0disp-1\0disp-2\0disp-3\0disp-4";
	struct {
		struct platform_device pdev;
		struct resource res[6];
		struct property props[2];
		struct device_node node;
		struct apple_dcp dcp;
	} *fx;
	unsigned int i;

	fx = kunit_kzalloc(test, sizeof(*fx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, fx);

	fx->res[0] = (struct resource)DEFINE_RES_MEM_NAMED(0x416e00000ULL, 0x4000, "coproc");
	fx->res[1] = (struct resource)DEFINE_RES_MEM_NAMED(0x414000000ULL, 0xafc000, "disp-0");
	fx->res[2] = (struct resource)DEFINE_RES_MEM_NAMED(0x416240000ULL, 0x10000, "disp-1");
	fx->res[3] = (struct resource)DEFINE_RES_MEM_NAMED(0x4163ac000ULL, 0x4000, "disp-2");
	fx->res[4] = (struct resource)DEFINE_RES_MEM_NAMED(0x416800000ULL, 0x800000, "disp-3");
	fx->res[5] = (struct resource)DEFINE_RES_MEM_NAMED(0x302800000ULL, 0xbc000, "disp-4");

	fx->props[0] = (struct property) {
		.name = "reg-names",
		.length = sizeof(reg_names),
		.value = (void *)reg_names,
		.next = &fx->props[1],
	};
	fx->props[1] = (struct property) {
		.name = "apple,display-power",
	};
	fx->node.properties = fx->props;

	fx->pdev.num_resources = ARRAY_SIZE(fx->res);
	fx->pdev.resource = fx->res;
	fx->pdev.dev.of_node = &fx->node;

	fx->dcp.dev = &fx->pdev.dev;
	fx->dcp.hw = apple_dcp_hw_t8140_dcpext_v27;
	fx->dcp.fw_compat = DCP_FIRMWARE_V_27_0;
	fx->dcp.v27_methods = iomfb_v27_variant_methods("27.2.0", fx->dcp.hw.v27_variant);

	KUNIT_ASSERT_NOT_NULL(test, fx->dcp.v27_methods);
	KUNIT_EXPECT_TRUE(test, fx->dcp.hw.adopt_live_session);
	KUNIT_EXPECT_TRUE(test, fx->dcp.hw.fw27_no_clock_ids);
	KUNIT_EXPECT_TRUE(test, fx->dcp.hw.ext_failsafe);
	KUNIT_EXPECT_EQ(test, fx->dcp.hw.dptx_endpoint, DPTX_ENDPOINT_V2);
	KUNIT_EXPECT_EQ(test, fx->dcp.hw.dpavserv_endpoint, DPAVSERV_ENDPOINT_V2);
	KUNIT_EXPECT_TRUE(test, fx->dcp.hw.dptx_controller);
	KUNIT_EXPECT_TRUE(test, dcp_hw_is_h17p_external(&fx->dcp.hw));
	KUNIT_EXPECT_TRUE(test, dcp_hw_is_h17p_external(&apple_dcp_hw_t8140_external));
	KUNIT_EXPECT_FALSE(test, dcp_hw_is_h17p_external(&apple_dcp_hw_t8140));
	KUNIT_EXPECT_FALSE(test, dcp_hw_is_h17p_external(&apple_dcp_hw_t6050_dcpext));
	KUNIT_EXPECT_TRUE(test, dcp_s2r_ext_capable(&fx->dcp));
	KUNIT_EXPECT_PTR_EQ(test, dcp_s2r_layout(&fx->dcp), &dcp_s2r_t8140_ext);

	KUNIT_ASSERT_EQ(test, dcp_get_disp_regs(&fx->dcp), 0);
	KUNIT_ASSERT_EQ(test, dcp_firmware_clocks_v27(&fx->dcp), 0);
	KUNIT_EXPECT_EQ(test, fx->dcp.num_firmware_clocks, 0U);
	KUNIT_EXPECT_EQ(test, fx->dcp.nr_disp_registers, 5U);
	KUNIT_EXPECT_EQ(test, fx->dcp.disp_bw_scratch_index, 4U);
	KUNIT_EXPECT_EQ(test, fx->dcp.disp_bw_scratch_offset, 0x28000U);
	for (i = 0; i < 4; i++)
		KUNIT_EXPECT_EQ(test, fx->dcp.disp_firmware_base[i],
				(u64)fx->res[i + 1].start);
	KUNIT_EXPECT_EQ(test,
			fx->dcp.disp_firmware_base[fx->dcp.disp_bw_scratch_index] +
			fx->dcp.disp_bw_scratch_offset,
			0x302828000ULL);
}

/*
 * T6034 external display processors carry apple,t6034-dcpext ahead of
 * apple,t6030-dcpext: they match the 14.7 native external path and admit
 * the M3 Max 14.7 image UUID without admitting it on plain T6030 nodes.
 */
static void dcp_firmware_t6034_ext_admission(struct kunit *test)
{
	static const char t6030_ext[] = "apple,t6030-dcpext\0apple,dcpext";
	static const char t6031_ext[] = "apple,t6031-dcpext\0apple,dcpext";
	static const char t6034_ext[] = "apple,t6034-dcpext\0apple,t6030-dcpext\0apple,dcpext";
	static const char t6030_uuid[] = "DDF38191-93B3-324A-BC8F-643006F5AC82";
	static const char m3_max_uuid[] = "F493F03E-CC40-3D89-9A08-5F259BA2B246";
	static const char bad_uuid[] = "00000000-0000-0000-0000-000000000000";
	__be32 compat_14_7[] = { cpu_to_be32(14), cpu_to_be32(7), 0 };
	struct property props[] = {
		{ .name = "apple,firmware-compat", .length = sizeof(compat_14_7),
		  .value = compat_14_7, .next = &props[1] },
		{ .name = "apple,firmware-uuid", .length = sizeof(m3_max_uuid),
		  .value = (void *)m3_max_uuid, .next = &props[2] },
		{ .name = "compatible", .length = sizeof(t6034_ext),
		  .value = (void *)t6034_ext },
	};
	struct device_node node = { .properties = props };
	struct device dev = {
		.init_name = "dcp-t6034-ext-test",
		.of_node = &node,
		.driver = &apple_platform_driver.driver,
	};

	KUNIT_EXPECT_PTR_EQ(test, of_device_get_match_data(&dev), &apple_dcp_hw_t6030_dcpext);
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&dev), DCP_FIRMWARE_V_14_7);
	KUNIT_EXPECT_TRUE(test, dcp_ext_firmware_admitted(&node));

	props[1].length = sizeof(t6030_uuid);
	props[1].value = (void *)t6030_uuid;
	KUNIT_EXPECT_TRUE(test, dcp_ext_firmware_admitted(&node));

	props[1].length = sizeof(bad_uuid);
	props[1].value = (void *)bad_uuid;
	KUNIT_EXPECT_FALSE(test, dcp_ext_firmware_admitted(&node));

	/* T6031 external nodes also match 14.7 and admit the M3 Max image. */
	props[2].length = sizeof(t6031_ext);
	props[2].value = (void *)t6031_ext;
	props[1].length = sizeof(m3_max_uuid);
	props[1].value = (void *)m3_max_uuid;
	KUNIT_EXPECT_PTR_EQ(test, of_device_get_match_data(&dev), &apple_dcp_hw_t6031_dcpext);
	KUNIT_EXPECT_TRUE(test, apple_dcp_hw_t6031_dcpext.ext_session_14_7);
	KUNIT_EXPECT_EQ(test, dcp_check_firmware_version(&dev), DCP_FIRMWARE_V_14_7);
	KUNIT_EXPECT_TRUE(test, dcp_ext_firmware_admitted(&node));

	props[1].length = sizeof(bad_uuid);
	props[1].value = (void *)bad_uuid;
	KUNIT_EXPECT_FALSE(test, dcp_ext_firmware_admitted(&node));

	/* Plain T6030 external nodes still admit only the T6030 image. */
	props[2].length = sizeof(t6030_ext);
	props[2].value = (void *)t6030_ext;
	props[1].length = sizeof(m3_max_uuid);
	props[1].value = (void *)m3_max_uuid;
	KUNIT_EXPECT_FALSE(test, dcp_ext_firmware_admitted(&node));

	props[1].length = sizeof(t6030_uuid);
	props[1].value = (void *)t6030_uuid;
	KUNIT_EXPECT_TRUE(test, dcp_ext_firmware_admitted(&node));
}

static struct kunit_case dcp_firmware_cases[] = {
	KUNIT_CASE(dcp_firmware_13_5_compat),
	KUNIT_CASE(dcp_firmware_xrgb_alpha_flags),
	KUNIT_CASE(dcp_firmware_27_method_admission),
	KUNIT_CASE(dcp_firmware_27_empty_clock_table),
	KUNIT_CASE(dcp_firmware_27_pin_precedence),
	KUNIT_CASE(dcp_firmware_27_h17p_variant),
	KUNIT_CASE(dcp_firmware_27_t8140_external_profile),
	KUNIT_CASE(dcp_firmware_clock_disp_bases),
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T8132)
	KUNIT_CASE(dcp_firmware_t8132_per_node_handoff),
#endif
	KUNIT_CASE(dcp_firmware_27_t6030_boot_rate),
	KUNIT_CASE(dcp_firmware_t6034_ext_admission),
	KUNIT_CASE(dcp_typec_routes_available_children),
	KUNIT_CASE(dcp_h17p_external_refusal_disables_routes),
	KUNIT_CASE(dcp_ext_idle_s2r_disp_dart_gate),
	KUNIT_CASE(dcp_ext_idle_audio_dma_pin),
	KUNIT_CASE(dcp_v27_ext_wake_transport_errors),
	KUNIT_CASE(dcp_ext_idle_failed_suspend),
	KUNIT_CASE(dcp_ext_idle_legacy_wake_failures),
	KUNIT_CASE(dcp_ext_idle_legacy_domains_off),
#if IS_ENABLED(CONFIG_APPLE_SOC_SLEEP)
	KUNIT_CASE(dcp_ext272_unbound_native_skips_pm),
	KUNIT_CASE(dcp_ext272_dark_wake_keeps_stopped),
	KUNIT_CASE(dcp_ext272_s2idle_holds_phy),
#endif
	{}
};

static struct kunit_suite dcp_firmware_suite = {
	.name = "apple-dcp-firmware",
	.test_cases = dcp_firmware_cases,
};

kunit_test_suite(dcp_firmware_suite);
MODULE_IMPORT_NS("EXPORTED_FOR_KUNIT_TESTING");
