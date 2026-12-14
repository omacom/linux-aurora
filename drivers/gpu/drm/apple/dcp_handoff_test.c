// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Included by dcp.c: the boot loader handoff state the driver reads before
 * it starts a display coprocessor. dcp_external_is_idle() runs on a fake
 * coprocessor register window; dcp_boot_show_notch(), which boot_show_notch()
 * applies to /chosen, on nodes of the test's own. Nothing here reads or
 * writes the device tree, so the suite is safe next to a probing display.
 */
#include <kunit/test.h>
#include <linux/of.h>

#include "dcp-lifecycle.h"

#define DCP_HANDOFF_COPROC_SIZE	(APPLE_DCP_COPROC_CPU_STATUS + sizeof(u32))

static struct apple_dcp *dcp_handoff_coproc(struct kunit *test, u32 control, u32 status)
{
	struct apple_dcp *dcp = kunit_kzalloc(test, sizeof(*dcp), GFP_KERNEL);
	void *regs = kunit_kzalloc(test, DCP_HANDOFF_COPROC_SIZE, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, dcp);
	KUNIT_ASSERT_NOT_NULL(test, regs);
	*(u32 *)(regs + APPLE_DCP_COPROC_CPU_CONTROL) = control;
	*(u32 *)(regs + APPLE_DCP_COPROC_CPU_STATUS) = status;
	dcp->coproc_reg = (void __iomem __force *)regs;
	return dcp;
}

static void dcp_handoff_external_idle(struct kunit *test)
{
	const u32 run = APPLE_DCP_COPROC_CPU_CONTROL_RUN;
	const u32 stopped = APPLE_DCP_COPROC_CPU_STATUS_STOPPED;
	const u32 idle = APPLE_DCP_COPROC_CPU_STATUS_IDLE;
	const u32 others = ~(u32)APPLE_DCP_COPROC_CPU_STATUS_RUNNING;
	unsigned int bits;

	/* Inherited idle: the CPU enabled, and stopped and idle in its status. */
	KUNIT_EXPECT_TRUE(test, dcp_external_is_idle(dcp_handoff_coproc(test, run,
									  stopped | idle)));

	/* Every other combination of the three bits is not. */
	for (bits = 0; bits < 7; bits++) {
		u32 control = bits & 1 ? run : 0;
		u32 status = (bits & 2 ? stopped : 0) | (bits & 4 ? idle : 0);

		KUNIT_EXPECT_FALSE_MSG(test,
				       dcp_external_is_idle(dcp_handoff_coproc(test, control,
									       status)),
				       "control %#x status %#x", control, status);
	}

	/*
	 * Other bits in either register do not change the answer. RUNNING is
	 * left out of them: whether the idle check should refuse it next to
	 * STOPPED and IDLE is not this test's to pin.
	 */
	KUNIT_EXPECT_TRUE(test, dcp_external_is_idle(dcp_handoff_coproc(test, ~0u, others)));
	KUNIT_EXPECT_FALSE(test, dcp_external_is_idle(dcp_handoff_coproc(test, ~run, others)));
	KUNIT_EXPECT_FALSE(test, dcp_external_is_idle(dcp_handoff_coproc(test, ~0u,
									   others & ~idle)));
	KUNIT_EXPECT_FALSE(test, dcp_external_is_idle(dcp_handoff_coproc(test, ~0u,
									   others & ~stopped)));
}

/*
 * dcp_boot_show_notch() on a node of the test's own, never part of the
 * device tree, with asahi,show-notch holding @length bytes at @value.
 */
static bool dcp_handoff_notch(const void *value, int length)
{
	struct property prop = {
		.name = "asahi,show-notch",
		.length = length,
		.value = (void *)value,
	};
	struct device_node chosen = { .properties = &prop };

	return dcp_boot_show_notch(&chosen);
}

#define dcp_handoff_notch_string(s)	dcp_handoff_notch(s, sizeof(s))

static void dcp_handoff_boot_notch(struct kunit *test)
{
	static const char unterminated[] = { '1' };
	static const __be32 cell = cpu_to_be32(1);
	struct property other = {
		.name = "bootargs",
		.length = sizeof("1"),
		.value = "1",
	};
	struct device_node chosen = {};

	/* Absent, or no /chosen at all: the notch rows stay out of the mode. */
	KUNIT_EXPECT_FALSE(test, dcp_boot_show_notch(NULL));
	KUNIT_EXPECT_FALSE(test, dcp_boot_show_notch(&chosen));
	chosen.properties = &other;
	KUNIT_EXPECT_FALSE(test, dcp_boot_show_notch(&chosen));
	/* Only the string "1" the boot loader writes shows the notch. */
	KUNIT_EXPECT_TRUE(test, dcp_handoff_notch_string("1"));
	KUNIT_EXPECT_FALSE(test, dcp_handoff_notch_string("0"));
	KUNIT_EXPECT_FALSE(test, dcp_handoff_notch_string(""));
	KUNIT_EXPECT_FALSE(test, dcp_handoff_notch_string("10"));
	KUNIT_EXPECT_FALSE(test, dcp_handoff_notch_string("yes"));
	/* A cell, an empty property or an unterminated "1" is not that string. */
	KUNIT_EXPECT_FALSE(test, dcp_handoff_notch(&cell, sizeof(cell)));
	KUNIT_EXPECT_FALSE(test, dcp_handoff_notch(NULL, 0));
	KUNIT_EXPECT_FALSE(test, dcp_handoff_notch(unterminated, sizeof(unterminated)));
}

/* aura's aurora,show-notch; asahi,show-notch only when it is absent. */
static void dcp_handoff_boot_notch_names(struct kunit *test)
{
	struct property legacy = {
		.name = "asahi,show-notch",
		.length = sizeof("1"),
		.value = "1",
	};
	struct property renamed = {
		.name = "aurora,show-notch",
		.length = sizeof("1"),
		.value = "1",
	};
	struct device_node chosen = { .properties = &renamed };

	KUNIT_EXPECT_TRUE(test, dcp_boot_show_notch(&chosen));
	/* Both present: the aurora, value wins. */
	renamed.next = &legacy;
	renamed.value = "0";
	KUNIT_EXPECT_FALSE(test, dcp_boot_show_notch(&chosen));
	/* Empty, NUL-only, or unterminated aurora, falls back to asahi,. */
	renamed.value = "";
	renamed.length = 0;
	KUNIT_EXPECT_TRUE(test, dcp_boot_show_notch(&chosen));
	renamed.length = 1;
	KUNIT_EXPECT_TRUE(test, dcp_boot_show_notch(&chosen));
	renamed.value = "0";
	renamed.length = 1;
	KUNIT_EXPECT_TRUE(test, dcp_boot_show_notch(&chosen));
}

static void dcp_handoff_live_rtkit_buf_valid(struct kunit *test)
{
	/* Firmware-placed (is_mapped == 1) uses RTKit's 4 KiB granularity. */
	KUNIT_EXPECT_TRUE(test, dcp_rtkit_live_buf_valid(1, 0x276000, SZ_64K, 1));
	KUNIT_EXPECT_TRUE(test, dcp_rtkit_live_buf_valid(8, 0x277000, SZ_4K, 1));
	KUNIT_EXPECT_FALSE(test, dcp_rtkit_live_buf_valid(1, 0x276800, SZ_64K, 1));
	KUNIT_EXPECT_FALSE(test, dcp_rtkit_live_buf_valid(1, 0x276000, 0x800, 1));

	/* A firmware-placed OSLog buffer gives its size in bytes (T6050 dcpext). */
	KUNIT_EXPECT_TRUE(test, dcp_rtkit_live_buf_valid(8, 0x100039b4000ULL, 0x5ff8, 1));
	KUNIT_EXPECT_FALSE(test, dcp_rtkit_live_buf_valid(8, 0x100039b4800ULL, 0x5ff8, 1));
	KUNIT_EXPECT_FALSE(test, dcp_rtkit_live_buf_valid(2, 0x100039b4000ULL, 0x5ff8, 1));
	KUNIT_EXPECT_FALSE(test, dcp_rtkit_live_buf_valid(8, 0x100039b4000ULL, 0x5ff8, 0));

	/* Loader-allocated (is_mapped == 0) must be host page-aligned. */
	KUNIT_EXPECT_TRUE(test, dcp_rtkit_live_buf_valid(2, 0xf10004000ULL, PAGE_SIZE, 0));
	KUNIT_EXPECT_TRUE(test, dcp_rtkit_live_buf_valid(4, 0xf10000000ULL, PAGE_SIZE, 0));
	if (PAGE_SIZE > SZ_4K) {
		KUNIT_EXPECT_FALSE(test, dcp_rtkit_live_buf_valid(2, 0xf10001000ULL, PAGE_SIZE, 0));
		KUNIT_EXPECT_FALSE(test, dcp_rtkit_live_buf_valid(2, 0xf10004000ULL, SZ_4K, 0));
	}

	/* Endpoint, flag, size and wraparound bounds. */
	KUNIT_EXPECT_FALSE(test, dcp_rtkit_live_buf_valid(0, 0x276000, SZ_64K, 1));
	KUNIT_EXPECT_FALSE(test, dcp_rtkit_live_buf_valid(3, 0x276000, SZ_64K, 1));
	KUNIT_EXPECT_FALSE(test, dcp_rtkit_live_buf_valid(1, 0x276000, SZ_64K, 2));
	KUNIT_EXPECT_FALSE(test, dcp_rtkit_live_buf_valid(1, 0x276000, 0, 1));
	KUNIT_EXPECT_FALSE(test, dcp_rtkit_live_buf_valid(1, 0x276000, SZ_16M + SZ_4K, 1));
	KUNIT_EXPECT_FALSE(test, dcp_rtkit_live_buf_valid(1, U64_MAX - SZ_4K + 1, SZ_4K, 1));
}

/*
 * Where dcp_start() releases a display handed over running: right after
 * iomfb_start_rtkit() on a Type-C output, deferred until IOMFB is active
 * (dcp_enable_dp2hdmi_hpd()) on a fixed port.
 */
static void dcp_handoff_adopted_release_order(struct kunit *test)
{
	struct apple_dcp_typec_route route = {};
	struct apple_dcp *dcp = kunit_kzalloc(test, sizeof(*dcp), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, dcp);

	/* A USB-C connector (T8103 dcpext): right after iomfb_start_rtkit(). */
	dcp->fixed_connector_type = DRM_MODE_CONNECTOR_USB;
	KUNIT_EXPECT_TRUE(test, dcp_adopted_release_after_iomfb(dcp));

	/* A fixed HDMI or DP port wired to the DPTX PHY: deferred until active. */
	dcp->fixed_connector_type = DRM_MODE_CONNECTOR_HDMIA;
	KUNIT_EXPECT_FALSE(test, dcp_adopted_release_after_iomfb(dcp));
	dcp->fixed_connector_type = DRM_MODE_CONNECTOR_DisplayPort;
	KUNIT_EXPECT_FALSE(test, dcp_adopted_release_after_iomfb(dcp));
	dcp->fixed_connector_type = DRM_MODE_CONNECTOR_Unknown;
	KUNIT_EXPECT_FALSE(test, dcp_adopted_release_after_iomfb(dcp));

	/* A hybrid whose Type-C route is already bound: right after iomfb_start_rtkit(). */
	dcp->fixed_connector_type = DRM_MODE_CONNECTOR_HDMIA;
	dcp->active_typec_route = &route;
	KUNIT_EXPECT_TRUE(test, dcp_adopted_release_after_iomfb(dcp));
}

static struct kunit_case dcp_handoff_cases[] = {
	KUNIT_CASE(dcp_handoff_external_idle),
	KUNIT_CASE(dcp_handoff_boot_notch),
	KUNIT_CASE(dcp_handoff_boot_notch_names),
	KUNIT_CASE(dcp_handoff_live_rtkit_buf_valid),
	KUNIT_CASE(dcp_handoff_adopted_release_order),
	{}
};

static struct kunit_suite dcp_handoff_suite = {
	.name = "apple-dcp-handoff",
	.test_cases = dcp_handoff_cases,
};

kunit_test_suite(dcp_handoff_suite);
