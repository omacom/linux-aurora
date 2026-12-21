// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Copyright 2026 Ryan Murray */

#include <kunit/test.h>
#include <linux/module.h>

#include "dcp-syslog.h"

static void dcp_syslog_transition_test(struct kunit *test)
{
	static const struct {
		const char *context;
		const char *message;
	} records[] = {
		{ "UPPipeDCP_H17P.cpp:2096", "set_run_mode_safe: deferring: 4 -> 1" },
		{ "UPPipeDCP_H17P.cpp:2096", "set_run_mode_safe: deferring: 2 -> 4" },
		{ "UPPipeDCP_H17P.cpp:2014",
		  "ready_for_run_mode_change: initiating deferred run mode change: 4 -> 1" },
		{ "UPPipeDCP_H17P.cpp:2014",
		  "ready_for_run_mode_change: initiating deferred run mode change: 2 -> 4" },
		{ "itorContext_v4.cpp:1324",
		  "SMC sensor TAOC is an invalid temp -127.0, using 2DVT fallback values" },
		{ "PBlock_IRDC_v10.cpp:781", "IRDC: current_rr_mode=0" },
		{ "PBlock_IRDC_v10.cpp:825", "IRDC Device data not valid for media RR mode 0" },
	};
	char message[128];
	int i;

	for (i = 0; i < ARRAY_SIZE(records); i++) {
		const char *context = records[i].context;
		const char *text = records[i].message;

		KUNIT_EXPECT_TRUE(test, dcp_h17p_syslog_is_debug(context, text));
		/* Never hide diagnostics appended to a recognized transition. */
		snprintf(message, sizeof(message), "%s: failed", records[i].message);
		KUNIT_EXPECT_FALSE(test, dcp_h17p_syslog_is_debug(records[i].context, message));
		KUNIT_EXPECT_FALSE(test,
				   dcp_h17p_syslog_is_debug("other.cpp:2096", records[i].message));
	}
}

static void dcp_syslog_unknown_test(struct kunit *test)
{
	static const struct {
		const char *context;
		const char *message;
	} records[] = {
		{ "", "" },
		{ "UPPipeDCP_H17P.cpp:2096", "set_run_mode_safe: deferring: 4 -> 0" },
		{ "UPPipeDCP_H17P.cpp:2014", "ready_for_run_mode_change: timeout" },
		{ "UPPipeDCP_H17P.cpp:2096", "set_run_mode_safe: error -110" },
		{ "UPPipeDCP_H17P.cpp:2097", "set_run_mode_safe: deferring: 4 -> 1" },
		/* A different sensor, value or verdict is news. */
		{ "itorContext_v4.cpp:1324",
		  "SMC sensor TAOJ is an invalid temp -127.0, using 2DVT fallback values" },
		{ "itorContext_v4.cpp:1324",
		  "SMC sensor TAOC is an invalid temp -40.0, using 2DVT fallback values" },
		{ "itorContext_v4.cpp:1324",
		  "2DVT thermal sensors valid, using computed virtual temperatures" },
		/* Another refresh-rate mode is news. */
		{ "PBlock_IRDC_v10.cpp:781", "IRDC: current_rr_mode=1" },
		{ "PBlock_IRDC_v10.cpp:825", "IRDC Device data not valid for media RR mode 1" },
	};
	int i;

	for (i = 0; i < ARRAY_SIZE(records); i++) {
		const char *context = records[i].context;
		const char *text = records[i].message;

		KUNIT_EXPECT_FALSE(test, dcp_h17p_syslog_is_debug(context, text));
	}
}

static void dcp_syslog_routine_test(struct kunit *test)
{
	static const struct {
		const char *context;
		const char *message;
	} routine[] = {
		{ "ap_link.c:278",
		  "ap_link: IOMFB: DCP heap size: 0x1000000 [iBoot:0x1000000] [LinkService:0x0]" },
		{ "ap_link.c:301", "shared memory dva: 0x1ffffe00000 0x1000017000" },
		{ "nifiedPipeline.cpp:3243",
		  "virtual bool UnifiedPipeline::start_ios_gated(): Created AP Services" },
		{ "nifiedPipeline.cpp:7097",
		  "send_brightness: dbv: 16771, unit: 0, value: 7995392" },
		{ "FramebufferDCP.cpp:4778", "clamshell value is 1" },
		{ "peDCP_H17GSCD.cpp:13782", "set_run_mode_safe: no need to defer: 2 -> 1" },
		{ "peDCP_H17GSCD.cpp:13709",
		  "virtual IOMFBStatus IOMFB::UPPipeDCP_H17GSCD::ready_for_run_mode_change(AppleRegisterStream *): initiating deferred run mode ch" },
		{ "ipeDCP_H17GSCD.cpp:2985", "brightness_changed: brightness value: 7995392" },
		{ "PipeDCP_H16GSC.cpp:2807", "brightness_changed: brightness value: 4259840" },
		{ "PPipeDCP_H13P.cpp:15935",
		  "bool IOMFB::UPPipeDCP_H13P::init_m3_timing_parameters(): Int entry for init_m3_timing tunable target is 4" },
		{ "pmgr_t8132.cpp:552",
		  "RTKPMGR_platform_get_device_id A0 workaround removed! curr device_id: 20" },
		{ "pmgr_t8132.cpp:567",
		  "RTKPMGR_platform_get_device_id A0 workaround removed! new device_id: 20" },
		{ "PPipeDCP_H13P.cpp:15774", "" },
		{ "M3Hal_v1.cpp:235", "IOMFB: load APT M3 DMem : size 0x7280" },
		{ "ck_Config_H17G.cpp:1843",
		  "program_frame_size: pixel_clock 1042130000, vid0 521065000, 00020910 0000007e" },
	};
	static const struct {
		const char *context;
		const char *message;
	} keep_info[] = {
		{ "ck_PCC2DBlm_v5.cpp:4267",
		  "IOMFB LACS_ERROR: DCP took too long to respond to LAS stats" },
		{ "peDCP_H17GSCD.cpp:13519",
		  "IOMFB: panel charge parity violation [0xfb0b1fa]" },
		{ "FramebufferDCP.cpp:3293",
		  "IOMFB:create_default_fb_surface: Creating default FB surface failed - width = 3456, height = 2234" },
		{ "UPPipe.cpp:5862", "IOMFB read_pmu_data_sync: pmu ram read error (e00800d8)" },
		{ "PBlock_PDC_v17.cpp:1954", "IOMFB update_rr_index syncrate 60" },
		{ "UPPipeDCP_H17P.cpp:2097", "set_run_mode_safe: deferring: 4 -> 1" },
		{ "other.cpp:3243",
		  "virtual bool UnifiedPipeline::start_ios_gated(): Created AP Services" },
		{ "ipeDCP_H17GSCD.cpp:2985",
		  "brightness_changed: brightness value: 7995392: timeout" },
		{ "ap_link.c:278", "ap_link: IOMFB: DCP heap size: 0x0 failed" },
	};
	int i;

	for (i = 0; i < ARRAY_SIZE(routine); i++)
		KUNIT_EXPECT_TRUE(test,
				  dcp_routine_syslog_is_debug(routine[i].context,
							      routine[i].message));
	for (i = 0; i < ARRAY_SIZE(keep_info); i++)
		KUNIT_EXPECT_FALSE(test,
				   dcp_routine_syslog_is_debug(keep_info[i].context,
							       keep_info[i].message));
}

static struct kunit_case dcp_syslog_cases[] = {
	KUNIT_CASE(dcp_syslog_transition_test),
	KUNIT_CASE(dcp_syslog_unknown_test),
	KUNIT_CASE(dcp_syslog_routine_test),
	{}
};

static struct kunit_suite dcp_syslog_suite = {
	.name = "apple-dcp-syslog",
	.test_cases = dcp_syslog_cases,
};

kunit_test_suite(dcp_syslog_suite);

MODULE_LICENSE("Dual MIT/GPL");
MODULE_DESCRIPTION("Apple DCP firmware syslog policy tests");
