/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/* Copyright 2026 Ryan Murray */

#ifndef __APPLE_DCP_SYSLOG_H__
#define __APPLE_DCP_SYSLOG_H__

#include <linux/string.h>
#include <linux/types.h>

/*
 * Routine H17P pipe transitions, including the deferred transition's start.
 * Match the entire record: an error mentioning the same function must remain
 * visible. Unknown contexts, states and trailing diagnostics stay at info.
 */
static inline bool dcp_h17p_syslog_is_debug(const char *context, const char *message)
{
	static const char deferred_4_1[] =
		"ready_for_run_mode_change: initiating deferred run mode change: 4 -> 1";
	static const char deferred_2_4[] =
		"ready_for_run_mode_change: initiating deferred run mode change: 2 -> 4";

	if (!strcmp(context, "UPPipeDCP_H17P.cpp:2096"))
		return !strcmp(message, "set_run_mode_safe: deferring: 4 -> 1") ||
		       !strcmp(message, "set_run_mode_safe: deferring: 2 -> 4");
	if (!strcmp(context, "UPPipeDCP_H17P.cpp:2014"))
		return !strcmp(message, deferred_4_1) || !strcmp(message, deferred_2_4);
	/*
	 * The 27.x panel temperature monitor (IOMFBTemperatureMonitorContext_v4)
	 * reads its sensor keys from the SMC once a second and falls back to the
	 * default 2D virtual temperature grid while TAOC holds the SMC's -127.0
	 * "no sample" sentinel (the AOP feeds TAOC/TAOJ/TAOP in macOS; nothing
	 * does under Linux).  Match the exact record so another sensor or value
	 * stays visible.
	 */
	if (!strcmp(context, "itorContext_v4.cpp:1324"))
		return !strcmp(message, "SMC sensor TAOC is an invalid temp -127.0, "
					"using 2DVT fallback values");
	/*
	 * After a firmware-driven sleep the panel's IR-drop compensation block
	 * has no device data until its tables are loaded, which nothing does
	 * under Linux, and the firmware logs this pair for every frame. Match
	 * the exact records so another refresh-rate mode stays visible.
	 */
	if (!strcmp(context, "PBlock_IRDC_v10.cpp:781"))
		return !strcmp(message, "IRDC: current_rr_mode=0");
	if (!strcmp(context, "PBlock_IRDC_v10.cpp:825"))
		return !strcmp(message, "IRDC Device data not valid for media RR mode 0");
	return false;
}

static inline bool dcp_syslog_is_digits(const char *s)
{
	if (!*s)
		return false;
	for (; *s; s++) {
		if (*s < '0' || *s > '9')
			return false;
	}
	return true;
}

static inline bool dcp_syslog_is_hex(const char *s)
{
	if (strncmp(s, "0x", 2) != 0 || !s[2])
		return false;
	for (s += 2; *s; s++) {
		if (!((*s >= '0' && *s <= '9') ||
		      (*s >= 'a' && *s <= 'f') ||
		      (*s >= 'A' && *s <= 'F')))
			return false;
	}
	return true;
}

static inline bool dcp_syslog_ctx_is(const char *ctx, const char *file)
{
	size_t len = strlen(file);

	return !strncmp(ctx, file, len) && ctx[len] == ':' &&
	       dcp_syslog_is_digits(ctx + len + 1);
}

static inline const char *dcp_syslog_after(const char *s, const char *pfx)
{
	size_t len = strlen(pfx);

	return !strncmp(s, pfx, len) ? s + len : NULL;
}

static inline char dcp_syslog_tolower(char c)
{
	return (c >= 'A' && c <= 'Z') ? (char)(c + ('a' - 'A')) : c;
}

static inline bool dcp_syslog_contains_ci(const char *haystack,
					  const char *needle)
{
	size_t nlen = strlen(needle);
	const char *p;

	if (!nlen)
		return true;
	for (p = haystack; *p; p++) {
		size_t i;

		for (i = 0; i < nlen && p[i]; i++) {
			if (dcp_syslog_tolower(p[i]) != needle[i])
				break;
		}
		if (i == nlen)
			return true;
	}
	return false;
}

static inline bool dcp_syslog_ctx_is_uppipe(const char *ctx)
{
	const char *colon;
	const char *h17p;

	colon = strchr(ctx, ':');
	if (!colon || colon < ctx + 4 || strncmp(colon - 4, ".cpp", 4))
		return false;
	/* H17P transitions keep their exact line-number policy above. */
	h17p = strstr(ctx, "_H17P.cpp:");
	if (h17p && h17p < colon)
		return false;
	if (!dcp_syslog_after(ctx, "UPPipeDCP_") &&
	    !dcp_syslog_after(ctx, "PPipeDCP_") &&
	    !dcp_syslog_after(ctx, "PipeDCP_") &&
	    !dcp_syslog_after(ctx, "ipeDCP_") &&
	    !dcp_syslog_after(ctx, "peDCP_"))
		return false;
	return dcp_syslog_is_digits(colon + 1);
}

static inline bool dcp_syslog_ctx_is_config(const char *ctx)
{
	const char *colon = strchr(ctx, ':');
	const char *cfg;

	if (!colon || colon < ctx + 4 || strncmp(colon - 4, ".cpp", 4))
		return false;
	cfg = strstr(ctx, "_Config_");
	if (!cfg || cfg >= colon)
		return false;
	return dcp_syslog_is_digits(colon + 1);
}

static inline bool dcp_syslog_has_prefix(const char *s, const char *pfx)
{
	return dcp_syslog_after(s, pfx) != NULL;
}

static inline bool dcp_syslog_has_fault_word(const char *s)
{
	return dcp_syslog_contains_ci(s, "fail") ||
	       dcp_syslog_contains_ci(s, "error") ||
	       dcp_syslog_contains_ci(s, "timeout") ||
	       dcp_syslog_contains_ci(s, "timed out") ||
	       dcp_syslog_contains_ci(s, "fault") ||
	       dcp_syslog_contains_ci(s, "violation") ||
	       dcp_syslog_contains_ci(s, "invalid") ||
	       dcp_syslog_contains_ci(s, "panic") ||
	       dcp_syslog_contains_ci(s, "abort") ||
	       dcp_syslog_contains_ci(s, "assert") ||
	       dcp_syslog_contains_ci(s, "warn") ||
	       dcp_syslog_contains_ci(s, "bug") ||
	       dcp_syslog_contains_ci(s, " unable") ||
	       dcp_syslog_has_prefix(s, "unable") ||
	       dcp_syslog_has_prefix(s, "Unable") ||
	       dcp_syslog_contains_ci(s, "cannot");
}

/*
 * Routine DCP boot, modeset, power-transition, and brightness records emitted
 * across Apple Silicon DCP firmware generations. Errors, faults, and unknown
 * contexts stay at info.
 */
static inline bool dcp_routine_syslog_is_debug(const char *context,
					       const char *message)
{
	const char *rest;

	if (dcp_syslog_ctx_is(context, "ap_link.c")) {
		if (dcp_syslog_has_fault_word(message))
			return false;
		return dcp_syslog_has_prefix(message, "ap_link: IOMFB: DCP heap size: 0x") ||
		       dcp_syslog_has_prefix(message, "shared memory dva: 0x");
	}

	if (dcp_syslog_ctx_is(context, "nifiedPipeline.cpp") ||
	    dcp_syslog_ctx_is(context, "ifiedPipeline.cpp")) {
		if (!strcmp(message, "virtual bool UnifiedPipeline::start_ios_gated(): Created AP Services") ||
		    !strcmp(message, "virtual bool UnifiedPipeline::start_ios_gated(): Flushed RTPs") ||
		    !strcmp(message, "start_ios_gated: trigger pending HPD notification") ||
		    !strcmp(message, "IOMFB: Could not find Product service") ||
		    !strcmp(message, "IOMFB: Could not find Backlight service") ||
		    !strcmp(message, "IOMFB: Could not find nvram service") ||
		    !strcmp(message, "HPD not present, skipping mode export") ||
		    !strcmp(message, "Found AFK dict") ||
		    !strcmp(message, "Didnt find export_uuid") ||
		    !strcmp(message, "IOMFB UUID Exporting UUID :0 , uuid_override : 0") ||
		    !strcmp(message, "set_device_enabled_gated: current state: 1, requested state: 0") ||
		    !strcmp(message, "set_device_enabled_gated: current state: 1, requested state: 1") ||
		    !strcmp(message, "set_device_enabled_gated: current state: 0, requested state: 1") ||
		    !strcmp(message, "set_device_enabled_gated: current state: 0, requested state: 0") ||
		    !strcmp(message, "IOMFB: power on -> off vmaod 0 aot 0") ||
		    !strcmp(message, "get_max_bandwidth: timing NULL. linetime not populated, so API data will be discarded by CA"))
			return true;
		if (dcp_syslog_has_fault_word(message))
			return false;
		return (dcp_syslog_has_prefix(message, "hard_power_state ") &&
			strstr(message, "fTimingsUpdatePowerState")) ||
		       dcp_syslog_has_prefix(message, "set_digital_out_mode: Modeset requested for colorID: ") ||
		       dcp_syslog_has_prefix(message, "Already set to timingID: ") ||
		       dcp_syslog_has_prefix(message, "send_brightness: dbv: ");
	}

	if (dcp_syslog_ctx_is(context, "FramebufferDCP.cpp"))
		return !strcmp(message, "virtual void IOMobileFramebuffer::hotPlug_notify(uint64_t)") ||
		       !strcmp(message, "clamshell value is 0") ||
		       !strcmp(message, "clamshell value is 1");

	if (dcp_syslog_ctx_is(context, "oInterfaceIOAV.cpp"))
		return !strcmp(message, "shutdown_link_gated");

	if (dcp_syslog_ctx_is(context, "ableCompensator.cpp")) {
		if (!strcmp(message, "IOMFB setup_table: Could not find table 'display-backlight-compensation-v1' in registry. Using default table."))
			return true;
		if (dcp_syslog_has_fault_word(message))
			return false;
		return dcp_syslog_has_prefix(message, "initial_guess: temperature from SMC not set, using PMU temperature as initial guess: ") ||
		       dcp_syslog_has_prefix(message, "initial_guess: 2D temperature from SMC not set, using PMU temperature as initial guess: ");
	}

	if (dcp_syslog_ctx_is(context, "M3Hal_v1.cpp") ||
	    dcp_syslog_ctx_is(context, "MxHal_v1.cpp")) {
		rest = dcp_syslog_after(message, "IOMFB: load APT M3 DMem : size ");
		if (rest)
			return dcp_syslog_is_hex(rest);
		rest = dcp_syslog_after(message, "IOMFB: load APT M3 IMem : size ");
		if (rest)
			return dcp_syslog_is_hex(rest);
		return false;
	}

	if (dcp_syslog_ctx_is(context, "UPTSQManager.cpp"))
		return !strcmp(message, "IOMFB: switch to normal mode succeeded") ||
		       !strcmp(message, "IOMFB: clearing M3 reset");

	if (dcp_syslog_ctx_is(context, "UPTSQ_Hal_v1.cpp")) {
		rest = dcp_syslog_after(message, "IOMFB: timebase_offset = ");
		return rest && dcp_syslog_is_digits(rest);
	}

	if (dcp_syslog_ctx_is(context, "UPPipe.cpp"))
		return !strcmp(message, "DynamicSDP IOMFB: get_dptx_sdp_base_wrapper: Enabling Dynamic SDP allocation.");

	if (dcp_syslog_ctx_is(context, "common_afk.cpp"))
		return !strcmp(message, "IOMFB: DPTX Generic SDP base index missing");

	if (dcp_syslog_ctx_is(context, "pmgr_t8132.cpp")) {
		rest = dcp_syslog_after(message,
					"RTKPMGR_platform_get_device_id A0 workaround removed! curr device_id: ");
		if (rest)
			return dcp_syslog_is_digits(rest);
		rest = dcp_syslog_after(message,
					"RTKPMGR_platform_get_device_id A0 workaround removed! new device_id: ");
		return rest && dcp_syslog_is_digits(rest);
	}

	if (dcp_syslog_ctx_is_config(context))
		return !dcp_syslog_has_fault_word(message) &&
		       dcp_syslog_has_prefix(message, "program_frame_size: pixel_clock ");

	if (dcp_syslog_ctx_is_uppipe(context)) {
		if (!message[0] ||
		    !strcmp(message, "set_run_mode_safe: no need to defer: 1 -> 0") ||
		    !strcmp(message, "set_run_mode_safe: no need to defer: 2 -> 1") ||
		    !strcmp(message, "set_run_mode_safe: deferring: 2 -> 4") ||
		    !strcmp(message, "set_run_mode_safe: deferring: 4 -> 1") ||
		    !strcmp(message, "IOMFB updateFrequencies: minimum-frequency property not found, using getClockFrequency(0) instead.") ||
		    !strcmp(message, "IOMFB setup_video_limits called on secondary display with no timing set") ||
		    !strcmp(message, "Lower vid clock to 24Mhz") ||
		    !strcmp(message, "ERB:Early release buffer NOT enabled") ||
		    !strcmp(message, "ERB: Early release buffer feature not recommended, check timings for the platform"))
			return true;
		rest = dcp_syslog_after(message,
					"IOMFB updateFrequencies getClockFrequency returned pixelClock = ");
		if (rest)
			return dcp_syslog_is_digits(rest);
		rest = dcp_syslog_after(message, "brightness_changed: brightness value: ");
		if (rest)
			return dcp_syslog_is_digits(rest);
		rest = dcp_syslog_after(message, "IOMFB: _rt_bandwidth_pmc_bw_map physical address ");
		if (rest)
			return dcp_syslog_is_hex(rest);
		if (dcp_syslog_has_fault_word(message))
			return false;
		return (dcp_syslog_has_prefix(message, "virtual IOMFBStatus IOMFB::UPPipeDCP_") &&
			strstr(message, ": initiating deferred run mode ch")) ||
		       dcp_syslog_has_prefix(message, "set_disp_perf_state: video_clock = ") ||
		       dcp_syslog_has_prefix(message, "set_disp_perf_state: Call config_disp_perf_state :: Disp_Index = ") ||
		       dcp_syslog_has_prefix(message, "DynamicSDP: initialize_SDP ") ||
		       dcp_syslog_has_prefix(message, "initialize_SDP: DynamicSDP Base SDP Index = ") ||
		       dcp_syslog_has_prefix(message, "IOMFB Int RTBandwidth: program_M3_rt_config: Using Dashboard ") ||
		       (dcp_syslog_has_prefix(message, "bool IOMFB::UPPipeDCP_") &&
			strstr(message, "::init_m3_timing_parameters(): ")) ||
		       dcp_syslog_has_prefix(message, "ERB: line duration(nclks) is ") ||
		       dcp_syslog_has_prefix(message, "ERB: display lead time is ") ||
		       dcp_syslog_has_prefix(message, "ERB: total_nclks = ") ||
		       dcp_syslog_has_prefix(message, "ERB: vbi_pulse is ") ||
		       dcp_syslog_has_prefix(message, "ERB: LCD: vbi_pulse is ") ||
		       dcp_syslog_has_prefix(message, "ERB: TSQ is not in VBlank ");
	}

	return false;
}

#endif /* __APPLE_DCP_SYSLOG_H__ */
