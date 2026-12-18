/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * Firmware 27 (T6050) display sleep: a reversible prepare at the system suspend, then the
 * firmware's polled stop from the sleep's last steps, after SEP's request.
 */
#if IS_ENABLED(CONFIG_APPLE_SOC_SLEEP)
#include "dcp-v27-sleep-contract.h"
#include <linux/soc/apple/dcp-v27-sleep.h>
static const u8 v27_sleep_endpoints[] = {
	0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x28,
	0x29, 0x2a, 0x2b, 0x2c, 0x2d, 0x31,
};
enum v27_phase { V27_LIVE, V27_PREPARED, V27_ARMED, V27_STOPPED, V27_FAILED };
/*
 * The sequence as it ships, from its bring-up switches (no longer parameters):
 * - v27_two_stage: the panel's soft power state off before the hard one, on
 *   after it (macOS's display stage).
 * - v27_soft_first: the display's soft off (display stage, plain A484) before
 *   the hard off, as macOS's display sleep.
 * - v27_lit_delay_ms: no pause between the hard power-on and the display
 *   stage (macOS waits there only in a dark wake).
 * - v27_a115: A489 before and A115 after each flags-form A484, as macOS.
 * - v27_ext_a442: an external processor's A442 on the out-of-band context
 *   right behind A489, as macOS.
 * - v27_ext_cycles: an external processor is stopped and restarted after
 *   each A500 (once, as macOS's full wake).
 * - v27_ext_rounds: an external processor's sessions closed and opened again
 *   after each A500, as macOS.
 * - v27_session_rounds: macOS's session rounds, closed in the dark wake, open
 *   and closed around each display-stage call.
 * - v27_cycle_power: each DCP stop/restart also turns the DCP's DART streams
 *   and the internal display's domain off and on, as macOS.
 * - v27_rtkit_cycles: one DCP stop/restart cycle, after the first A500, the
 *   hard power-on, display stage and plain power-on then back to back in
 *   that session (macOS's full wake). 2 and 3 (macOS's dark-to-lit wake
 *   forms) are not used.
 * - v27_cycle_hold_ms: the least time the display's domain stays off in a
 *   DCP cycle (macOS: about 10 ms).
 * - v27_cycle_pmc: the display PMC handshake before each DCP cycle's power
 *   off and after its power on, as macOS.
 * - v27_cycle_disp_rewrite: after each DCP cycle's power on, the display
 *   pipe DART's Linux-owned streams written back (the scanout stream does
 *   not survive the power cycle).
 */
static const bool v27_two_stage = true;
static const bool v27_soft_first = true;
static const unsigned int v27_lit_delay_ms;
static const bool v27_a115 = true;
static const bool v27_ext_a442 = true;
static const bool v27_ext_cycles = true;
static const bool v27_ext_rounds = true;
static const bool v27_session_rounds = true;
static const bool v27_cycle_power = true;
static const unsigned int v27_rtkit_cycles = 1;
static const unsigned int v27_cycle_hold_ms = 12;
static const bool v27_cycle_pmc = true;
static const bool v27_cycle_disp_rewrite = true;

/* The display PMC words in disp-4 that macOS writes around each DCP power cycle. */
/*
 * The display PMC handshake is serialized with external display PMC updates
 * inside drivers/soc/apple/sleep.c (apple_sleep_m5_display_pmc()).
 */

static void dcp_v27_sessions(struct apple_dcp *dcp, bool open);
static bool dcp_v27_external(struct apple_dcp *dcp);
static int dcp_v27_ext_idle_cycle(struct apple_dcp *dcp);
static int dcp_v27_rtkit_cycle(struct apple_dcp *dcp, unsigned int pause_ms);

/* The wake's mode set waits for these two reports: none from before the power-on counts. */
static void dcp_v27_wake_expect(struct apple_dcp *dcp)
{
	reinit_completion(&dcp->v27_wake_video);
	reinit_completion(&dcp->v27_wake_hotplug);
}

/*
 * The calls made before A484's plain form in either direction, at the wake and at the display's
 * sleep: A414, A489, A489, A487, A489, A412. At the wake each is followed by A500's wake form, at
 * the display's sleep none is. Their arguments come from the DT; their replies are not needed.
 */
static void dcp_v27_display_stage(struct apple_dcp *dcp, bool a500, bool rounds, bool cycle)
{
	u8 args[IOMFB_V27_STAGE_ARGS];
	const struct {
		char tag[4] __nonstring;
		u8 in, out;
		const u8 *data;
	} seq[] = {
		{ "A414", 8, 8, args },
		{ "A489", 0, 4, NULL },
		{ "A489", 0, 4, NULL },
		{ "A487", 4, 0, args + 8 },
		{ "A489", 0, 4, NULL },
		{ "A412", 0, 4, NULL },
	};
	unsigned int i;
	int ret;

	if (iomfb_v27_display_args(dcp, true, args))
		return;
	for (i = 0; i < ARRAY_SIZE(seq); i++) {
		/* macOS's wake: every endpoint's session open around each call, closed after its A500 */
		if (rounds && !cycle)
			dcp_v27_sessions(dcp, true);
		ret = iomfb_v27_sleep_call(dcp, seq[i].tag, seq[i].data, seq[i].in, seq[i].out);
		if (ret)
			dev_warn(dcp->dev, "V27 display stage: %.4s: %d\n", seq[i].tag, ret);
		if (a500)
			iomfb_v27_sleep_rpc(dcp, true, true);
		/* And its own DCP stop/restart after each call; the next call runs in a fresh session */
		if (cycle)
			dcp_v27_rtkit_cycle(dcp, 0);
		else if (rounds)
			dcp_v27_sessions(dcp, false);
	}
}
struct dcp_v27_sleep {
	struct apple_dcp *dcp;
	struct device *scanout;
	struct apple_rtkit_v27_scope *rx;
	struct apple_dart_v27_lease *firmware, *display;
	enum v27_phase phase;
	unsigned long closed;
	bool workers_disabled, paused, power_off, registered, restore_on, soft_off;
	bool cycle_failed;	/* a DCP cycle failed this wake: no more cycles until the next one */
	bool display_early;	/* the display DART's lease taken and stopped at the prepare */
	/* External: the wake's two calls are owed; the pipe state the driver tracked before. */
	bool ext_wake, ext_pipe;
	/* External: already stopped and powered off from failed runtime idle wake. */
	bool ext_failed_dark;
	/* External: cleanly powered off by runtime V27 idle gating; stays dark across sleep. */
	bool ext_idle_dark;
	/* External: a dark wake skipped the wake's replug; the next resume, or the sleep's end, owes it. */
	bool ext_dark_owed;
	/* External: the queue of the calls that follow an interface's opening. */
	struct workqueue_struct *ext_wq;
	bool ext_wq_owned;
	/* A released display's return is reported on the console. */
	struct delayed_work ext_watch;
	bool ext_watch_ready, ext_torn;
	/* The released display was the fixed HDMI output's: its watch reads that connector. */
	bool ext_hdmi;
	unsigned int ext_polls;
	ktime_t ext_resumed;
	/* The sleep step's calls, each with its result and time, for one line. */
	char steps[224];
	unsigned int steps_len;
	ktime_t steps_start;
	int stop_error, recovery_error;
	u64 attempt;
};
/* The display's own power state moves too, when the DT describes its calls. */
static bool dcp_v27_two_stage(struct dcp_v27_sleep *s)
{
	return s->restore_on && v27_two_stage && iomfb_v27_display_described(s->dcp);
}
/* Every V27 endpoint's session open (code 4) or closed (code 2), in firmware order. */
static int dcp_v27_sessions_checked(struct apple_dcp *dcp, bool open)
{
	struct dcp_v27_sleep *s = dcp->sleep_v27;
	unsigned int i, n = ARRAY_SIZE(v27_sleep_endpoints);
	int ret, first_err = 0;

	KUNIT_STATIC_STUB_REDIRECT(dcp_v27_sessions_checked, dcp, open);

	if (!s)
		return -ENODEV;
	for (i = 0; i < n; i++) {
		unsigned int j = open ? i : n - 1 - i;
		struct apple_dcp_afkep *ep = dcp->sleep_v27_ep[v27_sleep_endpoints[j] - 0x20];
		int check;

		if (!!(s->closed & BIT(j)) != open)
			continue;
		if (ep)
			read_poll_timeout(afk_v27_sleep_check, check, check != -EBUSY, 1000,
					  100 * USEC_PER_MSEC, false, ep);
		ret = afk_v27_sleep_control(ep, open);
		if (ret) {
			dev_warn_ratelimited(dcp->dev, "V27 wake: session %02x %s: %d\n",
					     v27_sleep_endpoints[j], open ? "open" : "close", ret);
			if (!first_err)
				first_err = ret;
			continue;
		}
		if (open)
			s->closed &= ~BIT(j);
		else
			s->closed |= BIT(j);
	}
	return first_err;
}

static void dcp_v27_sessions(struct apple_dcp *dcp, bool open)
{
	dcp_v27_sessions_checked(dcp, open);
}

/*
 * macOS's display PMC handshake around each DCP power cycle (every cycle, on the DCP's
 * thread): before the power off, bit 0 cleared at +0x108028 and +0x108020, then the request word
 * written with bit 2 cleared and bit 10 set; after the power on, both bits set again and the request
 * word given bit 2 back. Each request is polled until its status reads 0xf.
 */
static int dcp_v27_cycle_pmc(struct apple_dcp *dcp, bool on)
{
	int ret = apple_sleep_m5_display_pmc(dcp->dev, on);

	if (ret)
		dev_warn(dcp->dev, "V27 wake: RTKit cycle: PMC %s: %d\n",
			 on ? "on" : "off", ret);
	return ret;
}

/* An external processor's time off before the one retry of a restart that got no HELLO. */
#define V27_EXT_RETRY_MS	20

/*
 * An external processor's power words and PMC bits around its stop, as macOS's. The display
 * pipe DART's own streams are remembered before the words go off and written back after they
 * come on, as around the internal processor's cycle.
 */
static int dcp_v27_ext_power(struct apple_dcp *dcp, bool on)
{
	int ret;

	if (!on && v27_cycle_disp_rewrite && dcp->s2r_disp_dart) {
		ret = apple_dart_m5_display_snapshot(dcp->s2r_disp_dart);
		if (ret < 0) {
			dev_warn(dcp->dev, "V27 wake: RTKit cycle: external display DART snapshot %d\n",
				 ret);
			return ret;
		}
	}
	ret = apple_sleep_m5_dispext_power(dcp->dev, on);
	if (ret) {
		dev_warn(dcp->dev, "V27 wake: RTKit cycle: external power %s %d\n",
			 on ? "on" : "off", ret);
		return ret;
	}
	if (on && v27_cycle_disp_rewrite && dcp->s2r_disp_dart) {
		ret = apple_dart_m5_display_rewrite(dcp->s2r_disp_dart);
		if (ret) {
			dev_warn(dcp->dev, "V27 wake: RTKit cycle: external display DART rewrite %d\n",
				 ret);
			return ret;
		}
	}
	return 0;
}

/*
 * Whether an external processor can be stopped and started again: its power cycle is on and its
 * DART is found. Checked before anything is stopped: without the power cycle a stopped processor
 * gives no HELLO.
 */
static int dcp_v27_ext_cycle_ready(struct apple_dcp *dcp)
{
	if (!v27_cycle_power)
		return -ENODEV;
	if (!dcp->s2r_dcp_dart)
		dcp_s2r_find_darts(dcp);
	return dcp->s2r_dcp_dart ? 0 : -ENODEV;
}

/*
 * A restart with the secure port (firmware 27.2), as dcp_s2r_warm_restart() does it: the
 * port restarted before RUN, mapped between the main mailbox's IOP report and its AP on, then on.
 */
static int dcp_v27_warm_restart(struct apple_dcp *dcp, bool strict)
{
	int ret;

	if (dcp->secure_rtk && dcp->secure_answered) {
		dcp_secure_poll_stop(dcp);
		ret = apple_rtkit_port_restart(dcp->secure_rtk);
		if (ret)
			dev_warn(dcp->dev, "V27 wake: secure port restart: %d\n", ret);
	}
	iomfb_v27_idle_cache_reset(dcp);
	iomfb_opaque_x_restarted(dcp);
	return strict ? apple_rtkit_warm_restart_strict(dcp->rtk) :
			apple_rtkit_warm_restart_stopped(dcp->rtk);
}

static int dcp_v27_boot(struct apple_dcp *dcp)
{
	bool secure = dcp->secure_rtk && dcp->secure_answered;
	int ret;

	ret = apple_rtkit_boot_with(dcp->rtk, secure ? dcp_secure_port_map : NULL, dcp);
	if (ret || !secure)
		return ret;
	ret = dcp->secure_map_ret ?: apple_rtkit_port_on(dcp->secure_rtk, DCP_SECURE_TIMEOUT_MS);
	if (ret)
		dev_warn(dcp->dev, "V27 wake: secure port map %d (%lld us), on %d\n",
			 dcp->secure_map_ret, dcp->secure_map_us, ret);
	else
		dcp_secure_poll_start(dcp);
	return 0;
}

/*
 * macOS's DCP stop/restart between its wake steps: sessions closed, AP and IOP
 * idle, IDLE_DONE, receive off, CPU_CONTROL RUN off; dart-dcp stopped, the display's domain off and,
 * at least v27_cycle_hold_ms later, on; dart-dcp started, receive on, RUN on, HELLO, EPMAP, IOP and
 * AP on, sessions open. A failure is logged; the wake goes on.
 */
static int dcp_v27_rtkit_cycle(struct apple_dcp *dcp, unsigned int pause_ms)
{
	struct dcp_v27_sleep *s = dcp->sleep_v27;
	bool powered_off = false, dart_stopped = false, ext = dcp_v27_external(dcp);
	u32 status, run_status = 0;
	int ret;

	/*
	 * A cancelled suspend must keep the inherited firmware session running, unless the
	 * processor already took its sleep step: that session neither reports a display plugged
	 * again nor completes the panel's power-on until it is restarted, as after a real wake.
	 */
	if (!pm_resume_via_firmware() && !(s && s->phase == V27_PREPARED))
		return -EPERM;
	if (s && s->cycle_failed)
		return -ECANCELED;
	dcp_v27_sessions(dcp, false);
	/* With a secure port: the IOP idle is taken only after the port's AP idle */
	if (dcp->secure_rtk && dcp->secure_answered)
		ret = apple_rtkit_idle_strict_with(dcp->rtk, dcp_secure_port_idle_strict, dcp);
	else
		ret = apple_rtkit_idle_strict(dcp->rtk);
	if (ret) {
		dev_warn(dcp->dev, "V27 wake: RTKit cycle: idle %d\n", ret);
		dcp_v27_sessions(dcp, true);
		return ret;
	}
	ret = readl_poll_timeout(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_STATUS, status,
		(status & (APPLE_DCP_COPROC_CPU_STATUS_IDLE | APPLE_DCP_COPROC_CPU_STATUS_STOPPED)) ==
		(APPLE_DCP_COPROC_CPU_STATUS_IDLE | APPLE_DCP_COPROC_CPU_STATUS_STOPPED), 10, 5000);
	if (ret)
		dev_warn(dcp->dev, "V27 wake: RTKit cycle: CPU status %#x\n", status);
	/* The receive side off (I2A_CTRL bit 0) before RUN off; the warm restart turns it on again */
	apple_rtkit_set_recv_enabled(dcp->rtk, false);
	dcp_s2r_cpu_stop(dcp);
	/* dart-dcp's streams 23 and 24 off right after RUN off, then the domain's words off */
	if (v27_cycle_power) {
		if (!dcp->s2r_dcp_dart)
			dcp_s2r_find_darts(dcp);
		/* The DART's stop writes, while dart-dcp is still powered */
		ret = dcp->s2r_dcp_dart ?
			apple_dart_m5_display_cycle(dcp->s2r_dcp_dart, false) : -ENODEV;
		if (!ret || ret == -ETIMEDOUT)
			dart_stopped = true;
		if (ret) {
			/* Never power the domain off under a live DART */
			dev_warn(dcp->dev, "V27 wake: RTKit cycle: DART stop %d; no power cycle\n", ret);
		} else if (ext) {
			/*
			 * Every external processor's stop, as macOS's: its DART as the internal one's,
			 * then its two PMC bits and its CPU, FE and SYS words off.
			 */
			ret = dcp_v27_ext_power(dcp, false);
			if (!ret) {
				powered_off = true;
			} else if (ret != -ENODEV && ret != -ENOMEM) {
				if (s)
					s->cycle_failed = true;
				return ret;
			}
		} else {
			/* The PMC handshake between the DART stop and the power words */
			if (v27_cycle_pmc)
				dcp_v27_cycle_pmc(dcp, false);
			ret = apple_sleep_m5_display_power(false);
			if (ret)
				dev_warn(dcp->dev, "V27 wake: RTKit cycle: display power off %d\n", ret);
			powered_off = true;
		}
	}
	/* The domain stays off for a while, as macOS's: with no time off there is no HELLO */
	if (powered_off)
		pause_ms = max(pause_ms, v27_cycle_hold_ms);
	if (pause_ms)
		msleep(min(pause_ms, 10000U));
	/* The words on, then the streams on again just before RUN on */
	if (powered_off) {
		if (ext) {
			/* SYS, FE and CPU on, the two PMC bits, then the DART and RUN */
			ret = dcp_v27_ext_power(dcp, true);
			if (ret) {
				if (s)
					s->cycle_failed = true;
				return ret;
			}
		} else {
			ret = apple_sleep_m5_display_power(true);
			if (ret)
				dev_warn(dcp->dev, "V27 wake: RTKit cycle: display power on %d\n", ret);
			/* The PMC handshake after DISP_CPU's AUTO_ENABLE, before the DART start */
			if (v27_cycle_pmc)
				dcp_v27_cycle_pmc(dcp, true);
		}
	}
	if (dart_stopped) {
		ret = dcp->s2r_dcp_dart ?
			apple_dart_m5_display_cycle(dcp->s2r_dcp_dart, true) : -ENODEV;
		if (ret) {
			dev_warn(dcp->dev, "V27 wake: RTKit cycle: DART start %d\n", ret);
			if (ext) {
				if (s)
					s->cycle_failed = true;
				return ret;
			}
		}
	}
	if (powered_off) {
		/*
		 * The display pipe DART keeps its firmware-locked streams through the power
		 * cycle but loses the Linux-owned scanout stream (SID 0: CTE invalid at the first scanout).
		 */
		/* An external processor's was written back with its power words. */
		if (v27_cycle_disp_rewrite && !ext) {
			ret = dcp->s2r_disp_dart ?
				apple_dart_m5_display_rewrite(dcp->s2r_disp_dart) :
				-ENODEV;
			if (ret)
				dev_warn(dcp->dev, "V27 wake: RTKit cycle: display DART rewrite %d\n", ret);
		}
	}
	ret = dcp_v27_warm_restart(dcp, true);
	if (!ret) {
		writel(readl(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL) |
		       APPLE_DCP_COPROC_CPU_CONTROL_RUN, dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL);
		run_status = readl(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_STATUS);
		ret = dcp_v27_boot(dcp);
	}
	/*
	 * An external processor that did not start is not left down: its DART, power words and
	 * RUN bit once more, with a longer time off, before it is given up.
	 */
	if (ret && ext && powered_off) {
		bool retry_dart_stopped = false;
		int stop_ret;

		dev_warn(dcp->dev, "V27 wake: RTKit cycle: restart %d (CPU status %#x at RUN); once more with %u ms off\n",
			 ret, run_status, V27_EXT_RETRY_MS);
		apple_rtkit_set_recv_enabled(dcp->rtk, false);
		dcp_s2r_cpu_stop(dcp);
		stop_ret = dcp->s2r_dcp_dart ?
			   apple_dart_m5_display_cycle(dcp->s2r_dcp_dart, false) : -ENODEV;
		if (!stop_ret || stop_ret == -ETIMEDOUT)
			retry_dart_stopped = true;
		if (stop_ret) {
			dev_warn(dcp->dev, "V27 wake: RTKit cycle retry: DART stop %d; no power cycle\n",
				 stop_ret);
			ret = stop_ret;
		} else {
			ret = dcp_v27_ext_power(dcp, false);
			if (!ret) {
				msleep(V27_EXT_RETRY_MS);
				ret = dcp_v27_ext_power(dcp, true);
			} else if (ret == -ENODEV || ret == -ENOMEM) {
				ret = 0;
			}
		}
		if (retry_dart_stopped && (!ret || stop_ret)) {
			int dart_ret = dcp->s2r_dcp_dart ?
				       apple_dart_m5_display_cycle(dcp->s2r_dcp_dart, true) :
				       -ENODEV;

			if (dart_ret) {
				dev_warn(dcp->dev, "V27 wake: RTKit cycle retry: DART start %d\n",
					 dart_ret);
				if (!ret)
					ret = dart_ret;
			}
		}
		if (!ret)
			ret = dcp_v27_warm_restart(dcp, false);
		if (!ret) {
			writel(readl(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL) |
			       APPLE_DCP_COPROC_CPU_CONTROL_RUN,
			       dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL);
			run_status = readl(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_STATUS);
			ret = dcp_v27_boot(dcp);
		}
	}
	if (ret) {
		dev_warn(dcp->dev, "V27 wake: RTKit cycle: restart %d (CPU status %#x at RUN)\n",
			 ret, run_status);
		if (s)
			s->cycle_failed = true;
	} else {
		dev_info(dcp->dev, "V27 wake: DCP stopped and restarted (CPU status %#x at RUN)\n",
			 run_status);
	}
	dcp_v27_sessions(dcp, true);
	return ret;
}

static bool dcp_v27_sleep_selected(struct apple_dcp *dcp)
{
	return apple_sleep_v27_late() && dcp->v27_sleep_transport &&
		dcp->hw.adopt_live_session && dcp->fw_compat == DCP_FIRMWARE_V_27_0 &&
		dcp->hw.iomfb_method_profile == DCP_IOMFB_METHODS_DEFAULT;
}

static bool dcp_v27_sleep_active(struct apple_dcp *dcp)
{
	return dcp->sleep_v27 && dcp->sleep_v27->phase != V27_LIVE;
}
static bool dcp_v27_external(struct apple_dcp *dcp)
{
	return dcp->hw.external_processor;
}
static void dcp_v27_sleep_invalidate(struct apple_dcp *dcp)
{
	apple_sleep_display_quiesced(dcp->dev, false);
	apple_sleep_v27_prepared(dcp->dev, false);
}

/* DCPEXT0..3, from the processors' DT index (the internal display's is 0). */
static unsigned int dcp_v27_ext_nr(struct apple_dcp *dcp)
{
	return dcp->index ? dcp->index - 1 : 0;
}

/* Notes a call of the sleep step, "name result@ms", and passes its result on. */
static int dcp_v27_step(struct dcp_v27_sleep *s, const char *what, int ret)
{
	if (s->steps_len < sizeof(s->steps) - 1)
		s->steps_len += scnprintf(s->steps + s->steps_len, sizeof(s->steps) - s->steps_len,
					  " %s %d@%lld", what, ret,
					  ktime_ms_delta(ktime_get(), s->steps_start));
	return ret;
}

/*
 * The firmware's plug of a display it then does not report holds the HPD low's answer for
 * its own wait on the DP device, 10 s; the call's usual 1 s wait gives up before it and
 * refuses the sleep.
 */
#define V27_EXT_WITHDRAW_MS	DCP_V27_EXT_WITHDRAW_MS

/*
 * An external display processor's display on a USB-C port goes before the sleep, as macOS
 * unplugs it from the firmware's side before its sleep calls: the same steps as a cable
 * pulled (the display and its audio, the link, HPD toward the firmware, the DP PHY, the
 * crossbar output). The processor then sleeps as an idle one. The port controller's state
 * brings the display back after the wake as a newly plugged one.
 *
 * Returns 1 if a display was released, 0 if there was none, or the error that refuses the
 * sleep.
 */
static int dcp_v27_ext_release(struct apple_dcp *dcp)
{
	struct apple_connector *con = READ_ONCE(dcp->typec_connector);
	struct drm_crtc_state *saved = NULL;
	char mode[24] = "off";
	s64 ms[2];
	int ret;

	if (dcp->crtc)
		saved = drm_atomic_get_new_crtc_state(
			dcp->crtc->base.dev->mode_config.suspend_state, &dcp->crtc->base);
	if (saved && saved->enable)
		scnprintf(mode, sizeof(mode), "%ux%u@%d", saved->mode.hdisplay,
			  saved->mode.vdisplay, drm_mode_vrefresh(&saved->mode));
	/*
	 * A lit display's HPD low is answered in a few ms. One the firmware has not reported
	 * since the last wake, whose port the watcher has not given up yet, is answered only
	 * after the firmware's own waits: the bound covers them.
	 */
	WRITE_ONCE(dcp->v27_hpd_low_ms, V27_EXT_WITHDRAW_MS);
	ret = dcp_fabric_sleep_release(dcp, ms);
	/* No USB-C route: the fixed HDMI output's display goes the same way. */
	if (!ret)
		ret = dcp_fabric_hdmi_sleep_release(dcp, ms);
	WRITE_ONCE(dcp->v27_hpd_low_ms, 0);
	if (ret)
		dev_info(dcp->dev, "ext %u: unplug: display, audio and HPD off in %lld ms, DP PHY and crossbar off in %lld ms: %d\n",
			 dcp_v27_ext_nr(dcp), ms[0], ms[1], ret);
	if (ret < 0) {
		dev_warn(dcp->dev, "ext %u: display not released for the sleep: %d\n",
			 dcp_v27_ext_nr(dcp), ret);
		return ret;
	}
	if (!ret)
		return 0;
	WRITE_ONCE(dcp->sleep_v27_torn, true);
	if (!con && READ_ONCE(dcp->sleep_v27_hdmi))
		con = dcp->fixed_connector;
	/* The mode is the saved state's: the console's, when the suspend switched to it. */
	dev_info(dcp->dev, "ext %u: sink torn down for the sleep (connector %s, saved mode %s)\n",
		 dcp_v27_ext_nr(dcp), con ? con->base.name : "none", mode);
	return 1;
}

/*
 * What the release leaves behind: the connectors' hotplug work, which makes its own calls to
 * the processor (the audio service, the port's release), the firmware's unplug notices and
 * their answers. Names what is still busy, or returns false.
 */
static bool dcp_v27_ext_busy(struct apple_dcp *dcp, char *what, size_t len)
{
	struct apple_connector *port = READ_ONCE(dcp->typec_connector);
	struct apple_connector *con = READ_ONCE(dcp->connector);
	unsigned int i;

	if ((port && work_busy(&port->hotplug_wq)) ||
	    (con && con != port && work_busy(&con->hotplug_wq))) {
		strscpy(what, "hotplug work", len);
		return true;
	}
#if IS_ENABLED(CONFIG_DRM_APPLE_CEC)
	if (dcp_cec_busy(dcp)) {
		strscpy(what, "CEC work", len);
		return true;
	}
#endif
	if (!apple_rtkit_v27_rx_drained(dcp->rtk)) {
		strscpy(what, "messages from the processor", len);
		return true;
	}
	for (i = 0; i < ARRAY_SIZE(v27_sleep_endpoints); i++) {
		struct apple_dcp_afkep *ep = READ_ONCE(dcp->sleep_v27_ep[v27_sleep_endpoints[i] - 0x20]);

		if (ep && afk_v27_sleep_check(ep) == -EBUSY) {
			scnprintf(what, len, "endpoint 0x%02x", v27_sleep_endpoints[i]);
			return true;
		}
	}
	return false;
}

/*
 * The sleep calls follow the unplug once everything it started has been answered, as
 * macOS's follow the last answered request of its unplug: no fixed pause, and not while
 * the hotplug work still talks to the processor. The limit only bounds a release that
 * never settles; the sleep is then refused and the display comes back.
 */
#define V27_EXT_QUIET_MS	1000
static int dcp_v27_ext_quiesce(struct apple_dcp *dcp)
{
	ktime_t start = ktime_get(), deadline = ktime_add_ms(start, V27_EXT_QUIET_MS);
	char what[32] = "";
	int ret;

	for (;;) {
		if (!dcp_v27_ext_busy(dcp, what, sizeof(what))) {
			ret = iomfb_queue_settle(dcp, msecs_to_jiffies(20));
			/* The queue's last callbacks may have queued work again. */
			if (!ret && !dcp_v27_ext_busy(dcp, what, sizeof(what)))
				break;
			if (ret == -EIO) {
				strscpy(what, "the processor has stopped", sizeof(what));
				goto busy;
			}
			if (ret)
				strscpy(what, "the IOMFB queue", sizeof(what));
		}
		if (ktime_after(ktime_get(), deadline)) {
			ret = -EBUSY;
			goto busy;
		}
		usleep_range(1000, 2000);
	}
	dev_info(dcp->dev, "ext %u: quiescent after %lld ms\n", dcp_v27_ext_nr(dcp),
		 ktime_ms_delta(ktime_get(), start));
	/* The firmware ends the AV and DP interfaces at the unplug: no wait for one that did not. */
	for (ret = 0x29; ret <= 0x2a; ret++) {
		unsigned int n = afk_v27_sleep_unanswered(READ_ONCE(dcp->sleep_v27_ep[ret - 0x20]));

		if (n)
			dev_warn(dcp->dev, "ext %u: endpoint 0x%02x: %u interface(s) with a call or an opening not answered at the sleep: skipped, not waited for\n",
				 dcp_v27_ext_nr(dcp), ret, n);
	}
	return 0;
busy:
	dev_warn(dcp->dev, "ext %u: not quiescent %lld ms after the release (%s): sleep refused\n",
		 dcp_v27_ext_nr(dcp), ktime_ms_delta(ktime_get(), start), what);
	return ret;
}

/*
 * After the wake, or a sleep given up: the wake's two calls to an external display
 * processor, A500's wake form and the power state with the sleep's flags, idle or not, as
 * macOS sends them. The flags move the firmware's hard power state; left off, a display
 * plugged in afterwards stays dark. The pipe state the driver tracks stays what it was: the
 * display's own power-on follows with the display.
 */
/* The key of an external processor's A442 at the wake. */
#define V27_EXT_A442_KEY	0x79

enum dcp_v27_ext_wake_mode {
	DCP_V27_EXT_WAKE_SYSTEM,
	DCP_V27_EXT_WAKE_IDLE,
	DCP_V27_EXT_WAKE_ROLLBACK,
};

/*
 * macOS ends a wake stage with A500's wake form and closes every session behind it; the next
 * stage opens them again. Returns the sessions left closed (none, if all went well).
 */
static unsigned long dcp_v27_ext_round(struct apple_dcp *dcp, enum dcp_v27_ext_wake_mode mode,
				       int *err_out)
{
	int err = 0;

	KUNIT_STATIC_STUB_REDIRECT(dcp_v27_ext_round, dcp, mode, err_out);

	if (mode == DCP_V27_EXT_WAKE_IDLE && v27_ext_cycles) {
		err = dcp_v27_ext_idle_cycle(dcp);
		if (err_out)
			*err_out = err;
		return dcp->sleep_v27->closed;
	}

	/*
	 * macOS also stops the processor between the stages: sessions closed, AP and IOP idle,
	 * RUN off and its DART's streams 23 and 24 off; then the streams and RUN on again and the
	 * sessions opened. Here with its DART, PMC bits and power words as there
	 * (dcp_v27_rtkit_cycle()), and without the pause.
	 */
	if (mode == DCP_V27_EXT_WAKE_SYSTEM &&
	    (pm_resume_via_firmware() || dcp->sleep_v27->phase == V27_PREPARED) &&
	    v27_ext_cycles) {
		int ret = dcp_v27_ext_cycle_ready(dcp);

		if (!ret) {
			ret = dcp_v27_rtkit_cycle(dcp, 0);
			dev_info(dcp->dev, "ext %u: stopped and restarted between the wake's stages: %d\n",
				 dcp_v27_ext_nr(dcp), ret);
			if (err_out)
				*err_out = ret;
			return dcp->sleep_v27->closed;
		}
		/* Not stopped at all: the sessions' round below, as with the switch off. */
		dev_warn(dcp->dev, "ext %u: not stopped between the wake's stages (%d: no DART, or no power cycle); its sessions closed and opened instead\n",
			 dcp_v27_ext_nr(dcp), ret);
	}
	if (!v27_ext_rounds)
		return 0;
	err = dcp_v27_sessions_checked(dcp, false);
	err = dcp_v27_sessions_checked(dcp, true) ?: err;
	if (err_out)
		*err_out = err;
	return dcp->sleep_v27->closed;
}

static bool dcp_v27_rtkit_live(struct apple_dcp *dcp)
{
	KUNIT_STATIC_STUB_REDIRECT(dcp_v27_rtkit_live, dcp);

	return dcp->rtk && apple_rtkit_v27_live(dcp->rtk);
}

static int dcp_v27_ext_wake_calls(struct dcp_v27_sleep *s, enum dcp_v27_ext_wake_mode mode)
{
	struct apple_dcp *dcp = s->dcp;
	bool strict = mode != DCP_V27_EXT_WAKE_SYSTEM;
	/* A442 only on a processor that had a display, as macOS: not on an idle one. */
	bool a442 = v27_a115 && v27_ext_a442 && s->ext_torn;
	int ret, a500, a489 = 0, a115 = 0;
	int round_err = 0;
	unsigned long round = 0;

	/*
	 * macOS full wake on an external processor: sessions open, A500,
	 * sessions closed and open again (restarting the processor once),
	 * A489 and (out of band) A442, the flagged A484, and A115.
	 */
	a500 = iomfb_v27_sleep_rpc(dcp, true, true);
	if (strict && a500)
		return a500;
	round = dcp_v27_ext_round(dcp, mode, &round_err);
	if (s->cycle_failed || (strict && (round_err || round)))
		return round_err ?: -EIO;
	/* A489 before and A115 after the flagged power call, as on every external processor. */
	if (a442)
		a489 = iomfb_v27_sleep_call_a442(dcp, "A489", 4, V27_EXT_A442_KEY);
	else if (v27_a115)
		a489 = iomfb_v27_sleep_call(dcp, "A489", NULL, 0, 4);
	ret = iomfb_v27_sleep_rpc(dcp, false, true);
	if (!ret && v27_a115)
		a115 = iomfb_v27_sleep_a115(dcp, true);
	WRITE_ONCE(dcp->pipe_enabled_h17p, s->ext_pipe);
	dev_dbg(dcp->dev, "ext %u: wake calls: A500 %d, sessions left closed %#lx, A489 %d, A442 %s, A484 %d, A115 %d\n",
		dcp_v27_ext_nr(dcp), a500, round, a489, a442 ? "sent" : "none", ret, a115);
	/* Answered with an error: nothing is outstanding, the processor is as before the call. */
	if (!strict && ret == -EREMOTEIO) {
		dev_warn(dcp->dev, "ext %u: the wake's power call was refused\n",
			 dcp_v27_ext_nr(dcp));
		ret = 0;
	}
	if (strict) {
		if (!ret && a500)
			ret = a500;
		if (!ret && a489)
			ret = a489;
		if (!ret && a115)
			ret = a115;
		if (!ret && round_err)
			ret = round_err;
		if (!ret && round)
			ret = -EIO;
		if (!ret && !dcp_v27_rtkit_live(dcp))
			ret = -EUCLEAN;
	}
	return ret;
}

/*
 * A released display that the firmware has not reported 20 s after the wake: its port, routed
 * again by the replug, is given up here, with time for the firmware's own waits, so that the
 * processor is an idle one at the next sleep: nothing is released then and no call to the
 * DPTX port is made. The next wake applies the port's state again.
 */
static void dcp_v27_ext_withdraw(struct apple_dcp *dcp)
{
	s64 ms[2];
	int ret;

	if (!t6050_ext_sleep || READ_ONCE(dcp->crashed) || READ_ONCE(dcp->sleep_v27_closed))
		return;
	WRITE_ONCE(dcp->v27_hpd_low_ms, V27_EXT_WITHDRAW_MS);
	ret = dcp_fabric_sleep_withdraw(dcp, ms);
	WRITE_ONCE(dcp->v27_hpd_low_ms, 0);
	if (ret > 0)
		dev_info(dcp->dev, "ext %u: port given up after the missing sink: display, audio and HPD off in %lld ms, DP PHY and crossbar off in %lld ms; idle for the next sleep\n",
			 dcp_v27_ext_nr(dcp), ms[0], ms[1]);
	else if (!ret)
		dev_info(dcp->dev, "ext %u: no route to give up after the missing sink; idle for the next sleep\n",
			 dcp_v27_ext_nr(dcp));
	else
		dev_warn(dcp->dev, "ext %u: port not given up after the missing sink: %d (display, audio and HPD %lld ms, DP PHY and crossbar %lld ms)\n",
			 dcp_v27_ext_nr(dcp), ret, ms[0], ms[1]);
}

/* Once a second after the resume, for 20 s: is the released display lit again? */
#define V27_EXT_WATCH_POLLS	20
static void dcp_v27_ext_watch(struct work_struct *work)
{
	struct dcp_v27_sleep *s = container_of(to_delayed_work(work), struct dcp_v27_sleep,
					       ext_watch);
	struct apple_dcp *dcp = s->dcp;
	struct apple_connector *con = s->ext_hdmi ? dcp->fixed_connector :
				      READ_ONCE(dcp->typec_connector);
	bool connected = con && READ_ONCE(con->connected);
	char mode[24] = "";

	if (connected && dcp->crtc) {
		struct drm_crtc *crtc = &dcp->crtc->base;

		drm_modeset_lock(&crtc->mutex, NULL);
		if (crtc->state && crtc->state->active)
			scnprintf(mode, sizeof(mode), "%ux%u@%d", crtc->state->mode.hdisplay,
				  crtc->state->mode.vdisplay,
				  drm_mode_vrefresh(&crtc->state->mode));
		drm_modeset_unlock(&crtc->mutex);
	}
	if (mode[0]) {
		dev_info(dcp->dev, "ext %u: sink back (connector %s, mode %s), %lld ms after the resume\n",
			 dcp_v27_ext_nr(dcp), con->base.name, mode,
			 ktime_ms_delta(ktime_get(), s->ext_resumed));
		return;
	}
	if (++s->ext_polls < V27_EXT_WATCH_POLLS) {
		queue_delayed_work(system_freezable_wq, &s->ext_watch, HZ);
		return;
	}
	dev_info(dcp->dev, "ext %u: sink not back %u s after the resume (connector %s, %s%s)\n",
		 dcp_v27_ext_nr(dcp), V27_EXT_WATCH_POLLS, con ? con->base.name : "none",
		 connected ? "connected, no mode set" : "not connected",
		 s->phase == V27_FAILED ? "; the processor is down, its sleep step failed" : "");
	/* A missing HDMI display is the HPD's to report: there is no USB-C port to give up. */
	if (!connected && s->phase == V27_LIVE && !s->ext_hdmi)
		dcp_v27_ext_withdraw(dcp);
}

static void dcp_v27_ext_watch_cancel(void *data)
{
	cancel_delayed_work_sync(data);
}

/*
 * The fixed HDMI output's display, released for the sleep (dcp_fabric_hdmi_sleep_release()):
 * its HPD is still high, so no edge brings it back. Set the output up again and connect it
 * from the HPD's level, as after a 13.5 restart; one unplugged during the sleep is reported
 * gone instead. A processor that stays down connects nothing. Returns whether there was one.
 */
static bool dcp_v27_hdmi_replug(struct apple_dcp *dcp, bool down)
{
	if (!READ_ONCE(dcp->sleep_v27_hdmi))
		return false;
	WRITE_ONCE(dcp->sleep_v27_hdmi, false);
	if (down)
		return true;
	dcp_fabric_hdmi_reinit(dcp, "after its release for the sleep");
	dcp_fixed_hdmi_reconnect(dcp, false);
	return true;
}

/*
 * The ports take their state again: on a full wake, or when the sleep is given up, by this
 * processor's own suspend or by its restart. A released display comes back the same way in
 * both cases, through the port's state applied anew.
 */
static void dcp_v27_ext_replug(struct apple_dcp *dcp, bool wake)
{
	struct dcp_v27_sleep *s = dcp->sleep_v27;
	bool hdmi;

	if (!dcp_v27_external(dcp))
		return;
	/* A dark wake sleeps again at once: nothing is plugged for it, until a resume or the end. */
	if (wake && pm_dark_wake()) {
		if (s)
			s->ext_dark_owed = true;
		return;
	}
	if (s)
		s->ext_dark_owed = false;
	dcp_fabric_sleep_done(dcp);
	hdmi = dcp_v27_hdmi_replug(dcp, s && s->phase == V27_FAILED);
	if (s)
		s->ext_hdmi = hdmi;
	if (!s || !(wake ? s->ext_wake : s->ext_torn))
		return;
	if (wake)
		dev_info(dcp->dev, "ext %u: wake calls sent; replug requested%s\n",
			 dcp_v27_ext_nr(dcp), s->ext_torn ? "" : " (no display was released)");
	else if (s->phase == V27_FAILED)
		dev_warn(dcp->dev, "ext %u: the processor stays down (step error %d, recovery %d); its port is let go\n",
			 dcp_v27_ext_nr(dcp), s->stop_error, s->recovery_error);
	else
		dev_info(dcp->dev, "ext %u: sleep refused, the processor is live; replug requested\n",
			 dcp_v27_ext_nr(dcp));
	if (s->ext_torn && s->ext_watch_ready) {
		s->ext_torn = false;
		s->ext_polls = 0;
		s->ext_resumed = ktime_get();
		queue_delayed_work(system_freezable_wq, &s->ext_watch, HZ);
	}
}

/*
 * A step of an external processor's sleep that failed with nothing outstanding, a call
 * answered with an error or a check that did not pass before anything was sent, can be
 * taken back like a refusal. An answer that never came cannot: the call may still land.
 */
static bool dcp_v27_ext_undoable(struct apple_dcp *dcp, int error)
{
	unsigned int i;

	if (!dcp_v27_external(dcp) || !t6050_ext_sleep || error == -ETIMEDOUT)
		return false;
	for (i = 0; i < ARRAY_SIZE(v27_sleep_endpoints); i++) {
		struct apple_dcp_afkep *ep = dcp->sleep_v27_ep[v27_sleep_endpoints[i] - 0x20];

		if (!ep || READ_ONCE(ep->sleep_poisoned))
			return false;
	}
	return true;
}
/* The native close list is not the complete Linux application inventory.
 * IOMFB (0x37) drains through its serialized queue. Every other advertised,
 * started or instantiated endpoint must have a supported AFK close protocol.
 */
static int dcp_v27_sleep_inventory(struct apple_dcp *dcp)
{
	u32 supported = 0;
	unsigned int ep, i;

	if (READ_ONCE(dcp->sleep_v27_unhandled))
		return -EUCLEAN;
	for (i = 0; i < ARRAY_SIZE(v27_sleep_endpoints); i++)
		supported |= BIT(v27_sleep_endpoints[i] - 0x20);
	for (ep = 0x20; ep < 0x100; ep++) {
		bool tracked = ep < 0x40 && READ_ONCE(dcp->sleep_v27_ep[ep - 0x20]);

		if (ep == IOMFB_ENDPOINT) {
			if (tracked)
				return -EPROTO;
			continue;
		}
		if (!tracked && !apple_rtkit_endpoint_started(dcp->rtk, ep) &&
		    !apple_rtkit_has_endpoint(dcp->rtk, ep))
			continue;
		if (ep >= 0x40 || !(supported & BIT(ep - 0x20)))
			return -EOPNOTSUPP;
	}
	return 0;
}

/*
 * The firmware keeps sending while the other display processors suspend: the panel's logs
 * the brightness it takes each time an external display is released, and that line, or any
 * other message, can land between the checks below. macOS answers what comes and goes on
 * with its sleep calls: with three displays attached, the panel's first stop request follows
 * its answer to the last syslog line by 31 us. So when a message came during the checks, it
 * is taken and all of them run again, the inventory of unhandled messages included; the
 * sleep is no longer refused on that snapshot. A processor that never goes quiet within
 * the limit, or a check that times out after such a message, refuses the sleep as before.
 */
#define V27_SETTLE_MS	1000

static int dcp_v27_sleep_settle(struct apple_dcp *dcp)
{
	ktime_t start = ktime_get(), deadline = ktime_add_ms(start, V27_SETTLE_MS);
	unsigned int late = 0;
	int i, ret, check;
	bool drained;

	for (;;) {
		ret = dcp_v27_sleep_inventory(dcp);
		if (ret)
			return ret;
		ret = read_poll_timeout(apple_rtkit_v27_rx_drained, drained, drained,
			1000, 250000, false, dcp->rtk);
		if (ret)
			goto timed_out;
		ret = iomfb_queue_settle(dcp, msecs_to_jiffies(1000));
		if (ret)
			goto timed_out;
		for (i = 0; i < ARRAY_SIZE(v27_sleep_endpoints); i++) {
			struct apple_dcp_afkep *ep = dcp->sleep_v27_ep[v27_sleep_endpoints[i] - 0x20];

			ret = read_poll_timeout(afk_v27_sleep_check, check, check != -EBUSY,
				1000, 250000, false, ep);
			if (ret)
				goto timed_out;
			if (check)
				return check;
		}
		/* Before IDLE this is a snapshot; after mailbox_off RX is detached and
		 * synchronized. The same check then closes the accepted-callback lifetime.
		 */
		if (apple_rtkit_v27_rx_drained(dcp->rtk)) {
			/* What the last messages' handlers left unhandled, read after they returned. */
			ret = dcp_v27_sleep_inventory(dcp);
			if (ret)
				return ret;
			break;
		}
		late++;
		if (ktime_after(ktime_get(), deadline)) {
			dev_warn(dcp->dev, "V27 sleep: the processor still sends %lld ms into the settle (%u rounds): sleep refused\n",
				 ktime_ms_delta(ktime_get(), start), late);
			return -EBUSY;
		}
	}
	if (late)
		dev_info(dcp->dev, "V27 sleep: a message came during the settle in %u round(s): taken, quiet after %lld us\n",
			 late, ktime_us_delta(ktime_get(), start));
	return 0;
timed_out:
	/* After a message came, a timeout refuses as the snapshot did: -EBUSY, undone cleanly. */
	return late && ret == -ETIMEDOUT ? -EBUSY : ret;
}

/*
 * With a display, an external display processor announces its AV and DP device (endpoint
 * 0x29) and its AV and DP service (0x2a), anew at every plug, and the AP opens each; the DP
 * device also gets one call with no data right after its opening (at the processor's start
 * and again after the wake). The firmware announces only on a started endpoint: before the
 * first sleep these two are not started and a plug completes without them. The sleep step
 * starts them, and from then on an announcement left unanswered holds the firmware's plug
 * before it reports the display (no hotplug callback after the replug;
 * at the next unplug the firmware waits 10 s for the DP device to close).
 */
/* An external display processor's AV and DP interfaces are opened when announced, as macOS. */
static const bool t6050_ext_services = true;

struct dcp_v27_ext_call {
	struct work_struct work;
	struct apple_epic_service *service;
};

#define V27_EXT_DEVICE_CALL	0xc
#define V27_EXT_DEVICE_LEN	0x50
/* A bound on the device call's answer: a sleep's entry never waits longer for it. */
#define V27_EXT_DEVICE_MS	250

static void dcp_v27_ext_device_worker(struct work_struct *work)
{
	struct dcp_v27_ext_call *w = container_of(work, struct dcp_v27_ext_call, work);
	struct apple_epic_service *service = w->service;
	struct apple_dcp *dcp = service->ep->dcp;
	u8 *data = kzalloc(V27_EXT_DEVICE_LEN, GFP_KERNEL);
	ktime_t start = ktime_get();
	int ret = -ENOMEM;

	if (data)
		ret = afk_service_call_timeout(service, 0, V27_EXT_DEVICE_CALL, data,
					       V27_EXT_DEVICE_LEN, 0, data, V27_EXT_DEVICE_LEN, 0,
					       V27_EXT_DEVICE_MS);
	dev_dbg(dcp->dev, "ext %u: DP device interface %u opened, its first call: %d in %lld ms%s\n",
		 dcp_v27_ext_nr(dcp), service->channel, ret, ktime_ms_delta(ktime_get(), start),
		 ret == -ETIMEDOUT ? " (not answered: left alone)" : "");
	kfree(data);
	afk_service_put(service);
	kfree(w);
}

static void dcp_v27_ext_service_init(struct apple_epic_service *service, const char *name,
				     const char *class, s64 unit)
{
	struct apple_dcp *dcp = service->ep->dcp;

	dev_dbg(dcp->dev, "ext %u: interface %u on endpoint 0x%02x opened: %s (%s)\n",
		 dcp_v27_ext_nr(dcp), service->channel, service->ep->endpoint, name ?: "",
		 class ?: "");
}

static void dcp_v27_ext_device_init(struct apple_epic_service *service, const char *name,
				    const char *class, s64 unit)
{
	struct apple_dcp *dcp = service->ep->dcp;
	struct dcp_v27_sleep *s = dcp->sleep_v27;
	struct dcp_v27_ext_call *w;

	dcp_v27_ext_service_init(service, name, class, unit);
	if (!s || !s->ext_wq)
		return;
	w = kzalloc(sizeof(*w), GFP_KERNEL);
	if (!w)
		return;
	w->service = afk_service_get(service);
	if (!w->service) {
		kfree(w);
		return;
	}
	INIT_WORK(&w->work, dcp_v27_ext_device_worker);
	/* Not on the endpoint's own queue: the reply arrives there. */
	queue_work(s->ext_wq, &w->work);
}

static const struct apple_epic_service_ops dcp_v27_ext_services[] = {
	{ .name = "dcpav-device-epic", .reusable = true, .init = dcp_v27_ext_service_init },
	{ .name = "dcpdp-device-epic", .reusable = true, .init = dcp_v27_ext_device_init },
	{ .name = "dcpav-service-epic", .reusable = true, .init = dcp_v27_ext_service_init },
	{ .name = "dcpdp-service-epic", .reusable = true, .init = dcp_v27_ext_service_init },
	{},
};

static void dcp_v27_ext_av_teardown(struct apple_epic_service *service)
{
	afk_service_disable(service);
}

/*
 * The same holds for the AV interfaces (compact, cut to "dcpav-video-interface-" and
 * so on) on endpoint 0x2b, which the sleep step starts when no audio did: left
 * unanswered, the firmware never reports a display plugged after the sleep. One of
 * each is live, re-announced at every plug.
 */
static const struct apple_epic_service_ops dcp_v27_ext_av_services[] = {
	{ .name = "dcpav-video-interface-epic", .compact_full = "dcpav-video-interface-epic:0",
	  .singleton = true, .init = dcp_v27_ext_service_init,
	  .teardown = dcp_v27_ext_av_teardown },
	{ .name = "dcpav-audio-interface-epic", .compact_full = "dcpav-audio-interface-epic:0",
	  .singleton = true, .init = dcp_v27_ext_service_init,
	  .teardown = dcp_v27_ext_av_teardown },
	DCP_CEC_COMPACT_SERVICE_OPS,
	{},
};

static void dcp_v27_ext_wq_destroy(void *data)
{
	destroy_workqueue(data);
}

/*
 * The whole endpoint set, checked before the first endpoint is started: each one exists, and
 * one the sleep does not track runs no ring yet (starting it again makes the firmware assert).
 * A refusal here leaves every endpoint as it was, with nothing sent.
 */
static int dcp_v27_sleep_endpoints_check(struct apple_dcp *dcp)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(v27_sleep_endpoints); i++) {
		u8 id = v27_sleep_endpoints[i];

		if (!apple_rtkit_has_endpoint(dcp->rtk, id))
			return -ENODEV;
		if (READ_ONCE(dcp->sleep_v27_ep[id - 0x20]))
			continue;
		if (!IS_ERR_OR_NULL(dcp_afkep(dcp, id)))
			return -EPROTO;
	}
	return 0;
}

/* Do not replace a running endpoint or call afk_shutdown: both keep their
 * rings, service references and outstanding callback lifetimes across sleep.
 * New auxiliary endpoints get only the actual ring start and code4/5 handshake;
 * no invented service opens or speculative EPIC commands.
 */
static int dcp_v27_sleep_endpoints_open(struct apple_dcp *dcp)
{
	static const struct apple_epic_service_ops no_services[] = { {} };
	struct dcp_v27_sleep *s = dcp->sleep_v27;
	struct apple_dcp_afkep *ep;
	int i, ret, check;

	ret = dcp_v27_sleep_endpoints_check(dcp);
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(v27_sleep_endpoints); i++) {
		u8 id = v27_sleep_endpoints[i];
		bool ext = s && dcp_v27_external(dcp) && t6050_ext_services;
		bool served = ext && (id == 0x29 || id == 0x2a);
		const struct apple_epic_service_ops *ops = no_services;

		ep = READ_ONCE(dcp->sleep_v27_ep[id - 0x20]);
		if (ep)
			continue;
		if (served && !s->ext_wq) {
			/* Not ordered and not the endpoint's: a call waits for its reply. */
			s->ext_wq = alloc_workqueue("apple-dcp-ext-av", WQ_UNBOUND, 0);
			if (!s->ext_wq)
				return -ENOMEM;
		}
		if (served)
			ops = dcp_v27_ext_services;
		else if (ext && id == AV_AUDIO_ENDPOINT_DESKTOP)
			ops = dcp_v27_ext_av_services;
		ep = afk_init(dcp, id, ops);
		if (IS_ERR(ep))
			return PTR_ERR(ep);
		if (served) {
			/* As the panel's: matched by their EPIC names, commands with their data. */
			ep->match_epic_name = true;
			ep->inline_v2 = true;
			ep->v27_closed_teardown = true;
			/*
			 * Registered after endpoint 0x29's release action, so it runs before
			 * it: a pending call to the DP device ends first.
			 */
			if (!s->ext_wq_owned) {
				ret = devm_add_action(dcp->dev, dcp_v27_ext_wq_destroy, s->ext_wq);
				if (ret) {
					ep->sleep_poisoned = true;
					return ret;
				}
				s->ext_wq_owned = true;
			}
		}
		/* afk_init routes replies before afk_start publishes anything. */
		ep->sleep_closed = true;
		ret = afk_start(ep);
		if (!ret) {
			ret = read_poll_timeout(afk_v27_sleep_check, check, check != -EBUSY,
				1000, 100000, false, ep);
			if (!ret)
				ret = check;
		}
		if (!ret)
			ret = afk_v27_sleep_control(ep, true);
		if (ret) {
			ep->sleep_poisoned = true;
			return ret;
		}
	}
	return 0;
}

static void dcp_v27_sleep_unpublish(struct apple_dcp *dcp)
{
	struct dcp_v27_sleep *s = dcp->sleep_v27;

	/* Set with queue admission's mutex; callbacks/replies remain deliverable. */
	mutex_lock(&dcp->iomfb.lock);
	WRITE_ONCE(dcp->sleep_v27_closed, DCP_V27_TX_REPLIES);
	mutex_unlock(&dcp->iomfb.lock);
	iomfb_pause_presentation(dcp, true);
	s->paused = true;
	dcp_disable_typec_work(dcp, false);
	s->workers_disabled = true;
	/* Only H17P external DCPs have the 180 Hz retry work (dcp_180hz_init()). */
	if (dcp->rate_retry_initialized)
		disable_delayed_work_sync(&dcp->rate_retry_wq);
	disable_delayed_work_sync(&dcp->swap_watchdog_wq);
	disable_work_sync(&dcp->dimensions_wq);
	disable_work_sync(&dcp->bl_update_wq);
}


static int dcp_v27_fail(struct dcp_v27_sleep *s, int ret)
{
	/* Also reached with interrupts off in the final stop: no console wait there. */
	if (!irqs_disabled())
		dev_err(s->dcp->dev, "sleep step failed in phase %d: %d (%ps)\n",
			s->phase, ret, __builtin_return_address(0));
	s->phase = V27_FAILED;
	s->stop_error = ret;
	WRITE_ONCE(s->dcp->crashed, true);
	dcp_v27_sleep_invalidate(s->dcp);
	return ret;
}

/*
 * The internal display's DART stops at the display sleep, once the display is off and before
 * A500: here at that point of the prepare, with its clients quiesced: the CRTC off,
 * presentation paused, the queue settled and A484 answered. Its lease is then held to the
 * disarm.
 */
static int dcp_v27_disp_dart_stop_early(struct dcp_v27_sleep *s)
{
	struct apple_dcp *dcp = s->dcp;
	unsigned long flags;
	int ret, undo;

	ret = apple_dart_v27_claim(dcp->s2r_disp_dart, dcp->dev, s->scanout, true, false, &s->display);
	if (ret)
		return ret;
	local_irq_save(flags);
	ret = apple_dart_v27_stop_atomic(s->display);
	local_irq_restore(flags);
	if (ret) {
		undo = apple_dart_v27_finish(s->display, false);
		s->display = NULL;
		return undo ?: ret;
	}
	s->display_early = true;
	return 0;
}

/* The early lease back (its streams on again) before the prepare is undone. */
static int dcp_v27_disp_dart_release(struct dcp_v27_sleep *s)
{
	int ret = 0;

	if (s->display_early && s->display) {
		ret = apple_dart_v27_finish(s->display, false);
		if (!ret)
			s->display = NULL;
	}
	if (!ret)
		s->display_early = false;
	return ret;
}

/* Reopen after cancellation, or after restarting the firmware on a real wake. */
static int dcp_v27_reopen_live(struct apple_dcp *dcp)
{
	struct dcp_v27_sleep *s = dcp->sleep_v27;
	/* Undoing a partial preparation never stops the firmware; a completed sleep step does. */
	unsigned int cycles = pm_resume_via_firmware() || s->phase == V27_PREPARED ?
			      v27_rtkit_cycles : 0;
	unsigned int i;
	bool per_call;
	int ret;

	ret = dcp_v27_disp_dart_release(s);
	if (ret)
		return ret;
	if (!apple_rtkit_v27_live(dcp->rtk) ||
	    !(readl(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL) & APPLE_DCP_COPROC_CPU_CONTROL_RUN))
		return -EUCLEAN;
	for (i = 0; i < ARRAY_SIZE(v27_sleep_endpoints); i++) {
		if (!(s->closed & BIT(i)))
			continue;
		ret = afk_v27_sleep_control(dcp->sleep_v27_ep[v27_sleep_endpoints[i] - 0x20], true);
		if (ret)
			return ret;
		s->closed &= ~BIT(i);
	}
	if (s->power_off) {
		s->cycle_failed = false;
		if (s->restore_on) {
			/* A500's wake form first; its failure does not stop the power-on. */
			iomfb_v27_sleep_rpc(dcp, true, true);
			/* The wake's one restart: the rest of the wake runs in the session it starts. */
			if (s->soft_off && cycles >= 1)
				dcp_v27_rtkit_cycle(dcp, 0);
			if (s->soft_off && v27_a115)
				iomfb_v27_sleep_call(dcp, "A489", NULL, 0, 4);
			/* Before the call that brings the panel up: its reports come from workers. */
			dcp_v27_wake_expect(dcp);
			ret = iomfb_v27_sleep_rpc(dcp, false, true);
			if (ret)
				return ret;
			/* The hard state is on again; the display comes on with the soft one, as macOS's wake. */
			if (s->soft_off) {
				if (v27_a115) {
					ret = iomfb_v27_sleep_a115(dcp, true);
					if (ret)
						dev_warn(dcp->dev, "V27 wake: A115(1): %d\n", ret);
				}
				/* The dark-wake forms only: a restart, or a pause, before the display stage. */
				if (cycles >= 2) {
					iomfb_v27_sleep_rpc(dcp, true, true);
					dcp_v27_rtkit_cycle(dcp, v27_lit_delay_ms);
				} else if (v27_lit_delay_ms) {
					if (v27_session_rounds) {
						iomfb_v27_sleep_rpc(dcp, true, true);
						dcp_v27_sessions(dcp, false);
					}
					msleep(min(v27_lit_delay_ms, 10000U));
				}
				/*
				 * Back to back with the hard power-on; only the dark-to-lit form idles
				 * the DCP, with A500 first, between the calls.
				 */
				per_call = cycles >= 3;
				if (!per_call)
					dcp_v27_sessions(dcp, true);
				dcp_v27_display_stage(dcp, per_call, per_call && v27_session_rounds, per_call);
				if (v27_session_rounds)
					dcp_v27_sessions(dcp, true);
				/* Again, in the session the display comes on in. */
				dcp_v27_wake_expect(dcp);
				ret = iomfb_v27_sleep_plain(dcp, true);
				if (ret)
					return ret;
				s->soft_off = false;
			}
			if (!READ_ONCE(dcp->v27_dpms_was_soft_off))
				WRITE_ONCE(dcp->v27_keep_mode, true);
		} else if (s->ext_wake) {
			ret = dcp_v27_ext_wake_calls(s, DCP_V27_EXT_WAKE_SYSTEM);
			if (ret)
				return ret;
		}
		/* An external pipeline's own power-on comes with its display, through the
		 * existing DEFAULT V27 normal power-on path. No fake sink.
		 */
		s->power_off = false;
	} else if (s->soft_off) {
		/* An entry refused between the display's soft off and the hard one. */
		dcp_v27_display_stage(dcp, true, false, false);
		ret = iomfb_v27_sleep_plain(dcp, true);
		if (ret)
			return ret;
		s->soft_off = false;
	}
	ret = iomfb_queue_settle(dcp, msecs_to_jiffies(1000));
	if (ret)
		return ret;
	mutex_lock(&dcp->iomfb.lock);
	WRITE_ONCE(dcp->sleep_v27_closed, DCP_V27_TX_LIVE);
	mutex_unlock(&dcp->iomfb.lock);
	if (s->paused)
		iomfb_pause_presentation(dcp, false);
	if (!pm_dark_wake() &&
	    READ_ONCE(dcp->v27_keep_mode) && !READ_ONCE(dcp->v27_dpms_was_soft_off))
		iomfb_v27_wake_present(dcp);
	if (s->workers_disabled) {
		if (dcp->rate_retry_initialized)
			enable_delayed_work(&dcp->rate_retry_wq);
		enable_delayed_work(&dcp->swap_watchdog_wq);
		enable_work(&dcp->dimensions_wq);
		enable_work(&dcp->bl_update_wq);
		dcp_enable_typec_work(dcp);
	}
	s->paused = s->workers_disabled = false;
	s->phase = V27_LIVE;
	WRITE_ONCE(dcp->s2r_fw_down, false);
	dcp_s2r_put_darts(dcp);
	if (!pm_dark_wake())
		dcp->brightness.update = true;
	dcp_v27_sleep_invalidate(dcp);
	return 0;
}

static int dcp_v27_secure_idle_atomic(void *data);

static bool dcp_v27_ext_dark(const struct dcp_v27_sleep *s)
{
	return s && (s->ext_failed_dark || s->ext_idle_dark);
}

static int dcp_v27_late_arm(void *data)
{
	struct dcp_v27_sleep *s = data;
	struct apple_dcp *dcp = s->dcp;
	int ret, undo;

	if (s->phase != V27_PREPARED) {
		dev_info(dcp->dev, "V27 arm: phase %d\n", s->phase);
		return -EBUSY;
	}
	if (dcp_v27_ext_dark(s)) {
		s->phase = V27_ARMED;
		return 0;
	}
	ret = apple_sleep_display_v27_power_ready(dcp->dev);
	if (ret) {
		dev_info(dcp->dev, "V27 arm: power ready %d\n", ret);
		return ret;
	}
	ret = apple_dart_v27_claim(dcp->s2r_dcp_dart, dcp->dev, NULL, false, false, &s->firmware);
	if (ret) {
		dev_info(dcp->dev, "V27 arm: firmware DART %d\n", ret);
		return ret;
	}
	if (!s->display_early)
		ret = apple_dart_v27_claim(dcp->s2r_disp_dart, dcp->dev, s->scanout, true,
			dcp_v27_external(dcp), &s->display);
	if (ret)
		dev_info(dcp->dev, "V27 arm: display DART %d\n", ret);
	if (!ret) {
		ret = apple_rtkit_v27_arm(dcp->rtk, &s->rx);
		if (ret)
			dev_info(dcp->dev, "V27 arm: RTKit %d\n", ret);
		else
			apple_rtkit_v27_set_after_ap(s->rx, dcp_v27_secure_idle_atomic, dcp);
	}
	if (ret) {
		if (s->display && !s->display_early) {
			undo = apple_dart_v27_finish(s->display, false);
			if (undo)
				return dcp_v27_fail(s, undo);
			s->display = NULL;
		}
		undo = apple_dart_v27_finish(s->firmware, false);
		if (undo)
			return dcp_v27_fail(s, undo);
		s->firmware = NULL;
		return ret;
	}
	/*
	 * The secure port is idled from the late stop, with nothing else reading it. Stopped
	 * only here, once the sleep is armed: a refused or cancelled sleep before this leaves
	 * the poller running, and a disarm without a stop starts it again.
	 */
	if (dcp->secure_rtk && dcp->secure_answered)
		dcp_secure_poll_stop(dcp);
	s->phase = V27_ARMED;
	return 0;
}

/*
 * With a secure port (firmware 27.2): its AP idle between the main mailbox's AP idle and
 * its IOP idle, polled, as this runs with interrupts off. Not acknowledged, it fails the stop:
 * the firmware would not take the IOP idle.
 */
static int dcp_v27_secure_idle_atomic(void *data)
{
	struct apple_dcp *dcp = data;

	if (!dcp->secure_rtk || !dcp->secure_answered)
		return 0;
	return apple_rtkit_v27_port_ap_idle_atomic(dcp->secure_rtk, 5000);
}

static int dcp_v27_late_check(void *data, bool committed)
{
	struct dcp_v27_sleep *s = data;
	struct apple_dcp *dcp = s->dcp;
	int ret;

	if (dcp_v27_ext_dark(s))
		return s->phase == V27_ARMED ? 0 : -EBUSY;

	if (s->phase != V27_ARMED || !s->power_off ||
	    s->closed != GENMASK(ARRAY_SIZE(v27_sleep_endpoints) - 1, 0) ||
	    !READ_ONCE(dcp->sleep_v27_closed) || READ_ONCE(dcp->crashed) || READ_ONCE(dcp->quiescing) ||
	    !(readl(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL) & APPLE_DCP_COPROC_CPU_CONTROL_RUN))
		return -EBUSY;
	ret = dcp_v27_sleep_inventory(dcp);
	if (!ret)
		ret = apple_dart_v27_check(s->display);
	if (!ret)
		ret = apple_dart_v27_check(s->firmware);
	if (!ret)
		ret = apple_rtkit_v27_check(s->rx, committed);
	return ret;
}

static int dcp_v27_late_stop(void *data)
{
	struct dcp_v27_sleep *s = data;
	struct apple_dcp *dcp = s->dcp;
	u32 status;
	int ret;

	if (dcp_v27_ext_dark(s)) {
		s->phase = V27_STOPPED;
		return 0;
	}

	ret = apple_rtkit_v27_idle_atomic(s->rx);
	if (ret)
		return dcp_v27_fail(s, ret);
	ret = readl_poll_timeout_atomic(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_STATUS,
		status, (status & (APPLE_DCP_COPROC_CPU_STATUS_IDLE | APPLE_DCP_COPROC_CPU_STATUS_STOPPED)) ==
		(APPLE_DCP_COPROC_CPU_STATUS_IDLE | APPLE_DCP_COPROC_CPU_STATUS_STOPPED), 1, 5000);
	if (ret)
		return dcp_v27_fail(s, ret);
	dcp_s2r_cpu_stop(dcp);
	if (readl(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL) & APPLE_DCP_COPROC_CPU_CONTROL_RUN)
		return dcp_v27_fail(s, -EIO);
	WRITE_ONCE(dcp->s2r_fw_down, true);
	ret = s->display_early ? 0 : apple_dart_v27_stop_atomic(s->display);
	if (!ret)
		ret = apple_dart_v27_stop_atomic(s->firmware);
	if (ret)
		return dcp_v27_fail(s, ret);
	s->phase = V27_STOPPED;
	return 0;
}

static int dcp_v27_late_disarm(void *data, bool stopped)
{
	struct dcp_v27_sleep *s = data;
	int ret;

	if (s->phase == V27_FAILED || (stopped && s->phase != V27_STOPPED))
		return dcp_v27_fail(s, -EUCLEAN);
	if (dcp_v27_ext_dark(s)) {
		if (!stopped)
			s->phase = V27_PREPARED;
		return 0;
	}
	ret = apple_sleep_display_v27_power_ready(s->dcp->dev);
	if (!ret)
		ret = apple_dart_v27_finish(s->firmware, stopped);
	if (ret)
		return dcp_v27_fail(s, ret);
	s->firmware = NULL;
	ret = apple_dart_v27_finish(s->display, stopped);
	if (ret)
		return dcp_v27_fail(s, ret);
	s->display = NULL;
	s->display_early = false;
	ret = apple_rtkit_v27_disarm(s->rx, stopped);
	if (ret)
		return dcp_v27_fail(s, ret);
	s->rx = NULL;
	if (!stopped) {
		s->phase = V27_PREPARED;
		/* The firmware never stopped: the port is read again. A wake's boot does it otherwise. */
		if (s->dcp->secure_rtk && s->dcp->secure_answered)
			dcp_secure_poll_start(s->dcp);
	}
	return 0;
}

static const struct apple_sleep_v27_ops dcp_v27_late_ops = {
	.arm = dcp_v27_late_arm, .check = dcp_v27_late_check,
	.stop = dcp_v27_late_stop, .disarm = dcp_v27_late_disarm,
};

static int dcp_v27_sleep_register(struct apple_dcp *dcp, struct dcp_v27_sleep *s)
{
	KUNIT_STATIC_STUB_REDIRECT(dcp_v27_sleep_register, dcp, s);

	return apple_sleep_v27_register(dcp->dev, &dcp_v27_late_ops, s,
					THIS_MODULE, dcp_v27_external(dcp));
}

/*
 * A merged mode's peer reservation at the sleep. A pair that is stopped (its
 * display released with the pair stopped first, dcp_peer_unplug_v27(), or its
 * CRTC powered off with the pair's own stop) gives the reservation back, from
 * whichever of its two engines suspends first, so that both sleep as idle
 * processors: macOS tears its dual pipe down before the sleep too. The display's
 * return after the wake reserves a peer again (dcp_peer_hints_v27()). False
 * while the pair still runs, which refuses the sleep as before.
 */
/* A refusal before any sleep call is made, with its reason: each is a state that must not sleep. */
static int dcp_v27_refuse(struct apple_dcp *dcp, const char *why)
{
	dev_info(dcp->dev, "V27 sleep: refused before its calls: %s\n", why);
	return -EBUSY;
}

static bool dcp_v27_peer_released(struct apple_dcp *dcp)
{
	struct apple_dcp *owner, *peer;

	guard(mutex)(&dcp_peer_lock);
	owner = dcp->peer_reserved ? dcp : dcp->peer_owner;
	if (!owner)
		return true;
	peer = owner->peer_reserved;
	if (!peer || (owner != dcp && peer != dcp) || owner->peer_frames.active ||
	    owner->peer_tiling.vftg || owner->peer_tiling.member ||
	    peer->peer_tiling.vftg || peer->peer_tiling.member) {
		dev_info(dcp->dev, "V27 sleep: pair still runs: peer %s, frames %d, vftg %d/%d, member %d/%d\n",
			 peer ? dev_name(peer->dev) : "none", owner->peer_frames.active,
			 owner->peer_tiling.vftg, peer ? peer->peer_tiling.vftg : 0,
			 owner->peer_tiling.member, peer ? peer->peer_tiling.member : 0);
		return false;
	}
	dev_info(owner->dev, "peer %s no longer reserved: the pair is stopped for the sleep\n",
		 dev_name(peer->dev));
	dcp_peer_release_locked(owner);
	return !dcp->peer_reserved && !dcp->peer_owner;
}

static int dcp_v27_sleep_prepare(struct apple_dcp *dcp)
{
	struct dcp_v27_sleep *s;
	unsigned int i;
	bool soft_first, failed_dark, idle_dark;
	int ret;

	ret = __dcp_ext_idle_suspend(dcp, true);
	if (ret)
		return ret;

	dcp_v27_sleep_invalidate(dcp);
	/* Nothing is released for a sleep an earlier failure refuses anyway. */
	if (dcp->sleep_v27 && dcp->sleep_v27->phase != V27_LIVE)
		return -EUCLEAN;
	failed_dark = dcp_v27_external(dcp) && dcp_ext_idle_failed_dark(dcp);
	idle_dark = dcp_v27_external(dcp) && !failed_dark && dcp_v27_ext_idle_dark(dcp);
	if (failed_dark || idle_dark) {
		if (!dcp->sleep_v27) {
			dcp->sleep_v27 = devm_kzalloc(dcp->dev, sizeof(*s), GFP_KERNEL);
			if (!dcp->sleep_v27)
				return -ENOMEM;
		}
		s = dcp->sleep_v27;
		s->dcp = dcp;
		s->steps_len = 0;
		s->steps[0] = 0;
		s->steps_start = ktime_get();
		if (s->ext_watch_ready)
			cancel_delayed_work_sync(&s->ext_watch);
		s->ext_wake = false;
		s->ext_torn = false;
		s->ext_dark_owed = false;
		s->power_off = false;
		s->soft_off = false;
		/* Preserve closed-session bitmap for a future runtime idle wake. */
		if (failed_dark)
			s->closed = 0;
		s->ext_failed_dark = failed_dark;
		s->ext_idle_dark = idle_dark;
		s->attempt++;
		ret = dcp_v27_sleep_register(dcp, s);
		if (ret) {
			s->ext_failed_dark = false;
			s->ext_idle_dark = false;
			return ret;
		}
		s->registered = true;
		s->phase = V27_PREPARED;
		apple_sleep_v27_prepared(dcp->dev, true);
		apple_sleep_display_quiesced(dcp->dev, true);
		dcp_v27_step(s, idle_dark ? "idle-dark" : "dark", 0);
		return 0;
	}
	/* Refused before anything changes: the sleep RPCs' arguments come from the DT. */
	if (!iomfb_v27_sleep_described(dcp)) {
		dev_warn(dcp->dev, "V27 sleep: no sleep RPC arguments in the DT\n");
		return -EOPNOTSUPP;
	}
	if (!dcp->retain_dma || IS_ERR_OR_NULL(dcp->rtk) || !dcp->active || dcp->crashed || dcp->quiescing)
		return dcp_v27_refuse(dcp, "coprocessor not live (dma, rtkit, active, crashed, quiescing)");
	/* Mode-config suspend is the actual DRM scanout-owner boundary. No HPD
	 * shortcut: external firmware still executes A484/A500/AFK and late IDLE.
	 */
	if (dcp->crtc && !dcp->crtc->base.dev->mode_config.suspend_state)
		return dcp_v27_refuse(dcp, "no saved mode-config state");
	/* A pair that still runs refuses; a stopped one's reservation goes. */
	if (!dcp_v27_peer_released(dcp))
		return dcp_v27_refuse(dcp, "its pair still runs");
	/* Before the release: a refusal after it reports the display's return. */
	if (!dcp->sleep_v27) {
		dcp->sleep_v27 = devm_kzalloc(dcp->dev, sizeof(*s), GFP_KERNEL);
		if (!dcp->sleep_v27)
			return -ENOMEM;
	}
	s = dcp->sleep_v27;
	s->ext_failed_dark = false;
	s->ext_idle_dark = false;
	s->dcp = dcp;
	s->steps_len = 0;
	s->steps[0] = 0;
	s->steps_start = ktime_get();
	if (!s->ext_watch_ready) {
		INIT_DELAYED_WORK(&s->ext_watch, dcp_v27_ext_watch);
		s->ext_watch_ready = !devm_add_action(dcp->dev, dcp_v27_ext_watch_cancel,
						      &s->ext_watch);
	} else {
		cancel_delayed_work_sync(&s->ext_watch);
	}
	if (dcp_v27_external(dcp) && t6050_ext_sleep) {
		ret = dcp_v27_ext_release(dcp);
		if (ret < 0)
			return ret;
		if (ret) {
			s->ext_torn = true;
			ret = dcp_v27_step(s, "quiesce", dcp_v27_ext_quiesce(dcp));
			if (ret)
				return ret;
		}
	}
	/* What is still connected after that, or with the release switched off, refuses. */
	for (i = 0; i < dcp->hw.num_dptx_ports; i++)
		if (READ_ONCE(dcp->dptxport[i].connected))
			return dcp_v27_refuse(dcp, "a DPTX port still connected");
	if (dcp_v27_external(dcp) && READ_ONCE(dcp->active_typec_route))
		return dcp_v27_refuse(dcp, "a display route still active");
	if (dcp_v27_external(dcp) && (READ_ONCE(dcp->typec_cable_connected) ||
	    (dcp->hdmi_hpd && !READ_ONCE(dcp->sleep_v27_hdmi) &&
	     gpiod_get_value_cansleep(dcp->hdmi_hpd) > 0)))
		return dcp_v27_refuse(dcp, "a cable still connected");
	if (dcp_v27_external(dcp) && dcp->crtc) {
		/* The saved copy is the duplicated state's new state; its old
		 * state is stale once disable_all has committed.
		 */
		struct drm_crtc_state *saved = drm_atomic_get_new_crtc_state(
			dcp->crtc->base.dev->mode_config.suspend_state, &dcp->crtc->base);

		/*
		 * A released display's CRTC was lit: it resumes disabled (see
		 * dcp_crtc_mode_fixup()) and the display's return sets its mode again.
		 */
		if (!saved)
			return dcp_v27_refuse(dcp, "no saved CRTC state");
		if (saved->active && !READ_ONCE(dcp->sleep_v27_torn))
			return dcp_v27_refuse(dcp, "its CRTC was lit and its display not released");
	}
	if (!dcp_v27_external(dcp) && !dcp->crtc)
		return -ENODEV;
	/* The sleep turns the panel's backlight off: without a level it stays off after it. */
	if (!dcp_v27_external(dcp) && dcp_has_panel(dcp) && !dcp_backlight_level_known(dcp)) {
		dev_info(dcp->dev, "V27 sleep: no backlight level to light the panel again\n");
		return -EBUSY;
	}
	if (!dcp_v27_external(dcp) && !READ_ONCE(dcp->pipe_enabled_h17p))
		return -EAGAIN; /* require the actual normal driver pipe-on ACK */
	s->scanout = dcp->crtc ? dcp->crtc->base.dev->dev : NULL;
	s->restore_on = !dcp_v27_external(dcp);
	s->ext_wake = dcp_v27_external(dcp) && t6050_ext_sleep;
	s->ext_pipe = READ_ONCE(dcp->pipe_enabled_h17p);
	s->ext_torn |= READ_ONCE(dcp->sleep_v27_torn);
	s->attempt++;
	ret = dcp_v27_sleep_register(dcp, s);
	if (ret)
		return ret;
	s->registered = true;
	ret = dcp_v27_step(s, "inventory", dcp_v27_sleep_inventory(dcp));
	if (!ret)
		ret = dcp_v27_step(s, "open", dcp_v27_sleep_endpoints_open(dcp));
	if (ret)
		return ret;
	dcp_s2r_find_darts(dcp);
	if (!dcp->s2r_dcp_dart || !dcp->s2r_disp_dart) {
		dcp_s2r_put_darts(dcp);
		return -ENODEV;
	}
	iomfb_edr_wind_down_v27(dcp);
	dcp_v27_sleep_unpublish(dcp);
	ret = dcp_v27_step(s, "settle", dcp_v27_sleep_settle(dcp));
	if (ret)
		goto undo;
	/* The presentation is gone and the queue settled: a present that re-armed the tick
	 * has done so by now. Stop it before the sleep RPCs talk to a mailbox going down. */
	dcp_edr_tick_stop(dcp);
	/*
	 * The display DART stops once the pipe has stopped fetching. With the display's sleep first
	 * that is after its plain A484(0), answered when the display is off, and before A500: stopped
	 * before the display stage, the still-lit pipe can read through it (a bus error at A414).
	 */
	soft_first = dcp_v27_two_stage(s) && v27_soft_first;
	/*
	 * macOS's display sleep first (the display stage, the plain A484(0), answered when the
	 * display is off, then A500's wake form), and the system's hard off after it.
	 */
	if (soft_first) {
		dcp_v27_display_stage(dcp, false, false, false);
		ret = iomfb_v27_sleep_plain(dcp, false);
		if (ret)
			goto undo;
		s->soft_off = true;
		if (!dcp_v27_external(dcp)) {
			ret = dcp_v27_disp_dart_stop_early(s);
			if (ret) {
				/* The refused sleep leaves the display as it found it. */
				s->soft_off = false;
				iomfb_v27_sleep_plain(dcp, true);
				goto undo;
			}
		}
		iomfb_v27_sleep_rpc(dcp, true, true);
	}
	if (dcp_v27_two_stage(s) && v27_a115)
		iomfb_v27_sleep_call(dcp, "A489", NULL, 0, 4);
	/* A484, actual state/status */
	ret = dcp_v27_step(s, "A484", iomfb_v27_sleep_rpc(dcp, false, false));
	if (ret)
		goto uncertain;
	s->power_off = true;
	/* The AP's state word for the sleep, right after the hard off, as macOS. */
	if (dcp_v27_two_stage(s) && v27_a115) {
		ret = iomfb_v27_sleep_a115(dcp, false);
		if (ret)
			dev_warn(dcp->dev, "V27 sleep: A115(0): %d\n", ret);
	}
	/*
	 * Without the display's sleep first, the soft state goes off after the hard one, so that the
	 * wake's hard power-on still leaves the display off and the plain form turns it on.
	 */
	if (dcp_v27_two_stage(s) && !s->soft_off) {
		ret = iomfb_v27_sleep_plain(dcp, false);
		if (ret)
			goto uncertain;
		s->soft_off = true;
	}
	/*
	 * The display's DART stops once the pipe has stopped fetching: after the A484s, answered
	 * when the display is off, and before A500. Stopped before A484, a pipe that is still lit
	 * can read through it and the firmware dies of a bus error. With the display's sleep first
	 * it has stopped already.
	 */
	if (!dcp_v27_external(dcp) && !soft_first) {
		ret = dcp_v27_disp_dart_stop_early(s);
		if (ret)
			goto undo; /* nothing stopped: the display back on, the sleep refused */
	}
	/* A500's sleep form right after A484, on every DCP and DCPEXT. */
	ret = dcp_v27_step(s, "A500", iomfb_v27_sleep_rpc(dcp, true, false));
	if (ret)
		goto uncertain;
	for (i = ARRAY_SIZE(v27_sleep_endpoints); i-- > 0;) {
		struct apple_dcp_afkep *ep = dcp->sleep_v27_ep[v27_sleep_endpoints[i] - 0x20];
		int check;

		/*
		 * An endpoint still taking a message (a service announced late, seen on 0x31 of
		 * a K116s DCPEXT) answers -EBUSY for a moment: wait it out as the other steps do,
		 * rather than refuse the sleep.
		 */
		if (ep)
			read_poll_timeout(afk_v27_sleep_check, check, check != -EBUSY, 1000,
					  300 * USEC_PER_MSEC, false, ep);
		ret = afk_v27_sleep_control(ep, false);
		if (ret) {
			char name[12];

			scnprintf(name, sizeof(name), "close-%02x", v27_sleep_endpoints[i]);
			dcp_v27_step(s, name, ret);
			goto uncertain;
		}
		s->closed |= BIT(i);
	}
	dcp_v27_step(s, "closed-13", 0);
	ret = dcp_v27_step(s, "settle", dcp_v27_sleep_settle(dcp));
	if (ret)
		goto uncertain;
	/* Firmware remains AP/IOP ON + RUN. No provider/domain mutation here. */
	if (!apple_rtkit_v27_live(dcp->rtk) ||
	    !(readl(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL) & APPLE_DCP_COPROC_CPU_CONTROL_RUN)) {
		ret = -EUCLEAN;
		goto uncertain;
	}
	s->phase = V27_PREPARED;
	apple_sleep_v27_prepared(dcp->dev, true);
	return 0;
undo:
	s->recovery_error = dcp_v27_step(s, "undo", dcp_v27_reopen_live(dcp));
	if (s->recovery_error)
		return dcp_v27_fail(s, s->recovery_error);
	return ret;
uncertain:
	/*
	 * An external processor whose step failed with nothing outstanding goes back to live,
	 * so that its display can return: the sleep is refused, not the processor lost.
	 */
	if (dcp_v27_ext_undoable(dcp, ret))
		goto undo;
	/* Late/failed wire transactions retain their durable DMA/callback state. */
	return dcp_v27_fail(s, ret);
}

static int dcp_v27_sleep_suspend(struct apple_dcp *dcp)
{
	int ret;

	if (dcp->sleep_v27)
		dcp->sleep_v27->steps_len = 0;
	ret = dcp_v27_sleep_prepare(dcp);
	/*
	 * Every external processor's step on one line, "call result@ms", and the internal
	 * one's when it refuses the sleep: a step's refusal there is otherwise silent.
	 */
	if (dcp_v27_external(dcp))
		dev_info(dcp->dev, "ext %u: sleep step:%s; result %d\n", dcp_v27_ext_nr(dcp),
			 dcp->sleep_v27 && dcp->sleep_v27->steps_len ?
			 dcp->sleep_v27->steps : " refused before its calls", ret);
	else if (ret)
		dev_info(dcp->dev, "internal: sleep step:%s; result %d\n",
			 dcp->sleep_v27 && dcp->sleep_v27->steps_len ?
			 dcp->sleep_v27->steps : " refused before its calls", ret);
	/* A device whose suspend fails gets no resume: its ports are let go here. */
	if (ret)
		dcp_v27_ext_replug(dcp, false);
	return ret;
}

static int dcp_v27_sleep_restart(struct apple_dcp *dcp)
{
	struct dcp_v27_sleep *s = dcp->sleep_v27;
	int ret;

	if (dcp_v27_ext_dark(s)) {
		s->ext_failed_dark = false;
		s->ext_idle_dark = false;
		s->phase = V27_LIVE;
		dcp_v27_sleep_invalidate(dcp);
		return 0;
	}

	if (!s || s->phase == V27_FAILED) {
		dev_err(dcp->dev, "no restart after the sleep: an earlier step failed: %d (recovery %d)\n",
			s ? s->stop_error : 0, s ? s->recovery_error : 0);
		return -EUCLEAN;
	}
	dev_dbg(dcp->dev, "restart after the sleep from phase %d\n", s->phase);
	if (READ_ONCE(dcp->quiescing))
		return dcp_v27_fail(s, -ENODEV);
	/* A refusal before the arm: the early display lease goes back first. */
	if (s->phase == V27_PREPARED) {
		ret = dcp_v27_disp_dart_release(s);
		if (ret)
			return dcp_v27_fail(s, ret);
	}
	if (s->phase == V27_ARMED || s->rx || s->firmware || s->display)
		return dcp_v27_fail(s, -EBUSY);
	if (s->phase == V27_STOPPED) {
		ret = apple_sleep_display_v27_power_ready(dcp->dev);
		if (!ret)
			ret = dcp_v27_warm_restart(dcp, true);
		/*
		 * The final step stopped this CPU and it is still stopped: the firmware boots
		 * from its reset vector next, so the state tracked before the stop does not
		 * decide. Start it.
		 */
		if (ret == -EUCLEAN && READ_ONCE(dcp->s2r_fw_down) &&
		    !(readl(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL) &
		      APPLE_DCP_COPROC_CPU_CONTROL_RUN))
			ret = dcp_v27_warm_restart(dcp, false);
		if (ret)
			return dcp_v27_fail(s, ret);
		writel(readl(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL) |
			APPLE_DCP_COPROC_CPU_CONTROL_RUN, dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL);
		ret = dcp_v27_boot(dcp);
		if (ret)
			return dcp_v27_fail(s, ret);
	}
	ret = dcp_v27_reopen_live(dcp);
	if (ret)
		return dcp_v27_fail(s, ret);
	return 0;
}

static int dcp_v27_sleep_resume(struct apple_dcp *dcp)
{
	bool dark = dcp_v27_ext_dark(dcp->sleep_v27);
	int ret = dcp_v27_sleep_restart(dcp);

	if (dark)
		return ret;
	/* Also when the restart failed: the port can go to another pipeline. */
	dcp_v27_ext_replug(dcp, !ret);
	if (!ret && dcp_ext_idle_capable(dcp))
		dcp_ext_idle_kick(dcp);
	return ret;
}

/*
 * The sleep is over, and the last wake was a dark one whose re-entry was refused before this
 * processor suspended again: no resume made the replug the dark wake skipped. Make it now.
 */
static void dcp_v27_dark_replug_owed(struct apple_dcp *dcp)
{
	struct dcp_v27_sleep *s = dcp->sleep_v27;

	if (!s || !s->ext_dark_owed || pm_dark_wake())
		return;
	dev_info(dcp->dev, "ext %u: a dark wake ended without sleeping again: the wake's replug now\n",
		 dcp_v27_ext_nr(dcp));
	dcp_v27_ext_replug(dcp, true);
}

static bool dcp_v27_ext_idle_capable(struct apple_dcp *dcp)
{
	return dcp_v27_external(dcp) &&
	       dcp_v27_sleep_selected(dcp) &&
	       iomfb_v27_sleep_described(dcp) &&
	       v27_cycle_power &&
	       v27_cycle_disp_rewrite &&
	       v27_ext_cycles &&
	       apple_sleep_m5_dispext_power_ready(dcp->dev) &&
	       !dcp->fixed_phy && !dcp->hdmi_hpd &&
	       dcp->fixed_connector_type != DRM_MODE_CONNECTOR_HDMIA;
}

static int dcp_v27_ext_idle_prepare(struct apple_dcp *dcp)
{
	struct dcp_v27_sleep *s = dcp->sleep_v27;

	if (!s) {
		s = devm_kzalloc(dcp->dev, sizeof(*s), GFP_KERNEL);
		if (!s)
			return -ENOMEM;
		s->dcp = dcp;
		dcp->sleep_v27 = s;
	}
	return dcp_v27_sleep_endpoints_open(dcp);
}

static void dcp_v27_ext_idle_set_closed(struct apple_dcp *dcp, bool closed)
{
	unsigned int i;

	mutex_lock(&dcp->iomfb.lock);
	WRITE_ONCE(dcp->sleep_v27_closed, closed ? DCP_V27_TX_REPLIES : DCP_V27_TX_LIVE);
	mutex_unlock(&dcp->iomfb.lock);
	if (!closed)
		return;
	/*
	 * Synchronize with compact AFK admission and ring publication under
	 * each tracked endpoint lock so no in-flight compact command can slip
	 * onto compact_cmds or advance txbfr.wptr after the final settle.
	 */
	for (i = 0; i < ARRAY_SIZE(v27_sleep_endpoints); i++) {
		struct apple_dcp_afkep *ep = dcp->sleep_v27_ep[v27_sleep_endpoints[i] - 0x20];
		unsigned long flags;

		if (!ep)
			continue;
		spin_lock_irqsave(&ep->lock, flags);
		spin_unlock_irqrestore(&ep->lock, flags);
	}
}

static int dcp_v27_ext_idle_reopen_sessions(struct apple_dcp *dcp)
{
	struct dcp_v27_sleep *s = dcp->sleep_v27;
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(v27_sleep_endpoints); i++) {
		struct apple_dcp_afkep *ep = dcp->sleep_v27_ep[v27_sleep_endpoints[i] - 0x20];
		int check;

		if (!(s->closed & BIT(i)))
			continue;
		if (ep)
			read_poll_timeout(afk_v27_sleep_check, check, check != -EBUSY, 1000,
					  100 * USEC_PER_MSEC, false, ep);
		ret = afk_v27_sleep_control(ep, true);
		if (ret) {
			dev_warn(dcp->dev, "dcpext idle: V27 session %02x open: %d\n",
				 v27_sleep_endpoints[i], ret);
			return ret;
		}
		s->closed &= ~BIT(i);
	}
	return 0;
}

/*
 * Checked rollback to a live coprocessor when a clean refusal occurs before
 * RTKit idle is issued. Returns > 0 (1) if the pipe was cleanly restored so
 * the caller can defer, or a negative error if rollback itself failed.
 */
static int dcp_v27_ext_idle_rollback(struct apple_dcp *dcp, bool wake_calls, int orig_err)
{
	struct dcp_v27_sleep *s = dcp->sleep_v27;
	int ret;

	ret = dcp_v27_ext_idle_reopen_sessions(dcp);
	if (!ret && wake_calls) {
		s->ext_torn = false;
		s->ext_pipe = READ_ONCE(dcp->pipe_enabled_h17p);
		ret = dcp_v27_ext_wake_calls(s, DCP_V27_EXT_WAKE_ROLLBACK);
	}
	if (!ret)
		ret = iomfb_queue_settle(dcp, msecs_to_jiffies(1000));
	if (!ret && !apple_rtkit_v27_live(dcp->rtk))
		ret = -EUCLEAN;
	if (ret) {
		dev_err(dcp->dev, "dcpext idle: V27 rollback after %d failed: %d\n",
			orig_err, ret);
		return ret;
	}
	dcp_v27_ext_idle_set_closed(dcp, false);
	return 1;
}

static void dcp_v27_ext_idle_mailbox_stop(struct apple_dcp *dcp)
{
	if (dcp->secure_rtk && dcp->secure_answered) {
		dcp_secure_poll_stop(dcp);
		apple_rtkit_mailbox_off(dcp->secure_rtk);
	}
	apple_rtkit_mailbox_off(dcp->rtk);
}

static void dcp_v27_ext_idle_drain_endpoints(struct apple_dcp *dcp)
{
	struct dcp_v27_sleep *s = dcp->sleep_v27;
	unsigned int i;

	iomfb_queue_settle(dcp, msecs_to_jiffies(1000));
	if (s && s->ext_wq)
		flush_workqueue(s->ext_wq);
	for (i = 0; i < ARRAY_SIZE(v27_sleep_endpoints); i++) {
		struct apple_dcp_afkep *ep = dcp->sleep_v27_ep[v27_sleep_endpoints[i] - 0x20];

		if (!ep)
			continue;
		if (ep->wq)
			flush_workqueue(ep->wq);
		flush_work(&ep->service_work);
		if (ep->tx_wq)
			flush_workqueue(ep->tx_wq);
	}
}

static int dcp_v27_ext_idle_power_off_domains(struct apple_dcp *dcp)
{
	int ret;

	dcp->ext_idle_disp_saved = false;
	if (!dcp->s2r_disp_dart) {
		dev_warn(dcp->dev, "dcpext idle: missing display DART; keeping domains on\n");
		return -ENODEV;
	}
	ret = apple_dart_m5_display_snapshot(dcp->s2r_disp_dart);
	if (ret < 0) {
		dev_warn(dcp->dev, "dcpext idle: V27 display DART snapshot failed: %d\n",
			 ret);
		return ret;
	}
	dcp->ext_idle_disp_saved = true;
	ret = apple_sleep_m5_dispext_power(dcp->dev, false);
	if (ret) {
		dev_warn(dcp->dev, "dcpext idle: V27 external power off failed: %d\n", ret);
		if (ret != -ENODEV && ret != -ENOMEM) {
			dcp->ext_idle_power = DCP_EXT_POWER_UNCERTAIN;
			dcp->ext_idle_domains_off = true;
		}
		return ret;
	}
	dcp->ext_idle_power = DCP_EXT_POWER_OFF;
	dcp->ext_idle_domains_off = true;
	return 0;
}

/*
 * Runtime idle power-off for an unattached T6050 external DCP: close IOMFB
 * admission, settle callbacks, send A484 + A500, close V27 sessions, stop
 * RTKit + detach/drain mailbox RX + stop ASC CPU, cycle dart-dcp off, and
 * lower the DISPEXTN CPU/FE/SYS power domains and PMC bits. Caller holds
 * ext_idle_lock and has already darkened s2r_disp_dart and s2r_dcp_dart.
 *
 * Returns 0 on power-off, 1 if cleanly rolled back / deferred before stop,
 * or negative errno on hard failure.
 */
static int dcp_v27_ext_idle_off(struct apple_dcp *dcp)
{
	struct dcp_v27_sleep *s = dcp->sleep_v27;
	unsigned int i;
	u32 status, tx_errors;
	bool idle;
	int ret;

	if (!s || !dcp->s2r_dcp_dart || !dcp->s2r_disp_dart)
		return -ENODEV;

	dcp_v27_ext_idle_set_closed(dcp, true);
	ret = dcp_v27_sleep_settle(dcp);
	if (ret) {
		dcp_v27_ext_idle_set_closed(dcp, false);
		if (ret == -EBUSY || ret == -EAGAIN ||
		    (ret == -ETIMEDOUT && apple_rtkit_v27_live(dcp->rtk)))
			return 1;
		if (ret == -EOPNOTSUPP || ret == -ENODEV ||
		    ((ret == -EUCLEAN || ret == -EPROTO) && apple_rtkit_v27_live(dcp->rtk))) {
			dev_info(dcp->dev, "dcpext idle: unsupported V27 endpoint inventory (%d); leaving pipe on\n",
				 ret);
			WRITE_ONCE(dcp->ext_idle_unsupported, true);
			return 1;
		}
		return ret;
	}

	ret = iomfb_v27_sleep_rpc(dcp, false, false);
	if (ret) {
		dev_warn(dcp->dev, "dcpext idle: V27 A484 failed: %d\n", ret);
		if (ret == -ENOMEM || ret == -EREMOTEIO || ret == -EBUSY || ret == -EAGAIN)
			return dcp_v27_ext_idle_rollback(dcp, false, ret);
		return ret;
	}
	ret = iomfb_v27_sleep_rpc(dcp, true, false);
	if (ret) {
		dev_warn(dcp->dev, "dcpext idle: V27 A500 failed: %d\n", ret);
		if (ret == -ENOMEM || ret == -EREMOTEIO || ret == -EBUSY || ret == -EAGAIN)
			return dcp_v27_ext_idle_rollback(dcp, true, ret);
		return ret;
	}
	ret = read_poll_timeout(iomfb_channels_idle, idle, idle, 1000, 100000, false, dcp);
	if (ret) {
		dev_warn(dcp->dev, "dcpext idle: V27 calls still in flight: %d\n", ret);
		return ret;
	}

	for (i = ARRAY_SIZE(v27_sleep_endpoints); i-- > 0;) {
		struct apple_dcp_afkep *ep = dcp->sleep_v27_ep[v27_sleep_endpoints[i] - 0x20];
		int check;

		if (s->closed & BIT(i))
			continue;
		if (ep)
			read_poll_timeout(afk_v27_sleep_check, check, check != -EBUSY, 1000,
					  300 * USEC_PER_MSEC, false, ep);
		ret = afk_v27_sleep_control(ep, false);
		if (ret) {
			dev_warn(dcp->dev, "dcpext idle: V27 session %02x close: %d\n",
				 v27_sleep_endpoints[i], ret);
			if (ret == -EBUSY || ret == -EAGAIN)
				return dcp_v27_ext_idle_rollback(dcp, true, ret);
			return ret;
		}
		s->closed |= BIT(i);
	}

	/*
	 * Drain queued RX work and settle while RTKit TX is still live so any
	 * IOMFB callback ACK or AFK reply completes before strict idle closes
	 * application TX.
	 */
	apple_rtkit_flush_rx(dcp->rtk);
	ret = dcp_v27_sleep_settle(dcp);
	if (ret) {
		dev_warn(dcp->dev, "dcpext idle: V27 pre-idle settle failed: %d\n", ret);
		if (ret == -EBUSY || ret == -EAGAIN ||
		    (ret == -ETIMEDOUT && apple_rtkit_v27_live(dcp->rtk)))
			return dcp_v27_ext_idle_rollback(dcp, true, ret);
		return ret;
	}

	tx_errors = atomic_read(&dcp->tx_errors);
	if (dcp->secure_rtk && dcp->secure_answered) {
		dcp_secure_poll_stop(dcp);
		ret = apple_rtkit_idle_strict_with(dcp->rtk, dcp_secure_port_idle_strict, dcp);
	} else {
		ret = apple_rtkit_idle_strict(dcp->rtk);
	}
	if (ret) {
		dev_warn(dcp->dev, "dcpext idle: V27 RTKit idle failed: %d\n", ret);
		return ret;
	}
	ret = readl_poll_timeout(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_STATUS, status,
		(status & (APPLE_DCP_COPROC_CPU_STATUS_IDLE | APPLE_DCP_COPROC_CPU_STATUS_STOPPED)) ==
		(APPLE_DCP_COPROC_CPU_STATUS_IDLE | APPLE_DCP_COPROC_CPU_STATUS_STOPPED), 10, 5000);
	if (ret) {
		dev_warn(dcp->dev, "dcpext idle: V27 CPU did not stop (%#x)\n", status);
		return ret;
	}

	/*
	 * Pause and drain mailbox RX without setting RTKit's shutting_down
	 * flag so any late message dispatches and any failed ACK or nonempty
	 * ring is observed before powering the pipe off.
	 */
	apple_rtkit_set_recv_enabled(dcp->rtk, false);
	apple_rtkit_hold_rx(dcp->rtk);
	apple_rtkit_flush_rx(dcp->rtk);
	ret = dcp_v27_sleep_settle(dcp);
	if (!ret && atomic_read(&dcp->tx_errors) != tx_errors)
		ret = -EIO;
	if (ret) {
		dcp_v27_ext_idle_mailbox_stop(dcp);
		apple_rtkit_resume_rx(dcp->rtk);
		dcp_v27_ext_idle_drain_endpoints(dcp);
		dev_warn(dcp->dev, "dcpext idle: V27 post-idle settle failed: %d\n", ret);
		return ret;
	}
	dcp_v27_ext_idle_mailbox_stop(dcp);
	apple_rtkit_resume_rx(dcp->rtk);
	dcp_v27_ext_idle_drain_endpoints(dcp);
	dcp_s2r_cpu_stop(dcp);
	WRITE_ONCE(dcp->s2r_fw_down, true);

	ret = apple_dart_m5_display_cycle(dcp->s2r_dcp_dart, false);
	if (ret) {
		dev_warn(dcp->dev, "dcpext idle: V27 DART stop failed: %d\n", ret);
		return ret;
	}

	return dcp_v27_ext_idle_power_off_domains(dcp);
}

static int dcp_v27_ext_idle_power_on_darts(struct apple_dcp *dcp)
{
	int ret;

	if (!dcp->s2r_dcp_dart || !dcp->s2r_disp_dart)
		return -ENODEV;
	ret = apple_sleep_m5_dispext_power(dcp->dev, true);
	if (ret) {
		dev_warn(dcp->dev, "dcpext idle: V27 external power on failed: %d\n", ret);
		dcp->ext_idle_power = DCP_EXT_POWER_UNCERTAIN;
		dcp->ext_idle_domains_off = true;
		return ret;
	}
	dcp->ext_idle_power = DCP_EXT_POWER_ON;
	dcp->ext_idle_domains_off = false;
	if (dcp->ext_idle_disp_saved) {
		ret = apple_dart_m5_display_rewrite(dcp->s2r_disp_dart);
		if (ret) {
			dev_warn(dcp->dev, "dcpext idle: V27 display DART rewrite failed: %d\n",
				 ret);
			goto err_undark;
		}
		dcp->ext_idle_disp_saved = false;
	}
	ret = apple_dart_m5_display_cycle(dcp->s2r_dcp_dart, true);
	if (ret)
		goto err_undark;
	ret = apple_dart_power_dark(dcp->s2r_dcp_dart, false);
	if (ret) {
		apple_dart_power_dark(dcp->s2r_disp_dart, false);
		return ret;
	}
	return apple_dart_power_dark(dcp->s2r_disp_dart, false);

err_undark:
	apple_dart_power_dark(dcp->s2r_dcp_dart, false);
	apple_dart_power_dark(dcp->s2r_disp_dart, false);
	return ret;
}

static int dcp_v27_ext_idle_power_off_with_darts(struct apple_dcp *dcp)
{
	bool dart_stopped;
	int ret;

	ret = apple_dart_power_dark(dcp->s2r_disp_dart, true);
	if (ret) {
		apple_dart_power_dark(dcp->s2r_disp_dart, false);
		return ret;
	}
	ret = apple_dart_power_dark(dcp->s2r_dcp_dart, true);
	if (ret) {
		apple_dart_power_dark(dcp->s2r_dcp_dart, false);
		apple_dart_power_dark(dcp->s2r_disp_dart, false);
		return ret;
	}

	ret = apple_dart_m5_display_cycle(dcp->s2r_dcp_dart, false);
	dart_stopped = !ret || ret == -ETIMEDOUT;
	if (!ret)
		ret = dcp_v27_ext_idle_power_off_domains(dcp);
	if (ret && dcp->ext_idle_power == DCP_EXT_POWER_ON) {
		int un_ret = 0;

		if (dart_stopped)
			un_ret = apple_dart_m5_display_cycle(dcp->s2r_dcp_dart, true);
		un_ret = apple_dart_power_dark(dcp->s2r_dcp_dart, false) ?: un_ret;
		un_ret = apple_dart_power_dark(dcp->s2r_disp_dart, false) ?: un_ret;
		if (un_ret)
			dev_warn(dcp->dev, "dcpext idle: V27 DART unwind failed after %d: %d\n",
				 ret, un_ret);
	}
	return ret;
}

static int dcp_v27_ext_idle_boot(struct apple_dcp *dcp)
{
	u32 run_status = 0;
	int ret;

	ret = dcp_v27_ext_idle_power_on_darts(dcp);
	if (ret)
		return ret;

	ret = dcp_v27_warm_restart(dcp, true);
	if (ret == -EUCLEAN && READ_ONCE(dcp->s2r_fw_down) &&
	    !(readl(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL) &
	      APPLE_DCP_COPROC_CPU_CONTROL_RUN))
		ret = dcp_v27_warm_restart(dcp, false);
	if (!ret) {
		writel(readl(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL) |
		       APPLE_DCP_COPROC_CPU_CONTROL_RUN,
		       dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL);
		run_status = readl(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_STATUS);
		ret = dcp_v27_boot(dcp);
	}
	if (ret) {
		dev_warn(dcp->dev, "dcpext idle: V27 wake restart %d (CPU %#x); retrying\n",
			 ret, run_status);
		dcp_v27_ext_idle_mailbox_stop(dcp);
		dcp_v27_ext_idle_drain_endpoints(dcp);
		dcp_s2r_cpu_stop(dcp);
		WRITE_ONCE(dcp->s2r_fw_down, true);

		ret = dcp_v27_ext_idle_power_off_with_darts(dcp);
		if (ret)
			return ret;
		msleep(V27_EXT_RETRY_MS);
		ret = dcp_v27_ext_idle_power_on_darts(dcp);
		if (!ret)
			ret = dcp_v27_warm_restart(dcp, false);
		if (!ret) {
			writel(readl(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL) |
			       APPLE_DCP_COPROC_CPU_CONTROL_RUN,
			       dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL);
			ret = dcp_v27_boot(dcp);
		}
	}
	if (ret) {
		if (dcp->ext_idle_power == DCP_EXT_POWER_ON) {
			dcp_v27_ext_idle_mailbox_stop(dcp);
			dcp_v27_ext_idle_drain_endpoints(dcp);
			dcp_s2r_cpu_stop(dcp);
		}
		WRITE_ONCE(dcp->s2r_fw_down, true);
		return ret;
	}
	WRITE_ONCE(dcp->s2r_fw_down, false);
	return 0;
}

/*
 * Firmware-27 T6050 external DCPs require a full RTKit + domain power cycle
 * after the opening A500(wake) before A489/A484/A115, matching system-sleep
 * resume (dcp_v27_rtkit_cycle()); without it, a display plugged after waking
 * stalls before hotplug notification. Keep both DARTs dark across the power
 * drop because runtime IOMMU users remain active outside system suspend.
 */
static int dcp_v27_ext_idle_cycle(struct apple_dcp *dcp)
{
	struct dcp_v27_sleep *s = dcp->sleep_v27;
	unsigned int i;
	u32 status, tx_errors;
	int ret;

	KUNIT_STATIC_STUB_REDIRECT(dcp_v27_ext_idle_cycle, dcp);

	if (!s || !dcp->s2r_dcp_dart || !dcp->s2r_disp_dart)
		return -ENODEV;
	if (s->cycle_failed)
		return -ECANCELED;

	for (i = ARRAY_SIZE(v27_sleep_endpoints); i-- > 0;) {
		struct apple_dcp_afkep *ep = dcp->sleep_v27_ep[v27_sleep_endpoints[i] - 0x20];
		int check;

		if (s->closed & BIT(i))
			continue;
		if (ep)
			read_poll_timeout(afk_v27_sleep_check, check, check != -EBUSY, 1000,
					  300 * USEC_PER_MSEC, false, ep);
		ret = afk_v27_sleep_control(ep, false);
		if (ret) {
			dev_warn(dcp->dev, "dcpext idle: V27 wake cycle session %02x close: %d\n",
				 v27_sleep_endpoints[i], ret);
			goto out_fail;
		}
		s->closed |= BIT(i);
	}

	apple_rtkit_flush_rx(dcp->rtk);
	ret = dcp_v27_sleep_settle(dcp);
	if (ret) {
		dev_warn(dcp->dev, "dcpext idle: V27 wake cycle pre-idle settle failed: %d\n", ret);
		goto out_fail;
	}

	tx_errors = atomic_read(&dcp->tx_errors);
	if (dcp->secure_rtk && dcp->secure_answered) {
		dcp_secure_poll_stop(dcp);
		ret = apple_rtkit_idle_strict_with(dcp->rtk, dcp_secure_port_idle_strict, dcp);
	} else {
		ret = apple_rtkit_idle_strict(dcp->rtk);
	}
	if (ret) {
		dev_warn(dcp->dev, "dcpext idle: V27 wake cycle RTKit idle failed: %d\n", ret);
		goto out_fail;
	}
	ret = readl_poll_timeout(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_STATUS, status,
		(status & (APPLE_DCP_COPROC_CPU_STATUS_IDLE | APPLE_DCP_COPROC_CPU_STATUS_STOPPED)) ==
		(APPLE_DCP_COPROC_CPU_STATUS_IDLE | APPLE_DCP_COPROC_CPU_STATUS_STOPPED), 10, 5000);
	if (ret) {
		dev_warn(dcp->dev, "dcpext idle: V27 wake cycle CPU did not stop (%#x)\n", status);
		goto out_fail;
	}

	apple_rtkit_set_recv_enabled(dcp->rtk, false);
	apple_rtkit_hold_rx(dcp->rtk);
	apple_rtkit_flush_rx(dcp->rtk);
	ret = dcp_v27_sleep_settle(dcp);
	if (!ret && atomic_read(&dcp->tx_errors) != tx_errors)
		ret = -EIO;
	dcp_v27_ext_idle_mailbox_stop(dcp);
	apple_rtkit_resume_rx(dcp->rtk);
	dcp_v27_ext_idle_drain_endpoints(dcp);
	dcp_s2r_cpu_stop(dcp);
	WRITE_ONCE(dcp->s2r_fw_down, true);
	if (ret) {
		dev_warn(dcp->dev, "dcpext idle: V27 wake cycle post-idle settle failed: %d\n", ret);
		goto out_fail;
	}

	ret = dcp_v27_ext_idle_power_off_with_darts(dcp);
	if (ret)
		goto out_fail;

	if (v27_cycle_hold_ms)
		msleep(min(v27_cycle_hold_ms, 10000U));

	ret = dcp_v27_ext_idle_boot(dcp);
	if (ret)
		goto out_fail;

	ret = dcp_v27_ext_idle_reopen_sessions(dcp);
	if (ret)
		goto out_fail;

	dev_dbg(dcp->dev, "dcpext idle: V27 wake cycled coprocessor\n");
	return 0;

out_fail:
	s->cycle_failed = true;
	return ret;
}

static int dcp_v27_ext_idle_wake(struct apple_dcp *dcp)
{
	struct dcp_v27_sleep *s = dcp->sleep_v27;
	int ret;

	if (!s || !dcp->s2r_dcp_dart || !dcp->s2r_disp_dart)
		return -ENODEV;

	ret = dcp_v27_ext_idle_boot(dcp);
	if (ret)
		return ret;

	ret = dcp_v27_ext_idle_reopen_sessions(dcp);
	if (ret)
		goto out_fail;
	s->cycle_failed = false;
	s->ext_torn = false;
	s->ext_pipe = READ_ONCE(dcp->pipe_enabled_h17p);
	ret = dcp_v27_ext_wake_calls(s, DCP_V27_EXT_WAKE_IDLE);
	if (!ret)
		ret = iomfb_queue_settle(dcp, msecs_to_jiffies(1000));
	if (ret)
		goto out_fail;
	dcp_v27_ext_idle_set_closed(dcp, false);
	return 0;

out_fail:
	if (!READ_ONCE(dcp->s2r_fw_down) && dcp->ext_idle_power == DCP_EXT_POWER_ON) {
		dcp_v27_ext_idle_mailbox_stop(dcp);
		dcp_v27_ext_idle_drain_endpoints(dcp);
		dcp_s2r_cpu_stop(dcp);
		WRITE_ONCE(dcp->s2r_fw_down, true);
	}
	return ret;
}

/*
 * Firmware-27 internal panel soft power-off on DPMS off: selected by hardware
 * and DT display-power properties (not the board system-sleep profile).
 * Runs the display stage + plain A484(0) off while SYSTEM_RUNNING outside
 * system PM transitions, and restores power on DPMS on (with wake presentation)
 * or before deep sleep / teardown (without lighting a blanked screen).
 */
static bool dcp_v27_dpms_capable(struct apple_dcp *dcp)
{
	return dcp && !dcp->external && !dcp_v27_external(dcp) &&
	       dcp_has_panel(dcp) && dcp->hw.adopt_live_session &&
	       dcp->fw_compat == DCP_FIRMWARE_V_27_0 &&
	       dcp->hw.iomfb_method_profile == DCP_IOMFB_METHODS_DEFAULT &&
	       dcp->v27_methods && iomfb_v27_display_described(dcp);
}

static void dcp_v27_dpms_off_locked(struct apple_dcp *dcp)
{
	int ret;

	lockdep_assert_held(&dcp->s2r_prewarm_lock);
	if (system_state != SYSTEM_RUNNING ||
	    dcp->v27_dpms_pm_suspend || dcp->dpms_powered_off ||
	    READ_ONCE(dcp->s2r_fw_down) || !dcp_v27_dpms_capable(dcp) ||
	    dcp->v27_dpms_soft_off || !READ_ONCE(dcp->pipe_enabled_h17p) ||
	    READ_ONCE(dcp->crashed))
		return;

	iomfb_edr_wind_down_v27(dcp);
	iomfb_pause_presentation(dcp, true);
	ret = iomfb_queue_settle(dcp, msecs_to_jiffies(500));
	if (ret) {
		iomfb_pause_presentation(dcp, false);
		dev_warn(dcp->dev, "V27 DPMS off: queue settle failed: %d\n", ret);
		return;
	}
	dcp_v27_display_stage(dcp, false, false, false);
	ret = iomfb_v27_sleep_plain(dcp, false);
	if (ret == -ETIMEDOUT) {
		/*
		 * A timed-out A484(0) may still complete asynchronously in
		 * firmware. Keep presentation paused and mark the panel off
		 * so the next enable or PM handoff reconciles via A484(1).
		 */
		dev_warn(dcp->dev, "V27 DPMS off: plain A484(0) timed out; deferring recovery to wake\n");
		iomfb_edr_poweroff_v27(dcp);
		WRITE_ONCE(dcp->v27_dpms_soft_off, true);
		WRITE_ONCE(dcp->v27_dpms_uncertain, true);
		return;
	}
	if (ret) {
		dev_warn(dcp->dev, "V27 DPMS off: plain A484(0) failed: %d\n", ret);
		iomfb_pause_presentation(dcp, false);
		return;
	}
	WRITE_ONCE(dcp->v27_keep_mode, false);
	WRITE_ONCE(dcp->v27_dpms_soft_off, true);
	WRITE_ONCE(dcp->v27_dpms_uncertain, false);
	dev_dbg(dcp->dev, "V27 DPMS: panel soft-powered off\n");
}

static int dcp_v27_dpms_on_locked(struct apple_dcp *dcp, bool present)
{
	int ret;

	lockdep_assert_held(&dcp->s2r_prewarm_lock);
	if (!dcp->v27_dpms_soft_off)
		return 0;

	dcp_v27_display_stage(dcp, false, false, false);
	dcp_v27_wake_expect(dcp);
	ret = iomfb_v27_sleep_plain(dcp, true);
	if (!ret)
		ret = iomfb_queue_settle(dcp, msecs_to_jiffies(1000));
	if (ret) {
		WRITE_ONCE(dcp->crashed, true);
		dev_err(dcp->dev, "V27 DPMS on: plain A484(1) recovery failed, keeping presentation paused: %d\n",
			ret);
		return ret;
	}
	if (present)
		WRITE_ONCE(dcp->v27_keep_mode, true);
	WRITE_ONCE(dcp->v27_dpms_soft_off, false);
	WRITE_ONCE(dcp->v27_dpms_uncertain, false);
	iomfb_pause_presentation(dcp, false);
	if (present) {
		iomfb_v27_wake_present(dcp);
		dcp->brightness.update = true;
	}
	dev_dbg(dcp->dev, "V27 DPMS: panel soft-powered on (present=%d)\n", present);
	return 0;
}

static int dcp_v27_dpms_prepare(struct apple_dcp *dcp, bool deep_sleep)
{
	int ret = 0;

	if (!dcp_v27_dpms_capable(dcp))
		return 0;

	guard(mutex)(&dcp->s2r_prewarm_lock);
	dcp->v27_dpms_pm_suspend = true;
	/*
	 * Firmware-driven deep sleep requires pipe_enabled_h17p == 1 before
	 * taking over the panel; restore power state without replaying a lit
	 * frame so a blanked panel stays dark. For s2idle, leave an already
	 * soft-powered-off panel off unless its state is uncertain.
	 */
	if (dcp->v27_dpms_soft_off && (deep_sleep || dcp->v27_dpms_uncertain)) {
		ret = dcp_v27_dpms_on_locked(dcp, false);
		if (ret) {
			dcp->v27_dpms_pm_suspend = false;
			return ret;
		}
		WRITE_ONCE(dcp->v27_dpms_was_soft_off, true);
	}
	return 0;
}

static void dcp_v27_dpms_complete(struct apple_dcp *dcp)
{
	if (!dcp_v27_dpms_capable(dcp))
		return;

	guard(mutex)(&dcp->s2r_prewarm_lock);
	dcp->v27_dpms_pm_suspend = false;
	if (dcp->v27_dpms_was_soft_off) {
		WRITE_ONCE(dcp->v27_dpms_was_soft_off, false);
		dcp_v27_dpms_off_locked(dcp);
	}
}

static void dcp_v27_dpms_handoff(struct apple_dcp *dcp)
{
	if (!dcp || !READ_ONCE(dcp->v27_dpms_soft_off))
		return;
	guard(mutex)(&dcp->s2r_prewarm_lock);
	dcp_v27_dpms_on_locked(dcp, false);
}
#else
static void dcp_v27_dark_replug_owed(struct apple_dcp *dcp) { }
static bool dcp_v27_sleep_selected(struct apple_dcp *dcp) { return false; }
static bool dcp_v27_sleep_active(struct apple_dcp *dcp) { return false; }
static void dcp_v27_sleep_invalidate(struct apple_dcp *dcp) { }
static int dcp_v27_sleep_suspend(struct apple_dcp *dcp) { return -EOPNOTSUPP; }
static int dcp_v27_sleep_resume(struct apple_dcp *dcp) { return -EOPNOTSUPP; }
static bool dcp_v27_ext_idle_capable(struct apple_dcp *dcp) { return false; }
static int dcp_v27_ext_idle_prepare(struct apple_dcp *dcp) { return -EOPNOTSUPP; }
static int dcp_v27_ext_idle_off(struct apple_dcp *dcp) { return -EOPNOTSUPP; }
static int dcp_v27_ext_idle_wake(struct apple_dcp *dcp) { return -EOPNOTSUPP; }
static int dcp_v27_dpms_prepare(struct apple_dcp *dcp, bool deep_sleep) { return 0; }
static void dcp_v27_dpms_complete(struct apple_dcp *dcp) { }
static void dcp_v27_dpms_handoff(struct apple_dcp *dcp) { }
static void dcp_v27_dpms_off_locked(struct apple_dcp *dcp) { }
static int dcp_v27_dpms_on_locked(struct apple_dcp *dcp, bool present) { return 0; }
#endif

/*
 * Firmware 27 display sleep with the DCP stopped at its own suspend (T6030). macOS 27.2 stops
 * every DCP before the enclave's sleep (the t5 trace of J516s), and the sleep's checks before
 * its .enter want the internal one stopped. So, from this device's suspend, after the DRM
 * device's: the panel's own power state off, answered once it no longer scans out; the sleep's
 * calls; RTKit idle and RUN off; the DARTs held; the display domains off with their retention
 * set. From its resume, whether the sleep happened or was given up before its commit, the
 * same way: the domains up, the DARTs back, the firmware restarted warm and the wake's calls.
 * The DRM device's resume then powers the panel on with its CRTC and sets its mode. Each call
 * and check before the idle refuses the sleep with the firmware running; past the idle only a
 * power cycle brings it back.
 */
#if IS_ENABLED(CONFIG_APPLE_SOC_SLEEP)

/* A power word's fields, as macOS writes them around the stop */
#define DCP_PS_ACTUAL		GENMASK(7, 4)
#define DCP_PS_FLAGS		GENMASK(9, 8)
#define DCP_PS_STATE		GENMASK(11, 0)
#define DCP_PS_AUTO_ENABLE	BIT(28)
#define DCP_PS_ACTIVE		0xf

/* The CPU's two retention words, as macOS writes them for its power gate and after it */
#define DCP_RET_FF_GATED	3
#define DCP_RET_MEM_GATED	0
#define DCP_RET_FF_ON		0
#define DCP_RET_MEM_ON		1

/* The least time the domains stay off before they go on again: macOS's is about 10 ms. */
#define V27_EARLY_HOLD_MS	12
#define V27_EARLY_POWER_US	50000

/* The DCP's power domain and its two parents, leaf first. */
enum { V27_EARLY_PS_SYS = 2, V27_EARLY_PS_N };

struct dcp_v27_early {
	/* The firmware's DART and the display's, held while the domains are off */
	struct apple_dart_v27_cycle *firmware, *display;
	/*
	 * Each DART that came back without what it held, left dark and gated: the firmware
	 * never runs again until a reboot. Kept across sleeps, as the stopped CPU is.
	 */
	bool firmware_lost, display_lost;
	/* The domains' floors, cleared for the power cycle as macOS has them, until put back */
	u32 min[V27_EARLY_PS_N];
	bool min_saved;
	/* When the last domain read off */
	ktime_t off_at;
	bool closed, workers_off, soft_off;
	/* RUN off by this sleep, and the domains lowered by it: the resume undoes both. */
	bool stopped, powered_off;
	/* Include a domain whose request timed out. Its parent can still be live. */
	unsigned int domains_touched;
	/* The sleep's steps, each with its result and time, for one line. */
	char steps[384];
	unsigned int steps_len;
	ktime_t steps_start;
};

/* Firmware 27.2, whose ABI the DT's sleep arguments are: its method table, by identity. */
static bool dcp_v27_early_selected(struct apple_dcp *dcp)
{
	return dcp->hw.v27_early_stop && dcp->fw_compat == DCP_FIRMWARE_V_27_0 &&
	       dcp->v27_methods && dcp->v27_methods == iomfb_v27_methods("27.2.0") &&
	       dcp->hw.adopt_live_session && !dcp->external &&
	       iomfb_v27_sleep_methods_complete(dcp->v27_methods) &&
	       iomfb_v27_sleep_described(dcp) &&
	       of_property_present(dcp->dev->of_node, "apple,display-power");
}

/* Stopped by a suspend: its resume starts it, and nothing else talks to it until then. */
static bool dcp_v27_early_held(struct apple_dcp *dcp)
{
	return dcp->v27_early && (dcp->v27_early->closed || dcp->v27_early->stopped);
}

/*
 * The service endpoints macOS 27.2 runs on the J516S internal DCP besides IOMFB (0x37) and the
 * system endpoint (s2r-full-boot-2): it starts them at boot, the DCP posts on 0x24, 0x27, 0x28,
 * 0x29 and 0x2b when it powers its display off (-156,953 ms), and at the DCP's halt macOS drains
 * each one, 0x31 then 0x2b down to 0x20 (-139,029 ms). Linux ran none of them, and with the PMP
 * running the PMP crashed ("PTD abort") at that power-off.
 */
static const u8 dcp_v27_early_service_eps[] = {
	0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27, 0x28, 0x29, 0x2a, 0x2b, 0x31,
};


/* Whatever the DCP announces on them is taken; its reports are consumed, its calls unanswered. */
static int dcp_v27_early_any_report(struct apple_epic_service *service, enum epic_subtype type,
				    const void *data, size_t data_size)
{
	return 0;
}

static const struct apple_epic_service_ops dcp_v27_early_any_service[] = {
	{ .name = "*", .report = dcp_v27_early_any_report },
	{},
};

static void dcp_v27_early_panel_init(struct apple_epic_service *service,
				     const char *name, const char *class, s64 unit)
{
	dev_info(service->ep->dcp->dev, "V27 panel: ep %02x iface %u: %s (%s)\n",
		 service->ep->endpoint, service->channel, name ?: "", class ?: "");
}

static const struct apple_epic_service_ops dcp_v27_early_panel_service[] = {
	{
		.name = "*",
		.init = dcp_v27_early_panel_init,
		.report = dcp_v27_early_any_report,
		.reusable = true,
	},
	{},
};

#define V27_EARLY_PANEL_CALL_MS		500
#define V27_EARLY_VIDEO_OPEN_DEFAULT_US	10000
#define V27_EARLY_VIDEO_OPEN_MAX_US	100000

struct dcp_v27_early_panel_call {
	u16 group;
	u32 command;
	u32 len;
	const char *word4;
};

static const struct dcp_v27_early_panel_call dcp_v27_early_device_call = { 0, 0xc, 0x50 };
static const struct dcp_v27_early_panel_call dcp_v27_early_controller_call = { 0, 0xc, 0x20 };
static const struct dcp_v27_early_panel_call dcp_v27_early_sac_call = { 0, 0x7, 0x10 };
static const struct dcp_v27_early_panel_call dcp_v27_early_hdcp_call = {
	4, 0x6, 0x20, "apple,panel-hdcp-open-arg"
};

struct dcp_v27_early_panel_call_work {
	struct work_struct work;
	struct apple_epic_service *service;
	const struct dcp_v27_early_panel_call *call;
};

static void dcp_v27_early_panel_call_worker(struct work_struct *work)
{
	struct dcp_v27_early_panel_call_work *w =
		container_of(work, struct dcp_v27_early_panel_call_work, work);
	struct apple_epic_service *service = w->service;
	struct apple_dcp *dcp = service->ep->dcp;
	ktime_t start = ktime_get();
	void *data;
	int ret = -ENOMEM;

	data = kzalloc(w->call->len, GFP_KERNEL);
	if (data) {
		u32 word4 = 0;

		if (w->call->word4 && w->call->len >= 5 * sizeof(u32) &&
		    !of_property_read_u32(dcp->dev->of_node, w->call->word4, &word4))
			((__le32 *)data)[4] = cpu_to_le32(word4);
		ret = afk_service_call_timeout(service, w->call->group, w->call->command,
					       data, w->call->len, 0, data, w->call->len, 0,
					       V27_EARLY_PANEL_CALL_MS);
		kfree(data);
	}
	dev_info(dcp->dev, "V27 panel: ep %02x iface %u call %u:%#x: %d in %lld ms\n",
		 service->ep->endpoint, service->channel, w->call->group, w->call->command,
		 ret, ktime_ms_delta(ktime_get(), start));
	afk_service_put(service);
	kfree(w);
}

static void dcp_v27_early_panel_queue_call(struct apple_epic_service *service,
					   const struct dcp_v27_early_panel_call *call)
{
	struct apple_dcp *dcp = service->ep->dcp;
	struct dcp_v27_early_panel_call_work *w;

	if (!dcp->panelav_wq)
		return;
	w = kzalloc(sizeof(*w), GFP_KERNEL);
	if (!w)
		return;
	w->service = afk_service_get(service);
	if (!w->service) {
		kfree(w);
		return;
	}
	w->call = call;
	INIT_WORK(&w->work, dcp_v27_early_panel_call_worker);
	/* Not on the endpoint's own queue: the reply arrives there. */
	queue_work(dcp->panelav_wq, &w->work);
}

static void dcp_v27_early_device_init(struct apple_epic_service *service,
				      const char *name, const char *class, s64 unit)
{
	dcp_v27_early_panel_init(service, name, class, unit);
	dcp_v27_early_panel_queue_call(service, &dcp_v27_early_device_call);
}

static void dcp_v27_early_controller_init(struct apple_epic_service *service,
					  const char *name, const char *class, s64 unit)
{
	dcp_v27_early_panel_init(service, name, class, unit);
	dcp_v27_early_panel_queue_call(service, &dcp_v27_early_controller_call);
}

static void dcp_v27_early_sac_init(struct apple_epic_service *service,
				   const char *name, const char *class, s64 unit)
{
	dcp_v27_early_panel_init(service, name, class, unit);
	dcp_v27_early_panel_queue_call(service, &dcp_v27_early_sac_call);
}

static void dcp_v27_early_hdcp_init(struct apple_epic_service *service,
				    const char *name, const char *class, s64 unit)
{
	dcp_v27_early_panel_init(service, name, class, unit);
	if (of_property_present(service->ep->dcp->dev->of_node, dcp_v27_early_hdcp_call.word4))
		dcp_v27_early_panel_queue_call(service, &dcp_v27_early_hdcp_call);
}

struct dcp_v27_early_video_open_work {
	struct work_struct work;
	struct apple_epic_service *service;
};

static void dcp_v27_early_video_open_worker(struct work_struct *work)
{
	struct dcp_v27_early_video_open_work *w =
		container_of(work, struct dcp_v27_early_video_open_work, work);
	struct apple_epic_service *service = w->service;
	struct apple_dcp *dcp = service->ep->dcp;
	u32 wait_us = V27_EARLY_VIDEO_OPEN_DEFAULT_US;
	int ret;

	of_property_read_u32(dcp->dev->of_node, "apple,panel-video-open-delay-us", &wait_us);
	if (wait_us > V27_EARLY_VIDEO_OPEN_MAX_US)
		wait_us = V27_EARLY_VIDEO_OPEN_DEFAULT_US;
	if (wait_us)
		usleep_range(wait_us, wait_us + 300);
	if (READ_ONCE(service->enabled) && !READ_ONCE(service->torndown)) {
		ret = afk_service_open(service);
		if (ret) {
			dev_warn(dcp->dev, "V27 panel: video interface %u OPEN failed: %d\n",
				 service->channel, ret);
		} else {
			complete(&dcp->v27_wake_video);
			dev_info(dcp->dev, "V27 panel: video interface %u opened (delay %u us)\n",
				 service->channel, wait_us);
		}
	}
	afk_service_put(service);
	kfree(w);
}

static void dcp_v27_early_video_init(struct apple_epic_service *service,
				     const char *name, const char *class, s64 unit)
{
	struct apple_dcp *dcp = service->ep->dcp;
	struct dcp_v27_early_video_open_work *w;

	dcp_v27_early_panel_init(service, name, class, unit);
	if (!dcp->panelav_wq)
		return;
	w = kzalloc(sizeof(*w), GFP_KERNEL);
	if (!w)
		return;
	w->service = afk_service_get(service);
	if (!w->service) {
		kfree(w);
		return;
	}
	INIT_WORK(&w->work, dcp_v27_early_video_open_worker);
	queue_work(dcp->panelav_wq, &w->work);
}

static int dcp_v27_early_sac_call_v2(struct apple_epic_service *service, u16 group,
				     u32 command, const void *data, size_t size,
				     void *reply, size_t room)
{
	if (group != 1 || command)
		return -EOPNOTSUPP;
	memcpy(reply, data, min(size, room));
	memset(reply, 0, min_t(size_t, room, sizeof(u64)));
	return 0;
}

static const struct apple_epic_service_ops dcp_v27_early_panel_named_ops[] = {
	{
		.name = "dcpav-controller-epic",
		.reusable = true,
		.init = dcp_v27_early_controller_init,
		.report = dcp_v27_early_any_report,
	},
	{
		.name = "dcpdp-controller-epic",
		.reusable = true,
		.init = dcp_v27_early_panel_init,
		.report = dcp_v27_early_any_report,
	},
	{
		.name = "dcpav-power-epic",
		.reusable = true,
		.init = dcp_v27_early_panel_init,
		.report = dcp_v27_early_any_report,
	},
	{
		.name = "dcpav-sac-epic",
		.reusable = true,
		.init = dcp_v27_early_sac_init,
		.call_v2 = dcp_v27_early_sac_call_v2,
		.report = dcp_v27_early_any_report,
	},
	{
		.name = "dcpav-device-epic",
		.reusable = true,
		.init = dcp_v27_early_panel_init,
		.report = dcp_v27_early_any_report,
	},
	{
		.name = "dcpdp-device-epic",
		.reusable = true,
		.init = dcp_v27_early_device_init,
		.report = dcp_v27_early_any_report,
	},
	{
		.name = "dcpav-service-epic",
		.reusable = true,
		.init = dcp_v27_early_panel_init,
		.report = dcp_v27_early_any_report,
	},
	{
		.name = "dcpdp-service-epic",
		.reusable = true,
		.init = dcp_v27_early_panel_init,
		.report = dcp_v27_early_any_report,
	},
	{
		.name = "dcpav-video-interface-epic",
		.reusable = true,
		.open_later = true,
		.init = dcp_v27_early_video_init,
		.report = dcp_v27_early_any_report,
	},
	{
		.name = "dcpdptx-hdcp-interface",
		.reusable = true,
		.init = dcp_v27_early_hdcp_init,
		.report = dcp_v27_early_any_report,
	},
	{},
};

/*
 * J516c, 27.2. A display power cycle announces the five singleton panel
 * services on fresh channels; match EPIC name so only an opened successor
 * of the same service retires its old slot.
 */
static const struct apple_epic_service_ops dcp_t6031_panel_named_ops[] = {
	{
		.name = "dcpav-controller-epic",
		.reusable = true,
		.init = dcp_v27_early_controller_init,
		.report = dcp_v27_early_any_report,
	},
	{
		.name = "dcpdp-controller-epic",
		.reusable = true,
		.init = dcp_v27_early_panel_init,
		.report = dcp_v27_early_any_report,
	},
	{
		.name = "dcpav-power-epic",
		.reusable = true,
		.init = dcp_v27_early_panel_init,
		.report = dcp_v27_early_any_report,
	},
	{
		.name = "dcpav-sac-epic",
		.reusable = true,
		.init = dcp_v27_early_sac_init,
		.call_v2 = dcp_v27_early_sac_call_v2,
		.report = dcp_v27_early_any_report,
	},
	{
		.name = "dcpav-device-epic",
		.reusable = true,
		.singleton = true,
		.init = dcp_v27_early_panel_init,
		.report = dcp_v27_early_any_report,
	},
	{
		.name = "dcpdp-device-epic",
		.reusable = true,
		.singleton = true,
		.init = dcp_v27_early_device_init,
		.report = dcp_v27_early_any_report,
	},
	{
		.name = "dcpav-service-epic",
		.reusable = true,
		.singleton = true,
		.init = dcp_v27_early_panel_init,
		.report = dcp_v27_early_any_report,
	},
	{
		.name = "dcpdp-service-epic",
		.reusable = true,
		.singleton = true,
		.init = dcp_v27_early_panel_init,
		.report = dcp_v27_early_any_report,
	},
	{
		.name = "dcpav-video-interface-epic",
		.reusable = true,
		.singleton = true,
		.open_later = true,
		.init = dcp_v27_early_video_init,
		.report = dcp_v27_early_any_report,
	},
	{
		.name = "dcpdptx-hdcp-interface",
		.reusable = true,
		.init = dcp_v27_early_hdcp_init,
		.report = dcp_v27_early_any_report,
	},
	{},
};

static void dcp_v27_early_video_destroy_wq(void *data)
{
	destroy_workqueue(data);
}

/* From the DCP's start, once its system endpoint runs. */
static int dcp_v27_early_services_start(struct apple_dcp *dcp)
{
	struct apple_dcp_afkep *eps[ARRAY_SIZE(dcp_v27_early_service_eps)] = {};
	bool j516s = dcp->hw.v27_early_stop;
	unsigned int i, started = 0;
	char list[64] = "";
	size_t len = 0;
	int ret;

	if (!dcp_v27_early_selected(dcp))
		return 0;
	for (i = 0; i < ARRAY_SIZE(dcp_v27_early_service_eps); i++) {
		u8 id = dcp_v27_early_service_eps[i];
		bool panel = j516s && id >= 0x24 && id <= 0x2b;
		const struct apple_epic_service_ops *ops = panel ? dcp_v27_early_panel_named_ops :
								 dcp_v27_early_any_service;
		struct apple_dcp_afkep *ep;

		if (!apple_rtkit_has_endpoint(dcp->rtk, id) ||
		    apple_rtkit_endpoint_started(dcp->rtk, id))
			continue;
		if (panel && dcp->hw.s2r_layout == &dcp_s2r_t6031)
			ops = dcp_t6031_panel_named_ops;
		ep = afk_init(dcp, id, ops);
		if (IS_ERR(ep)) {
			dev_warn(dcp->dev, "V27: service endpoint %#x not set up: %ld\n", id,
				 PTR_ERR(ep));
			continue;
		}
		/* The announcement path matches names exactly: take every one here. */
		ep->match_epic_name = panel;
		ep->inline_v2 = panel;
		ep->unmatched_ops = panel ? dcp_v27_early_panel_service :
					    dcp_v27_early_any_service;
		ep->j516s_panel_service = panel;
		eps[i] = ep;
	}
	/* Destroyed before the endpoints: any delayed panel OPEN ends first. */
	if (j516s && !dcp->panelav_wq) {
		dcp->panelav_wq = alloc_workqueue("apple-dcp-panelav", WQ_UNBOUND, 0);
		if (dcp->panelav_wq) {
			ret = devm_add_action_or_reset(dcp->dev, dcp_v27_early_video_destroy_wq,
						       dcp->panelav_wq);
			if (ret) {
				dcp->panelav_wq = NULL;
				dev_warn(dcp->dev, "V27: panel AV workqueue registration failed: %d\n",
					 ret);
			}
		} else {
			dev_warn(dcp->dev, "V27: panel AV workqueue allocation failed\n");
		}
	}
	for (i = 0; i < ARRAY_SIZE(dcp_v27_early_service_eps); i++) {
		u8 id = dcp_v27_early_service_eps[i];
		struct apple_dcp_afkep *ep = eps[i];

		if (!ep)
			continue;
		if (ep->j516s_panel_service && !dcp->panelav_wq)
			ep->ops = dcp_v27_early_panel_service;
		/* Routed before the first message can come (dcp_afkep()). */
		WRITE_ONCE(dcp->v27_early_svc_ep[id - 0x20], ep);
		ret = afk_start(ep);
		if (ret) {
			dev_warn(dcp->dev, "V27: service endpoint %#x not started: %d\n", id, ret);
			continue;
		}
		started++;
		if (len < sizeof(list) - 1)
			len += scnprintf(list + len, sizeof(list) - len, " %02x", id);
	}
	dev_info(dcp->dev, "V27: %u service endpoints started, as macOS:%s\n", started,
		 len ? list : " none");
	return 0;
}

/* Wait for the PMP to accept the display vote before IOMFB starts. */

static int dcp_v27_early_pmp_wait(struct apple_dcp *dcp)
{
	struct device_node *entry;
	ktime_t start = ktime_get();
	int ret;

	if (!dcp_v27_early_selected(dcp))
		return 0;
	entry = of_parse_phandle(dcp->dev->of_node, "apple,pmp-report", 0);
	if (!entry)
		return 0;
	ret = apple_pmp_report_wait_ready(entry, msecs_to_jiffies(30000));
	of_node_put(entry);
	dev_info(dcp->dev, "V27: waited %lld ms for the PMP before the IOMFB start: %d\n",
		 ktime_ms_delta(ktime_get(), start), ret);
	return ret == -EPROBE_DEFER ? ret : 0;
}

/* Everything the service endpoints received, consumed: their receive work joined. */
static void dcp_v27_early_services_flush(struct apple_dcp *dcp)
{
	unsigned int i;

	apple_rtkit_flush_rx(dcp->rtk);
	for (i = 0; i < ARRAY_SIZE(dcp->v27_early_svc_ep); i++) {
		struct apple_dcp_afkep *ep = READ_ONCE(dcp->v27_early_svc_ep[i]);

		if (ep)
			flush_workqueue(ep->wq);
	}
	if (dcp->panelav_wq)
		flush_workqueue(dcp->panelav_wq);
}

/* The PMP's display request (apple,pmp-report), set or withdrawn and acknowledged. */
static int dcp_v27_early_disp_request(struct apple_dcp *dcp, bool on)
{
	bool verify = on && pm_resume_via_firmware() && dcp->hw.v27_early_stop;
	struct device_node *entry;
	int ret;

	if (verify) {
		ret = apple_sleep_pmp_wake_error();
		if (ret)
			return ret;
	}
	entry = of_parse_phandle(dcp->dev->of_node, "apple,pmp-report", 0);
	if (!entry)
		return verify ? -ENODEV : 0;
	ret = apple_pmp_report_entry_request(entry, on);
	if (!ret && verify)
		ret = apple_pmp_report_check_t6030_ack(entry);
	if (ret && verify) {
		int withdraw = apple_pmp_report_entry_request(entry, false);

		if (withdraw)
			dev_warn(dcp->dev, "DISP withdrawal after failed wake vote: %d\n", withdraw);
	}
	of_node_put(entry);
	return ret;
}

/* Notes a step of the sleep, "name result@ms", and passes its result on. */
static int dcp_v27_early_step(struct dcp_v27_early *e, const char *what, int ret)
{
	if (e->steps_len < sizeof(e->steps) - 1)
		e->steps_len += scnprintf(e->steps + e->steps_len,
					  sizeof(e->steps) - e->steps_len, " %s %d@%lld", what,
					  ret, ktime_ms_delta(ktime_get(), e->steps_start));
	return ret;
}

/*
 * The AFK endpoints this driver has brought up. Their commands are answered before the idle,
 * and their workers have run once the mailbox is off.
 */
static unsigned int dcp_v27_early_endpoints(struct apple_dcp *dcp,
					    struct apple_dcp_afkep **eps, unsigned int max)
{
	struct apple_dcp_afkep *fixed[] = {
		dcp->systemep, dcp->ibootep, dcp->dcpavservep, dcp->avep, dcp->dptxep,
		dcp->dptx_controller_ep, dcp->dpavctrlep,
	};
	unsigned int i, j, n = 0;

	for (i = 0; i < ARRAY_SIZE(fixed) + ARRAY_SIZE(dcp->panelav) +
		    ARRAY_SIZE(dcp->v27_early_svc_ep) && n < max; i++) {
		struct apple_dcp_afkep *ep;

		if (i < ARRAY_SIZE(fixed))
			ep = fixed[i];
		else if (i < ARRAY_SIZE(fixed) + ARRAY_SIZE(dcp->panelav))
			ep = READ_ONCE(dcp->panelav[i - ARRAY_SIZE(fixed)]);
		else
			ep = READ_ONCE(dcp->v27_early_svc_ep[i - ARRAY_SIZE(fixed) -
							     ARRAY_SIZE(dcp->panelav)]);

		if (IS_ERR_OR_NULL(ep))
			continue;
		for (j = 0; j < n && eps[j] != ep; j++)
			;
		if (j == n)
			eps[n++] = ep;
	}
	return n;
}

static void dcp_v27_early_endpoints_flush(struct apple_dcp *dcp)
{
	struct apple_dcp_afkep *eps[0x28];
	unsigned int n = dcp_v27_early_endpoints(dcp, eps, ARRAY_SIZE(eps)), i;

	for (i = 0; i < n; i++)
		flush_workqueue(eps[i]->wq);
}

/*
 * Every command of those endpoints answered within @ms, each checked once RTKit's receive
 * work and the endpoint's own have been joined, as afk_host_idle() wants them: else the
 * endpoint still waiting, or 0.
 */
static unsigned int dcp_v27_early_endpoints_busy(struct apple_dcp *dcp, unsigned int ms)
{
	ktime_t deadline = ktime_add_ms(ktime_get(), ms);
	struct apple_dcp_afkep *eps[0x28];
	unsigned int n = dcp_v27_early_endpoints(dcp, eps, ARRAY_SIZE(eps)), i;

	for (;;) {
		apple_rtkit_flush_rx(dcp->rtk);
		dcp_v27_early_endpoints_flush(dcp);
		apple_rtkit_flush_rx(dcp->rtk);
		for (i = 0; i < n && afk_host_idle(eps[i]); i++)
			;
		if (i == n)
			return 0;
		if (ktime_after(ktime_get(), deadline))
			return eps[i]->endpoint;
		usleep_range(1000, 2000);
	}
}

/*
 * The application endpoints the firmware runs that no endpoint of this driver serves (on
 * J516s 27.2, 0x26 and 0x27 carry session traffic of their own): named once per boot, so
 * that a sleep shows the inventory it stopped. IOMFB drains through its queue.
 */
static void dcp_v27_early_inventory(struct apple_dcp *dcp)
{
	struct apple_dcp_afkep *eps[0x28];
	unsigned int n = dcp_v27_early_endpoints(dcp, eps, ARRAY_SIZE(eps)), i, ep;
	static bool told;
	char other[96] = "";
	size_t len = 0;

	if (told)
		return;
	told = true;
	for (ep = 0x20; ep < 0x100; ep++) {
		if (ep == IOMFB_ENDPOINT || !apple_rtkit_endpoint_started(dcp->rtk, ep))
			continue;
		for (i = 0; i < n && eps[i]->endpoint != ep; i++)
			;
		if (i == n && len < sizeof(other) - 1)
			len += scnprintf(other + len, sizeof(other) - len, " %02x", ep);
	}
	dev_info(dcp->dev, "V27 sleep: %u endpoints served, other endpoints started:%s\n", n,
		 len ? other : " none");
}

/*
 * Nothing may reach the firmware from here: the IOMFB queue takes only the sleep's own calls,
 * EPIC only replies, presentation waits, and the workers that call the firmware are off.
 */
static void dcp_v27_early_close(struct apple_dcp *dcp, struct dcp_v27_early *e)
{
	WRITE_ONCE(dcp->v27_keep_mode, false);
	mutex_lock(&dcp->iomfb.lock);
	WRITE_ONCE(dcp->sleep_v27_closed, DCP_V27_TX_REPLIES);
	mutex_unlock(&dcp->iomfb.lock);
	e->closed = true;
	iomfb_pause_presentation(dcp, true);
	dcp_disable_typec_work(dcp, false);
	if (dcp->rate_retry_initialized)
		disable_delayed_work_sync(&dcp->rate_retry_wq);
	disable_delayed_work_sync(&dcp->swap_watchdog_wq);
	disable_work_sync(&dcp->dimensions_wq);
	disable_work_sync(&dcp->bl_update_wq);
	e->workers_off = true;
}

static void dcp_v27_early_reopen(struct apple_dcp *dcp, struct dcp_v27_early *e)
{
	if (e->closed) {
		mutex_lock(&dcp->iomfb.lock);
		WRITE_ONCE(dcp->sleep_v27_closed, DCP_V27_TX_LIVE);
		mutex_unlock(&dcp->iomfb.lock);
		iomfb_pause_presentation(dcp, false);
		e->closed = false;
	}
	if (e->workers_off) {
		if (dcp->rate_retry_initialized)
			enable_delayed_work(&dcp->rate_retry_wq);
		enable_delayed_work(&dcp->swap_watchdog_wq);
		enable_work(&dcp->dimensions_wq);
		enable_work(&dcp->bl_update_wq);
		dcp_enable_typec_work(dcp);
		e->workers_off = false;
	}
	dcp->brightness.update = true;
}

/*
 * The display stage, where the DT gives its arguments: A414, A489 twice, A487, A489 and A412,
 * as macOS sends them before the panel's own power state in either direction. A call that is
 * not answered fails it.
 */
static int dcp_v27_early_stage(struct apple_dcp *dcp)
{
	u8 args[IOMFB_V27_STAGE_ARGS];
	const struct {
		char tag[4] __nonstring;
		u8 in, out;
		const u8 *data;
	} seq[] = {
		{ "A414", 8, 8, args },
		{ "A489", 0, 4, NULL },
		{ "A489", 0, 4, NULL },
		{ "A487", 4, 0, args + 8 },
		{ "A489", 0, 4, NULL },
		{ "A412", 0, 4, NULL },
	};
	unsigned int i;
	int ret;

	if (iomfb_v27_display_args(dcp, true, args))
		return 0;
	for (i = 0; i < ARRAY_SIZE(seq); i++) {
		ret = iomfb_v27_sleep_call(dcp, seq[i].tag, seq[i].data, seq[i].in, seq[i].out);
		if (ret) {
			dev_warn(dcp->dev, "V27 sleep: display stage %.4s: %d\n", seq[i].tag, ret);
			return ret;
		}
	}
	return 0;
}

/*
 * The calls before the stop, as macOS's, each of them answered: the display stage and the
 * panel's own power state off, as its display sleep sends them, whether or not this driver
 * powered the pipe, so that the pipe is known not to scan out; then A500's wake form, the
 * sleep's A489, A484 with the sleep's flags (the hard power state), A115 and A500's sleep
 * form.
 */
/*
 * Match macOS's two-stage V27 display sleep on J516s: display stage and plain
 * A484(0) drop fSoftPowerState before the system sleep calls (A500-wake, A489,
 * hard A484(0), A115(0), A500(sleep)). On wake, a single DCP stop/restart after
 * the first A500-wake puts A489, hard A484(1), A115(1), display stage, and plain
 * A484(1) (with out-of-band A442) in the fresh session, matching K116s/J714s and
 * native J516s macOS 27.2.
 */


static int dcp_v27_early_calls_off(struct apple_dcp *dcp, struct dcp_v27_early *e)
{
	int ret = 0;

	ret = dcp_v27_early_step(e, "stage", dcp_v27_early_stage(dcp));
	if (!ret)
		ret = dcp_v27_early_step(e, "plain-off",
					 iomfb_v27_sleep_plain(dcp, false));
	if (!ret)
		e->soft_off = true;
	if (!ret)
		ret = dcp_v27_early_step(e, "A500-wake", iomfb_v27_sleep_rpc(dcp, true, true));
	if (!ret)
		ret = dcp_v27_early_step(e, "A489",
					 iomfb_v27_sleep_call(dcp, "A489", NULL, 0, 4));
	if (!ret)
		ret = dcp_v27_early_step(e, "A484", iomfb_v27_sleep_rpc(dcp, false, false));
	if (!ret)
		ret = dcp_v27_early_step(e, "A115", iomfb_v27_sleep_a115(dcp, false));
	if (!ret)
		ret = dcp_v27_early_step(e, "A500", iomfb_v27_sleep_rpc(dcp, true, false));
	return ret;
}

/*
 * Their nodes, as the DT chains them from the DCP, each at the word the layout names: the sleep
 * lowers and raises them as their driver (apple_sleep_domain_set()), so that neither the PMGR's
 * driver nor the sleep's own wake raises them before this driver's resume does.
 */
static u32 dcp_v27_early_word(struct apple_dcp *dcp, unsigned int i)
{
	const struct dcp_s2r_layout *l = dcp_s2r_layout(dcp);
	unsigned int cpu = l->fe_first ? 1 : 0;

	if (i == V27_EARLY_PS_SYS)
		return l->disp_sys;
	return i == cpu ? l->disp_cpu : l->disp_fe;
}

static int dcp_v27_early_chain(struct apple_dcp *dcp, struct device_node *np[V27_EARLY_PS_N])
{
	struct device_node *from = dcp->dev->of_node;
	unsigned int i;
	int ret = 0;
	u32 off;

	for (i = 0; i < V27_EARLY_PS_N; i++) {
		np[i] = from ? of_parse_phandle(from, "power-domains", 0) : NULL;
		from = np[i];
		if (!np[i] || of_property_read_u32(np[i], "reg", &off) ||
		    off != dcp_v27_early_word(dcp, i) || apple_sleep_domain_check(np[i]))
			ret = -ENODEV;
	}
	return ret;
}

static void dcp_v27_early_chain_put(struct device_node *np[V27_EARLY_PS_N])
{
	unsigned int i;

	for (i = 0; i < V27_EARLY_PS_N; i++)
		of_node_put(np[i]);
}

static void dcp_v27_early_unmap(void __iomem *ps, void __iomem *pwrgate, void __iomem *pmc)
{
	if (ps)
		iounmap(ps);
	if (pwrgate)
		iounmap(pwrgate);
	if (pmc)
		iounmap(pmc);
}

/* The domains' floors back, as the PMGR's driver set them: on every exit of the power-on */
static void dcp_v27_early_floors(struct apple_dcp *dcp, struct dcp_v27_early *e,
				 void __iomem *ps)
{
	unsigned int i;
	u32 word;

	if (!e->min_saved)
		return;
	for (i = 0; i < e->domains_touched; i++) {
		word = dcp_v27_early_word(dcp, i);
		writel((readl(ps + word) & ~(DCP_PS_MIN | DCP_PS_FLAGS)) | e->min[i], ps + word);
	}
	e->min_saved = false;
}

/*
 * Lower the leaf first, each word read off before its parent. Gate CPU
 * retention just before the CPU, even when the front end is the leaf.
 * Save the driver's floors until wake and time the hold from the last word.
 */
static int dcp_v27_early_domains_off(struct apple_dcp *dcp, struct dcp_v27_early *e)
{
	const struct dcp_s2r_layout *l = dcp_s2r_layout(dcp);
	void __iomem *ps = NULL, *pwrgate = NULL, *pmc = NULL;
	struct device_node *np[V27_EARLY_PS_N];
	unsigned int i;
	u32 val, word;
	int ret;

	ret = dcp_v27_early_chain(dcp, np);
	if (!ret)
		ret = dcp_s2r_map_power(dcp, &ps, &pwrgate, &pmc);
	if (!ret) {
		dcp->s2r_domains_up = false;
		if (!e->min_saved) {
			for (i = 0; i < V27_EARLY_PS_N; i++)
				e->min[i] = readl(ps + dcp_v27_early_word(dcp, i)) & DCP_PS_MIN;
			e->min_saved = true;
		}
		for (i = 0; !ret && i < V27_EARLY_PS_N; i++) {
			word = dcp_v27_early_word(dcp, i);
			e->domains_touched = i + 1;
			/* Auto-enable off and no floor in one write, as macOS's word reads then */
			val = readl(ps + word);
			if (val & (DCP_PS_AUTO_ENABLE | DCP_PS_MIN))
				writel(val & ~(DCP_PS_AUTO_ENABLE | DCP_PS_FLAGS | DCP_PS_MIN),
				       ps + word);
			if (word == l->disp_cpu) {
				writel(DCP_RET_FF_GATED, pwrgate + l->ret_ff);
				writel(DCP_RET_MEM_GATED, pwrgate + l->ret_mem);
			}
			ret = apple_sleep_domain_set(np[i], false);
		}
		e->powered_off = !ret;
		e->off_at = ktime_get_boottime();
		if (ret)
			dev_err(dcp->dev, "V27 sleep: %pOFn not off: %d\n", np[i - 1], ret);
	}
	dcp_v27_early_unmap(ps, pwrgate, pmc);
	dcp_v27_early_chain_put(np);
	return ret;
}

/*
 * Raise parents before children. Restore CPU retention after the CPU reads
 * on and before its auto-enable. Put the floors back on every exit.
 */
static int dcp_v27_early_domains_on(struct apple_dcp *dcp, struct dcp_v27_early *e)
{
	const struct dcp_s2r_layout *l = dcp_s2r_layout(dcp);
	void __iomem *ps = NULL, *pwrgate = NULL, *pmc = NULL;
	s64 off_ms = ktime_ms_delta(ktime_get_boottime(), e->off_at);
	struct device_node *np[V27_EARLY_PS_N];
	unsigned int i;
	u32 val, now = 0;
	int ret;

	if (off_ms < V27_EARLY_HOLD_MS)
		msleep(V27_EARLY_HOLD_MS - off_ms);
	ret = dcp_v27_early_chain(dcp, np);
	if (!ret)
		ret = dcp_s2r_map_power(dcp, &ps, &pwrgate, &pmc);
	/* On a refused FE shutdown, leave the untouched CPU and its gates alone. */
	e->powered_off = false;
	for (i = e->domains_touched; !ret && i-- > 0;) {
		if (dcp_v27_early_word(dcp, i) == l->disp_cpu) {
			val = readl(ps + l->disp_cpu) & ~(DCP_PS_AUTO_ENABLE | DCP_PS_STATE);
			writel(val | DCP_PS_ACTIVE, ps + l->disp_cpu);
			ret = readl_poll_timeout(ps + l->disp_cpu, now,
						 FIELD_GET(DCP_PS_ACTUAL, now) == DCP_PS_ACTIVE,
						 10, V27_EARLY_POWER_US);
			if (ret)
				break;
			writel(DCP_RET_FF_ON, pwrgate + l->ret_ff);
			writel(DCP_RET_MEM_ON, pwrgate + l->ret_mem);
		}
		ret = apple_sleep_domain_set(np[i], true);
	}
	if (ps)
		dcp_v27_early_floors(dcp, e, ps);
	if (ret)
		dev_err(dcp->dev, "V27 wake: display power words not on: %d (CPU %#x)\n", ret, now);
	dcp_v27_early_unmap(ps, pwrgate, pmc);
	dcp_v27_early_chain_put(np);
	if (!ret) {
		e->domains_touched = 0;
		dcp->s2r_domains_up = true;
	}
	return ret;
}

/*
 * With the CPU stopped: its DARTs held, the firmware's first as macOS writes it right after RUN
 * off, then the display's; then the domains off. A DART that came back without its state stays
 * dark and gated as it was left: nothing reads it, and it goes off with the domains.
 */
static int dcp_v27_early_power_down(struct apple_dcp *dcp, struct dcp_v27_early *e)
{
	int ret = 0;

	if (e->domains_touched)
		return e->powered_off ? 0 : -EBUSY;
	if (!dcp->s2r_dcp_dart || !dcp->s2r_disp_dart)
		dcp_s2r_find_darts(dcp);
	if (!e->firmware && !e->firmware_lost)
		ret = apple_dart_v27_cycle_off(dcp->s2r_dcp_dart, dcp->dev, &e->firmware);
	if (!ret && !e->display && !e->display_lost)
		ret = apple_dart_v27_cycle_off(dcp->s2r_disp_dart, dcp->dev, &e->display);
	if (dcp_v27_early_step(e, "darts", ret))
		return ret;
	return dcp_v27_early_step(e, "power-off", dcp_v27_early_domains_off(dcp, e));
}

/*
 * Both DARTs back as they were, before the firmware may run again: one that comes back without
 * its translations is never used by it again, until a reboot.
 */
static int dcp_v27_early_darts_on(struct apple_dcp *dcp, struct dcp_v27_early *e)
{
	int ret = 0;

	if (e->firmware_lost || e->display_lost || !e->firmware || !e->display)
		return -EUCLEAN;
	if (apple_dart_v27_cycle_on(e->firmware)) {
		e->firmware_lost = true;
		ret = -EIO;
	}
	e->firmware = NULL;
	if (apple_dart_v27_cycle_on(e->display)) {
		e->display_lost = true;
		ret = -EIO;
	}
	e->display = NULL;
	return ret;
}

/*
 * After the idle: RUN off twice once the CPU reads idle and stopped, then the power-down. A
 * CPU that does not read stopped is left as it is, RUN on and its DARTs untouched, for the
 * caller to wake. Any later failure leaves what is done for dcp_v27_early_restart() to undo.
 */
static int dcp_v27_early_stop(struct apple_dcp *dcp, struct dcp_v27_early *e)
{
	void __iomem *control = dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL;
	u32 status, run;
	int ret;

	/*
	 * The idle was answered; the CPU in its WFI before RUN goes off. STOPPED is not waited
	 * for: on J516s it stays clear while RUN is set (status 0x30002d after the idle), and
	 * macOS 27.2 reads no status bit there, only RUN before it clears it twice (t5).
	 */
	ret = readl_poll_timeout(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_STATUS, status,
				 status & APPLE_DCP_COPROC_CPU_STATUS_IDLE, 100, 5000);
	if (dcp_v27_early_step(e, "cpu-idle", ret)) {
		dev_err(dcp->dev, "V27 sleep: the CPU not idle after its idle: status %#x\n",
			status);
		return ret;
	}
	apple_rtkit_mailbox_off(dcp->rtk);
	dcp_v27_early_endpoints_flush(dcp);
	dcp_s2r_cpu_stop(dcp);
	e->stopped = true;
	WRITE_ONCE(dcp->s2r_fw_down, true);
	ret = readl_poll_timeout(control, run, !(run & APPLE_DCP_COPROC_CPU_CONTROL_RUN), 10,
				 10000);
	if (dcp_v27_early_step(e, "run-off", ret))
		return ret;
	/* macOS drops the display request once RUN is off, and polls for its acknowledgment. */
	dcp_v27_early_step(e, "disp-off", dcp_v27_early_disp_request(dcp, false));
	dev_info(dcp->dev, "V27 sleep: CPU status %#x at the idle, %#x with RUN off\n", status,
		readl(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_STATUS));
	return dcp_v27_early_power_down(dcp, e);
}

/*
 * macOS's single DCP stop/restart after the first A500-wake on J516s (native
 * wake 3 shows two RUN edges ~5 ms apart, matching K116s/J714s v27_rtkit_cycles=1):
 * settle and drain post-A500 traffic, idle/stop/power-cycle/DART-cycle, then
 * bring the domains, DARTs, and RTKit back up so A489..plain A484(1) run in a
 * fresh firmware session.
 */
static int dcp_v27_early_rtkit_cycle(struct apple_dcp *dcp, struct dcp_v27_early *e)
{
	void __iomem *control = dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL;
	unsigned int busy;
	bool idle;
	int ret;

	ret = iomfb_queue_settle(dcp, msecs_to_jiffies(250));
	if (dcp_v27_early_step(e, "cyc-settle", ret))
		return ret;
	usleep_range(5000, 6000);
	ret = read_poll_timeout(iomfb_channels_idle, idle, idle, 1000, 100000, false, dcp);
	if (dcp_v27_early_step(e, "cyc-drain", ret))
		return ret;
	if (dcp->panelav_wq)
		flush_workqueue(dcp->panelav_wq);
	busy = dcp_v27_early_endpoints_busy(dcp, 250);
	if (busy) {
		dev_warn(dcp->dev, "V27 wake: cycle: endpoint %#x has a command unanswered\n", busy);
		return dcp_v27_early_step(e, "cyc-ep", -EBUSY);
	}
	dcp_v27_early_services_flush(dcp);
	ret = apple_rtkit_idle(dcp->rtk);
	if (ret) {
		apple_rtkit_poll(dcp->rtk);
		msleep(30);
		ret = apple_rtkit_idle(dcp->rtk);
	}
	if (dcp_v27_early_step(e, "cyc-idle", ret)) {
		if (apple_rtkit_ap_power(dcp->rtk, true))
			dev_warn(dcp->dev, "V27 wake: cycle: AP on after idle failure failed\n");
		return ret;
	}
	ret = dcp_v27_early_stop(dcp, e);
	if (ret)
		return ret;
	ret = dcp_v27_early_step(e, "cyc-disp", dcp_v27_early_disp_request(dcp, true));
	if (ret)
		return ret;
	ret = dcp_v27_early_step(e, "cyc-pwr", dcp_v27_early_domains_on(dcp, e));
	if (ret)
		return ret;
	ret = dcp_v27_early_step(e, "cyc-dart", dcp_v27_early_darts_on(dcp, e));
	if (ret)
		return ret;
	WRITE_ONCE(dcp->sleep_v27_closed, DCP_V27_TX_PANEL_OPEN);
	dcp_s2r_forget_crash(dcp);
	iomfb_opaque_x_restarted(dcp);
	ret = dcp_v27_early_step(e, "cyc-rtk", apple_rtkit_warm_restart(dcp->rtk));
	if (ret)
		return ret;
	writel(readl(control) | APPLE_DCP_COPROC_CPU_CONTROL_RUN, control);
	ret = dcp_v27_early_step(e, "cyc-boot", apple_rtkit_boot(dcp->rtk));
	if (ret)
		return ret;
	e->stopped = false;
	dev_info(dcp->dev, "V27 wake: internal DCP stopped and restarted after A500-wake\n");
	return 0;
}

/*
 * The calls after the restart, or after a stop given up before the idle, as macOS's wake on
 * J516s sends them: A500-wake, optional second DCP restart cycle, A489, hard A484(1), A115(1),
 * display stage, and (when soft-off was sent at suspend) plain A484(1) with out-of-band A442.
 * The first failure is the result.
 */
static int dcp_v27_early_calls_on(struct apple_dcp *dcp, struct dcp_v27_early *e, bool cycle)
{
	int ret;

	ret = dcp_v27_early_step(e, "A500-wake", iomfb_v27_sleep_rpc(dcp, true, true));
	if (!ret && cycle && e->soft_off)
		ret = dcp_v27_early_rtkit_cycle(dcp, e);
	if (!ret)
		ret = dcp_v27_early_step(e, "A489",
					 iomfb_v27_sleep_call(dcp, "A489", NULL, 0, 4));
	if (!ret) {
		/* Before the call that brings the panel up: its reports come from workers. */
		dcp_v27_wake_expect(dcp);
		ret = dcp_v27_early_step(e, "A484(1)", iomfb_v27_sleep_rpc(dcp, false, true));
	}
	if (!ret)
		ret = dcp_v27_early_step(e, "A115(1)", iomfb_v27_sleep_a115(dcp, true));
	if (!ret)
		ret = dcp_v27_early_step(e, "stage", dcp_v27_early_stage(dcp));
	if (!ret && e->soft_off) {
		/* Again, right before the plain power-on that brings the panel up. */
		dcp_v27_wake_expect(dcp);
		ret = dcp_v27_early_step(e, "plain-on", iomfb_v27_sleep_plain(dcp, true));
		if (!ret) {
			e->soft_off = false;
			WRITE_ONCE(dcp->pipe_enabled_h17p, true);
		}
	} else if (!e->soft_off) {
		WRITE_ONCE(dcp->pipe_enabled_h17p, false);
	}
	return ret;
}

/*
 * The firmware back from a stop, from what that stop did: the domains on, both DARTs back
 * and checked, RTKit restarted warm, RUN on and the boot's handshake, then the wake's calls
 * and the IOMFB queue settled. The same after a sleep that happened as after one given up:
 * the domains were off in both. Nothing clears the crash mark or sets RUN before both DARTs
 * are back as they were. A firmware that does not come back is stopped cold again, its queue
 * left closed, and taken as crashed, which resumes its CRTC disabled (dcp_crtc_mode_fixup());
 * the next sleep starts it from a power cycle again. Returns the first failure.
 */
static int dcp_v27_early_restart(struct apple_dcp *dcp, struct dcp_v27_early *e)
{
	void __iomem *control = dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL;
	const char *step = "DART";
	int ret = -EUCLEAN;

	e->steps_len = 0;
	e->steps[0] = 0;
	e->steps_start = ktime_get();

	if (e->firmware_lost || e->display_lost)
		goto lost;
	/* macOS makes the display request, acknowledged, before RUN goes on. */
	if (e->stopped) {
		step = "disp-on";
		ret = dcp_v27_early_disp_request(dcp, true);
		if (ret)
			goto lost;
	}
	/* An idled firmware comes back only from a power cycle: the stop's, or one now. */
	if (e->stopped && !e->domains_touched) {
		step = "power cycle";
		ret = readl(control) & APPLE_DCP_COPROC_CPU_CONTROL_RUN ? -EBUSY :
		      dcp_v27_early_power_down(dcp, e);
		if (ret)
			goto lost;
	}
	if (e->domains_touched) {
		step = "power-on";
		ret = dcp_v27_early_domains_on(dcp, e);
		if (ret)
			goto lost;
	}
	if (e->stopped) {
		step = "DART";
		ret = dcp_v27_early_darts_on(dcp, e);
		if (ret)
			goto lost;
		step = "RTKit";
		WRITE_ONCE(dcp->sleep_v27_closed, DCP_V27_TX_PANEL_OPEN);
		dcp_s2r_forget_crash(dcp);
		iomfb_v27_idle_cache_reset(dcp);
		iomfb_opaque_x_restarted(dcp);
		ret = apple_rtkit_warm_restart(dcp->rtk);
		if (ret)
			goto lost;
		writel(readl(control) | APPLE_DCP_COPROC_CPU_CONTROL_RUN, control);
		step = "boot";
		ret = apple_rtkit_boot(dcp->rtk);
		if (ret)
			goto stop;
		e->stopped = false;
	}
	step = "wake calls";
	ret = dcp_v27_early_calls_on(dcp, e, true);
	if (ret)
		goto stop;
	step = "settle";
	ret = iomfb_queue_settle(dcp, msecs_to_jiffies(1000));
	if (ret)
		goto stop;
	WRITE_ONCE(dcp->v27_keep_mode, !READ_ONCE(dcp->v27_dpms_was_soft_off));
	WRITE_ONCE(dcp->s2r_fw_down, false);
	dcp_v27_early_reopen(dcp, e);
	if (READ_ONCE(dcp->v27_keep_mode) && READ_ONCE(dcp->pipe_enabled_h17p))
		iomfb_v27_wake_present(dcp);
	dcp_s2r_put_darts(dcp);
	dev_info(dcp->dev, "V27 wake: firmware %s:%s\n",
		 pm_resume_via_firmware() ? "back after the sleep" : "restarted, the sleep given up",
		 e->steps);
	return 0;
stop:
	if (e->domains_touched)
		goto lost;
	WRITE_ONCE(dcp->sleep_v27_closed, DCP_V27_TX_REPLIES);
	dcp_v27_early_services_flush(dcp);
	dcp_s2r_cpu_stop(dcp);
	e->stopped = true;
	WRITE_ONCE(dcp->s2r_fw_down, true);
lost:
	WRITE_ONCE(dcp->sleep_v27_closed, DCP_V27_TX_REPLIES);
	dev_err(dcp->dev, "V27 wake: firmware not back at %s: %d (control %#x; DART lost %d/%d); the display stays off:%s\n",
		step, ret, e->domains_touched ? 0 : readl(control), e->firmware_lost,
		e->display_lost, e->steps);
	WRITE_ONCE(dcp->crashed, true);
	return ret;
}

static int dcp_v27_early_suspend(struct apple_dcp *dcp)
{
	void __iomem *control = dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL;
	struct dcp_v27_early *e = dcp->v27_early;
	void __iomem *ps = NULL, *pwrgate = NULL, *pmc = NULL;
	struct device_node *np[V27_EARLY_PS_N] = {};
	u8 args[IOMFB_V27_STAGE_ARGS];
	unsigned int busy;
	bool idle;
	int ret = 0;

	/*
	 * Left stopped by a restart that failed: it stays so, RUN off and its domains down, so
	 * that the next resume starts it from a power cycle again. Without that power-down the
	 * sleep is refused.
	 */
	if (e && e->stopped) {
		if (!e->powered_off) {
			/* No control access or new suspend after a failed rollback. */
			if (e->domains_touched)
				return -EBUSY;
			if (readl(control) & APPLE_DCP_COPROC_CPU_CONTROL_RUN)
				return -EBUSY;
			ret = dcp_v27_early_power_down(dcp, e);
			if (ret)
				return ret;
		}
		device_set_wakeup_path(dcp->dev);
		return 0;
	}
	/* Each refusal before anything changes. */
	if (IS_ERR_OR_NULL(dcp->rtk) || !dcp->active || READ_ONCE(dcp->crashed) ||
	    dcp->quiescing || !apple_rtkit_is_running(dcp->rtk) ||
	    !(readl(control) & APPLE_DCP_COPROC_CPU_CONTROL_RUN)) {
		dev_info(dcp->dev, "V27 sleep: refused, the firmware is not live\n");
		return -EBUSY;
	}
	/* The DRM device has suspended: nothing commits to the CRTC until it resumes. */
	if (!dcp->crtc || !dcp->crtc->base.dev->mode_config.suspend_state) {
		dev_info(dcp->dev, "V27 sleep: refused, no saved mode-config state\n");
		return -EBUSY;
	}
	/* The pipe goes off by the display's own power state: its arguments from the DT. */
	if (iomfb_v27_display_args(dcp, false, args)) {
		dev_info(dcp->dev, "V27 sleep: refused, no arguments in the DT to turn the panel off\n");
		return -EOPNOTSUPP;
	}
	/*
	 * The display domains' words and their nodes, found once here: none of the stop can fail
	 * on those.
	 */
	if (!dcp->hw.s2r_layout || dcp_s2r_map_power(dcp, &ps, &pwrgate, &pmc))
		ret = -ENODEV;
	dcp_v27_early_unmap(ps, pwrgate, pmc);
	if (!ret)
		ret = dcp_v27_early_chain(dcp, np);
	dcp_v27_early_chain_put(np);
	if (ret) {
		dev_info(dcp->dev, "V27 sleep: refused, no display power words to stop it with\n");
		return ret;
	}
	/* The sleep turns the panel's backlight off: without a level it stays off after it. */
	if (dcp_has_panel(dcp) && !dcp_backlight_level_known(dcp)) {
		dev_info(dcp->dev, "V27 sleep: refused, no backlight level to light the panel again\n");
		return -EBUSY;
	}
	dcp_s2r_find_darts(dcp);
	if (!dcp->s2r_dcp_dart || !dcp->s2r_disp_dart) {
		dcp_s2r_put_darts(dcp);
		dev_info(dcp->dev, "V27 sleep: refused, its DARTs are not bound\n");
		return -ENODEV;
	}
	if (!e) {
		e = devm_kzalloc(dcp->dev, sizeof(*e), GFP_KERNEL);
		if (!e) {
			dcp_s2r_put_darts(dcp);
			return -ENOMEM;
		}
		dcp->v27_early = e;
	}
	/* Not stopped, so no DART was lost and no floor is kept aside: a fresh start. */
	memset(e, 0, sizeof(*e));
	e->steps_start = ktime_get();
	dcp_v27_early_inventory(dcp);

	dcp_drain_for_sleep(dcp);
	iomfb_edr_wind_down_v27(dcp);
	dcp_v27_early_close(dcp, e);
	ret = dcp_v27_early_step(e, "settle", iomfb_queue_settle(dcp, msecs_to_jiffies(500)));
	if (ret)
		goto reopen;
	ret = dcp_v27_early_calls_off(dcp, e);
	if (ret)
		goto undo;
	/* What the firmware sends after A500 is answered before the idle. */
	usleep_range(5000, 6000);
	ret = read_poll_timeout(iomfb_channels_idle, idle, idle, 1000, 100000, false, dcp);
	if (dcp_v27_early_step(e, "drain", ret))
		goto undo;
	if (dcp->panelav_wq)
		flush_workqueue(dcp->panelav_wq);
	busy = dcp_v27_early_endpoints_busy(dcp, 250);
	if (busy) {
		dev_warn(dcp->dev, "V27 sleep: endpoint %#x has a command unanswered\n", busy);
		ret = dcp_v27_early_step(e, "endpoints", -EBUSY);
		goto undo;
	}
	/* As macOS drains each service endpoint before the idle: what they got, consumed. */
	dcp_v27_early_services_flush(dcp);
	ret = apple_rtkit_idle(dcp->rtk);
	if (ret) {
		/* Answer what it still has queued, and ask once more. */
		apple_rtkit_poll(dcp->rtk);
		msleep(30);
		ret = apple_rtkit_idle(dcp->rtk);
	}
	if (dcp_v27_early_step(e, "idle", ret)) {
		/* The AP's idle may have taken: on again, so the endpoints answer. */
		if (apple_rtkit_ap_power(dcp->rtk, true))
			dev_warn(dcp->dev, "V27 sleep: AP on after the refused idle failed\n");
		goto undo;
	}
	ret = dcp_v27_early_stop(dcp, e);
	dev_info(dcp->dev, "V27 sleep: internal DCP stop:%s; result %d\n", e->steps, ret);
	if (ret && !e->stopped) {
		/* Nothing stopped and no DART touched: woken from its idle, as a stopped CPU is. */
		ret = dcp_v27_early_step(e, "wake", apple_rtkit_wake(dcp->rtk));
		goto undo;
	}
	if (ret) {
		/* A device whose suspend fails gets no resume: back up here, the sleep refused. */
		dcp_v27_early_restart(dcp, e);
		return -EBUSY;
	}
	/* The domains it powers are its own until its resume. */
	device_set_wakeup_path(dcp->dev);
	return 0;
undo:
	WRITE_ONCE(dcp->sleep_v27_closed, DCP_V27_TX_PANEL_OPEN);
	dev_info(dcp->dev, "V27 sleep: internal DCP stop refused:%s\n", e->steps);
	ret = dcp_v27_early_calls_on(dcp, e, false);
	if (!ret)
		ret = iomfb_queue_settle(dcp, msecs_to_jiffies(1000));
	if (ret) {
		WRITE_ONCE(dcp->sleep_v27_closed, DCP_V27_TX_REPLIES);
		/* No answer, or the wrong one: nothing more is sent to it, its CRTC resumes off. */
		dev_err(dcp->dev, "V27 sleep: the firmware not back from the refused stop: %d:%s\n",
			ret, e->steps);
		WRITE_ONCE(dcp->crashed, true);
		dcp_s2r_put_darts(dcp);
		return -EBUSY;
	}
	WRITE_ONCE(dcp->v27_keep_mode, !READ_ONCE(dcp->v27_dpms_was_soft_off));
reopen:
	dcp_v27_early_reopen(dcp, e);
	if (READ_ONCE(dcp->v27_keep_mode) && READ_ONCE(dcp->pipe_enabled_h17p))
		iomfb_v27_wake_present(dcp);
	dcp_s2r_put_darts(dcp);
	return -EBUSY;
}

static int dcp_v27_early_resume(struct apple_dcp *dcp)
{
	struct dcp_v27_early *e = dcp->v27_early;

	if (e->stopped || e->domains_touched || e->firmware || e->display)
		return dcp_v27_early_restart(dcp, e);
	dcp_v27_early_reopen(dcp, e);
	return 0;
}
#else
static bool dcp_v27_early_selected(struct apple_dcp *dcp) { return false; }
static bool dcp_v27_early_held(struct apple_dcp *dcp) { return false; }
static int dcp_v27_early_services_start(struct apple_dcp *dcp) { return 0; }
static int dcp_v27_early_pmp_wait(struct apple_dcp *dcp) { return 0; }
static int dcp_v27_early_suspend(struct apple_dcp *dcp) { return -EOPNOTSUPP; }
static int dcp_v27_early_resume(struct apple_dcp *dcp) { return 0; }
#endif
