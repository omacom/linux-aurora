// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Copyright 2021 Alyssa Rosenzweig */

#include <kunit/visibility.h>
#include <linux/suspend.h>
#include <linux/align.h>
#include <linux/bitmap.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/component.h>
#include <linux/delay.h>
#include <linux/device/driver.h>
#include <linux/dma-mapping.h>
#include <linux/dma-fence.h>
#include <linux/gpio/consumer.h>
#include <linux/iommu.h>
#include <linux/of_reserved_mem.h>
#include <linux/jiffies.h>
#include <linux/kconfig.h>
#include <linux/kernel.h>
#include <linux/kref.h>
#include <linux/kthread.h>
#include <linux/module.h>
#include <linux/mux/driver.h>
#include <linux/soc/apple/dart.h>
#include <linux/soc/apple/display.h>
#include <linux/soc/apple/dp-tunnel.h>
#include <linux/soc/apple/mcc.h>
#include <linux/moduleparam.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_device.h>
#include <linux/of_graph.h>
#include <linux/iopoll.h>
#include <linux/of_platform.h>
#include <linux/suspend.h>
#include <linux/soc/apple/dcp-v27-sleep.h>
#include <linux/property.h>
#include <linux/random.h>
#include <linux/slab.h>
#include <linux/soc/apple/rtkit.h>
#include <linux/soc/apple/pmp-report.h>
#include <linux/soc/apple/sleep.h>
#include <linux/soc/apple/t8132.h>
#include <linux/string.h>
#include <linux/usb/typec_altmode.h>
#include <linux/usb/typec_dp.h>
#include <linux/usb/typec_mux.h>
#include <linux/vmalloc.h>
#include <linux/workqueue.h>

#include <drm/drm_color_mgmt.h>
#include <drm/drm_atomic.h>
#include <drm/drm_edid.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_file.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_drv.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_module.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>

#include "afk.h"
#include "av.h"
#include "cec.h"
#include "dcp.h"
#include "dcp-edr.h"
#include "dcp-panel-adt.h"
#include <linux/io.h>
#include <linux/of_address.h>
#include <linux/sizes.h>
#include "dcp-fabric-effects.h"
#include "dcp-fabric.h"
#include "dcp-hdmi.h"
#include "dcp-syslog.h"
#include "dcpext_scanout.h"
#include "dcp-internal.h"
#include "j613-25g83.h"
#include "dcp-external-bw.h"
#include "dptx-service.h"
#include "iomfb.h"
#include "iomfb_internal.h"
#include "iomfb_iboot.h"
#include "iomfb_m4.h"
#include "ibootep.h"
#include "iomfb_internal.h"
#include "parser.h"
#include "trace.h"

#define APPLE_DCP_COPROC_CPU_CONTROL	 0x44
#define APPLE_DCP_COPROC_CPU_CONTROL_RUN BIT(4)
#define APPLE_DCP_COPROC_CPU_STATUS 0x48
#define APPLE_DCP_COPROC_CPU_STATUS_STOPPED BIT(1)
#define APPLE_DCP_COPROC_CPU_STATUS_IDLE BIT(5)

struct dcp_session_ref {
	struct list_head link;
	struct device *dev;
	struct iommu_group *group;
};

static LIST_HEAD(dcp_retained_sessions);
static DEFINE_MUTEX(dcp_retained_sessions_lock);

static bool dcp_session_retained(struct device *dev)
{
	struct dcp_session_ref *session;
	bool retained = false;

	mutex_lock(&dcp_retained_sessions_lock);
	list_for_each_entry(session, &dcp_retained_sessions, link) {
		if (dev_fwnode(session->dev) == dev_fwnode(dev)) {
			retained = true;
			break;
		}
	}
	mutex_unlock(&dcp_retained_sessions_lock);
	return retained;
}

/*
 * Keep a live session's DMA device, domain use and this driver until reboot,
 * and refuse a new probe of its device after an unbind.
 */
int dcp_retain_live_session(struct apple_dcp *dcp)
{
	struct dcp_session_ref *session;

	if (dcp->retain_dma)
		return 0;
	session = kzalloc_obj(*session);
	if (!session)
		return -ENOMEM;

	/* Keep the DMA device, domain usage and driver code valid until reset. */
	if (!try_module_get(THIS_MODULE)) {
		kfree(session);
		return -ENODEV;
	}
	session->dev = get_device(dcp->dev);
	session->group = iommu_group_get(dcp->dev);
	WRITE_ONCE(dcp->retain_dma, true);
	mutex_lock(&dcp_retained_sessions_lock);
	list_add_tail(&session->link, &dcp_retained_sessions);
	mutex_unlock(&dcp_retained_sessions_lock);
	dev_dbg(dcp->dev, "live DCP DMA resources retained until reboot\n");
	return 0;
}

static int dcp_pin_live_session(struct apple_dcp *dcp)
{
	if ((!dcp->hw.adopt_live_session &&
	     dcp->hw.iomfb_method_profile !=
	     DCP_IOMFB_METHODS_H17P_EXTERNAL) ||
	    !dcp_fail_stop(dcp) ||
	    dcp->hw.iomfb_method_profile == DCP_IOMFB_METHODS_H17G || dcp->retain_dma)
		return 0;
	return dcp_retain_live_session(dcp);
}

static void dcp_release_dma_domain(void *data)
{
	struct apple_dcp *dcp = data;

	if (!dcp->retain_dma)
		iommu_device_unuse_default_domain(dcp->dev);
}

static void dcp_release_context(void *data)
{
	struct apple_dcp *dcp = data;

	if (!dcp->retain_dma)
		kfree(dcp);
}

#define DCP_SECURE_EP		0x30
#define DCP_SECURE_TIMEOUT_MS	200

/*
 * The firmware's secure mailbox. No other software answers it under Linux, so the
 * driver does, as macOS's secure side does: 3 is answered with 2, and 4 needs nothing.
 * What these messages mean isn't known.
 */
static void dcp_secure_recv(void *cookie, u8 ep, u64 msg)
{
	struct apple_dcp *dcp = cookie;
	int ret;

	dev_dbg(dcp->dev, "secure port: ep %#x msg %#llx\n", ep, msg);
	if (ep != DCP_SECURE_EP || (msg >> 60) != 3)
		return;

	ret = apple_rtkit_send_message(dcp->secure_rtk, ep, 2ULL << 60, NULL, false);
	if (ret)
		dev_warn(dcp->dev, "secure port: no reply sent: %d\n", ret);
}

static const struct apple_rtkit_ops dcp_secure_rtkit_ops = {
	.recv_message = dcp_secure_recv,
};

/*
 * The port's interrupts aren't in the DT. Its handshakes, idle and restart poll it themselves;
 * this answers the rest. Every jiffy for a second after its start or a message, as more tend to
 * follow, otherwise every 100 ms: woken every jiffy, an idle CPU never reaches deep idle.
 */
#define DCP_SECURE_POLL_FAST_MS	1000
#define DCP_SECURE_POLL_SLOW_MS	100

static void dcp_secure_poll(struct work_struct *work)
{
	struct apple_dcp *dcp = container_of(to_delayed_work(work), struct apple_dcp,
					     secure_poll_wq);
	bool fast = time_before(jiffies, dcp->secure_fast_until);

	if (!READ_ONCE(dcp->secure_polling))
		return;

	if (apple_rtkit_poll(dcp->secure_rtk) > 0) {
		if (!fast)
			dev_info_once(dcp->dev, "secure port: a message while idle\n");
		dcp->secure_fast_until = jiffies + msecs_to_jiffies(DCP_SECURE_POLL_FAST_MS);
		fast = true;
	}
	queue_delayed_work(system_dfl_wq, &dcp->secure_poll_wq,
			   fast ? 1 : msecs_to_jiffies(DCP_SECURE_POLL_SLOW_MS));
}

static void dcp_secure_poll_start(struct apple_dcp *dcp)
{
	dcp->secure_fast_until = jiffies + msecs_to_jiffies(DCP_SECURE_POLL_FAST_MS);
	WRITE_ONCE(dcp->secure_polling, true);
	queue_delayed_work(system_dfl_wq, &dcp->secure_poll_wq, 0);
}

static void dcp_secure_poll_stop(struct apple_dcp *dcp)
{
	WRITE_ONCE(dcp->secure_polling, false);
	cancel_delayed_work_sync(&dcp->secure_poll_wq);
}

/* After the firmware's HELLO on its main mailbox. */
static void dcp_secure_port_start(struct apple_dcp *dcp)
{
	int ret;

	if (!dcp->secure_rtk)
		return;

	ret = apple_rtkit_port_handshake(dcp->secure_rtk, DCP_SECURE_TIMEOUT_MS);
	if (ret) {
		dev_warn(dcp->dev, "secure port handshake not finished: %d\n", ret);
		return;
	}
	dcp->secure_answered = true;
	dcp_secure_poll_start(dcp);
	dev_info(dcp->dev, "secure port up\n");
}

/* Between the main mailbox's AP idle and its IOP idle. */
static int dcp_secure_port_idle_strict(void *data)
{
	struct apple_dcp *dcp = data;
	int ret;

	if (!dcp->secure_rtk || !dcp->secure_answered)
		return 0;

	dcp_secure_poll_stop(dcp);
	ret = apple_rtkit_port_idle(dcp->secure_rtk, DCP_SECURE_TIMEOUT_MS);
	if (ret)
		dev_warn(dcp->dev, "secure port AP idle not acknowledged: %d\n", ret);
	return ret;
}

static void dcp_secure_port_idle(void *data)
{
	dcp_secure_port_idle_strict(data);
}

static void dcp_release_secure_rtkit(void *data)
{
	struct apple_dcp *dcp = data;

	dcp_secure_poll_stop(dcp);
	apple_rtkit_free(dcp->secure_rtk);
	dcp->secure_rtk = NULL;
}

/* Nothing is read from the port until its handshake is wanted. */
static int dcp_secure_port_init(struct apple_dcp *dcp)
{
	struct device *dev = dcp->dev;

	/*
	 * The secure mailbox is the second of mboxes, or named by apple,secure-mbox where the
	 * boot loader wants mboxes to hold the one ASC mailbox (it refuses the display handoff
	 * otherwise).
	 */
	if (of_property_match_string(dev->of_node, "mbox-names", "secure") >= 0)
		dcp->secure_rtk = apple_rtkit_init(dev, dcp, "secure", 0, &dcp_secure_rtkit_ops);
	else if (of_property_present(dev->of_node, "apple,secure-mbox"))
		dcp->secure_rtk = apple_rtkit_init_mbox_prop(dev, dcp, "apple,secure-mbox",
							     &dcp_secure_rtkit_ops);
	else
		return 0;
	if (IS_ERR(dcp->secure_rtk)) {
		int ret = PTR_ERR(dcp->secure_rtk);

		dcp->secure_rtk = NULL;
		return dev_err_probe(dev, ret, "Failed to initialize the secure port\n");
	}

	INIT_DELAYED_WORK(&dcp->secure_poll_wq, dcp_secure_poll);

	return devm_add_action_or_reset(dev, dcp_release_secure_rtkit, dcp);
}

/*
 * Stopping the firmware (DPMS off and system sleep with hw.s2r or hw.s2r_ext) powers the
 * display domains through apple,display-power, and the internal DCP only takes IOP idle
 * once its secure port has gone idle. A device tree without those keeps the firmware
 * running: DPMS is the backlight alone and the display stays up across a sleep. A SoC
 * without a secure mailbox says so (hw.s2r_no_secure_port). Power words from the device
 * tree stop the firmware by default; a SoC whose static words are only derived (T8142) does
 * so only with appledrm.s2r_untested.
 */
/*
 * hw.s2r without a layout in its hw data takes its words from the device tree, the ones its
 * deep sleep lowers: DISP_CPU is the first state of the DCP's power-domains, DISP_FE that
 * state's parent and DISP_SYS theirs, each at its reg in the power manager whose block the
 * display-power node's "ps" starts. The retention words are DISP_CPU's two
 * apple,retention-workaround entries (power manager offset, mask, value while off), in the
 * node's "pwrgate" block, and the value each reads now, with the DCP running, is the one it
 * gets back at power-on. It counts in pmc-dcp where the node has that word. The DART streams
 * are the ones its DARTs have enabled at probe, see dcp_s2r_layout_streams().
 */
static int dcp_s2r_layout_from_dt(struct apple_dcp *dcp)
{
	struct dcp_s2r_layout *l = &dcp->s2r_dt_layout;
	struct device_node *power, *pmgr = NULL, *ps[3] = {};
	struct resource ps_res, gate_res, pmgr_res;
	u32 off[3], ret[6];
	void __iomem *gate;
	int i, err = -EINVAL;

	power = of_parse_phandle(dcp->dev->of_node, "apple,display-power", 0);
	if (!power)
		return -ENODEV;
	if (of_address_to_resource(power, of_property_match_string(power, "reg-names", "ps"),
				   &ps_res) ||
	    of_address_to_resource(power, of_property_match_string(power, "reg-names", "pwrgate"),
				   &gate_res))
		goto out;
	ps[0] = of_parse_phandle(dcp->dev->of_node, "power-domains", 0);
	for (i = 1; i < 3 && ps[i - 1]; i++)
		ps[i] = of_parse_phandle(ps[i - 1], "power-domains", 0);
	if (!ps[2])
		goto out;
	pmgr = of_get_parent(ps[0]);
	if (!pmgr || of_address_to_resource(pmgr, 0, &pmgr_res) || pmgr_res.start != ps_res.start)
		goto out;
	for (i = 0; i < 3; i++) {
		struct device_node *parent = of_get_parent(ps[i]);

		of_node_put(parent);
		if (parent != pmgr || of_property_read_u32(ps[i], "reg", &off[i]) ||
		    resource_size(&ps_res) < 4 || off[i] > resource_size(&ps_res) - 4 ||
		    off[i] % 4)
			goto out;
	}
	if (of_property_read_u32_array(ps[0], "apple,retention-workaround", ret, 6) ||
	    of_property_count_u32_elems(ps[0], "apple,retention-workaround") != 6)
		goto out;
	for (i = 0; i < 6; i += 3) {
		u64 at = pmgr_res.start + ret[i];

		if (at <= gate_res.start || at + 4 > gate_res.end + 1 || at % 4 || !ret[i + 1] ||
		    ret[i + 2] & ~ret[i + 1])
			goto out;
	}
	gate = ioremap(gate_res.start, resource_size(&gate_res));
	if (!gate) {
		err = -ENOMEM;
		goto out;
	}
	*l = (struct dcp_s2r_layout){
		.disp_cpu = off[0],
		.disp_fe = off[1],
		.disp_sys = off[2],
		.ret_ff = pmgr_res.start + ret[0] - gate_res.start,
		.ret_ff_mask = ret[1],
		.ret_ff_off = ret[2],
		.ret_mem = pmgr_res.start + ret[3] - gate_res.start,
		.ret_mem_mask = ret[4],
		.ret_mem_off = ret[5],
		.pmc_dcp = of_property_match_string(power, "reg-names", "pmc-dcp") >= 0,
	};
	l->ret_ff_on = readl(gate + l->ret_ff);
	l->ret_mem_on = readl(gate + l->ret_mem);
	iounmap(gate);
	dcp->s2r_dt_layout_ok = true;
	dev_dbg(dcp->dev, "display power from the device tree: CPU %#x FE %#x SYS %#x, retention %#x/%#x on %#x/%#x\n",
		l->disp_cpu, l->disp_fe, l->disp_sys, l->ret_ff, l->ret_mem, l->ret_ff_on,
		l->ret_mem_on);
	err = 0;
out:
	for (i = 0; i < 3; i++)
		of_node_put(ps[i]);
	of_node_put(pmgr);
	of_node_put(power);
	return err;
}

static struct device *dcp_s2r_find_dart(struct device_node *np);

/*
 * A device-tree layout's DART streams: the ones its DARTs have enabled at probe, with the
 * firmware running. A DCP DART, or a piodma DART where the DCP has a piodma node, that is
 * missing or reads none leaves nothing for the stop to restore, so the layout is refused.
 */
static int dcp_s2r_layout_streams(struct apple_dcp *dcp)
{
	struct device_node *piodma;
	struct device *dart;

	dart = dcp_s2r_find_dart(dcp->dev->of_node);
	if (!dart)
		return -ENODEV;
	dcp->s2r_dt_layout.dcp_streams = apple_dart_enabled_streams(dart);
	put_device(dart);
	if (!dcp->s2r_dt_layout.dcp_streams)
		return -ENODATA;
	piodma = of_get_child_by_name(dcp->dev->of_node, "piodma");
	if (piodma) {
		dart = dcp_s2r_find_dart(piodma);
		of_node_put(piodma);
		if (!dart)
			return -ENODEV;
		dcp->s2r_dt_layout.disp_streams = apple_dart_enabled_streams(dart);
		put_device(dart);
		if (!dcp->s2r_dt_layout.disp_streams)
			return -ENODATA;
	}
	dev_dbg(dcp->dev, "DART streams for the stop: DCP %#x, display %#x\n",
		dcp->s2r_dt_layout.dcp_streams, dcp->s2r_dt_layout.disp_streams);
	return 0;
}

static void dcp_s2r_check_dt(struct apple_dcp *dcp)
{
	struct device_node *np = dcp->dev->of_node;
	bool power = of_property_present(np, "apple,display-power");
	bool secure = dcp->hw.s2r_no_secure_port ||
		      of_property_match_string(np, "mbox-names", "secure") >= 0 ||
		      of_property_present(np, "apple,secure-mbox");

	if (dcp->hw.s2r && (!power || !secure)) {
		dev_info(dcp->dev, "no %s in the device tree, the firmware keeps running\n",
			 !power ? "apple,display-power" : "secure mailbox");
		dcp->hw.s2r = false;
	}
	if (dcp->hw.s2r && !dcp->hw.s2r_layout) {
		int ret = dcp_s2r_layout_from_dt(dcp) ?: dcp_s2r_layout_streams(dcp);

		if (ret) {
			dev_info(dcp->dev, "no display power layout (%d), the firmware keeps running\n",
				 ret);
			dcp->s2r_dt_layout_ok = false;
			dcp->hw.s2r = false;
		}
	}
	if (dcp->hw.s2r_ext && !power) {
		dev_info(dcp->dev, "no apple,display-power in the device tree, the firmware keeps running\n");
		dcp->hw.s2r_ext = false;
	}
	if (dcp->hw.s2r && dcp->hw.s2r_untested)
		dev_info(dcp->dev, "firmware stop enabled (appledrm.s2r_untested)\n");
}

static void dcp_release_rtkit(void *data)
{
	struct apple_dcp *dcp = data;

	if (dcp->retain_dma) {
		WRITE_ONCE(dcp->quiescing, true);
		apple_rtkit_free_retaining_buffers(dcp->rtk);
	} else {
		apple_rtkit_free(dcp->rtk);
	}
	dcp->rtk = NULL;
}

#define DCP_BOOT_TIMEOUT msecs_to_jiffies(1000)

/*
 * The H17P external display path is admitted by the processor and its
 * firmware: an apple,t8140-dcpext node (the H17P external method profile)
 * whose apple,firmware-version and apple,firmware-compat name the one
 * firmware release that path speaks. The board does not enter into it.
 */
bool dcp_h17p_external_supported(struct device_node *np)
{
	u32 firmware[DCP_EXTERNAL_FW_CELLS], compat[DCP_EXTERNAL_FW_CELLS];
	int firmware_cells, compat_cells;

	if (!of_device_is_compatible(np, "apple,t8140-dcpext"))
		return false;
	firmware_cells = of_property_read_variable_u32_array(
		np, "apple,firmware-version", firmware,
		DCP_EXTERNAL_FW_CELLS, DCP_EXTERNAL_FW_CELLS);
	compat_cells = of_property_read_variable_u32_array(
		np, "apple,firmware-compat", compat,
		DCP_EXTERNAL_FW_CELLS, DCP_EXTERNAL_FW_CELLS);
	return apple_dcp_external_firmware_supported(firmware, firmware_cells,
						    compat, compat_cells);
}

bool dcp_h17p_external_ready(struct device_node *np)
{
	struct platform_device *pdev;
	struct apple_dcp *dcp;
	bool ready = false;

	if (!dcp_h17p_external_supported(np))
		return false;
	pdev = of_find_device_by_node(np);
	if (!pdev)
		return false;
	/*
	 * Called after component binding. component_add() may synchronously
	 * bind the master before the platform probe itself returns, so the
	 * driver core's bound flag is not a readiness condition here.
	 */
	dcp = platform_get_drvdata(pdev);
	ready = dcp && READ_ONCE(dcp->external_prepared) &&
		!READ_ONCE(dcp->quiescing) && !READ_ONCE(dcp->crashed);
	put_device(&pdev->dev);
	return ready;
}

static bool show_notch;
module_param(show_notch, bool, 0644);
MODULE_PARM_DESC(show_notch, "Use the full display height and show the notch (also when /chosen/asahi,show-notch is \"1\")");

/*
 * DP/HDMI audio of external displays, on by default as on macOS: a display
 * that takes audio, over HDMI or DisplayPort (USB-C alt mode included),
 * is an audio output while it is connected. hdmi_audio=0 leaves the audio
 * endpoints stopped and registers no sound cards.
 */
bool hdmi_audio = true;
module_param(hdmi_audio, bool, 0644);
MODULE_PARM_DESC(hdmi_audio, "DP/HDMI audio of external displays (default: on)");

/*
 * Firmware 27 (H17G) internal panel: how the first mode set reaches the panel
 * iBoot already lit.  On J815 the firmware advertises a single fixed timing and
 * rejects set_digital_out_mode for it (0x8000000b, "create_default_fb_surface
 * failed"); the pipe then never scans out and the panel stays black.
 *   -1 auto: keep the boot mode when the panel advertises one timing (default)
 *    0 always send set_digital_out_mode (the previous behaviour)
 *    1 always keep the boot mode on the internal panel
 */
int fw27_panel_boot_mode = -1;
module_param(fw27_panel_boot_mode, int, 0644);
MODULE_PARM_DESC(fw27_panel_boot_mode,
		 "FW27 internal panel: -1 keep the boot mode for a single fixed timing (default), 0 always mode-set, 1 always keep the boot mode");

/*
 * update_notify_clients_dcp (A031 on H17P, A033 on H17G) form in the H17
 * client-open sequence:
 *    0 client numbers in the first slots, 9 states (default)
 *    1 client flags (clients[c] = 1), 9 states: none, 6, 7, 8, 10, 11, 12,
 *      25, 26
 *    2 client flags, 14 states: the 9, then 13, 14, 15, 16, 17
 * fw27 firmware expects the flag form.
 */
int notify_clients_form;
module_param(notify_clients_form, int, 0644);
MODULE_PARM_DESC(notify_clients_form,
		 "H17 update_notify_clients_dcp: 0 client numbers (default), 1 client flags, 9 states, 2 client flags, 14 states");

static bool unstable_edid = true;
module_param(unstable_edid, bool, 0644);
MODULE_PARM_DESC(unstable_edid, "Enable unstable EDID retrival support");

/*
 * T6041 (M4 Pro/Max) external display processors, whose nodes the boot
 * environment enables before the module loads.  t6041_dcpext=0 keeps them
 * out of the display's DRM device and off the hardware.
 */
static bool t6041_dcpext = true;
module_param(t6041_dcpext, bool, 0444);
MODULE_PARM_DESC(t6041_dcpext,
		 "T6041: drive the external display processors (default 1; 0 leaves them alone)");

/*
 * After a wake that finds the internal panel off by DPMS, start its firmware from the
 * resume, as macOS does about 83 ms into a wake, so that DPMS on only has to light the
 * panel. If DPMS on hasn't come this long after, the firmware stops again. 0: the
 * firmware waits for DPMS on, as before.
 */
static unsigned int wake_prewarm_ms = 10000;
module_param(wake_prewarm_ms, uint, 0644);
MODULE_PARM_DESC(wake_prewarm_ms,
		 "Start the internal display's firmware at resume, stop it if DPMS stays off this long (ms, 0: off)");

/*
 * With wake_prewarm_ms set, on a full wake with the lid open, also power the panel from
 * the resume, A414(0) to set_power_state(1) as macOS's power path sends them, and keep it
 * dark until the compositor's first frame, which brings back the level from before the
 * sleep. A closed lid leaves the display and its firmware off. 0: firmware only.
 */
static bool wake_light = true;
module_param(wake_light, bool, 0644);
MODULE_PARM_DESC(wake_light,
		 "With wake_prewarm_ms, also power the internal panel at resume if the lid is open (default 1)");

/*
 * T6050: a firmware sleep with a display on a USB-C port, and the external display
 * processors' wake. 1: the display is released before the sleep as an unplugged one is and
 * comes back after the wake as a newly plugged one, and every external display processor
 * gets the wake's two calls (A500's wake form, then the power state with the sleep's flags),
 * as macOS does. Without them the firmware's hard power state stays off and a display
 * plugged in after the wake stays dark. 0: such a sleep is refused and the external
 * processors get no wake call.
 */
static int t6050_ext_sleep = 1;
module_param(t6050_ext_sleep, int, 0644);
MODULE_PARM_DESC(t6050_ext_sleep,
		 "T6050: release a USB-C display for a firmware sleep and plug it again after the wake (default 1; 0: refuse the sleep)");

/*
 * What a T6050 external display processor gained outside the firmware 27 sleep itself (the
 * Type-C reconnect skipped for a crashed one, a crashed one refusing a deep sleep before
 * anything is stopped, the link line) is in force where the sleep's description has the
 * display coprocessors sleep by their method table (apple,display-method-sleep). Elsewhere,
 * other boards with the same SoC included, these are as before.
 */
static bool dcp_j714s_ext(struct device *dev)
{
	return apple_t6050_sleep_property("apple,display-method-sleep") &&
	       of_device_is_compatible(dev->of_node, "apple,t6050-dcpext");
}

/*
 * The firmware stop on a SoC whose display power words were derived from its macOS device
 * tree instead of measured (T8142). J813 supports DPMS off and system sleep with this
 * opt-in. Off by default: such a DCP keeps its firmware running.
 */
static bool s2r_untested;
module_param(s2r_untested, bool, 0444);
MODULE_PARM_DESC(s2r_untested,
		 "Stop the DCP firmware on DPMS off and system sleep using derived T8142 power words (default 0)");

bool dcp_t6041_ext_enabled(void)
{
	return t6041_dcpext;
}

#include "iomfb_v26_6_swap.h"
#include "dcp-peer-v26_6.inc"
/* The firmware 27 pair shares dcp_peer_lock and dcp_peer_forget() above. */
#include "dcp-peer-v27.inc"
#include "dcp-peer-probe-v27.inc"

/*
 * The backlight maximum of a desktop 26.x panel whose node has no
 * apple,max-brightness: the J616s panel's user-accessible SDR maximum (ADT
 * user-accessible-max-nits, 0x02580000 in 16.16).
 */
#define DCP_DESKTOP_MAX_NITS	600

static bool dcp_desktop_external(struct apple_dcp *dcp)
{
	return dcp->desktop_external;
}

/*
 * The T6041 external processors, and the Mac mini's (J773g) T8132 ones on
 * macOS 27.2: macOS drives the mini's HDMI port from dcpext0 alone, through
 * the LPDPTX PHY (source select = dcp-index 1) and a PS190 DP-to-HDMI
 * converter on the same SMC rails (gP0f, gP1a) as the M4 Max Mac Studio's
 * (J575c), whose dcpext0 drives its HDMI port the same way. Its fixed PHY is
 * powered at probe and its converter rails settle before the link, as there.
 */
static bool dcp_desktop_external_node(const struct device_node *np)
{
	return of_device_is_compatible(np, "apple,t6041-dcpext") ||
	       apple_t8132_dcpext_v27_2(np);
}

/*
 * The register map of the T6041 internal DCP, from the macOS ADT capture
 * (/arm-io/dcp reg[0], /arm-io/disp0 reg[0..3]).  The firmware maps these
 * windows by index, so the device tree must describe exactly these.
 */
static const struct {
	const char *name;
	u64 start;
	u64 size;
} t6041_dcp_regs[] = {
	{ "coproc", 0x402e00000ULL, 0x4000 },
	{ "disp-0", 0x400000000ULL, 0x4000000 },
	{ "disp-1", 0x402240000ULL, 0x10000 },
	{ "disp-2", 0x4023a8000ULL, 0x4000 },
	{ "disp-3", 0x402800000ULL, 0x800000 },
};

/* Refuse to touch the coprocessor on any mismatch with the captured ADT. */
static int dcp_validate_t6041_dt(struct device *dev)
{
	struct platform_device *pdev = to_platform_device(dev);
	struct device_node *piodma __free(device_node) =
		of_get_child_by_name(dev->of_node, "piodma");
	int i;

	if (!of_device_is_compatible(dev->of_node, "apple,t6041-dcp"))
		return 0;

	if (pdev->num_resources != ARRAY_SIZE(t6041_dcp_regs))
		return dev_err_probe(dev, -ENODEV,
				     "T6041 DCP: %u register windows, the ADT has %zu\n",
				     pdev->num_resources, ARRAY_SIZE(t6041_dcp_regs));

	for (i = 0; i < ARRAY_SIZE(t6041_dcp_regs); i++) {
		struct resource *r = platform_get_resource(pdev, IORESOURCE_MEM, i);

		if (!r || r->start != t6041_dcp_regs[i].start ||
		    resource_size(r) != t6041_dcp_regs[i].size ||
		    of_property_match_string(dev->of_node, "reg-names",
					     t6041_dcp_regs[i].name) != i)
			return dev_err_probe(dev, -ENODEV,
					     "T6041 DCP: register window %d (%s) differs from the ADT\n",
					     i, t6041_dcp_regs[i].name);
	}

	if (!of_property_present(dev->of_node, "iommus") ||
	    !of_property_present(dev->of_node, "mboxes") || !piodma)
		return dev_err_probe(dev, -ENODEV,
				     "T6041 DCP: iommus, mboxes or piodma missing\n");

	return 0;
}

/*
 * Map a buffer the desktop 26.x firmware placed itself write-combined.
 * It may be accessed through a realtime path, and a write-back alias
 * creates AMCC directory state that can fault when the DCP then accesses
 * the same memory.  The buffers may lie in RAM or in carveouts without
 * struct pages.
 */
static int dcp_vmap_wc(phys_addr_t phys, size_t size,
		       void __iomem **iomem, void **map_base)
{
	unsigned long offset = offset_in_page(phys);
	unsigned long first_pfn = PHYS_PFN(phys);
	phys_addr_t last;
	size_t span, nr_pages;
	unsigned int count, i;
	void *base;

	if (!size)
		return -EINVAL;
	if (check_add_overflow(phys, (phys_addr_t)size - 1, &last) ||
	    check_add_overflow(size, (size_t)offset, &span))
		return -EOVERFLOW;
	if (last > PHYS_MASK)
		return -EOVERFLOW;
	nr_pages = (span - 1) / PAGE_SIZE + 1;
	if (nr_pages > UINT_MAX)
		return -E2BIG;
	count = nr_pages;

	if (pfn_valid(first_pfn)) {
		struct page **pages = kmalloc_array(count, sizeof(*pages), GFP_KERNEL);

		if (!pages)
			return -ENOMEM;
		for (i = 0; i < count; i++) {
			if (!pfn_valid(first_pfn + i)) {
				kfree(pages);
				return -EINVAL;
			}
			pages[i] = pfn_to_page(first_pfn + i);
		}
		base = vmap(pages, count, VM_MAP, pgprot_writecombine(PAGE_KERNEL));
		kfree(pages);
	} else {
		unsigned long *pfns = kmalloc_array(count, sizeof(*pfns), GFP_KERNEL);

		if (!pfns)
			return -ENOMEM;
		for (i = 0; i < count; i++) {
			if (pfn_valid(first_pfn + i)) {
				kfree(pfns);
				return -EINVAL;
			}
			pfns[i] = first_pfn + i;
		}
		base = vmap_pfn(pfns, count, pgprot_writecombine(PAGE_KERNEL));
		kfree(pfns);
	}
	if (!base)
		return -ENOMEM;

	*map_base = base;
	*iomem = (void __iomem *)(base + offset);
	return 0;
}

static int dcp_check_iova_contiguous(struct iommu_domain *domain,
				     dma_addr_t iova, size_t size,
				     phys_addr_t phys);

static int dcp_desktop_shmem_setup(struct apple_dcp *dcp,
				   struct apple_rtkit_shmem *bfr)
{
	struct iommu_domain *domain = iommu_get_domain_for_dev(dcp->dev);
	phys_addr_t phy_addr;
	int ret;

	if (!domain)
		return -ENODEV;
	if (!bfr->size)
		return -EINVAL;
	if (bfr->size - 1 > (dma_addr_t)-1 - bfr->iova)
		return -EOVERFLOW;
	phy_addr = iommu_iova_to_phys(domain, bfr->iova);
	if (!phy_addr)
		return -EINVAL;
	if (offset_in_page(phy_addr) != offset_in_page(bfr->iova))
		return -EINVAL;
	if (phy_addr > PHYS_MASK || bfr->size - 1 > PHYS_MASK - phy_addr)
		return -EOVERFLOW;
	/* The CPU alias is contiguous: check the whole mapping. */
	ret = dcp_check_iova_contiguous(domain, bfr->iova, bfr->size, phy_addr);
	if (ret)
		return ret;

	ret = dcp_vmap_wc(phy_addr, bfr->size, &bfr->iomem, &bfr->private);
	if (ret)
		return ret;

	bfr->is_mapped = true;
	dev_dbg(dcp->dev, "shmem_setup: iova %pad -> pa %pa\n", &bfr->iova,
		&phy_addr);
	return 0;
}

static void disconnected_hpd_event(struct apple_connector *connector);

bool dcp_is_external_h17p(struct apple_dcp *dcp)
{
	return dcp->hw.iomfb_method_profile == DCP_IOMFB_METHODS_H17P_EXTERNAL;
}

bool dcp_is_retained_external(struct apple_dcp *dcp)
{
	return dcp_is_external_h17p(dcp) || dcp_is_ext26(dcp);
}

static void dcp_ext26_blank_work(struct work_struct *work)
{
	struct apple_dcp *dcp = container_of(work, struct apple_dcp, ext26_blank_work);
	int ret;

	guard(mutex)(&dcp->external_lock);
	if (dcp->ext26_pm_preparing || dcp->external_stopped ||
	    !READ_ONCE(dcp->pipe_enabled_h17p))
		return;
	iomfb_pause_presentation(dcp, true);
	ret = iomfb_ext26_blank(dcp);
	if (ret) {
		WRITE_ONCE(dcp->ext26_blocked, true);
		dcp->external_error = ret;
		dev_err(dcp->dev, "native26 null control failed: %d; uncertain backing retained\n", ret);
	} else {
		WRITE_ONCE(dcp->ext26_blanked, true);
		dev_dbg(dcp->dev, "native26 DPMS blank complete; link, mode and backing retained\n");
	}
}

static int dcp_external_stop_locked(struct apple_dcp *dcp, u64 generation);
int dcp_ext26_layout_stop(struct apple_dcp *dcp)
{
	int ret;

	/* Atomic modeset owns external_lock; poweron joined the blank worker. */
	lockdep_assert_held(&dcp->external_lock);
	ret = dcp_external_stop_locked(dcp, dcp->external_generation);
	if (!ret) {
		WRITE_ONCE(dcp->ext26_blanked, false);
		dcp->external_generation++;
		dcp_queue_typec_reconnect(dcp, 0);
		return -EAGAIN; /* A fresh owner/catalogue/backing is required. */
	}
	return ret;
}

static int dcp_external_disconnect(struct apple_dcp *dcp, bool physical);

/* copied and simplified from drm_vblank.c */
static void send_vblank_event(struct drm_device *dev,
		struct drm_pending_vblank_event *e,
		u64 seq, ktime_t now)
{
	struct timespec64 tv;

	if (e->event.base.type != DRM_EVENT_FLIP_COMPLETE)
		return;

	tv = ktime_to_timespec64(now);
	e->event.vbl.sequence = seq;
	/*
		* e->event is a user space structure, with hardcoded unsigned
		* 32-bit seconds/microseconds. This is safe as we always use
		* monotonic timestamps since linux-4.15
		*/
	e->event.vbl.tv_sec = tv.tv_sec;
	e->event.vbl.tv_usec = tv.tv_nsec / 1000;

	/*
	 * Use the same timestamp for any associated fence signal to avoid
	 * mismatch in timestamps for vsync & fence events triggered by the
	 * same HW event. Frameworks like SurfaceFlinger in Android expects the
	 * retire-fence timestamp to match exactly with HW vsync as it uses it
	 * for its software vsync modeling.
	 */
	drm_send_event_timestamp_locked(dev, &e->base, now);
}

/*
 * Advance the CRTC's flip sequence by the number of refresh periods since the
 * previous flip (at least one), so that userspace sees a non-zero, increasing
 * vblank sequence. Without a known refresh rate every flip counts as one.
 */
static u64 dcp_crtc_next_flip_seq(struct apple_crtc *crtc, ktime_t flip)
{
	int hz = drm_mode_vrefresh(&crtc->base.mode);
	u64 frames = 1;

	if (hz > 0 && crtc->flip_seq_time) {
		s64 ns = ktime_to_ns(ktime_sub(flip, crtc->flip_seq_time));
		u64 frame_ns = div_u64(NSEC_PER_SEC, hz);

		if (ns > 0)
			frames = max_t(u64, 1,
				       div64_u64(ns + frame_ns / 2, frame_ns));
	}
	crtc->flip_seq += frames;
	crtc->flip_seq_time = flip;

	return crtc->flip_seq;
}

/**
 * dcp_crtc_send_page_flip_event - helper to send vblank event after pageflip
 * @crtc: CRTC whose flip completed
 * @e: pending vblank event
 * @now: swap completion timestamp
 * @start: swap submission timestamp
 *
 * Compensate for unknown slack between page flip and arrival of the
 * swap_complete callback. Minimal observed duration on DCP with HDMI output
 * was around 2.3 ms. If the fb swap was submitted closer to the expected
 * swap_complete it gets a penalty of one frame duration. This is on the border
 * of unreasonable considering that Apple advertises support for 240 Hz (frame
 * duration of 4.167 ms).
 * It is unreasonable considering kwin's kms commit scheduling. Kwin commits
 * 1.5 ms + the mode's vblank time before the expected next page flip
 * completion. This results in presenting at half the display's rate for HDMI
 * outputs.
 * This might be a difference between dcp and dcpext.
 */
static void dcp_crtc_send_page_flip_event(struct apple_crtc *crtc,
					  struct drm_pending_vblank_event *e,
					  ktime_t now, ktime_t start)
{
	struct drm_device *dev = crtc->base.dev;
	u64 seq;
	unsigned int pipe = drm_crtc_index(&crtc->base);
	ktime_t flip;

	if (start != KTIME_MIN) {
		s64 delta = ktime_us_delta(now, start);
		if (delta <= 500)
			flip = now;
		else if (delta >= 2500)
			flip = ktime_sub_us(now, 1000);
		else
			flip = ktime_sub_us(now, (delta - 500) / 2);
	} else {
		flip = now;
	}
	seq = dcp_crtc_next_flip_seq(crtc, flip);
	e->pipe = pipe;
	send_vblank_event(dev, e, seq, flip);
}

/* HACK: moved here to avoid circular dependency between apple_drv and dcp */
void dcp_drm_crtc_vblank(struct apple_crtc *crtc)
{
	unsigned long flags;

	spin_lock_irqsave(&crtc->base.dev->event_lock, flags);
	if (crtc->event) {
		drm_crtc_send_vblank_event(&crtc->base, crtc->event);
		crtc->event = NULL;
	}
	spin_unlock_irqrestore(&crtc->base.dev->event_lock, flags);
}

/* Finish an accepted atomic commit even when scanout failed. DRM has no
 * failed-flip event encoding: report completion to unblock userspace and put
 * the error on the out-fence. The core owns fence/completion release.
 */
static void dcp_failed_page_flip(struct apple_crtc *crtc,
				struct drm_pending_vblank_event *event, int error)
{
	if (!event)
		return;
	lockdep_assert_held(&crtc->base.dev->event_lock);
	if (event->base.fence)
		dma_fence_set_error(event->base.fence, error);
	drm_crtc_send_vblank_event(&crtc->base, event);
}

void dcp_drm_crtc_error(struct apple_crtc *crtc,
			struct drm_crtc_state *state, int error)
{
	struct drm_device *drm = crtc->base.dev;
	struct drm_pending_vblank_event *pending, *state_event;
	unsigned long flags;

	spin_lock_irqsave(&drm->event_lock, flags);
	pending = crtc->event;
	crtc->event = NULL;
	state_event = state ? state->event : NULL;
	if (state)
		state->event = NULL;
	dcp_failed_page_flip(crtc, pending, error);
	if (state_event != pending)
		dcp_failed_page_flip(crtc, state_event, error);
	spin_unlock_irqrestore(&drm->event_lock, flags);
}

/*
 * The flip of the commit whose flip_done is @flip_done never completed: send
 * its still pending event as failed. Only that commit's event is sent; a newer
 * commit's stays for its own swap.
 *
 * The swap started last is that flip's. Its displaced framebuffers are
 * unarmed, as the swap watchdog does, so that the next swap arms them and its
 * completion releases them. Its completion may still come, after the next
 * commit installed its event: firmware that does not track its presents
 * ignores it (dcp_swap_lost()), so that it does not retire the newer flip.
 */
void dcp_drm_crtc_flip_lost(struct apple_crtc *crtc,
			    struct completion *flip_done, int error)
{
	struct apple_dcp *dcp = platform_get_drvdata(crtc->dcp);
	unsigned long flags;
	bool lost = false;
	u32 swap_id = 0;

	spin_lock_irqsave(&crtc->base.dev->event_lock, flags);
	if (crtc->event && crtc->event->base.completion == flip_done) {
		dcp_failed_page_flip(crtc, crtc->event, error);
		crtc->event = NULL;
		swap_id = READ_ONCE(dcp->started_swap_id);
		dcp->lost_swap_id = swap_id;
		dcp->swap_lost = true;
		lost = true;
	}
	spin_unlock_irqrestore(&crtc->base.dev->event_lock, flags);

	if (lost)
		dcp_unarm_retained_framebuffers(dcp, swap_id);
}

/*
 * Is @swap_id the swap whose flip dcp_drm_crtc_flip_lost() gave up on? On
 * firmware that does not track its presents, its completion would retire
 * whichever flip is pending; it is ignored instead. Swaps complete in order,
 * so once another swap completed, the lost one will not.
 */
bool dcp_swap_lost(struct apple_dcp *dcp, u32 swap_id)
{
	unsigned long flags;
	bool lost;

	spin_lock_irqsave(&dcp->crtc->base.dev->event_lock, flags);
	lost = dcp->swap_lost && dcp->lost_swap_id == swap_id;
	dcp->swap_lost = false;
	spin_unlock_irqrestore(&dcp->crtc->base.dev->event_lock, flags);

	if (lost)
		dev_warn_ratelimited(dcp->dev,
				     "completion for lost present %u ignored\n",
				     swap_id);
	return lost;
}

void dcp_drm_crtc_page_flip(struct apple_dcp *dcp, ktime_t now)
{
	unsigned long flags;
	struct apple_crtc *crtc = dcp->crtc;

	spin_lock_irqsave(&crtc->base.dev->event_lock, flags);
	if (crtc->event) {
		if (crtc->event->event.base.type == DRM_EVENT_FLIP_COMPLETE)
			dcp_crtc_send_page_flip_event(crtc, crtc->event, now, dcp->swap_start);
		else
			drm_crtc_send_vblank_event(&crtc->base, crtc->event);
		crtc->event = NULL;
		dcp->swap_start = KTIME_MIN;
	}
	spin_unlock_irqrestore(&crtc->base.dev->event_lock, flags);
}

/*
 * A desktop 26.x external processor, and T6050's on firmware 27, does not
 * hand out the sink's EDID through its DCPAV service, but exports the
 * TimingElements and DisplayAttributes of every sink it drives, on HDMI and
 * Type-C alike.
 */
static bool dcp_sink_metadata(struct apple_dcp *dcp)
{
	return dcp->hw.sink_metadata_edid;
}

bool dcp_firmware_metadata_enabled(struct apple_dcp *dcp)
{
	return dcp->hw.iomfb_method_profile == DCP_IOMFB_METHODS_H17P_EXTERNAL ||
	       dcp_sink_metadata(dcp);
}

/*
 * Such metadata belongs to the sink the firmware reports, as these
 * processors have no cable generation of their own: each sink change starts
 * a new connection, which the metadata of an earlier sink can never match.
 */
static void dcp_desktop_metadata_new_sink(struct apple_dcp *dcp)
{
	unsigned long flags;

	spin_lock_irqsave(&dcp->metadata.lock, flags);
	dcp->metadata.attributes_valid = false;
	dcp->metadata.timing_valid = false;
	dcp->metadata.epoch = (struct dcp_metadata_epoch) {
		.generation = dcp->metadata.epoch.generation + 1,
		.connected = true,
	};
	spin_unlock_irqrestore(&dcp->metadata.lock, flags);
}

void dcp_firmware_metadata_connection(struct apple_dcp *dcp, u64 generation, bool connected)
{
	unsigned long flags;

	if (!dcp_firmware_metadata_enabled(dcp))
		return;
	if (dcp_sink_metadata(dcp)) {
		dcp_desktop_metadata_new_sink(dcp);
		return;
	}
	spin_lock_irqsave(&dcp->metadata.lock, flags);
	if (generation != dcp->metadata.epoch.generation || !connected) {
		dcp->rate_proof.connection_sequence++;
		dcp->rate_proof.sequence++;
		dcp->rate_proof.rate.valid = false;
		dcp->rate_proof.lanes.valid = false;
		dcp->metadata.attributes_valid = false;
		dcp->metadata.timing_valid = false;
		dcp->metadata.hpd_seen = false;
	}
	dcp_metadata_epoch_connection(&dcp->metadata.epoch, generation, connected);
	spin_unlock_irqrestore(&dcp->metadata.lock, flags);
}

static void dcp_firmware_metadata_present_locked(struct apple_dcp *dcp)
{
	lockdep_assert_held(&dcp->metadata.lock);
	dcp->metadata.hpd_seen = true;
	/*
	 * Fresh proof may precede HPD assertion after a same-cable loss.
	 * Keep invalidated firmware metadata and old receipt tickets revoked.
	 */
	if (READ_ONCE(dcp->typec_cable_connected) &&
	    dcp->metadata.epoch.generation == READ_ONCE(dcp->typec_generation))
		dcp->metadata.epoch.connected = true;
}

/*
 * A fact a held connection waits for has changed: evaluate it again.  The
 * unlocked checks may miss a hold that has just started; such a hold ends at
 * its timeout instead.  A stopped announcement is evaluated again when its
 * work is enabled; teardown quiesces the callers before draining the worker.
 */
static void dcp_announce_kick(struct apple_dcp *dcp)
{
	struct apple_connector *con = READ_ONCE(dcp->connector);

	if (READ_ONCE(dcp->announce.holding) && !READ_ONCE(dcp->announce.stopped) && con &&
	    READ_ONCE(con->dcp) == to_platform_device(dcp->dev))
		schedule_work(&con->hotplug_wq);
}

/*
 * While its pipe is stopped an external display reports no hotplug to DRM
 * (see dcp_external_hotplug()). When the firmware announces the display
 * there, as when the link returns from system sleep with the CRTC off, the
 * announcement still holds for the modes that need it, so record it. The
 * connector is not notified, just as for an announcement on DPMS wake.
 *
 * Only a link requested for the current cable generation can be announced:
 * a callback that arrives before that belongs to a link already released.
 */
void dcp_firmware_metadata_announced(struct apple_dcp *dcp)
{
	unsigned long flags;

	if (!dcp_firmware_metadata_enabled(dcp) ||
	    !READ_ONCE(dcp->dptxport[0].connected))
		return;
	spin_lock_irqsave(&dcp->metadata.lock, flags);
	dcp_firmware_metadata_present_locked(dcp);
	spin_unlock_irqrestore(&dcp->metadata.lock, flags);
	dcp_announce_kick(dcp);
}

void dcp_firmware_metadata_hotplug(struct apple_dcp *dcp, bool connected)
{
	struct apple_connector *con = READ_ONCE(dcp->connector);
	unsigned long flags;

	if (!dcp_firmware_metadata_enabled(dcp))
		return;
	/*
	 * A desktop 26.x link can bounce without the firmware describing its
	 * sink again: the cable and HDMI HPD paths report a sink change.
	 */
	if (dcp_sink_metadata(dcp))
		return;
	spin_lock_irqsave(&dcp->metadata.lock, flags);
	if (connected) {
		dcp_firmware_metadata_present_locked(dcp);
	} else if (dcp->metadata.hpd_seen) {
		dcp->metadata.hpd_seen = false;
		dcp->rate_proof.connection_sequence++;
		dcp->rate_proof.sequence++;
		dcp->rate_proof.rate.valid = false;
		dcp->rate_proof.lanes.valid = false;
		if (con && READ_ONCE(con->dcp) == to_platform_device(dcp->dev))
			WRITE_ONCE(con->edid_invalidation_pending, true);
		dcp_metadata_epoch_connection(&dcp->metadata.epoch,
					      dcp->metadata.epoch.generation, false);
		dcp->metadata.attributes_valid = false;
		dcp->metadata.timing_valid = false;
	}
	spin_unlock_irqrestore(&dcp->metadata.lock, flags);
	if (connected)
		dcp_180hz_notify(dcp);
}

void dcp_firmware_metadata_begin(struct apple_dcp *dcp)
{
	unsigned long flags;

	spin_lock_irqsave(&dcp->metadata.lock, flags);
	dcp->chunks.metadata_ticket = dcp_metadata_begin(&dcp->metadata.epoch);
	dcp->chunks.received = 0;
	dcp->chunks.contiguous = true;
	dcp->chunks.payload_complete = false;
	spin_unlock_irqrestore(&dcp->metadata.lock, flags);
}

static void dcp_firmware_metadata_notify(struct apple_dcp *dcp)
{
	unsigned long flags;
	bool ready;

	/* The sink's identity is enough: a timing that fits a descriptor is optional. */
	spin_lock_irqsave(&dcp->metadata.lock, flags);
	ready = dcp->metadata.attributes_valid &&
		dcp_metadata_matches(&dcp->metadata.epoch, dcp->metadata.attributes_ticket);
	spin_unlock_irqrestore(&dcp->metadata.lock, flags);
	if (ready && dcp->connector && READ_ONCE(dcp->connector->connected))
		schedule_work(&dcp->connector->hotplug_wq);
}

static bool dcp_firmware_metadata_complete(struct apple_dcp *dcp)
{
	return dcp->chunks.contiguous && dcp->chunks.payload_complete &&
	       dcp_metadata_matches(&dcp->metadata.epoch, dcp->chunks.metadata_ticket);
}

void dcp_firmware_metadata_attributes(struct apple_dcp *dcp,
				      const struct dcp_display_metadata *attributes)
{
	unsigned long flags;

	if (!dcp_firmware_metadata_enabled(dcp))
		return;
	spin_lock_irqsave(&dcp->metadata.lock, flags);
	if (dcp_metadata_matches(&dcp->metadata.epoch, dcp->chunks.metadata_ticket)) {
		dcp->metadata.attributes_valid = attributes && dcp_firmware_metadata_complete(dcp);
		if (dcp->metadata.attributes_valid) {
			dcp->metadata.attributes = *attributes;
			dcp->metadata.attributes_ticket = dcp->chunks.metadata_ticket;
		}
	}
	spin_unlock_irqrestore(&dcp->metadata.lock, flags);
	dcp_firmware_metadata_notify(dcp);
}

void dcp_firmware_metadata_timing(struct apple_dcp *dcp)
{
	unsigned long flags;
	unsigned int i, best = UINT_MAX;

	if (!dcp_firmware_metadata_enabled(dcp))
		return;
	spin_lock_irqsave(&dcp->metadata.lock, flags);
	if (!dcp_metadata_matches(&dcp->metadata.epoch, dcp->chunks.metadata_ticket))
		goto unlock;
	dcp->metadata.timing_valid = false;
	if (!dcp_firmware_metadata_complete(dcp))
		goto unlock;
	/*
	 * The EDID's detailed timing: the preferred mode when the firmware
	 * describes it fully, otherwise the highest-scored timing it marks
	 * IsPreferred, the one the sink's own EDID lists first.  An external
	 * display's preferred mode need not be one of those.
	 */
	for (i = 0; i < dcp->nr_modes; i++) {
		const struct dcp_display_mode *m = &dcp->modes[i];
		struct drm_display_mode timing = m->mode;

		if (!m->metadata_timing_valid)
			continue;
		/* A descriptor holds at most 655.35 MHz: faster modes are left to the list. */
		timing.flags |= m->metadata_sync_flags;
		if (!dcp_metadata_timing_fits(&timing))
			continue;
		if (best == UINT_MAX || (m->mode.type & DRM_MODE_TYPE_PREFERRED) ||
		    (!(dcp->modes[best].mode.type & DRM_MODE_TYPE_PREFERRED) &&
		     m->score > dcp->modes[best].score))
			best = i;
		if (m->mode.type & DRM_MODE_TYPE_PREFERRED)
			break;
	}
	if (best != UINT_MAX) {
		dcp->metadata.preferred = dcp->modes[best].mode;
		/* Desktop 26.x publishes its modes without their polarity. */
		dcp->metadata.preferred.flags |= dcp->modes[best].metadata_sync_flags;
		dcp->metadata.timing_ticket = dcp->chunks.metadata_ticket;
		dcp->metadata.timing_valid = true;
	}
unlock:
	spin_unlock_irqrestore(&dcp->metadata.lock, flags);
	dcp_firmware_metadata_notify(dcp);
}

bool dcp_firmware_metadata_current(struct apple_dcp *dcp, u64 generation)
{
	unsigned long flags;
	bool valid;

	spin_lock_irqsave(&dcp->metadata.lock, flags);
	valid = !dcp->metadata.epoch.invalidated && dcp->metadata.epoch.connected &&
		generation == dcp->metadata.epoch.generation;
	spin_unlock_irqrestore(&dcp->metadata.lock, flags);
	return valid;
}

const struct drm_edid *dcp_firmware_edid(struct apple_dcp *dcp, u64 *generation,
					 u32 *defaults)
{
	struct dcp_display_metadata attributes;
	struct drm_display_mode preferred;
	const struct drm_edid *edid;
	unsigned long flags;
	bool valid, timing = false;

	if (!dcp_firmware_metadata_enabled(dcp))
		return ERR_PTR(-ENODEV);
	spin_lock_irqsave(&dcp->metadata.lock, flags);
	valid = dcp->metadata.attributes_valid &&
		dcp_metadata_matches(&dcp->metadata.epoch, dcp->metadata.attributes_ticket);
	if (valid) {
		attributes = dcp->metadata.attributes;
		timing = dcp->metadata.timing_valid &&
			 dcp_metadata_matches(&dcp->metadata.epoch, dcp->metadata.timing_ticket);
		if (timing)
			preferred = dcp->metadata.preferred;
		*generation = dcp->metadata.epoch.generation;
	}
	spin_unlock_irqrestore(&dcp->metadata.lock, flags);
	if (!valid)
		return ERR_PTR(-ENODATA);
	if (!timing)
		attributes.defaults |= DCP_METADATA_DEFAULT_TIMING;
	*defaults = attributes.defaults;
	edid = dcp_metadata_edid(&attributes, timing ? &preferred : NULL);
	spin_lock_irqsave(&dcp->metadata.lock, flags);
	valid = !dcp->metadata.epoch.invalidated && dcp->metadata.epoch.connected &&
		*generation == dcp->metadata.epoch.generation;
	spin_unlock_irqrestore(&dcp->metadata.lock, flags);
	if (!valid && !IS_ERR(edid)) {
		drm_edid_free(edid);
		return ERR_PTR(-ESTALE);
	}
	return edid;
}

/*
 * m1n1 reserves the original ADT as a phram node labelled "adt". Read it
 * without an MTD dependency.
 */
void dcp_panel_read_dimensions(struct apple_dcp *dcp, struct device_node *panel_np)
{
	of_property_read_u32(panel_np, "width-mm", &dcp->panel.width_mm);
	/* Read the full height first: adj-height-mm is optional. */
	of_property_read_u32(panel_np, "height-mm", &dcp->panel.height_mm);
	if (dcp->notch_height)
		of_property_read_u32(panel_np, "adj-height-mm", &dcp->panel.height_mm);
}

/*
 * Every internal panel gets an identity, so userspace can tell it apart and
 * keep per-display settings such as its brightness.  The identity state is
 * allocated at probe (bind may fail and run again); bind fills it in.
 */
static void dcp_panel_read_adt(struct apple_dcp *dcp)
{
	bool desktop = dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP;
	struct dcp_panel_adt panel = {
		/* The J616s panel kept the product code it was first published with. */
		.identity = { .manufacturer = "APP", .product = desktop ? 0x0616 : 0 },
		.width_mm = dcp->panel.width_mm,
		.height_mm = dcp->panel.height_mm,
	};
	struct device_node *np;
	const char *label;
	struct resource res;
	void *data;
	int ret = -ENODATA;

	/* Explicit generic label when no serial or product is provided. */
	strscpy(panel.identity.name, "Apple Panel", sizeof(panel.identity.name));
	for_each_compatible_node(np, NULL, "phram") {
		if (of_property_read_string(np, "label", &label) || strcmp(label, "adt"))
			continue;
		if (of_address_to_resource(np, 0, &res) ||
		    !resource_size(&res) || resource_size(&res) > SZ_16M)
			break;
		data = memremap(res.start, resource_size(&res), MEMREMAP_WB);
		if (!data)
			break;
		ret = dcp_panel_adt_parse(data, resource_size(&res), &panel);
		memunmap(data);
		break;
	}
	of_node_put(np);
	/*
	 * The board's OF panel dimensions remain valid if ADT has none.  With
	 * the notch hidden the modes are trimmed, so keep OF's adj-height-mm.
	 */
	dcp->panel.width_mm = panel.width_mm;
	if (!dcp->notch_height)
		dcp->panel.height_mm = panel.height_mm;
	if (dcp->panel_identity)
		dcp->panel_identity->adt = panel.identity;
	if (ret || !dcp_panel_gamut_color_space(panel.gamut))
		dev_info(dcp->dev, "panel ADT: no known colour gamut, EDID primaries default to Display P3\n");
	dcp->panel.color_target =
		dcp_panel_color_target(ret ? DCP_PANEL_GAMUT_UNSPECIFIED : panel.gamut);
	/*
	 * Whether the panel has EDR headroom at all is the machine's to say: an
	 * XDR panel's backlight node carries EDRPotentialHeadroom above 1.0, an
	 * SDR panel none.  Without it the panel gets no peak, so it shows no PQ
	 * content as EDR and offers userspace no HDR (dcp_panel_edr()).
	 */
	dcp->panel.edr_ceiling = dcp_edr_ceiling(panel.edr_potential_headroom);
	/*
	 * Firmware 27 reports no peak (desktop 26.x: res_max_panel_brightness()).
	 * The ADT's LmaxProduct gives it (1600 nits on the M5 Pro).  Only a peak
	 * above the SDR range gives headroom.
	 */
	if (dcp->panel.edr_ceiling && dcp->fw_compat == DCP_FIRMWARE_V_27_0) {
		u32 peak = panel.lmax_product >> 16;

		if (peak > dcp->brightness.maximum && peak <= 10000) {
			dev_info(dcp->dev, "panel peak luminance %u nits (ADT)\n", peak);
			WRITE_ONCE(dcp->panel.peak_nits, peak);
		}
	}
	dev_info(dcp->dev, "panel ADT: %s, panel node %s, dimensions %ux%u mm\n",
		 ret ? "unavailable" : "parsed", panel.found ? "present" : "absent",
		 dcp->panel.width_mm, dcp->panel.height_mm);
	if (dcp->panel.edr_ceiling)
		dev_info(dcp->dev, "panel EDR headroom up to %u.%03u\n",
			 dcp->panel.edr_ceiling / 1000, dcp->panel.edr_ceiling % 1000);
}

/* Internal panel identity has no detachable Type-C service or EDID transport. */
void dcp_panel_metadata_replace(struct apple_dcp *dcp,
				const struct dcp_display_metadata *metadata)
{
	struct dcp_panel_identity *id = dcp->panel_identity;
	struct dcp_display_metadata merged;
	unsigned long flags;
	bool changed = false;

	if (!metadata || !id || !dcp_has_panel(dcp))
		return;
	spin_lock_irqsave(&dcp->metadata.lock, flags);
	merged = *metadata;
	if (id->metadata_valid && merged.product == id->metadata.product &&
	    !memcmp(merged.manufacturer, id->metadata.manufacturer, 4)) {
		const struct dcp_display_metadata *old = &id->metadata;
		bool same_serial = !merged.serial || merged.serial == old->serial;

		/* Zero/empty optional fields mean unspecified, not a new panel. */
		if (!merged.name[0])
			memcpy(merged.name, old->name, sizeof(merged.name));
		if (!merged.serial)
			merged.serial = old->serial;
		if (same_serial && !merged.serial_text[0])
			memcpy(merged.serial_text, old->serial_text, sizeof(merged.serial_text));
		/* Standalone ProductAttributes setters omit the colour description. */
		if (same_serial && !merged.chromaticity[0][0] && !merged.white[0]) {
			memcpy(merged.chromaticity, old->chromaticity, sizeof(merged.chromaticity));
			memcpy(merged.white, old->white, sizeof(merged.white));
			merged.gamma = old->gamma;
		}
		if (!merged.year)
			merged.year = old->year;
		if (!merged.week)
			merged.week = old->week;
	}
	if (!id->metadata_valid || memcmp(&id->metadata, &merged, sizeof(merged))) {
		id->metadata = merged;
		id->metadata_valid = true;
		if (!id->raw_edid_size) {
			id->generation++;
			changed = true;
		}
	}
	spin_unlock_irqrestore(&dcp->metadata.lock, flags);
	if (changed && dcp->connector)
		dcp_queue_hotplug(dcp->connector);
}

/* A checksum alone does not guarantee usable userspace identity strings. */
static bool dcp_panel_edid_has_identity(const u8 *raw)
{
	u16 vendor = (u16)raw[8] << 8 | raw[9];
	bool model = raw[10] || raw[11];
	bool serial = raw[12] || raw[13] || raw[14] || raw[15];

	if (vendor & 0x8000)
		return false;
	for (u32 shift = 0; shift <= 10; shift += 5)
		if (!((vendor >> shift) & 31) || ((vendor >> shift) & 31) > 26)
			return false;
	for (u32 offset = 54; offset <= 108; offset += 18) {
		const u8 *desc = raw + offset;
		bool text = false;

		if (desc[0] || desc[1] || desc[2] || desc[4])
			continue;
		for (u32 i = 5; i < 18 && desc[i] != '\n'; i++) {
			if (desc[i] < 0x20 || desc[i] > 0x7e) {
				text = false;
				break;
			}
			text |= desc[i] != ' ';
		}
		if (desc[3] == EDID_DETAIL_MONITOR_NAME)
			model |= text;
		if (desc[3] == EDID_DETAIL_MONITOR_SERIAL)
			serial |= text;
	}
	return model && serial;
}

/* Preserve a validated real EDID ahead of any metadata-derived fallback. */
void dcp_panel_edid_receive(struct apple_dcp *dcp, const void *blob, size_t len)
{
	struct dcp_panel_identity *id = dcp->panel_identity;
	const struct drm_edid *edid;
	const u8 *raw;
	size_t size;
	unsigned long flags;
	bool changed;

	if (!id || !dcp_has_panel(dcp) || parse_panel_edid_data(blob, len, &raw, &size))
		return;
	edid = drm_edid_alloc(raw, size);
	if (!edid)
		return;
	if (!drm_edid_valid(edid) || !dcp_panel_edid_has_identity(raw)) {
		drm_edid_free(edid);
		return;
	}
	spin_lock_irqsave(&dcp->metadata.lock, flags);
	changed = size != id->raw_edid_size || memcmp(raw, id->raw_edid, size);
	if (changed) {
		memcpy(id->raw_edid, raw, size);
		id->raw_edid_size = size;
		id->generation++;
	}
	spin_unlock_irqrestore(&dcp->metadata.lock, flags);
	drm_edid_free(edid);
	if (changed && dcp->connector)
		dcp_queue_hotplug(dcp->connector);
}

bool dcp_panel_metadata_current(struct apple_dcp *dcp, u64 generation)
{
	unsigned long flags;
	bool valid;

	if (!dcp->panel_identity)
		return false;
	spin_lock_irqsave(&dcp->metadata.lock, flags);
	valid = generation == dcp->panel_identity->generation;
	spin_unlock_irqrestore(&dcp->metadata.lock, flags);
	return valid;
}

const struct drm_edid *dcp_panel_edid_snapshot(struct apple_dcp *dcp,
					       const struct dcp_display_mode *modes,
					       unsigned int count, u64 *generation)
{
	struct dcp_panel_identity *id = dcp->panel_identity;
	struct dcp_display_metadata metadata;
	const struct drm_edid *edid;
	u8 *raw;
	size_t size;
	unsigned long flags;

	if (!id)
		return ERR_PTR(-ENODEV);
	raw = kmalloc_objs(u8, sizeof(id->raw_edid), GFP_KERNEL);
	if (!raw)
		return ERR_PTR(-ENOMEM);
	spin_lock_irqsave(&dcp->metadata.lock, flags);
	size = id->raw_edid_size;
	memcpy(raw, id->raw_edid, size);
	metadata = id->metadata_valid ? id->metadata : id->adt;
	*generation = id->generation;
	spin_unlock_irqrestore(&dcp->metadata.lock, flags);
	/* PQ content is shown as EDR up to the peak (see dcp_edr_prepare()). */
	if (READ_ONCE(dcp->panel.peak_nits) && dcp_fw_panel_decodes_pq(dcp)) {
		metadata.pq = true;
		metadata.static_metadata_type1 = true;
		metadata.bt2020_rgb = true;
		metadata.max_luminance = dcp->panel.peak_nits << 16;
		metadata.max_fall = metadata.max_luminance;
		metadata.min_luminance = 0;
	}
	/* The caller supplies the same retained catalog it is publishing. */
	edid = size ? drm_edid_alloc(raw, size) :
		dcp_panel_edid(&metadata, dcp->panel.color_target, modes, count,
			       dcp->panel.width_mm, dcp->panel.height_mm);
	kfree(raw);
	if (!edid)
		return ERR_PTR(-ENOMEM);
	if (!IS_ERR(edid) && !dcp_panel_metadata_current(dcp, *generation)) {
		drm_edid_free(edid);
		return ERR_PTR(-ESTALE);
	}
	return edid;
}

void dcp_set_dimensions(struct apple_dcp *dcp, u64 generation)
{
	struct apple_connector *apple_connector = READ_ONCE(dcp->connector);
	struct drm_connector *connector = apple_connector ? &apple_connector->base : NULL;
	int width_mm, height_mm, i;

	if (connector)
		mutex_lock(&connector->dev->mode_config.mutex);
	mutex_lock(&dcp->modes_lock);
	if (generation != dcp->modes_generation ||
	    apple_connector != READ_ONCE(dcp->connector))
		goto out_unlock;
	width_mm = dcp->width_mm;
	height_mm = dcp->height_mm;
	if (!width_mm || !height_mm) {
		width_mm = dcp->panel.width_mm;
		height_mm = dcp->panel.height_mm;
	}
	if (connector) {
		connector->display_info.width_mm = width_mm;
		connector->display_info.height_mm = height_mm;
	}
	for (i = 0; i < dcp->nr_modes; ++i) {
		dcp->modes[i].mode.width_mm = width_mm;
		dcp->modes[i].mode.height_mm = height_mm;
	}
out_unlock:
	mutex_unlock(&dcp->modes_lock);
	if (connector)
		mutex_unlock(&connector->dev->mode_config.mutex);
}

void dcp_update_connector_dimensions(struct apple_dcp *dcp,
				     struct drm_connector *connector)
{
	int width_mm = READ_ONCE(dcp->width_mm);
	int height_mm = READ_ONCE(dcp->height_mm);

	lockdep_assert_held(&connector->dev->mode_config.mutex);
	if (!width_mm || !height_mm) {
		width_mm = dcp->panel.width_mm;
		height_mm = dcp->panel.height_mm;
	}
	connector->display_info.width_mm = width_mm;
	connector->display_info.height_mm = height_mm;
}

bool dcp_has_panel(struct apple_dcp *dcp)
{
	return iomfb_is_m4(dcp) || dcp->panel.width_mm > 0;
}

int dcp_set_crc(struct drm_crtc *crtc, bool enabled)
{
	struct apple_crtc *ac = to_apple_crtc(crtc);
	struct apple_dcp *dcp = platform_get_drvdata(ac->dcp);

	if (iomfb_is_m4(dcp))
		return enabled ? -EOPNOTSUPP : 0;

	WRITE_ONCE(dcp->crc_enabled, enabled);

	return 0;
}

/*
 * Helper to send a DRM vblank event. We do not know how call swap_submit_dcp
 * without surfaces. To avoid timeouts in drm_atomic_helper_wait_for_vblanks
 * send a vblank event via a workqueue.
 */
static void dcp_delayed_vblank(struct work_struct *work)
{
	struct apple_dcp *dcp;

	struct apple_crtc *crtc;

	dcp = container_of(work, struct apple_dcp, vblank_wq);
	/* RTKit can report a crash before the pipeline has a CRTC. */
	crtc = READ_ONCE(dcp->crtc);
	if (!crtc)
		return;
	mdelay(5);
	dcp_drm_crtc_vblank(crtc);
}

static struct apple_dcp_afkep *dcp_afkep(struct apple_dcp *dcp, u8 endpoint)
{
	if (dcp->v27_sleep_transport && endpoint >= 0x20 && endpoint < 0x40) {
		struct apple_dcp_afkep *ep = READ_ONCE(dcp->sleep_v27_ep[endpoint - 0x20]);

		if (ep)
			return ep;
	}
	/* The auxiliary endpoints of a desktop 26.x processor. */
	if (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP &&
	    endpoint >= 0x20 && endpoint < 0x40) {
		struct apple_dcp_afkep *ep =
			READ_ONCE(dcp->desktop->graph[endpoint - 0x20]);

		if (ep)
			return ep;
	}
	if (dcp_is_ext26(dcp)) {
		if (endpoint == 0x27)
			return dcp->ext26_aux[0];
		if (endpoint == 0x29)
			return dcp->ext26_aux[1];
		if (endpoint == 0x2c)
			return dcp->ext26_aux[2];
	}
	/* The J700 DCPEXT's audio service sits on endpoint 0x2b, not AV 0x29. */
	if (!IS_ERR_OR_NULL(dcp->avep) && endpoint == dcp->avep->endpoint)
		return dcp->avep;
	/* A firmware 27 panel's AV and DP services (J714s: dcp->v27_j714s). */
	if (dcp->v27_j714s && endpoint >= 0x20 && endpoint < 0x40) {
		struct apple_dcp_afkep *ep = READ_ONCE(dcp->panelav[endpoint - 0x20]);

		if (ep)
			return ep;
	}
	/* DPAV 0x2a on H17P overlaps the legacy DPTX endpoint number. */
	if (dcp->dcpavservep && endpoint == dcp->dcpavservep->endpoint)
		return dcp->dcpavservep;
	if (dcp->dptxep && endpoint == dcp->dptxep->endpoint)
		return dcp->dptxep;
	switch (endpoint) {
	case AV_ENDPOINT:
		return dcp->avep;
	case SYSTEM_ENDPOINT:
		return dcp->systemep;
	case DISP0_ENDPOINT:
		return dcp->ibootep;
	case DPTX_CONTROLLER_ENDPOINT:
		return dcp->dptx_controller_ep;
	default:
		return NULL;
	}
}

/* RX and the watchdog may race to finish one present, never both. */
bool dcp_desktop_present_complete(struct apple_dcp *dcp, u32 id)
{
	return id == READ_ONCE(dcp->desktop->present_id) &&
		xchg(&dcp->desktop->present_pending, false);
}

#define DCP_SWAP_WATCHDOG_MS		1000
#define DCP_SWAP_WATCHDOG_RETRAINS	5

/*
 * DCP drops swaps without completing them while an external pipe is not
 * enabled, for instance after a modeset that raced a Type-C sink which had
 * not asserted HPD yet. Userspace would then wait for the flip until the
 * commit times out, stalling every output it drives. Complete the flip,
 * mark the mode invalid so later commits do not wait for DCP, and let the
 * hotplug worker re-apply the active CRTC.  On H17P the dropped present is
 * also retired, so that the commands queued behind it can run.
 */
VISIBLE_IF_KUNIT void dcp_swap_watchdog(struct work_struct *work)
{
	struct apple_dcp *dcp =
		container_of(to_delayed_work(work), struct apple_dcp,
			     swap_watchdog_wq);

	if (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP) {
		if (time_before(jiffies, dcp->swap_watchdog_deadline) ||
		    !xchg(&dcp->desktop->present_pending, false))
			return;
		/* Retain displaced buffers until a later present really completes. */
		dcp_unarm_retained_framebuffers(dcp, READ_ONCE(dcp->desktop->present_id));
		dcp_backlight_desktop_finish(dcp, READ_ONCE(dcp->desktop->present_id),
					     true, false);
		/*
		 * The firmware did not take a frame on the adopted loader mode:
		 * set the mode after all, through the hotplug worker.
		 */
		if (xchg(&dcp->desktop->takeover_adopted, false)) {
			dev_warn(dcp->dev, "no swap completed on the adopted mode, setting it\n");
			dcp->desktop->mode_live = false;
			dcp_mode_invalidate(&dcp->mode_state);
			dcp_drm_crtc_vblank(dcp->crtc);
			if (dcp->connector)
				dcp_queue_hotplug(dcp->connector);
			return;
		}
	}

	if (!iomfb_retire_dropped_present_h17p(dcp))
		return;

	if (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP &&
	    READ_ONCE(dcp->vrr_enabled)) {
		WRITE_ONCE(dcp->desktop->vrr_failed, true);
		WRITE_ONCE(dcp->vrr_enabled, false);
		dev_warn(dcp->dev, "adaptive swap timed out, restoring fixed refresh\n");
	}
	dev_warn(dcp->dev, "swap not completed, retraining the display\n");
	dcp_mode_invalidate(&dcp->mode_state);
	dcp_drm_crtc_vblank(dcp->crtc);
	if (dcp->connector &&
	    dcp->swap_watchdog_retrains++ < DCP_SWAP_WATCHDOG_RETRAINS)
		dcp_queue_hotplug(dcp->connector);
}

void dcp_swap_watchdog_arm(struct apple_dcp *dcp)
{
	/*
	 * Every external pipe can lose its sink under an accepted swap, not
	 * only a Type-C route: an HDMI display on a fixed port also drops HPD,
	 * for instance while it wakes from standby after DPMS on.  Unwatched,
	 * the dropped present holds the IOMFB queue until its ten second
	 * timeout, which declares the coprocessor crashed, and the mode set
	 * that would bring the display back waits behind it.
	 */
	if (dcp_is_typec_output(dcp) || !dcp_has_panel(dcp) ||
	    dcp_desktop_swap_watched(dcp)) {
		dcp->swap_watchdog_deadline = jiffies +
			msecs_to_jiffies(DCP_SWAP_WATCHDOG_MS);
		mod_delayed_work(system_dfl_wq, &dcp->swap_watchdog_wq,
				 msecs_to_jiffies(DCP_SWAP_WATCHDOG_MS));
	}
}

void dcp_swap_watchdog_complete(struct apple_dcp *dcp)
{
	cancel_delayed_work(&dcp->swap_watchdog_wq);
	dcp->swap_watchdog_retrains = 0;
	/* A completed swap on the adopted mode proves it. */
	dcp_takeover_adopt_proven(dcp);
}

/*
 * The firmware reports that the DisplayPort sink stopped answering, or that
 * the link did not start.  On the external H17P display, the mode set
 * before, or being set, has no link any more: drop it, also across a mode
 * set in flight, and have the hotplug worker set the mode of the CRTC again
 * or report the display lost (dcp_external_relink()).  A mode set still in
 * flight reports this itself when it finishes, and before any mode was set
 * there is nothing to recover.
 */
void dcp_external_link_fault(struct apple_dcp *dcp)
{
	dcp_180hz_invalidate(dcp);
	if (dcp_is_retained_external(dcp) && dcp_mode_invalidate(&dcp->mode_state))
		dcp_handle_hotplug_actions(dcp, DCP_HOTPLUG_NOTIFY);
}

static void dcp_recv_msg(void *cookie, u8 endpoint, u64 message)
{
	struct apple_dcp *dcp = cookie;
	struct apple_dcp_afkep *ep;
	int ret;

	if (READ_ONCE(dcp->quiescing))
		return;

	trace_dcp_recv_msg(dcp, endpoint, message);

	/* A failed T8122 dcpext: its firmware may still talk, nobody listens. */
	if (READ_ONCE(dcp->ext_dead))
		return;
	/* Include traffic hidden by the fail-stop logging branch below. */
	if (dcp->v27_sleep_transport && endpoint >= 0x20 &&
	    endpoint != IOMFB_ENDPOINT && !dcp_afkep(dcp, endpoint))
		WRITE_ONCE(dcp->sleep_v27_unhandled, true);

	/*
	 * H17P starts endpoints that have no AFK instance behind them (the
	 * remote allocator endpoint, for one).  Log their messages rather than
	 * dereferencing a NULL afkep or warning about an unknown endpoint.
	 */
	if (dcp_fail_stop(dcp) && endpoint != IOMFB_ENDPOINT &&
	    !dcp_afkep(dcp, endpoint)) {
		dev_dbg_ratelimited(dcp->dev, "ep %#04x: %#llx\n", endpoint,
				    message);
		return;
	}

	if (endpoint == IOMFB_ENDPOINT)
		return iomfb_recv_msg(dcp, message);

	ep = dcp_afkep(dcp, endpoint);

	if (!ep) {
		dev_warn_ratelimited(dcp->dev,
				     "dropping message for unhandled endpoint %#x\n",
				     endpoint);
		return;
	}

	ret = afk_receive_message(ep, message);
	if (ret && dcp->v27_sleep_transport)
		WRITE_ONCE(dcp->sleep_v27_unhandled, true);
}

static void dcp_recv_msg_timed(void *cookie, u8 endpoint, u64 message, u64 received_ns)
{
	struct apple_dcp *dcp = cookie;

	if (dcp_is_ext26(dcp) && endpoint == IOMFB_ENDPOINT)
		dcp->ext26_rx_ns = received_ns;
	dcp_recv_msg(cookie, endpoint, message);
}

static void dcp_rtk_crashed(void *cookie, const void *crashlog, size_t crashlog_size)
{
	struct apple_dcp *dcp = cookie;

	if (READ_ONCE(dcp->quiescing))
		return;

	/*
	 * A failed T8122 dcpext: its start never ran (start_done is not set
	 * up) and it has no connector. Its firmware may still report a crash.
	 */
	if (READ_ONCE(dcp->ext_dead)) {
		dcp->crashed = true;
		dev_err(dcp->dev, "unusable external display processor has crashed\n");
		return;
	}
	dcp->crashed = true;
	dcp_peer_forget(dcp);
	dev_err(dcp->dev, "DCP has crashed\n");
	if (dcp_fail_stop(dcp) &&
	    dcp->hw.iomfb_method_profile != DCP_IOMFB_METHODS_H17G) {
		/* No in-place restart exists; the last scanout stays retained. */
		dev_err(dcp->dev, "a reboot is required to restore the display\n");
		/*
		 * Nothing will complete a present that was in flight.  Before
		 * the pipeline is linked there is no event to complete.
		 */
		if (READ_ONCE(dcp->crtc))
			schedule_work(&dcp->vblank_wq);
	}
	if (dcp->connector) {
		dcp->connector->connected = 0;
		apple_connector_edid_set_live(dcp->connector, false);
		dcp_queue_hotplug(dcp->connector);
	}
	complete(&dcp->start_done);
}

/*
 * Check that every IOMMU page of [iova, iova + size) translates to the same
 * offset from @phys as it has from @iova.
 */
static int dcp_check_iova_contiguous(struct iommu_domain *domain,
				     dma_addr_t iova, size_t size,
				     phys_addr_t phys)
{
	unsigned long pgsize = domain->pgsize_bitmap ?
			       1UL << __ffs(domain->pgsize_bitmap) : PAGE_SIZE;
	dma_addr_t end = iova + size;
	dma_addr_t addr = iova;

	while (addr < end) {
		if (iommu_iova_to_phys(domain, addr) != phys + (addr - iova))
			return -EINVAL;
		addr = ALIGN_DOWN(addr, pgsize) + pgsize;
	}

	return 0;
}

#define DCP_RTKIT_HANDOFF		"dcp-live-v1"
#define DCP_RTKIT_LIVE_BUFFER_CELLS	5
#define DCP_RTKIT_LIVE_MAX_BUFFERS	4

struct dcp_rtkit_live {
	struct apple_rtkit_adopted_session session;
	struct apple_rtkit_inherited_buffer buffers[DCP_RTKIT_LIVE_MAX_BUFFERS];
};

/*
 * Inside one of this DCP's no-map reserved-memory carveouts. Those are also what
 * the IOMMU core rebuilds the DCP's DART mappings from when it takes over a
 * locked root, so a buffer outside them would lose its mapping at attach. A
 * region in the linear map would alias the write-combined mapping of the buffer
 * with a cacheable one, and a reusable (CMA) region could be handed out.
 */
static bool dcp_rtkit_live_carveout(struct device_node *np, phys_addr_t phys,
				    size_t size)
{
	int i, count = of_count_phandle_with_args(np, "memory-region", NULL);
	bool found = false;

	for (i = 0; !found && i < count; i++) {
		struct device_node *mem = of_parse_phandle(np, "memory-region", i);
		struct reserved_mem *rmem;

		if (!mem)
			break;
		rmem = of_reserved_mem_lookup(mem);
		found = rmem && of_property_present(mem, "no-map") &&
			!of_property_present(mem, "reusable") &&
			phys >= rmem->base && size <= rmem->size &&
			phys - rmem->base <= rmem->size - size;
		of_node_put(mem);
	}
	return found;
}

static void dcp_rtkit_live_unmap(struct dcp_rtkit_live *live)
{
	unsigned int i;

	for (i = 0; i < live->session.num_buffers; i++)
		vunmap(live->buffers[i].shmem.private);
	live->session.num_buffers = 0;
}

/*
 * A boot stage that negotiated RTKit with this DCP and handed it over running
 * describes the session on the node, with the RTKit handoff properties of other
 * co-processors handed over running: apple,rtkit-handoff ("dcp-live-v1") and
 * apple,rtkit-buffers (<ep dva_hi dva_lo size is_mapped> per system buffer, the
 * device address being the DART input address), plus apple,rtkit-version and
 * apple,rtkit-epmap (word i = endpoints 32i..32i+31). Each buffer lies in one of
 * the node's memory-region carveouts, mapped there through its iommu-addresses.
 * Such a firmware does not repeat HELLO or EPMAP. Returns 1 with the session
 * filled in, 0 without a description, or an error for one that cannot be adopted
 * safely.
 */
static int dcp_rtkit_live_parse(struct apple_dcp *dcp, struct dcp_rtkit_live *live)
{
	u32 cells[DCP_RTKIT_LIVE_MAX_BUFFERS * DCP_RTKIT_LIVE_BUFFER_CELLS];
	struct device_node *np = dcp->dev->of_node;
	struct iommu_domain *domain;
	const char *handoff;
	int count, i, ret;
	u32 version;

	if (!of_property_present(np, "apple,rtkit-handoff"))
		return 0;
	ret = of_property_read_string(np, "apple,rtkit-handoff", &handoff);
	if (ret)
		return ret;
	if (strcmp(handoff, DCP_RTKIT_HANDOFF)) {
		dev_err(dcp->dev, "unknown RTKit handoff \"%s\"\n", handoff);
		return -EINVAL;
	}
	if (!(readl_relaxed(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL) &
	      APPLE_DCP_COPROC_CPU_CONTROL_RUN)) {
		dev_err(dcp->dev, "live RTKit session without a running CPU\n");
		return -ENODEV;
	}
	ret = of_property_read_u32(np, "apple,rtkit-version", &version);
	if (ret || version > U16_MAX)
		return ret ?: -EINVAL;
	live->session.protocol_version = version;
	ret = of_property_read_u32_array(np, "apple,rtkit-epmap",
					 live->session.epmap,
					 APPLE_RTKIT_ADOPTED_EPMAP_WORDS);
	if (ret)
		return ret;

	/* A session without shared buffers has the property, empty. */
	if (!of_find_property(np, "apple,rtkit-buffers", NULL))
		return -EINVAL;
	count = of_property_count_u32_elems(np, "apple,rtkit-buffers");
	if (count == -ENODATA)
		count = 0;
	if (count < 0 || count > ARRAY_SIZE(cells) ||
	    count % DCP_RTKIT_LIVE_BUFFER_CELLS)
		return -EINVAL;
	if (count) {
		ret = of_property_read_u32_array(np, "apple,rtkit-buffers",
						 cells, count);
		if (ret)
			return ret;
	}
	count /= DCP_RTKIT_LIVE_BUFFER_CELLS;

	domain = iommu_get_domain_for_dev(dcp->dev);
	if (count && !domain)
		return -ENODEV;

	live->session.buffers = live->buffers;
	for (i = 0; i < count; i++) {
		const u32 *t = &cells[i * DCP_RTKIT_LIVE_BUFFER_CELLS];
		struct apple_rtkit_inherited_buffer *b = &live->buffers[i];
		u64 iova = (u64)t[1] << 32 | t[2];
		u64 size = t[3];
		phys_addr_t phys;

		/* The system endpoints with shared buffers, as for other handoffs. */
		if ((t[0] != 1 && t[0] != 2 && t[0] != 4 && t[0] != 8) ||
		    t[4] > 1 || !size || size > SZ_16M || !PAGE_ALIGNED(iova) ||
		    !PAGE_ALIGNED(size) || iova + size < iova) {
			ret = -EINVAL;
			goto fail;
		}
		/* The DCP's own DART says where the buffer is; it must be contiguous. */
		phys = iommu_iova_to_phys(domain, iova);
		ret = phys ? dcp_check_iova_contiguous(domain, iova, size, phys) : -ENXIO;
		if (ret) {
			dev_err(dcp->dev, "live RTKit buffer ep%u iova %#llx+%#llx is not mapped\n",
				t[0], iova, size);
			goto fail;
		}
		if (!dcp_rtkit_live_carveout(np, phys, size)) {
			dev_err(dcp->dev, "live RTKit buffer %pa+%#llx is not in a DCP carveout\n",
				&phys, size);
			ret = -EACCES;
			goto fail;
		}

		/* Firmware writes without CPU cache maintenance. */
		ret = dcp_vmap_wc(phys, size, &b->shmem.iomem, &b->shmem.private);
		if (ret)
			goto fail;
		b->endpoint = t[0];
		b->shmem.iova = iova;
		b->shmem.size = size;
		/*
		 * The is_mapped cell only says who placed the buffer; Linux has
		 * mapped every one here, and is_mapped makes RTKit unmap it.
		 */
		b->shmem.is_mapped = true;
		live->session.num_buffers = i + 1;
	}
	return 1;

fail:
	dcp_rtkit_live_unmap(live);
	return ret;
}

int dcp_rtk_shmem_setup(void *cookie, struct apple_rtkit_shmem *bfr)
{
	struct apple_dcp *dcp = cookie;
	int ret;

	if (bfr->iova && dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP)
		return dcp_desktop_shmem_setup(dcp, bfr);

	if (bfr->iova) {
		struct iommu_domain *domain =
			iommu_get_domain_for_dev(dcp->dev);
		phys_addr_t phy_addr;

		if (!domain)
			return -ENOMEM;

		// TODO: get map from device-tree
		phy_addr = iommu_iova_to_phys(domain, bfr->iova);
		if (!phy_addr)
			return -ENOMEM;
		/* Firmware 27's DVAs resolve through its own retained mappings. */
		if (dcp->fw_compat == DCP_FIRMWARE_V_27_0 &&
		    !dcp_fw_phys_in_dram(phy_addr)) {
			dev_err(dcp->dev, "shmem_setup: iova %pad is not in DRAM\n",
				&bfr->iova);
			return -EACCES;
		}

		/* memremap() below needs the whole buffer physically contiguous */
		ret = dcp_check_iova_contiguous(domain, bfr->iova, bfr->size,
						phy_addr);
		if (ret) {
			dev_err(dcp->dev,
				"shmem_setup: iova %pad (%#zx bytes) is not physically contiguous\n",
				&bfr->iova, bfr->size);
			return ret;
		}

		/* Firmware writes without CPU cache maintenance. */
		bfr->buffer = memremap(phy_addr, bfr->size, MEMREMAP_WC);
		if (!bfr->buffer)
			return -ENOMEM;

		bfr->is_mapped = true;
		dev_info(dcp->dev,
			 "shmem_setup: iova: %lx -> pa: %lx -> iomem: %lx\n",
			 (uintptr_t)bfr->iova, (uintptr_t)phy_addr,
			 (uintptr_t)bfr->buffer);
	} else {
		bfr->buffer = dma_alloc_coherent(dcp->dev, bfr->size,
						 &bfr->iova, GFP_KERNEL);
		if (!bfr->buffer)
			return -ENOMEM;

		dev_info(dcp->dev, "shmem_setup: iova: %lx, buffer: %lx\n",
			 (uintptr_t)bfr->iova, (uintptr_t)bfr->buffer);
	}

	return 0;
}

void dcp_rtk_shmem_destroy(void *cookie, struct apple_rtkit_shmem *bfr)
{
	struct apple_dcp *dcp = cookie;

	if (bfr->is_mapped && bfr->private)
		vunmap(bfr->private);
	else if (bfr->is_mapped)
		memunmap(bfr->buffer);
	else
		dma_free_coherent(dcp->dev, bfr->size, bfr->buffer, bfr->iova);
}

/*
 * The firmware names its own choice in the line of every mode set it makes, "... DSC=YES VRR=NO
 * link: 1": kept for the link report. The line stays at info.
 */
static bool dcp_rtk_syslog_mode_set(void *cookie, const char *context, const char *message)
{
	struct apple_dcp *dcp = cookie;

	if (strstr(message, "mode_set_gated")) {
		if (strstr(message, "DSC=YES"))
			WRITE_ONCE(dcp->link_dsc, 1);
		else if (strstr(message, "DSC=NO"))
			WRITE_ONCE(dcp->link_dsc, 2);
	}
	return false;
}

/*
 * The T6050 internal DCP (hw.only_120hz_modes) can't survive a mode set away
 * from the timing iBoot left the panel at: 120 -> 60 Hz crashes it, and so does
 * 60 -> 120 Hz when macOS left the panel at 60 Hz.  The firmware names that
 * rate when it starts, "IOMFB update_rr_index syncrate 60", before any mode set
 * of ours: keep the first one (dcp_mode_settable()).
 */
static void dcp_rtk_syslog_boot_rate(struct apple_dcp *dcp, const char *message)
{
	const char *p;
	u32 rate;

	if (!dcp->hw.only_120hz_modes || READ_ONCE(dcp->boot_rate))
		return;
	p = strstr(message, "update_rr_index syncrate ");
	if (!p || sscanf(p, "update_rr_index syncrate %u", &rate) != 1)
		return;
	if (rate >= 24 && rate <= 240)
		WRITE_ONCE(dcp->boot_rate, rate);
}

static bool dcp_rtk_syslog_is_debug(void *cookie, const char *context, const char *message)
{
	dcp_rtk_syslog_boot_rate(cookie, message);
	return dcp_h17p_syslog_is_debug(context, message);
}

static struct apple_rtkit_ops rtkit_ops = {
	.syslog_is_debug = dcp_rtk_syslog_is_debug,
	.crashed = dcp_rtk_crashed,
	.recv_message = dcp_recv_msg,
	.recv_message_timed = dcp_recv_msg_timed,
	.shmem_setup = dcp_rtk_shmem_setup,
	.shmem_destroy = dcp_rtk_shmem_destroy,
};

/* For a processor with the link report (hw.link_report): its log lines are searched. */
static const struct apple_rtkit_ops link_report_rtkit_ops = {
	.syslog_is_debug = dcp_rtk_syslog_mode_set,
	.crashed = dcp_rtk_crashed,
	.recv_message = dcp_recv_msg,
	.shmem_setup = dcp_rtk_shmem_setup,
	.shmem_destroy = dcp_rtk_shmem_destroy,
};

static const struct apple_rtkit_ops external_h17p_rtkit_ops = {
	.flags = APPLE_RTKIT_COPROC_PLACES_BUFFERS,
	.syslog_is_debug = dcp_rtk_syslog_is_debug,
	.crashed = dcp_rtk_crashed,
	.recv_message = dcp_recv_msg,
	.recv_message_timed = dcp_recv_msg_timed,
	.shmem_setup = dcp_rtk_shmem_setup,
	.shmem_destroy = dcp_rtk_shmem_destroy,
};

void dcp_send_message(struct apple_dcp *dcp, u8 endpoint, u64 message)
{
	bool native_14_7 = dcp->fw_compat == DCP_FIRMWARE_V_14_7;
	int ret;

	might_sleep();

	if (READ_ONCE(dcp->quiescing) ||
	    (dcp_is_ext26(dcp) && READ_ONCE(dcp->ext26_blocked)))
		return;
	trace_dcp_send_msg(dcp, endpoint, message);
	/*
	 * The adopted T6030 14.7 and native26 (ext26) sessions share this
	 * mailbox with the panel link. A non-sleeping send fails while that
	 * FIFO is full, and the DisplayPort handshake then waits for a reply
	 * that was never sent. All callers are sleepable, so always use
	 * sleeping sends on 14.7/ext26 and keep atomic sends on other firmware.
	 */
	ret = apple_rtkit_send_message(dcp->rtk, endpoint, message, NULL,
				       !(native_14_7 || dcp_is_ext26(dcp)));
	if (ret && dcp_is_ext26(dcp)) {
		WRITE_ONCE(dcp->crashed, true);
		dev_err(dcp->dev, "native26 mailbox send failed ep=%#x: %d\n", endpoint, ret);
	}
	if (ret && native_14_7)
		dev_warn_ratelimited(dcp->dev, "DCP send ep %02x failed: %d\n",
				     endpoint, ret);
}

int dcp_crtc_atomic_check(struct drm_crtc *crtc, struct drm_atomic_commit *commit)
{
	struct platform_device *pdev = to_apple_crtc(crtc)->dcp;
	struct apple_dcp *dcp = platform_get_drvdata(pdev);
	struct drm_crtc_state *crtc_state;
	bool needs_modeset;

	if (dcp_crtc_check_hdr(dcp, crtc, commit))
		return -EINVAL;

	if (iomfb_is_m4(dcp)) {
		struct drm_display_mode mode;
		int ret = iomfb_m4_error(dcp);

		if (READ_ONCE(dcp->quiescing))
			return -ENODEV;
		if (ret)
			return ret;
		crtc_state = drm_atomic_get_new_crtc_state(commit, crtc);
		if (!crtc_state)
			return 0;
		if (crtc_state->vrr_enabled || crtc_state->ctm ||
		    crtc_state->degamma_lut || crtc_state->gamma_lut)
			return -EINVAL;
		if (!crtc_state->enable)
			return 0;
		if (!(crtc_state->plane_mask & drm_plane_mask(crtc->primary)))
			return -EINVAL;
		ret = iomfb_m4_get_mode(dcp, &mode);
		return ret ? ret : drm_mode_equal(&crtc_state->mode, &mode) ? 0 : -EINVAL;
	}
	if (dcp->fw_compat == DCP_FIRMWARE_V_26_6)
		return iomfb_v26_6_atomic_check(dcp, crtc, commit);
	if (dcp->fw_compat == DCP_FIRMWARE_V_14_7)
		return iomfb_v14_7_atomic_check(dcp, crtc, commit);

	crtc_state = drm_atomic_get_new_crtc_state(commit, crtc);

	/*
	 * A crashed DCP can't be lit, but a commit that leaves its CRTC off has to pass:
	 * the system suspend's disable-all includes every CRTC, and a stopped external DCP
	 * would refuse every sleep after the first.
	 */
	if (dcp->crashed)
		return crtc_state && crtc_state->enable ? -EINVAL : 0;

	/* External H17P does not program adaptive sync. */
	if (dcp->hw.iomfb_method_profile ==
	    DCP_IOMFB_METHODS_H17P_EXTERNAL &&
	    crtc_state->vrr_enabled)
		return -EINVAL;

	/*
	 * On desktop 26.6 firmware the panel takes VRR_ENABLED with the next
	 * frame, without a mode set (see dcp_vrr_update()), once a mode set
	 * has armed adaptive sync.  An adopted boot mode starts fixed
	 * (!dcp->vrr_enabled), so enabling VRR_ENABLED the first time still
	 * needs one mode set; other template pipes change adaptive sync inside
	 * iomfb_modeset() via a full mode set, except firmware 27 panels which
	 * do not re-modeset on VRR.
	 */
	if (READ_ONCE(dcp->iomfb_template_pq) &&
	    !(dcp->fw_compat == DCP_FIRMWARE_V_27_0 &&
	      (dcp->main_display || dcp_has_panel(dcp))) &&
	    crtc_state->enable &&
	    !(dcp_vrr_live(dcp) &&
	      (READ_ONCE(dcp->vrr_enabled) || !crtc_state->vrr_enabled ||
	       (dcp->desktop && READ_ONCE(dcp->desktop->vrr_failed))))) {
		struct drm_crtc_state *old =
			drm_atomic_get_old_crtc_state(commit, crtc);

		if (old && old->vrr_enabled != crtc_state->vrr_enabled)
			crtc_state->mode_changed = true;
	}

	if (dcp->fw_compat == DCP_FIRMWARE_V_27_0) {
		int ret = dcp_peer_check_v27(dcp, commit, crtc_state);

		if (ret)
			return ret;
	}

	/* DRM core only caps the blob size; the gamma update copies a full table. */
	if (crtc_state->color_mgmt_changed && crtc_state->gamma_lut &&
	    drm_color_lut_size(crtc_state->gamma_lut) != dcp_gamma_lut_size(pdev))
		return -EINVAL;

	/*
	 * A Type-C display routed to another pipeline: its route follows
	 * this CRTC if it can (see dcp_typec_follow_check()), and the mode is
	 * one of the display's, which only the pipeline driving it knows.
	 */
	if (crtc_state->enable && drm_atomic_crtc_needs_modeset(crtc_state) &&
	    dcp_typec_follows_crtc(dcp)) {
		int ret = dcp_typec_follow_check(dcp, crtc, commit,
					      &crtc_state->mode);

		if (ret)
			return ret;
	}

	needs_modeset = drm_atomic_crtc_needs_modeset(crtc_state) ||
			!READ_ONCE(dcp->mode_state.valid);
	if (!needs_modeset && (!dcp->connector || !dcp->connector->connected)) {
		/*
		 * Resume restores the mode before the firmware reports the
		 * display back, so a plane-only commit lands here while the
		 * connector is still marked disconnected.  Rejecting it makes
		 * the compositor fail every flip and give up on the output;
		 * dcp_flush() defers the commit until the link returns.
		 */
		dev_dbg(dcp->dev,
			"crtc_atomic_check: deferring commit, link still down\n");
	}

	return 0;
}

int dcp_get_connector_type(struct platform_device *pdev)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);

	return dcp->fixed_connector_type;
}

#define DPTX_CONNECT_TIMEOUT msecs_to_jiffies(2000)
#define DPTX_TUNNEL_CONNECT_TIMEOUT msecs_to_jiffies(8000)
#define DPTX_RECONNECT_DELAY msecs_to_jiffies(1000)
#define DPTX_RECONNECT_RETRIES 5
/* How long a T8132 dcpext's connect waits for late teardown answers. */
#define DCP_T8132_ORPHAN_WAIT msecs_to_jiffies(15000)

/*
 * The connection a DPTX connect or queued reconnect belongs to: the Type-C
 * attachment generation and, for a Thunderbolt tunnel, the cookie of the
 * binding DCP admitted (zero for direct DP-alt and HDMI).
 */
static struct dcp_fabric_session dcp_session_locked(struct apple_dcp *dcp)
{
	struct dcp_fabric_session session = { .generation = dcp->typec_generation };

	lockdep_assert_held(&dcp->hpd_mutex);
	scoped_guard(mutex, &dcp->tb_lock)
		session.cookie = dcp->tb_generation;
	return session;
}

/* This tree has no tb_retiring: a route follow is the retiring handoff. */
static bool dcp_session_valid_locked(struct apple_dcp *dcp,
				     struct dcp_fabric_session session, bool cable)
{
	return dcp_fabric_session_valid(session, dcp_session_locked(dcp),
					!cable || dcp->typec_cable_connected,
					READ_ONCE(dcp->typec_follow_retiring));
}

/*
 * Recovery must not wake a deliberately parked or disabled output. Without
 * a @session (H17P) nothing is checked.
 */
static bool dcp_connect_session_valid_locked(struct apple_dcp *dcp,
					    const struct dcp_fabric_session *session,
					    bool cable, bool recovery)
{
	lockdep_assert_held(&dcp->hpd_mutex);
	if (!session)
		return true;
	return (!recovery || (dcp->typec_work_enabled &&
			     !READ_ONCE(dcp->typec_crtc_off) &&
			     !READ_ONCE(dcp->crashed))) &&
	       dcp_session_valid_locked(dcp, *session, cable);
}

static bool dcp_connect_session_valid(struct apple_dcp *dcp,
				      const struct dcp_fabric_session *session,
				      bool cable, bool recovery)
{
	if (!session)
		return true;
	guard(mutex)(&dcp->hpd_mutex);
	return dcp_connect_session_valid_locked(dcp, session, cable, recovery);
}

/* H17P (J700, T8140, T8142) connects and reconnects as before, without one. */
static bool dcp_typec_sessionless(struct apple_dcp *dcp)
{
	return dcp->fw_compat == DCP_FIRMWARE_H17P || dcp_is_retained_external(dcp);
}

/* Capture the session at enqueue, not when a stale worker eventually runs. */
static void dcp_queue_typec_reconnect_locked(struct apple_dcp *dcp,
					     unsigned long delay)
{
	lockdep_assert_held(&dcp->hpd_mutex);
	/* H17P keeps its cable-checked reconnect. */
	if (!dcp_typec_sessionless(dcp)) {
		if (!dcp->typec_cable_connected)
			return;
		dcp->typec_reconnect_session = dcp_session_locked(dcp);
	}
	mod_delayed_work(system_freezable_wq, &dcp->typec_reconnect_wq, delay);
}

void dcp_queue_typec_reconnect(struct apple_dcp *dcp, unsigned long delay)
{
	guard(mutex)(&dcp->hpd_mutex);
	dcp_queue_typec_reconnect_locked(dcp, delay);
}

/*
 * Before a T8132 dcpext connects, wait for the late answers of an
 * earlier teardown's timed-out calls, in short slices so that a cable that
 * goes meanwhile ends the wait: its release drains this connect under the
 * fabric lock. Answers still missing after DCP_T8132_ORPHAN_WAIT are given up.
 */
static int dcp_t8132_wait_teardown_answers(struct apple_dcp *dcp, u32 port,
					   const struct dcp_fabric_session *session,
					   bool cable, bool recovery)
{
	unsigned long deadline = jiffies + DCP_T8132_ORPHAN_WAIT;

	dev_dbg(dcp->dev, "DPTX port %u connect waits for late teardown answers\n", port);
	while (!afk_compact_orphans_wait(dcp->dptxep, msecs_to_jiffies(50))) {
		/* A revoked session's release drains this work under the fabric lock. */
		if (!READ_ONCE(dcp->typec_cable_connected) ||
		    !dcp_connect_session_valid(dcp, session, cable, recovery)) {
			dev_dbg(dcp->dev, "DPTX port %u connect abandoned: the tunnel went\n",
				port);
			return -ESTALE;
		}
		if (time_after_eq(jiffies, deadline)) {
			afk_compact_orphans_drop(dcp->dptxep);
			return 0;
		}
	}
	return 0;
}

/*
 * Has the Thunderbolt DP tunnel feeding DPTX port @port been taken down?
 * Port 0 carries the tunnel this pipeline was handed; port 1 carries only
 * the second tile of a tiled split, fed by its own tunnel. The tunnel's
 * provider knows at once, while the detach that follows waits for the
 * connect in progress on this pipeline.
 */
static bool dcp_tb_tunnel_withdrawn(struct apple_dcp *dcp, u32 port)
{
	typeof(apple_dp_tunnel_binding_live) *live;
	bool gone = false;
	void *binding;

	guard(mutex)(&dcp->tb_lock);
	binding = port ? dcp->split.binding : dcp->tb_dpin_ctx;
	if (!binding)
		return false;
	live = symbol_get(apple_dp_tunnel_binding_live);
	if (live) {
		gone = !live(binding);
		symbol_put(apple_dp_tunnel_binding_live);
	}
	return gone;
}

/*
 * Only T6050 is known to need the tunnel watched: a Thunderbolt 5 dock
 * there withdraws a fresh tunnel right after DCP starts on it. Elsewhere
 * the wait stays as it was until the watch is tested there.
 */
static bool dcp_watches_tunnel_withdrawal(void)
{
	return of_machine_is_compatible("apple,t6050");
}

#define DCP_LINKCFG_POLL_MS	50

/*
 * Wait up to @timeout for DCP's link configuration of @port, returning what
 * wait_for_completion_timeout() would. With @watch_tunnel, a Thunderbolt
 * tunnel taken down meanwhile ends the wait at once and sets *@withdrawn:
 * no link comes on it, and DCP keeps retrying it until released. A release
 * sent late, after the full timeout, is more likely to go unanswered and
 * leave the pipeline held, so release it as soon as the tunnel goes.
 */
static unsigned long dcp_dptx_wait_linkcfg(struct apple_dcp *dcp, u32 port,
					   unsigned long timeout, bool watch_tunnel,
					   bool *withdrawn)
{
	unsigned long deadline = jiffies + timeout;
	long left;

	*withdrawn = false;
	if (!watch_tunnel)
		return wait_for_completion_timeout(&dcp->dptxport[port].linkcfg_completion,
						   timeout);
	for (;;) {
		left = (long)(deadline - jiffies);
		if (left <= 0)
			return 0;
		if (wait_for_completion_timeout(&dcp->dptxport[port].linkcfg_completion,
						min_t(unsigned long, left,
						      msecs_to_jiffies(DCP_LINKCFG_POLL_MS))))
			return max_t(long, (long)(deadline - jiffies), 1);
		if (dcp_tb_tunnel_withdrawn(dcp, port)) {
			*withdrawn = true;
			return 0;
		}
	}
}

/*
 * A fixed HDMI port can come up from the boot loader with a default surface
 * already active, in which case the firmware does not start fresh link
 * training while AP HPD is withheld. Assert AP HPD from the converter's real
 * HPD GPIO before waiting for link configuration, except on paths where HPD
 * has another owner (such as 13.5 DP2HDMI, where the converter holds HPD on
 * its own and linkcfg timeout is non-fatal, or an adopted session whose
 * post-wait path drives HPD).
 */
static int dcp_assert_hpd_before_link_wait(struct apple_dcp *dcp, u32 port,
					   bool late_hpd, bool skip_fixed_hdmi)
{
	bool typec = dcp_is_typec_output(dcp);
	bool fixed_hdmi = !typec && !skip_fixed_hdmi &&
			  dcp->fixed_connector_type == DRM_MODE_CONNECTOR_HDMIA &&
			  dcp->hdmi_hpd;
	int level;

	if (late_hpd || (!typec && !fixed_hdmi))
		return 0;
	if (fixed_hdmi) {
		level = gpiod_get_value_cansleep(dcp->hdmi_hpd);
		if (level <= 0)
			return level < 0 ? level : -ENOLINK;
	}
	if (dcp_uses_t6020_tunnel_flow(dcp))
		return dptxport_set_hpd_timeout(dcp->dptxport[port].service,
						true, 8000);
	return dptxport_set_hpd(dcp->dptxport[port].service, true);
}

/*
 * Connect DPTX port @port. On failure, @retryable (if given) tells whether
 * the attempt left nothing outstanding in the firmware, so that a later
 * connection may simply try again: the service was not published yet, or a
 * link that never came up was withdrawn and the firmware acknowledged that.
 * With a @session, every step checks that it is still the live one, and a
 * revoked session returns -ESTALE without touching the new one's state.
 */
static int dcp_dptx_connect_raw(struct apple_dcp *dcp, u32 port, bool *retryable,
				const struct dcp_fabric_session *session, bool cable,
				bool recovery)
{
	/* T8122 dcpext: HPD only after the link wait, see dcp_ext_dptx_607() */
	bool late_hpd = dcp_ext_dptx_607(dcp);
	bool t8132 = dcp_is_t8132_ext(dcp);
	/*
	 * A DP2HDMI output asserts its own HPD, in dcp_enable_dp2hdmi_hpd().
	 * The 13.5 firmware line is then never asked to detect the sink and
	 * never sends the link configuration the wait below looks for, and a
	 * session a boot stage handed over has a link it already trained.
	 * Treat the timeout as non-fatal there, as the compact and late-HPD
	 * cases do, instead of withdrawing the display.
	 */
	bool dp2hdmi = dcp->hdmi_hpd && !dcp_is_typec_output(dcp) &&
		       (dcp->fw_compat == DCP_FIRMWARE_V_13_5 || dcp->rtkit_adopted);
	bool compact, withdrawn;
	unsigned long timeout;
	u64 generation;
	u8 dfp_port;
	int ret = 0, err;

	if (retryable)
		*retryable = false;
	if (!dcp->phy) {
		dev_warn(dcp->dev, "dcp_dptx_connect: missing phy\n");
		return -ENODEV;
	}
	/* A native external processor starts here; its start retries this. */
	if (dcp->external_native && !iomfb_v14_7_external_ready(dcp))
		return -EAGAIN;
	/*
	 * A T8132 dcpext connects only once the firmware has answered
	 * the calls of an earlier teardown that timed out, so that none of its
	 * late callbacks lands in this connection.
	 */
	if (t8132 && dcp->dptxep) {
		if (afk_compact_orphans_pending(dcp->dptxep)) {
			ret = dcp_t8132_wait_teardown_answers(dcp, port, session, cable,
							      recovery);
			if (ret)
				return ret;
		}
		/* Nothing of an earlier teardown is outstanding any more. */
		WRITE_ONCE(dcp->t8132_release_late, false);
	}
	/* @port selects the upstream RemotePort service/core. dptx_dfp_port
	 * is the downstream address: dpphy=0, dpin0=1, dpin1=2.
	 */
	dev_dbg(dcp->dev,
		"%s(port=%d) die=%u atc=%u dfp_port=%u tunnel=%d typec=%d route=%s conn_type=%d connected=%d\n",
		__func__, port, dcp->dptx_die, dcp->dptx_phy, dcp->dptx_dfp_port,
		dcp->dptx_tunnel, dcp_is_typec_output(dcp),
		dcp->active_typec_route ? "borrowed" : "fixed",
		dcp->connector_type, dcp->dptxport[port].connected);

	mutex_lock(&dcp->hpd_mutex);
	compact = dptx_service_available(&dcp->dptxport[port]) &&
		  READ_ONCE(dcp->dptxport[port].service->ep->compact);
	if (!dcp_connect_session_valid_locked(dcp, session, cable, recovery)) {
		ret = -ESTALE;
		goto out_unlock;
	}
	generation = dcp->typec_generation;
	if (dcp->external && dcpext_scanout_terminal(dcp)) {
		mutex_unlock(&dcp->hpd_mutex);
		return -ESHUTDOWN;
	}
	if (!dptx_service_available(&dcp->dptxport[port])) {
		dev_warn(dcp->dev, "dcp_dptx_connect: dptx service for port %d not enabled\n", port);
		ret = -ENODEV;
		/* No firmware request has been made; the first publication can retry. */
		if (retryable && !READ_ONCE(dcp->dptxport[port].closed)) {
			*retryable = true;
			ret = -EAGAIN;
		}
		goto out_unlock;
	}

	if (dcp->dptxport[port].connected)
		goto out_unlock;
	if (dcp->external)
		smp_store_release(&dcp->external_link_ready, false);

	reinit_completion(&dcp->dptxport[port].linkcfg_completion);
	WRITE_ONCE(dcp->dptxport[port].tile_hint, false);
	dcp->dptxport[port].atcphy = dcp->phy;
	/* A desktop 26.x route powers its PHY when the display connects. */
	ret = dcp_typec_phy_on(dcp);
	if (ret)
		goto out_unlock;
	/* a tiled display's second half comes in on the port's dpin1 */
	dfp_port = port && READ_ONCE(dcp->split.active) ? 2 : dcp->dptx_dfp_port;
	if (dcp_is_ext26(dcp)) {
		ret = dcp_direct_crossbar_link(dcp, false);
		if (ret)
			goto out_unlock;
	}
	/* Compact DPTX (desktop 26.x) has no connection validation call. */
	if (!dcp_ext_dptx_607(dcp) && !compact) {
		ret = dptxport_validate_connection(dcp->dptxport[port].service,
						   dfp_port,
						   dcp->dptx_phy, dcp->dptx_die);
		if (ret) {
			dev_err(dcp->dev,
				"dcp_dptx_connect: failed to validate DPTX target %u:%u: %d\n",
				dcp->dptx_die, dcp->dptx_phy, ret);
			goto out_unlock;
		}
	}

	if (!dcp_connect_session_valid_locked(dcp, session, cable, recovery)) {
		ret = -ESTALE;
		goto out_unlock;
	}
	ret = dptxport_connect(dcp->dptxport[port].service,
			       dfp_port,
			       dcp->dptx_phy, dcp->dptx_die,
			       dcp_is_typec_output(dcp) && !dcp_ext_dptx_607(dcp));
	if (ret) {
		dev_err(dcp->dev,
			"dcp_dptx_connect: failed to connect DPTX target %u:%u: %d\n",
			dcp->dptx_die, dcp->dptx_phy, ret);
		goto out_unlock;
	}

	if (!dcp_connect_session_valid_locked(dcp, session, cable, recovery)) {
		ret = -ESTALE;
		goto out_unlock;
	}
	ret = dptxport_request_display(dcp->dptxport[port].service);
	if (ret) {
		dev_err(dcp->dev,
			"dcp_dptx_connect: failed to request display: %d\n",
			ret);
		goto out_release;
	}
	if (!dcp_connect_session_valid_locked(dcp, session, cable, recovery)) {
		ret = -ESTALE;
		goto out_release;
	}
	dcp->dptxport[port].connected = true;
	ret = dcp_assert_hpd_before_link_wait(dcp, port, late_hpd, dp2hdmi);
	if (ret) {
		if (ret == -ENOLINK)
			dev_dbg(dcp->dev,
				"dcp_dptx_connect: HDMI HPD dropped before assert\n");
		else
			dev_err(dcp->dev,
				"dcp_dptx_connect: failed to assert AP HPD: %d\n",
				ret);
		dcp->dptxport[port].connected = false;
		goto out_release;
	}

	mutex_unlock(&dcp->hpd_mutex);
	/*
	 * The display interface of a native external processor opens once a
	 * display is attached; the firmware then describes that display.
	 */
	if (dcp->external_native) {
		ret = iomfb_v14_7_external_open(dcp);
		if (ret)
			goto out_withdraw;
	}
	timeout = dcp_uses_t6020_tunnel_flow(dcp) ?
		  DPTX_TUNNEL_CONNECT_TIMEOUT : DPTX_CONNECT_TIMEOUT;
	ret = dcp_dptx_wait_linkcfg(dcp, port, timeout,
				    !compact && !late_hpd &&
				    dcp_watches_tunnel_withdrawal(),
				    &withdrawn);
	/* A revoked wait must not disconnect or publish readiness for a new session. */
	if (!dcp_connect_session_valid(dcp, session, cable, recovery))
		return -ESTALE;
	if (!ret && withdrawn) {
		dev_info(dcp->dev,
			 "dcp_dptx_connect: port %u: the DP tunnel went before link configuration\n",
			 port);
		ret = -ENOLINK;
		goto out_withdraw;
	} else if (!ret && compact) {
		/* Without a sink the link is configured once one arrives. */
		dev_dbg(dcp->dev,
			"dcp_dptx_connect: no link configuration on port %u yet\n", port);
		ret = 0;
	} else if (!ret && dp2hdmi) {
		/*
		 * The converter holds HPD itself; dptxport_set_hpd() below raises
		 * the firmware's HPD only on an adopted session, whose release at
		 * start dropped it.
		 */
		dev_dbg(dcp->dev,
			"dcp_dptx_connect: no link configuration on port %u, HPD is the converter's\n",
			port);
	} else if (!ret && late_hpd) {
		/* Without HPD this firmware does not train: assert it now. */
		dev_dbg(dcp->dev,
			"dcp_dptx_connect: no link configuration on port %u yet, asserting HPD\n",
			port);
	} else if (!ret) {
		dev_err(dcp->dev,
			"dcp_dptx_connect: timed out waiting for port %u link configuration\n",
			port);
		ret = -ETIMEDOUT;
		goto out_withdraw;
	} else {
		dev_dbg(dcp->dev, "dcp_dptx_connect: waited %d ms for link\n",
			jiffies_to_msecs(timeout - ret));
	}

	usleep_range(5, 10);

	if (dcp->connector_type == DRM_MODE_CONNECTOR_DisplayPort || late_hpd ||
	    (dp2hdmi && dcp->rtkit_adopted)) {
		ret = dptxport_set_hpd(dcp->dptxport[port].service, true);
		if (ret && late_hpd)
			dev_err(dcp->dev,
				"dcp_dptx_connect: failed to assert HPD after the link wait: %d\n",
				ret);
		/* T6030 external: out_withdraw drops the request as out_disconnect did. */
		if (ret && (dcp->external || late_hpd))
			goto out_withdraw;
	}
	if (!dcp_connect_session_valid(dcp, session, cable, recovery))
		return -ESTALE;
	if (dcp->external) {
		/*
		 * The port must still have its display: a Type-C cable, or HPD
		 * on the fixed HDMI output, which has no cable flag.
		 */
		mutex_lock(&dcp->hpd_mutex);
		if (!dcp->dptxport[port].connected ||
		    !(READ_ONCE(dcp->typec_cable_connected) || dcp_hdmi_port_attached(dcp)) ||
		    READ_ONCE(dcp->crashed) || dcpext_scanout_terminal(dcp)) {
			mutex_unlock(&dcp->hpd_mutex);
			return -ENOLINK;
		}
		smp_store_release(&dcp->external_link_ready, true);
		dcpext_scanout_link_restored(dcp);
		mutex_unlock(&dcp->hpd_mutex);
	}

	if (dcp->avep)
		av_service_connect(dcp);

	/* Do not timestamp a new attachment after an older link wait. */
	if (!port && dcp_is_typec_output(dcp) && !dcp_is_usb4_output(dcp) &&
	    dcp->fw_compat != DCP_FIRMWARE_H17P && !dcp->external_native &&
	    !dcp_is_retained_external(dcp)) {
		guard(mutex)(&dcp->hpd_mutex);
		if (dcp->typec_generation == generation && dcp->typec_cable_connected) {
			scoped_guard(spinlock_irqsave, &dcp->relink_lock)
				dcp_relink_link_up(&dcp->relink, generation, jiffies);
		}
	}

	return 0;

out_withdraw:
	mutex_lock(&dcp->hpd_mutex);
	/*
	 * A T8132 dcpext's release lowers only the HPD of a connected port, so
	 * a withdrawn one lowers its HPD here.
	 */
	if (t8132 && dcp_is_typec_output(dcp) &&
	    dptx_service_available(&dcp->dptxport[port])) {
		err = dptxport_set_hpd(dcp->dptxport[port].service, false);
		if (err)
			dev_warn(dcp->dev, "DPTX port %u withdrawn: set_hpd(0) failed: %d\n",
				 port, err);
	}
	if (!dcp_is_retained_external(dcp)) {
		dcp->dptxport[port].connected = false;
		goto out_release;
	}
	/*
	 * No link configuration arrived, typically because the sink went away
	 * while the firmware trained it.  Withdraw the request the way a
	 * disconnect does, HPD first.  Only once the firmware has acknowledged
	 * both is nothing of this attempt outstanding; until then the port
	 * stays held.
	 */
	err = -ENODEV;
	if (dptx_service_available(&dcp->dptxport[port])) {
		err = dcp_is_typec_output(dcp) ?
		      dptxport_set_hpd(dcp->dptxport[port].service, false) : 0;
		if (!err)
			err = dptxport_release_display(dcp->dptxport[port].service);
	}
	if (err) {
		dev_err(dcp->dev,
			"dcp_dptx_connect: port %u not withdrawn, still held: %d\n",
			port, err);
		goto out_unlock;
	}
	dev_info(dcp->dev, "dcp_dptx_connect: port %u withdrawn, the next connection retries\n",
		 port);
	dcp->dptxport[port].connected = false;
	if (retryable)
		*retryable = true;
	goto out_unlock;

out_release:
	dptxport_release_display(dcp->dptxport[port].service);

out_unlock:
	mutex_unlock(&dcp->hpd_mutex);
	return ret;
}

static void dcp_external_report_disconnected(struct apple_dcp *dcp)
{
	unsigned int action;

	guard(mutex)(&dcp->iomfb.lock);
	/* A paused callback from the old sink must not be replayed on wake. */
	dcp->external_hotplug_pending = false;
	action = dcp_mode_hotplug(&dcp->mode_state, false,
				  dcp->connector ? &dcp->connector->connected : NULL);
	if (dcp->connector) {
		WRITE_ONCE(dcp->connector->edid_invalidation_pending, true);
		action |= DCP_HOTPLUG_NOTIFY;
	}
	/* The existing worker delivers DRM notifications outside our locks. */
	dcp_handle_hotplug_actions(dcp, action);
}

static void dcp_external_publish_generation(struct apple_dcp *dcp)
{
	lockdep_assert_held(&dcp->external_lock);
	guard(mutex)(&dcp->iomfb.lock);
	dcp->external_rx_generation = dcp->external_generation;
}

/* external_lock is never taken by the serialized IOMFB receive callbacks. */
static int dcp_external_link_locked(struct apple_dcp *dcp)
{
	bool retryable;
	int ret;

	lockdep_assert_held(&dcp->external_lock);
	if (!dcp->external_prepared ||
	    (dcp_is_ext26(dcp) && (!READ_ONCE(dcp->ext26_services_open) ||
				 !dptx_native_controllers_ready(dcp))))
		return -EAGAIN;
	if (dcp->external_error)
		return dcp->external_error;
	if (!dcp->external_cable)
		return -ENODEV;
	ret = dcp_dptx_connect_raw(dcp, 0, &retryable, NULL, false, false);
	if (ret && !retryable)
		dcp->external_error = ret;
	return ret;
}

static int dcp_external_start_locked(struct apple_dcp *dcp)
{
	int ret;

	lockdep_assert_held(&dcp->external_lock);
	/*
	 * Once its DPTX link was withdrawn, the external DCP announces its AV
	 * interfaces again under fresh interface numbers when the link comes
	 * back, without closing the old ones. A new generation lets each
	 * replace the one it supersedes (afk_compact_slot()) instead of piling
	 * up until the endpoint has no slot left for the audio interface.
	 */
	if (!dcp->external_running)
		WRITE_ONCE(dcp->afk_power_gen, dcp->afk_power_gen + 1);
	ret = dcp_external_link_locked(dcp);
	if (ret)
		return ret;
	/* Gentle DPMS kept the link running but paused presentation. */
	if (dcp_is_ext26(dcp)) {
		dcp->external_running = true;
		dcp->external_stopped = false;
		WRITE_ONCE(dcp->typec_crtc_off, false);
		iomfb_pause_presentation(dcp, false);
		return 0;
	}
	if (dcp->external_running)
		return 0;
	/* A deferred stop sent nothing: the pipe is still powered. */
	if (dcp->external_stop_deferred) {
		dcp->external_stop_deferred = false;
		dcp->external_stop_retries = 0;
		dcp->external_running = true;
		iomfb_pause_presentation(dcp, false);
		return 0;
	}
	iomfb_pause_presentation(dcp, true);
	/* Even a timed-out first activation can have changed firmware state. */
	dcp->external_power_attempted = true;
	ret = iomfb_external_power_h17p(dcp, true);
	if (ret) {
		dcp->external_error = ret;
		return ret;
	}
	dcp->external_running = true;
	dcp->external_stopped = false;
	WRITE_ONCE(dcp->pipe_enabled_h17p, true);
	WRITE_ONCE(dcp->typec_crtc_off, false);
	iomfb_pause_presentation(dcp, false);
	return 0;
}

/*
 * A T6030 external processor runs as a pipe of the main DRM device when the
 * display gate handed it its display DART: a piodma child on stream 4 of
 * that DART, and stream 0 among the display subsystem's iommus, so that
 * framebuffers are mapped for it as for the panel.
 */
/* Display subsystems an external processor on the T6030 handoff can join. */
static const struct of_device_id dcp_ext_display_ids[] = {
	{ .compatible = "apple,t6030-display-subsystem" },
	/* T6034: dcpext0/1 on the T6030 handoff protocol. */
	{ .compatible = "apple,t6034-display-subsystem" },
	{},
};

/*
 * The external processor images the 14.7 external path speaks to: the
 * T6030 image, and on T6034 the SoC's own image, which the panel's DCP
 * already runs natively on the same 14.7 layouts.
 */
bool dcp_ext_firmware_admitted(const struct device_node *np)
{
	const char *uuid;

	if (of_property_read_string(np, "apple,firmware-uuid", &uuid))
		return false;
	if (!strcmp(uuid, "DDF38191-93B3-324A-BC8F-643006F5AC82"))
		return true;
	return of_machine_is_compatible("apple,t6034") &&
	       !strcmp(uuid, "F493F03E-CC40-3D89-9A08-5F259BA2B246");
}

static bool dcp_ext_domain_is(struct device_node *ps, const char *part)
{
	const char *label;
	size_t len, plen = strlen(part);

	if (!ps || of_property_read_string(ps, "label", &label) ||
	    !strstarts(label, "dispext"))
		return false;
	len = strlen(label);
	return len > plen && !strcmp(label + len - plen, part);
}

/*
 * The CPU power domain of an external processor's pipe, dispext<N>_cpu,
 * with a reference. T6030 names it first in the processor's power-domains;
 * on T6031/T6034 the processor holds dispext<N>_fe, the child of
 * dispext<N>_cpu there, as disp_fe is of disp_cpu.
 */
struct device_node *dcp_ext_cpu_domain(const struct device_node *np)
{
	struct device_node *ps, *parent;

	ps = of_parse_phandle(np, "power-domains", 0);
	if (dcp_ext_domain_is(ps, "_fe")) {
		parent = of_parse_phandle(ps, "power-domains", 0);
		of_node_put(ps);
		ps = parent;
	}
	if (!dcp_ext_domain_is(ps, "_cpu")) {
		of_node_put(ps);
		return NULL;
	}
	return ps;
}

bool dcp_t6030_ext_native(const struct device_node *np)
{
	struct of_phandle_args dart, args;
	struct device_node *piodma, *display;
	bool native = false;
	u32 marker;
	int i, n;

	if (!of_device_is_compatible(np, "apple,t6030-dcpext"))
		return false;
	piodma = of_get_child_by_name(np, "piodma");
	if (!piodma || !of_device_is_available(piodma) ||
	    of_property_read_u32(piodma, "apple,t6030-dispext-handoff", &marker) ||
	    marker != 1 ||
	    of_parse_phandle_with_args(piodma, "iommus", "#iommu-cells", 0, &dart)) {
		of_node_put(piodma);
		return false;
	}
	of_node_put(piodma);
	if (dart.args_count != 1 || dart.args[0] != 4 || !of_device_is_available(dart.np))
		goto out;
	display = of_find_matching_node(NULL, dcp_ext_display_ids);
	n = display && of_device_is_available(display) ?
		of_count_phandle_with_args(display, "iommus", "#iommu-cells") : 0;
	for (i = 0; i < n && !native; i++) {
		if (of_parse_phandle_with_args(display, "iommus", "#iommu-cells", i, &args))
			break;
		native = args.np == dart.np && args.args_count == 1 && !args.args[0];
		of_node_put(args.np);
	}
	of_node_put(display);
out:
	of_node_put(dart.np);
	return native;
}

/*
 * A native external processor is running, or has announced a DPTX port:
 * connect the display that is already waiting for it.
 */
void dcp_external_ready(struct apple_dcp *dcp)
{
	if (READ_ONCE(dcp->typec_cable_connected)) {
		guard(mutex)(&dcp->hpd_mutex);
		dcp->typec_reconnect_tries = 0;
		dcp_queue_typec_reconnect_locked(dcp, 0);
	} else if (dcp->hdmi_hpd && dcp->active &&
		   gpiod_get_value_cansleep(dcp->hdmi_hpd)) {
		int ret = dcp_dptx_connect(dcp, 0);

		if (ret && ret != -EAGAIN && ret != -ESTALE && ret != -ESHUTDOWN)
			dcp_external_retry(dcp, "HDMI display link not set up", ret, 1000);
	}
}

#define DCP_EXTERNAL_RETRIES	3

static int dcp_dptx_release_locked(struct apple_dcp *dcp, u32 port);

/*
 * Bounded recovery for a native external pipe: re-apply the display mode,
 * or redo the display link, up to DCP_EXTERNAL_RETRIES times per attached
 * display, @base_ms, then twice and four times as long apart. A stopped
 * firmware session cannot be recovered, and is not retried.
 */
void dcp_external_retry(struct apple_dcp *dcp, const char *why, int error,
			unsigned int base_ms)
{
	unsigned int n, delay;

	if (!dcp->external_native)
		return;
	if (iomfb_v14_7_external_failed(dcp)) {
		dev_err(dcp->dev, "%s (%d): the external display processor stopped; no retry until reboot\n",
			why, error);
		return;
	}
	if (delayed_work_pending(&dcp->external_retry_wq)) {
		dev_info(dcp->dev, "%s (%d): a retry is already queued\n", why, error);
		return;
	}
	n = atomic_inc_return(&dcp->external_retries);
	if (n > DCP_EXTERNAL_RETRIES) {
		atomic_set(&dcp->external_retries, DCP_EXTERNAL_RETRIES);
		dev_warn(dcp->dev, "%s (%d): no retry left after %u; replug the display\n",
			 why, error, DCP_EXTERNAL_RETRIES);
		return;
	}
	delay = base_ms << (n - 1);
	dev_info(dcp->dev, "%s (%d): retry %u of %u in %u ms\n", why, error, n,
		 DCP_EXTERNAL_RETRIES, delay);
	/* An attach or detach after this makes it stale; see the work. */
	WRITE_ONCE(dcp->external_retry_generation, READ_ONCE(dcp->typec_generation));
	mod_delayed_work(system_freezable_wq, &dcp->external_retry_wq, msecs_to_jiffies(delay));
}

/* The active CRTC's mode is the one the firmware runs and shows swaps in. */
static bool dcp_external_crtc_showing(struct apple_dcp *dcp)
{
	struct drm_crtc *crtc = dcp->crtc ? &dcp->crtc->base : NULL;
	bool showing = false;

	if (!crtc)
		return false;
	drm_modeset_lock(&crtc->mutex, NULL);
	if (crtc->state && crtc->state->active)
		showing = iomfb_v14_7_external_showing(dcp, &crtc->state->mode);
	drm_modeset_unlock(&crtc->mutex);
	return showing;
}

void dcp_external_retry_work(struct work_struct *work)
{
	struct apple_dcp *dcp = container_of(to_delayed_work(work), struct apple_dcp,
					     external_retry_wq);
	struct apple_connector *connector = READ_ONCE(dcp->connector);
	u64 generation = READ_ONCE(dcp->external_retry_generation);
	bool released;

	if (READ_ONCE(dcp->typec_generation) != generation) {
		dev_info(dcp->dev, "display retry: the display was attached or detached since; dropped\n");
		return;
	}
	/* Kept connected through a withdrawal, and not described again. */
	released = iomfb_v14_7_external_release(dcp);
	if (iomfb_v14_7_external_failed(dcp)) {
		dev_err(dcp->dev, "display retry: the external display processor stopped; no retry until reboot\n");
		return;
	}
	/* Described again: re-apply the mode if it is not set. */
	if (!released && connector && READ_ONCE(connector->connected)) {
		if (READ_ONCE(dcp->mode_state.valid)) {
			dev_info(dcp->dev, "display retry: the display is back and set\n");
			return;
		}
		if (dcp_external_crtc_showing(dcp)) {
			dev_info(dcp->dev, "display retry: the display is back in its mode and showing\n");
			dcp_mode_set_valid(&dcp->mode_state, true);
			return;
		}
		dev_info(dcp->dev, "display retry: setting the display mode again\n");
		dcp_mode_invalidate(&dcp->mode_state);
		dcp_queue_hotplug(connector);
		return;
	}
	/* An HDMI output connects through the fabric, as on its HPD. */
	if (!dcp_is_typec_output(dcp) && dcp->hdmi_hpd) {
		dcp_fabric_hdmi_retry(dcp);
		return;
	}
	if (!READ_ONCE(dcp->typec_cable_connected)) {
		dev_info(dcp->dev, "display retry: the port has no display any more\n");
		return;
	}
	/*
	 * The port holds a display that the firmware no longer describes:
	 * release the link if it is still up, and connect it again, which
	 * makes the firmware describe the display anew.
	 */
	scoped_guard(mutex, &dcp->hpd_mutex) {
		/* Not under a connect or release of another display. */
		if (dcp->typec_generation != generation || !dcp->typec_cable_connected) {
			dev_info(dcp->dev, "display retry: the display was attached or detached since; dropped\n");
			return;
		}
		dev_info(dcp->dev, "display retry: reconnecting the display link\n");
		if (dptx_service_available(&dcp->dptxport[0]) && dcp->dptxport[0].connected) {
			int ret = dptxport_set_hpd(dcp->dptxport[0].service, false);

			if (ret) {
				dev_warn(dcp->dev, "display retry: HPD deassert failed: %d\n", ret);
				return;
			}
			ret = dcp_dptx_release_locked(dcp, 0);
			if (ret)
				return;
		}
		dcp->typec_reconnect_tries = 0;
	}
	guard(mutex)(&dcp->hpd_mutex);
	dcp_queue_typec_reconnect_locked(dcp, 0);
}

/*
 * The sink of a native external pipe raised IRQ_HPD with HPD staying high,
 * as a DP branch device does when the display behind it changes. Pass the
 * request to the firmware, which services it as a DP source does. If it
 * cannot take the request, connect the display link anew, which makes the
 * firmware read the display again.
 */
void dcp_external_sink_irq(struct apple_dcp *dcp)
{
	struct platform_device *pdev = to_platform_device(dcp->dev);
	struct apple_epic_service *service = READ_ONCE(dcp->dptxport[0].service);
	int ret;

	/* With no link up, the next connect reads the display anyway. */
	if (!dcp->external_native || !service || !dptx_service_available(&dcp->dptxport[0]) ||
	    !READ_ONCE(dcp->dptxport[0].connected))
		return;
	ret = dptxport_sink_irq(service);
	if (!ret) {
		dev_info(dcp->dev, "display sink IRQ_HPD passed to the firmware\n");
		return;
	}
	dev_info(dcp->dev, "display sink IRQ_HPD not passed (%d): connecting the display anew\n",
		 ret);
	ret = dcp_dptx_disconnect_oob(pdev, 0);
	if (ret)
		return;
	dcp_dptx_connect_oob(pdev, 0);
}

/*
 * tiled_split: DPTX port 1 carries the second half of a tiled display on
 * this pipeline. Bring it back whenever port 0 (re)connects, as DCP pairs
 * the tiles only while both ports are connected.
 */
static int dcp_dptx_connect_tile(struct apple_dcp *dcp)
{
	bool split;
	int ret;

	scoped_guard(mutex, &dcp->tb_lock)
		split = dcp->split.active && dcp->split.ready &&
			dcp->split.generation;
	if (!split)
		return 0;
	ret = dcp_dptx_connect(dcp, 1);
	if (ret)
		dev_warn(dcp->dev, "tiled: DPTX port 1 reconnect failed: %d\n", ret);
	return ret;
}

/*
 * Desktop 26.x external processors (T6041 dcpext0 HDMI, dcpext1 USB-C).
 * The DPTX link is set up on HPD (HDMI) or when the Type-C display fabric
 * routes a port's DP alt mode to the processor (USB-C).
 */
static int dcp_desktop_dptx_connect(struct apple_dcp *dcp, u32 port)
{
	struct dptx_port *dptx = &dcp->dptxport[port];
	unsigned long left;
	int ret = 0;

	mutex_lock(&dcp->hpd_mutex);
	if (!dcp->phy) {
		dev_warn(dcp->dev, "dcp_dptx_connect: missing phy\n");
		ret = -ENODEV;
		goto out_unlock;
	}
	/* A fabric route powers its PHY here (a no-op for the other routes). */
	ret = dcp_typec_phy_on(dcp);
	if (ret)
		goto out_unlock;
	if (!dptx_service_available(dptx)) {
		dev_warn(dcp->dev, "dcp_dptx_connect: dptx service for port %u not enabled\n",
			 port);
		ret = -ENODEV;
		goto out_unlock;
	}
	if (dptx->connected)
		goto out_unlock;

	reinit_completion(&dptx->linkcfg_completion);
	dptx->atcphy = dcp->phy;
	ret = dptxport_connect(dptx->service, 0, dcp->dptx_phy, dcp->dptx_die, true);
	if (ret) {
		dev_warn(dcp->dev, "DPTX port %u: connect failed: %d\n", port, ret);
		goto out_unlock;
	}
	ret = dptxport_request_display(dptx->service);
	if (ret) {
		dev_warn(dcp->dev, "DPTX port %u: display request failed: %d\n",
			 port, ret);
		goto out_unlock;
	}
	dptx->connected = true;

	/*
	 * The firmware does not take HPD from the DP2HDMI converter on its
	 * own ("HPD not present, skipping mode export"): assert it right
	 * after the display request.
	 */
	if (READ_ONCE(dptx->service->ep->compact)) {
		ret = dptxport_set_hpd(dptx->service, true);
		if (ret)
			dev_warn(dcp->dev, "DPTX port %u: set_hpd(1): %d\n", port, ret);
		ret = 0;
	}
	mutex_unlock(&dcp->hpd_mutex);

	/* Without a sink the link is configured once one arrives. */
	left = wait_for_completion_timeout(&dptx->linkcfg_completion,
					   DPTX_CONNECT_TIMEOUT);
	if (!left)
		dev_dbg(dcp->dev, "DPTX port %u: no link configuration yet\n", port);

	usleep_range(5, 10);

	if (dcp->avep)
		av_service_connect(dcp);
	return 0;

out_unlock:
	mutex_unlock(&dcp->hpd_mutex);
	return ret;
}

static int dcp_desktop_dptx_disconnect_oob(struct apple_dcp *dcp, u32 port)
{
	int ret;

	disconnected_hpd_event(dcp->connector);
	if (dcp->avep)
		av_service_disconnect(dcp);
	scoped_guard(mutex, &dcp->hpd_mutex) {
		if (dptx_service_available(&dcp->dptxport[port]))
			dptxport_set_hpd(dcp->dptxport[port].service, false);
	}
	ret = dcp_dptx_disconnect(dcp, port);
	if (!dcp->main_display)
		dcp->desktop->ext_pipe_off = true;
	return ret;
}

/*
 * HDMI HPD of a desktop 26.x external processor.  A cold plug after boot
 * finds the port connected without a sink: the firmware never saw this HPD,
 * so pulse the AP-asserted HPD to make it export the modes now.  An unplug
 * is reported by nothing else: the DP-to-HDMI converter keeps its DP link
 * up without a sink and the firmware sees no change.
 */
/* The HDMI display gives its pipeline up: report it gone, release its link. */
void dcp_hdmi_yield_link(struct apple_dcp *dcp)
{
	int tries = 5, ret;

	disconnected_hpd_event(dcp->connector);
	/* A link the firmware keeps retrying is released between attempts. */
	while ((ret = dcp_dptx_disconnect(dcp, 0)) && --tries)
		msleep(600);
	if (ret)
		dev_warn(dcp->dev, "HDMI link not released: %d\n", ret);
}

irqreturn_t dcp_desktop_dp2hdmi_hpd(struct apple_dcp *dcp)
{
	struct dptx_port *dptx = &dcp->dptxport[0];
	bool connected;
	int ret;

	msleep(500);
	connected = gpiod_get_value_cansleep(dcp->hdmi_hpd);
	dev_dbg(dcp->dev, "DP2HDMI HPD irq, connected:%d after 500 ms\n", connected);
	if (!connected) {
		/*
		 * A yield outlasts HDMI blinks (a monitor reconfiguring its
		 * inputs drops HPD on all of them): it ends with the Type-C
		 * display, not with HPD here.
		 */
		if (!READ_ONCE(dcp->active_typec_route) && dcp->connector &&
		    READ_ONCE(dcp->connector->connected)) {
			dev_info(dcp->dev, "HDMI display unplugged\n");
			disconnected_hpd_event(dcp->connector);
			dcp_dptx_disconnect(dcp, 0);
			dcp_fabric_hdmi_unplugged(dcp);
		}
		return IRQ_HANDLED;
	}
	/*
	 * The pipeline drives a Type-C display, or is about to: the HDMI
	 * display waits for it, and gets it back once that one fits one pipe.
	 */
	if (READ_ONCE(dcp->active_typec_route) || READ_ONCE(dcp->hdmi_yielded)) {
		dev_info(dcp->dev, "HDMI display waits: its pipeline drives a Type-C display\n");
		dcp_fabric_hybrid_kick(dcp, 1000);
		return IRQ_HANDLED;
	}

	mutex_lock(&dcp->hpd_mutex);
	if (dptx_service_available(dptx) && dptx->connected &&
	    READ_ONCE(dptx->service->ep->compact)) {
		ret = dptxport_set_hpd(dptx->service, false);
		msleep(100);
		ret = dptxport_set_hpd(dptx->service, true) ?: ret;
		mutex_unlock(&dcp->hpd_mutex);
		dev_dbg(dcp->dev, "HDMI cold plug: HPD pulse on the connected port: %d\n",
			ret);
		return IRQ_HANDLED;
	}
	mutex_unlock(&dcp->hpd_mutex);

	dcp_dptx_connect(dcp, 0);
	return IRQ_HANDLED;
}

int dcp_dptx_connect(struct apple_dcp *dcp, u32 port)
{
	struct dcp_fabric_session session = {};
	int ret;

	/* The fixed HDMI output of a desktop 26.x processor has no Type-C session. */
	if (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP && !dcp_is_typec_output(dcp))
		return dcp_desktop_dptx_connect(dcp, port);

	if (!dcp_is_retained_external(dcp)) {
		if (dcp_typec_sessionless(dcp)) {
			ret = dcp_dptx_connect_raw(dcp, port, NULL, NULL, false, false);
		} else {
			scoped_guard(mutex, &dcp->hpd_mutex)
				session = dcp_session_locked(dcp);
			/* A tunnel's connection also needs its cable; DP-alt/HDMI do not. */
			ret = dcp_dptx_connect_raw(dcp, port, NULL, &session,
						   !!session.cookie, false);
		}
		if (!ret && !port)
			ret = dcp_dptx_connect_tile(dcp);
		return ret;
	}
	guard(mutex)(&dcp->external_lock);
	return dcp_external_link_locked(dcp);
}

#define DCP_EXTERNAL_STOP_RETRIES	3

/* The generation token belongs to the CRTC that was actually enabled. */
static int dcp_external_stop_locked(struct apple_dcp *dcp, u64 generation)
{
	const char *step;
	int ret;

	lockdep_assert_held(&dcp->external_lock);
	if (generation != dcp->external_generation)
		return 0;
	if (dcp->external_error)
		return dcp->external_error;
	if (dcp->external_stopped && !READ_ONCE(dcp->dptxport[0].connected))
		return 0;
	/*
	 * The sink's audio first, as around a 14.7 external mode set: a link
	 * the audio client still holds when the pipe powers off and the DPTX
	 * link is withdrawn left the next activation timing out (-ETIMEDOUT)
	 * and the display dark. It comes back with the link
	 * (dcp_dptx_connect_raw()), before the pipe is powered on again.
	 */
	if (dcp->avep)
		av_service_disconnect(dcp);
	iomfb_pause_presentation(dcp, true);
	if (dcp_is_ext26(dcp)) {
		WRITE_ONCE(dcp->ext26_stopping, true);
		dpavservep_detach(dcp);
	}
	dcp->external_running = false;
	/* Route setup can call this before IOMFB or its shared memory exists. */
	if (dcp->external_stopped || !dcp->external_power_attempted)
		goto release_link;
	step = "settling the queue";
	ret = iomfb_queue_settle(dcp, msecs_to_jiffies(500));
	if (ret == -ETIMEDOUT) {
		/*
		 * Nothing was sent, so no late reply can race a retry.  The
		 * session stays owned, but not latched: a SAFE transition, the
		 * retry work or the next enable of the CRTC takes it from here.
		 */
		dev_warn(dcp->dev, "external display stop deferred: IOMFB queue busy\n");
		dcp->external_stop_deferred = true;
		if (dcp->external_stop_retries++ < DCP_EXTERNAL_STOP_RETRIES)
			mod_delayed_work(system_dfl_wq, &dcp->external_stop_retry_wq,
					 msecs_to_jiffies(DCP_SWAP_WATCHDOG_MS));
		return ret;
	}
	dcp->external_stop_deferred = false;
	dcp->external_stop_retries = 0;
	if (!ret) {
		step = "powering the pipe off";
		ret = iomfb_external_power_h17p(dcp, false);
	}
	if (!ret) {
		step = "settling the queue after power-off";
		ret = iomfb_queue_settle(dcp, msecs_to_jiffies(500));
	}
	if (ret)
		goto failed;
	/* This is a transport acknowledgment, not permission to free scanout. */
	WRITE_ONCE(dcp->pipe_enabled_h17p, false);
release_link:
	scoped_guard(mutex, &dcp->hpd_mutex) {
		if (dcp->dptxport[0].connected) {
			step = "withdrawing the DPTX link";
			if (!dptx_service_available(&dcp->dptxport[0])) {
				ret = -ENODEV;
				goto failed;
			}
			ret = dptxport_set_hpd(dcp->dptxport[0].service, false);
			if (!ret)
				ret = dptxport_release_display(dcp->dptxport[0].service);
			if (ret)
				goto failed;
			dcp->dptxport[0].connected = false;
		}
	}
	if (dcp_is_ext26(dcp)) {
		struct apple_dcp_afkep *endpoints[] = {dcp->systemep, dcp->ibootep,
			dcp->dptx_controller_ep, dcp->dptxep, dcp->dcpavservep,
			dcp->ext26_aux[0], dcp->ext26_aux[1], dcp->ext26_aux[2]};
		unsigned int i;

		step = "draining the retained epoch";
		apple_rtkit_flush_rx(dcp->rtk);
		for (i = 0; i < ARRAY_SIZE(endpoints); i++)
			if (!IS_ERR_OR_NULL(endpoints[i]))
				flush_workqueue(endpoints[i]->wq);
		apple_rtkit_flush_rx(dcp->rtk);
		ret = iomfb_queue_settle(dcp, msecs_to_jiffies(5000));
		for (i = 0; !ret && i < ARRAY_SIZE(endpoints); i++)
			if (!IS_ERR_OR_NULL(endpoints[i]) && !afk_host_idle(endpoints[i]))
				ret = -EBUSY;
		if (!ret)
			ret = iomfb_ext26_retain_epoch(dcp);
		if (ret)
			goto failed;
		dcp_modes_begin_attachment(dcp);
		WRITE_ONCE(dcp->pipe_enabled_h17p, false);
		WRITE_ONCE(dcp->ext26_normal, false);
	}
	dcp->external_stopped = true;
	if (dcp_is_ext26(dcp))
		WRITE_ONCE(dcp->ext26_stopping, false);
	WRITE_ONCE(dcp->typec_crtc_off, true);
	return 0;
failed:
	/* A retry could race a late reply. Keep this session blocked and owned. */
	dev_err(dcp->dev, "external display stop failed %s, session held: %d\n", step, ret);
	dcp->external_error = ret;
	return ret;
}

static int dcp_external_disconnect(struct apple_dcp *dcp, bool physical)
{
	int ret;

	cancel_delayed_work_sync(&dcp->typec_reconnect_wq);
	cancel_delayed_work_sync(&dcp->placeholder_edid_wq);
	if (dcp_is_ext26(dcp))
		flush_work(&dcp->ext26_blank_work);
	guard(mutex)(&dcp->external_lock);
	/* Invalidate physical EDID before waiting for firmware power/link teardown. */
	if (physical) {
		WRITE_ONCE(dcp->external_physically_absent, true);
		if (dcp_is_ext26(dcp))
			dcp_modes_begin_attachment(dcp);
		scoped_guard(mutex, &dcp->hpd_mutex) {
			WRITE_ONCE(dcp->typec_cable_connected, false);
			dcp->typec_generation++;
			dcp_firmware_metadata_connection(dcp, dcp->typec_generation, false);
			dcp_announce_end(&dcp->announce);
		}
		/* HPD is fenced; retire the AV owner after releasing hpd_mutex. */
		dpavservep_detach(dcp);
	}
	ret = dcp_external_stop_locked(dcp, dcp->external_generation);
	if (physical) {
		dcp->external_cable = false;
		dcp->external_generation++;
		dcp_external_publish_generation(dcp);
		/* A missing cable is reported even when its hardware remains owned. */
		dcp_external_report_disconnected(dcp);
	}
	return ret;
}

/* Stop a deferred session again once the swap watchdog had its turn. */
static void dcp_external_stop_retry(struct work_struct *work)
{
	struct apple_dcp *dcp = container_of(to_delayed_work(work), struct apple_dcp,
					     external_stop_retry_wq);

	guard(mutex)(&dcp->external_lock);
	if (dcp->external_stop_deferred)
		dcp_external_stop_locked(dcp, dcp->external_generation);
}

static void dcp_external_stop_work(struct work_struct *work)
{
	struct apple_dcp *dcp = container_of(work, struct apple_dcp, external_stop_work);

	u64 generation;

	scoped_guard(mutex, &dcp->iomfb.lock)
		generation = dcp->external_stop_generation;
	cancel_delayed_work_sync(&dcp->typec_reconnect_wq);
	cancel_delayed_work_sync(&dcp->placeholder_edid_wq);
	guard(mutex)(&dcp->external_lock);
	if (generation == dcp->external_generation) {
		/* The deferred disconnect also covers missing out-of-band HPD. */
		dpavservep_detach(dcp);
		dcp_external_stop_locked(dcp, generation);
		dcp_external_report_disconnected(dcp);
	}
}

bool dcp_external_hotplug(struct apple_dcp *dcp, bool connected)
{
	if (!dcp_is_retained_external(dcp))
		return false;
	/* No lifecycle or HPD mutex may be acquired from the RX callback. */
	lockdep_assert_held(&dcp->iomfb.lock);
	if (dcp_is_ext26(dcp)) {
		if (READ_ONCE(dcp->ext26_pm_preparing) || READ_ONCE(dcp->ext26_stopping) ||
		    READ_ONCE(dcp->quiescing) ||
		    READ_ONCE(dcp->external_physically_absent))
			return true;
		if (connected)
			return false;
		if (READ_ONCE(dcp->external_stopped))
			return true;
		dcp->external_stop_generation = dcp->external_rx_generation;
		WRITE_ONCE(dcp->ext26_normal, false);
		schedule_work(&dcp->external_stop_work);
		return true;
	}
	if (READ_ONCE(dcp->quiescing) || READ_ONCE(dcp->external_physically_absent))
		return true;
	if (dcp->iomfb.presentation_paused) {
		dcp->external_hotplug_pending = true;
		dcp->external_hotplug_connected = connected;
		if (connected)
			dcp_firmware_metadata_announced(dcp);
		/* Publish initial/new-cable discovery, never same-cable DPMS wake. */
		if (connected && READ_ONCE(dcp->external_cable) &&
		    !READ_ONCE(dcp->external_error) &&
		    (!READ_ONCE(dcp->external_power_attempted) ||
		     (READ_ONCE(dcp->external_stopped) &&
		      READ_ONCE(dcp->external_rx_generation) !=
		      READ_ONCE(dcp->external_crtc_generation) &&
		      READ_ONCE(dcp->dptxport[0].connected)))) {
			unsigned int action = dcp_mode_hotplug(&dcp->mode_state, true,
							     dcp->connector ?
							     &dcp->connector->connected : NULL);

			dcp_handle_hotplug_actions(dcp, action);
		}
		return true;
	}
	if (!connected && !READ_ONCE(dcp->iomfb.presentation_paused)) {
		/* Fence admission in RX before a busy actor can delay teardown. */
		dcp_firmware_metadata_hotplug(dcp, false);
		dcp->external_stop_generation = dcp->external_rx_generation;
		schedule_work(&dcp->external_stop_work);
		return true;
	}
	return READ_ONCE(dcp->iomfb.presentation_paused);
}

static bool dcp_edid_is_placeholder(const struct drm_edid *drm_edid)
{
	const u8 *raw = (const u8 *)drm_edid_raw(drm_edid);
	static const u8 name[] = "Non-PnP";
	unsigned int i;

	if (!raw)
		return false;

	/* EDID contains interior NUL bytes, so this cannot use strnstr(). */
	for (i = 0; i + sizeof(name) - 1 <= sizeof(struct edid); i++) {
		if (!memcmp(raw + i, name, sizeof(name) - 1))
			return true;
	}

	return false;
}

void dcp_retry_placeholder_edid(struct apple_dcp *dcp,
				const struct drm_edid *drm_edid)
{
	guard(mutex)(&dcp->hpd_mutex);
	if (!dcp_is_typec_output(dcp) || !dcp->typec_cable_connected ||
	    dcp->placeholder_retried)
		return;
	if (!dcp_edid_is_placeholder(drm_edid))
		return;

	dcp->placeholder_retried = true;
	dcp->placeholder_generation = dcp->typec_generation;
	schedule_delayed_work(&dcp->placeholder_edid_wq, msecs_to_jiffies(300));
}

static void dcp_placeholder_edid_work(struct work_struct *work)
{
	struct apple_dcp *dcp =
		container_of(to_delayed_work(work), struct apple_dcp,
			     placeholder_edid_wq);
	struct apple_epic_service *service;
	u64 generation;
	int ret;

	mutex_lock(&dcp->hpd_mutex);
	generation = dcp->placeholder_generation;
	if (!dcp->typec_cable_connected || !dcp->dptxport[0].connected ||
	    !dptx_service_available(&dcp->dptxport[0]) || generation != dcp->typec_generation)
		goto out_unlock;
	service = dcp->dptxport[0].service;

	/*
	 * Some adapters answer the first connection with a 1024x768
	 * placeholder and publish the panel EDID only after HPD drops
	 * and returns. One pulse; a second placeholder is left alone.
	 */
	WRITE_ONCE(dcp->typec_hpd_held, true);
	ret = dptxport_set_hpd(service, false);
	if (ret) {
		dev_info(dcp->dev, "placeholder EDID: HPD drop failed: %d\n",
			 ret);
		goto out_unlock;
	}
	mutex_unlock(&dcp->hpd_mutex);

	msleep(1000);

	mutex_lock(&dcp->hpd_mutex);
	if (!dcp->typec_cable_connected || !dcp->dptxport[0].connected ||
	    generation != dcp->typec_generation)
		goto out_unlock;

	ret = dptxport_set_hpd(service, true);
	if (ret)
		dev_info(dcp->dev, "placeholder EDID: HPD assert failed: %d\n",
			 ret);
out_unlock:
	WRITE_ONCE(dcp->typec_hpd_held, false);
	mutex_unlock(&dcp->hpd_mutex);
}

#define DCP_LINK_RECOVERY_TRIES		4
#define DCP_LINK_RECOVERY_DELAY_MS	2000

/*
 * A retrain after a hotplug found no mode for the active CRTC: the sink's
 * EDID was incomplete (it had just woken from sleep and listed only its base
 * modes).  Nothing re-reads it until the next HPD event, which can be a
 * minute away, so a Type-C display stays at a fallback mode.  Connect the
 * link again, as a replug does, unless a mode set completed in between.
 */
void dcp_link_recovery_schedule(struct apple_dcp *dcp)
{
	if (dcp->fw_compat != DCP_FIRMWARE_V_26_6_DESKTOP || dcp->main_display ||
	    !dcp_is_typec_output(dcp) || !READ_ONCE(dcp->typec_cable_connected) ||
	    dcp->link_recovery_tries >= DCP_LINK_RECOVERY_TRIES)
		return;
	dcp->link_recovery_snap = atomic_read(&dcp->modesets_done);
	mod_delayed_work(system_freezable_wq, &dcp->link_recovery_wq,
			 msecs_to_jiffies(DCP_LINK_RECOVERY_DELAY_MS));
}

static void dcp_link_recovery_work(struct work_struct *work)
{
	struct apple_dcp *dcp = container_of(to_delayed_work(work),
					     struct apple_dcp, link_recovery_wq);
	struct platform_device *pdev = to_platform_device(dcp->dev);

	if (!READ_ONCE(dcp->typec_cable_connected) ||
	    atomic_read(&dcp->modesets_done) != dcp->link_recovery_snap)
		return;
	dev_info(dcp->dev, "link recovery %u: connecting again after a retrain that found no mode\n",
		 ++dcp->link_recovery_tries);
	dcp_dptx_disconnect_oob(pdev, 0);
	msleep(500);
	dcp_dptx_connect_oob(pdev, 0);
}

static void dcp_typec_reconnect_work(struct work_struct *work)
{
	struct apple_dcp *dcp =
		container_of(to_delayed_work(work), struct apple_dcp,
			     typec_reconnect_wq);
	struct dcp_fabric_session session;
	int ret;

	/*
	 * A crashed processor answers nothing: each call of a connect would run to its limit
	 * (five tries, a dozen seconds of them). Its port is left alone instead, once and said.
	 */
	if (READ_ONCE(dcp->crashed) && dcp_j714s_ext(dcp->dev)) {
		dev_warn(dcp->dev, "Type-C DPTX connect skipped: the display processor has crashed; its port is left alone until a reboot\n");
		return;
	}

	/* A route following its CRTC hands the link over itself. */
	if ((dcp->external && dcpext_scanout_terminal(dcp)) ||
	    !READ_ONCE(dcp->typec_cable_connected) ||
	    READ_ONCE(dcp->typec_follow_retiring))
		return;

	if (dcp_typec_sessionless(dcp)) {
		ret = dcp_dptx_connect(dcp, 0);
	} else {
		/* Only the session this work was queued for may connect. */
		scoped_guard(mutex, &dcp->hpd_mutex) {
			session = dcp->typec_reconnect_session;
			if (!dcp_session_valid_locked(dcp, session, true))
				return;
		}
		ret = dcp_dptx_connect_raw(dcp, 0, NULL, &session, true, false);
		if (!ret)
			ret = dcp_dptx_connect_tile(dcp);
		if (dcp_is_t8132_ext(dcp) && ret && ret != -ESTALE)
			dev_warn(dcp->dev, "DPTX connect for the DP tunnel failed: %d\n", ret);
		scoped_guard(mutex, &dcp->hpd_mutex) {
			if (!dcp_session_valid_locked(dcp, session, true))
				return;
		}
	}
	if (!ret) {
		dcp->typec_reconnect_tries = 0;
		return;
	}
	/* A display held for this link will not get ready. */
	if (READ_ONCE(dcp->external_error))
		dcp_announce_kick(dcp);

	/* A T8132 dcpext connects once per tunnel. */
	if (++dcp->typec_reconnect_tries <
	    (dcp_uses_t6020_tunnel_flow(dcp) || dcp_is_t8132_ext(dcp) ?
	     1 : DPTX_RECONNECT_RETRIES)) {
		mod_delayed_work(system_freezable_wq, &dcp->typec_reconnect_wq,
				 DPTX_RECONNECT_DELAY);
		return;
	}

	dev_err(dcp->dev, "Type-C DPTX reconnect failed after %u retries: %d\n",
		dcp->typec_reconnect_tries, ret);
}

/**
 * dcp_hold_resume_event - hold the resume hotplug event of an external display
 * @pdev: the DCP of a CRTC resumed disabled
 *
 * System sleep releases the link of an external H17P display, and with it
 * the proof of modes such as 1080p at 180 Hz, so apple_drm_drop_stale_crtcs()
 * resumes the CRTC of such a mode disabled with its link marked bad.  A
 * hotplug event then has userspace set the mode again.  Sent at once, it has
 * userspace probe before the link is back, pick a fallback mode, and set its
 * own mode again once that is offered: two mode sets the monitor has to
 * resynchronize to.
 *
 * Hold that event, not the connection, until the display's modes are in for
 * the new cable generation, or for DCP_ANNOUNCE_RESUME_TIMEOUT_MS after the
 * link work can run again, then send it once from the hotplug worker.  No
 * lock is held while waiting; a probe in the meantime reports the display
 * connected with the modes it has.
 *
 * Returns false if the caller must send the event itself.
 */
bool dcp_hold_resume_event(struct platform_device *pdev)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);
	struct apple_connector *con = READ_ONCE(dcp->connector);

	if (!dcp_is_retained_external(dcp) || !con || READ_ONCE(con->dcp) != pdev)
		return false;

	guard(mutex)(&dcp->hpd_mutex);
	if (!READ_ONCE(con->connected) || !dcp->typec_cable_connected ||
	    !dcp_announce_hold(&dcp->announce, dcp->typec_generation))
		return false;
	/* Freezable, like the link work: the timeout starts after thaw. */
	dcp_announce_arm(dcp);
	return true;
}

/* A display is attached to the Type-C output: a new attachment. */
static void dcp_typec_attach_locked(struct apple_dcp *dcp)
{
	lockdep_assert_held(&dcp->hpd_mutex);
	dcp->typec_generation++;
	WRITE_ONCE(dcp->typec_cable_connected, true);
	dcp_firmware_metadata_connection(dcp, dcp->typec_generation, true);
	dcp->typec_reconnect_tries = 0;
	dcp->placeholder_retried = false;
	cancel_delayed_work(&dcp->typec_reconnect_wq);
	/* A newly attached display gets its own retries. */
	if (dcp->external_native) {
		atomic_set(&dcp->external_retries, 0);
		cancel_delayed_work(&dcp->external_retry_wq);
	}
}

/* Connect the link of an attached display, retrying later if that fails. */
static int dcp_dptx_connect_attached(struct apple_dcp *dcp, u32 port)
{
	int ret = dcp_dptx_connect(dcp, port);

	if (ret && ret != -ESHUTDOWN && dcp_is_typec_output(dcp))
		dcp_queue_typec_reconnect(dcp, DPTX_RECONNECT_DELAY);

	return ret;
}

/*
 * A USB-C monitor with a built-in hub can lose the DP link when the hub
 * brings its SuperSpeed link up right around DCP's link training for the
 * first modeset. DCP may then report the sink as unplugged about two
 * seconds after HPD was asserted for it, although the sink still asserts
 * HPD, and nothing else connects it again: replay an unplug and replug of
 * the sink ("relink"), which trains the link once the hub has settled, as
 * a cable replug does. A sink's IRQ_HPD gets a retrain, as before.
 *
 * The retries cover one attachment or one DPMS wake: the replay itself
 * does not reset them, dcp_poweron() does. dcp-relink.h holds the
 * decisions; relink_lock protects their state.
 */
/*
 * A T6050 tunnel keeps its Thunderbolt binding and its HPD when the firmware
 * drops the sink after servicing its IRQ_HPD (see dcp_tb_event_work()):
 * nothing else connects it again. Other tunnels are left to their owners.
 */
static bool dcp_tunnel_relinks(struct apple_dcp *dcp)
{
	return of_device_is_compatible(dcp->dev->of_node, "apple,t6050-dcpext") &&
	       READ_ONCE(dcp->tb_event_hpd);
}

static bool dcp_typec_relink_eligible(struct apple_dcp *dcp)
{
	struct apple_connector *connector = READ_ONCE(dcp->connector);

	/* H17P and native external pipes recover through their own lifecycle */
	if (dcp->fw_compat == DCP_FIRMWARE_H17P || dcp->external_native ||
	    !dcp_is_typec_output(dcp) ||
	    (dcp_is_usb4_output(dcp) && !dcp_tunnel_relinks(dcp)) ||
	    dcp_is_retained_external(dcp) || !dcp->typec_connector)
		return false;
	/*
	 * Only a sink that is attached, shown and still connected for DRM:
	 * not one the driver itself let go, holds HPD low for (see
	 * dcp_placeholder_edid_work()) or moves to another pipeline.
	 */
	/* Most tunnels are excluded above; direct follows use the carried gate. */
	return READ_ONCE(dcp->typec_work_enabled) &&
	       READ_ONCE(dcp->typec_cable_connected) &&
	       !READ_ONCE(dcp->typec_crtc_off) &&
	       !READ_ONCE(dcp->typec_hpd_held) &&
	       !READ_ONCE(dcp->typec_follow_retiring) &&
	       connector && READ_ONCE(connector->connected);
}

/* DCP reported an unplug of a Type-C sink that still asserts HPD */
bool dcp_typec_relink(struct apple_dcp *dcp)
{
	unsigned long flags;
	bool start;
	u32 tries;

	if (!dcp_typec_relink_eligible(dcp))
		return false;

	spin_lock_irqsave(&dcp->relink_lock, flags);
	start = dcp_relink_unplug(&dcp->relink, READ_ONCE(dcp->typec_generation),
				  jiffies);
	if (start)
		mod_delayed_work(system_freezable_wq, &dcp->typec_relink_wq, 0);
	tries = dcp->relink.tries;
	spin_unlock_irqrestore(&dcp->relink_lock, flags);

	if (start)
		dev_info(dcp->dev,
			 "DCP dropped a sink that asserts HPD, relinking the Type-C sink (%u/%u)\n",
			 tries, DCP_RELINK_RETRIES);
	return start;
}

/*
 * The sink asked for attention: IRQ_HPD or a coalesced HPD pulse. The
 * caller retrains the link, as for any such request, unless a relink is
 * queued or runs: that connects the sink anew, and until it does, the
 * sink has no link to retrain.
 */
bool dcp_typec_sink_relink(struct apple_dcp *dcp)
{
	unsigned long flags;
	bool active;

	if (dcp->fw_compat == DCP_FIRMWARE_H17P)
		return false;

	spin_lock_irqsave(&dcp->relink_lock, flags);
	active = dcp->relink.active;
	spin_unlock_irqrestore(&dcp->relink_lock, flags);

	return active;
}

static void dcp_typec_relink_work(struct work_struct *work)
{
	struct apple_dcp *dcp =
		container_of(to_delayed_work(work), struct apple_dcp,
			     typec_relink_wq);
	struct platform_device *pdev = to_platform_device(dcp->dev);
	unsigned long flags;
	u64 generation;
	bool run;

	scoped_guard(mutex, &dcp->hpd_mutex) {
		generation = dcp->typec_generation;
		spin_lock_irqsave(&dcp->relink_lock, flags);
		run = dcp->relink.active && dcp->relink.generation == generation &&
		      dcp->typec_cable_connected;
		spin_unlock_irqrestore(&dcp->relink_lock, flags);
	}
	if (!run)
		goto out;

	dcp_dptx_disconnect_oob(pdev, 0);
	msleep(DCP_RELINK_UNPLUG_MS);

	/*
	 * Attach the sink again as a replug does, unless a real unplug or
	 * replug came meanwhile, which then takes over. Checked and done
	 * under one hold of hpd_mutex, so that neither can come in between.
	 */
	cancel_delayed_work_sync(&dcp->placeholder_edid_wq);
	scoped_guard(mutex, &dcp->hpd_mutex) {
		if (dcp->typec_generation != generation + 1)
			goto out;
		dcp_typec_attach_locked(dcp);
		spin_lock_irqsave(&dcp->relink_lock, flags);
		dcp_relink_reattach(&dcp->relink, dcp->typec_generation, jiffies);
		spin_unlock_irqrestore(&dcp->relink_lock, flags);
	}
	dcp_dptx_connect_attached(dcp, 0);
out:
	spin_lock_irqsave(&dcp->relink_lock, flags);
	dcp_relink_end(&dcp->relink);
	spin_unlock_irqrestore(&dcp->relink_lock, flags);
}

static void disconnected_hpd_event(struct apple_connector *con)
{
	struct platform_device *pdev;

	if (!con)
		return;

	pdev = READ_ONCE(con->dcp);
	if (pdev) {
		struct apple_dcp *dcp = platform_get_drvdata(pdev);

		WRITE_ONCE(dcp->ext_backlight, false);
		/* Nothing else reports an HDMI unplug to the firmware metadata. */
		if (dcp_sink_metadata(dcp))
			dcp_desktop_metadata_new_sink(dcp);
	}

	/* May run with DRM modeset locks held; defer property/cache cleanup. */
	WRITE_ONCE(con->connected, false);
	WRITE_ONCE(con->edid_invalidation_pending, true);
	schedule_work(&con->hotplug_wq);
	/* Drop the display's backlight, outside the caller's locks. */
	schedule_work(&con->bl_sync_wq);
}

/*
 * A T8132 dcpext's teardown call of DPTX port @port returned @ret. For a
 * timed-out call, also the endpoint's ring pointers (receive: firmware to
 * host, transmit: host to firmware).
 */
static void dcp_t8132_dptx_teardown_log(struct apple_dcp *dcp, u32 port,
					const char *what, int ret)
{
	struct apple_dcp_afkep *ep = dcp->dptxep;

	if (!ret)
		return;
	if (ret != -ETIMEDOUT || !ep || !ep->rxbfr.ready || !ep->txbfr.ready) {
		dev_warn(dcp->dev, "DPTX port %u %s: %d\n", port, what, ret);
		return;
	}
	dev_warn(dcp->dev, "DPTX port %u %s: %d; EP %#x rx rptr %#x wptr %#x, tx rptr %#x wptr %#x\n",
		 port, what, ret, ep->endpoint,
		 le32_to_cpu(READ_ONCE(*ep->rxbfr.rptr)), le32_to_cpu(READ_ONCE(*ep->rxbfr.wptr)),
		 le32_to_cpu(READ_ONCE(*ep->txbfr.rptr)), le32_to_cpu(READ_ONCE(*ep->txbfr.wptr)));
}

/*
 * A T8132 dcpext lowers only the HPD its connect raised. An answer that comes
 * after the call timed out is the call's orphan's (see
 * dcp_dptx_release_locked()).
 */
static void dcp_t8132_hpd_low(struct apple_dcp *dcp, u32 port)
{
	int ret;

	if (!dptx_service_available(&dcp->dptxport[port]) ||
	    !READ_ONCE(dcp->dptxport[port].connected))
		return;
	ret = dptxport_set_hpd(dcp->dptxport[port].service, false);
	dcp_t8132_dptx_teardown_log(dcp, port, "set_hpd(0)", ret);
	if (ret == -ETIMEDOUT)
		WRITE_ONCE(dcp->t8132_release_late, true);
}

static int dcp_dptx_release_locked(struct apple_dcp *dcp, u32 port)
{
	int ret;

	lockdep_assert_held(&dcp->hpd_mutex);
	if (dcp->external) {
		smp_store_release(&dcp->external_link_ready, false);
		dcpext_scanout_invalidate(dcp);
	}
	if (dptx_service_available(&dcp->dptxport[port]) && dcp->dptxport[port].connected) {
		/*
		 * A T8132 dcpext's DRM swaps stop with the route, before
		 * the release, which can take the firmware a while to answer.
		 */
		if (dcp_is_t8132_ext(dcp))
			iomfb_m4_external_link_gone(dcp);
		ret = dptxport_release_display(dcp->dptxport[port].service);
		/*
		 * A T8132 dcpext's display is released even if the
		 * firmware refuses or has not answered in time: the route of a
		 * tunnel that is gone must not stay owned, or the next tunnel's
		 * setup fails on the same release. A timed-out call stays as an
		 * orphan until the firmware answers it; until then the
		 * firmware's Activate/Deactivate are not acted on, and the next
		 * connect waits for it (afk_compact_orphans_wait()).
		 */
		if (dcp_is_t8132_ext(dcp)) {
			dcp_t8132_dptx_teardown_log(dcp, port, "release_display", ret);
			if (ret == -ETIMEDOUT)
				WRITE_ONCE(dcp->t8132_release_late, true);
			if (ret)
				dev_info(dcp->dev, "DPTX port %u taken as released (%s: %d)\n",
					 port, ret == -ETIMEDOUT ?
					 "the firmware answers late" : "release failed", ret);
			ret = 0;
			/* Its next sink starts from scratch. */
			iomfb_m4_external_link_gone(dcp);
		}
		if (ret)
			return ret;
		dcp->dptxport[port].connected = false;
	}
	/*
	 * T6030: the firmware takes a direct crossbar output down when it
	 * stops the link. Make sure of it for a display released here, also
	 * when the firmware did not get that far.
	 */
	if (dcp->external_native)
		dcp_direct_crossbar_link(dcp, false);
	return 0;
}

int dcp_dptx_disconnect(struct apple_dcp *dcp, u32 port)
{
	int ret;

	if (dcp_is_retained_external(dcp))
		return dcp_external_disconnect(dcp, false);
	/* Release the caller's RemotePort service, not the downstream DFP port. */
	dev_info(dcp->dev, "%s(port=%d)\n", __func__, port);

	mutex_lock(&dcp->hpd_mutex);
	ret = dcp_dptx_release_locked(dcp, port);
	if (!ret)
		WRITE_ONCE(dcp->dptxport[port].tile_hint, false);
	mutex_unlock(&dcp->hpd_mutex);
	if (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP && !port)
		dcp_peer_release_26_6(dcp);

	return ret;
}

int dcp_dptx_connect_oob(struct platform_device *pdev, u32 port)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);

	if (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP && !dcp_is_typec_output(dcp))
		return dcp_desktop_dptx_connect(dcp, port);


	if (dcp_is_retained_external(dcp)) {
		bool new_cable;

		cancel_delayed_work_sync(&dcp->typec_reconnect_wq);
		cancel_delayed_work_sync(&dcp->placeholder_edid_wq);
		cancel_work_sync(&dcp->external_stop_work);
		cancel_delayed_work_sync(&dcp->external_stop_retry_wq);
		guard(mutex)(&dcp->external_lock);
		new_cable = !dcp->external_cable;
		if (new_cable)
			dcp->external_generation++;
		dcp->external_cable = true;
		WRITE_ONCE(dcp->external_physically_absent, false);
		dcp_external_publish_generation(dcp);
		scoped_guard(mutex, &dcp->hpd_mutex) {
			WRITE_ONCE(dcp->typec_cable_connected, true);
			if (new_cable) {
				dcp->typec_generation++;
				dcp_firmware_metadata_connection(dcp, dcp->typec_generation, true);
				dcp_announce_end(&dcp->announce);
			}
			dcp->placeholder_retried = false;
		}
		return dcp_external_link_locked(dcp);
	}

	if (dcp_is_typec_output(dcp)) {
		/* A display again: the one released for a firmware sleep, or a new one. */
		WRITE_ONCE(dcp->sleep_v27_torn, false);
		cancel_delayed_work_sync(&dcp->placeholder_edid_wq);
		guard(mutex)(&dcp->hpd_mutex);
		dcp_typec_attach_locked(dcp);
		scoped_guard(spinlock_irqsave, &dcp->relink_lock)
			dcp_relink_attach(&dcp->relink, dcp->typec_generation);
	}

	return dcp_dptx_connect_attached(dcp, port);
}

int dcp_dptx_disconnect_oob(struct platform_device *pdev, u32 port)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);
	int ret;

	if (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP && !dcp_is_typec_output(dcp))
		return dcp_desktop_dptx_disconnect_oob(dcp, port);

	if (dcp_is_retained_external(dcp))
		return dcp_external_disconnect(dcp, true);

	if (dcp_is_typec_output(dcp)) {
		scoped_guard(mutex, &dcp->hpd_mutex) {
			WRITE_ONCE(dcp->typec_cable_connected, false);
			dcp->typec_generation++;
			dcp_firmware_metadata_connection(dcp, dcp->typec_generation, false);
			dcp->typec_unplugs++;
			/* Nothing left to retry for the display that went. */
			if (dcp->external_native)
				cancel_delayed_work(&dcp->external_retry_wq);
			/*
			 * A T8132 dcpext's replay after a deep sleep stops
			 * waiting for it (see dcp_t8132_sleep_reconnect()).
			 */
			if (dcp_is_t8132_ext(dcp))
				iomfb_m4_ext_relink_lost(dcp);
		}
		WRITE_ONCE(dcp->typec_crtc_off, false);
		reinit_completion(&dcp->typec_iomfb_hpd_ready);
		cancel_delayed_work_sync(&dcp->typec_reconnect_wq);
		cancel_delayed_work_sync(&dcp->placeholder_edid_wq);
	}

	/*
	 * Firmware 27: a running pair stops before its primary's HPD low, which
	 * the firmware answers only for a pipe that is down
	 * (dcp_peer_unplug_v27()). Ahead of the hotplug event, so that the
	 * CRTC's own power-off finds the pair stopped. A pair that cannot be
	 * stopped leaves the HPD low as it was.
	 */
	ret = dcp_peer_unplug_v27(dcp);
	if (ret < 0)
		dev_warn(dcp->dev, "pair not stopped before the HPD low: %d\n", ret);
	else if (ret)
		dev_info(dcp->dev, "pair stopped before the HPD low\n");

	disconnected_hpd_event(dcp->connector);

	if (dcp->avep)
		av_service_disconnect(dcp);

	/*
	 * A T8132 dcpext, as desktop 26.x compact DPTX does, still releases the
	 * display when the firmware refuses its HPD low: a refusal must not keep
	 * a released tunnel's route.
	 */
	if (dcp_is_t8132_ext(dcp)) {
		dcp_t8132_hpd_low(dcp, port);
	} else if (dptx_service_available(&dcp->dptxport[port])) {
		ret = dptxport_set_hpd(dcp->dptxport[port].service, false);
		if (ret)
			return ret;
	}

	ret = dcp_dptx_disconnect(dcp, port);
	/* The firmware shuts a desktop 26.x external pipe down with its display. */
	if (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP && !dcp->main_display)
		dcp->desktop->ext_pipe_off = true;
	return ret;
}

/*
 * A delivered sink IRQ can follow a firmware unplug with cable HPD still high.
 * Recovery is refused unless the Type-C work is enabled, the cable is routed
 * and no follow handoff is retiring the attachment; the session it revokes
 * older waits with is rechecked at every step.
 */
int dcp_dptx_recover_irq(struct apple_dcp *dcp)
{
	struct dcp_fabric_session session;
	const struct dcp_fabric_session *checked =
		dcp_typec_sessionless(dcp) ? NULL : &session;
	int ret;

	mutex_lock(&dcp->hpd_mutex);
	if (dcp->external_native || dcp_is_retained_external(dcp) ||
	    !dcp_is_typec_output(dcp) || dcp_is_usb4_output(dcp) ||
	    !dcp->typec_connector ||
	    READ_ONCE(dcp->typec_connector->connected) ||
	    READ_ONCE(dcp->typec_crtc_off)) {
		ret = 0;
		goto out_unlock;
	}
	if (!dcp->typec_work_enabled || READ_ONCE(dcp->crashed) ||
	    !READ_ONCE(dcp->typec_cable_connected) ||
	    READ_ONCE(dcp->typec_follow_retiring) ||
	    !dcp->dptxport[0].enabled ||
	    !dptx_service_available(&dcp->dptxport[0])) {
		ret = -EAGAIN;
		goto out_unlock;
	}
	if (checked)
		session = dcp_session_locked(dcp);
	if (!dcp_connect_session_valid_locked(dcp, checked, true, true)) {
		ret = -ESTALE;
		goto out_unlock;
	}

	/* Revoke older reconnect waits without changing physical cable state. */
	dcp->typec_generation++;
	if (checked)
		session = dcp_session_locked(dcp);
	cancel_delayed_work(&dcp->typec_reconnect_wq);
	cancel_delayed_work(&dcp->placeholder_edid_wq);
	if (dcp->avep)
		av_service_disconnect(dcp);
	ret = dptxport_set_hpd(dcp->dptxport[0].service, false);
	if (ret)
		goto out_unlock;
	if (!dcp_connect_session_valid_locked(dcp, checked, true, true)) {
		ret = -ESTALE;
		goto out_unlock;
	}
	/* A failed earlier connect may also have left an unconfirmed release. */
	ret = dptxport_release_display(dcp->dptxport[0].service);
	if (ret)
		goto out_unlock;
	if (!dcp_connect_session_valid_locked(dcp, checked, true, true)) {
		ret = -ESTALE;
		goto out_unlock;
	}
	dcp->dptxport[0].connected = false;
	mutex_unlock(&dcp->hpd_mutex);

	/* Another delivered IRQ must confirm release before a failed attempt retries. */
	return dcp_dptx_connect_raw(dcp, 0, NULL, checked, true, true);

out_unlock:
	mutex_unlock(&dcp->hpd_mutex);
	return ret;
}

/*
 * Release the display link of a Type-C output while its display stays
 * attached, as a CRTC power-off does (see dcp_poweroff()): the firmware's
 * unplug for it is ignored, and dcp_poweron() connects the link again.
 */
int dcp_dptx_park(struct apple_dcp *dcp)
{
	int ret;

	scoped_guard(mutex, &dcp->hpd_mutex) {
		WRITE_ONCE(dcp->typec_crtc_off, true);
		dcp->typec_generation++;
	}
	/* Generation checks around reconnect waits reject the revoked one. */
	cancel_delayed_work(&dcp->typec_reconnect_wq);
	cancel_delayed_work(&dcp->placeholder_edid_wq);
	if (dcp->avep)
		av_service_disconnect(dcp);
	if (READ_ONCE(dcp->split.active) &&
	    dptx_service_available(&dcp->dptxport[1]) &&
	    dcp->dptxport[1].connected) {
		ret = dptxport_set_hpd(dcp->dptxport[1].service, false);
		if (ret)
			return ret;
		ret = dcp_dptx_disconnect(dcp, 1);
		if (ret)
			return ret;
	}
	if (dptx_service_available(&dcp->dptxport[0]) && dcp->dptxport[0].connected) {
		ret = dptxport_set_hpd(dcp->dptxport[0].service, false);
		if (ret) {
			dev_warn(dcp->dev, "failed to deassert Type-C DPTX HPD: %d\n", ret);
			return ret;
		}
		return dcp_dptx_disconnect(dcp, 0);
	}
	return 0;
}

bool dcp_fw_compat_is_12_x(struct platform_device *pdev)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);

	return dcp->fw_compat == DCP_FIRMWARE_V_12_3;
}

/* A failed T8122 dcpext: no pipeline of the DRM device. */
bool dcp_ext_unusable(struct platform_device *pdev)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);

	return !dcp || READ_ONCE(dcp->ext_dead);
}

bool dcp_fw_compat_is_desktop(struct platform_device *pdev)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);

	return dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP;
}

/*
 * Whether @pdev's internal panel can show PQ content as EDR: the panel has
 * EDR headroom (the ADT's EDRPotentialHeadroom, see dcp_panel_read_adt()),
 * and the firmware interface is one whose swaps carry EDR, which the driver
 * implements for desktop 26.x and firmware 27 (dcp_panel_edr_supported()).
 */
bool dcp_panel_edr(struct platform_device *pdev)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);

	return dcp_fw_swap_has_edr(dcp) && dcp_fw_panel_decodes_pq(dcp) &&
	       dcp_has_panel(dcp) && dcp->panel.edr_ceiling;
}

/* External connectors driven by iomfb_template support full colour selection. */
bool dcp_ext_color_props_supported(struct platform_device *pdev)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);

	return !dcp_is_ext26(dcp) && !dcp_fw_compat_is_14_7(pdev);
}

bool dcp_fw_compat_is_14_7(struct platform_device *pdev)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);

	return dcp->fw_compat == DCP_FIRMWARE_V_14_7 ||
	       dcp->fw_compat == DCP_FIRMWARE_V_26_6;
}

bool dcp_v14_7_is_internal(struct platform_device *pdev)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);

	return dcp->fw_compat == DCP_FIRMWARE_V_14_7 && !dcp->external;
}

/*
 * GAMMA_LUT entries, 0 where the driver cannot program the gamma table.
 *
 * Desktop 26.x composes the LUT through the firmware's own table (see
 * dcp_gamma_set()), but no desktop 26.x DCP hands out a usable one: the
 * J616s panel's A420 table does not rise monotonically and the external
 * processors return none (status 2).  Offering GAMMA_LUT there meant
 * accepting a LUT and dropping it, so compositors that move work into it
 * got wrong output: KWin's HDR encoding curve went missing (PQ content
 * washed out) and night light did nothing.  Without the property KWin
 * applies its curves while rendering and mutter uses CTM for night light.
 */
unsigned int dcp_gamma_lut_size(struct platform_device *pdev)
{
	return 0;
}

unsigned long* dcp_get_iomfb_surfaces(struct platform_device *pdev)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);

	return dcp->iomfb_surfaces;
}

/* KMS registration owns the aperture before the first T8132 scanout swap. */
int dcp_activate(struct platform_device *pdev)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);

	return iomfb_is_m4(dcp) ? iomfb_m4_activate(dcp) : 0;
}

/*
 * Desktop 26.x (T6041) start.  The firmware does not tolerate being left
 * running with its endpoints unserviced, so RTKit is woken only here, once
 * every handler is in place, not at component bind.  The internal panel's
 * processor then starts the system endpoint, the IOMFB transport and the
 * auxiliary endpoints the firmware advertises, all speaking compact EPIC,
 * and binds the IOMFB shared memory last.  An auxiliary endpoint that fails
 * to start is skipped: IOMFB can run without it.
 */
static void dcp_compact_aux_init(struct apple_epic_service *service,
				 const char *name, const char *class, s64 unit)
{
	dev_dbg(service->ep->dcp->dev,
		"AFK[ep:%02x]: compact auxiliary service %s (unit %lld)\n",
		service->ep->endpoint, name ?: "", unit);
}

/*
 * These endpoints are only serviced: no call of theirs was ever seen.  A
 * call is answered with -EOPNOTSUPP and logged by the AFK core.
 */
static const struct apple_epic_service_ops dcp_compact_aux_ops[] = {
	{
		.name = "*",
		.init = dcp_compact_aux_init,
	},
	{},
};

/* The DCPAV service of an external processor: HDR10 static metadata. */
static void dcp_av_service_init(struct apple_epic_service *service,
				const char *name, const char *class, s64 unit)
{
	dcp_hdr_service_bind(service);
}

static const struct apple_epic_service_ops dcp_ext_av_service_ops[] = {
	{
		.name = "dcpav-service-epic",
		.reusable = true,
		.init = dcp_av_service_init,
		.teardown = dcp_hdr_service_unbind,
	},
	{
		.name = "*",
		.init = dcp_compact_aux_init,
	},
	{},
};

static void dcp_dpavctrl_service_init(struct apple_epic_service *service,
				      const char *name, const char *class,
				      s64 unit)
{
	struct apple_dcp *dcp = service->ep->dcp;
	struct dcp_desktop_state *d = dcp->desktop;
	const char *service_class = class ?: name;

	if (service_class && strstr(service_class, "dcpav-controller-epic"))
		d->dpavctrl_av_controller[!!(service->channel & BIT(2))] = service;

	/* Interface 7 is opened only once the AV controllers are. */
	if ((service->channel & 7) == 7) {
		service->defer_start = true;
		d->dpavctrl_late_service = service;
	}

	/*
	 * The internal panel announces only the AV controller on interface 5
	 * and the deferred DP controller on interface 7.
	 */
	if (dcp_has_panel(dcp)) {
		if (d->dpavctrl_av_controller[1] && d->dpavctrl_late_service)
			complete_all(&d->dpavctrl_ready);
	} else if (service->ep->num_channels >= 4) {
		complete_all(&d->dpavctrl_ready);
	}
}

static const struct apple_epic_service_ops dcp_dpavctrl_ops[] = {
	{
		.name = "AppleDCPDPTXController",
		.init = dcp_dpavctrl_service_init,
	},
	{
		.name = "dcpav-controller-epic",
		.init = dcp_dpavctrl_service_init,
	},
	{
		.name = "dcpdp-controller-epic",
		.init = dcp_dpavctrl_service_init,
	},
	{},
};

static int dcp_desktop_start_ep(struct apple_dcp *dcp, u32 endpoint,
				const struct apple_epic_service_ops *ops)
{
	struct apple_dcp_afkep *ep;
	int ret;

	ep = afk_init(dcp, endpoint, ops);
	if (IS_ERR(ep))
		return PTR_ERR(ep);

	/*
	 * Route its messages before the start: afk_start() waits for the
	 * firmware's reply on this endpoint.  The route stays if the start
	 * times out, the firmware may still talk.
	 */
	WRITE_ONCE(dcp->desktop->graph[endpoint - 0x20], ep);
	ret = afk_start(ep);
	return ret;
}

static int dcp_desktop_start_dpavctrl(struct apple_dcp *dcp)
{
	int ret;

	init_completion(&dcp->desktop->dpavctrl_ready);
	ret = dcp_desktop_start_ep(dcp, DPAV_CTRL_ENDPOINT, dcp_dpavctrl_ops);
	if (ret)
		return ret;

	if (!wait_for_completion_timeout(&dcp->desktop->dpavctrl_ready,
					 msecs_to_jiffies(1000)))
		return -ETIMEDOUT;
	return 0;
}

/* The auxiliary endpoints of the panel's processor, started if advertised. */
static const struct {
	u32 endpoint;
	const char *name;
} dcp_desktop_panel_eps[] = {
	{ DPAV_CTRL_ENDPOINT, "DPAVCTRL" },
	{ EPIC25_ENDPOINT, "EPIC25" },
	{ DPSAC_ENDPOINT, "DPSAC" },
	{ DPDEV_ENDPOINT, "DPDEV" },
	{ DPAVSERV_ENDPOINT, "DPAVSERV" },
	{ AV_ENDPOINT, "AV" },
	{ DPTX_ENDPOINT, "DPTX" },
	{ AV_VIDEO_ENDPOINT, "AVVIDEO" },
	{ EPIC2C_ENDPOINT, "EPIC2C" },
	{ DPTX_HDCP_ENDPOINT, "DPTXHDCP" },
};

static void dcp_desktop_graph_skip(struct apple_dcp *dcp, u32 endpoint,
				   const char *name, const char *reason, int rc)
{
	dcp->desktop->graph_skipped |= BIT(endpoint - 0x20);
	if (rc)
		dev_warn(dcp->dev, "endpoint %#04x (%s) not started: %s (%d)\n",
			 endpoint, name, reason, rc);
	else
		dev_dbg(dcp->dev, "endpoint %#04x (%s) not started: %s\n",
			endpoint, name, reason);
}

/*
 * The external processors (T6041 dcpext): DPDEV, DPAVCTRL (all four
 * controller interfaces), DPSAC, AV and DPTXHDCP as advertised, then
 * with a DP PHY or a Type-C route iBoot, the DPTX port services on EPIC2C,
 * DPAVSERV for the EDID, EXPERT and EPIC25, and the DPTX connect of port 0.
 * A failure fails this processor's start; the panel is not affected.
 */
static int dcp_desktop_start_ext_ep(struct apple_dcp *dcp, u32 map, u32 endpoint,
				    const char *name)
{
	int ret;

	if (!(map & BIT(endpoint - 0x20))) {
		dcp_desktop_graph_skip(dcp, endpoint, name, "not advertised", 0);
		return 0;
	}
	ret = dcp_desktop_start_ep(dcp, endpoint, dcp_compact_aux_ops);
	if (ret)
		return dev_err_probe(dcp->dev, ret, "Failed to start %s endpoint\n",
				     name);
	dcp->desktop->graph_started |= BIT(endpoint - 0x20);
	return 0;
}

static int dcp_start_desktop_external(struct apple_dcp *dcp, u32 map)
{
	struct dcp_desktop_state *d = dcp->desktop;
	int ret, dptx_ret;

	ret = dcp_desktop_start_ext_ep(dcp, map, DPDEV_ENDPOINT, "DPDEV");
	if (ret)
		return ret;
	ret = dcp_desktop_start_dpavctrl(dcp);
	if (ret)
		return dev_err_probe(dcp->dev, ret,
				     "Failed to initialize DPAVCTRL endpoint\n");
	d->graph_started |= BIT(DPAV_CTRL_ENDPOINT - 0x20);
	ret = dcp_desktop_start_ext_ep(dcp, map, DPSAC_ENDPOINT, "DPSAC");
	if (ret)
		return ret;
	ret = dcp_desktop_start_ext_ep(dcp, map, AV_ENDPOINT, "AV");
	if (ret)
		return ret;
#if IS_ENABLED(CONFIG_DRM_APPLE_AUDIO)
	if (hdmi_audio && (map & BIT(AV_AUDIO_ENDPOINT_DESKTOP - 0x20))) {
		ret = avep_init(dcp);
		if (ret)
			dcp_desktop_graph_skip(dcp, AV_AUDIO_ENDPOINT_DESKTOP,
					       "AUDIO", "audio init failed", ret);
		else if (dcp->avep)
			d->graph_started |= BIT(AV_AUDIO_ENDPOINT_DESKTOP - 0x20);
	}
#endif
#if IS_ENABLED(CONFIG_DRM_APPLE_CEC)
	if (IS_ERR_OR_NULL(dcp->avep) &&
	    dcp->fixed_connector_type == DRM_MODE_CONNECTOR_HDMIA &&
	    (map & BIT(AV_AUDIO_ENDPOINT_DESKTOP - 0x20))) {
		ret = dcp_cec_init_avep(dcp);
		if (ret)
			dcp_desktop_graph_skip(dcp, AV_AUDIO_ENDPOINT_DESKTOP,
					       "CEC", "CEC init failed", ret);
		else if (dcp->avep)
			d->graph_started |= BIT(AV_AUDIO_ENDPOINT_DESKTOP - 0x20);
	}
	dcp_cec_register(dcp);
#endif
	ret = dcp_desktop_start_ext_ep(dcp, map, DPTX_HDCP_ENDPOINT,
				       "DPTXHDCP");
	if (ret)
		return ret;

	/*
	 * DCPAV service (dcpav-service-epic, HDR10 static metadata).  Without
	 * it a PQ link still works, only without mastering data.
	 */
	if (map & BIT(DPAVSERV_ENDPOINT_V2 - 0x20)) {
		ret = dcp_desktop_start_ep(dcp, DPAVSERV_ENDPOINT_V2,
					   dcp_ext_av_service_ops);
		if (ret)
			dcp_desktop_graph_skip(dcp, DPAVSERV_ENDPOINT_V2,
					       "DPAVSERV", "start failed", ret);
		else
			d->graph_started |= BIT(DPAVSERV_ENDPOINT_V2 - 0x20);
	}

	/* An idle Type-C pipeline has no PHY until a route is claimed. */
	if (!dcp->phy && !dcp->nr_typec_routes) {
		dev_warn(dcp->dev, "no DP PHY and no Type-C route: no display link\n");
		return 0;
	}

	ret = ibootep_init(dcp);
	if (ret)
		dev_warn(dcp->dev, "Failed to start IBOOT endpoint: %d\n", ret);

	/* The DPTX port services live on EPIC2C here. */
	dptx_ret = dptxep_init_desktop(dcp, EPIC2C_ENDPOINT);
	if (dptx_ret)
		dev_warn(dcp->dev, "Failed to start DPTX port services: %d\n",
			 dptx_ret);

	if (unstable_edid) {
		ret = dpavservep_init(dcp);
		if (ret)
			return dev_err_probe(dcp->dev, ret,
					     "Failed to start DPAVSERV endpoint\n");
	}
	ret = dcp_desktop_start_ext_ep(dcp, map, DCP_EXPERT_ENDPOINT, "EXPERT");
	if (ret)
		return ret;
	ret = dcp_desktop_start_ext_ep(dcp, map, EPIC25_ENDPOINT, "EPIC25");
	if (ret)
		return ret;

	/*
	 * A Type-C route powers the PHY and selects the crossbar when it is
	 * claimed; until then there is no link to bring up.
	 */
	if (!dptx_ret && dptx_service_available(&dcp->dptxport[0]) &&
	    (dcp->fixed_phy || dcp->active_typec_route)) {
		ret = dcp_dptx_connect(dcp, 0);
		if (ret)
			dev_info(dcp->dev, "no DPTX link at startup: %d\n", ret);
	}
	return 0;
}

static int dcp_start_desktop(struct apple_dcp *dcp)
{
	struct dcp_desktop_state *d = dcp->desktop;
	u32 map = 0;
	int i, ep, ret;

	if (IS_ERR_OR_NULL(dcp->rtk))
		return -ENODEV;

	ret = apple_rtkit_wake(dcp->rtk);
	if (ret)
		return dev_err_probe(dcp->dev, ret, "Failed to boot RTKit: %d\n",
				     ret);

	for (ep = 0x20; ep < 0x40; ep++)
		if (apple_rtkit_has_endpoint(dcp->rtk, ep))
			map |= BIT(ep - 0x20);
	dev_dbg(dcp->dev, "firmware endpoints 0x20+: %#010x\n", map);

	ret = systemep_init(dcp);
	if (ret)
		dev_warn(dcp->dev, "Failed to start system endpoint: %d\n", ret);

	/*
	 * The IOMFB transport starts before the auxiliary endpoints; its
	 * shared memory is bound only after them (iomfb_start_rtkit()).
	 */
	ret = apple_rtkit_start_ep(dcp->rtk, IOMFB_ENDPOINT);
	if (ret)
		return dev_err_probe(dcp->dev, ret,
				     "Failed to start IOMFB transport endpoint\n");

	if (dcp_desktop_external(dcp)) {
		ret = dcp_start_desktop_external(dcp, map);
		if (ret)
			return ret;
		goto start_iomfb;
	}

	for (i = 0; i < ARRAY_SIZE(dcp_desktop_panel_eps); i++) {
		u32 endpoint = dcp_desktop_panel_eps[i].endpoint;
		const char *name = dcp_desktop_panel_eps[i].name;

		if (!(map & BIT(endpoint - 0x20))) {
			dcp_desktop_graph_skip(dcp, endpoint, name, "not advertised", 0);
			continue;
		}

		if (endpoint == DPAV_CTRL_ENDPOINT)
			ret = dcp_desktop_start_dpavctrl(dcp);
		else
			ret = dcp_desktop_start_ep(dcp, endpoint,
						   dcp_compact_aux_ops);
		if (ret) {
			dcp_desktop_graph_skip(dcp, endpoint, name, "start failed", ret);
			continue;
		}
		d->graph_started |= BIT(endpoint - 0x20);
	}
start_iomfb:
	dev_info(dcp->dev, "endpoints started %#010x, skipped %#010x\n",
		 d->graph_started, d->graph_skipped);

	ret = iomfb_start_rtkit(dcp);
	if (ret)
		dev_err(dcp->dev, "Failed to start IOMFB endpoint: %d\n", ret);
	return ret;
	}
static int ext26_aux_call(struct apple_epic_service *service, u16 group, u32 command,
			 const void *data, size_t size, void *reply, size_t room)
{
	memset(reply, 0, room);
	memcpy(reply, data, min(size, room));
	if (room >= sizeof(u32))
		put_unaligned_le32(0, reply);
	return 0;
}

static const struct apple_epic_service_ops ext26_aux_ops[] = {
	{ .name = "native26-observer", .call_v2 = ext26_aux_call }, {}
};

void dcp_ext26_open_services(struct apple_dcp *dcp)
{
	struct apple_dcp_afkep *eps[] = { dcp->systemep, dcp->ibootep,
		dcp->dptx_controller_ep, dcp->ext26_aux[0], dcp->dcpavservep,
		dcp->ext26_aux[1], dcp->dptxep, dcp->ext26_aux[2] };
	unsigned int i;

	WRITE_ONCE(dcp->ext26_services_open, true);
	for (i = 0; i < ARRAY_SIZE(eps); i++)
		if (!IS_ERR_OR_NULL(eps[i]))
			afk_service_retry(eps[i]);
}

static int dcp_ext26_start_services(struct apple_dcp *dcp)
{
	static const u8 auxiliary[] = { 0x27, 0x29, 0x2c };
	unsigned int i;
	int ret;

	ret = iomfb_start_rtkit(dcp);
	if (ret)
		return ret;
	if (!wait_for_completion_timeout(&dcp->ext26_link_ready, msecs_to_jiffies(5000)))
		return dev_err_probe(dcp->dev, -ETIMEDOUT, "native26 DCPLink readiness timed out\n");
	if (READ_ONCE(dcp->crashed))
		return -EIO;
	ret = systemep_init(dcp);
	if (!ret)
		ret = ibootep_init(dcp);
	if (!ret)
		ret = dptx_controller_init(dcp);
	for (i = 0; !ret && i < ARRAY_SIZE(auxiliary); i++) {
		struct apple_dcp_afkep *ep;

		if (i == 1) {
			ret = dpavservep_init(dcp);
			if (ret)
				break;
		}
		if (i == 2) {
			ret = dptxep_init(dcp);
			if (ret)
				break;
		}
		ep = afk_init(dcp, auxiliary[i], ext26_aux_ops);
		if (IS_ERR(ep))
			return PTR_ERR(ep);
		ep->match_epic_name = false;
		dcp->ext26_aux[i] = ep;
		ret = afk_start(ep);
	}
	if (ret)
		return dev_err_probe(dcp->dev, ret, "native26 AFK startup failed\n");
	dev_dbg(dcp->dev, "native26 AFK ready: 20 23 24 27 28 29 2a 2c; starting A401\n");
	iomfb_ext26_start(dcp);
	return 0;
}

/*
 * Where a firmware-27 external processor's DPTX services are, from the
 * endpoints its firmware advertises. The 27.2 dcpext beside an M2 or M3
 * internal DCP (J413, J615) advertises 0x20-0x2c, so both DPTX endpoints,
 * but announces nothing on DPTX_ENDPOINT_V2: it serves AppleDCPDPTXController
 * on DPTX_CONTROLLER_ENDPOINT and AppleDCPDPTXRemotePort on DPTX_ENDPOINT,
 * the layout macOS 27.2 binds on T8142's dcpext. So a dcpext on firmware 27
 * whose firmware advertises both of those gets the controller and its ports
 * there.
 *
 * A primary DCP can also serve external ports when the device tree connects
 * Type-C display routes to it.
 *
 * Decided here, not at probe: RTKit is woken at bind, and its endpoint map is
 * known only from then on. Hardware data that names an endpoint keeps it:
 * T8142's dcpext (the same layout), and the T6050 and firmware-27 T6041
 * dcpexts, whose ports have been opened on DPTX_ENDPOINT_V2 so far.
 */
static void dcp_v27_dptx_layout(struct apple_dcp *dcp)
{
	if (dcp->fw_compat != DCP_FIRMWARE_V_27_0 ||
	    (!dcp->dcpext && !dcp->nr_typec_routes) || dcp->hw.dptx_endpoint)
		return;
	if (!apple_rtkit_has_endpoint(dcp->rtk, DPTX_CONTROLLER_ENDPOINT) ||
	    !apple_rtkit_has_endpoint(dcp->rtk, DPTX_ENDPOINT))
		return;
	dcp->hw.dptx_endpoint = DPTX_ENDPOINT;
	dcp->hw.dptx_controller = true;
	dev_info(dcp->dev, "firmware 27: DPTX controller on %#x, ports on %#x (advertised)\n",
		 DPTX_CONTROLLER_ENDPOINT, DPTX_ENDPOINT);
}

int dcp_start(struct platform_device *pdev)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);
	int ret;

	if (iomfb_is_m4(dcp)) {
		iomfb_m4_configure_backlight(dcp);
		return iomfb_m4_health(dcp);
	}


	/* Even if nothing starts, dcp_wait_ready() must find it initialised. */
	init_completion(&dcp->start_done);
	mutex_init(&dcp->s2r_dart_lock);
	init_completion(&dcp->s2r_dart_done);
	if (dcp->fw_compat == DCP_FIRMWARE_V_26_6)
		return iomfb_v26_6_start(dcp);
	if (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP)
		return dcp_start_desktop(dcp);
	init_completion(&dcp->typec_display_ready);

	/*
	 * The T6030 firmware session is adopted for the internal panel.
	 * Open DPTX on that same RTKit only when the firmware advertised it.
	 */
	if (dcp->fw_compat == DCP_FIRMWARE_V_14_7) {
		if (dcp->external) {
			/* A native pipe is usable now; its firmware starts on first use. */
			if (dcp->external_native)
				dcp->active = true;
			complete(&dcp->start_done);
			return 0;
		}
		ret = iomfb_v14_7_start(dcp);
		if (ret)
			return ret;
		return 0;
	}

	if (IS_ERR_OR_NULL(dcp->rtk))
		return -ENODEV;
	if (dcp_is_ext26(dcp))
		return dcp_ext26_start_services(dcp);
	dcp_v27_dptx_layout(dcp);

	/* Make the H17P allocator available before external service discovery. */
	if (dcp->hw.iomfb_method_profile == DCP_IOMFB_METHODS_H17P_EXTERNAL) {
		ret = apple_rtkit_start_ep(dcp->rtk, REMOTE_ALLOC_ENDPOINT);
		if (ret)
			return dev_err_probe(dcp->dev, ret, "Failed to start remote allocator\n");
	}

	/* start RTKit endpoints */
	ret = systemep_init(dcp);
	if (ret)
		dev_warn(dcp->dev, "Failed to start system endpoint: %d\n", ret);

	if (unstable_edid && !dcp_has_panel(dcp)) {
		ret = dpavservep_init(dcp);
		if (ret)
			dev_warn(dcp->dev, "Failed to start DPAVSERV endpoint: %d",
				 ret);
	}

	if ((dcp->phy || dcp_is_ext26(dcp) || (dcp->fw_compat == DCP_FIRMWARE_V_27_0 &&
			  dcp->hw.num_dptx_ports)) &&
	    dcp->fw_compat >= DCP_FIRMWARE_V_13_5) {
		ret = ibootep_init(dcp);
		if (ret)
			dev_warn(dcp->dev, "Failed to start IBOOT endpoint: %d\n",
				 ret);

		if (dcp->hw.iomfb_method_profile ==
		    DCP_IOMFB_METHODS_H17P_EXTERNAL || dcp_is_ext26(dcp) ||
		    dcp->hw.dptx_controller) {
			ret = dptx_controller_init(dcp);
			if (ret)
				return dev_err_probe(dcp->dev, ret,
						     "Failed to start DPTX controller\n");
		}

		ret = dptxep_init(dcp);
		if (ret) {
			dev_warn(dcp->dev, "Failed to start DPTX endpoint: %d\n",
				 ret);
		} else if (dcp->rtkit_adopted &&
			   dptx_service_available(&dcp->dptxport[0])) {
			/*
			 * The boot stage that handed this DCP over left the
			 * port's display up on a link it trained. Release it,
			 * so that the next connect trains the link and reads
			 * the sink again: until then the firmware only has its
			 * default modes and no EDID. Its HPD goes low as well;
			 * dcp_dptx_connect() raises it again after the link wait,
			 * so that the firmware sees the display plugged.
			 */
			ret = dptxport_set_hpd(dcp->dptxport[0].service, false);
			if (!ret)
				ret = dptxport_release_display(dcp->dptxport[0].service);
			if (ret)
				dev_warn(dcp->dev, "adopted DPTX display not released: %d\n",
					 ret);
			ret = 0;
#ifdef DCP_DPTX_DISCONNECT_ON_INIT
		/*
		 * This disconnect / connect cycle on init is only necessary
		 * when using dcp0 on j473, j474s and presumedly j475c.
		 * Since dcp0 is not used at the moment let's avoid this
		 * since it is possibly the cause for startup issues.
		 */
		} else if (dptx_service_available(&dcp->dptxport[0])) {
			bool connected;
			/* force disconnect on start - necessary if the display
			 * is already up from m1n1
			 */
			dptxport_set_hpd(dcp->dptxport[0].service, false);
			dptxport_release_display(dcp->dptxport[0].service);
			usleep_range(10 * USEC_PER_MSEC, 25 * USEC_PER_MSEC);

			connected = gpiod_get_value_cansleep(dcp->hdmi_hpd);
			dev_info(dcp->dev, "%s: DP2HDMI HPD connected:%d\n", __func__, connected);

			// necessary on j473/j474 but not on j314c
			if (connected)
				dcp_dptx_connect(dcp, 0);
#endif
		}
	} else if (dcp->phy) {
		dev_warn(dcp->dev, "OS firmware incompatible with dptxport EP\n");
	}
	ret = iomfb_start_rtkit(dcp);
	if (ret) {
		dev_err(dcp->dev, "Failed to start IOMFB endpoint: %d\n", ret);
		return ret;
	}

	/* On the board they have run on; elsewhere these endpoints are not started, as before. */
	if (dcp->v27_j714s && !dcp->external && dcp_has_panel(dcp)) {
		ret = panelavep_init(dcp);
		if (ret)
			dev_warn(dcp->dev, "panel AV and DP services not started: %d\n", ret);
		ret = 0;
	}

#if IS_ENABLED(CONFIG_DRM_APPLE_AUDIO)
	if (hdmi_audio && !dcp_is_ext26(dcp)) {
		ret = avep_init(dcp);
		if (ret)
			dev_warn(dcp->dev, "Failed to start AV endpoint: %d", ret);
		ret = 0;
	}
#endif
#if IS_ENABLED(CONFIG_DRM_APPLE_CEC)
	if (!dcp_is_ext26(dcp) && !dcp->external_native) {
		if (IS_ERR_OR_NULL(dcp->avep)) {
			ret = dcp_cec_init_avep(dcp);
			if (ret)
				dev_warn(dcp->dev, "Failed to start AV CEC endpoint: %d\n", ret);
			ret = 0;
		}
		dcp_cec_register(dcp);
	}
#endif

	return ret;
}

/*
 * A native T6030 external processor: its DP/HDMI audio endpoint (EP 0x29)
 * unless hdmi_audio is off, as the other DCPs start it, for a
 * processor whose port@0 links an audio device; once per session, and after
 * the first display's EDID was read: with the endpoint's interfaces
 * published, an EDID copy (dcpavserv_copy_edid()) has the firmware rebuild
 * them and re-plug the sink, so the endpoint starts only once the first
 * EDID is cached.
 */
static void dcp_external_audio_work(struct work_struct *work)
{
	struct apple_dcp *dcp = container_of(work, struct apple_dcp, external_audio_work);

	/* Queued after an EDID came through the running session: RTKit is up. */
	if (!IS_ENABLED(CONFIG_DRM_APPLE_AUDIO) || !hdmi_audio || !dcp->external_native ||
	    dcp->external_audio_started || READ_ONCE(dcp->crashed) || !dcp->rtk)
		return;
	dcp->external_audio_started = true;
	if (!apple_rtkit_has_endpoint(dcp->rtk, AV_ENDPOINT)) {
		dev_info(dcp->dev, "no AV audio endpoint\n");
		return;
	}
#if IS_ENABLED(CONFIG_DRM_APPLE_AUDIO)
	{
		int ret = avep_init(dcp);

		if (ret)
			dev_warn(dcp->dev, "AV audio endpoint not started: %d\n", ret);
	}
#endif
}

void dcp_external_audio_start(struct apple_dcp *dcp)
{
	if (!dcp->external_native || dcp->external_audio_started)
		return;
	queue_work(system_freezable_wq, &dcp->external_audio_work);
}

/* Probe: the audio work, disabled until a native external pipe's bind. */
static void dcp_external_audio_init(struct apple_dcp *dcp)
{
	INIT_WORK(&dcp->external_audio_work, dcp_external_audio_work);
	/*
	 * A native external pipe's bind enables it (its first EDID queues
	 * it, through the connector); unbind and suspend disable it again.
	 */
	disable_work(&dcp->external_audio_work);
}

static void _dcp_poweroff(struct apple_dcp *dcp)
{
	switch (dcp->fw_compat) {
	case DCP_FIRMWARE_V_12_3:
		iomfb_poweroff_v12_3(dcp);
		break;
	case DCP_FIRMWARE_V_13_5:
		iomfb_poweroff_v13_3(dcp);
		break;
	case DCP_FIRMWARE_V_14_7_TEMPLATE:
		iomfb_poweroff_v14_7_0(dcp);
		break;
	case DCP_FIRMWARE_V_26_6_DESKTOP:
		iomfb_poweroff_v26_6_desktop(dcp);
		if (dcp->edr_hm)
			dcp->edr_restart = true;
		break;
	case DCP_FIRMWARE_V_26_6:
		iomfb_v26_6_poweroff(dcp);
		break;
	case DCP_FIRMWARE_V_14_7:
		iomfb_v14_7_poweroff(dcp);
		break;
	case DCP_FIRMWARE_H17P:
		iomfb_poweroff_h17p(dcp);
		break;
	case DCP_FIRMWARE_V_27_0:
		iomfb_poweroff_v27(dcp);
		if (dcp->edr_hm)
			dcp->edr_restart = true;
		WRITE_ONCE(dcp->edr_ramping, false);
		cancel_delayed_work(&dcp->iomfb.edr_tick);
		break;
	default:
		WARN_ONCE(true, "Unexpected firmware version: %u\n", dcp->fw_compat);
		break;
	}
	/* The link set up again starts without HDR10 metadata. */
	scoped_guard(spinlock_irqsave, &dcp->hdr.lock) {
		dcp->active_color.score = -1;
		dcp->output_pq = false;
		dcp->output_hdr = false;
	}
	dcp_hdr_metadata_forget(dcp);
}

static void dcp_resume_enable_irq(void *ctx)
{
	struct apple_dcp *dcp = ctx;

	enable_irq(dcp->hdmi_hpd_irq);
}

static void dcp_resume_sample(void *ctx)
{
	dcp_fabric_hdmi_resume(ctx);
}

static const struct dcp_fabric_resume_ops dcp_resume_ops = {
	.enable_irq = dcp_resume_enable_irq,
	.sample = dcp_resume_sample,
};

/*
 * Sample fixed-HDMI HPD and reconnect DPTX port 0 (or power off / report
 * unplug when no sink is present). Shared by initial bring-up and deep sleep
 * recovery.
 */
static void dcp_fixed_hdmi_reconnect(struct apple_dcp *dcp, bool poweroff_unplugged)
{
	bool connected;
	int ret;

	if (dcp_is_typec_output(dcp) || !dcp->hdmi_hpd ||
	    READ_ONCE(dcp->active_typec_route))
		return;

	/* Check HPD before enabling the edge-triggered IRQ. */
	connected = gpiod_get_value_cansleep(dcp->hdmi_hpd);
	dev_info(dcp->dev, "%s: DP2HDMI HPD connected:%d\n", __func__, connected);

	if (connected && !READ_ONCE(dcp->hdmi_yielded)) {
		ret = dcp_dptx_connect(dcp, 0);
		if (ret)
			dev_warn(dcp->dev, "HDMI DPTX connect failed: %d\n", ret);
	} else if (!connected) {
		if (poweroff_unplugged)
			_dcp_poweroff(dcp);
		else if (dcp->connector)
			disconnected_hpd_event(dcp->connector);
	}
}

static int dcp_enable_dp2hdmi_hpd(struct apple_dcp *dcp)
{
	if (dcp_is_typec_output(dcp)) {
		if (READ_ONCE(dcp->typec_cable_connected))
			dcp_dptx_connect(dcp, 0);
	} else {
		dcp_fixed_hdmi_reconnect(dcp, true);
	}

	if (dcp->hdmi_hpd_irq)
		dcp_fabric_run_resume(&dcp_resume_ops, dcp);

	return 0;
}

int dcp_wait_ready(struct platform_device *pdev, u64 timeout)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);
	int ret;

	if (iomfb_is_m4(dcp))
		return iomfb_m4_health(dcp);

	if (dcp->crashed)
		return -ENODEV;
	if (dcp->active)
		return dcp_enable_dp2hdmi_hpd(dcp);
	if (timeout <= 0)
		return -ETIMEDOUT;

	ret = wait_for_completion_timeout(&dcp->start_done, timeout);
	if (ret < 0)
		return ret;

	if (dcp->crashed)
		return -ENODEV;

	if (dcp->active)
		dcp_enable_dp2hdmi_hpd(dcp);

	return dcp->active ? 0 : -ETIMEDOUT;
}

static void __maybe_unused dcp_sleep(struct apple_dcp *dcp)
{
	switch (dcp->fw_compat) {
	case DCP_FIRMWARE_V_12_3:
		iomfb_sleep_v12_3(dcp);
		break;
	case DCP_FIRMWARE_V_13_5:
		iomfb_sleep_v13_3(dcp);
		break;
	case DCP_FIRMWARE_V_14_7_TEMPLATE:
		iomfb_sleep_v14_7_0(dcp);
		break;
	case DCP_FIRMWARE_V_26_6_DESKTOP:
		iomfb_sleep_v26_6_desktop(dcp);
		break;
	case DCP_FIRMWARE_V_26_6:
		iomfb_v26_6_poweroff(dcp);
		break;
	case DCP_FIRMWARE_V_14_7:
		iomfb_v14_7_poweroff(dcp);
		break;
	case DCP_FIRMWARE_H17P:
		iomfb_sleep_h17p(dcp);
		break;
	case DCP_FIRMWARE_V_27_0:
		iomfb_sleep_v27(dcp);
		break;
	default:
		WARN_ONCE(true, "Unexpected firmware version: %u\n", dcp->fw_compat);
		break;
	}
}

#define DCP_BL_FALLBACK_DELAY msecs_to_jiffies(2000)

/*
 * H17G (M5) internal panel: a pipe stop never comes back (see
 * iomfb_blank_h17p()), so DPMS blanks the panel and keeps the pipe running.
 */
static bool dcp_h17g_panel(struct apple_dcp *dcp)
{
	return dcp->fw_compat == DCP_FIRMWARE_H17P &&
	       dcp->hw.iomfb_method_profile == DCP_IOMFB_METHODS_H17G &&
	       dcp->connector_type == DRM_MODE_CONNECTOR_eDP &&
	       dcp_has_panel(dcp);
}

static void dcp_dpms_power_off(struct apple_dcp *dcp);
static void dcp_dpms_power_on(struct apple_dcp *dcp);
static void dcp_s2r_prewarm_work(struct work_struct *work);
static void dcp_s2r_prewarm_off_work(struct work_struct *work);

static bool dcp_uses_soft_dpms(struct apple_dcp *dcp)
{
	/* The 14.7 panel has its own known-level blank and restore hooks. */
	return (!iomfb_v14_7_panel_nits(dcp) &&
		dcp_backlight_active(dcp) && dcp_has_panel(dcp)) ||
	       ((dcp->fw_compat == DCP_FIRMWARE_H17P || dcp->fw_compat == DCP_FIRMWARE_V_27_0) &&
		dcp->hw.iomfb_method_profile != DCP_IOMFB_METHODS_H17G &&
		dcp->connector_type == DRM_MODE_CONNECTOR_eDP);
}

int dcp_typec_prepare_route(struct apple_dcp *dcp)
{
	u64 generation;
	unsigned long ready;
	int ret;

	if (!dcp_crtc_needs_route_start(dcp))
		return 0;
	scoped_guard(mutex, &dcp->hpd_mutex)
		generation = dcp->typec_generation;
	ret = dcp_dptx_connect(dcp, 0);
	if (ret)
		return ret;
	ready = wait_for_completion_timeout(&dcp->typec_iomfb_hpd_ready,
					    msecs_to_jiffies(3000));
	guard(mutex)(&dcp->hpd_mutex);
	if (generation != dcp->typec_generation || !dcp->typec_cable_connected)
		return -ESTALE;
	return ready ? 0 : -ETIMEDOUT;
}

/*
 * Set once the boot loader's panel has been power-cycled.  The framebuffer
 * node outlives the handover, so a later bind must not take it again; a bind
 * that fails before the cycle leaves it for the retry.
 */
static bool dcp_panel_handover_taken;

/*
 * J313 on DCP 13.5 finds its panel already on from the boot loader
 * (set_device_enabled 1 -> 1), so the first power-on only sets a mode:
 * the firmware never powers up its video interface or LTM block and
 * logs that it could not find the Backlight service.  It then takes
 * the levels Linux swaps in and reports them back, but the panel stays
 * at the boot level until a DPMS cycle.  Give it that cycle once, as
 * dcp_poweroff() runs it for an internal panel.
 */
static void dcp_cycle_handed_over_panel(struct apple_dcp *dcp)
{
	if (!dcp->panel_cold_poweron)
		return;

	dcp->panel_cold_poweron = false;
	dcp_panel_handover_taken = true;
	dev_info(dcp->dev, "power-cycling the panel handed over by the boot loader\n");
	cancel_delayed_work(&dcp->swap_watchdog_wq);
	if (dcp->avep)
		av_service_disconnect(dcp);
	_dcp_poweroff(dcp);
}

void dcp_poweron(struct platform_device *pdev)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);
	bool wait_for_typec_hpd = false;
	unsigned long remaining;
	int ret;

	/* The takeover trial powered it on before the eviction. */
	if (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP &&
	    dcp->desktop->trial_powered) {
		dcp->desktop->trial_powered = false;
		return;
	}
	if (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP)
		dcp->desktop->ext_pipe_off = false;

	if (iomfb_is_m4(dcp)) {
		ret = dcp_backlight_dpms(dcp, true);
		if (ret)
			dev_warn(dcp->dev, "panel brightness restore failed: %d\n", ret);
		return;
	}


	if (dcp_is_ext26(dcp))
		flush_work(&dcp->ext26_blank_work);
	if (dcp_is_retained_external(dcp)) {
		cancel_delayed_work_sync(&dcp->typec_reconnect_wq);
		cancel_delayed_work_sync(&dcp->placeholder_edid_wq);
		cancel_work_sync(&dcp->external_stop_work);
		cancel_delayed_work_sync(&dcp->external_stop_retry_wq);
		guard(mutex)(&dcp->external_lock);
		ret = dcp_external_start_locked(dcp);
		if (!ret)
			dcp->external_crtc_generation = dcp->external_generation;
		else
			dev_err(dcp->dev, "external display activation failed: %d\n", ret);
		return;
	}

	if (dcp_uses_soft_dpms(dcp)) {
		dcp_dpms_power_on(dcp);
		if ((dcp->fw_compat == DCP_FIRMWARE_H17P || dcp->fw_compat == DCP_FIRMWARE_V_27_0) &&
		    dcp->hw.iomfb_method_profile != DCP_IOMFB_METHODS_H17G &&
		    !READ_ONCE(dcp->pipe_enabled_h17p)) {
			if (dcp->fw_compat == DCP_FIRMWARE_V_27_0)
				iomfb_poweron_v27(dcp);
			else
				iomfb_poweron_h17p(dcp);
			if (!READ_ONCE(dcp->pipe_enabled_h17p)) {
				dev_err(dcp->dev, "initial display pipe enable failed\n");
				WRITE_ONCE(dcp->crashed, true);
				return;
			}
		}
		/*
		 * The powerlog takeover report normally precedes this. A pipe adopted already
		 * running (J716c) gets none either: without a level, a panel the firmware turned
		 * off for a sleep could not be lit again.
		 */
		if (dcp_has_panel(dcp) && !dcp_backlight_active(dcp))
			queue_delayed_work(system_freezable_wq, &dcp->bl_fallback_wq,
					   DCP_BL_FALLBACK_DELAY);
		/* The loader report or fallback may initialize the policy later. */
		if (!dcp_backlight_active(dcp))
			return;
		ret = dcp_backlight_dpms(dcp, true);
		if (ret)
			dev_warn(dcp->dev, "backlight restore unavailable: %d\n", ret);
		return;
	}

	if (dcp_h17g_panel(dcp)) {
		/* The pipe never stopped; the next swap restores the level. */
		dcp->brightness.update = true;
		return;
	}

	if (dcp_is_typec_output(dcp)) {
		/* This CRTC now owns the current Type-C display session. */
		scoped_guard(mutex, &dcp->hpd_mutex)
			dcp->crtc_unplugs = dcp->typec_unplugs;
		wait_for_typec_hpd = READ_ONCE(dcp->typec_crtc_off) &&
				    READ_ONCE(dcp->typec_cable_connected);
		WRITE_ONCE(dcp->typec_crtc_off, false);
		WRITE_ONCE(dcp->typec_follow_start, false);
		/*
		 * A DPMS wake retrains the link like a replug: give it a fresh
		 * relink budget. No relink runs while the CRTC was off.
		 */
		if (wait_for_typec_hpd) {
			unsigned long flags;

			spin_lock_irqsave(&dcp->relink_lock, flags);
			dcp_relink_wake(&dcp->relink,
					READ_ONCE(dcp->typec_generation), jiffies);
			spin_unlock_irqrestore(&dcp->relink_lock, flags);
		} else if (READ_ONCE(dcp->typec_cable_connected)) {
			unsigned long flags;

			/*
			 * The first enable for a sink that was attached while the
			 * outputs were off: DCP trains its link only now. Time the
			 * relink window from here, keeping the attachment's retries.
			 */
			spin_lock_irqsave(&dcp->relink_lock, flags);
			dcp_relink_link_up(&dcp->relink,
					   READ_ONCE(dcp->typec_generation), jiffies);
			spin_unlock_irqrestore(&dcp->relink_lock, flags);
		}

		/*
		 * A Type-C CRTC disable releases its DPTX session. Re-establish it
		 * synchronously before IOMFB is powered back on.
		 */
		if (READ_ONCE(dcp->typec_cable_connected)) {
			cancel_delayed_work(&dcp->typec_reconnect_wq);
			dcp->typec_reconnect_tries = 0;
			/* the modeset of this commit follows, see dcpep_cb_hotplug() */
			WRITE_ONCE(dcp->typec_poweron_hpd, true);
			ret = dcp_dptx_connect(dcp, 0);
			if (ret)
				dcp_queue_typec_reconnect(dcp, DPTX_RECONNECT_DELAY);
			else if (wait_for_typec_hpd) {
				remaining = wait_for_completion_timeout(
					&dcp->typec_iomfb_hpd_ready,
					msecs_to_jiffies(3000));
				if (!remaining)
					dev_warn(dcp->dev,
						 "Type-C IOMFB hotplug not ready on wake\n");
			}
			WRITE_ONCE(dcp->typec_poweron_hpd, false);
		}
	} else if (dcp->hdmi_hpd) {
		bool connected = gpiod_get_value_cansleep(dcp->hdmi_hpd);
		dev_info(dcp->dev, "%s: DP2HDMI HPD connected:%d\n", __func__, connected);

		/* A yielded hybrid is about to take a Type-C display. */
		if (connected && !READ_ONCE(dcp->hdmi_yielded))
			dcp_dptx_connect(dcp, 0);
	}

	dcp_cycle_handed_over_panel(dcp);

	switch (dcp->fw_compat) {
	case DCP_FIRMWARE_V_12_3:
		iomfb_poweron_v12_3(dcp);
		break;
	case DCP_FIRMWARE_V_13_5:
		iomfb_poweron_v13_3(dcp);
		break;
	case DCP_FIRMWARE_V_14_7_TEMPLATE:
		iomfb_poweron_v14_7_0(dcp);
		break;
	case DCP_FIRMWARE_V_26_6_DESKTOP:
		iomfb_poweron_v26_6_desktop(dcp);
		break;
	case DCP_FIRMWARE_V_26_6:
		iomfb_v26_6_poweron(dcp);
		break;
	case DCP_FIRMWARE_V_14_7:
		iomfb_v14_7_poweron(dcp);
		break;
	case DCP_FIRMWARE_H17P:
		iomfb_poweron_h17p(dcp);
		break;
	case DCP_FIRMWARE_V_27_0:
		iomfb_poweron_v27(dcp);
		break;
	default:
		WARN_ONCE(true, "Unexpected firmware version: %u\n", dcp->fw_compat);
		break;
	}
	if (dcp->avep)
		av_service_connect(dcp);
}

/* Same-CRTC helper dependencies order this token refresh before later disables. */
void dcp_external_recover(struct platform_device *pdev)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);

	if (dcp_is_retained_external(dcp))
		dcp_poweron(pdev);
}

void dcp_poweroff(struct platform_device *pdev)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);
	bool display_gone = false;
	int ret;

	if (iomfb_is_m4(dcp)) {
		ret = dcp_backlight_dpms(dcp, false);
		if (!ret)
			ret = iomfb_m4_blank(dcp);
		if (ret)
			dev_warn(dcp->dev, "panel blank failed: %d\n", ret);
		return;
	}


	if (dcp_is_ext26(dcp)) {
		if (!READ_ONCE(dcp->ext26_pm_preparing) && !READ_ONCE(dcp->external_stopped))
			queue_work(system_unbound_wq, &dcp->ext26_blank_work);
		return;
	}
	if (dcp_is_retained_external(dcp)) {
		cancel_delayed_work_sync(&dcp->typec_reconnect_wq);
		cancel_delayed_work_sync(&dcp->placeholder_edid_wq);
		guard(mutex)(&dcp->external_lock);
		ret = dcp_external_stop_locked(dcp, dcp->external_crtc_generation);
		if (ret && !dcp->external_stop_deferred)
			dev_err(dcp->dev, "external display stop failed: %d\n", ret);
		dcp_external_crtc_released(dcp);
		return;
	}

	cancel_delayed_work(&dcp->swap_watchdog_wq);

	/*
	 * Internal H17P DPMS is a brightness present, never a pipe stop. With hw.s2r the
	 * display then powers off as well, after the backlight.
	 */
	if (dcp_uses_soft_dpms(dcp)) {
		ret = dcp_backlight_dpms(dcp, false);
		if (ret)
			dev_warn(dcp->dev, "backlight blank unavailable: %d\n", ret);
		dcp_dpms_power_off(dcp);
		return;
	}

	if (dcp_h17g_panel(dcp)) {
		iomfb_blank_h17p(dcp);
		return;
	}

	if (dcp->avep)
		av_service_disconnect(dcp);

	/*
	 * The display this CRTC was powered on for has been unplugged since:
	 * its link went down with the cable (dcp_dptx_disconnect_oob()), and
	 * the desktop only now turns the CRTC off. By then the pipeline may
	 * already drive the next display, on this port or on another one that
	 * was waiting for it, and that connection is not the CRTC's to
	 * release: dropping its HPD makes the firmware report the new display
	 * inactive, and it stays dark.
	 *
	 * This applies to every Type-C output.  In particular, an M1/M2 dock can
	 * disappear and return while its old disconnect is still making the
	 * desktop turn the CRTC off.  Releasing the replacement session then
	 * leaves the dock in USB2-only mode with no later sink attention to
	 * trigger a relink.
	 */
	if (dcp_is_typec_output(dcp)) {
		scoped_guard(mutex, &dcp->hpd_mutex)
			display_gone = dcp->typec_unplugs != dcp->crtc_unplugs;
		if (display_gone) {
			dev_dbg(dcp->dev,
				"CRTC off after its display was unplugged: leaving the current connection alone\n");
			_dcp_poweroff(dcp);
			return;
		}
	}

	/*
	 * Powering a Type-C CRTC off drops DCP's synthetic HPD, and the firmware
	 * reports that as an unplug. The display is still attached: keep the
	 * connector connected (see dcpep_cb_hotplug()) and let dcp_poweron()
	 * re-establish the DPTX session. Recreating it here instead makes the
	 * display vanish and come back, and compositors light a returning
	 * display, so DPMS off never sticks. Cable removal is reported through
	 * the Type-C mux.
	 */
	if (dcp_is_typec_output(dcp)) {
		reinit_completion(&dcp->typec_iomfb_hpd_ready);
		if (READ_ONCE(dcp->typec_cable_connected))
			WRITE_ONCE(dcp->typec_crtc_off, true);
		/* dcp_poweron() reconnects the link on DPMS wake. */
		cancel_delayed_work(&dcp->typec_reconnect_wq);
	}

	_dcp_poweroff(dcp);

	if (dcp_is_typec_output(dcp)) {
		ret = 0;
		/* DCP owns a synthetic HPD for Type-C. Release it with the CRTC. */
		if (dptx_service_available(&dcp->dptxport[0]) && dcp->dptxport[0].connected) {
			ret = dptxport_set_hpd(dcp->dptxport[0].service, false);
			if (ret)
				dev_warn(dcp->dev,
					 "failed to deassert Type-C DPTX HPD: %d\n", ret);
			dcp_dptx_disconnect(dcp, 0);
		}
		/*
		 * A native external pipe whose display is no longer described
		 * (it went away during a hotplug bounce) is powered off by the
		 * desktop for good: with HPD still high, connect the link again
		 * so that the firmware describes the display anew.
		 */
		if (dcp->external_native && READ_ONCE(dcp->typec_cable_connected) &&
		    (ret || !dcp->connector || !READ_ONCE(dcp->connector->connected)))
			dcp_external_retry(dcp, ret ? "display link released with an HPD error" :
					   "display link released with no display described",
					   ret, 500);
		/* and the second tile's, which dcp_poweron() brings back too */
		if (READ_ONCE(dcp->split.active) && dcp->dptxport[1].enabled &&
		    dcp->dptxport[1].connected) {
			dptxport_set_hpd(dcp->dptxport[1].service, false);
			dcp_dptx_disconnect(dcp, 1);
		}
	} else if (dcp->hdmi_hpd) {
		bool connected = gpiod_get_value_cansleep(dcp->hdmi_hpd);
		if (!connected) {
			disconnected_hpd_event(dcp->connector);
			dcp_dptx_disconnect(dcp, 0);
		}
	}
}

/* Desktop 26.x: the DRM device exists now, register the panel backlight. */
void dcp_backlight_takeover_registered(struct platform_device *pdev)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);

	if (!dcp || dcp->fw_compat != DCP_FIRMWARE_V_26_6_DESKTOP ||
	    !dcp_has_panel(dcp) || !dcp->brightness.maximum)
		return;
	schedule_work(&dcp->bl_register_wq);
}

VISIBLE_IF_KUNIT void dcp_work_register_backlight(struct work_struct *work)
{
	int ret;
	struct apple_dcp *dcp;

	dcp = container_of(work, struct apple_dcp, bl_register_wq);

	mutex_lock(&dcp->bl_register_mutex);
	if (READ_ONCE(dcp->quiescing) || dcp->brightness.bl_dev)
		goto out_unlock;

	/* try to register backlight device, */
	ret = dcp_backlight_register(dcp);
	if (ret == -ENODATA)
		goto out_unlock;
	if (ret) {
		dev_err(dcp->dev, "Unable to register backlight device: %d\n", ret);
		/*
		 * The H17P policy encodes the panel ceiling into every present
		 * and keeps working without a class device; only older
		 * firmware stops sending brightness here.
		 */
		if (!dcp_backlight_active(dcp))
			dcp->brightness.maximum = 0;
	}

out_unlock:
	mutex_unlock(&dcp->bl_register_mutex);
}

static void dcp_work_update_backlight(struct work_struct *work)
{
	struct apple_dcp *dcp;

	dcp = container_of(work, struct apple_dcp, bl_update_wq);

	dcp_backlight_update(dcp);
}

/*
 * H17P never publishes the panel level, and the loader's level arrives only
 * as an optional powerlog report.  Without one, register the backlight at
 * the middle of the panel range.  That value is only reported: no level is
 * presented until userspace writes one, so the panel keeps the loader's
 * level.
 */
static void dcp_work_backlight_fallback(struct work_struct *work)
{
	struct apple_dcp *dcp = container_of(to_delayed_work(work),
					     struct apple_dcp, bl_fallback_wq);
	u32 nits = dcp->brightness.maximum / 2;
	int ret;

	if (READ_ONCE(dcp->quiescing) || READ_ONCE(dcp->crashed) ||
	    dcp_backlight_active(dcp))
		return;

	ret = iomfb_configure_backlight_h17p(dcp, dcp->brightness.maximum,
					     false, 0, true, nits);
	if (!ret)
		dev_info(dcp->dev,
			 "no loader brightness reported; backlight starts at %u nits without a panel change\n",
			 nits);
	else if (ret != -EBUSY)
		dev_warn(dcp->dev, "backlight registration failed: %d\n", ret);
}

/* Drop every framebuffer mirror before the fbdma domain goes away. */
static void dcp_fb_unmirror_all(struct apple_dcp *dcp)
{
	unsigned long index;
	void *entry;

	guard(mutex)(&dcp->fb_mirror_lock);
	if (dcp->fb_dom) {
		xa_for_each(&dcp->fb_mirrors, index, entry) {
			/* An object stays in fb_mirrors only while it is alive. */
			struct drm_gem_dma_object *obj = (void *)index;

			iommu_unmap(dcp->fb_dom, obj->dma_addr, xa_to_value(entry));
		}
	}
	xa_destroy(&dcp->fb_mirrors);
	WRITE_ONCE(dcp->fb_dom, NULL);
}

static void dcp_release_piodma_iommu_dev(struct apple_dcp *dcp)
{
	if (dcp->retain_dma) {
		WRITE_ONCE(dcp->quiescing, true);
		return;
	}
	dcp_fb_unmirror_all(dcp);
	if (dcp->fbdma)
		of_platform_device_destroy(&dcp->fbdma->dev, NULL);
	dcp->fbdma = NULL;
	if (dcp->piodma) {
		if (dcp->piodma_created)
			of_platform_device_destroy(&dcp->piodma->dev, NULL);
		else
			put_device(&dcp->piodma->dev);
	}
	dcp->piodma = NULL;
	dcp->iommu_dom = NULL;
	dcp->piodma_created = false;
}

/*
 * J615 dcpext: the external pipe reads framebuffers through its
 * own display DART, not the internal one the display subsystem's domain
 * covers. An "fbdma" child, on that DART's stream 0 with the display
 * subsystem's DVA window, gets a domain the framebuffers are mirrored into.
 * Without the node nothing changes. The display gate disables the node when
 * it shares that DART with the display subsystem instead, whose domain then
 * already maps every framebuffer there.
 */
static int dcp_create_fbdma_dev(struct apple_dcp *dcp)
{
	struct device_node *node __free(device_node) = NULL;
	struct iommu_domain *dom;
	int ret;

	if (!dcp->ext_failsafe || dcp->fbdma)
		return 0;
	node = of_get_available_child_by_name(dcp->dev->of_node, "fbdma");
	if (!node)
		return 0;
	dcp->fbdma = of_platform_device_create(node, NULL, dcp->dev);
	if (!dcp->fbdma)
		return dev_err_probe(dcp->dev, -ENODEV, "fbdma: could not create %pOF\n", node);
	ret = dma_set_mask_and_coherent(&dcp->fbdma->dev, DMA_BIT_MASK(42));
	if (!ret)
		ret = of_dma_configure(&dcp->fbdma->dev, node, true);
	dom = ret ? NULL : iommu_get_domain_for_dev(&dcp->fbdma->dev);
	if (IS_ERR_OR_NULL(dom)) {
		ret = ret ?: PTR_ERR_OR_ZERO(dom) ?: -ENODEV;
		of_platform_device_destroy(&dcp->fbdma->dev, NULL);
		dcp->fbdma = NULL;
		return dev_err_probe(dcp->dev, ret, "fbdma: no IOMMU domain\n");
	}
	scoped_guard(mutex, &dcp->fb_mirror_lock)
		WRITE_ONCE(dcp->fb_dom, dom);
	dev_info(dcp->dev, "fbdma: framebuffers mirrored through %pOF\n", node);
	return 0;
}

/*
 * Map the pages behind [@iova, @iova + @size) of @src into the fbdma domain
 * at the same addresses, read-only. The pages are taken from @src's own
 * translations, so this needs no scatterlist: an imported buffer's belongs
 * to its exporter. Each step looks up one of @src's smallest pages, so a hole
 * cannot hide inside a step; that needs both domains to share that page size.
 * Returns 0, or a negative errno with nothing left mapped.
 */
static int dcp_fb_mirror_range(struct apple_dcp *dcp, struct iommu_domain *src,
			       dma_addr_t iova, size_t size)
{
	unsigned long pgsize;
	phys_addr_t phys, run_phys = 0;
	size_t off, run_len = 0, mapped = 0;
	int ret = 0;

	if (!src->pgsize_bitmap || !dcp->fb_dom->pgsize_bitmap)
		return -EINVAL;
	pgsize = 1UL << __ffs(src->pgsize_bitmap);
	if (pgsize != 1UL << __ffs(dcp->fb_dom->pgsize_bitmap) ||
	    !IS_ALIGNED(iova | size, pgsize))
		return -EINVAL;
	for (off = 0; off <= size && !ret; off += pgsize) {
		phys = off < size ? iommu_iova_to_phys(src, iova + off) : 0;
		if (run_len && phys && phys == run_phys + run_len) {
			run_len += pgsize;
			continue;
		}
		/* The run of physically contiguous pages ends here. */
		if (run_len) {
			ret = iommu_map(dcp->fb_dom, iova + mapped, run_phys, run_len,
					IOMMU_READ, GFP_KERNEL);
			if (!ret)
				mapped += run_len;
		}
		if (!ret && off < size && !phys)
			ret = -EFAULT;
		run_phys = phys;
		run_len = pgsize;
	}
	if (ret && mapped)
		iommu_unmap(dcp->fb_dom, iova, mapped);
	return ret;
}

/*
 * Map @fb's GEM objects into the fbdma domain at their display DVAs. A
 * mapping lasts as long as its object and its DVA do: dcp_fb_unmirror()
 * removes it when the object is freed.
 */
int dcp_fb_mirror(struct apple_dcp *dcp, struct drm_framebuffer *fb)
{
	struct iommu_domain *src;
	unsigned int i;

	if (!READ_ONCE(dcp->fb_dom))
		return 0;
	src = iommu_get_domain_for_dev(drm_dev_dma_dev(fb->dev));
	guard(mutex)(&dcp->fb_mirror_lock);
	if (!dcp->fb_dom || IS_ERR_OR_NULL(src))
		return -ENODEV;
	for (i = 0; i < fb->format->num_planes; i++) {
		struct drm_gem_dma_object *obj = drm_fb_dma_get_gem_obj(fb, i);
		unsigned long index = (unsigned long)obj;
		int ret;

		if (!obj)
			return -EINVAL;
		if (xa_load(&dcp->fb_mirrors, index))
			continue;
		ret = dcp_fb_mirror_range(dcp, src, obj->dma_addr, obj->base.size);
		if (!ret) {
			ret = xa_err(xa_store(&dcp->fb_mirrors, index,
					      xa_mk_value(obj->base.size), GFP_KERNEL));
			if (ret)
				iommu_unmap(dcp->fb_dom, obj->dma_addr, obj->base.size);
		}
		if (ret) {
			dev_warn_ratelimited(dcp->dev,
				"fbdma: %pad (%zu bytes, %s) not mirrored: %d\n",
				&obj->dma_addr, obj->base.size,
				obj->sgt ? "imported" : "native", ret);
			return ret;
		}
	}
	return 0;
}

/* @obj is being freed: the external pipe must not read its pages any more. */
void dcp_fb_unmirror(struct platform_device *pdev, struct drm_gem_dma_object *obj)
{
	struct apple_dcp *dcp;
	void *entry;

	if (!pdev)
		return;
	dcp = platform_get_drvdata(pdev);
	if (!dcp || !READ_ONCE(dcp->fb_dom))
		return;
	guard(mutex)(&dcp->fb_mirror_lock);
	entry = xa_erase(&dcp->fb_mirrors, (unsigned long)obj);
	if (entry && dcp->fb_dom)
		iommu_unmap(dcp->fb_dom, obj->dma_addr, xa_to_value(entry));
}
EXPORT_SYMBOL_GPL(dcp_fb_unmirror);

void dcp_retain_framebuffer(struct platform_device *pdev,
			    struct dcp_fb_reference *entry)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);

	mutex_lock(&dcp->swapped_out_fbs_lock);
	list_add_tail(&entry->head, &dcp->swapped_out_fbs);
	mutex_unlock(&dcp->swapped_out_fbs_lock);
}

void dcp_arm_retained_framebuffers(struct apple_dcp *dcp, u32 swap_id)
{
	struct dcp_fb_reference *entry;

	mutex_lock(&dcp->swapped_out_fbs_lock);
	list_for_each_entry(entry, &dcp->swapped_out_fbs, head) {
		if (entry->armed)
			continue;
		entry->swap_id = swap_id;
		entry->armed = true;
	}
	mutex_unlock(&dcp->swapped_out_fbs_lock);
}

void dcp_unarm_retained_framebuffers(struct apple_dcp *dcp, u32 swap_id)
{
	struct dcp_fb_reference *entry;

	mutex_lock(&dcp->swapped_out_fbs_lock);
	list_for_each_entry(entry, &dcp->swapped_out_fbs, head)
		if (entry->armed && entry->swap_id == swap_id)
			entry->armed = false;
	mutex_unlock(&dcp->swapped_out_fbs_lock);
}

void dcp_release_retained_framebuffers(struct apple_dcp *dcp, u32 swap_id)
{
	struct dcp_fb_reference *entry, *tmp;
	LIST_HEAD(completed);

	mutex_lock(&dcp->swapped_out_fbs_lock);
	list_for_each_entry_safe(entry, tmp, &dcp->swapped_out_fbs, head) {
		if (!entry->armed || entry->swap_id != swap_id)
			continue;
		list_move_tail(&entry->head, &completed);
	}
	mutex_unlock(&dcp->swapped_out_fbs_lock);

	list_for_each_entry_safe(entry, tmp, &completed, head) {
		list_del(&entry->head);
		drm_framebuffer_put(entry->fb);
		kfree(entry);
	}
}

void dcp_release_all_retained_framebuffers(struct apple_dcp *dcp)
{
	struct dcp_fb_reference *entry, *tmp;
	LIST_HEAD(completed);

	mutex_lock(&dcp->swapped_out_fbs_lock);
	list_splice_init(&dcp->swapped_out_fbs, &completed);
	mutex_unlock(&dcp->swapped_out_fbs_lock);

	list_for_each_entry_safe(entry, tmp, &completed, head) {
		list_del(&entry->head);
		drm_framebuffer_put(entry->fb);
		kfree(entry);
	}
}

static int dcp_create_piodma_iommu_dev(struct apple_dcp *dcp)
{
	int ret;
	struct device_node *node __free(device_node) = of_get_child_by_name(dcp->dev->of_node, "piodma");

	if (!node)
		return dev_err_probe(dcp->dev, -ENODEV,
				     "Failed to get piodma child DT node\n");

	dcp->piodma = of_find_device_by_node(node);
	dcp->piodma_created = !dcp->piodma;
	if (dcp->piodma_created)
		dcp->piodma = of_platform_device_create(node, NULL, dcp->dev);
	if (!dcp->piodma)
		return dev_err_probe(dcp->dev, -ENODEV,
				     "Failed to create piodma pdev for %pOF\n", node);

	ret = dma_set_mask_and_coherent(&dcp->piodma->dev, DMA_BIT_MASK(42));
	if (ret)
		goto err_destroy_pdev;

	ret = of_dma_configure(&dcp->piodma->dev, node, true);
	if (ret) {
		ret = dev_err_probe(dcp->dev, ret,
			"Failed to configure IOMMU child DMA\n");
		goto err_destroy_pdev;
	}

	dcp->iommu_dom = iommu_get_domain_for_dev(&dcp->piodma->dev);
	if (IS_ERR(dcp->iommu_dom)) {
		ret = dev_err_probe(dcp->dev, PTR_ERR(dcp->iommu_dom),
				    "Failed to get default iommu domain for "
				    "piodma device\n");
		dcp->iommu_dom = NULL;
		goto err_destroy_pdev;
	}

	return 0;
err_destroy_pdev:
	dcp_release_piodma_iommu_dev(dcp);
	return ret;
}

/*
 * The realtime bandwidth slot: usually a window of its own, at index
 * @expected right after the "disp-N" ones (returns 1). A T8132 DCP describes
 * the PMC window that holds its slot as its last display window instead
 * (disp-4, the ADT's dispN reg[4]), and apple,bw-scratch names that index:
 * the slot is then an offset into that window, which the firmware already
 * maps, and no window is added (returns 0).
 */
static int dcp_get_bw_scratch_in_window(struct apple_dcp *dcp,
					struct of_phandle_args *ph_args,
					u32 addr_idx, u32 disp_idx, u32 offset)
{
	struct resource *win = dcp->disp_registers[disp_idx];
	struct resource slot;
	u64 addr;
	int ret;

	ret = of_address_to_resource(ph_args->np, addr_idx, &slot);
	if (ret < 0) {
		dev_err(dcp->dev, "Failed to get 'apple,bw-scratch' resource %d from %pOF\n",
			addr_idx, ph_args->np);
		return ret;
	}
	/* The slot's 4 bytes, inside both the PMGR range and the window. */
	if (resource_size(&slot) < 4 || offset > resource_size(&slot) - 4 ||
	    resource_size(win) < 4) {
		dev_err(dcp->dev, "'apple,bw-scratch' offset %#x is outside %pR\n",
			offset, &slot);
		return -EINVAL;
	}
	addr = slot.start + offset;
	if (addr < win->start || addr - win->start > resource_size(win) - 4) {
		dev_err(dcp->dev, "'apple,bw-scratch' %#llx is outside display window %u %pR\n",
			addr, disp_idx, win);
		return -EINVAL;
	}
	dcp->disp_bw_scratch_res = *win;
	dcp->disp_bw_scratch_index = disp_idx;
	dcp->disp_bw_scratch_offset = addr - win->start;
	return 0;
}

static int dcp_get_bw_scratch_reg(struct apple_dcp *dcp, u32 expected)
{
	struct of_phandle_args ph_args;
	u32 addr_idx, disp_idx, offset;
	int ret;

	ret = of_parse_phandle_with_args(dcp->dev->of_node, "apple,bw-scratch",
				   "#apple,bw-scratch-cells", 0, &ph_args);
	if (ret < 0) {
		dev_err(dcp->dev, "Failed to read 'apple,bw-scratch': %d\n", ret);
		return ret;
	}

	if (ph_args.args_count != 3) {
		dev_err(dcp->dev, "Unexpected 'apple,bw-scratch' arg count %d\n",
			ph_args.args_count);
		ret = -EINVAL;
		goto err_of_node_put;
	}

	addr_idx = ph_args.args[0];
	disp_idx = ph_args.args[1];
	offset = ph_args.args[2];

	if (disp_idx && disp_idx < expected) {
		ret = dcp_get_bw_scratch_in_window(dcp, &ph_args, addr_idx,
						   disp_idx, offset);
		goto err_of_node_put;
	}
	if (disp_idx != expected || disp_idx >= MAX_DISP_REGISTERS) {
		dev_err(dcp->dev, "Unexpected disp_reg value in 'apple,bw-scratch': %d\n",
			disp_idx);
		ret = -EINVAL;
		goto err_of_node_put;
	}

	ret = of_address_to_resource(ph_args.np, addr_idx, &dcp->disp_bw_scratch_res);
	if (ret < 0) {
		dev_err(dcp->dev, "Failed to get 'apple,bw-scratch' resource %d from %pOF\n",
			addr_idx, ph_args.np);
		goto err_of_node_put;
	}
	if (offset > resource_size(&dcp->disp_bw_scratch_res) - 4) {
		ret = -EINVAL;
		goto err_of_node_put;
	}

	dcp->disp_registers[disp_idx] = &dcp->disp_bw_scratch_res;
	dcp->disp_bw_scratch_index = disp_idx;
	dcp->disp_bw_scratch_offset = offset;
	ret = 1;

err_of_node_put:
	of_node_put(ph_args.np);
	return ret;
}

static int dcp_get_bw_doorbell_reg(struct apple_dcp *dcp, u32 expected)
{
	struct of_phandle_args ph_args;
	u32 addr_idx, disp_idx;
	int ret;

	ret = of_parse_phandle_with_args(dcp->dev->of_node, "apple,bw-doorbell",
				   "#apple,bw-doorbell-cells", 0, &ph_args);
	if (ret < 0) {
		dev_err(dcp->dev, "Failed to read 'apple,bw-doorbell': %d\n", ret);
		return ret;
	}

	if (ph_args.args_count != 2) {
		dev_err(dcp->dev, "Unexpected 'apple,bw-doorbell' arg count %d\n",
			ph_args.args_count);
		ret = -EINVAL;
		goto err_of_node_put;
	}

	addr_idx = ph_args.args[0];
	disp_idx = ph_args.args[1];

	if (disp_idx != expected || disp_idx >= MAX_DISP_REGISTERS) {
		dev_err(dcp->dev, "Unexpected disp_reg value in 'apple,bw-doorbell': %d\n",
			disp_idx);
		ret = -EINVAL;
		goto err_of_node_put;
	}

	ret = of_address_to_resource(ph_args.np, addr_idx, &dcp->disp_bw_doorbell_res);
	if (ret < 0) {
		dev_err(dcp->dev, "Failed to get 'apple,bw-doorbell' resource %d from %pOF\n",
			addr_idx, ph_args.np);
		goto err_of_node_put;
	}
	dcp->disp_bw_doorbell_index = disp_idx;
	dcp->disp_registers[disp_idx] = &dcp->disp_bw_doorbell_res;
	ret = 0;

err_of_node_put:
	of_node_put(ph_args.np);
	return ret;
}

static int dcp_get_disp_regs(struct apple_dcp *dcp)
{
	struct platform_device *pdev = to_platform_device(dcp->dev);
	int count = 0;
	int i, ret;
	char name[16];
	const char *reg_name;
	struct resource *res;

	if (of_property_present(dcp->dev->of_node, "reg-names")) {
		ret = of_property_count_strings(dcp->dev->of_node, "reg-names");
		if (ret < 0)
			return ret;

		for (i = 0; i < ret; i++) {
			if (of_property_read_string_index(dcp->dev->of_node,
							  "reg-names", i, &reg_name))
				return -EINVAL;
			if (!strncmp(reg_name, "disp-", 5))
				count++;
		}
	} else {
		count = pdev->num_resources - 1;
	}

	if (count <= 0 || count > MAX_DISP_REGISTERS)
		return -EINVAL;

	for (i = 0; i < count; ++i) {
		if (of_property_present(dcp->dev->of_node, "reg-names")) {
			snprintf(name, sizeof(name), "disp-%d", i);
			res = platform_get_resource_byname(pdev, IORESOURCE_MEM,
							   name);
		} else {
			res = platform_get_resource(pdev, IORESOURCE_MEM, 1 + i);
		}
		if (!res)
			return -EINVAL;
		dcp->disp_registers[i] = res;
	}

	if (dcp->hw.firmware_clock) {
		unsigned int windows = dcp->hw.firmware_display_windows;
		bool external = dcp->hw.iomfb_method_profile ==
			DCP_IOMFB_METHODS_H17P_EXTERNAL;

		if (!windows || windows >= MAX_DISP_REGISTERS)
			return -EINVAL;
		if (external) {
			/* The external clock aperture is already described by disp-4. */
			if (count != windows + 1)
				return -EINVAL;
			res = dcp->disp_registers[windows];
			if (!apple_dcp_external_clock_window(res->start,
							     resource_size(res),
							     dcp->hw.firmware_clock->start,
							     resource_size(dcp->hw.firmware_clock)))
				return -EINVAL;
			count = windows;
		}
		if (count != windows || resource_size(dcp->hw.firmware_clock) < 4 ||
		    dcp->hw.firmware_scratch > resource_size(dcp->hw.firmware_clock) - 4 ||
		    dcp->hw.firmware_request > resource_size(dcp->hw.firmware_clock) - 4)
			return -EINVAL;

		dcp->disp_bw_scratch_res = *dcp->hw.firmware_clock;
		dcp->disp_bw_scratch_index = count;
		dcp->disp_bw_scratch_offset = dcp->hw.firmware_scratch;
		dcp->disp_bw_doorbell_res = dcp->disp_bw_scratch_res;
		dcp->disp_bw_doorbell_res.start += dcp->hw.firmware_request;
		dcp->disp_bw_doorbell_res.end = dcp->disp_bw_doorbell_res.start + 3;
		dcp->disp_registers[count] = &dcp->disp_bw_scratch_res;
		dcp->nr_disp_registers = count + 1;
		return 0;
	}

	/* load pmgr bandwidth scratch resource and offset */
	ret = dcp_get_bw_scratch_reg(dcp, count);
	if (ret < 0)
		return ret;
	count += ret;

	/* load pmgr bandwidth doorbell resource if present (only on t8103) */
	if (of_property_present(dcp->dev->of_node, "apple,bw-doorbell")) {
		ret = dcp_get_bw_doorbell_reg(dcp, count);
		if (ret < 0)
			return ret;
		count += 1;
	}

	dcp->nr_disp_registers = count;
	for (i = 0; i < count; i++)
		dcp->disp_firmware_base[i] = dcp->disp_registers[i]->start;
	if (of_property_present(dcp->dev->of_node, "apple,firmware-physical-regs")) {
		if (of_property_count_u64_elems(dcp->dev->of_node,
					       "apple,firmware-physical-regs") != count)
			return -EINVAL;
		ret = of_property_read_u64_array(dcp->dev->of_node,
					       "apple,firmware-physical-regs",
					       dcp->disp_firmware_base, count);
		if (ret)
			return ret;
		for (i = 0; i < count; i++)
			if (!IS_ALIGNED(dcp->disp_firmware_base[i], 4) ||
			    resource_size(dcp->disp_registers[i]) >
			    U64_MAX - dcp->disp_firmware_base[i])
				return -EINVAL;
	}
	return 0;
}

#define DCP_FW_VERSION_MIN_LEN	3
#define DCP_FW_VERSION_MAX_LEN	5
#define DCP_FW_VERSION_STR_LEN	(DCP_FW_VERSION_MAX_LEN * 4)

static int dcp_read_fw_version(struct device *dev, const char *name,
			       char *version_str)
{
	u32 ver[DCP_FW_VERSION_MAX_LEN];
	int len_str;
	int len;

	len = of_property_read_variable_u32_array(dev->of_node, name, ver,
						  DCP_FW_VERSION_MIN_LEN,
						  DCP_FW_VERSION_MAX_LEN);

	switch (len) {
	case 3:
		len_str = scnprintf(version_str, DCP_FW_VERSION_STR_LEN,
				    "%d.%d.%d", ver[0], ver[1], ver[2]);
		break;
	case 4:
		len_str = scnprintf(version_str, DCP_FW_VERSION_STR_LEN,
				    "%d.%d.%d.%d", ver[0], ver[1], ver[2],
				    ver[3]);
		break;
	case 5:
		len_str = scnprintf(version_str, DCP_FW_VERSION_STR_LEN,
				    "%d.%d.%d.%d.%d", ver[0], ver[1], ver[2],
				    ver[3], ver[4]);
		break;
	default:
		len_str = strscpy(version_str, "UNKNOWN",
				  DCP_FW_VERSION_STR_LEN);
		if (len >= 0)
			len = -EOVERFLOW;
		break;
	}

	if (len_str >= DCP_FW_VERSION_STR_LEN)
		dev_warn(dev, "'%s' truncated: '%s'\n", name, version_str);

	return len;
}

static bool dcp_ext26_admitted(struct device_node *np)
{
	struct device_node *chosen = of_find_node_by_path("/chosen");
	const char *opt, *uuid;
	int length = 0;
	u32 version[3], marker;
	bool ok;

	opt = chosen ? of_get_property(chosen, "asahi,j613-25g83-dcpext", &length) : NULL;
	ok = opt && length == 2 && opt[0] == '1' && !opt[1] &&
		of_machine_is_compatible("apple,j613") &&
		!of_property_read_u32(np, "apple,j613-25g83-dcpext-handoff", &marker) && marker == 1 &&
		!of_property_read_u32(np, "apple,t8122-dcpext-firmware-ready", &marker) && marker == 1 &&
		of_property_count_u32_elems(np, "apple,firmware-compat") == 3 &&
		!of_property_read_u32_array(np, "apple,firmware-compat", version, 3) &&
		!of_property_read_string(np, "apple,firmware-uuid", &uuid) &&
		j613_25g83_identity(true, 1, version, 3, uuid);
	of_node_put(chosen);
	return ok;
}

/*
 * Firmware 27 (T6050) sleep endpoint-control transport. Establish this before
 * RTKit can receive any application traffic, including traffic that invalidates
 * a later inventory. Admitted for a T6050 DCP/DCPEXT whose firmware 27 method
 * table has an ID for every call the sleep sends.
 */
static bool dcp_v27_sleep_transport_supported(struct apple_dcp *dcp)
{
	struct device *dev = dcp->dev;

	if (!IS_ENABLED(CONFIG_APPLE_SOC_SLEEP))
		return false;
	if (!(of_device_is_compatible(dev->of_node, "apple,t6050-dcp") ||
	      of_device_is_compatible(dev->of_node, "apple,t6050-dcpext")) ||
	    !dcp->hw.adopt_live_session ||
	    dcp->hw.iomfb_method_profile != DCP_IOMFB_METHODS_DEFAULT ||
	    dcp->fw_compat != DCP_FIRMWARE_V_27_0)
		return false;

	return iomfb_v27_sleep_methods_complete(dcp->v27_methods);
}

/*
 * Firmware 27, if firmware-compat @compat_str has a 27.x method table with an
 * ID for every method the driver calls: the firmware panics on an unknown tag.
 */
static enum dcp_firmware_version dcp_v27_method_table(struct device *dev,
							const char *compat_str)
{
	const struct dcp_method_entry *methods = iomfb_v27_methods(compat_str);
	unsigned int num_missing;
	const char *missing;

	if (!methods) {
		dev_err(dev, "DCP firmware-compat %s has no 27.x method table\n",
			compat_str);
		return DCP_FIRMWARE_UNKNOWN;
	}
	missing = iomfb_v27_missing_method(methods, &num_missing);
	if (missing) {
		dev_err(dev, "DCP firmware-compat %s not started: no ID known for %u methods (first: %s)\n",
			compat_str, num_missing, missing);
		return DCP_FIRMWARE_UNKNOWN;
	}
	return DCP_FIRMWARE_V_27_0;
}

/*
 * Firmware 27 is selected by the ABI the DCP reports, the same on every SoC:
 * a DCP or dcpext whose firmware-compat is 27 or later runs the common
 * firmware-27 instance with the method table of that build. The interfaces
 * written for older firmware make it panic (T8142 on 27.0 with H17P: "ap_link:
 * callback failed with: 0x5"), so a 27 or later build without a complete
 * table is not started at all. Pure, so the host test runs the same rule.
 */
enum dcp_v27_admission dcp_v27_admission(const char *compat,
					 const struct dcp_method_entry **methods,
					 const char **missing,
					 unsigned int *num_missing)
{
	unsigned int major;

	*methods = NULL;
	*missing = NULL;
	*num_missing = 0;
	if (sscanf(compat, "%u.", &major) != 1 || major < 27)
		return DCP_V27_NOT_V27;
	*methods = iomfb_v27_methods(compat);
	if (!*methods)
		return DCP_V27_NO_TABLE;
	*missing = iomfb_v27_missing_method(*methods, num_missing);
	if (*missing)
		return DCP_V27_INCOMPLETE;
	return DCP_V27_ADMITTED;
}

/*
 * Returns true if the DCP reports firmware 27 or later, with @version the
 * firmware-27 instance or DCP_FIRMWARE_UNKNOWN if this build cannot be started.
 */
static bool dcp_firmware_27(struct device *dev,
			    enum dcp_firmware_version *version)
{
	char compat[DCP_FW_VERSION_STR_LEN];
	const struct dcp_method_entry *methods;
	unsigned int num_missing;
	const char *missing;

	if (dcp_read_fw_version(dev, "apple,firmware-compat", compat) < 0)
		return false;
	if (dcp_v27_admission(compat, &methods, &missing, &num_missing) ==
	    DCP_V27_NOT_V27)
		return false;
	/* Logs why a build without a complete table is not started. */
	*version = dcp_v27_method_table(dev, compat);
	return true;
}

static enum dcp_firmware_version dcp_check_firmware_version(struct device *dev)
{
	const struct apple_dcp_hw_data *hw = of_device_get_match_data(dev);
	const struct dcp_v14_board *v14_board;
	char compat_str[DCP_FW_VERSION_STR_LEN];
	char fw_str[DCP_FW_VERSION_STR_LEN];
	enum dcp_firmware_version version;
	int ret;

	/*
	 * T6050 and T8142 dcpext were introduced on firmware 27 and have no
	 * older interface.
	 */
	if (hw->firmware_compat == DCP_FIRMWARE_V_27_0) {
		ret = dcp_read_fw_version(dev, "apple,firmware-compat", compat_str);
		if (ret < 0) {
			dev_err(dev, "DCP firmware-compat missing has no 27.x method table\n");
			return DCP_FIRMWARE_UNKNOWN;
		}
		return dcp_v27_method_table(dev, compat_str);
	}

	/*
	 * T8142 (J813) on firmware 27 or later: the H17P interface written for
	 * its 26.x firmware makes 27.x firmware panic right after the first
	 * hotplug ("ap_link: callback failed with: 0x5"). Keep ahead of its
	 * H17P match-data pin so known 27.x builds take the common firmware-27
	 * backend and unknown 27.x builds are terminally refused.
	 */
	if (of_device_is_compatible(dev->of_node, "apple,t8142-dcp") &&
	    dcp_firmware_27(dev, &version))
		return version;

	/*
	 * T8132 external processors: the Mac mini's (J773g) on macOS 27.2
	 * (26B123), handed over as the T6041's 27.2 ones are, run the
	 * firmware-27 backend with the 27.2 method table, as on T6041; any
	 * other is the M4 backend's (below). Both need
	 * CONFIG_DRM_APPLE_DCP_T8132, which matches the T8132 nodes.
	 *
	 * ASSUMED, NOT TRACED: the T8132 26B123 image (B3BA603C) numbers its
	 * IOMFB methods as the T6041 (964EDE5B) and T8142 26B123 images do
	 * (dcp_methods_27_2), and calls the same D-callbacks. A trace of macOS
	 * 27.2 driving the mini's dcpext0 has to confirm the A4xx/A5xx IDs
	 * before this is relied on.
	 */
	if (apple_t8132_dcpext_v27_2(dev->of_node)) {
		/* Checked by apple_t8132_dcpext_v27_2(). */
		dcp_read_fw_version(dev, "apple,firmware-compat", compat_str);
		return dcp_v27_method_table(dev, compat_str);
	}

	/*
	 * The T8132 internal panel's processor on the macOS 27.2 stub, handed
	 * over by the boot loader with the 26B123 image (see
	 * apple_t8132_dcp_v27_2()): the firmware-27 backend with the 27.2
	 * method table. That this image numbers its IOMFB methods as the
	 * T6041 and T8142 26B123 images do is the same assumption the J773g
	 * dcpext case above makes.
	 */
	if (apple_t8132_dcp_v27_2(dev->of_node)) {
		/* Checked by apple_t8132_dcp_v27_2(). */
		dcp_read_fw_version(dev, "apple,firmware-compat", compat_str);
		return dcp_v27_method_table(dev, compat_str);
	}

	/*
	 * The M4 backend (iomfb_m4.c) is written for the 26.6.2 firmware path
	 * only (apple_t8132_firmware_path()). Off it, as on a Mac mini booted
	 * from macOS 27.2, the boot loader leaves the main DCP running idle and
	 * hands it to nobody: never adopt or touch it. iomfb_m4_init() would
	 * refuse such firmware too, but only after the probe has claimed the
	 * DCP's IOMMU domain.
	 */
	if (hw->firmware_compat == DCP_FIRMWARE_M4 && !apple_t8132_firmware_path()) {
		dev_info(dev, "T8132 display processor left alone off the M4 26.6.2 firmware path\n");
		return DCP_FIRMWARE_UNKNOWN;
	}

	/*
	 * SoCs introduced with M4 or H17-generation firmware pin their
	 * interface; keep explicit match-data pins ahead of the generic
	 * firmware-27 rule below so T8132 (but for the 27.2 dcpext above) and
	 * T8140 stay on their pinned backend.
	 */
	if (hw->firmware_compat != DCP_FIRMWARE_UNKNOWN)
		return hw->firmware_compat;

	/* firmware version is just informative */
	ret = dcp_read_fw_version(dev, "apple,firmware-version", fw_str);

	/*
	 * T6041 (M4 Pro/Max) uses its desktop IOMFB instance on 26.5.2 and
	 * 26.6.2 firmware, where boot firmware and compatibility versions must
	 * match. The pinned 27.2 (26B123) T6041 DCP image uses the firmware-27
	 * backend on internal and external display processors. Keep ahead of
	 * dcp_firmware_27() so the T6041 image UUID pin remains enforced.
	 */
	if (of_device_is_compatible(dev->of_node, "apple,t6041-dcp") ||
	    of_device_is_compatible(dev->of_node, "apple,t6041-dcpext")) {
		int compat_ret = dcp_read_fw_version(dev, "apple,firmware-compat",
						     compat_str);

		if (ret >= 0 && compat_ret >= 0 && !strcmp(fw_str, compat_str) &&
		    (!strcmp(fw_str, "26.5.2") || !strcmp(fw_str, "26.6.2")))
			return DCP_FIRMWARE_V_26_6_DESKTOP;
		if (apple_t6041_dcp_v27_2(dev->of_node) ||
		    apple_t6041_dcpext_v27_2(dev->of_node))
			return dcp_v27_method_table(dev, compat_str);
		dev_err(dev, "T6041 display not started: unsupported DCP firmware %s (compat %s)\n",
			ret >= 0 ? fw_str : "missing",
			compat_ret >= 0 ? compat_str : "missing");
		return DCP_FIRMWARE_UNKNOWN;
	}

	/*
	 * T8122 (M3 MacBook Air) internal and external DCPs pin the 27.2
	 * (26B123) image UUID on firmware 27.x: any wrong or missing UUID on a
	 * firmware 27+ build is terminally refused rather than falling through
	 * to generic firmware-27 or legacy 14.x selection.
	 */
	if ((of_device_is_compatible(dev->of_node, "apple,t8122-dcp") ||
	     of_device_is_compatible(dev->of_node, "apple,t8122-dcpext")) &&
	    dcp_firmware_27(dev, &version)) {
		if (apple_t8122_dcp_v27_2(dev->of_node) ||
		    apple_t8122_dcpext_v27_2(dev->of_node))
			return version;
		dev_err(dev, "T8122 display not started: unpinned 27.x DCP firmware UUID\n");
		return DCP_FIRMWARE_UNKNOWN;
	}

	if (dcp_firmware_27(dev, &version))
		return version;

	ret = dcp_read_fw_version(dev, "apple,firmware-compat", compat_str);
	if (ret < 0) {
		dev_err(dev, "Could not read 'apple,firmware-compat': %d\n", ret);
		return DCP_FIRMWARE_UNKNOWN;
	}

	/* 25G83 (J613; J615 experimental) has a distinct callback table, never a v14 fallback. */
	if (of_device_is_compatible(dev->of_node, "apple,t8122-dcp") &&
	    of_property_present(dev->of_node, "apple,j613-25g83-profile")) {
		const char *uuid;
		u32 profile;

		if (apple_t8122_25g83_board() &&
		    !of_property_read_u32(dev->of_node, "apple,j613-25g83-profile", &profile) &&
		    profile == 1 && !strcmp(compat_str, "26.6.2") &&
		    !of_property_read_string(dev->of_node, "apple,firmware-uuid", &uuid) &&
		    !strcmp(uuid, "C042E95C-B9D8-3F0E-94B3-582A08AA6FDD"))
			return DCP_FIRMWARE_V_26_6;
		return DCP_FIRMWARE_UNKNOWN;
	}

	/*
	 * T6030 and the internal panels with a board record (T6030, J613) run
	 * the 14.7 firmware session handed over by the boot loader natively
	 * (iomfb_v14_7.c); other 14.7.0 DCPs keep the template below.
	 * The T6030 external processors: the 14.x firmware IOMFB only.
	 */
	if (of_device_is_compatible(dev->of_node, "apple,t6030-dcpext")) {
		if (!strcmp(compat_str, "14.7.0"))
			return DCP_FIRMWARE_V_14_7;
		dev_err(dev, "T6030 display not started: DCP firmware-compat %s is not 14.7.0\n",
			compat_str);
		return DCP_FIRMWARE_UNKNOWN;
	}

	/*
	 * The T8122 external processor: Linux starts it and drives 14.7
	 * firmware through the classic IOMFB template, as on M1/M2. On the
	 * 27.2 image it runs the firmware-27 backend with the 27.2 table, as
	 * the internal processor does.
	 */
	if (of_device_is_compatible(dev->of_node, "apple,t8122-dcpext")) {
		if (dcp_ext26_admitted(dev->of_node))
			return DCP_FIRMWARE_H17P;
		if (apple_t8122_dcpext_v27_2(dev->of_node))
			return dcp_v27_method_table(dev, compat_str);
		if (!strcmp(compat_str, "14.7.0"))
			return DCP_FIRMWARE_V_14_7_TEMPLATE;
		dev_err(dev, "T8122 external display not started: DCP firmware-compat %s is neither 14.7.0 nor the 27.2 image\n",
			compat_str);
		return DCP_FIRMWARE_UNKNOWN;
	}

	/* The internal panels with a board record (T6030, J613): the same. */
	v14_board = iomfb_v14_7_board(dev);
	if (IS_ERR(v14_board))
		return DCP_FIRMWARE_UNKNOWN;
	if (v14_board) {
		if (!strcmp(compat_str, "14.7.0"))
			return DCP_FIRMWARE_V_14_7;
		dev_err(dev, "%s display not started: DCP firmware-compat %s is not 14.7.0\n",
			iomfb_v14_7_board_name(v14_board), compat_str);
		return DCP_FIRMWARE_UNKNOWN;
	}

	if (strncmp(compat_str, "12.3.0", sizeof(compat_str)) == 0)
		return DCP_FIRMWARE_V_12_3;
	/*
	 * m1n1 reports firmware version 13.5 as compatible with 13.3. This is
	 * only true for the iomfb endpoint. The interface for the dptx-port
	 * endpoint changed between 13.3 and 13.5. The driver will only support
	 * firmware 13.5. Check the actual firmware version for compat version
	 * 13.3 until m1n1 reports 13.5 as "firmware-compat".
	 */
	else if ((strncmp(compat_str, "13.3.0", sizeof(compat_str)) == 0) &&
		 (strncmp(fw_str, "13.5.0", sizeof(compat_str)) == 0))
		return DCP_FIRMWARE_V_13_5;
	else if (strncmp(compat_str, "13.5.0", sizeof(compat_str)) == 0)
		return DCP_FIRMWARE_V_13_5;
	else if (strncmp(compat_str, "14.7.0", sizeof(compat_str)) == 0 &&
		(strncmp(fw_str, "14.7.0", sizeof(compat_str)) == 0))
		return DCP_FIRMWARE_V_14_7_TEMPLATE;

	/*
	 * The loader reports the method ABI for each DCP. Legacy match data
	 * leaves the ABI to this property, so accept a complete table here
	 * when the reported ABI has no legacy implementation.
	 */
	if (iomfb_v27_methods(compat_str))
		return dcp_v27_method_table(dev, compat_str);

	dev_err(dev, "DCP firmware-compat %s (FW: %s) is not supported\n",
		compat_str, fw_str);

	return DCP_FIRMWARE_UNKNOWN;
}

static int dcp_connector_type_from_dt(struct device_node *np)
{
	if (of_property_match_string(np, "apple,connector-type", "HDMI-A") >= 0)
		return DRM_MODE_CONNECTOR_HDMIA;
	if (of_property_match_string(np, "apple,connector-type", "DP") >= 0)
		return DRM_MODE_CONNECTOR_DisplayPort;
	if (of_property_match_string(np, "apple,connector-type", "USB-C") >= 0)
		return DRM_MODE_CONNECTOR_USB;

	return DRM_MODE_CONNECTOR_Unknown;
}

/*
 * The fixed route's crossbar selection and Type-C mux are taken at probe and
 * must be released with the device: a crossbar left selected blocks the next
 * probe's mux_control_select() for good.
 */
static void dcp_release_fixed_route(void *data)
{
	struct apple_dcp *dcp = data;

	if (dcp->fixed_route_selected) {
		mux_control_deselect(dcp->fixed_xbar);
		dcp->fixed_route_selected = false;
	}
	typec_mux_put(dcp->typec_mux);
	dcp->typec_mux = NULL;
}

VISIBLE_IF_KUNIT void dcp_disable_typec_work(struct apple_dcp *dcp, bool release_cable)
{
	scoped_guard(mutex, &dcp->hpd_mutex) {
		dcp->typec_work_enabled = false;
		if (release_cable)
			WRITE_ONCE(dcp->typec_cable_connected, false);
		dcp->typec_generation++;
		dcp_firmware_metadata_connection(dcp, dcp->typec_generation, false);
		/* Nothing arms the timeout work past its drain below. */
		dcp->announce.stopped = true;
	}
	if (release_cable && dcp_is_retained_external(dcp))
		dpavservep_detach(dcp);
	/* Block new enqueues as well as draining users of the AFK endpoints. */
	disable_delayed_work_sync(&dcp->typec_reconnect_wq);
	disable_delayed_work_sync(&dcp->placeholder_edid_wq);
	scoped_guard(spinlock_irqsave, &dcp->relink_lock)
		dcp_relink_enable(&dcp->relink, false);
	disable_delayed_work_sync(&dcp->typec_relink_wq);
	disable_delayed_work_sync(&dcp->announce_wq);
	cancel_work_sync(&dcp->external_stop_work);
	cancel_delayed_work_sync(&dcp->external_stop_retry_wq);
	dcp_hdmi_disable(dcp);
	disable_delayed_work_sync(&dcp->hdmi_settle_wq);
	disable_delayed_work_sync(&dcp->hdmi_recheck_wq);
	disable_delayed_work_sync(&dcp->link_recovery_wq);
	disable_work_sync(&dcp->tb_event_work);
	scoped_guard(mutex, &dcp->tb_event_lock) {
		dcp->tb_events = 0;
		dcp->tb_event_route = NULL;
		dcp->tb_event_generation = 0;
	}
	disable_delayed_work_sync(&dcp->hybrid_wq);
}

VISIBLE_IF_KUNIT void dcp_enable_typec_work(struct apple_dcp *dcp)
{
	enable_delayed_work(&dcp->typec_reconnect_wq);
	enable_delayed_work(&dcp->placeholder_edid_wq);
	enable_delayed_work(&dcp->typec_relink_wq);
	scoped_guard(spinlock_irqsave, &dcp->relink_lock)
		dcp_relink_enable(&dcp->relink, true);
	enable_delayed_work(&dcp->announce_wq);
	enable_delayed_work(&dcp->hdmi_settle_wq);
	enable_delayed_work(&dcp->hdmi_recheck_wq);
	enable_delayed_work(&dcp->link_recovery_wq);
	enable_work(&dcp->tb_event_work);
	enable_delayed_work(&dcp->hybrid_wq);
	dcp_hdmi_enable(dcp);
	scoped_guard(mutex, &dcp->hpd_mutex)
		dcp->typec_work_enabled = true;
	/* A cable can be routed before the DRM component binds. */
	if (READ_ONCE(dcp->typec_cable_connected))
		dcp_queue_typec_reconnect(dcp, 0);
	if (dcp_is_retained_external(dcp)) {
		struct apple_connector *con = READ_ONCE(dcp->connector);

		guard(mutex)(&dcp->hpd_mutex);
		dcp->announce.stopped = false;
		/* A hold that crossed system sleep waits for the new link from now. */
		dcp_announce_arm(dcp);
		/* Send an event that came due while stopped. */
		if (dcp_announce_owed(&dcp->announce) && con &&
		    READ_ONCE(con->dcp) == to_platform_device(dcp->dev))
			schedule_work(&con->hotplug_wq);
	}
}

static bool dcp_has_available_typec_routes(struct device_node *np)
{
	struct device_node *routes, *child;
	bool avail = false;

	routes = of_get_child_by_name(np, "typec-routes");
	if (!routes)
		return false;
	if (of_device_is_available(routes)) {
		for_each_available_child_of_node(routes, child) {
			of_node_put(child);
			avail = true;
			break;
		}
	}
	of_node_put(routes);
	return avail;
}

static bool dcp_is_internal_panel_only(const struct apple_dcp *dcp)
{
	struct device_node *np = dcp->dev->of_node;

	return dcp->panel_identity && !dcp->dcpext &&
	       !of_property_present(np, "phys") &&
	       !dcp_has_available_typec_routes(np);
}

static u8 dcp_dart_dma_bits(struct device_node *np)
{
	struct of_phandle_args args;
	u32 range[4];
	u64 base, size, end;
	int ret;

	ret = of_parse_phandle_with_args(np, "iommus", "#iommu-cells", 0, &args);
	if (ret)
		return 0;
	ret = of_property_read_u32_array(args.np, "apple,dma-range", range, 4);
	of_node_put(args.np);
	if (ret)
		return 0;
	base = ((u64)range[0] << 32) | range[1];
	size = ((u64)range[2] << 32) | range[3];
	if (!size || base + size < base)
		return 0;
	end = base + size - 1;
	return clamp_t(u8, fls64(end), 32, 48);
}

static void dcp_apply_dt_profile(struct apple_dcp *dcp)
{
	struct device_node *np = dcp->dev->of_node;
	u32 running;

	if (of_property_present(np, "apple,rtkit-handoff"))
		dcp->hw.adopt_live_session = true;

	if (dcp->fw_compat != DCP_FIRMWARE_V_27_0)
		return;

	/* iBoot can leave the ASC running without negotiating RTKit. */
	if (dcp->hw.iboot_handoff &&
	    of_property_read_variable_u32_array(np, dcp->hw.iboot_handoff,
						&running, 1, 1) == 1 &&
	    running == 1)
		dcp->hw.adopt_live_session = true;

	if (!dcp->hw.firmware_dma_bits)
		dcp->hw.firmware_dma_bits = dcp_dart_dma_bits(np);
	if (dcp_is_internal_panel_only(dcp))
		dcp->hw.num_dptx_ports = 0;
}

/*
 * The provider clocks firmware 27 asks for by index (getClockFrequency):
 * apple,clock-ids, published by the boot loader from the ADT.
 */
static int dcp_firmware_clocks_v27(struct apple_dcp *dcp)
{
	struct device *dev = dcp->dev;
	int clocks, index, ret;

	/*
	 * Internal panels whose device tree carries only the single unnamed
	 * disp0 clock without apple,clock-ids (T6041, T8122, T6030, T6031,
	 * T8112): expose the two-entry [disp0, 0 Hz] table so
	 * getClockFrequency(0/1) matches /arm-io/disp0. Non-panel paths or
	 * nodes without a single unnamed clock still require apple,clock-ids.
	 */
	if (!of_property_present(dev->of_node, "apple,clock-ids") &&
	    dcp_is_internal_panel_only(dcp) &&
	    !of_property_present(dev->of_node, "clock-names") &&
	    of_count_phandle_with_args(dev->of_node, "clocks", "#clock-cells") == 1) {
		struct clk *clk = devm_clk_get(dev, NULL);

		if (IS_ERR(clk))
			return PTR_ERR(clk);
		dcp->firmware_clocks = devm_kcalloc(dev, 2,
						    sizeof(*dcp->firmware_clocks),
						    GFP_KERNEL);
		if (!dcp->firmware_clocks)
			return -ENOMEM;
		dcp->firmware_clocks[0].clk = clk;
		dcp->num_firmware_clocks = 2;
		return 0;
	}
	/* External processors without a provider clock table (T6041, T8122). */
	if (!of_property_present(dev->of_node, "apple,clock-ids") &&
	    (of_device_is_compatible(dev->of_node, "apple,t6041-dcpext") ||
	     of_device_is_compatible(dev->of_node, "apple,t8122-dcpext")))
		return 0;
	clocks = of_property_count_u32_elems(dev->of_node, "apple,clock-ids");
	if (clocks == -ENODATA &&
	    of_property_present(dev->of_node, "apple,clock-ids"))
		clocks = 0;
	if (clocks < 0 || clocks > 64)
		return -EINVAL;
	/*
	 * An explicitly empty table: the firmware takes no provider clocks
	 * (every T602x display processor on 27.2). A display clock the node
	 * lists is the DCP's own clock, not a provider clock.
	 */
	if (!clocks) {
		dcp->num_firmware_clocks = 0;
		return 0;
	}
	/*
	 * A DCP that also boots earlier firmware (T8142) lists the clock those
	 * use first and names the provider clocks "firmware-<index>". Take only
	 * the named ones here.
	 */
	if (clocks &&
	    of_property_match_string(dev->of_node, "clock-names", "firmware-0") >= 0) {
		dcp->firmware_clocks = devm_kcalloc(dev, clocks,
						    sizeof(*dcp->firmware_clocks),
						    GFP_KERNEL);
		if (!dcp->firmware_clocks)
			return -ENOMEM;
		for (index = 0; index < clocks; index++) {
			dcp->firmware_clocks[index].id =
				devm_kasprintf(dev, GFP_KERNEL, "firmware-%d", index);
			if (!dcp->firmware_clocks[index].id)
				return -ENOMEM;
		}
		ret = devm_clk_bulk_get(dev, clocks, dcp->firmware_clocks);
		if (ret)
			return ret;
		dcp->num_firmware_clocks = clocks;
		return 0;
	}
	ret = devm_clk_bulk_get_all(dev, &dcp->firmware_clocks);
	if (ret < 0)
		return ret;
	if (ret != clocks)
		return -EINVAL;
	dcp->num_firmware_clocks = clocks;
	return 0;
}

static int dcp_firmware_metadata_v27(struct apple_dcp *dcp)
{
	struct device *dev = dcp->dev;
	struct device_node *fb;
	struct resource resource;
	int index, ret;

	/*
	 * The framebuffer region is the one the boot loader scanned out of; it
	 * backs the firmware's default framebuffer.  An external processor the
	 * boot loader drove no display from (T6050's dcpext4, the HDMI port's)
	 * has none: it binds without one, and its default-framebuffer requests
	 * are refused (dfb_region_size 0).
	 */
	index = of_property_match_string(dev->of_node, "memory-region-names",
					 "framebuffer");
	if (index == -ENODATA || index == -EINVAL) {
		dcp->dfb_region_size = 0;
		dev_info(dev, "no boot framebuffer\n");
		return dcp_firmware_clocks_v27(dcp);
	}
	if (index < 0)
		return index;
	fb = of_parse_phandle(dev->of_node, "memory-region", index);
	if (!fb)
		return -EINVAL;
	ret = of_address_to_resource(fb, 0, &resource);
	of_node_put(fb);
	if (ret)
		return ret;
	dcp->dfb_region_size = resource_size(&resource);
	if (!dcp->dfb_region_size)
		return -EINVAL;
	/*
	 * The boot surface is on screen until a displayed swap of ours
	 * replaces it. Reserve its retirement record before any present.
	 * Without the record the display still takes over, and a cache
	 * controller waiting on it keeps allocation off.
	 */
	ret = apple_mcc_boot_scanout_reserve(dev->of_node);
	if (ret == -ENOMEM)
		dev_warn(dev, "no boot scanout record: system cache allocation stays off\n");
	else if (ret)
		return ret;
	dcp->boot_scanout_reserved = !ret;
	WRITE_ONCE(dcp->boot_surface_pending, true);

	return dcp_firmware_clocks_v27(dcp);
}

static bool dcp_external_is_idle(struct apple_dcp *dcp)
{
	u32 control = readl_relaxed(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL);
	u32 status = readl_relaxed(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_STATUS);

	/* Same externally inherited idle state accepted by the public loader. */
	return (control & APPLE_DCP_COPROC_CPU_CONTROL_RUN) &&
	       (status & APPLE_DCP_COPROC_CPU_STATUS_STOPPED) &&
	       (status & APPLE_DCP_COPROC_CPU_STATUS_IDLE);
}

/*
 * The boot loader keeps the notch rows in its framebuffer when the OS is to
 * drive the full panel (aura: chosen.asahi,show-notch=1). Follow it, so the
 * mode covers the same rows as the boot framebuffer did.
 */
bool dcp_boot_show_notch(const struct device_node *chosen)
{
	const char *val;

	return !of_property_read_string(chosen, "asahi,show-notch", &val) &&
	       !strcmp(val, "1");
}

static bool boot_show_notch(void)
{
	return dcp_boot_show_notch(of_chosen);
}

/*
 * T8122 dcpext (DCP_FIRMWARE_V_14_7_TEMPLATE): if the PMP runs, the display
 * gate added its DISPEXT request and pointed the dcpext at it
 * (apple,pmp-report). As on T6030, run the processor only once the PMP has
 * acknowledged that request: the running PMP owns the SoC power and
 * performance states and treats a block whose request it has not taken as
 * idle. The internal display started the PMP long before this, so the wait
 * is short. It is bounded, and without an acknowledgment the processor is
 * not started: the bind fails, the dcpext becomes an unusable pipe and the
 * internal display goes on without it. A dcpext without the request (a
 * device tree from before it existed) starts as before.
 */
#define DCP_EXT_PMP_TIMEOUT_MS	3000

/*
 * The PMP report's wait-ready entry point is optional at link time: until a
 * provider implements it, behave as its !CONFIG_APPLE_PMP_REPORT stub does.
 */
static int dcp_ext_pmp_wait_ready(struct device_node *entry,
				  unsigned long timeout)
{
	typeof(&apple_pmp_report_wait_ready) wait;
	int ret;

	wait = symbol_get(apple_pmp_report_wait_ready);
	if (!wait)
		return -ENODEV;
	ret = wait(entry, timeout);
	symbol_put(apple_pmp_report_wait_ready);
	return ret;
}

static int dcp_ext_wait_pmp(struct apple_dcp *dcp)
{
	struct device_node *entry;
	unsigned long deadline;
	int ret;

	if (!dcp_ext_dptx_607(dcp) && !dcp_is_ext26(dcp))
		return 0;
	entry = of_parse_phandle(dcp->dev->of_node, "apple,pmp-report", 0);
	if (!entry) {
		dev_info(dcp->dev, "no PMP DISPEXT request; starting without one\n");
		return 0;
	}
	deadline = jiffies + msecs_to_jiffies(DCP_EXT_PMP_TIMEOUT_MS);
	for (;;) {
		ret = dcp_ext_pmp_wait_ready(entry,
					     msecs_to_jiffies(DCP_EXT_PMP_TIMEOUT_MS));
		/* -EIO: the PMP runs, but has not acknowledged the request yet. */
		if (ret != -EIO || time_after(jiffies, deadline))
			break;
		msleep(20);
	}
	of_node_put(entry);
	if (ret) {
		dev_err(dcp->dev,
			"the PMP has not acknowledged the DISPEXT request (%d); not starting the external display processor\n",
			ret);
		return ret;
	}
	dev_info(dcp->dev, "PMP acknowledged the DISPEXT request\n");
	return 0;
}

static int dcp_ext26_start_resident(struct apple_dcp *dcp)
{
	struct device *dev = dcp->dev;
	u32 control;
	int ret;

	ret = dcp_pin_live_session(dcp);
	if (ret)
		return ret;
	control = readl(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL);
	dcp->rtk = apple_rtkit_init(dev, dcp, "mbox", 0, &rtkit_ops);
	if (IS_ERR(dcp->rtk))
		return dev_err_probe(dev, PTR_ERR(dcp->rtk), "native26 RTKit mailbox initialization failed\n");
	ret = devm_add_action_or_reset(dev, dcp_release_rtkit, dcp);
	if (ret)
		return ret;
	if (!(control & APPLE_DCP_COPROC_CPU_CONTROL_RUN)) {
		writel(control | APPLE_DCP_COPROC_CPU_CONTROL_RUN,
		       dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL);
		dev_dbg(dev, "native26 resident ASC started once after RTKit mailbox initialization\n");
	}
	ret = control & APPLE_DCP_COPROC_CPU_CONTROL_RUN ?
		apple_rtkit_wake(dcp->rtk) : apple_rtkit_boot(dcp->rtk);
	dev_dbg(dev, "native26 initial RTKit %s result=%d control=%#x status=%#x\n",
		 control & APPLE_DCP_COPROC_CPU_CONTROL_RUN ? "warm INIT" : "resident boot",
		 ret, readl(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL),
		 readl(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_STATUS));
	return ret;
}

/*
 * J313 BrightnessLCD::nitsToDBV rejects 395 nits and above.  iDAC 1956 is
 * accepted and 1957 is not, so 394 is the brightest level that applies.
 * apple,max-brightness on this panel is 420; 100% must land on 394.
 */
#define DCP_J313_MAX_NITS 394U

static bool dcp_panel_is_j313(const struct dcp_panel_id *id,
			      const char *compatible)
{
	if (compatible && !strcmp(compatible, "apple,panel-j313"))
		return true;
	return id && !strcmp(id->name, "J313");
}

/*
 * The boot loader hands a panel over lit as an available simple-framebuffer
 * whose "panel" points at it, until the first power-on has cycled it (see
 * dcp_panel_handover_taken).
 */
static bool dcp_panel_handed_over(struct device_node *panel_np)
{
	struct device_node *fb, *panel;
	bool lit = false;

	if (dcp_panel_handover_taken)
		return false;

	for_each_compatible_node(fb, NULL, "simple-framebuffer") {
		if (!of_device_is_available(fb))
			continue;
		panel = of_parse_phandle(fb, "panel", 0);
		lit = panel == panel_np;
		of_node_put(panel);
		if (lit) {
			of_node_put(fb);
			break;
		}
	}

	return lit;
}

static int dcp_comp_bind_pipe(struct device *dev, struct device *main, void *data)
{
	struct device_node *panel_np;
	struct apple_dcp *dcp = dev_get_drvdata(dev);
	struct dcp_rtkit_live live_rtkit = {};
	u32 cpu_ctrl;
	int live = 0;
	int ret;

	if (dcp->fw_compat == DCP_FIRMWARE_V_27_0) {
		INIT_LIST_HEAD(&dcp->iomfb_boolean_properties);
		ret = devm_add_action_or_reset(dev,
				       iomfb_firmware_state_cleanup_v27, dcp);
		if (ret)
			return ret;
	}

	if (READ_ONCE(dcp->quiescing))
		return dev_err_probe(dev, -EBUSY,
				     "Live DCP session cannot be rebound; reboot required\n");

	if (iomfb_is_m4(dcp)) {
		ret = dcp_pin_live_session(dcp);
		if (ret)
			return ret;
		ret = iomfb_m4_start(dcp, main);
		if (!ret)
			WRITE_ONCE(dcp->active, true);
		return ret;
	}
	if (dcp->vblank_works_disabled) {
		enable_work(&dcp->vblank_wq);
		enable_delayed_work(&dcp->swap_watchdog_wq);
		dcp->vblank_works_disabled = false;
	}

	if (dcp->external_prepared) {
		av_audiosrv_reports_restart(dcp);
		return 0;
	}

	/* A timed-out prior session may still scan these mappings. */
	mutex_lock(&dcp->swapped_out_fbs_lock);
	ret = list_empty(&dcp->swapped_out_fbs) ? 0 : -EBUSY;
	mutex_unlock(&dcp->swapped_out_fbs_lock);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Previous scanout has not been stopped\n");

	ret = dma_set_mask_and_coherent(dev,
				DMA_BIT_MASK(dcp->hw.firmware_dma_bits ?: 42));
	if (ret)
		return ret;

	/* A native external processor mapped these at probe, for its start work. */
	if (!dcp->external_native && !dcp_is_ext26(dcp)) {
		dcp->coproc_reg = devm_platform_ioremap_resource_byname(to_platform_device(dev),
									"coproc");
		if (IS_ERR(dcp->coproc_reg))
			return PTR_ERR(dcp->coproc_reg);
	}

	/* Record the state the boot loader handed the coprocessor over in. */
	if (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP)
		dev_info(dev, "coprocessor handoff: CPU_CONTROL %#x CPU_STATUS %#x\n",
			 readl_relaxed(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL),
			 readl_relaxed(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_STATUS));

	/*
	 * Display coprocessors running H17-generation firmware are left running
	 * by the bootloader with their firmware mapped through a locked DART.
	 * Linux attaches to that session with a standard RTKit INIT/HELLO
	 * exchange and must not stop or restart the ASC.
	 */
	if (dcp->hw.adopt_live_session) {
		cpu_ctrl = readl_relaxed(dcp->coproc_reg +
					 APPLE_DCP_COPROC_CPU_CONTROL);
		if (dcp_is_ext26(dcp))
			dev_dbg(dev, "native26 initial carrier: control=%#x status=%#x; RTKit %s\n",
				 cpu_ctrl, readl(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_STATUS),
				 cpu_ctrl & APPLE_DCP_COPROC_CPU_CONTROL_RUN ? "warm INIT" : "resident first boot");
		if (!(cpu_ctrl & APPLE_DCP_COPROC_CPU_CONTROL_RUN) && !dcp_is_ext26(dcp))
			return dev_err_probe(dev, -EOPNOTSUPP,
					     "DCP was not left running by the bootloader\n");
	}

	if (dcp->hw.iomfb_method_profile ==
	    DCP_IOMFB_METHODS_H17P_EXTERNAL &&
	    !dcp_external_is_idle(dcp))
		return dev_err_probe(dev, -EBUSY,
				     "External DCP is not in the inherited idle state\n");

	if (dcp->index || dcp->dptx_phy || dcp->dptx_die)
		dev_info(dev, "DCP index:%u dptx target phy: %u dptx die: %u\n",
			 dcp->index, dcp->dptx_phy, dcp->dptx_die);

	if (!show_notch && !boot_show_notch())
		ret = of_property_read_u32(dev->of_node, "apple,notch-height",
					   &dcp->notch_height);

	if (dcp->notch_height > MAX_NOTCH_HEIGHT)
		dcp->notch_height = MAX_NOTCH_HEIGHT;
	if (dcp->notch_height > 0)
		dev_info(dev, "Detected display with notch of %u pixel\n", dcp->notch_height);

	/* initialize brightness scale to a sensible default to avoid divide by 0*/
	dcp->brightness.scale = 65536;
	panel_np = of_get_compatible_child(dev->of_node, "apple,panel-mini-led");
	if (panel_np)
		dcp->panel.has_mini_led = true;
	else
		panel_np = of_get_compatible_child(dev->of_node, "apple,panel");

	if (panel_np) {
		const char *compatible = NULL;

		if (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP) {
			/*
			 * Desktop 26.x swaps carry nits, and the panel node
			 * describes the panel whether or not the boot loader
			 * enabled it.  Without apple,max-brightness take the
			 * J616s panel's user-accessible SDR maximum.
			 */
			if (of_property_read_u32(panel_np, "apple,max-brightness",
						 &dcp->brightness.maximum))
				dcp->brightness.maximum = DCP_DESKTOP_MAX_NITS;
		} else if (of_device_is_available(panel_np)) {
			ret = of_property_read_u32(panel_np, "apple,max-brightness",
						   &dcp->brightness.maximum);
			if (ret)
				dev_err(dev, "Missing property 'apple,max-brightness'\n");
		}

		dcp_panel_read_dimensions(dcp, panel_np);
		if (of_property_read_string_index(panel_np, "compatible", 0,
						  &compatible))
			compatible = NULL;
		/* The most specific compatible names the panel for its EDID. */
		if (iomfb_v14_7_base_edid(dcp) && compatible &&
		    dcp_panel_id_from_compatible(&dcp->panel.id, compatible))
			dev_dbg(dev, "no EDID make and product in '%s'\n", compatible);
		if (dcp_panel_is_j313(&dcp->panel.id, compatible)) {
			dcp->panel_cold_poweron =
				dcp->fw_compat == DCP_FIRMWARE_V_13_5 &&
				dcp_panel_handed_over(panel_np);
			/*
			 * Only this panel.  The backlight device's maximum is
			 * this value, so 100% asks the firmware for
			 * DCP_J313_MAX_NITS.
			 */
			if (dcp->brightness.maximum > DCP_J313_MAX_NITS) {
				dcp->brightness.maximum = DCP_J313_MAX_NITS;
				if (dcp->brightness.nits > (int)DCP_J313_MAX_NITS)
					dcp->brightness.nits = DCP_J313_MAX_NITS;
				dev_info(dev, "capping panel backlight at %u nits\n",
					 DCP_J313_MAX_NITS);
			}
		}

		of_node_put(panel_np);
		/* Read target metadata for H17P and desktop firmware alike. */
		dcp_panel_read_adt(dcp);
		dcp->fixed_connector_type = DRM_MODE_CONNECTOR_eDP;
		dcp->connector_type = DRM_MODE_CONNECTOR_eDP;
	}

	if (dcp->fw_compat == DCP_FIRMWARE_V_26_6) {
		ret = iomfb_v26_6_bind(dcp);
		if (!ret) {
			enable_work(&dcp->dimensions_wq);
			av_audiosrv_reports_restart(dcp);
		}
		return ret;
	}

	/* The running T6030 firmware is adopted as is. */
	if (dcp->fw_compat == DCP_FIRMWARE_V_14_7) {
		if (dcp->external_native) {
			WRITE_ONCE(dcp->external_detached, false);
			enable_work(&dcp->vblank_wq);
			enable_work(&dcp->external_audio_work);
			enable_delayed_work(&dcp->swap_watchdog_wq);
			enable_delayed_work(&dcp->external_retry_wq);
			enable_work(&dcp->dimensions_wq);
			dcp_enable_typec_work(dcp);
			av_audiosrv_reports_restart(dcp);
			return 0;
		}
		if (dcp->external) {
			av_audiosrv_reports_restart(dcp);
			return 0;
		}
		ret = iomfb_v14_7_bind(dcp);
		/* Balances the disable at probe, as below. */
		if (!ret) {
			enable_work(&dcp->dimensions_wq);
			dcp_enable_typec_work(dcp);
			av_audiosrv_reports_restart(dcp);
		}
		return ret;
	}

	ret = dcp_create_piodma_iommu_dev(dcp);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to create PIODMA iommu child device\n");
	ret = dcp_create_fbdma_dev(dcp);
	if (ret)
		goto err_piodma;
	if (!dcp->iommu_dom) {
		ret = dev_err_probe(dev, -EPROBE_DEFER,
				    "PIODMA iommu domain is unavailable\n");
		goto err_piodma;
	}

	ret = dcp_get_disp_regs(dcp);
	if (ret) {
		dev_err(dev, "failed to find display registers\n");
		goto err_piodma;
	}

	if (dcp->fw_compat == DCP_FIRMWARE_V_27_0) {
		ret = dcp_firmware_metadata_v27(dcp);
		if (ret)
			goto err_piodma;
	}
	/*
	 * T6041: the device tree carries no DCP clock, and the boot loader
	 * left the coprocessor clocked; D408 then reports 0 Hz, as the
	 * driver this instance was ported from did.
	 */
	if (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP ||
	    (dcp->fw_compat == DCP_FIRMWARE_V_27_0 && !dcp->num_firmware_clocks))
		dcp->clk = devm_clk_get_optional(dev, NULL);
	else
		dcp->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(dcp->clk)) {
		ret = dev_err_probe(dev, PTR_ERR(dcp->clk),
				    "Unable to find clock\n");
		goto err_piodma;
	}
	dcp->clk_194 = devm_clk_get_optional(dev, "clock-194");
	if (IS_ERR(dcp->clk_194)) {
		ret = dev_err_probe(dev, PTR_ERR(dcp->clk_194),
				    "Unable to find clock 0x194\n");
		goto err_piodma;
	}

	if (dcp->hw.iomfb_method_profile ==
	    DCP_IOMFB_METHODS_H17P_EXTERNAL &&
	    (!dcp->clk_194 || !clk_get_rate(dcp->clk) ||
	     !clk_get_rate(dcp->clk_194))) {
		ret = dev_err_probe(dev, -EINVAL,
				    "External display clocks are unavailable\n");
		goto err_piodma;
	}

	bitmap_zero(dcp->memdesc_map, DCP_MAX_MAPPINGS);
	// TDOD: mem_desc IDs start at 1, for simplicity just skip '0' entry
	set_bit(0, dcp->memdesc_map);

	if (dcp->hw.iomfb_method_profile ==
	    DCP_IOMFB_METHODS_H17P_EXTERNAL) {
		/* Pin before the first write or mailbox wake can expose DMA. */
		ret = dcp_pin_live_session(dcp);
		if (ret)
			goto err_piodma;
		if (!dcp_external_is_idle(dcp)) {
			ret = dev_err_probe(dev, -EBUSY,
					    "External DCP changed state before startup\n");
			goto err_piodma;
		}
	}

	ret = dcp_ext_wait_pmp(dcp);
	if (ret)
		goto err_piodma;

	if (dcp_is_ext26(dcp)) {
		ret = dcp_ext26_start_resident(dcp);
		if (ret)
			goto err_piodma;
		goto session_ready;
	}

	if (!dcp->hw.adopt_live_session) {
		cpu_ctrl =
			readl_relaxed(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL);
		writel_relaxed(cpu_ctrl | APPLE_DCP_COPROC_CPU_CONTROL_RUN,
			       dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL);
	}

	/*
	 * Check a handed-over session before anything is retained for it: a
	 * description that fails leaves the DCP unbound and nothing pinned.
	 * Its buffers are in no-map carveouts, which the kernel never hands out.
	 */
	live = dcp_rtkit_live_parse(dcp, &live_rtkit);
	if (live < 0) {
		ret = dev_err_probe(dev, live, "Invalid live RTKit handoff\n");
		goto err_piodma;
	}
	/* Registering the mailbox can already expose RTKit buffer requests. */
	ret = dcp_pin_live_session(dcp);
	if (ret) {
		if (live)
			dcp_rtkit_live_unmap(&live_rtkit);
		goto err_piodma;
	}
	/* External H17P supplies shared-buffer addresses during RTKit startup. */
	if (live)
		dcp->rtk = apple_rtkit_init_adopted_with_session(
			dev, dcp, "mbox", 0,
			dcp->hw.link_report ? &link_report_rtkit_ops : &rtkit_ops,
			&live_rtkit.session);
	else if (dcp->hw.iomfb_method_profile ==
	    DCP_IOMFB_METHODS_H17P_EXTERNAL)
		dcp->rtk = apple_rtkit_init(dev, dcp, "mbox", 0,
					    &external_h17p_rtkit_ops);
	else if (dcp->hw.link_report)
		dcp->rtk = apple_rtkit_init(dev, dcp, "mbox", 0, &link_report_rtkit_ops);
	else
		dcp->rtk = apple_rtkit_init(dev, dcp, "mbox", 0, &rtkit_ops);
	if (IS_ERR(dcp->rtk)) {
		if (live)
			dcp_rtkit_live_unmap(&live_rtkit);
		ret = dev_err_probe(dev, PTR_ERR(dcp->rtk),
				    "Failed to initialize RTKit\n");
		goto err_piodma;
	}
	ret = devm_add_action_or_reset(dev, dcp_release_rtkit, dcp);
	if (ret)
		goto err_piodma;
	dcp->rtkit_adopted = live;
	dcp_s2r_check_dt(dcp);
	/* After a warm restart its log counters need echoing, or it refuses its next idle. */
	if (dcp->hw.s2r || dcp->hw.s2r_ext)
		apple_rtkit_set_oslog_echo(dcp->rtk, true);
	ret = dcp_secure_port_init(dcp);
	if (ret)
		goto err_piodma;

	if (dcp->hw.adopt_live_session)
		dev_dbg(dev, "negotiating RTKit with the running DCP\n");

	/* Announce host readiness before awaiting external IOP readiness. */
	if (live)
		ret = 0;	/* HELLO and EPMAP happened before the handoff */
	else if (dcp->hw.iomfb_method_profile ==
	    DCP_IOMFB_METHODS_H17P_EXTERNAL)
		ret = apple_rtkit_wake_early_ap(dcp->rtk);
	else if (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP)
		ret = 0;	/* woken in dcp_start_desktop() */
	else
		ret = apple_rtkit_wake(dcp->rtk);
	if (ret) {
		ret = dev_err_probe(dev, ret, "Failed to boot RTKit: %d\n", ret);
		goto err_piodma;
	}
	dcp_secure_port_start(dcp);
session_ready:
	enable_work(&dcp->dimensions_wq);
	schedule_work(&dcp->dimensions_wq);
	dcp_enable_typec_work(dcp);
	av_audiosrv_reports_restart(dcp);
	return 0;

err_piodma:
	dcp_release_piodma_iommu_dev(dcp);
	return ret;
}

static void dcp_ext_give_up(struct apple_dcp *dcp, int err, const char *when);

/*
 * The external processors whose failure must not take the DRM device down:
 * T8122's, T6041's, T6050's and T8142's dcpext, and the J773g's on 27.2. One
 * that fails to probe or bind joins as an unusable pipe (ext_dead), and the
 * other displays go on without it.
 * With every processor failed the DRM device has no pipe and does not bind.
 */
static bool dcp_ext_is_failsafe(struct device_node *np)
{
	return of_device_is_compatible(np, "apple,t8122-dcpext") ||
	       of_device_is_compatible(np, "apple,t6041-dcpext") ||
	       of_device_is_compatible(np, "apple,t6050-dcpext") ||
	       of_device_is_compatible(np, "apple,t8142-dcpext") ||
	       apple_t8132_dcpext_v27_2(np);
}

/*
 * A failsafe dcpext (dcp_ext_is_failsafe()) boots its firmware here. If that
 * fails, it must not take the other displays' DRM device down with it: keep
 * it as an unusable pipe. Its routes have registered by now and cannot be
 * taken back, so a deferral here would be final as well: probe waits for the
 * suppliers bind looks up (dcp_ext_bind_suppliers()) so that none comes here.
 */
static int dcp_comp_bind(struct device *dev, struct device *main, void *data)
{
	struct apple_dcp *dcp = dev_get_drvdata(dev);
	int ret;

	if (READ_ONCE(dcp->ext_dead))
		return 0;
	dcp_peer_bound_26_6(dcp);
	ret = dcp_comp_bind_pipe(dev, main, data);
	if (ret && dcp->ext_failsafe) {
		dcp_ext_give_up(dcp, ret, "bind");
		return 0;
	}
	return ret;
}

/*
 * We need to shutdown DCP before tearing down the display subsystem. Otherwise
 * the DCP will crash and briefly flash a green screen of death.
 */
VISIBLE_IF_KUNIT void dcp_comp_unbind(struct device *dev, struct device *main, void *data)
{
	struct apple_dcp *dcp = dev_get_drvdata(dev);

	if (!dcp)
		return;
	if (IS_ENABLED(CONFIG_APPLE_SOC_SLEEP))
		apple_sleep_v27_unregister(dev);
	dcp_indicator_release(dcp);
	dcp_peer_forget(dcp);
	/*
	 * Stop the native initializer before looking up its owner, including
	 * the dead-session path. Owner allocation may have landed in an open
	 * bind devres group; finish its RPC work while endpoint RX is alive.
	 */
	if (dcp->external_native)
		disable_work_sync(&dcp->external_audio_work);
#if IS_ENABLED(CONFIG_DRM_APPLE_CEC)
	dcp_cec_unregister(dcp);
#endif
	av_audiosrv_quiesce(dcp);
	if (READ_ONCE(dcp->ext_dead))
		return;

	if (iomfb_is_m4(dcp)) {
		WRITE_ONCE(dcp->quiescing, true);
		dcp_backlight_stop(dcp);
		cancel_work_sync(&dcp->bl_register_wq);
		cancel_work_sync(&dcp->bl_update_wq);
		iomfb_m4_quiesce(dcp);
		if (dcp->crtc && !dcp->drm_retained) {
			drm_dev_get(dcp->crtc->base.dev);
			dcp->drm_retained = true;
		}
		dev_warn(dev, "retaining live DCP DMA resources after unbind; reboot required\n");
		return;
	}

	disable_work_sync(&dcp->dimensions_wq);
	dcp_peer_forget(dcp);
	if (dcp->fw_compat == DCP_FIRMWARE_V_26_6) {
		iomfb_v26_6_unbind(dcp);
		return;
	}
	if (dcp->fw_compat == DCP_FIRMWARE_V_14_7) {
		if (dcp->external_native) {
			/* Bind's wait_ready enabled it, as for any HDMI port. */
			if (dcp->hdmi_hpd_irq)
				disable_irq(dcp->hdmi_hpd_irq);
			dcp_disable_typec_work(dcp, true);
			disable_delayed_work_sync(&dcp->external_retry_wq);
			disable_delayed_work_sync(&dcp->swap_watchdog_wq);
			disable_work_sync(&dcp->vblank_wq);
		} else if (!dcp->external) {
			dcp_disable_typec_work(dcp, false);
		}
		iomfb_v14_7_unbind(dcp);
		return;
	}

	if (dcp_is_ext26(dcp))
		cancel_work_sync(&dcp->ext26_blank_work);
	if (dcp->retain_dma) {
		/* No firmware stop is acknowledged: detach host users, never DMA. */
		scoped_guard(mutex, &dcp->iomfb.lock)
			WRITE_ONCE(dcp->quiescing, true);
		cancel_work_sync(&dcp->external_stop_work);
		cancel_delayed_work_sync(&dcp->external_stop_retry_wq);
		if (dcp->crtc && !dcp->drm_retained) {
			drm_dev_get(dcp->crtc->base.dev);
			dcp->drm_retained = true;
		}
		/* Its handler talks to the session this unbind leaves behind. */
		if (dcp->hdmi_hpd_irq)
			disable_irq(dcp->hdmi_hpd_irq);
		iomfb_queue_stop(dcp);
		afk_quiesce(dcp->avep);
		afk_quiesce(dcp->dptxep);
		afk_quiesce(dcp->dptx_controller_ep);
		afk_quiesce(dcp->ibootep);
		afk_quiesce(dcp->systemep);
		afk_quiesce(dcp->dcpavservep);
		/* Auxiliary sleep endpoints retain DMA too, but must drain host work. */
		if (dcp->v27_sleep_transport)
			for (int i = 0; i < ARRAY_SIZE(dcp->sleep_v27_ep); i++)
				afk_quiesce(READ_ONCE(dcp->sleep_v27_ep[i]));
		cancel_delayed_work_sync(&dcp->bl_fallback_wq);
		dcp_backlight_stop(dcp);
		if (dcp->connector_type == DRM_MODE_CONNECTOR_eDP) {
			cancel_work_sync(&dcp->bl_register_wq);
			cancel_work_sync(&dcp->bl_update_wq);
		}
		cancel_delayed_work_sync(&dcp->typec_reconnect_wq);
		/*
		 * Stop the announcement before draining the hotplug work: that
		 * work arms the timeout work, which in turn queues it.
		 */
		scoped_guard(mutex, &dcp->hpd_mutex)
			dcp->announce.stopped = true;
		disable_delayed_work_sync(&dcp->announce_wq);
		dcp_test_point(dcp, DCP_TEST_UNBIND_ANNOUNCE_STOPPED);
		disable_delayed_work_sync(&dcp->swap_watchdog_wq);
		cancel_work_sync(&dcp->vblank_wq);
		if (dcp->connector)
			cancel_work_sync(&dcp->connector->hotplug_wq);
		if (dcp->typec_connector && dcp->typec_connector != dcp->connector)
			cancel_work_sync(&dcp->typec_connector->hotplug_wq);
		dev_warn(dev, "retaining live DCP DMA resources after unbind; reboot required\n");
		return;
	}

	if (dcp->hdmi_hpd_irq)
		disable_irq(dcp->hdmi_hpd_irq);

	dcp_disable_typec_work(dcp, true);
	/* RTKit is released after this unbind callback, and can still deliver
	 * a final swap completion or hotplug while its receive queue drains.
	 * The works are set up at probe; the next bind enables them again.
	 */
	disable_delayed_work_sync(&dcp->swap_watchdog_wq);
	disable_work_sync(&dcp->vblank_wq);
	dcp->vblank_works_disabled = true;

	if (dcp->fixed_connector_type == DRM_MODE_CONNECTOR_eDP) {
		/* Registration runs asynchronously and its devres can belong
		 * to the platform device rather than the component bind group.
		 * Stop callbacks and userspace writes while the CRTC, RTKit and
		 * IOMMU they use are still available. The works are set up at
		 * probe, so cancel rather than disable them: a rebind uses them.
		 * Firmware callbacks may still queue them until the endpoints
		 * are shut down, so they are cancelled again below.
		 */
		cancel_delayed_work_sync(&dcp->bl_fallback_wq);
		dcp_backlight_stop(dcp);
		cancel_work_sync(&dcp->bl_register_wq);
		cancel_work_sync(&dcp->bl_update_wq);
		if (dcp->brightness.bl_dev) {
			devm_backlight_device_unregister(dev, dcp->brightness.bl_dev);
			dcp->brightness.bl_dev = NULL;
		}
	}

	if (!IS_ERR_OR_NULL(dcp->avep)) {
		av_service_disconnect(dcp);
		afk_shutdown(dcp->avep);
		dcp->avep = NULL;
	}

	dcp_fabric_shutdown_dptx(dcp);

	if (!IS_ERR_OR_NULL(dcp->dptx_controller_ep)) {
		afk_shutdown(dcp->dptx_controller_ep);
		dcp->dptx_controller_ep = NULL;
	}

	if (dcp->ibootep) {
		afk_shutdown(dcp->ibootep);
		dcp->ibootep = NULL;
	}

	if (dcp->systemep) {
		afk_shutdown(dcp->systemep);
		dcp->systemep = NULL;
	}

	/*
	 * The auxiliary endpoints a desktop 26.x start brought up, still
	 * routed while their shutdown is acknowledged.
	 */
	for (int i = 0; dcp->desktop && i < ARRAY_SIZE(dcp->desktop->graph); i++) {
		struct apple_dcp_afkep *ep = dcp->desktop->graph[i];

		if (ep) {
			afk_shutdown(ep);
			WRITE_ONCE(dcp->desktop->graph[i], NULL);
		}
	}

	if (dcp->dcpavservep) {
		afk_shutdown(dcp->dcpavservep);
		dpavservep_detach(dcp);
		dcp->dcpavservep = NULL;
	}

	if (dcp->shmem)
		iomfb_shutdown(dcp);

	iomfb_queue_stop(dcp);
	dcp_release_piodma_iommu_dev(dcp);

	cancel_delayed_work_sync(&dcp->bl_fallback_wq);
	dcp_backlight_stop(dcp);
	if (dcp->connector_type == DRM_MODE_CONNECTOR_eDP) {
		cancel_work_sync(&dcp->bl_register_wq);
		cancel_work_sync(&dcp->bl_update_wq);
	}
	/*
	 * Both clocks are released with the bind's devres group. An explicit
	 * devm_clk_put() would also match the NULL devres entry of an absent
	 * optional clock and warn.
	 */
	dcp->clk = NULL;
	dcp->clk_194 = NULL;
	dcp->firmware_clocks = NULL;
	dcp->num_firmware_clocks = 0;
}

static const struct component_ops dcp_comp_ops = {
	.bind	= dcp_comp_bind,
	.unbind	= dcp_comp_unbind,
};

/*
 * A T6030 external processor's fixed (HDMI) output is optional. Its Type-C
 * routes must register whatever happens to that output: every USB-C port
 * lists them and waits for them, as the panel's DRM device waits for this
 * processor. Keep deferring while the HDMI parts may still appear, then go
 * on as a Type-C-only pipe. Elsewhere the error ends the probe, as before.
 */
static int dcp_fixed_output_error(struct apple_dcp *dcp, int err, const char *what)
{
	if (!dcp->external_native)
		return err;
	if (err == -EPROBE_DEFER) {
		err = driver_deferred_probe_check_state(dcp->dev);
		if (err == -EPROBE_DEFER)
			return err;
	}
	dev_err(dcp->dev, "HDMI output unusable (%s: %d); USB-C displays are not affected\n",
		what, err);
	if (dcp->fixed_route_selected)
		mux_control_deselect(dcp->fixed_xbar);
	dcp->fixed_route_selected = false;
	dcp->fixed_xbar = NULL;
	dcp->xbar = NULL;
	if (!IS_ERR_OR_NULL(dcp->typec_mux))
		typec_mux_put(dcp->typec_mux);
	dcp->typec_mux = NULL;
	dcp->phy_managed_by_typec = false;
	/* A requested HPD interrupt stays disabled: nothing enables it now. */
	dcp->hdmi_hpd_irq = 0;
	dcp->hdmi_hpd = NULL;
	dcp->hdmi_pwren = NULL;
	dcp->dp2hdmi_pwren = NULL;
	dcp->phy = NULL;
	dcp->fixed_phy = NULL;
	dcp->fixed_connector_type = DRM_MODE_CONNECTOR_USB;
	dcp->connector_type = DRM_MODE_CONNECTOR_USB;
	return 0;
}

/*
 * A T6030 external processor whose Type-C routes did not register: disable
 * them in the device tree so that the ports stop waiting for them, and add
 * the processor to the DRM device as a pipe that never starts, so that the
 * panel is not held up either.
 */
static int dcp_native_routes_error(struct apple_dcp *dcp, int err)
{
	if (!dcp->external_native)
		return err;
	if (err == -EPROBE_DEFER) {
		err = driver_deferred_probe_check_state(dcp->dev);
		if (err == -EPROBE_DEFER)
			return err;
	}
	dev_err(dcp->dev, "Type-C display routes unusable: %d; USB-C ports go on without this processor\n",
		err);
	dcp_typec_routes_disable(dcp);
	return 0;
}

static void dcp_desktop_phy_off(void *data)
{
	struct phy *phy = data;

	phy_power_off(phy);
	phy_exit(phy);
}

/*
 * The fixed HDMI output of a desktop external processor (T6041 dcpext0, and
 * the J773g's T8132 dcpext0 on 27.2): its DP PHY is powered here, as the
 * boot loader's working sequence does. A
 * Type-C output (dcpext1) has no fixed PHY; the display fabric powers the
 * PHY of the route a port claims (see dcp_typec_phy_on()).
 */
static int dcp_desktop_probe_routes(struct apple_dcp *dcp)
{
	struct device *dev = dcp->dev;
	int ret;

	if (!dcp_desktop_external(dcp) || !dcp->phy)
		return 0;

	ret = phy_init(dcp->phy);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to initialize dp-phy\n");
	ret = phy_power_on(dcp->phy);
	if (ret) {
		phy_exit(dcp->phy);
		return dev_err_probe(dev, ret, "Failed to power on dp-phy\n");
	}
	ret = devm_add_action_or_reset(dev, dcp_desktop_phy_off, dcp->phy);
	if (ret)
		return ret;
	msleep(25);
	return 0;
}

/*
 * An adopted T8132 dcpext offers its Type-C routes. It is no component of
 * the DRM device (its outputs are added by t8132_ext_drm.c): the routes
 * follow the port modes, refuse DP alt mode and get no apple_connector (see
 * dcp_typec_route_set() and dcp_typec_port_unusable()). Its route suppliers were there before the
 * adoption, see dcp_platform_probe_t8132_ext(). A failure leaves the routes
 * disabled, so the port controllers do not wait for them; the adopted
 * session stays.
 */
static void dcp_t8132_ext_routes(struct apple_dcp *dcp)
{
	struct device_node *routes __free(device_node) =
		of_get_child_by_name(dcp->dev->of_node, "typec-routes");
	int ret;

	if (!dcp_typec_routes_available(routes)) {
		dev_info(dcp->dev, "no Type-C display routes enabled\n");
		return;
	}
	/*
	 * A Thunderbolt DP tunnel's DPTX connect runs from the Type-C reconnect
	 * work, which component bind would otherwise enable (as for the manual
	 * T6030 external path). Enabled before the routes are, since a tunnel
	 * can claim one as soon as it is registered; disabled again on remove.
	 */
	enable_delayed_work(&dcp->typec_reconnect_wq);
	ret = dcp_register_typec_routes(dcp);
	if (ret) {
		dev_err(dcp->dev, "Type-C display routes not registered: %d; USB goes on without them\n",
			ret);
		disable_delayed_work_sync(&dcp->typec_reconnect_wq);
		dcp_typec_routes_disable(dcp);
		return;
	}
	dev_info(dcp->dev, "%u Type-C display route(s) registered, no DP alt mode\n",
		 dcp->nr_typec_routes);
}

static int dcp_s2r_pm_register(struct apple_dcp *dcp);

/* A DCP node with apple,sleep-host-stop: the SoC's sleep needs the display stopped from here. */
static bool dcp_sleep_host_stop;
static bool dcp_sleep_host_stop_missing;
static struct apple_dcp *dcp_t6041_host;

static void dcp_t6041_host_release(void *data)
{
	struct apple_dcp *dcp = data;

	if (READ_ONCE(dcp_t6041_host) == dcp) {
		WRITE_ONCE(dcp_sleep_host_stop, false);
		WRITE_ONCE(dcp_t6041_host, NULL);
	}
}

#define DCP_T6041_MAX_PMGR_MAPS 16

struct dcp_t6041_pmgr_map {
	struct device_node *np;
	void __iomem *base;
	resource_size_t size;
};

struct dcp_t6041_pmgr_cache {
	struct dcp_t6041_pmgr_map maps[DCP_T6041_MAX_PMGR_MAPS];
	unsigned int count;
};

static void dcp_t6041_iounmap(void *base)
{
	iounmap((__force void __iomem *)base);
}

static void dcp_t6041_pmgr_cache_put(struct dcp_t6041_pmgr_cache *cache)
{
	unsigned int i;

	for (i = 0; i < cache->count; i++)
		of_node_put(cache->maps[i].np);
}

static void __iomem *dcp_t6041_map_reg(struct device *dev, struct device_node *np,
				       const char *name, resource_size_t min_size,
				       resource_size_t *out_size)
{
	struct resource res;
	resource_size_t size;
	void __iomem *base;
	int index;

	index = of_property_match_string(np, "reg-names", name);
	if (index < 0)
		return IOMEM_ERR_PTR(index);
	if (of_address_to_resource(np, index, &res))
		return IOMEM_ERR_PTR(-EINVAL);
	size = resource_size(&res);
	if (size < min_size) {
		dev_err(dev, "%pOF reg '%s' too small (%pa < %pa)\n",
			np, name, &size, &min_size);
		return IOMEM_ERR_PTR(-EINVAL);
	}

	/* Shared with the PMGR, PMC and fabric drivers, so not claimed. */
	base = devm_ioremap(dev, res.start, size);
	if (!base)
		return IOMEM_ERR_PTR(-ENOMEM);
	if (out_size)
		*out_size = size;

	return base;
}

static void __iomem *dcp_t6041_map_ps_node(struct device *dev,
					   struct dcp_t6041_pmgr_cache *cache,
					   struct device_node *ps_np)
{
	struct device_node *pmgr_np __free(device_node) = of_get_parent(ps_np);
	struct dcp_t6041_pmgr_map *map = NULL;
	struct resource res;
	resource_size_t size;
	void __iomem *base;
	unsigned int i;
	u32 off;
	int ret;

	if (!pmgr_np) {
		dev_err(dev, "%pOF has no parent pmgr node\n", ps_np);
		return IOMEM_ERR_PTR(-EINVAL);
	}
	if (of_property_read_u32_index(ps_np, "reg", 0, &off)) {
		dev_err(dev, "%pOF missing reg offset\n", ps_np);
		return IOMEM_ERR_PTR(-EINVAL);
	}

	for (i = 0; i < cache->count; i++) {
		if (cache->maps[i].np == pmgr_np) {
			map = &cache->maps[i];
			break;
		}
	}

	if (!map) {
		if (cache->count >= ARRAY_SIZE(cache->maps)) {
			dev_err(dev, "too many distinct pmgr parents for %pOF\n", ps_np);
			return IOMEM_ERR_PTR(-ENOSPC);
		}
		if (of_address_to_resource(pmgr_np, 0, &res)) {
			dev_err(dev, "%pOF missing parent pmgr reg\n", pmgr_np);
			return IOMEM_ERR_PTR(-EINVAL);
		}
		size = resource_size(&res);
		/* Shared with the PMGR driver, so mapped via of_iomap without claiming. */
		base = of_iomap(pmgr_np, 0);
		if (!base)
			return IOMEM_ERR_PTR(-ENOMEM);
		ret = devm_add_action_or_reset(dev, dcp_t6041_iounmap, (__force void *)base);
		if (ret)
			return IOMEM_ERR_PTR(ret);

		map = &cache->maps[cache->count++];
		map->np = of_node_get(pmgr_np);
		map->base = base;
		map->size = size;
	}

	if ((off & 3) || off > map->size || map->size - off < sizeof(u32)) {
		dev_err(dev, "%pOF reg offset %#x out of bounds for %pOF (%pa)\n",
			ps_np, off, pmgr_np, &map->size);
		return IOMEM_ERR_PTR(-EINVAL);
	}

	return map->base + off;
}

static int dcp_t6041_parse_chain(struct device *dev, struct dcp_t6041_power *pwr,
				 struct dcp_t6041_pmgr_cache *cache,
				 struct device_node *child,
				 resource_size_t gapf_size,
				 resource_size_t pg_size,
				 resource_size_t pg_aux_size,
				 struct dcp_t6041_chain *chain)
{
	struct of_phandle_args args;
	resource_size_t pg_lim;
	void __iomem *pg_base;
	u32 gapf_off, pg_off[2];
	bool pg_aux;
	int count, i;

	if (of_property_read_u32(child, "reg", &chain->reg)) {
		dev_err(dev, "%pOF missing reg\n", child);
		return -EINVAL;
	}
	if (of_property_read_string(child, "label", &chain->name))
		chain->name = child->name;

	chain->is_main = of_property_read_bool(child, "apple,main-chain");
	pg_aux = of_property_read_bool(child, "apple,pwrgate-aux");

	if (of_property_read_u32(child, "apple,gapf-offset", &gapf_off) ||
	    (gapf_off & 3) || gapf_off > gapf_size || gapf_size - gapf_off < sizeof(u32)) {
		dev_err(dev, "%pOF invalid apple,gapf-offset\n", child);
		return -EINVAL;
	}
	chain->gapf = pwr->gapf + gapf_off;

	pg_base = pg_aux ? pwr->pwrgate_aux : pwr->pwrgate;
	pg_lim = pg_aux ? pg_aux_size : pg_size;
	if (of_property_read_u32_array(child, "apple,pwrgate-offsets", pg_off, 2) ||
	    (pg_off[0] & 3) || pg_off[0] > pg_lim || pg_lim - pg_off[0] < sizeof(u32) ||
	    (pg_off[1] & 3) || pg_off[1] > pg_lim || pg_lim - pg_off[1] < sizeof(u32)) {
		dev_err(dev, "%pOF invalid apple,pwrgate-offsets\n", child);
		return -EINVAL;
	}
	chain->pg_a = pg_base + pg_off[0];
	chain->pg_b = pg_base + pg_off[1];

	if (of_property_present(child, "apple,fabric-domain")) {
		struct device_node *fab_np __free(device_node) =
			of_parse_phandle(child, "apple,fabric-domain", 0);

		if (!fab_np) {
			dev_err(dev, "%pOF invalid apple,fabric-domain\n", child);
			return -EINVAL;
		}
		chain->fabric = dcp_t6041_map_ps_node(dev, cache, fab_np);
		if (IS_ERR(chain->fabric))
			return PTR_ERR(chain->fabric);
	} else if (chain->is_main) {
		dev_err(dev, "%pOF main chain missing apple,fabric-domain\n", child);
		return -EINVAL;
	}

	count = of_count_phandle_with_args(child, "power-domains", "#power-domain-cells");
	if (count < 3) {
		dev_err(dev, "%pOF needs at least 3 power-domains (got %d)\n", child, count);
		return -EINVAL;
	}

	chain->domains = devm_kcalloc(dev, count, sizeof(*chain->domains), GFP_KERNEL);
	if (!chain->domains)
		return -ENOMEM;
	chain->num_domains = count;

	for (i = 0; i < count; i++) {
		int ret = of_parse_phandle_with_args(child, "power-domains",
						     "#power-domain-cells", i, &args);
		void __iomem *reg;

		if (ret) {
			dev_err(dev, "%pOF power-domains[%d] parse failed: %d\n", child, i, ret);
			return ret;
		}
		reg = dcp_t6041_map_ps_node(dev, cache, args.np);
		of_node_put(args.np);
		if (IS_ERR(reg))
			return PTR_ERR(reg);
		chain->domains[i] = reg;
	}

	if (chain->is_main && count > 3) {
		chain->child_saved = devm_kcalloc(dev, count - 3, sizeof(*chain->child_saved),
						  GFP_KERNEL);
		if (!chain->child_saved)
			return -ENOMEM;
	}

	return 0;
}

static int dcp_t6041_map_power(struct apple_dcp *dcp)
{
	struct device *dev = dcp->dev;
	struct device_node *np __free(device_node) =
		of_parse_phandle(dev->of_node, "apple,display-power", 0);
	struct dcp_t6041_power *pwr = &dcp->t6041_power;
	struct dcp_t6041_pmgr_cache cache = {};
	resource_size_t pg_size = 0, pg_aux_size = 0, gapf_size = 0;
	const struct {
		const char *name;
		void __iomem **dst;
		resource_size_t min_size;
		resource_size_t *out_size;
	} regs[] = {
		{ "pmc-dcp",     &pwr->pmc_dcp,     0x8, NULL },
		{ "pwrgate",     &pwr->pwrgate,     0x4, &pg_size },
		{ "pwrgate-aux", &pwr->pwrgate_aux, 0x4, &pg_aux_size },
		{ "gapf",        &pwr->gapf,        0x4, &gapf_size },
		{ "axi2af",      &pwr->axi2af,      0xc, NULL },
	};
	unsigned int nchains = 0, idx = 0, main_count = 0, i, j;
	int ret;

	if (!np)
		return -ENODEV;
	if (!of_device_is_compatible(np, "apple,t6041-display-power"))
		return -EINVAL;

	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		void __iomem *base = dcp_t6041_map_reg(dev, np, regs[i].name,
						       regs[i].min_size, regs[i].out_size);

		if (IS_ERR(base)) {
			dev_err(dev, "apple,display-power reg '%s' failed: %ld\n",
				regs[i].name, PTR_ERR(base));
			ret = PTR_ERR(base);
			goto err;
		}
		*regs[i].dst = base;
	}

	for_each_available_child_of_node_scoped(np, child) {
		if (!of_node_name_eq(child, "chain"))
			continue;
		nchains++;
	}
	if (!nchains) {
		dev_err(dev, "%pOF has no chain child nodes\n", np);
		ret = -EINVAL;
		goto err;
	}

	pwr->chains = devm_kcalloc(dev, nchains, sizeof(*pwr->chains), GFP_KERNEL);
	if (!pwr->chains) {
		ret = -ENOMEM;
		goto err;
	}
	pwr->num_chains = nchains;

	for_each_available_child_of_node_scoped(np, child) {
		if (!of_node_name_eq(child, "chain"))
			continue;
		ret = dcp_t6041_parse_chain(dev, pwr, &cache, child,
					    gapf_size, pg_size, pg_aux_size,
					    &pwr->chains[idx]);
		if (ret)
			goto err;
		if (pwr->chains[idx].is_main)
			main_count++;
		idx++;
	}

	if (main_count != 1) {
		dev_err(dev, "%pOF expected exactly 1 apple,main-chain, got %u\n",
			np, main_count);
		ret = -EINVAL;
		goto err;
	}

	/* Order chains by ascending reg address so lowering order matches DT. */
	for (i = 1; i < nchains; i++) {
		struct dcp_t6041_chain key = pwr->chains[i];

		for (j = i; j > 0 && pwr->chains[j - 1].reg > key.reg; j--)
			pwr->chains[j] = pwr->chains[j - 1];
		pwr->chains[j] = key;
	}
	for (i = 1; i < nchains; i++) {
		if (pwr->chains[i].reg == pwr->chains[i - 1].reg) {
			dev_err(dev, "%pOF duplicate chain reg %u\n",
				np, pwr->chains[i].reg);
			ret = -EINVAL;
			goto err;
		}
	}
	for (i = 0; i < nchains; i++) {
		if (pwr->chains[i].is_main) {
			pwr->main_chain = &pwr->chains[i];
			break;
		}
	}

	dcp_t6041_pmgr_cache_put(&cache);
	return 0;

err:
	dcp_t6041_pmgr_cache_put(&cache);
	memset(pwr, 0, sizeof(*pwr));
	return ret;
}

/*
 * T8132 (Mac mini, J773g) external processor on firmware 27.2, admitted by
 * dcp_check_firmware_version(): what the T6041 dcpext gets on that firmware
 * (see dcp_platform_probe_pipe()), whatever hw data the compatible matched.
 * - firmware_dma_bits 41: its firmware DART's window (ADT dart-dcpext0
 *   vm-base 1 TiB, vm-size-23 64 GiB; apple,dma-range <0x100 0 0x10 0>)
 *   ends at 1 TiB + 64 GiB, which takes 41 bits, as on T6041.
 * - num_dptx_ports 2: the dcpdptx-port-epic units 0 and 1 every external
 *   processor of this generation has (T6041's, and T8132's own on the M4
 *   path); the fixed HDMI port is unit 0.
 * - adopt_live_session: iBoot leaves it running with the 27.2 image
 *   loaded (ADT pre-loaded = running = 1), as the boot loader hands it
 *   over; Linux never starts its CPU.
 * - sink_metadata_edid: the display it finds at boot is its first sink,
 *   as on the T6041 dcpext.
 * No sleep support: neither a firmware-27 sleep nor a link release has run
 * on this processor.
 */
static const struct apple_dcp_hw_data apple_dcp_hw_t8132_dcpext_v27 = {
	.firmware_dma_bits = 41,
	.num_dptx_ports = 2,
	.adopt_live_session = true,
	.firmware_compat = DCP_FIRMWARE_V_27_0,
	.sink_metadata_edid = true,
};

/*
 * T8132 internal display processor on firmware 27.2, admitted by
 * dcp_check_firmware_version(), whatever hw data its compatible matched:
 * - firmware_dma_bits 41: its firmware DART's window (apple,dma-range
 *   <0x100 0 0x10 0>, 1 TiB + 64 GiB) takes 41 bits, as the dcpext's does.
 * - num_dptx_ports 0: it drives the panel only.
 * - adopt_live_session: iBoot leaves it running with the 27.2 image and the
 *   panel lit; Linux never starts its CPU.
 * - s2r: the firmware-27 stop (iomfb_v27.c) for DPMS off and deep sleep,
 *   with the 27.2 table's calls and the power words its device tree names
 *   (dcp_s2r_layout_from_dt()). It has no secure mailbox.
 */
static const struct apple_dcp_hw_data apple_dcp_hw_t8132_v27 = {
	.firmware_dma_bits = 41,
	.num_dptx_ports = 0,
	.adopt_live_session = true,
	.firmware_compat = DCP_FIRMWARE_V_27_0,
	.s2r = true,
	.s2r_no_secure_port = true,
};

static int dcp_platform_probe_pipe(struct platform_device *pdev)
{
	const struct apple_dcp_hw_data *hw = of_device_get_match_data(&pdev->dev);
	enum dcp_firmware_version fw_compat;
	struct device *dev = &pdev->dev;
	struct apple_dcp *dcp;
	int ret, surf, num_surfs;
	bool routes_failed = false;
	u32 surf_en;
	u32 mux_index;

	if (dcp_session_retained(dev))
		return dev_err_probe(dev, -EBUSY, "Previous live DCP session requires a reboot\n");

	/* Reject unsupported external firmware before replacing the boot display. */
	if (of_device_is_compatible(dev->of_node, "apple,t8140-dcpext") &&
	    !dcp_h17p_external_supported(dev->of_node)) {
		dev_err(dev, "Unsupported external display hardware or firmware handoff\n");
		return -ENODEV;
	}

	fw_compat = dcp_check_firmware_version(dev);
	if (fw_compat == DCP_FIRMWARE_UNKNOWN) {
		/*
		 * The firmware does not change until the next boot, so this
		 * processor never registers its Type-C display routes: disable
		 * them, so that the port controllers that name them as their
		 * mode switch do not wait for them, and USB on the ports goes on.
		 */
		dcp_typec_routes_disable_dev(dev);
		return -ENODEV;
	}
	if (fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP ||
	    (fw_compat == DCP_FIRMWARE_V_27_0 &&
	     of_device_is_compatible(dev->of_node, "apple,t6041-dcp"))) {
		ret = dcp_validate_t6041_dt(dev);
		if (ret)
			return ret;
	}

	/*
	 * Every address this processor's firmware is given is a DVA it reaches
	 * through its DART. A processor that names a DART but was left without
	 * an IOMMU domain (the IOMMU driver did not take it) would get physical
	 * addresses from the DMA API's direct path, which its DART would then
	 * translate as DVAs, into whatever those happen to map: refuse it.
	 */
	if (of_property_present(dev->of_node, "iommus") && !device_iommu_mapped(dev))
		return dev_err_probe(dev, -ENODEV,
				     "no IOMMU domain; not handing the firmware untranslated DMA addresses\n");

	/* Check for "apple,bw-scratch" to avoid probing appledrm with outdated
	 * device trees. This prevents replacing simpledrm and ending up without
	 * display.
	 */
	if (fw_compat != DCP_FIRMWARE_V_14_7 &&
	    fw_compat != DCP_FIRMWARE_V_26_6 &&
	    fw_compat != DCP_FIRMWARE_V_27_0 &&
	    fw_compat != DCP_FIRMWARE_M4 &&
	    !of_property_present(dev->of_node, "apple,bw-scratch") &&
	    !hw->firmware_clock)
		return dev_err_probe(dev, -ENODEV, "Incompatible devicetree! "
			"Use devicetree matching this kernel.\n");

	dcp = kzalloc_obj(*dcp);
	if (!dcp)
		return -ENOMEM;
	ret = devm_add_action_or_reset(dev, dcp_release_context, dcp);
	if (ret)
		return ret;

	INIT_LIST_HEAD(&dcp->swapped_out_fbs);
	mutex_init(&dcp->swapped_out_fbs_lock);
	xa_init(&dcp->fb_mirrors);
	mutex_init(&dcp->fb_mirror_lock);
	init_completion(&dcp->v27_wake_video);
	init_completion(&dcp->v27_wake_hotplug);
	ret = dcp_backlight_init(dcp, dev);
	if (ret)
		return ret;
	iomfb_queue_init(dcp);

	dcp->fw_compat = fw_compat;
	dcp->v27_j714s = fw_compat == DCP_FIRMWARE_V_27_0 &&
			 apple_t6050_sleep_property("apple,display-method-sleep");
	/*
	 * Probe-lifetime like the desktop state: component bind opens a devres
	 * group on this device and releases it on failure or unbind.
	 */
	if (!iomfb_is_m4(dcp)) {
		struct device_node *panel_np =
			of_get_compatible_child(dev->of_node, "apple,panel-mini-led") ?:
			of_get_compatible_child(dev->of_node, "apple,panel");

		if (panel_np) {
			of_node_put(panel_np);
			dcp->panel_identity = devm_kzalloc(dev, sizeof(*dcp->panel_identity),
							   GFP_KERNEL);
			if (!dcp->panel_identity)
				return -ENOMEM;
		}
	}
	if (fw_compat == DCP_FIRMWARE_V_27_0) {
		char compat_str[DCP_FW_VERSION_STR_LEN];

		/* Checked by dcp_check_firmware_version(). */
		dcp_read_fw_version(dev, "apple,firmware-compat", compat_str);
		dcp->v27_methods = iomfb_v27_methods(compat_str);
		if (dcp->v27_j714s) {
			const struct dcp_method_entry *own =
				iomfb_v27_methods_j714s(dev, dcp->v27_methods);

			if (own) {
				dcp->v27_methods = own;
				dcp->v27_a407 = true;
			}
		}
	}
	if (fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP) {
		dcp->desktop = devm_kzalloc(dev, sizeof(*dcp->desktop), GFP_KERNEL);
		if (!dcp->desktop)
			return -ENOMEM;
		/*
		 * The opaque client identity of the IOMFB calls.  The firmware's
		 * own client passes a kernel pointer there; pass a random value
		 * of the same shape instead.
		 */
		dcp->desktop->client = GENMASK_ULL(63, 48) |
				       (get_random_u64() & GENMASK_ULL(47, 4));
	}
	dcp->ext_failsafe = dcp_ext_is_failsafe(dev->of_node);
	dcp->dcpext = of_device_is_compatible(dev->of_node, "apple,dcpext");
	dcp->external = of_device_is_compatible(dev->of_node, "apple,t6030-dcpext");
	dcp->desktop_external = dcp_desktop_external_node(dev->of_node);
	dcp->external_native = dcp->external && dcp_t6030_ext_native(dev->of_node);
	/*
	 * J714s: the internal panel's processor suspends and resumes asynchronously, not in
	 * the device list's order. After a deep sleep, its restart and its first frame wait only
	 * for its suppliers (DARTs, mailbox, power domains) through their device links, not for
	 * every device that happens to resume before it. The DRM device is a consumer of every
	 * DCP (apple_drv.c), so it still suspends before this processor and resumes after it.
	 * The external processors stay in order: their sleep steps reach Type-C, the PHYs and
	 * the tunnels without device links.
	 */
	if (dcp->v27_j714s && dcp->panel_identity && !dcp->external)
		device_enable_async_suspend(dev);
	dcp_external_audio_init(dcp);
	dcp->dev = dev;
	/*
	 * Type-C and Thunderbolt routes can be activated as soon as they are
	 * registered below, before the DRM device binds.
	 */
	dcp_modes_init(dcp);
	/* Registered before callback resources, so they drain before the catalog. */
	ret = devm_add_action_or_reset(dev, dcp_modes_release, dcp);
	if (ret)
		return ret;
	mutex_init(&dcp->hpd_mutex);
	mutex_init(&dcp->external_lock);
	INIT_WORK(&dcp->external_stop_work, dcp_external_stop_work);
	INIT_DELAYED_WORK(&dcp->external_stop_retry_wq, dcp_external_stop_retry);
	mutex_init(&dcp->tb_lock);
	dcp_fabric_init(dcp);
	spin_lock_init(&dcp->mode_state.lock);
	spin_lock_init(&dcp->metadata.lock);
	spin_lock_init(&dcp->hdr.lock);
	dcp->active_color.score = -1;
	mutex_init(&dcp->dcpavserv.lock);
	INIT_WORK(&dcp->dcpavserv.close_wq, dcpavserv_close_work);
	ret = dcpavserv_edid_retry_init(dcp);
	if (ret)
		return ret;
	dcp->hw = *(struct apple_dcp_hw_data *)of_device_get_match_data(dev);
	dcp_apply_dt_profile(dcp);
	/* The link report: on the board it has run on (dcp_j714s_ext()). */
	if (!dcp_j714s_ext(dev))
		dcp->hw.link_report = false;
	/*
	 * T8142 on firmware 27 runs as the T6050's firmware-27 instance, with
	 * the default method profile: with H17G every swap fails with status 4.
	 */
	if (fw_compat == DCP_FIRMWARE_V_27_0 &&
	    of_device_is_compatible(dev->of_node, "apple,t8142-dcp"))
		dcp->hw.iomfb_method_profile = DCP_IOMFB_METHODS_DEFAULT;
	/*
	 * The T8122 external processor on firmware 27: the boot loader leaves
	 * it unpowered (its DISPEXT domains are off at handoff), so Linux
	 * starts it as on 14.7, with the firmware-27 endpoints and both DPTX
	 * port services. Its DART window is the internal panel's, which the
	 * display gate copied onto its DARTs (gate_t8122_dcpext_alias()):
	 * 0x100_0000_0000 + 64 GiB, so 41-bit firmware DMA addressing as there.
	 */
	if (fw_compat == DCP_FIRMWARE_V_27_0 &&
	    of_device_is_compatible(dev->of_node, "apple,t8122-dcpext")) {
		if (!dcp->hw.firmware_dma_bits)
			dcp->hw.firmware_dma_bits = 41;
		dcp->hw.num_dptx_ports = 2;
		dcp->hw.fw_14_7_endpoints = false;
		dcp->hw.adopt_live_session = false;
	}
	if (fw_compat == DCP_FIRMWARE_V_27_0 &&
	    of_device_is_compatible(dev->of_node, "apple,t6041-dcpext")) {
		if (!dcp->hw.firmware_dma_bits)
			dcp->hw.firmware_dma_bits = 41;
		dcp->hw.num_dptx_ports = 2;
		dcp->hw.adopt_live_session = true;
		dcp->hw.sink_metadata_edid = true;
		/* Its ports where they have been opened so far, see dcp_v27_dptx_layout(). */
		dcp->hw.dptx_endpoint = DPTX_ENDPOINT_V2;
	}
	if (fw_compat == DCP_FIRMWARE_V_27_0 &&
	    of_device_is_compatible(dev->of_node, "apple,t8132-dcpext"))
		dcp->hw = apple_dcp_hw_t8132_dcpext_v27;
	if (fw_compat == DCP_FIRMWARE_V_27_0 &&
	    of_device_is_compatible(dev->of_node, "apple,t8132-dcp"))
		dcp->hw = apple_dcp_hw_t8132_v27;
	/*
	 * A stop needs power words: a static layout, or the device tree's (see
	 * dcp_s2r_layout_from_dt(), offered by default). A SoC whose static words are only
	 * derived (hw.s2r_untested, T8142) is offered it only when asked for, and only on
	 * firmware 27.0, whose calls are the ones that ran with them.
	 */
	if (dcp->hw.s2r && ((!dcp->hw.s2r_layout &&
			     !of_property_present(dev->of_node, "apple,display-power")) ||
			    (dcp->hw.s2r_untested &&
			     (!s2r_untested || fw_compat != DCP_FIRMWARE_V_27_0))))
		dcp->hw.s2r = false;
	dcp->v27_sleep_transport = dcp_v27_sleep_transport_supported(dcp);
	/* The display such a processor finds at boot is its first sink. */
	if (dcp_sink_metadata(dcp))
		dcp_desktop_metadata_new_sink(dcp);
	if (of_device_is_compatible(dev->of_node, "apple,t8122-dcpext") &&
	    fw_compat == DCP_FIRMWARE_H17P) {
		dcp->hw.iomfb_method_profile = DCP_IOMFB_METHODS_J613_EXT26;
		dcp->hw.adopt_live_session = true;
		dcp->hw.fw_14_7_endpoints = false;
		init_completion(&dcp->ext26_link_ready);
		init_completion(&dcp->ext26_ready);
		INIT_WORK(&dcp->ext26_blank_work, dcp_ext26_blank_work);
		INIT_LIST_HEAD(&dcp->ext26_retained);
		dcp->coproc_reg = devm_platform_ioremap_resource_byname(pdev, "coproc");
		if (IS_ERR(dcp->coproc_reg))
			return PTR_ERR(dcp->coproc_reg);
		dev_dbg(dev, "native26 probe carrier: control=%#x status=%#x; firmware CPU lease supplied by loader\n",
			 readl(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL),
			 readl(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_STATUS));
	}

	if (dcp->hw.iomfb_method_profile ==
	    DCP_IOMFB_METHODS_H17P_EXTERNAL) {
		if (!dcp->hw.firmware_clock ||
		    !apple_dcp_external_bw_valid(resource_size(dcp->hw.firmware_clock),
					 dcp->hw.firmware_scratch,
					 dcp->hw.firmware_request))
			return dev_err_probe(dev, -EINVAL,
					     "Invalid external profile bandwidth resources\n");
		iomfb_pause_presentation(dcp, true);
	}

	/* The domain use must survive driver-core DMA cleanup for a live session. */
	ret = iommu_device_use_default_domain(dev);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, dcp_release_dma_domain, dcp);
	if (ret)
		return ret;
	dcp->fixed_connector_type = dcp_connector_type_from_dt(dev->of_node);
	dcp->connector_type = dcp->fixed_connector_type;
	of_property_read_u32(dev->of_node, "apple,dcp-index", &dcp->index);
	if (of_device_is_compatible(dev->of_node, "apple,t8142-dcpext") &&
	    (dcp->index < 1 || dcp->index > 2))
		return dev_err_probe(dev, -EINVAL, "invalid external display index\n");
	of_property_read_u32(dev->of_node, "apple,dcp-endpoint", &dcp->peer_endpoint);
	if (of_property_read_bool(dev->of_node, "apple,typec-hybrid-first"))
		dcp_typec_hybrid_first_dt();
	if (of_property_read_bool(dev->of_node, "apple,sleep-host-stop")) {
		ret = dcp_t6041_map_power(dcp);
		if (ret) {
			dev_err(dev,
				"apple,display-power unusable (%d): host-driven sleep disabled\n",
				ret);
			WRITE_ONCE(dcp_sleep_host_stop_missing, true);
		} else {
			dcp->sleep_host_stop = true;
			WRITE_ONCE(dcp_t6041_host, dcp);
			WRITE_ONCE(dcp_sleep_host_stop, true);
			ret = devm_add_action_or_reset(dev, dcp_t6041_host_release, dcp);
			if (ret)
				return ret;
		}
	}
	of_property_read_u32(dev->of_node, "apple,dptx-phy", &dcp->dptx_phy);
	of_property_read_u32(dev->of_node, "apple,dptx-die", &dcp->dptx_die);
	dcp->fixed_dptx_phy = dcp->dptx_phy;
	mutex_init(&dcp->s2r_dart_lock);
	init_completion(&dcp->s2r_dart_done);
	init_completion(&dcp->s2r_hpd_done);
	init_completion(&dcp->typec_iomfb_hpd_ready);
	INIT_DELAYED_WORK(&dcp->typec_reconnect_wq,
			  dcp_typec_reconnect_work);
	INIT_DELAYED_WORK(&dcp->link_recovery_wq, dcp_link_recovery_work);
	mutex_init(&dcp->tb_event_lock);
	INIT_WORK(&dcp->tb_event_work, dcp_tb_event_work);
	INIT_DELAYED_WORK(&dcp->placeholder_edid_wq,
			  dcp_placeholder_edid_work);
	INIT_DELAYED_WORK(&dcp->typec_relink_wq, dcp_typec_relink_work);
	spin_lock_init(&dcp->relink_lock);
	INIT_DELAYED_WORK(&dcp->announce_wq, dcp_announce_work);
	INIT_DELAYED_WORK(&dcp->bl_fallback_wq, dcp_work_backlight_fallback);
	/* System sleep and shutdown cancel these even if no bind succeeded. */
	INIT_WORK(&dcp->vblank_wq, dcp_delayed_vblank);
	INIT_DELAYED_WORK(&dcp->swap_watchdog_wq, dcp_swap_watchdog);
	INIT_WORK(&dcp->s2r_prewarm_work, dcp_s2r_prewarm_work);
	INIT_DELAYED_WORK(&dcp->s2r_prewarm_off_wq, dcp_s2r_prewarm_off_work);
	mutex_init(&dcp->s2r_prewarm_lock);
	INIT_WORK(&dcp->bl_register_wq, dcp_work_register_backlight);
	INIT_WORK(&dcp->bl_update_wq, dcp_work_update_backlight);
	mutex_init(&dcp->bl_register_mutex);
	/* Balanced by enable at successful component bind. */
	disable_delayed_work(&dcp->typec_reconnect_wq);
	disable_delayed_work(&dcp->placeholder_edid_wq);
	disable_delayed_work(&dcp->typec_relink_wq);
	disable_delayed_work(&dcp->announce_wq);
	disable_delayed_work(&dcp->link_recovery_wq);
	disable_work(&dcp->tb_event_work);
	dcp->announce.stopped = true;
	/*
	 * A native external pipe's bind enables these; firmware callbacks may
	 * come before it. The 26.6 panel never uses them.
	 */
	if (dcp->external_native || fw_compat == DCP_FIRMWARE_V_26_6) {
		disable_work(&dcp->vblank_wq);
		disable_delayed_work(&dcp->swap_watchdog_wq);
	}

	platform_set_drvdata(pdev, dcp);
	ret = dcp_s2r_pm_register(dcp);
	if (ret)
		return ret;

	if (iomfb_is_m4(dcp)) {
		dcp->fixed_connector_type = DRM_MODE_CONNECTOR_eDP;
		dcp->connector_type = DRM_MODE_CONNECTOR_eDP;
		bitmap_zero(dcp->iomfb_surfaces, DCP_MAX_PLANES);
		set_bit(0, dcp->iomfb_surfaces);
		ret = iomfb_m4_init(dcp);
		if (ret)
			return ret;
		/*
		 * An external DCP is no component of the DRM device. Once
		 * adoption starts, its session outlives the device.
		 */
		if (of_device_is_compatible(dev->of_node, "apple,t8132-dcpext")) {
			ret = dcp_pin_live_session(dcp);
			if (!ret)
				ret = iomfb_m4_adopt_external(dcp);
			if (!ret)
				dcp_t8132_ext_routes(dcp);
			return ret;
		}
		return component_add(dev, &dcp_comp_ops);
	}
	if (fw_compat == DCP_FIRMWARE_V_26_6) {
		ret = iomfb_v26_6_probe(dcp);
		if (ret)
			return ret;
	}
	if (fw_compat == DCP_FIRMWARE_V_14_7 && !dcp->external) {
		ret = iomfb_v14_7_probe(dcp);
		if (ret)
			return ret;
	}
	if (dcp->external)
		dcp->hw.num_dptx_ports = 2;

	dcp->phy = devm_phy_optional_get(dev, "dp-phy");
	if (IS_ERR(dcp->phy) && dcp->external_native) {
		ret = dcp_fixed_output_error(dcp, PTR_ERR(dcp->phy), "dp-phy");
		if (ret)
			return ret;
	}
	if (IS_ERR(dcp->phy)) {
		dev_err(dev, "Failed to get dp-phy: %ld\n", PTR_ERR(dcp->phy));
		return PTR_ERR(dcp->phy);
	}
	dcp->fixed_phy = dcp->phy;

	if (fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP ||
	    (fw_compat == DCP_FIRMWARE_V_27_0 && dcp->desktop_external)) {
		ret = dcp_desktop_probe_routes(dcp);
		if (ret)
			return ret;
	}

	bitmap_zero(dcp->iomfb_surfaces, DCP_MAX_PLANES);
	if (!of_property_present(dev->of_node, "apple,iomfb-surfaces"))
		num_surfs = 0;
	else
		num_surfs = of_property_count_elems_of_size(dev->of_node,
						    "apple,iomfb-surfaces",
						    sizeof(u32));

	if (fw_compat == DCP_FIRMWARE_V_14_7 || fw_compat == DCP_FIRMWARE_V_26_6) {
		set_bit(0, dcp->iomfb_surfaces);
	} else if (num_surfs == 0 || num_surfs == -ENODATA) {
		set_bit(0, dcp->iomfb_surfaces);
		set_bit(1, dcp->iomfb_surfaces);
	} else if (num_surfs < 0) {
		return num_surfs;
	} else if (num_surfs > DCP_MAX_PLANES) {
		dev_err(dev, "Number of iomfb-surfaces (%d) exceeds DCP_MAX_PLANES\n",
			num_surfs);
		return -EINVAL;
	}

	surf = 0;
	of_property_for_each_u32(dev->of_node, "apple,iomfb-surfaces", surf_en) {
		if (surf_en)
			set_bit(surf, dcp->iomfb_surfaces);
		surf++;
	}
	if (dcp_is_ext26(dcp)) {
		bitmap_zero(dcp->iomfb_surfaces, DCP_MAX_PLANES);
		set_bit(0, dcp->iomfb_surfaces);
	}

	/* The J700 loader names surface zero rather than enabling it. */
	if (of_machine_is_compatible("apple,j700") &&
	    of_device_is_compatible(dev->of_node, "apple,t8140-dcp") &&
	    num_surfs == 1 &&
	    !of_property_read_u32(dev->of_node, "apple,iomfb-surfaces", &surf_en) &&
	    surf_en == 0)
		set_bit(0, dcp->iomfb_surfaces);

	{
		int ret_ind = dcp_indicator_probe(dcp);

		if (ret_ind)
			return ret_ind;
	}

	if (dcp->phy) {
		int ret;
		/*
		 * Request DP2HDMI related GPIOs as optional for DP-altmode
		 * compatibility. J180D misses a dp2hdmi-pwren GPIO in the
		 * template ADT. TODO: check device ADT
		 */
		dcp->hdmi_hpd = devm_gpiod_get_optional(dev, "hdmi-hpd", GPIOD_IN);
		if (IS_ERR(dcp->hdmi_hpd) && dcp->external_native) {
			ret = dcp_fixed_output_error(dcp, PTR_ERR(dcp->hdmi_hpd), "hdmi-hpd");
			if (ret)
				return ret;
			goto fixed_done;
		}
		if (IS_ERR(dcp->hdmi_hpd))
			return PTR_ERR(dcp->hdmi_hpd);
		ret = dcp_hdmi_init(dcp);
		if (ret)
			return ret;
		if (dcp->hdmi_hpd) {
			int irq = gpiod_to_irq(dcp->hdmi_hpd);
			if (irq < 0 && dcp->external_native) {
				ret = dcp_fixed_output_error(dcp, irq, "hdmi-hpd interrupt");
				if (ret)
					return ret;
				goto fixed_done;
			}
			if (irq < 0) {
				dev_err(dev, "failed to translate HDMI hpd GPIO to IRQ\n");
				return irq;
			}
			dcp->hdmi_hpd_irq = irq;

			ret = devm_request_threaded_irq(dev, dcp->hdmi_hpd_irq,
						dcp_dp2hdmi_hpd_edge, dcp_dp2hdmi_hpd,
						IRQF_ONESHOT | IRQF_NO_AUTOEN |
						IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING,
						"dp2hdmi-hpd-irq", dcp);
			if (ret < 0 && dcp->external_native) {
				ret = dcp_fixed_output_error(dcp, ret, "hdmi-hpd interrupt");
				if (ret)
					return ret;
				goto fixed_done;
			}
			if (ret < 0) {
				dev_err(dev, "failed to request HDMI hpd irq %d: %d\n",
					irq, ret);
				return ret;
			}
		}

		/*
		 * Power DP2HDMI on as it is required for the HPD irq.
		 * TODO: check if one is sufficient for the hpd to save power
		 *       on battery powered Macbooks.
		 */
		dcp->hdmi_pwren = devm_gpiod_get_optional(dev, "hdmi-pwren", GPIOD_OUT_HIGH);
		if (IS_ERR(dcp->hdmi_pwren) && dcp->external_native) {
			ret = dcp_fixed_output_error(dcp, PTR_ERR(dcp->hdmi_pwren), "hdmi-pwren");
			if (ret)
				return ret;
			goto fixed_done;
		}
		if (IS_ERR(dcp->hdmi_pwren))
			return PTR_ERR(dcp->hdmi_pwren);

		dcp->dp2hdmi_pwren = devm_gpiod_get_optional(dev, "dp2hdmi-pwren", GPIOD_OUT_HIGH);
		if (IS_ERR(dcp->dp2hdmi_pwren) && dcp->external_native) {
			ret = dcp_fixed_output_error(dcp, PTR_ERR(dcp->dp2hdmi_pwren), "dp2hdmi-pwren");
			if (ret)
				return ret;
			goto fixed_done;
		}
		if (IS_ERR(dcp->dp2hdmi_pwren))
			return PTR_ERR(dcp->dp2hdmi_pwren);
		/* The converter rails must be stable before DCP requests the link. */
		if ((fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP ||
		     (fw_compat == DCP_FIRMWARE_V_27_0 && dcp->desktop_external)) &&
		    (dcp->hdmi_pwren || dcp->dp2hdmi_pwren))
			msleep(100);

		/*
		 * A DCP may have both a fixed HDMI/DP route and allocatable Type-C
		 * routes. Keep the fixed route selected until the allocator borrows
		 * this otherwise-idle pipeline for a Type-C display.
		 */
		ret = dcp->fixed_phy ?
			of_property_read_u32(dev->of_node, "mux-index", &mux_index) :
			-ENODATA;
		if (!ret) {
			dcp->fixed_mux_index = mux_index;
			dcp->xbar = devm_mux_control_get(dev, "dp-xbar");
			if (IS_ERR(dcp->xbar) && dcp->external_native) {
				ret = dcp_fixed_output_error(dcp, PTR_ERR(dcp->xbar), "dp-xbar");
				if (ret)
					return ret;
				goto fixed_done;
			}
			if (IS_ERR(dcp->xbar)) {
				dev_err(dev, "Failed to get dp-xbar: %ld\n", PTR_ERR(dcp->xbar));
				return PTR_ERR(dcp->xbar);
			}
			ret = devm_add_action_or_reset(dev, dcp_release_fixed_route, dcp);
			if (ret)
				return ret;
			dcp->fixed_xbar = dcp->xbar;
			ret = mux_control_select(dcp->fixed_xbar, mux_index);
			if (ret)
				dev_warn(dev, "mux_control_select failed: %d\n", ret);
			else
				dcp->fixed_route_selected = true;

			/*
			 * Switch atcphy to DP-only. should move to a Macbook Pro
			 * 14-/16-inch specific DP-to-HDMI drm_bridge.
			 */
			dcp->typec_mux = fwnode_typec_mux_get(dev_fwnode(dcp->dev));
			if (!IS_ERR_OR_NULL(dcp->typec_mux)) {
				struct typec_altmode alt = {
					.svid = USB_TYPEC_DP_SID,
				};
				struct typec_mux_state state = {
					.alt = &alt,
					.mode = TYPEC_DP_STATE_C,
				};
				int ret = typec_mux_set(dcp->typec_mux, &state);
				dev_info(dev, "typec_mux_set() returned: %d\n", ret);
				if (!ret)
					dcp->phy_managed_by_typec = true;
			} else {
				dev_info(dev, "fwnode_typec_mux_get() returned: %ld\n",
						IS_ERR(dcp->typec_mux) ? PTR_ERR(dcp->typec_mux) : 0);
				dcp->typec_mux = NULL;
			}
		}
	}

fixed_done:
	ret = dcp_register_typec_routes(dcp);
	if (ret) {
		ret = dcp_native_routes_error(dcp, ret);
		if (ret)
			return ret;
		routes_failed = true;
	}

	/*
	 * The manual T6030 external path is not part of the panel's DRM
	 * device. Joining that component set would hold the internal screen
	 * until dcpext binds. Its tunnel bring-up runs the Type-C reconnect
	 * work, which component bind would otherwise enable. A native external
	 * processor joins it, and probe completes for it even when its handoff
	 * is unusable, so that the panel is never held up.
	 */
	if (dcp->external && !dcp->external_native) {
		enable_delayed_work(&dcp->typec_reconnect_wq);
		return iomfb_v14_7_external_start(dcp);
	}

	if (dcp_is_retained_external(dcp)) {
		/* Complete optional startup before the DRM master can depend on it. */
		ret = dcp_comp_bind(dev, NULL, NULL);
		if (ret) {
			dcp_disable_typec_work(dcp, true);
			av_audiosrv_quiesce(dcp);
			return ret;
		}
		WRITE_ONCE(dcp->external_prepared, true);
	}
	if (dcp->external_native) {
		ret = iomfb_v14_7_external_prepare(dcp);
		if (ret) {
			disable_work_sync(&dcp->external_audio_work);
			av_audiosrv_quiesce(dcp);
			return ret;
		}
		if (routes_failed)
			iomfb_v14_7_external_refuse(dcp, "its Type-C display routes did not register");
	}

	ret = component_add(&pdev->dev, &dcp_comp_ops);
	if (ret && dcp->external_prepared) {
		dcp_disable_typec_work(dcp, true);
	}
	/* component_add failure does not unbind. Stop owner work first. */
	if (ret) {
		if (dcp->external_native)
			disable_work_sync(&dcp->external_audio_work);
		av_audiosrv_quiesce(dcp);
	}
	if (ret && dcp->fw_compat == DCP_FIRMWARE_V_26_6)
		iomfb_v26_6_unbind(dcp);
	/* A failed bind run from here may already have started RTKit. */
	if (ret && dcp->fw_compat == DCP_FIRMWARE_V_14_7)
		iomfb_v14_7_remove(dcp);
	return ret;
}

/*
 * Marks a T8122 dcpext unusable, for good: its Type-C routes are disabled in
 * the device tree, so that a USB-C port controller probing later does not
 * wait for them, and a route already registered ignores mode changes (see
 * dcp_typec_route_set()), so that USB on the port goes on.
 */
static void dcp_ext_give_up(struct apple_dcp *dcp, int err, const char *when)
{
	WRITE_ONCE(dcp->ext_dead, true);
	dev_err(dcp->dev, "external display processor unusable (%s failed: %d); the other displays go on without it\n",
		when, err);
	dcp_typec_routes_disable(dcp);
}

/*
 * Whether the DP PHY and display crossbar of every Type-C route are there,
 * but for a route whose PHY or crossbar node is disabled, which is left out.
 * Routes register one at a time, and one registered cannot be taken back,
 * since a port controller may hold it: a later route waiting for its
 * supplier would leave the dcpext unusable for the boot. Returns
 * -EPROBE_DEFER until all of them are; other errors are left to the route
 * probe, which reports them.
 */
static int dcp_ext_route_suppliers(struct device *dev)
{
	struct device_node *routes __free(device_node) =
		of_get_child_by_name(dev->of_node, "typec-routes");
	char name[16];
	u32 index;

	if (!routes)
		return 0;
	for_each_available_child_of_node_scoped(routes, route_np) {
		struct mux_control *xbar;
		struct phy *phy;

		if (of_property_read_u32(route_np, "reg", &index))
			continue;
		snprintf(name, sizeof(name), "typec%u", index);
		/*
		 * A disabled PHY or crossbar never registers: probe skips its
		 * route (dcp_register_typec_routes()), so do not wait for it.
		 */
		if (dcp_typec_route_supplier_disabled(dev, name))
			continue;
		phy = of_phy_get(dev->of_node, name);
		if (PTR_ERR_OR_ZERO(phy) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		if (!IS_ERR(phy))
			of_phy_put(phy);
		xbar = mux_control_get(dev, name);
		if (PTR_ERR_OR_ZERO(xbar) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		if (!IS_ERR(xbar))
			mux_control_put(xbar);
	}
	return 0;
}

/* -EPROBE_DEFER while the device of available node @np has not bound. */
static int dcp_ext_supplier_bound(struct device_node *np)
{
	struct platform_device *pdev;
	int ret = 0;

	if (!np || !of_device_is_available(np))
		return 0;
	pdev = of_find_device_by_node(np);
	if (!pdev || !device_is_bound(&pdev->dev))
		ret = -EPROBE_DEFER;
	if (pdev)
		put_device(&pdev->dev);
	return ret;
}

/*
 * Whether the suppliers that component bind looks up, and that probe does not
 * otherwise wait for, are there: the PIODMA child's DART (a child node's
 * supplier does not hold up the parent's probe) and the mailbox. Bind runs
 * after the Type-C routes registered, where a deferral can only leave the
 * dcpext unusable for the boot (dcp_comp_bind()). Returns -EPROBE_DEFER until
 * they have bound; a missing one is left to bind, which reports it.
 */
static int dcp_ext_bind_suppliers(struct device *dev)
{
	struct device_node *piodma __free(device_node) =
		of_get_child_by_name(dev->of_node, "piodma");
	struct device_node *dart __free(device_node) =
		piodma ? of_parse_phandle(piodma, "iommus", 0) : NULL;
	struct device_node *mbox __free(device_node) =
		of_parse_phandle(dev->of_node, "mboxes", 0);
	int ret;

	ret = dcp_ext_supplier_bound(dart);
	if (!ret)
		ret = dcp_ext_supplier_bound(mbox);
	return ret;
}

/*
 * A T8132 dcpext's Type-C routes are only enabled for one the boot
 * loader handed over (see the display gate), and its USB-C port controllers
 * wait for them. Wait for the route suppliers before adopting, so that no
 * deferral comes after the adoption, and disable the routes on every
 * failure that leaves them unregistered, so USB on the ports goes on.
 */
static int dcp_platform_probe_t8132_ext(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	int ret;

	ret = dcp_ext_route_suppliers(dev);
	if (!ret)
		ret = dcp_platform_probe_pipe(pdev);
	if (ret == -EPROBE_DEFER) {
		int state = driver_deferred_probe_check_state(dev);

		if (state == -EPROBE_DEFER)
			return ret;
		ret = state;
	}
	if (ret)
		dcp_typec_routes_disable_dev(dev);
	return ret;
}

/*
 * A failsafe dcpext (dcp_ext_is_failsafe()) is a component of the other
 * displays' DRM device, so it must always register one, or they stay on the
 * boot framebuffer. Keep deferring while its suppliers, its routes' and its
 * bind's, may still appear (bounded by the deferred probe timeout); on any
 * other failure join as an unusable pipe.
 */
/*
 * A DCP driven through the iBoot interface alone (DCP_FIRMWARE_IBOOT,
 * iomfb_iboot.c): no component of a display subsystem, with a DRM device of
 * its own. Its adopted session cannot be stopped: once the firmware is
 * touched, its DMA and this driver stay until reboot, and a failed start
 * leaves the device bound without a display.
 */
static int dcp_platform_probe_iboot(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct apple_dcp *dcp;
	int ret;

	if (dcp_session_retained(dev))
		return dev_err_probe(dev, -EBUSY, "Previous live DCP session requires a reboot\n");
	dcp = kzalloc_obj(*dcp);
	if (!dcp)
		return -ENOMEM;
	ret = devm_add_action_or_reset(dev, dcp_release_context, dcp);
	if (ret)
		return ret;
	dcp->dev = dev;
	dcp->hw = *(struct apple_dcp_hw_data *)of_device_get_match_data(dev);
	dcp->fw_compat = dcp->hw.firmware_compat;
	ret = iommu_device_use_default_domain(dev);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, dcp_release_dma_domain, dcp);
	if (ret)
		return ret;
	platform_set_drvdata(pdev, dcp);
	return dcp_iboot_probe(dcp);
}

static int dcp_platform_probe(struct platform_device *pdev)
{
	const struct apple_dcp_hw_data *hw = of_device_get_match_data(&pdev->dev);
	struct device *dev = &pdev->dev;
	struct apple_dcp *dcp;
	void *group;
	int ret;

	if (hw->firmware_compat == DCP_FIRMWARE_IBOOT) {
		/* The port controllers wait for the USB-C display switches. */
		t8152_typec_register(dev);
		return dcp_platform_probe_iboot(pdev);
	}

	/* t6041_dcpext=0: stay off the external processors' hardware. */
	if (of_device_is_compatible(dev->of_node, "apple,t6041-dcpext") &&
	    !t6041_dcpext) {
		dev_info(dev, "T6041 external display processor left alone (t6041_dcpext=0)\n");
		return -ENODEV;
	}

	if (dcp_t8132_ext_m4_node(dev->of_node))
		return dcp_platform_probe_t8132_ext(pdev);
	if (!dcp_ext_is_failsafe(dev->of_node))
		return dcp_platform_probe_pipe(pdev);

	ret = dcp_ext_route_suppliers(dev);
	if (!ret)
		ret = dcp_ext_bind_suppliers(dev);
	if (ret)
		goto unusable;

	group = devres_open_group(dev, NULL, GFP_KERNEL);
	if (!group)
		return -ENOMEM;
	ret = dcp_platform_probe_pipe(pdev);
	if (!ret) {
		devres_remove_group(dev, group);
		return 0;
	}

	dcp = platform_get_drvdata(pdev);
	if (dcp && dcp->nr_typec_routes) {
		/* Routes may be in use already: keep them, and the pipe, as they are. */
		devres_remove_group(dev, group);
		dcp_ext_give_up(dcp, ret, "probe");
		return component_add(dev, &dcp_comp_ops);
	}

	devres_release_group(dev, group);
	platform_set_drvdata(pdev, NULL);
unusable:
	if (ret == -EPROBE_DEFER) {
		ret = driver_deferred_probe_check_state(dev);
		if (ret == -EPROBE_DEFER)
			return ret;
	}

	dcp = devm_kzalloc(dev, sizeof(*dcp), GFP_KERNEL);
	if (!dcp)
		return -ENOMEM;
	dcp->dev = dev;
	dcp->ext_failsafe = true;
	platform_set_drvdata(pdev, dcp);
	dcp_ext_give_up(dcp, ret, "probe");
	return component_add(dev, &dcp_comp_ops);
}

static void dcp_platform_remove(struct platform_device *pdev)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);

	/* No component and none of the works below; see dcp_iboot_remove(). */
	if (dcp && dcp_is_iboot(dcp)) {
		dcp_iboot_remove(dcp);
		return;
	}
	if (dcp) {
		cancel_work_sync(&dcp->s2r_prewarm_work);
		cancel_delayed_work_sync(&dcp->s2r_prewarm_off_wq);
	}
	/* Registration pins callback/provider lifetimes until same-task scope end. */
	if (IS_ENABLED(CONFIG_APPLE_SOC_SLEEP))
		apple_sleep_v27_unregister(&pdev->dev);

	if (dcp && dcp->external && !dcp->external_native) {
		/* Enabled for the external start at probe. No component unbind. */
		disable_delayed_work_sync(&dcp->typec_reconnect_wq);
		av_audiosrv_quiesce(dcp);
		iomfb_v14_7_remove(dcp);
		return;
	}
	if (dcp && dcp->external_native)
		disable_work_sync(&dcp->external_audio_work);
	/*
	 * Finish audio RPCs before component_del's unbind flushes RX, and
	 * before iomfb_v14_7_remove() clears v14->dcp. Unbind repeats the
	 * helper; the second call does not disable the works again.
	 */
	if (dcp)
		av_audiosrv_quiesce(dcp);
	/* An adopted external DCP never joined the DRM device. */
	if (dcp_t8132_ext_m4_node(pdev->dev.of_node)) {
		/* Enabled with its Type-C routes, see dcp_t8132_ext_routes(). */
		if (dcp)
			disable_delayed_work_sync(&dcp->typec_reconnect_wq);
		return;
	}
	component_del(&pdev->dev, &dcp_comp_ops);
	if (dcp && dcp->fw_compat == DCP_FIRMWARE_V_26_6)
		iomfb_v26_6_unbind(dcp);
	/* Unbind does not wait for RTKit callbacks, or run if bind failed late. */
	if (dcp && dcp->fw_compat == DCP_FIRMWARE_V_14_7)
		iomfb_v14_7_remove(dcp);
}

/* A refused takeover left the DCP running untouched, see apple_drv.c. */
static bool dcp_takeover_was_aborted(struct apple_dcp *dcp)
{
	return dcp && dcp->desktop && READ_ONCE(dcp->desktop->takeover_aborted);
}

void dcp_takeover_aborted(struct platform_device *pdev)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);

	if (dcp && dcp->desktop)
		WRITE_ONCE(dcp->desktop->takeover_aborted, true);
}

VISIBLE_IF_KUNIT void dcp_platform_shutdown(struct platform_device *pdev)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);

	if (dcp_takeover_was_aborted(dcp))
		return;
	/* The iBoot interface's display stays as it is: no component to remove. */
	if (dcp && dcp_is_iboot(dcp))
		return;

	if (dcp && iomfb_is_m4(dcp)) {
		dcp_comp_unbind(&pdev->dev, NULL, NULL);
		return;
	}
	if (dcp && dcp->external && !dcp->external_native)
		return;

	if (dcp && dcp->retain_dma && dcp->hw.iomfb_method_profile ==
	    DCP_IOMFB_METHODS_H17P_EXTERNAL) {
		dcp_comp_unbind(&pdev->dev, NULL, NULL);
		return;
	}

	if (dcp && dcp->hw.adopt_live_session && dcp_fail_stop(dcp) &&
	    dcp->hw.iomfb_method_profile != DCP_IOMFB_METHODS_H17G) {
		/*
		 * This firmware keeps scanning across soft DPMS and has no
		 * known stop sequence. Component unbind releases the RTKit
		 * devres group and the piodma domain while firmware may still
		 * access them. Stop host submissions but keep the component and
		 * its DMA resources alive until the system resets.
		 */
		iomfb_queue_stop(dcp);
		cancel_delayed_work_sync(&dcp->bl_fallback_wq);
		dcp_backlight_stop(dcp);
		cancel_work_sync(&dcp->bl_register_wq);
		cancel_work_sync(&dcp->bl_update_wq);
		return;
	}

	/* An adopted external DCP never joined the DRM device. */
	if (dcp_t8132_ext_m4_node(pdev->dev.of_node))
		return;
	component_del(&pdev->dev, &dcp_comp_ops);
}

/*
 * The display stays powered across system sleep, and the blanking present
 * queued by the DRM and backlight suspend handlers must reach the firmware
 * before its mailbox interrupt is suspended.
 */
static void dcp_drain_for_sleep(struct apple_dcp *dcp)
{
	int pass;

	if (!dcp->hw.adopt_live_session || !dcp_presents_nits(dcp))
		return;

	/*
	 * A completed present can schedule one more brightness present, and a
	 * rejected one a delayed retry; run a pending retry now instead of
	 * letting it fire after the mailbox has suspended.  Four passes cover
	 * the first attempt and the policy's three retries.  A fade still
	 * running ends at its target first.
	 */
	if (dcp_has_panel(dcp))
		dcp_backlight_finish_fade(dcp);
	for (pass = 0; pass < 4; pass++) {
		flush_delayed_work(&dcp->iomfb.backlight_retry);
		if (dcp_has_panel(dcp))
			flush_work(&dcp->bl_update_wq);
		if (!iomfb_queue_drain(dcp, msecs_to_jiffies(500))) {
			dev_warn(dcp->dev, "display updates still pending at suspend\n");
			return;
		}
		/*
		 * A crashed or stopped DCP takes no more presents, so a level
		 * still pending there can never be sent and is not waited for.
		 * Checking after the drain, which returns at once for such a
		 * DCP, also covers a crash during the pass.
		 */
		if (READ_ONCE(dcp->crashed) || READ_ONCE(dcp->iomfb.stopped))
			return;
		if (!dcp_backlight_active(dcp) || !dcp_backlight_pending(dcp))
			return;
		/*
		 * The consumer blanks the panel before this runs, so a change
		 * left pending while the panel is not lit is the blank itself,
		 * or a level set while DPMS was off: the firmware will not take
		 * it until the CRTC is active again, and resume restores it on
		 * the enable swap. It need not reach the firmware before the
		 * mailbox suspends, so stop here rather than wait it out.
		 */
		if (!dcp_backlight_lit(dcp))
			return;
	}
	dev_warn(dcp->dev, "brightness change still pending at suspend\n");
}

/*
 * DPMS off leaves the internal H17P pipe scanning out (see dcp_poweroff()),
 * and while it scans out the firmware publishes a property to the AP on every
 * frame.  The mailbox interrupt is not suspended, so each of those messages
 * wakes a CPU out of suspend-to-idle about 60 times a second.  Hold the
 * messages in the mailbox for system sleep and process them at resume.
 * apple-drm is a consumer of this device, so its suspend handler has blanked
 * the panel before this runs and its resume handler restores the CRTC after.
 */
static void dcp_hold_for_sleep(struct apple_dcp *dcp)
{
	/*
	 * A failed component bind leaves no coprocessor session to hold. Firmware that DPMS
	 * stopped sends nothing, and its presentation stays paused until DPMS restarts it.
	 */
	if (IS_ERR_OR_NULL(dcp->rtk) ||
	    !dcp_uses_soft_dpms(dcp) || !dcp_presents_nits(dcp) ||
	    READ_ONCE(dcp->crashed) || READ_ONCE(dcp->s2r_fw_down))
		return;

	iomfb_pause_presentation(dcp, true);
	if (iomfb_queue_settle(dcp, msecs_to_jiffies(500))) {
		iomfb_pause_presentation(dcp, false);
		return;
	}
	apple_rtkit_hold_rx(dcp->rtk);
	dcp->rx_held = true;
}

static void dcp_release_after_sleep(struct apple_dcp *dcp)
{
	if (!dcp->rx_held)
		return;
	dcp->rx_held = false;
	apple_rtkit_resume_rx(dcp->rtk);
	iomfb_pause_presentation(dcp, false);
}

/*
 * Why an external processor must keep the system awake, or NULL. The manual
 * path refuses sleep once its firmware was ever started. A native processor
 * refuses while its firmware starts or holds a display link, and while a
 * display is attached to it at all, lit or not: resume does not bring an
 * attached display back. Idle with nothing attached, its firmware stays
 * powered across s2idle like the panel's (the gate holds its CPU domain at
 * the active floor) and the next attach reconnects through it.
 *
 * A processor that failed (its start, or its session later) never refuses
 * sleep: it drives no display until reboot, attached or not, and its power
 * domains stay on across s2idle as they are, like those of a working one.
 */
static const char *dcp_external_sleep_vetoed(struct apple_dcp *dcp)
{
	const char *why;

	if (!dcp->external_native)
		return (atomic_read(&dcp->external_requested) ||
			(dcp->rtk && apple_rtkit_is_running(dcp->rtk)) ||
			dcpext_scanout_requested(dcp)) ?
		       "external firmware/scanout attempted" : NULL;
	why = iomfb_v14_7_external_busy(dcp);
	if (why)
		return why;
	if (iomfb_v14_7_external_failed(dcp)) {
		if (dcp->v14)
			dev_info(dcp->dev, "external display processor failed earlier: sleeping with it as it is\n");
		return NULL;
	}
	if (READ_ONCE(dcp->active_typec_route) || READ_ONCE(dcp->typec_cable_connected))
		return "a USB-C display is attached";
	if (dcp->hdmi_hpd && gpiod_get_value_cansleep(dcp->hdmi_hpd) > 0)
		return "an HDMI display is attached";
	return NULL;
}

/* dpm_prepare completes for every device before any dpm_suspend callback.
 * Veto early so Thunderbolt cannot tear down a working tunnel first. The
 * same HPD lock serializes this gate against explicit firmware startup.
 */
static bool dcp_v27_sleep_selected(struct apple_dcp *dcp);
static void dcp_v27_sleep_invalidate(struct apple_dcp *dcp);

static int dcp_platform_prepare(struct device *dev)
{
	struct apple_dcp *dcp = dev_get_drvdata(dev);
	const char *why;

	if (pm_suspend_via_firmware() && dcp_v27_sleep_selected(dcp)) {
		dcp_v27_sleep_invalidate(dcp);
		return 0;
	}

	if (dcp_is_ext26(dcp)) {
		if (READ_ONCE(dcp->crashed) || READ_ONCE(dcp->ext26_blocked))
			return -EIO;
		WRITE_ONCE(dcp->ext26_pm_preparing, true);
		cancel_work_sync(&dcp->ext26_blank_work);
		dcp_disable_typec_work(dcp, false);
		dcp->ext26_pm_work_off = true;
		return 0;
	}
	/*
	 * J713: a T8132 external DCP refuses system sleep only for what cannot
	 * go down with it (see iomfb_m4_ext_sleep_veto()): prepare runs before
	 * any freezing, so nothing is frozen or suspended yet and the sleep
	 * simply fails. An attached display goes down before the freeze and
	 * comes back after the thaw (t8132_ext_drm.c).
	 */
	if (dcp_is_t8132_ext(dcp)) {
		why = iomfb_m4_ext_sleep_veto(dcp);
		if (why) {
			dev_warn(dev, "refusing system sleep: external display attached (T8132): %s\n",
				 why);
			return -EBUSY;
		}
		return 0;
	}
	if (!dcp->external)
		return 0;
	mutex_lock(&dcp->hpd_mutex);
	why = dcp_external_sleep_vetoed(dcp);
	if (why) {
		mutex_unlock(&dcp->hpd_mutex);
		if (dcp->external_native)
			dev_warn(dev, "refusing system sleep: %s\n", why);
		else
			dev_warn(dev, "external firmware/scanout attempted: refusing PM prepare; reboot required for retained DMA\n");
		return -EBUSY;
	}
	WRITE_ONCE(dcp->external_suspended, true);
	mutex_unlock(&dcp->hpd_mutex);
	return 0;
}

static void dcp_s2r_dark_finish(struct apple_dcp *dcp);
static void dcp_v27_dark_replug_owed(struct apple_dcp *dcp);

static void dcp_platform_complete(struct device *dev)
{
	struct apple_dcp *dcp = dev_get_drvdata(dev);

	/* The iBoot interface's display stays powered across system sleep. */
	if (dcp_is_iboot(dcp))
		return;
	if (dcp_is_ext26(dcp)) {
		WRITE_ONCE(dcp->ext26_pm_preparing, false);
		if (dcp->ext26_pm_work_off && !READ_ONCE(dcp->ext26_blocked) &&
		    !READ_ONCE(dcp->crashed)) {
			dcp_enable_typec_work(dcp);
			dcp->ext26_pm_work_off = false;
		}
		return;
	}

	dcp_s2r_dark_finish(dcp);
	/* Every device has resumed, the DRM device among them: its saved state is spent. */
	if (!pm_dark_wake())
		WRITE_ONCE(dcp->sleep_v27_torn, false);
	/* The sleep failed, or wasn't one that stops the firmware: it still times out. */
	if (READ_ONCE(dcp->s2r_wake_lit))
		mod_delayed_work(system_freezable_wq, &dcp->s2r_prewarm_off_wq,
				 msecs_to_jiffies(READ_ONCE(wake_prewarm_ms)));
	if (!dcp->external)
		return;
	mutex_lock(&dcp->hpd_mutex);
	WRITE_ONCE(dcp->external_suspended, false);
	mutex_unlock(&dcp->hpd_mutex);
}

/*
 * Suspend-to-RAM with hw.s2r: the sleep engine waits for the DCP's domain to be off, so
 * the firmware has to stop first. Measured from macOS on T8140, in order:
 *
 *  1. A414(0), A478 x2, A476(1), A478, A412, A473(0).
 *  2. D572(0) from the firmware: the display DART's streams go off.
 *  3. A500, unnamed, then D107s and D575(0) from the firmware.
 *  4. RTKit idle, then the ASC's run bit off.
 *  5. The DCP DART's streams off. That's the coprocessor's own shutdown, apart
 *     from step 2. The sleep driver then lowers the domains.
 *
 * macOS also restarts the firmware 893 ms before the commit, calls A478, A473(0),
 * A115, A500, and stops it again. Why isn't known, and that's not done here.
 *
 * The firmware takes IOP idle only with its secure mailbox answered, see
 * dcp_s2r_answer_secure_port().
 */
#define DCP_S2R_D572_TIMEOUT_MS	1000	/* macOS: about 170 ms after A473(0) */

/* T8140's, measured. Its DCPEXT uses the same DCP streams. */
static const struct dcp_s2r_layout dcp_s2r_t8140 = {
	.disp_cpu = 0x10000,
	.disp_fe = 0x318,
	.disp_sys = 0x280,
	.ret_ff = 0xc8c,
	.ret_mem = 0xcd0,
	.dcp_streams = BIT(23) | BIT(24),
	.disp_streams = BIT(0) | BIT(3) | BIT(4) | BIT(16),
	.pmc_dcp = true,
};

/*
 * T8142's, derived from macOS 27.2.1 and run for DPMS off on a J813: the domains
 * from the ADT's PMGR devices (DISP_SYS moved to 0x290), the retention words from the
 * pmgr's retention_config_ff/_mem for DISP_CPU (device 0xb7), which ApplePMGR's
 * _setPwrGateRetention writes into PMGR_SOC_PWRGATE with the same values T8140 measured,
 * and the streams from dart-dcp's sid 23 + vm-base-24 and dart-disp0's sids 0 and 16 (no
 * exclave streams). AppleT8142PMC has no count of powered DCPs: no pmc-dcp.
 */
static const struct dcp_s2r_layout dcp_s2r_t8142 = {
	.disp_cpu = 0x10000,
	.disp_fe = 0x318,
	.disp_sys = 0x290,
	.ret_ff = 0x11cc,
	.ret_mem = 0x11f0,
	.dcp_streams = BIT(23) | BIT(24),
	.disp_streams = BIT(0) | BIT(16),
	.pmc_dcp = false,
};

/*
 * T8103's, from its device tree: DISP0's CPU (0x10018) and front end (0x360) power words,
 * and no system word or retention words. The DCP's firmware DART has its stream 0, the
 * display DART streams 0 and 4 (the display and its PIODMA).
 */
static const struct dcp_s2r_layout dcp_s2r_t8103 = {
	.disp_cpu = 0x10018,
	.disp_fe = 0x360,
	.dcp_streams = BIT(0),
	.disp_streams = BIT(0) | BIT(4),
};

/*
 * T8103's external display processor: DISPEXT0's CPU (0x378) and front end (0x368)
 * power words, with the same DART stream layout as the internal DCP.
 */
static const struct dcp_s2r_layout dcp_s2r_t8103_ext = {
	.disp_cpu = 0x378,
	.disp_fe = 0x368,
	.dcp_streams = BIT(0),
	.disp_streams = BIT(0) | BIT(4),
};

/* TEST: J813 external processors, ADT DISPEXT0/1 power words. */
static const struct dcp_s2r_layout dcp_s2r_t8142_ext[] = {
	{ .disp_cpu = 0x428, .disp_fe = 0x418, .disp_sys = 0x308,
	  .dcp_streams = BIT(23) | BIT(24), .disp_streams = BIT(0) | BIT(16) },
	{ .disp_cpu = 0x3b8, .disp_fe = 0x3a8, .disp_sys = 0x2b8,
	  .dcp_streams = BIT(23) | BIT(24), .disp_streams = BIT(0) | BIT(16) },
};

static bool dcp_s2r_is_t8142_ext(struct apple_dcp *dcp)
{
	return of_device_is_compatible(dcp->dev->of_node, "apple,t8142-dcpext");
}

static const struct dcp_s2r_layout *dcp_s2r_layout(struct apple_dcp *dcp)
{
	if (dcp_s2r_is_t8142_ext(dcp))
		return &dcp_s2r_t8142_ext[dcp->index - 1];
	if (dcp->hw.s2r_layout)
		return dcp->hw.s2r_layout;
	return dcp->s2r_dt_layout_ok ? &dcp->s2r_dt_layout : &dcp_s2r_t8140;
}

/* T6041's display stop and restart for its own sleep driver, below: T8140's DART streams. */
#define DCP_S2R_DISP_STREAMS	(dcp_s2r_t8140.disp_streams)
#define DCP_S2R_DCP_STREAMS	(dcp_s2r_t8140.dcp_streams)
#define DCP_PS_MIN		GENMASK(19, 16)

static struct device *dcp_s2r_find_dart(struct device_node *np)
{
	struct device_node *dart;
	struct platform_device *pdev;

	dart = of_parse_phandle(np, "iommus", 0);
	if (!dart)
		return NULL;
	pdev = of_find_device_by_node(dart);
	of_node_put(dart);

	return pdev ? &pdev->dev : NULL;
}

static void dcp_s2r_put_darts(struct apple_dcp *dcp)
{
	if (dcp->s2r_dcp_dart)
		put_device(dcp->s2r_dcp_dart);
	if (dcp->s2r_disp_dart)
		put_device(dcp->s2r_disp_dart);
	dcp->s2r_dcp_dart = NULL;
	dcp->s2r_disp_dart = NULL;
}

static void dcp_s2r_find_darts(struct apple_dcp *dcp)
{
	struct device_node *piodma;

	/* A suspend that failed after an earlier lookup still holds those. */
	dcp_s2r_put_darts(dcp);
	dcp->s2r_dcp_dart = dcp_s2r_find_dart(dcp->dev->of_node);
	piodma = of_get_child_by_name(dcp->dev->of_node, "piodma");
	if (piodma) {
		dcp->s2r_disp_dart = dcp_s2r_find_dart(piodma);
		of_node_put(piodma);
	}
}

static void dcp_s2r_dart_end(struct apple_dcp *dcp)
{
	guard(mutex)(&dcp->s2r_dart_lock);
	WRITE_ONCE(dcp->s2r_active, false);
}

void dcp_s2r_dart_power(struct apple_dcp *dcp, u32 on)
{
	int ret = 0;

	if (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP)
		dev_dbg(dcp->dev, "D572(%u) s2r_active=%u\n",
			on, READ_ONCE(dcp->s2r_active));

	guard(mutex)(&dcp->s2r_dart_lock);
	if (!READ_ONCE(dcp->s2r_active))
		return;

	if (dcp->s2r_disp_dart)
		ret = apple_dart_display_streams(dcp->s2r_disp_dart,
						 dcp_s2r_layout(dcp)->disp_streams,
						 on, false);
	if (ret)
		WRITE_ONCE(dcp->s2r_dart_err, ret);
	if (dcp->fw_compat != DCP_FIRMWARE_V_26_6_DESKTOP || !on || ret)
		complete(&dcp->s2r_dart_done);
}

static bool dcp_s2r_capable(struct apple_dcp *dcp)
{
	/*
	 * Firmware 27.2 and 27.3 run as V_27_0 with their own tables. 27.2's has the AP link's
	 * release (A550); a table without a tag for it can't stop: an empty tag panics the
	 * firmware.
	 */
	if (dcp->fw_compat == DCP_FIRMWARE_V_27_0 &&
	    (!dcp->v27_methods || !dcp->v27_methods[dcpep_unnamed_500].tag[0]))
		return false;
	return (dcp->fw_compat == DCP_FIRMWARE_H17P || dcp->fw_compat == DCP_FIRMWARE_V_27_0) &&
	       dcp->hw.s2r;
}

/* The same calls on 27.0, under their own tags (A484, A500, ...): iomfb_v27.c. */
static int dcp_s2r_power(struct apple_dcp *dcp, bool on, bool named_calls, bool oob)
{
	if (dcp->fw_compat == DCP_FIRMWARE_V_27_0)
		return iomfb_s2r_power_v27(dcp, on, named_calls, oob);
	return iomfb_s2r_power_h17p(dcp, on, named_calls, oob);
}

static int dcp_s2r_500(struct apple_dcp *dcp)
{
	if (dcp->fw_compat == DCP_FIRMWARE_V_27_0)
		return iomfb_s2r_500_v27(dcp);
	return iomfb_s2r_500_h17p(dcp);
}

static void dcp_s2r_cpu_stop(struct apple_dcp *dcp)
{
	/* macOS writes it twice. */
	writel(0, dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL);
	writel(0, dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL);
}

/* Up from bind, unless its handshake failed then. A bound firmware needs it to take IOP idle. */
static void dcp_s2r_answer_secure_port(struct apple_dcp *dcp)
{
	if (!dcp->secure_answered)
		dcp_secure_port_start(dcp);
}

/* After a refused idle: AP on to both mailboxes, as the GPU and the AOP send it. */
static void dcp_s2r_idle_undo(struct apple_dcp *dcp)
{
	int ret;

	ret = apple_rtkit_ap_power(dcp->rtk, true);
	if (ret)
		dev_warn(dcp->dev, "AP on after the refused idle: %d\n", ret);
	if (!dcp->secure_rtk || !dcp->secure_answered || READ_ONCE(dcp->secure_polling))
		return;
	ret = apple_rtkit_port_on(dcp->secure_rtk, DCP_SECURE_TIMEOUT_MS);
	if (ret)
		dev_warn(dcp->dev, "secure port AP on after the refused idle: %d\n", ret);
	dcp_secure_poll_start(dcp);
}

/*
 * macOS's order up to RTKit idle. On success the firmware is idle and its run bit
 * is still set.
 */
static int dcp_s2r_quiesce(struct apple_dcp *dcp, u32 *status)
{
	ktime_t start = ktime_get();
	/* Off since a refused idle: no second set_power_state(0), whose D572 may never come. */
	bool display_off = dcp->s2r_refused_off;
	bool idle_sent = false;
	s64 power_ms;
	bool idle;
	int ret;

	WRITE_ONCE(dcp->s2r_dart_err, 0);
	reinit_completion(&dcp->s2r_dart_done);
	dcp_s2r_find_darts(dcp);
	WRITE_ONCE(dcp->s2r_active, true);

	if (display_off) {
		dev_info(dcp->dev, "display still off from a refused idle\n");
		goto display_is_off;
	}

	/* In band, 3 of 3 on macOS. */
	ret = dcp_s2r_power(dcp, false, true, false);
	if (ret) {
		dev_err(dcp->dev, "no reply to set_power_state(0): %d\n", ret);
		goto err;
	}
	power_ms = ktime_ms_delta(ktime_get(), start);

	/* Without D572 the display isn't known to be off, and nothing below can undo this. */
	if (!wait_for_completion_timeout(&dcp->s2r_dart_done,
					 msecs_to_jiffies(DCP_S2R_D572_TIMEOUT_MS))) {
		dev_err(dcp->dev, "no D572 %lld ms after set_power_state(0)\n",
			ktime_ms_delta(ktime_get(), start));
		ret = -ETIMEDOUT;
		goto err;
	}
	ret = READ_ONCE(dcp->s2r_dart_err);
	if (ret) {
		dev_err(dcp->dev, "display DART stream off failed on D572: %d\n", ret);
		goto err;
	}
	dev_dbg(dcp->dev, "display off: set_power_state(0) %lld ms, D572 %lld ms\n", power_ms,
		ktime_ms_delta(ktime_get(), start));
	display_off = true;

display_is_off:
	/* D572 itself is still being answered, and a busy channel can't be sent on. */
	usleep_range(5000, 6000);
	if (read_poll_timeout(iomfb_channels_idle, idle, idle, 1000, 100000, false, dcp))
		dev_warn(dcp->dev, "firmware calls still in flight before A500\n");

	ret = dcp_s2r_500(dcp);
	if (ret) {
		dev_err(dcp->dev, "no reply to A500: %d\n", ret);
		goto err;
	}
	dev_dbg(dcp->dev, "A500 replied after %lld ms\n", ktime_ms_delta(ktime_get(), start));

	/* The firmware's callbacks after A500 have to be answered first. */
	usleep_range(5000, 6000);
	if (read_poll_timeout(iomfb_channels_idle, idle, idle, 1000, 100000, false, dcp))
		dev_warn(dcp->dev, "firmware calls still in flight before idle\n");

	idle_sent = true;
	ret = apple_rtkit_idle_with(dcp->rtk, dcp_secure_port_idle, dcp);
	if (ret) {
		/* Answer what it still has queued, its log counters among them, and ask again. */
		dev_warn(dcp->dev, "firmware refused idle after %lld ms: %d, control %#x status %#x: retrying once\n",
			 ktime_ms_delta(ktime_get(), start), ret,
			 readl(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL),
			 readl(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_STATUS));
		apple_rtkit_poll(dcp->rtk);
		msleep(30);
		ret = apple_rtkit_idle_with(dcp->rtk, dcp_secure_port_idle, dcp);
	}
	if (ret) {
		dev_err(dcp->dev, "firmware did not go idle after %lld ms: %d, control %#x status %#x\n",
			ktime_ms_delta(ktime_get(), start), ret,
			readl(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL),
			readl(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_STATUS));
		goto err;
	}

	/* Both set once the firmware's last message has been read; macOS waits for them. */
	if (readl_poll_timeout(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_STATUS, *status,
			       (*status & (APPLE_DCP_COPROC_CPU_STATUS_IDLE |
					   APPLE_DCP_COPROC_CPU_STATUS_STOPPED)) ==
			       (APPLE_DCP_COPROC_CPU_STATUS_IDLE |
				APPLE_DCP_COPROC_CPU_STATUS_STOPPED), 100, 5000))
		dev_warn(dcp->dev, "idle status not set: %#x\n", *status);
	dev_dbg(dcp->dev, "firmware idle after %lld ms, status %#x\n",
		ktime_ms_delta(ktime_get(), start), *status);

	dcp_s2r_dart_end(dcp);
	dcp->s2r_refused_off = false;

	return 0;

err:
	dcp_s2r_dart_end(dcp);
	dcp_s2r_put_darts(dcp);
	/*
	 * Refused with the display off: leave the firmware running, never stop it under its
	 * own feet. DPMS on lights the display again on the running firmware.
	 */
	if (display_off) {
		if (idle_sent)
			dcp_s2r_idle_undo(dcp);
		dcp->s2r_refused_off = true;
		dev_warn(dcp->dev, "display left off with the firmware running\n");
		return ret;
	}
	/* The display may be off and the firmware half idle. Nothing here brings it back. */
	WRITE_ONCE(dcp->crashed, true);

	return ret;
}

/* Its power state can only be lowered once this has finished. */
static int dcp_s2r_stop_streams(struct apple_dcp *dcp)
{
	int ret;

	if (!dcp->s2r_dcp_dart)
		return -ENODEV;
	if (dcp->hw.s2r_disp_dart_with_dcp && dcp->s2r_disp_dart) {
		ret = apple_dart_display_streams(dcp->s2r_disp_dart,
						 dcp_s2r_layout(dcp)->disp_streams, false, true);
		if (ret)
			return ret;
	}

	return apple_dart_display_streams(dcp->s2r_dcp_dart, dcp_s2r_layout(dcp)->dcp_streams,
					  false, true);
}

static int dcp_s2r_stop_firmware(struct apple_dcp *dcp)
{
	u32 status;
	int ret;

	ret = dcp_s2r_quiesce(dcp, &status);
	if (ret)
		return ret;

	apple_rtkit_mailbox_off(dcp->rtk);
	dcp_s2r_cpu_stop(dcp);
	dcp->s2r_stopped = true;
	WRITE_ONCE(dcp->s2r_fw_down, true);
	dev_dbg(dcp->dev, "firmware stopped for sleep: control %#x status %#x\n",
		readl(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL),
		readl(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_STATUS));

	return dcp_s2r_stop_streams(dcp);
}

/*
 * macOS stops this firmware with one call the size of A500, then about 4 ms later AP
 * then IOP idle and the run bit off twice. Nothing has shown it needing a secure
 * port.
 *
 * An attached display goes first, as macOS's DP port releases its display at system
 * sleep: the pipe off, HPD low and the display released, as DPMS off does, then the
 * crossbar output. The route and the connector stay, and after the wake the link
 * connects again, as macOS replays the port's HPD.
 */
static bool dcp_s2r_ext_capable(struct apple_dcp *dcp)
{
	if (!dcp->hw.s2r_ext || !of_property_present(dcp->dev->of_node, "apple,display-power"))
		return false;
	if (dcp->fw_compat == DCP_FIRMWARE_V_27_0)
		return (!dcp->hw.s2r_untested || s2r_untested) && dcp->v27_methods &&
		       dcp->v27_methods[dcpep_unnamed_500].tag[0];
	return dcp->fw_compat == DCP_FIRMWARE_H17P;
}

/*
 * Taken as stopped, but a start since raised its domains and failed after the run bit,
 * as one a signal ended. Left running, it refuses every sleep; stopped, it comes back
 * from the sleep's power cycle like any other.
 */
static void dcp_s2r_stop_failed_start(struct apple_dcp *dcp)
{
	if (!dcp->s2r_domains_up ||
	    !(readl(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL) &
	      APPLE_DCP_COPROC_CPU_CONTROL_RUN))
		return;
	dev_warn(dcp->dev, "a failed start left the firmware running: stopping it for the sleep\n");
	dcp_s2r_cpu_stop(dcp);
}

/*
 * pmc-dcp counts the powered DCPs, as macOS keeps it: 0, 1, 2, 1, 0 across a wake. A DCP
 * counts from when this driver powers it up until it powers it off or a sleep stops it.
 */
static DEFINE_MUTEX(dcp_pmc_lock);
static unsigned int dcp_pmc_count;

static void dcp_pmc_set(struct apple_dcp *dcp, void __iomem *pmc, bool up)
{
	guard(mutex)(&dcp_pmc_lock);
	if (up != dcp->pmc_up) {
		dcp->pmc_up = up;
		if (up)
			dcp_pmc_count++;
		else if (dcp_pmc_count)
			dcp_pmc_count--;
	}
	writel(dcp_pmc_count, pmc);
}

/* The sleep controller lowers the domains and pmc-dcp itself. */
static void dcp_pmc_forget(struct apple_dcp *dcp)
{
	guard(mutex)(&dcp_pmc_lock);
	if (dcp->pmc_up && dcp_pmc_count)
		dcp_pmc_count--;
	dcp->pmc_up = false;
}

static void dcp_s2r_restart_failed_stop(struct apple_dcp *dcp);

/*
 * Crashed firmware takes no stop sequence, and refusing would hold every later sleep off until
 * reboot. Its CPU stops cold, as for a failed start, and the wake starts it again, as macOS
 * recovers a crashed DCP. A system sleep only: DPMS off still refuses it.
 */
static bool dcp_s2r_stops_crashed(struct apple_dcp *dcp)
{
	return READ_ONCE(dcp->crashed) && !IS_ERR_OR_NULL(dcp->rtk) &&
	       pm_suspend_target_state != PM_SUSPEND_ON;
}

static int dcp_s2r_stop_crashed(struct apple_dcp *dcp)
{
	void __iomem *control = dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL;
	int ret;

	dev_warn(dcp->dev, "firmware crashed: stopped cold for the sleep, started again after it\n");
	apple_rtkit_mailbox_off(dcp->rtk);
	writel(readl(control) & ~APPLE_DCP_COPROC_CPU_CONTROL_RUN, control);
	writel(readl(control) & ~APPLE_DCP_COPROC_CPU_CONTROL_RUN, control);
	dcp_s2r_find_darts(dcp);
	dcp->s2r_stopped = true;
	WRITE_ONCE(dcp->s2r_fw_down, true);
	ret = dcp_s2r_stop_streams(dcp);
	if (ret) {
		dcp_s2r_restart_failed_stop(dcp);
		return ret == -ETIMEDOUT ? -EBUSY : ret;
	}
	dcp_pmc_forget(dcp);
	device_set_wakeup_path(dcp->dev);

	return 0;
}

static void dcp_s2r_hdmi_irq_disable(struct apple_dcp *dcp)
{
	if (dcp->hdmi_hpd_irq && !dcp->s2r_hdmi_irq_disabled) {
		disable_irq(dcp->hdmi_hpd_irq);
		dcp->s2r_hdmi_irq_disabled = true;
	}
}

static void dcp_s2r_hdmi_irq_enable(struct apple_dcp *dcp)
{
	if (dcp->hdmi_hpd_irq && dcp->s2r_hdmi_irq_disabled) {
		dcp->s2r_hdmi_irq_disabled = false;
		dcp_fabric_run_resume(&dcp_resume_ops, dcp);
	}
}

static int dcp_s2r_ext_suspend(struct apple_dcp *dcp)
{
	int ret;

	if (READ_ONCE(dcp->s2r_fw_down)) {
		dcp_s2r_hdmi_irq_disable(dcp);
		dcp_s2r_stop_failed_start(dcp);
		dcp_s2r_find_darts(dcp);
		dcp->s2r_stopped = true;
		dcp_typec_route_park(dcp);
		ret = dcp_s2r_stop_streams(dcp);
		if (ret) {
			dcp_typec_route_unpark(dcp);
			return ret == -ETIMEDOUT ? -EBUSY : ret;
		}
		dcp_pmc_forget(dcp);
		device_set_wakeup_path(dcp->dev);
		return 0;
	}

	/*
	 * No A500 and no disconnect: the link and its crossbar output just go down.
	 * If dcp_s2r_stop_crashed() fails, it calls dcp_s2r_restart_failed_stop(),
	 * which re-enables hdmi_hpd_irq on a clean restart or leaves it disabled
	 * while the firmware stays crashed.
	 */
	if (dcp_s2r_stops_crashed(dcp)) {
		dcp_disable_typec_work(dcp, false);
		dcp_s2r_hdmi_irq_disable(dcp);
		dcp_typec_route_park(dcp);
		return dcp_s2r_stop_crashed(dcp);
	}
	if (READ_ONCE(dcp->crashed) || IS_ERR_OR_NULL(dcp->rtk))
		return -EBUSY;

	if (READ_ONCE(dcp->active_typec_route) || READ_ONCE(dcp->typec_cable_connected))
		dev_dbg(dcp->dev, "a display is attached: released for the sleep, connected again after it\n");

	dcp_disable_typec_work(dcp, false);
	dcp_s2r_hdmi_irq_disable(dcp);
	ret = dcp_external_disconnect(dcp, false);
	if (ret) {
		dcp_enable_typec_work(dcp);
		dcp_s2r_hdmi_irq_enable(dcp);
		return ret;
	}

	dcp_drain_for_sleep(dcp);
	cancel_delayed_work_sync(&dcp->swap_watchdog_wq);
	iomfb_pause_presentation(dcp, true);
	if (iomfb_queue_settle(dcp, msecs_to_jiffies(500))) {
		iomfb_pause_presentation(dcp, false);
		dcp_enable_typec_work(dcp);
		dcp_s2r_hdmi_irq_enable(dcp);
		dev_err(dcp->dev, "display updates still pending, refusing sleep\n");
		return -EBUSY;
	}

	/* The display's link went above: its crossbar output follows, as on macOS. */
	dcp_typec_route_park(dcp);

	ret = dcp_s2r_500(dcp);
	if (ret) {
		dev_err(dcp->dev, "no reply to A500: %d\n", ret);
		WRITE_ONCE(dcp->crashed, true);
		dcp_typec_route_unpark(dcp);
		/* Keep typec work and hdmi_hpd_irq disabled while firmware is crashed. */
		return ret == -ETIMEDOUT ? -EBUSY : ret;
	}
	usleep_range(4000, 5000);

	ret = apple_rtkit_sleep_stop(dcp->rtk, dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL);
	if (ret) {
		dev_err(dcp->dev, "firmware did not go idle: %d, control %#x status %#x\n", ret,
			readl(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL),
			readl(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_STATUS));
		WRITE_ONCE(dcp->crashed, true);
		dcp_typec_route_unpark(dcp);
		/* Keep typec work and hdmi_hpd_irq disabled while firmware is crashed. */
		return ret == -ETIMEDOUT ? -EBUSY : ret;
	}

	dcp_s2r_find_darts(dcp);
	dcp->s2r_stopped = true;
	WRITE_ONCE(dcp->s2r_fw_down, true);
	dev_dbg(dcp->dev, "firmware stopped for sleep: control %#x status %#x\n",
		readl(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL),
		readl(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_STATUS));

	ret = dcp_s2r_stop_streams(dcp);
	if (ret) {
		dcp_s2r_restart_failed_stop(dcp);
		return ret == -ETIMEDOUT ? -EBUSY : ret;
	}

	dcp_pmc_forget(dcp);
	device_set_wakeup_path(dcp->dev);

	return 0;
}

/* A failure before the firmware has stopped leaves it running, and refuses cleanly. */
static int dcp_s2r_suspend(struct apple_dcp *dcp)
{
	bool was_off;
	int ret;

	/*
	 * Not bound into the display subsystem (a component unbind released the RTKit
	 * session): nothing of the firmware is this driver's to stop.
	 */
	if (IS_ERR_OR_NULL(dcp->rtk))
		return 0;

	/* Still stopped from a suspend that never reached the commit. */
	if (READ_ONCE(dcp->s2r_fw_down)) {
		dcp_s2r_stop_failed_start(dcp);
		dcp_s2r_find_darts(dcp);
		dcp->s2r_stopped = true;
		ret = dcp_s2r_stop_streams(dcp);
		if (ret)
			return ret == -ETIMEDOUT ? -EBUSY : ret;
		dcp_pmc_forget(dcp);
		device_set_wakeup_path(dcp->dev);
		return 0;
	}

	if (dcp_s2r_stops_crashed(dcp))
		return dcp_s2r_stop_crashed(dcp);
	if (READ_ONCE(dcp->crashed) || IS_ERR_OR_NULL(dcp->rtk))
		return -EBUSY;

	dcp_s2r_answer_secure_port(dcp);

	dcp_drain_for_sleep(dcp);
	cancel_delayed_work_sync(&dcp->swap_watchdog_wq);

	iomfb_pause_presentation(dcp, true);
	if (iomfb_queue_settle(dcp, msecs_to_jiffies(500))) {
		iomfb_pause_presentation(dcp, false);
		dev_err(dcp->dev, "display updates still pending, refusing sleep\n");
		return -EBUSY;
	}

	/* Presentation stays paused if this fails: see dcp_s2r_quiesce(). */
	was_off = dcp->s2r_refused_off;
	ret = dcp_s2r_stop_firmware(dcp);
	if (ret) {
		if (READ_ONCE(dcp->s2r_fw_down))
			dcp_s2r_restart_failed_stop(dcp);
		return ret == -ETIMEDOUT ? -EBUSY : ret;
	}
	/* Dark since a refused idle, as after DPMS off: it stays so until DPMS on. */
	if (was_off)
		dcp->dpms_powered_off = true;

	dcp_pmc_forget(dcp);
	device_set_wakeup_path(dcp->dev);

	return 0;
}

static void dcp_s2r_ps_lower(void __iomem *reg)
{
	u32 val = readl(reg);

	if (val & BIT(28)) {
		val &= ~(BIT(28) | GENMASK(9, 8));
		writel(val, reg);
	}
	writel((val & ~GENMASK(3, 0)) | GENMASK(9, 8), reg);
}

/* A retention word: the whole of it from a hw-data layout, only its masked bits from the DT's. */
static void dcp_s2r_ret_write(void __iomem *reg, u32 mask, u32 val, u32 word)
{
	writel(mask ? (readl(reg) & ~mask) | (val & mask) : word, reg);
}

/* Its display-power words, pwrgate and pmc-dcp only where the layout has them. */
static int dcp_s2r_map_power(struct apple_dcp *dcp, void __iomem **ps, void __iomem **pwrgate,
			     void __iomem **pmc)
{
	struct device_node *np;

	*ps = *pwrgate = *pmc = NULL;
	np = of_parse_phandle(dcp->dev->of_node, "apple,display-power", 0);
	if (!np)
		return -ENODEV;
	*ps = of_iomap(np, of_property_match_string(np, "reg-names", "ps"));
	if (dcp_s2r_layout(dcp)->ret_ff)
		*pwrgate = of_iomap(np, of_property_match_string(np, "reg-names", "pwrgate"));
	if (dcp_s2r_layout(dcp)->pmc_dcp)
		*pmc = of_iomap(np, of_property_match_string(np, "reg-names", "pmc-dcp"));
	of_node_put(np);

	return *ps && (*pwrgate || !dcp_s2r_layout(dcp)->ret_ff) &&
	       (*pmc || !dcp_s2r_layout(dcp)->pmc_dcp) ? 0 : -ENODEV;
}

/* macOS's power-off, measured 3 of 3 on T8140. The firmware is stopped and its DARTs are off. */
static int dcp_s2r_domains_off(struct apple_dcp *dcp)
{
	const struct dcp_s2r_layout *l = dcp_s2r_layout(dcp);
	void __iomem *ps, *pwrgate, *pmc;
	u32 val;
	int ret;

	ret = dcp_s2r_map_power(dcp, &ps, &pwrgate, &pmc);
	if (ret)
		goto out;

	/*
	 * The display DART goes off with these domains, and every framebuffer is mapped
	 * into it: an unmap while they are off, a client freeing a buffer after DPMS off,
	 * would reach its registers and reset the SoC. The firmware's D572 does not say
	 * so on every firmware (27.2 reports 1 at the stop). Dark until the domains are
	 * back, as for an external DCP.
	 */
	if (dcp->s2r_disp_dart) {
		ret = apple_dart_power_dark(dcp->s2r_disp_dart, true);
		if (ret)
			goto out;
	}
	dcp->s2r_domains_up = false;
	if (pmc)
		dcp_pmc_set(dcp, pmc, false);
	val = readl(ps + l->disp_cpu);
	if (val & BIT(28))
		writel(val & ~(BIT(28) | GENMASK(9, 8)), ps + l->disp_cpu);
	if (l->ret_ff) {
		dcp_s2r_ret_write(pwrgate + l->ret_ff, l->ret_ff_mask, l->ret_ff_off, 3);
		dcp_s2r_ret_write(pwrgate + l->ret_mem, l->ret_mem_mask, l->ret_mem_off, 0);
	}
	dcp_s2r_ps_lower(ps + l->disp_cpu);
	dcp_s2r_ps_lower(ps + l->disp_fe);
	/* A layout without a system word has 0 there, a different domain's word. */
	if (l->disp_sys)
		dcp_s2r_ps_lower(ps + l->disp_sys);

	ret = readl_poll_timeout(ps + l->disp_cpu, val, !FIELD_GET(GENMASK(7, 4), val), 100,
				 50000);
	if (ret)
		dev_err(dcp->dev, "DISP_CPU did not power off: %#x\n", val);
	dev_dbg(dcp->dev, "display domains off: CPU %#x FE %#x SYS %#x\n",
		readl(ps + l->disp_cpu), readl(ps + l->disp_fe),
		l->disp_sys ? readl(ps + l->disp_sys) : 0);
out:
	if (ps)
		iounmap(ps);
	if (pwrgate)
		iounmap(pwrgate);
	if (pmc)
		iounmap(pmc);

	return ret;
}

/*
 * Exact mirror of the writes in macOS's power-off, measured 3 of 3. DISP_SYS and
 * DISP_FE first, then DISP_CPU with AUTO_ENABLE last.
 */
static int dcp_s2r_domains_on(struct apple_dcp *dcp)
{
	const struct dcp_s2r_layout *l = dcp_s2r_layout(dcp);
	void __iomem *ps, *pwrgate, *pmc;
	u32 val;
	int ret;

	ret = dcp_s2r_map_power(dcp, &ps, &pwrgate, &pmc);
	if (ret)
		goto out;

	if (l->disp_sys) {
		val = readl(ps + l->disp_sys) & ~(GENMASK(9, 8) | GENMASK(3, 0) | BIT(28));
		writel(val | 0xf, ps + l->disp_sys);
		writel(val | 0xf | BIT(28), ps + l->disp_sys);
	}
	val = readl(ps + l->disp_fe) & ~(GENMASK(9, 8) | GENMASK(3, 0));
	writel(val | 0xf, ps + l->disp_fe);
	val = readl(ps + l->disp_cpu) & ~(GENMASK(9, 8) | GENMASK(3, 0) | BIT(28));
	if (dcp->hw.s2r_ext) {
		/* Retain the external CPU when idle (apple,min-state = 4). */
		val = (val & ~DCP_PS_MIN) | FIELD_PREP(DCP_PS_MIN, 4);
		writel(val, ps + l->disp_cpu);
	}
	writel(val | 0xf, ps + l->disp_cpu);
	if (l->ret_ff) {
		dcp_s2r_ret_write(pwrgate + l->ret_ff, l->ret_ff_mask, l->ret_ff_on, 0);
		dcp_s2r_ret_write(pwrgate + l->ret_mem, l->ret_mem_mask, l->ret_mem_on, 1);
	}
	writel(val | 0xf | BIT(28), ps + l->disp_cpu);
	if (pmc)
		dcp_pmc_set(dcp, pmc, true);

	ret = readl_poll_timeout(ps + l->disp_cpu, val, FIELD_GET(GENMASK(7, 4), val) == 0xf,
				 100, 50000);
	if (ret)
		dev_err(dcp->dev, "DISP_CPU did not power on: %#x\n", val);
	else
		dcp->s2r_domains_up = true;
out:
	if (ps)
		iounmap(ps);
	if (pwrgate)
		iounmap(pwrgate);
	if (pmc)
		iounmap(pmc);

	return ret;
}

/*
 * DISPEXT0 up as macOS does it after a wake: SYS and FE on, then the CPU with PS_MIN 4 first,
 * since the wake reset it, then on, and pmc-dcp up once it reads on.
 */
static int dcp_s2r_ext_domains_on(struct apple_dcp *dcp)
{
	static const u16 sys_fe[] = { 0x288, 0x320 };
	struct device_node *np;
	void __iomem *ps = NULL, *pmc = NULL;
	u32 val;
	int i, ret = -ENODEV;

	if (dcp->hw.s2r_layout)
		return dcp_s2r_domains_on(dcp);

	np = of_parse_phandle(dcp->dev->of_node, "apple,display-power", 0);
	if (!np)
		return -ENODEV;
	ps = of_iomap(np, of_property_match_string(np, "reg-names", "ps"));
	pmc = of_iomap(np, of_property_match_string(np, "reg-names", "pmc-dcp"));
	of_node_put(np);
	if (!ps || !pmc)
		goto out;

	for (i = 0; i < ARRAY_SIZE(sys_fe); i++) {
		val = readl(ps + sys_fe[i]) & ~(GENMASK(9, 8) | GENMASK(3, 0) | BIT(28));
		writel(val | 0xf, ps + sys_fe[i]);
		writel(val | 0xf | BIT(28), ps + sys_fe[i]);
	}
	val = readl(ps + 0x328) & ~(GENMASK(9, 8) | GENMASK(3, 0) | BIT(28) | DCP_PS_MIN);
	val |= FIELD_PREP(DCP_PS_MIN, 4);
	writel(val, ps + 0x328);
	writel(val | 0xf, ps + 0x328);
	writel(val | 0xf | BIT(28), ps + 0x328);

	ret = readl_poll_timeout(ps + 0x328, val, FIELD_GET(GENMASK(7, 4), val) == 0xf,
				 100, 50000);
	if (ret) {
		dev_err(dcp->dev, "DISPEXT0_CPU did not power on: %#x\n", val);
	} else {
		dcp_pmc_set(dcp, pmc, true);
		dcp->s2r_domains_up = true;
	}
out:
	if (ps)
		iounmap(ps);
	if (pmc)
		iounmap(pmc);

	return ret;
}

/*
 * A firmware stopped while crashed is about to start over: forget the calls and the
 * transaction the old one left unanswered, and let the new one's messages through. A failed
 * start marks it crashed again.
 */
static void dcp_s2r_forget_crash(struct apple_dcp *dcp)
{
	if (!READ_ONCE(dcp->crashed))
		return;
	iomfb_reset_transport(dcp);
	WRITE_ONCE(dcp->crashed, false);
}

/*
 * DCPEXT back after a real sleep, the same way in every macOS wake measured: its domains,
 * its DART's streams, and a warm restart, with no secure port and no display-on call. After
 * its own power cycle the start is the same, with its display DART lit again.
 */
static int dcp_s2r_ext_start(struct apple_dcp *dcp, bool cycled)
{
	void __iomem *control = dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL;
	int ret;

	dcp_s2r_forget_crash(dcp);
	if (!dcp->s2r_dcp_dart)
		return -ENODEV;
	ret = apple_dart_gapf_ready(dcp->s2r_dcp_dart);
	if (!ret)
		ret = dcp_s2r_ext_domains_on(dcp);
	if (ret)
		return ret;
	/* Powered again: the invalidations held while it was dark run now. */
	if (dcp->s2r_disp_dart) {
		ret = apple_dart_power_dark(dcp->s2r_disp_dart, false);
		if (ret)
			return ret;
	}
	/* After the domains, whose writes it would reject, the DART protects them again. */
	ret = apple_dart_display_streams(dcp->s2r_dcp_dart, dcp_s2r_layout(dcp)->dcp_streams,
					 true, false);
	if (ret)
		return ret;
	/* Set up again before the firmware runs, which uses it right away. */
	if (dcp->hw.s2r_disp_dart_with_dcp && dcp->s2r_disp_dart) {
		ret = apple_dart_display_streams(dcp->s2r_disp_dart,
						 dcp_s2r_layout(dcp)->disp_streams, true, false);
		if (ret)
			return ret;
	}
	if (!cycled)
		return apple_rtkit_sleep_return(dcp->rtk, control);

	return apple_rtkit_power_cycled_return(dcp->rtk, control);
}

/* DISPEXT0 off in its own order, CPU first. Only the CPU has to power-gate to start again. */
static int dcp_s2r_ext_domains_off(struct apple_dcp *dcp)
{
	static const struct {
		u16 offset;
		u32 first, second;
		bool member;
	} steps[] = {
		{ 0x328, 0xf0400ff, 0xf0403f0 }, { 0x320, 0, 0x23f0, true }, { 0x288, 0, 0x23f0 },
	};
	struct device_node *np;
	void __iomem *ps = NULL, *pmc = NULL;
	int i, ret = -ENODEV;
	u32 val;

	if (dcp->hw.s2r_layout)
		return dcp_s2r_domains_off(dcp);

	np = of_parse_phandle(dcp->dev->of_node, "apple,display-power", 0);
	if (!np)
		return -ENODEV;
	ps = of_iomap(np, of_property_match_string(np, "reg-names", "ps"));
	pmc = of_iomap(np, of_property_match_string(np, "reg-names", "pmc-dcp"));
	of_node_put(np);
	if (!ps || !pmc)
		goto out;

	/*
	 * Its display DART goes off with DISPEXT0, and every framebuffer is mapped into it: a
	 * map during the hold would reach its registers. Dark until the domains are back.
	 */
	if (dcp->s2r_disp_dart) {
		ret = apple_dart_power_dark(dcp->s2r_disp_dart, true);
		if (ret)
			goto out;
	}
	dcp->s2r_domains_up = false;
	dcp_pmc_set(dcp, pmc, false);
	ret = 0;
	for (i = 0; i < ARRAY_SIZE(steps); i++) {
		int gated;

		if (steps[i].first)
			writel(steps[i].first, ps + steps[i].offset);
		writel(steps[i].second, ps + steps[i].offset);
		gated = readl_poll_timeout(ps + steps[i].offset, val,
					   !(val & GENMASK(7, 4)) && !(val & BIT(11)) &&
					   (steps[i].member || (val & BIT(8))), 100, 50000);
		dev_dbg(dcp->dev, "DISPEXT0 power word %#x reads %#x: %d\n", steps[i].offset, val,
			gated);
		if (i == 0 && gated)
			ret = gated;
	}
out:
	if (ps)
		iounmap(ps);
	if (pmc)
		iounmap(pmc);

	return ret;
}

#define DCP_S2R_EXT_CYCLE_HOLD_MS	1000

static bool dcp_s2r_ext_cpu_on(struct apple_dcp *dcp)
{
	struct device_node *np;
	void __iomem *ps;
	bool on;

	np = of_parse_phandle(dcp->dev->of_node, "apple,display-power", 0);
	if (!np)
		return false;
	ps = of_iomap(np, of_property_match_string(np, "reg-names", "ps"));
	of_node_put(np);
	if (!ps)
		return false;
	on = FIELD_GET(GENMASK(7, 4), readl(ps + (dcp->hw.s2r_layout ?
				dcp_s2r_layout(dcp)->disp_cpu : 0x328)));
	iounmap(ps);

	return on;
}

/*
 * After a refused sleep DCPEXT has idled with its power kept, and an idled firmware doesn't
 * wake again: power-cycle it through DISPEXT0's own sequence, then start it as after a sleep.
 * The sleep driver lowers DISPEXT0 before refusals of its own, and with it off the CPU and the
 * display DART don't answer, so it's raised first.
 */
static int dcp_s2r_ext_cycle(struct apple_dcp *dcp)
{
	void __iomem *control = dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL;
	int ret;

	if (!dcp->s2r_dcp_dart)
		return -ENODEV;
	ret = apple_dart_gapf_ready(dcp->s2r_dcp_dart);
	if (ret)
		return ret;
	if (!dcp_s2r_ext_cpu_on(dcp)) {
		dev_info(dcp->dev, "DISPEXT0 lowered by the refused sleep: raised for the cycle\n");
		ret = dcp_s2r_ext_domains_on(dcp);
		if (ret)
			return ret;
	}

	writel(readl(control) & ~APPLE_DCP_COPROC_CPU_CONTROL_RUN, control);
	writel(readl(control) & ~APPLE_DCP_COPROC_CPU_CONTROL_RUN, control);
	ret = dcp_s2r_ext_domains_off(dcp);
	if (!ret) {
		msleep(DCP_S2R_EXT_CYCLE_HOLD_MS);
		ret = dcp_s2r_ext_start(dcp, true);
	}

	return ret;
}

/* Between the main mailbox's IOP report and its AP on, measured 2 of 2. */
static void dcp_secure_port_map(void *data)
{
	struct apple_dcp *dcp = data;
	ktime_t start = ktime_get();

	dcp->secure_map_ret = apple_rtkit_port_map(dcp->secure_rtk, DCP_SECURE_TIMEOUT_MS);
	dcp->secure_map_us = ktime_us_delta(ktime_get(), start);
}

static int dcp_s2r_warm_restart(struct apple_dcp *dcp)
{
	int ret;

	if (IS_ERR_OR_NULL(dcp->rtk))
		return -ENODEV;
	dcp_s2r_forget_crash(dcp);
	ret = dcp_s2r_domains_on(dcp);
	if (ret)
		return ret;
	/* Powered again: the invalidations held while it was dark run now. */
	if (dcp->s2r_disp_dart) {
		ret = apple_dart_power_dark(dcp->s2r_disp_dart, false);
		if (ret)
			return ret;
	}

	/* After the domains, whose writes it would reject, the DART protects them again. */
	if (dcp->s2r_dcp_dart) {
		ret = apple_dart_display_streams(dcp->s2r_dcp_dart,
						 dcp_s2r_layout(dcp)->dcp_streams,
						 true, false);
		if (ret)
			return ret;
	}
	/* Set up again before the firmware runs, which uses it right away. */
	if (dcp->hw.s2r_disp_dart_with_dcp && dcp->s2r_disp_dart) {
		ret = apple_dart_display_streams(dcp->s2r_disp_dart,
						 dcp_s2r_layout(dcp)->disp_streams, true, false);
		if (ret)
			return ret;
	}

	if (dcp->secure_rtk) {
		dcp_secure_poll_stop(dcp);
		ret = apple_rtkit_port_restart(dcp->secure_rtk);
		if (ret)
			return ret;
	}

	ret = apple_rtkit_warm_restart(dcp->rtk);
	if (ret)
		return ret;

	writel(APPLE_DCP_COPROC_CPU_CONTROL_RUN, dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL);

	ret = apple_rtkit_boot_with(dcp->rtk, dcp->secure_rtk ? dcp_secure_port_map : NULL, dcp);
	if (ret)
		return ret;

	if (dcp->secure_rtk) {
		ret = dcp->secure_map_ret ?:
		      apple_rtkit_port_on(dcp->secure_rtk, DCP_SECURE_TIMEOUT_MS);
		if (ret)
			dev_warn(dcp->dev, "secure port handshake after restart: %d\n", ret);
		else
			dev_dbg(dcp->dev, "secure port up after restart, map took %lld us\n",
				dcp->secure_map_us);
		dcp_secure_poll_start(dcp);
	}

	return 0;
}

/*
 * Display on after a sleep, and after DPMS off: the warm restart, then the named calls
 * macOS sends first, A414(0), A478 x2, A476(1), A478, A412, then A473(1).
 *
 * Not sent: A439, which macOS overlaps with A473(1), A438 around swaps, A461 per frame
 * and A352. They stay unnamed, and A439 and A438 hold macOS kernel pointers. Linux
 * already lights the panel without A438 at boot.
 */
static int dcp_s2r_display_on(struct apple_dcp *dcp)
{
	bool done;
	int ret;

	ret = dcp_s2r_warm_restart(dcp);
	if (ret) {
		dev_err(dcp->dev, "warm restart failed: %d\n", ret);
		return ret;
	}

	WRITE_ONCE(dcp->s2r_dart_err, 0);
	reinit_completion(&dcp->s2r_dart_done);
	WRITE_ONCE(dcp->s2r_active, true);

	/* Out of band; either channel answered on macOS. */
	ret = dcp_s2r_power(dcp, true, true, true);
	if (ret) {
		dev_err(dcp->dev, "no reply to set_power_state(1): %d\n", ret);
		dcp_s2r_dart_end(dcp);
		return ret;
	}
	done = wait_for_completion_timeout(&dcp->s2r_dart_done,
					   msecs_to_jiffies(DCP_S2R_D572_TIMEOUT_MS));
	dcp_s2r_dart_end(dcp);
	if (!done && !completion_done(&dcp->s2r_dart_done)) {
		dev_warn(dcp->dev, "no D572 after set_power_state(1), scanout DART left off\n");
		return -ETIMEDOUT;
	}
	ret = READ_ONCE(dcp->s2r_dart_err);
	if (ret)
		dev_err(dcp->dev, "display DART stream on failed on D572: %d\n", ret);

	return ret;
}

/* Power kept: lowered as DPMS off does. A failed flush left the GAPF slice faulting that. */
static int dcp_s2r_refused_domains_off(struct apple_dcp *dcp)
{
	int ret = dcp->s2r_dcp_dart ? apple_dart_gapf_ready(dcp->s2r_dcp_dart) : -ENODEV;

	return ret ?: dcp_s2r_domains_off(dcp);
}

static void dcp_s2r_restart_done(struct apple_dcp *dcp, int ret)
{
	bool ext = dcp_s2r_ext_capable(dcp);

	dcp_s2r_put_darts(dcp);
	/* An attached display's crossbar output; its link reconnects from the Type-C work. */
	if (ext)
		dcp_typec_route_unpark(dcp);
	if (ret) {
		WRITE_ONCE(dcp->crashed, true);
		/* Firmware stays stopped/crashed, so hdmi_hpd_irq intentionally stays disabled. */
		dev_warn(dcp->dev, "firmware stopped for sleep, display stays off until reboot\n");
		return;
	}
	/* Back from a full restart, even after a failed start had marked it crashed. */
	WRITE_ONCE(dcp->crashed, false);
	WRITE_ONCE(dcp->s2r_fw_down, false);
	iomfb_pause_presentation(dcp, false);
	if (ext && !READ_ONCE(dcp->typec_work_enabled))
		dcp_enable_typec_work(dcp);
	if (ext && !dcp_is_typec_output(dcp) && dcp->hdmi_hpd &&
	    !READ_ONCE(dcp->active_typec_route)) {
		if (dcp->external_native) {
			dcp_fabric_hdmi_reinit(dcp, "after deep sleep");
		} else {
			if (dcp->hdmi_pwren)
				gpiod_set_value_cansleep(dcp->hdmi_pwren, 1);
			if (dcp->dp2hdmi_pwren)
				gpiod_set_value_cansleep(dcp->dp2hdmi_pwren, 1);
		}
		dcp_fixed_hdmi_reconnect(dcp, false);
	}
	if (ext)
		dcp_s2r_hdmi_irq_enable(dcp);
}

/*
 * If the display doesn't come back, the panel stays dark until reboot, and the driver
 * must not talk to the stopped firmware, so treat it as a crashed DCP. Nothing else in
 * the system depends on it.
 */
static int dcp_s2r_restart(struct apple_dcp *dcp, bool real)
{
	int ret = -EAGAIN;

	/*
	 * After a refused sleep the firmware has idled with its power kept, and an idled firmware
	 * doesn't wake again: the internal DCP comes back as DPMS on brings it, from a power
	 * cycle, and DCPEXT through its own.
	 */
	if (dcp_s2r_capable(dcp)) {
		ret = real ? 0 : dcp_s2r_refused_domains_off(dcp);
		if (!ret)
			ret = dcp_s2r_display_on(dcp);
		if (!real)
			dev_info(dcp->dev, "sleep refused: firmware restarted as for DPMS: %d\n",
				 ret);
	} else if (dcp_s2r_ext_capable(dcp)) {
		ret = real ? dcp_s2r_ext_start(dcp, false) : dcp_s2r_ext_cycle(dcp);
		if (!real)
			dev_info(dcp->dev, "sleep refused: firmware %s after a power cycle: %d\n",
				 ret ? "not back" : "back", ret);
		else if (ret)
			dev_err(dcp->dev, "warm restart failed: %d\n", ret);
	}
	dcp_s2r_restart_done(dcp, ret);

	return ret;
}

/*
 * A full wake that finds the panel off by DPMS. With wake_light, a lid read closed leaves
 * the display and its firmware off, as macOS keeps the internal display off with the lid
 * closed, and a lid read open lights the panel too. A lid not read only starts the firmware.
 */
static void dcp_s2r_wake_queue(struct apple_dcp *dcp)
{
	int closed = READ_ONCE(wake_light) ? apple_sleep_lid_closed_at_wake() : -ENODATA;

	if (closed > 0) {
		dev_info(dcp->dev, "wake: lid closed, display and firmware stay off\n");
		return;
	}
	dcp->s2r_wake_light = !closed;
	queue_work(system_highpri_wq, &dcp->s2r_prewarm_work);
}

static int dcp_s2r_resume(struct apple_dcp *dcp)
{
	bool real = pm_resume_via_firmware();

	dcp->s2r_stopped = false;
	/* No RTKit session since the suspend stopped it: nothing to start. */
	if (IS_ERR_OR_NULL(dcp->rtk))
		return 0;
	/* A real sleep took the domains' power. */
	if (real)
		dcp->s2r_domains_up = false;
	/* A dark wake sleeps again with the panel never lit, as if DPMS had turned it off. */
	if (pm_dark_wake() && dcp_s2r_capable(dcp) && !dcp->dpms_powered_off) {
		dcp->dpms_powered_off = true;
		dev_info(dcp->dev, "dark wake: firmware and panel stay off\n");
	}
	/* DCPEXT too, its crossbar output parked: dcp_s2r_dark_finish() if no resume follows. */
	if (pm_dark_wake() && dcp_s2r_ext_capable(dcp)) {
		dcp->s2r_dark_held = true;
		dev_info(dcp->dev, "dark wake: firmware and output stay off\n");
		return 0;
	}
	dcp->s2r_dark_held = false;
	/* Off by DPMS before the sleep: DPMS on, or this wake, brings it back. */
	if (dcp->dpms_powered_off) {
		/* Off after a refused idle, its power may be on: DPMS on needs it lowered. */
		if (!real)
			dcp_s2r_refused_domains_off(dcp);
		dcp_s2r_put_darts(dcp);
		if (real) {
			/* Its last frame is from before the sleep, and may not be what comes next. */
			WRITE_ONCE(dcp->s2r_scanout_stale, true);
			WRITE_ONCE(dcp->s2r_scanout_hold,
				   READ_ONCE(wake_prewarm_ms) && READ_ONCE(wake_light));
		}
		/* Its firmware starts now, alongside the devices still resuming. */
		if (real && !pm_dark_wake() && READ_ONCE(wake_prewarm_ms))
			dcp_s2r_wake_queue(dcp);
		return 0;
	}
	dcp_s2r_restart(dcp, real);

	return 0;
}

/*
 * The suspend after a dark wake failed before suspending DCPEXT, or before preparing it. It's
 * still down from the real sleep, whose wake reset its CPU: start it as after one.
 */
static void dcp_s2r_dark_finish(struct apple_dcp *dcp)
{
	int ret;

	if (!dcp->s2r_dark_held || pm_dark_wake() || IS_ERR_OR_NULL(dcp->rtk))
		return;
	dcp->s2r_dark_held = false;
	dcp->s2r_stopped = false;
	dcp_s2r_find_darts(dcp);
	ret = dcp_s2r_ext_start(dcp, true);
	dev_info(dcp->dev, "dark wake over without a resume: firmware %s: %d\n",
		 ret ? "not back" : "back", ret);
	dcp_s2r_restart_done(dcp, ret);
}

static int dcp_s2r_pm_notify(struct notifier_block *nb, unsigned long action, void *data)
{
	struct apple_dcp *dcp = container_of(nb, struct apple_dcp, s2r_pm_nb);

	if (action == PM_POST_SUSPEND) {
		dcp_s2r_dark_finish(dcp);
		dcp_v27_dark_replug_owed(dcp);
	}
	/*
	 * A J714s external display processor that has crashed cannot take its sleep calls, and
	 * the SoC cannot power down around it: the sleep is refused here, before the tasks
	 * freeze and before any device or port controller is told of it, so nothing has to be
	 * brought back. The processor stays as it is until a reboot.
	 */
	if (action == PM_SUSPEND_PREPARE && dcp_j714s_ext(dcp->dev) &&
	    !pm_suspend_default_s2idle() && READ_ONCE(dcp->crashed)) {
		dev_warn(dcp->dev, "the external display processor has crashed: sleep refused before anything is stopped (a reboot brings it back)\n");
		return notifier_from_errno(-EBUSY);
	}

	return NOTIFY_DONE;
}

static void dcp_s2r_pm_unregister(void *data)
{
	struct apple_dcp *dcp = data;

	unregister_pm_notifier(&dcp->s2r_pm_nb);
}

static int dcp_s2r_pm_register(struct apple_dcp *dcp)
{
	int ret;

	if (!dcp_s2r_ext_capable(dcp) && !dcp_j714s_ext(dcp->dev))
		return 0;
	dcp->s2r_pm_nb.notifier_call = dcp_s2r_pm_notify;
	ret = register_pm_notifier(&dcp->s2r_pm_nb);
	if (ret)
		return ret;

	return devm_add_action_or_reset(dcp->dev, dcp_s2r_pm_unregister, dcp);
}

/*
 * Its own suspend failed with the CPU stopped, and the PM core won't call .resume: start it
 * again as a refused sleep does, or the display stays dark until a later sleep gets through.
 */
static void dcp_s2r_restart_failed_stop(struct apple_dcp *dcp)
{
	dev_warn(dcp->dev, "stop failed with the CPU stopped: starting the firmware again\n");
	dcp_s2r_restart(dcp, false);
	dcp->s2r_stopped = false;
}

/*
 * DPMS on an internal panel with hw.s2r as macOS does a display sleep: the backlight to 0,
 * then the firmware stopped and the display domains off, and the reverse on wake. Not
 * during a system sleep: that path stops the firmware itself.
 */
static bool dcp_dpms_power_cycles(struct apple_dcp *dcp)
{
	return dcp_s2r_capable(dcp) && pm_suspend_target_state == PM_SUSPEND_ON;
}

static void __dcp_dpms_power_off(struct apple_dcp *dcp)
{
	ktime_t start = ktime_get();
	int ret;

	if (!dcp_dpms_power_cycles(dcp) || READ_ONCE(dcp->s2r_fw_down))
		return;

	ret = dcp_s2r_suspend(dcp);
	if (ret && !READ_ONCE(dcp->s2r_fw_down)) {
		dev_warn(dcp->dev, "DPMS: firmware stop refused, backlight only: %d\n", ret);
		return;
	}
	dcp->s2r_stopped = false;
	if (!ret)
		ret = dcp_s2r_domains_off(dcp);
	dcp_s2r_put_darts(dcp);
	dcp->dpms_powered_off = true;
	dev_dbg(dcp->dev, "DPMS: display powered off in %lld ms: %d\n",
		ktime_ms_delta(ktime_get(), start), ret);
}

/* After a refused idle the firmware still runs with the display off: light it again there. */
static void dcp_s2r_light_running(struct apple_dcp *dcp)
{
	int ret;

	dcp_s2r_find_darts(dcp);
	WRITE_ONCE(dcp->s2r_dart_err, 0);
	reinit_completion(&dcp->s2r_dart_done);
	WRITE_ONCE(dcp->s2r_active, true);
	ret = dcp_s2r_power(dcp, true, true, true);
	if (!ret) {
		bool done = wait_for_completion_timeout(&dcp->s2r_dart_done,
							msecs_to_jiffies(DCP_S2R_D572_TIMEOUT_MS));

		dcp_s2r_dart_end(dcp);
		if (!done && !completion_done(&dcp->s2r_dart_done)) {
			dev_warn(dcp->dev,
				 "no D572 after set_power_state(1), scanout DART left off\n");
			ret = -ETIMEDOUT;
		} else {
			ret = READ_ONCE(dcp->s2r_dart_err);
			if (ret)
				dev_err(dcp->dev, "display DART stream on failed on D572: %d\n",
					ret);
		}
	} else {
		dcp_s2r_dart_end(dcp);
	}
	dcp_s2r_put_darts(dcp);
	if (ret) {
		WRITE_ONCE(dcp->crashed, true);
		dev_err(dcp->dev, "display not back on the running firmware: %d\n", ret);
		return;
	}
	iomfb_pause_presentation(dcp, false);
	dev_dbg(dcp->dev, "display back on the running firmware\n");
}

static void dcp_dpms_power_on(struct apple_dcp *dcp)
{
	ktime_t start = ktime_get();
	int ret;

	/* A firmware start from the resume finishes first; then only the panel is left. */
	flush_work(&dcp->s2r_prewarm_work);
	cancel_delayed_work_sync(&dcp->s2r_prewarm_off_wq);
	guard(mutex)(&dcp->s2r_prewarm_lock);
	/* Lit by the resume: only the mode set and the first frame are left, in the commit. */
	if (dcp->s2r_wake_lit) {
		dcp->s2r_wake_lit = false;
		dev_info(dcp->dev, "DPMS on: panel already on, %lld ms after the resume lit it\n",
			 ktime_ms_delta(start, dcp->s2r_wake_lit_at));
		return;
	}
	if (dcp->s2r_prewarmed) {
		dcp->s2r_prewarmed = false;
		dcp->dpms_powered_off = false;
		dcp->s2r_refused_off = false;
		dcp_s2r_light_running(dcp);
		dev_info(dcp->dev, "DPMS on: panel lit on the firmware the resume started, %lld ms\n",
			 ktime_ms_delta(ktime_get(), start));
		return;
	}
	if (dcp->s2r_refused_off) {
		dcp->s2r_refused_off = false;
		dcp_s2r_light_running(dcp);
		return;
	}
	if (!dcp->dpms_powered_off)
		return;
	dcp->dpms_powered_off = false;
	if (!READ_ONCE(dcp->s2r_fw_down))
		return;

	dcp_s2r_find_darts(dcp);
	ret = dcp_s2r_display_on(dcp);
	dcp_s2r_put_darts(dcp);
	if (ret) {
		WRITE_ONCE(dcp->crashed, true);
		dev_err(dcp->dev, "DPMS: display power-on failed, it stays off: %d\n", ret);
		return;
	}
	WRITE_ONCE(dcp->s2r_fw_down, false);
	iomfb_pause_presentation(dcp, false);
	dev_dbg(dcp->dev, "DPMS: display powered on in %lld ms\n",
		ktime_ms_delta(ktime_get(), start));
}

/*
 * From the resume: the firmware up with the panel dark, the state a refused idle leaves,
 * which DPMS on, DPMS off and the next sleep all handle. macOS has DCP's HELLO 83 ms into
 * a wake and its first display call about 10 ms later. With the lid open and wake_light,
 * the panel then powers up too, still dark, as DPMS on would power it.
 */
static void dcp_s2r_prewarm_work(struct work_struct *work)
{
	struct apple_dcp *dcp = container_of(work, struct apple_dcp, s2r_prewarm_work);
	ktime_t start = ktime_get();
	bool light;
	s64 fw_ms;
	int ret;

	guard(mutex)(&dcp->s2r_prewarm_lock);
	light = dcp->s2r_wake_light;
	dcp->s2r_wake_light = false;
	if (!dcp->dpms_powered_off || !READ_ONCE(dcp->s2r_fw_down) || READ_ONCE(dcp->crashed) ||
	    IS_ERR_OR_NULL(dcp->rtk))
		return;
	dcp_s2r_find_darts(dcp);
	ret = dcp_s2r_warm_restart(dcp);
	if (ret) {
		/* Back as DPMS off left it, stopped and powered down: DPMS on starts it again. */
		dcp_s2r_stop_failed_start(dcp);
		if (!dcp_s2r_stop_streams(dcp))
			dcp_s2r_domains_off(dcp);
		else
			WRITE_ONCE(dcp->crashed, true);
		dcp_s2r_put_darts(dcp);
		dev_warn(dcp->dev, "wake: firmware start failed, DPMS on tries again: %d\n", ret);
		return;
	}
	dcp_s2r_put_darts(dcp);
	WRITE_ONCE(dcp->s2r_fw_down, false);
	dcp->s2r_refused_off = true;
	if (!light) {
		dcp->s2r_prewarmed = true;
		mod_delayed_work(system_freezable_wq, &dcp->s2r_prewarm_off_wq,
				 msecs_to_jiffies(READ_ONCE(wake_prewarm_ms)));
		dev_info(dcp->dev, "wake: firmware up in %lld ms, panel off until DPMS on\n",
			 ktime_ms_delta(ktime_get(), start));
		return;
	}

	/*
	 * Then what DPMS on would do: A414(0), A478 x2, A476(1), A478, A412, A473(1) and D572,
	 * as macOS's power path sends them 10 ms after DCP's HELLO. The backlight stays at its
	 * DPMS-off level, 0, until DPMS on: the compositor's first frame brings the old level.
	 */
	fw_ms = ktime_ms_delta(ktime_get(), start);
	dcp->s2r_refused_off = false;
	dcp->dpms_powered_off = false;
	dcp_s2r_light_running(dcp);
	if (READ_ONCE(dcp->crashed))
		return;
	dcp->s2r_wake_lit = true;
	dcp->s2r_wake_lit_at = ktime_get();
	mod_delayed_work(system_freezable_wq, &dcp->s2r_prewarm_off_wq,
			 msecs_to_jiffies(READ_ONCE(wake_prewarm_ms)));
	dev_info(dcp->dev, "wake: panel on in %lld ms (firmware %lld ms), dark until the first frame\n",
		 ktime_ms_delta(dcp->s2r_wake_lit_at, start), fw_ms);
}

/* DPMS stayed off after the wake, with the lid closed say: stopped again as DPMS off does. */
static void dcp_s2r_prewarm_off_work(struct work_struct *work)
{
	struct apple_dcp *dcp = container_of(to_delayed_work(work), struct apple_dcp,
					     s2r_prewarm_off_wq);

	guard(mutex)(&dcp->s2r_prewarm_lock);
	/* Lit and never shown: off as DPMS off does it, set_power_state(0) first. */
	if (dcp->s2r_wake_lit) {
		dcp->s2r_wake_lit = false;
		dev_info(dcp->dev, "wake: DPMS stayed off, panel and firmware off again\n");
		__dcp_dpms_power_off(dcp);
		return;
	}
	if (!dcp->s2r_prewarmed)
		return;
	dcp->s2r_prewarmed = false;
	dev_info(dcp->dev, "wake: DPMS stayed off, display firmware stopped again\n");
	__dcp_dpms_power_off(dcp);
}

static void dcp_dpms_power_off(struct apple_dcp *dcp)
{
	flush_work(&dcp->s2r_prewarm_work);
	cancel_delayed_work_sync(&dcp->s2r_prewarm_off_wq);
	guard(mutex)(&dcp->s2r_prewarm_lock);
	dcp->s2r_prewarmed = false;
	dcp->s2r_wake_lit = false;
	__dcp_dpms_power_off(dcp);
}

/*
 * Internal 26.6 DCP firmware stops cold when firmware-driven deep sleep will
 * cut display power, because there is no cold-restart path for it yet. In a
 * sleep dry run the coprocessor is left running and takes the ordinary suspend
 * path instead.
 */
static bool dcp_sleep_owned(struct apple_dcp *dcp)
{
	return IS_ENABLED(CONFIG_APPLE_SOC_SLEEP) && dcp->fw_compat == DCP_FIRMWARE_V_26_6 &&
	       !dcp->external && apple_sleep_commit_stops_coprocs() && !apple_sleep_dry_run();
}

bool dcp_s2r_firmware_stopped(struct platform_device *pdev)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);

	/* Whichever of this and the display subsystem suspends first: nothing commits to it. */
	return READ_ONCE(dcp->s2r_fw_down) || READ_ONCE(dcp->sleep_cold_stopped) ||
	       (pm_suspend_via_firmware() && dcp_sleep_owned(dcp));
}

#include "dcp-v27-sleep.inc"

/*
 * A deep sleep powers a T8132 dcpext down whole (iomfb_m4_ext_stop()), and its
 * firmware starts again from reset after it. Firmware that starts with its
 * DPTX port still connected brings the link up on hardware the sleep reset,
 * and crashes (an SError) with any display attached. So, in its deep-sleep
 * suspend, before A500 while its firmware still runs, its display is released
 * as an unplug releases it, HPD low first, and its crossbar output is parked.
 * The cable stays connected: dcp_t8132_sleep_reconnect() connects the display
 * again.
 */
static void dcp_t8132_sleep_release(struct apple_dcp *dcp)
{
	if (!dcp_is_t8132_ext(dcp) || pm_suspend_target_state != PM_SUSPEND_MEM)
		return;
	dcp_disable_typec_work(dcp, false);
	/*
	 * Connected again after the wake: the DRM replay waits for it, its
	 * connector held from before the HPD low.
	 */
	if (dptx_service_available(&dcp->dptxport[0]) &&
	    READ_ONCE(dcp->dptxport[0].connected))
		iomfb_m4_ext_relink_expect(dcp);
	dcp_t8132_hpd_low(dcp, 0);
	/* Released whatever the firmware answers (dcp_dptx_release_locked()). */
	dcp_dptx_disconnect(dcp, 0);
	dcp_typec_route_park(dcp);
	dcp->t8132_sleep_released = true;
}

/* After the sleep, or a suspend that failed: the route back, then the link. */
static void dcp_t8132_sleep_reconnect(struct apple_dcp *dcp)
{
	if (!dcp->t8132_sleep_released)
		return;
	dcp->t8132_sleep_released = false;
	dcp_typec_route_unpark(dcp);
	/*
	 * A display unplugged from now on (or already) is not waited for: an
	 * unplug clears the cable and reports the display lost under hpd_mutex
	 * (dcp_dptx_disconnect_oob()), so one of the two sees the other.
	 */
	scoped_guard(mutex, &dcp->hpd_mutex)
		iomfb_m4_ext_relink_arm(dcp, READ_ONCE(dcp->typec_cable_connected));
	/* Queues the connect while the cable is still there. */
	dcp_enable_typec_work(dcp);
}

/*
 * Its firmware stopped for the sleep (iomfb_m4_ext_stop()) starts again from
 * reset: the calls of an earlier teardown that timed out are never answered
 * now, and its connect after the wake does not wait for them
 * (dcp_t8132_wait_teardown_answers()).
 */
static void dcp_t8132_sleep_stopped(struct apple_dcp *dcp)
{
	if (!dcp_is_t8132_ext(dcp) || !dcp->dptxep || !iomfb_m4_ext_stopped(dcp))
		return;
	afk_compact_orphans_drop(dcp->dptxep);
	WRITE_ONCE(dcp->t8132_release_late, false);
}

/**
 * dcp_sleep_keeps_firmware - whether a DCP's firmware runs through this sleep
 * @dev: the DCP device
 *
 * For blocks the DCP's firmware drives (DP audio), from their late suspend,
 * after every device's .suspend. It takes the DCP's device lock, which can
 * sleep, so it is not for the noirq phase. True when the DCP's suspend left
 * its coprocessor running with its domains on, or when no driver is bound
 * (a boot stage or an earlier bind may have left the firmware running).
 * False when the suspend stopped the firmware (S2R, the 27.x sleep, an M4
 * stop or power gate) or never ran it.
 */
bool dcp_sleep_keeps_firmware(struct device *dev)
{
	struct apple_dcp *dcp;
	bool runs;

	device_lock(dev);
	dcp = dev->driver ? dev_get_drvdata(dev) : NULL;
	runs = !dev->driver || (dcp && dcp->sleep_fw_runs);
	device_unlock(dev);

	return runs;
}
EXPORT_SYMBOL_GPL(dcp_sleep_keeps_firmware);

static int dcp_platform_suspend(struct device *dev)
{
	struct apple_dcp *dcp = dev_get_drvdata(dev);

	dcp->sleep_fw_runs = false;
	/* Its power sequences may crash the DCP and blank the panel. */
	if (dcp_takeover_was_aborted(dcp))
		return -EBUSY;
	/* The iBoot interface's display stays powered across system sleep. */
	if (dcp_is_iboot(dcp))
		return 0;

	/*
	 * An external DCP given up at probe may never have set up the works
	 * below, and one given up has nothing to put down.
	 */
	if (READ_ONCE(dcp->ext_dead))
		return 0;

	/* A firmware start from the last resume finishes first; this sleep stops it again. */
	flush_work(&dcp->s2r_prewarm_work);
	cancel_delayed_work_sync(&dcp->s2r_prewarm_off_wq);
	dcp->s2r_prewarmed = false;

	if (pm_suspend_via_firmware() && dcp_v27_sleep_selected(dcp))
		return dcp_v27_sleep_suspend(dcp);

	if (READ_ONCE(dcp->sleep_cold_stopped))
		return 0;
	if (pm_suspend_via_firmware() && dcp_sleep_owned(dcp)) {
		u32 control = readl(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL);
		struct apple_rtkit *rtk = dcp->rtk ?: dcp_v26_rtkit(dcp);

		dev_warn(dev, "display coprocessor stopped cold for sleep (control %#x); panel stays off until reboot\n",
			 control);
		WRITE_ONCE(dcp->quiescing, true);
		/*
		 * Run the 26.6 firmware's panel-off and sleep-entry calls, then
		 * request RTKit AP and IOP idle before halting the coprocessor.
		 */
		dcp_v26_sleep_calls(dcp, 2);
		if (!IS_ERR_OR_NULL(rtk)) {
			int ret = apple_rtkit_idle_with(rtk, dcp_secure_port_idle, dcp);

			if (ret)
				dev_warn(dev, "RTKit idle before cold stop failed: %d\n", ret);
		}
		WRITE_ONCE(dcp->sleep_cold_stopped, true);
		dcp_s2r_cpu_stop(dcp);
		return 0;
	}

	/*
	 * The same stop as DPMS off; without this system-suspend path an active
	 * panel leaves the DCP running. Probe already gates a derived power
	 * layout (T8142) on appledrm.s2r_untested.
	 */
	if (pm_suspend_via_firmware() && dcp_s2r_capable(dcp)) {
		int ret = dcp_s2r_suspend(dcp);

		/* Lit by the last resume with its CRTC off: the next resume finds it off by DPMS. */
		if (!ret && dcp->s2r_wake_lit) {
			dcp->s2r_wake_lit = false;
			dcp->dpms_powered_off = true;
		}
		return ret;
	}
	if (pm_suspend_via_firmware() && dcp_s2r_ext_capable(dcp))
		return dcp_s2r_ext_suspend(dcp);

	/*
	 * T8132: setPowerState powers the display down; the coprocessor keeps
	 * running and its power domains stay on, as below, unless the internal
	 * display is blanked and this is a deep sleep, or appledrm.power_gate_ms
	 * is set: then the coprocessor and its domains are powered down too
	 * (iomfb_m4_suspend()).
	 */
	if (iomfb_is_m4(dcp)) {
		int ret;

		dcp_t8132_sleep_release(dcp);
		ret = iomfb_m4_suspend(dcp);
		if (ret) {
			dcp_t8132_sleep_reconnect(dcp);
			return ret;
		}
		dcp_t8132_sleep_stopped(dcp);
		dcp->sleep_fw_runs = !iomfb_m4_sleep_stopped(dcp);
		device_set_wakeup_path(dev);
		if (dcp->sleep_fw_runs)
			dcp_sleep_hold_phys(dcp);
		return 0;
	}
	if (dcp_is_ext26(dcp) && pm_suspend_target_state != PM_SUSPEND_TO_IDLE) {
		dev_warn(dev, "native26 refuses non-s2idle target %d\n", pm_suspend_target_state);
		return -EBUSY;
	}
	iomfb_v14_7_backlight_suspend(dcp);

	/* Serialize PM against explicit bring-up, including queued startup work.
	 * Before a startup attempt the device remains suspendable. After any
	 * attempt we cannot prove DMA/firmware quiescence, even on failure.
	 */
	if (dcp->external) {
		const char *why;

		mutex_lock(&dcp->hpd_mutex);
		why = dcp_external_sleep_vetoed(dcp);
		if (why) {
			mutex_unlock(&dcp->hpd_mutex);
			if (dcp->external_native)
				dev_warn(dev, "suspend refused: %s\n", why);
			else
				dev_warn(dev, "external firmware/scanout attempted: suspend refused; retained DMA requires reboot\n");
			return -EBUSY;
		}
		WRITE_ONCE(dcp->external_suspended, true);
		mutex_unlock(&dcp->hpd_mutex);
	}

	if (dcp_is_retained_external(dcp)) {
		int ret;

		if (!dcp_is_ext26(dcp))
			dcp_disable_typec_work(dcp, false);
		ret = dcp_external_disconnect(dcp, false);
		if (ret) {
			if (!dcp_is_ext26(dcp))
				dcp_enable_typec_work(dcp);
			return ret;
		}
		if (dcp_is_ext26(dcp) &&
		    !(readl(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL) & APPLE_DCP_COPROC_CPU_CONTROL_RUN))
			return -EHOSTDOWN;
		/*
		 * The crossbar shares the ATC power domain, which an s2idle can take
		 * down too: with deep sleep selected, the USB controller stops for any
		 * sleep and stops holding it. The crossbar then wakes with its route
		 * lost, while the mux core still holds the selection, and the link
		 * never trains again (DEVICE_NOT_RESPONDING). Take the output down
		 * while it has power and select it again on resume, as s2r does.
		 */
		/* Pair with the H17P unpark; native26 has its own retained resume. */
		if (dcp_is_external_h17p(dcp))
			dcp_typec_route_park(dcp);
		dcp->sleep_fw_runs = true;
		device_set_wakeup_path(dev);
		dcp_sleep_hold_phys(dcp);
		if (dcp_is_ext26(dcp))
			dev_dbg(dev, "native26 retained s2idle stop; firmware and supplier leases held\n");
		return 0;
	}

	dcp_drain_for_sleep(dcp);
	/*
	 * The Type-C route reports cable removal through
	 * dcp_dptx_disconnect_oob(). A DP tunnel kept through the sleep stays
	 * connected, and resume powers the CRTC back up through dcp_poweron()
	 * as after DPMS off.
	 */
	dcp_disable_typec_work(dcp, false);
	cancel_delayed_work_sync(&dcp->swap_watchdog_wq);
	if (dcp->external_native)
		disable_work_sync(&dcp->external_audio_work);

	if (dcp->avep)
		av_service_disconnect(dcp);

	if (dcp->hdmi_hpd_irq) {
		disable_irq(dcp->hdmi_hpd_irq);
		/*
		 * The firmware runs through this sleep, so the HDMI output
		 * keeps its link as through DPMS off (see dcp_poweroff()), and
		 * resume lights it again through dcp_poweron(). Only a display
		 * that is gone is reported and released here. Releasing one
		 * that stays attached reports it unplugged, and nothing
		 * connects it again after the wake: its HPD stays high, so no
		 * edge comes, and a CRTC userspace turned off for the unplug
		 * never runs dcp_poweron(). A T6030 native output's resume sets
		 * its PHY and crossbar up again (dcp_fabric_hdmi_reinit()),
		 * which needs the link down, so it is still released.
		 */
		if (!dcp->active_typec_route &&
		    (dcp->external_native ||
		     gpiod_get_value_cansleep(dcp->hdmi_hpd) <= 0)) {
			disconnected_hpd_event(dcp->connector);
			dcp_dptx_disconnect(dcp, 0);
		}
	}
	/*
	 * Set the device as a wakeup device, which forces its power
	 * domains to stay on. We need this as we do not support full
	 * shutdown properly yet.
	 */
	dcp->sleep_fw_runs = true;
	device_set_wakeup_path(dev);
	dcp_sleep_hold_phys(dcp);
	/* Last: the steps above still talk to the coprocessor. */
	dcp_hold_for_sleep(dcp);

	return 0;
}

void dcp_hdmi_disconnect(struct apple_dcp *dcp)
{
	disconnected_hpd_event(dcp->connector);
	dcp_dptx_disconnect(dcp, 0);
}

static int dcp_platform_resume(struct device *dev)
{
	struct apple_dcp *dcp = dev_get_drvdata(dev);

	dcp->sleep_fw_runs = false;
	if (dcp_takeover_was_aborted(dcp))
		return 0;
	if (dcp_is_iboot(dcp))
		return 0;

	if (dcp_v27_sleep_selected(dcp) && READ_ONCE(dcp->sleep_v27_closed))
		return dcp_v27_sleep_resume(dcp);

	/* Stopped cold, with no restart path until reboot. */
	if (READ_ONCE(dcp->sleep_cold_stopped))
		return 0;

	if (dcp->s2r_stopped)
		return dcp_s2r_resume(dcp);

	if (iomfb_is_m4(dcp)) {
		int ret = iomfb_m4_resume(dcp);

		dcp_t8132_sleep_reconnect(dcp);
		return ret;
	}
	if (READ_ONCE(dcp->ext_dead))
		return 0;

	dcp->link_recovery_tries = 0;
	if (dcp_is_ext26(dcp)) {
		if (!(readl(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL) & APPLE_DCP_COPROC_CPU_CONTROL_RUN) ||
		    READ_ONCE(dcp->crashed)) {
			WRITE_ONCE(dcp->ext26_blocked, true);
			WRITE_ONCE(dcp->external_error, -EHOSTDOWN);
			dev_err(dev, "native26 firmware did not survive s2idle; retained session requires reboot\n");
			return -EHOSTDOWN;
		}
		WRITE_ONCE(dcp->external_suspended, false);
		/* Complete restarts discovery after DRM has dropped the stale CRTC. */
		dev_dbg(dev, "native26 resumed retained firmware; discovery waits for PM complete\n");
		return 0;
	}
	dcp_release_after_sleep(dcp);
	iomfb_v14_7_backlight_resume(dcp);
	/* Its crossbar output, parked by the suspend, before the link connects again. */
	if (dcp_is_external_h17p(dcp))
		dcp_typec_route_unpark(dcp);
	dcp_enable_typec_work(dcp);
	/* The HDMI output's PHY and crossbar may have lost their setup in sleep. */
	if (dcp->external_native)
		dcp_fabric_hdmi_reinit(dcp, "after system sleep");
	/* Before the HPD IRQ comes back: an edge from now on is replayed. */
	if (dcp->hdmi_hpd_irq)
		dcp_hdmi_unplugged_in_sleep(dcp);
	/* Observe future edges before sampling any edges lost in sleep. */
	if (dcp->hdmi_hpd_irq)
		dcp_fabric_run_resume(&dcp_resume_ops, dcp);
	if (dcp->external_native)
		enable_work(&dcp->external_audio_work);

	if (dcp->avep)
		av_service_connect(dcp);

	return 0;
}

/*
 * Hibernation: the T8132 power-down keeps the retained session, which a
 * hibernation image cannot carry across the boot that restores it.
 */
static int dcp_platform_freeze(struct device *dev)
{
	if (iomfb_is_m4(dev_get_drvdata(dev)))
		return -EBUSY;
	return dcp_platform_suspend(dev);
}

static const struct dev_pm_ops dcp_platform_pm_ops = {
	.prepare = pm_sleep_ptr(dcp_platform_prepare),
	.complete = pm_sleep_ptr(dcp_platform_complete),
	.suspend = pm_sleep_ptr(dcp_platform_suspend),
	.resume = pm_sleep_ptr(dcp_platform_resume),
	.freeze = pm_sleep_ptr(dcp_platform_freeze),
	.thaw = pm_sleep_ptr(dcp_platform_resume),
	.poweroff = pm_sleep_ptr(dcp_platform_freeze),
	.restore = pm_sleep_ptr(dcp_platform_resume),
};

static const struct apple_dcp_hw_data apple_dcp_hw_t6020 = {
	.num_dptx_ports = 1,
	.t6020_tunnel_flow = true,
};

static const struct apple_dcp_hw_data apple_dcp_hw_t6020_dcpext = {
	.num_dptx_ports = 2,
	.t6020_tunnel_flow = true,
};

static const struct apple_dcp_hw_data apple_dcp_hw_t8112 = {
	.num_dptx_ports = 2,
};

/* The internal T8140 endpoint uses the H17P method profile. */
static const struct resource t8140_firmware_clock =
	DEFINE_RES_MEM(0x302800000, 0xbc000);

static const struct apple_dcp_hw_data apple_dcp_hw_t8140 = {
	.num_dptx_ports = 0,
	.adopt_live_session = true,
	.firmware_compat = DCP_FIRMWARE_H17P,
	.firmware_clock = &t8140_firmware_clock,
	.firmware_display_windows = 5,
	.firmware_scratch = 0x20000,
	.firmware_request = 0x68000,
	.s2r = true,
	.s2r_layout = &dcp_s2r_t8140,
};

/* Separate from the established internal-panel H17P profile. */
static const struct apple_dcp_hw_data apple_dcp_hw_t8140_external = {
	.num_dptx_ports = 1,
	.iomfb_method_profile = DCP_IOMFB_METHODS_H17P_EXTERNAL,
	.adopt_live_session = false,
	.firmware_compat = DCP_FIRMWARE_H17P,
	.firmware_clock = &t8140_firmware_clock,
	.firmware_display_windows = 4,
	/* Native PMGR BWR agent 2 and boost agent 3 for DISPEXT0. */
	.firmware_scratch = 0x28000,
	.firmware_request = 0x70000,
	.s2r_ext = true,
};

/*
 * M5 (T8142) runs H17-generation DCP firmware with the H17G method numbering
 * and is left running by the bootloader.
 */
static const struct apple_dcp_hw_data apple_dcp_hw_t8142 = {
	.num_dptx_ports = 0,
	.iomfb_method_profile = DCP_IOMFB_METHODS_H17G,
	.adopt_live_session = true,
	.firmware_compat = DCP_FIRMWARE_H17P,
	/* Firmware 27.0's sleep calls (iomfb_v27.c): only with appledrm.s2r_untested */
	.s2r = true,
	.s2r_untested = true,
	.s2r_no_secure_port = true,
	.s2r_layout = &dcp_s2r_t8142,
};

/* T8103's DCP: the firmware stop around DPMS off and system sleep, with its own power words */
static const struct apple_dcp_hw_data apple_dcp_hw_t8103 = {
	.num_dptx_ports = 0,
	.s2r = true,
	.s2r_no_secure_port = true,
	.s2r_layout = &dcp_s2r_t8103,
	.map_reg_dart = true,
	.s2r_disp_dart_with_dcp = true,
};

/* T8103's external DCP: maps register windows through its DART and stops/restarts across S2R */
static const struct apple_dcp_hw_data apple_dcp_hw_t8103_dcpext = {
	.num_dptx_ports = 2,
	.s2r_ext = true,
	.s2r_no_secure_port = true,
	.s2r_layout = &dcp_s2r_t8103_ext,
	.map_reg_dart = true,
	.s2r_disp_dart_with_dcp = true,
};

static const struct apple_dcp_hw_data apple_dcp_hw_dcp = {
	.num_dptx_ports = 0,
};

static const struct apple_dcp_hw_data apple_dcp_hw_t6030 = {
	.iboot_handoff = "apple,t6030-handoff",
	.num_dptx_ports = 1,
};

static const struct apple_dcp_hw_data apple_dcp_hw_t8122 = {
	.iboot_handoff = "apple,t8122-handoff",
	.num_dptx_ports = 2,
};

/* The internal panel only, through the 14.x IOMFB, as on T6030. */
static const struct apple_dcp_hw_data apple_dcp_hw_t6031 = {
	.iboot_handoff = "apple,t6031-handoff",
	.num_dptx_ports = 1,
};

static const struct apple_dcp_hw_data apple_dcp_hw_t6030_dcpext = {
	.num_dptx_ports = 1,
};

static const struct apple_dcp_hw_data apple_dcp_hw_t8122_dcpext = {
	.num_dptx_ports = 2,
	.fw_14_7_endpoints = true,
};

static const struct apple_dcp_hw_data apple_dcp_hw_dcpext = {
	.num_dptx_ports = 2,
};

#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T8132)
static const struct apple_dcp_hw_data apple_dcp_hw_t8132 = {
	.adopt_live_session = true,
	.firmware_compat = DCP_FIRMWARE_M4,
};

/* An external DCP: two DPTX port services, dcpdptx-port-epic units 0 and 1. */
static const struct apple_dcp_hw_data apple_dcp_hw_t8132_dcpext = {
	.adopt_live_session = true,
	.firmware_compat = DCP_FIRMWARE_M4,
	.num_dptx_ports = 2,
};
#endif

/* T6041 (M4 Pro/Max), desktop 26.6 firmware */
static const struct apple_dcp_hw_data apple_dcp_hw_t6041 = {
	.iboot_handoff = "apple,t6041-handoff",
	.num_dptx_ports = 2,
};

static const struct apple_dcp_hw_data apple_dcp_hw_t6041_dcpext = {
	.num_dptx_ports = 2,
	.sink_metadata_edid = true,
};

static const struct apple_dcp_hw_data apple_dcp_hw_t6050 = {
	.v27_sleep_protocol = true,
	/* Off until recovery from a real and from an aborted wake is validated. */
	.v27_sleep_recovery = false,
	.firmware_dma_bits = 41,
	.num_dptx_ports = 0,
	.adopt_live_session = true,
	.firmware_compat = DCP_FIRMWARE_V_27_0,
	.only_120hz_modes = true,
};

static const struct apple_dcp_hw_data apple_dcp_hw_t6050_dcpext = {
	/* Off: an inactive display DART's and its GAPF slice's handling is not validated. */
	.v27_sleep_protocol = false,
	/* Off until recovery from a real and from an aborted wake is validated. */
	.v27_sleep_recovery = false,
	.firmware_dma_bits = 41,
	.num_dptx_ports = 2,
	.adopt_live_session = true,
	.firmware_compat = DCP_FIRMWARE_V_27_0,
	.sink_metadata_edid = true,
	.link_report = true,
	/* Its ports are announced on firmware 27's default endpoint. */
	.dptx_endpoint = DPTX_ENDPOINT_V2,
};

/*
 * T8142's external processors (dcpext0/1: the Airs' two USB-C ports, the
 * J704's HDMI) run the internal DCP's firmware 27 image and are left running
 * idle by iBoot, like T6050's. Their services sit where macOS 27.2 binds
 * them on a J815 (IORegistry under iop-dcpextN-nub): AppleDCPDPTXController
 * (dcpav-/dcpdp-controller-epic, units 0 and 1) on DPTX_CONTROLLER_ENDPOINT,
 * and AppleDCPDPTXRemotePort (dcpdptx-port-epic, units 0 and 1) on
 * DPTX_ENDPOINT, not on firmware 27's DPTX_ENDPOINT_V2. The J704's tree
 * (dmitzsaz) opens the same ones. Type-C uses port 0.
 */
static const struct apple_dcp_hw_data apple_dcp_hw_t8142_dcpext = {
	.num_dptx_ports = 2,
	.adopt_live_session = true,
	.firmware_compat = DCP_FIRMWARE_V_27_0,
	.sink_metadata_edid = true,
	.dptx_endpoint = DPTX_ENDPOINT,
	.dptx_controller = true,
	/* TEST: firmware 27.2 link release, gated by appledrm.s2r_untested. */
	.s2r_ext = true,
	.s2r_untested = true,
	.s2r_no_secure_port = true,
	.s2r_layout = &dcp_s2r_t8142_ext[0],
};

#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T8152)
/*
 * T8152 (J873g): the DCP and both DCPEXTs, driven through the firmware's
 * iBoot interface (disp0-service, dispext-service) over AFKv2, with the
 * DPAV controller and DPTX port endpoints opened as the firmware expects
 * them. The bootloader leaves each session running or quiesced; a running
 * one is taken without the RTKit handshake.
 */
static const struct apple_dcp_hw_data apple_dcp_hw_t8152_iboot = {
	.num_dptx_ports = 2,
	.firmware_compat = DCP_FIRMWARE_IBOOT,
	.afk_v2 = true,
	.afk_adopt_endpoints = true,
	.afk_announced_names = true,
	.afk_timeout_ms = 3000,
};
#endif

static const struct of_device_id of_match[] = {
	{ .compatible = "apple,t8142-dcpext", .data = &apple_dcp_hw_t8142_dcpext },
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T8152)
	{ .compatible = "apple,t8152-dcp-iboot", .data = &apple_dcp_hw_t8152_iboot },
#endif
	{ .compatible = "apple,t6041-dcp", .data = &apple_dcp_hw_t6041, },
	{ .compatible = "apple,t6041-dcpext", .data = &apple_dcp_hw_t6041_dcpext, },
	{ .compatible = "apple,t6050-dcp", .data = &apple_dcp_hw_t6050 },
	{ .compatible = "apple,t6050-dcpext", .data = &apple_dcp_hw_t6050_dcpext },
	{ .compatible = "apple,t6020-dcp", .data = &apple_dcp_hw_t6020,  },
	{ .compatible = "apple,t6020-dcpext", .data = &apple_dcp_hw_t6020_dcpext, },
	{ .compatible = "apple,t8103-dcp", .data = &apple_dcp_hw_t8103,  },
	{ .compatible = "apple,t8103-dcpext", .data = &apple_dcp_hw_t8103_dcpext, },
	{ .compatible = "apple,t8112-dcp", .data = &apple_dcp_hw_t8112,  },
	{ .compatible = "apple,t8140-dcp", .data = &apple_dcp_hw_t8140,  },
	{ .compatible = "apple,t8140-dcpext", .data = &apple_dcp_hw_t8140_external, },
	{ .compatible = "apple,t8142-dcp", .data = &apple_dcp_hw_t8142,  },
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T8132)
	{ .compatible = "apple,t8132-dcp", .data = &apple_dcp_hw_t8132, },
	/*
	 * Same firmware as the internal DCP; adopted from the boot loader. The
	 * J773g's on 27.2 is a firmware-27 pipe (apple_dcp_hw_t8132_dcpext_v27).
	 */
	{ .compatible = "apple,t8132-dcpext", .data = &apple_dcp_hw_t8132_dcpext, },
#endif
	{ .compatible = "apple,t6030-dcp", .data = &apple_dcp_hw_t6030, },
	{ .compatible = "apple,t6030-dcpext", .data = &apple_dcp_hw_t6030_dcpext, },
	{ .compatible = "apple,t8122-dcp", .data = &apple_dcp_hw_t8122, },
	{ .compatible = "apple,t6031-dcp", .data = &apple_dcp_hw_t6031, },
	{ .compatible = "apple,t6034-dcp", .data = &apple_dcp_hw_t6031, },
	{ .compatible = "apple,t8122-dcpext", .data = &apple_dcp_hw_t8122_dcpext, },
	{ .compatible = "apple,dcp",       .data = &apple_dcp_hw_dcp,    },
	{ .compatible = "apple,dcpext",    .data = &apple_dcp_hw_dcpext, },
	{}
};
MODULE_DEVICE_TABLE(of, of_match);

static struct platform_driver apple_platform_driver = {
	.driver_managed_dma = true,
	.probe		= dcp_platform_probe,
	.remove		= dcp_platform_remove,
	.shutdown	= dcp_platform_shutdown,
	.driver	= {
		.name = "apple-dcp",
		.dev_groups = dcp_peer_probe_groups,
		.of_match_table	= of_match,
		.pm = pm_sleep_ptr(&dcp_platform_pm_ops),
	},
};

/*
 * T6041 suspend-to-RAM: each display firmware is stopped from Linux before the sleep, from the
 * display subsystem's own suspend, and the internal one is restarted warm after the wake.
 */
static int dcp_stop_poller(void *data)
{
	while (!kthread_should_stop()) {
		apple_rtkit_poll(data);
		usleep_range(500, 1000);
	}
	return 0;
}

static int dcp_t6041_recommit(struct apple_dcp *dcp);

static int dcp_t6041_stop_one(struct device *dev, void *data)
{
	struct apple_dcp *dcp = dev_get_drvdata(dev);
	bool external = *(bool *)data;
	struct task_struct *poller;
	bool keep_set = false;
	bool powered_off = false;
	/* The display DART's streams turned off here, not by a D572(0). */
	bool streams_off = false;
	bool idle_attempted = false;
	bool idle;
	u32 ctrl, status;
	int ret;

	/* dcp->external is only set on T6030. */
	if (!dcp || IS_ERR_OR_NULL(dcp->rtk) || dcp->sleep_host_stop == external)
		return 0;
	/*
	 * An external DCP stopped for an earlier sleep stays down, with its domains forced off by
	 * the power word step: reading its registers again hung the second sleep of a boot (11 Nov).
	 */
	if (external && dcp->t6041_ext_seen)
		return 0;
	if (!apple_rtkit_is_running(dcp->rtk)) {
		ret = 0;
		if (external) {
			if (dcp->coproc_reg &&
			    (readl(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL) &
			     APPLE_DCP_COPROC_CPU_CONTROL_RUN)) {
				dcp_s2r_cpu_stop(dcp);
				ret = readl_poll_timeout(dcp->coproc_reg +
							 APPLE_DCP_COPROC_CPU_CONTROL,
							 ctrl,
							 !(ctrl & APPLE_DCP_COPROC_CPU_CONTROL_RUN),
							 100, 10000);
				if (ret) {
					dev_err(dev,
						"coprocessor RUN bit did not clear: control %#x\n",
						ctrl);
					return ret;
				}
			}
			dcp_s2r_find_darts(dcp);
			if (dcp->s2r_disp_dart)
				ret = apple_dart_display_streams(dcp->s2r_disp_dart,
								 DCP_S2R_DISP_STREAMS,
								 false, true);
			if (!ret && dcp->s2r_dcp_dart)
				ret = dcp_s2r_stop_streams(dcp);
			if (!ret)
				dcp->t6041_ext_seen = true;
		}
		dcp_s2r_put_darts(dcp);
		return ret;
	}
	dcp_drain_for_sleep(dcp);
	cancel_delayed_work_sync(&dcp->swap_watchdog_wq);
	iomfb_pause_presentation(dcp, true);
	iomfb_queue_settle(dcp, msecs_to_jiffies(500));
	dcp_s2r_find_darts(dcp);
	if (!external) {
		if (dcp->s2r_disp_dart)
			apple_dart_display_keep(dcp->s2r_disp_dart, DCP_S2R_DISP_STREAMS, true);
		if (dcp->s2r_dcp_dart)
			apple_dart_display_keep(dcp->s2r_dcp_dart, DCP_S2R_DCP_STREAMS, true);
		keep_set = true;
		/*
		 * As linux#1477 dcp_t6041_s2r_stop: the pipe off through the firmware, then wait for
		 * its calls to settle. No av_service_disconnect: the firmware answered it with an
		 * unplug (HPD removed), and after the warm restart it refused every mode set with
		 * "HPD is 0 link_status is 0" (10 Nov). No display sleep transition after the
		 * power-off either.
		 */
		/*
		 * The firmware's D572(0) after the power-off says it is done with the display, and
		 * dcp_s2r_dart_power() turns the display DART's streams off right there, as macOS
		 * does. Turned off while the pipe still scanned out, they crashed the firmware
		 * (axi_rd_err, 11 Nov). Without D572(0) abort sleep instead of tearing down domains
		 * while scanning out.
		 */
		/*
		 * A DPMS off before the sleep (the desktop blanking on a lid close) already ran
		 * set_power_state(0), and its scanout stop was confirmed: its D572(0) came then,
		 * while s2r_active was clear, and a second set_power_state(0) gets none. Turn the
		 * display DART's streams off as that D572(0) would have; the pipe no longer scans
		 * out.
		 */
		if (READ_ONCE(dcp->pipe_off)) {
			dev_info(dev, "display already off: no second power-off\n");
			if (dcp->s2r_disp_dart) {
				streams_off = true;
				ret = apple_dart_display_streams(dcp->s2r_disp_dart,
								 DCP_S2R_DISP_STREAMS,
								 false, false);
				if (ret)
					goto err_unwind;
			}
		} else {
			unsigned long d572 = msecs_to_jiffies(DCP_S2R_D572_TIMEOUT_MS);

			WRITE_ONCE(dcp->s2r_dart_err, 0);
			reinit_completion(&dcp->s2r_dart_done);
			WRITE_ONCE(dcp->s2r_active, true);
			_dcp_poweroff(dcp);
			powered_off = true;
			if (!wait_for_completion_timeout(&dcp->s2r_dart_done, d572)) {
				dcp_s2r_dart_end(dcp);
				dev_err(dev, "no D572 after the power-off\n");
				ret = -ETIMEDOUT;
				goto err_unwind;
			}
			dcp_s2r_dart_end(dcp);
			ret = READ_ONCE(dcp->s2r_dart_err);
			if (ret) {
				dev_err(dev, "display DART stream off failed on D572: %d\n", ret);
				goto err_unwind;
			}
		}
		if (read_poll_timeout(iomfb_channels_idle, idle, idle, 1000, 200000, false, dcp)) {
			dev_err(dev, "display calls still in flight after the power-off\n");
			ret = -ETIMEDOUT;
			goto err_unwind;
		}
	}
	ret = iomfb_s2r_500_v26_6_desktop(dcp);
	if (ret) {
		dev_err(dev, "no reply to A500: %d\n", ret);
		goto err_unwind;
	}
	if (read_poll_timeout(iomfb_channels_idle, idle, idle, 1000, 100000, false, dcp)) {
		dev_err(dev, "display calls still in flight after A500\n");
		ret = -ETIMEDOUT;
		goto err_unwind;
	}
	idle_attempted = true;
	ret = apple_rtkit_idle(dcp->rtk);
	if (ret) {
		poller = kthread_run(dcp_stop_poller, dcp->rtk, "dcpstop");
		ret = apple_rtkit_idle(dcp->rtk);
		if (!IS_ERR(poller))
			kthread_stop(poller);
	}
	if (ret) {
		dev_err(dev, "the firmware didn't go idle for the sleep: %d\n", ret);
		goto err_unwind;
	}
	apple_rtkit_poll(dcp->rtk);
	/*
	 * T6041 desktop firmware reaches status 0x6d (IDLE set, STOPPED clear) on
	 * apple_rtkit_idle(). Both AP and IOP have already acknowledged IDLE here,
	 * so proceed even if IDLE is late, matching apple_rtkit_sleep_idle().
	 */
	ret = readl_poll_timeout(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_STATUS, status,
				 status & APPLE_DCP_COPROC_CPU_STATUS_IDLE, 100, 50000);
	if (ret)
		dev_warn(dev, "coprocessor did not set IDLE after RTKit idle: status %#x\n",
			 status);
	/*
	 * QUIESCED and SLEEP after idle: T23 reached STOPPED (0x6e) only this way. Not for the
	 * internal DCP: linux#1477 stops it at the idle (A500, idle, mailbox off, run bit, bit 5)
	 * and its warm restart then works; after a shutdown ours crashed in the restart (10 Nov,
	 * data abort at 0xffffffff00000040 right after the first shmem_setup).
	 */
	if (external) {
		ret = apple_rtkit_shutdown(dcp->rtk);
		if (ret)
			dev_warn(dev, "external coprocessor shutdown failed: %d\n", ret);
		if (readl_poll_timeout(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_STATUS, status,
				       (status & (APPLE_DCP_COPROC_CPU_STATUS_IDLE |
						  APPLE_DCP_COPROC_CPU_STATUS_STOPPED)) ==
				       (APPLE_DCP_COPROC_CPU_STATUS_IDLE |
					APPLE_DCP_COPROC_CPU_STATUS_STOPPED), 100, 50000))
			dev_warn(dev, "external coprocessor did not reach stopped: status %#x\n",
				 status);
	}
	WRITE_ONCE(dcp->crashed, true);
	WRITE_ONCE(dcp->ext_dead, true);
	WRITE_ONCE(dcp->s2r_fw_down, true);
	apple_rtkit_mailbox_off(dcp->rtk);
	dcp_s2r_cpu_stop(dcp);
	ret = readl_poll_timeout(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL, ctrl,
				 !(ctrl & APPLE_DCP_COPROC_CPU_CONTROL_RUN), 100, 10000);
	if (ret) {
		dev_err(dev, "coprocessor RUN bit did not clear: control %#x\n", ctrl);
		dcp_s2r_put_darts(dcp);
		return ret;
	}
	/*
	 * External display DARTs go dark for good while their block is still on:
	 * the power word step forces the external display domains off and nothing raises
	 * them, but the framebuffers are mapped through all display DARTs, so every
	 * later unmap would flush a DART behind a dead block (11 Nov).
	 * Marked dark, the flush only publishes to memory.
	 */
	ret = 0;
	if (external && dcp->s2r_disp_dart)
		ret = apple_dart_display_streams(dcp->s2r_disp_dart, DCP_S2R_DISP_STREAMS,
						 false, true);
	if (!ret)
		ret = dcp_s2r_stop_streams(dcp);
	dcp_s2r_put_darts(dcp);
	if (ret) {
		dev_err(dev, "failed to stop DCP DART streams: %d\n", ret);
		return ret;
	}
	if (external)
		dcp->t6041_ext_seen = true;

	return 0;

err_unwind:
	{
		int dart_ret = 0;

		if (!external) {
			if (keep_set) {
				if (dcp->s2r_disp_dart)
					apple_dart_display_keep(dcp->s2r_disp_dart,
								DCP_S2R_DISP_STREAMS, false);
				if (dcp->s2r_dcp_dart)
					apple_dart_display_keep(dcp->s2r_dcp_dart,
								DCP_S2R_DCP_STREAMS, false);
			}
			if ((powered_off || streams_off) && dcp->s2r_disp_dart)
				dart_ret = apple_dart_display_streams(dcp->s2r_disp_dart,
								      DCP_S2R_DISP_STREAMS,
								      true, false);
		}
		dcp_s2r_put_darts(dcp);
		if (dart_ret) {
			dev_err(dev, "display DART restore after failed stop failed: %d\n",
				dart_ret);
			WRITE_ONCE(dcp->crashed, true);
			return ret;
		}
	}
	iomfb_pause_presentation(dcp, false);
	if (idle_attempted) {
		int ap_ret = apple_rtkit_ap_power(dcp->rtk, true);

		if (ap_ret)
			dev_warn(dev, "AP on after failed stop: %d\n", ap_ret);
	}
	if (!external && powered_off) {
		if (dcp_t6041_recommit(dcp))
			dev_err(dev, "display recovery after failed stop failed\n");
		else
			dcp_backlight_s2r_restore(dcp);
	}
	return ret;
}

/*
 * The power words of each display CPU down, after its firmware stopped. The fabric rejects
 * writes to a DCP's CPU word until bit 4 of its GAPF slice is clear: ADT
 * clock-protection-slice-index, 0x100 + 0x40 * index. Then macOS's order on the Neo.
 */
static int dcp_t6041_word_try(struct device *dev, struct dcp_t6041_power *pwr,
			      struct dcp_t6041_chain *chain)
{
	void __iomem *gapf = chain->gapf;
	void __iomem *rsys = chain->domains[0];
	void __iomem *rfe = chain->domains[1];
	void __iomem *rcpu = chain->domains[2];
	void __iomem *ra = chain->pg_a;
	void __iomem *rb = chain->pg_b;
	void __iomem *rfab = NULL;
	unsigned int i;
	u32 val, fab = 0, cur;
	int ret = 0;

	val = readl(gapf);
	writel(val & ~BIT(4), gapf);
	if (readl_poll_timeout(gapf, cur, !(cur & BIT(4)), 10, 5000)) {
		dev_err(dev, "dcp %s: GAPF write protection stayed set: %#x\n",
			chain->name, cur);
		return -ETIMEDOUT;
	}
	val = readl(rcpu);
	writel(val & ~(BIT(28) | GENMASK(9, 8)), rcpu);
	if (readl_poll_timeout(rcpu, cur, !(cur & BIT(28)), 10, 5000)) {
		dev_err(dev, "dcp %s: CPU auto-enable did not clear: %#x\n",
			chain->name, cur);
		return -ETIMEDOUT;
	}
	val = cur;
	/*
	 * Everything macOS's sleep check wants off under this CPU, last first: DSC, PPP, GPL,
	 * GP1, GP0, DPEXT, DBE. iBoot leaves them on over a DCP Linux never started.
	 */
	if (chain->is_main && chain->child_saved) {
		for (i = 3; i < chain->num_domains; i++)
			chain->child_saved[i - 3] = readl(chain->domains[i]);
		pwr->child_valid = true;
	}
	for (i = chain->num_domains; i-- > 3; ) {
		void __iomem *sub = chain->domains[i];

		val = readl(sub);
		if (val & BIT(28)) {
			val &= ~(BIT(28) | GENMASK(9, 8));
			writel(val, sub);
		}
		writel((val & ~GENMASK(3, 0)) | GENMASK(9, 8), sub);
		if (readl_poll_timeout(sub, cur, !FIELD_GET(GENMASK(7, 4), cur),
				       50, 20000)) {
			dev_err(dev, "dcp %s: child %u did not power off: %#x\n",
				chain->name, i - 2, cur);
			return -ETIMEDOUT;
		}
	}
	val = readl(rcpu);
	/*
	 * Two things the restart sets that boot did not have, undone before the lowering: bit 0 of
	 * both words of bridge 4 (boot 0x10000 / 0x101330, after a restart 0x10001 / 0x101331) and the
	 * display voter count at pmc-dcp (boot 0, after a restart 1). With them left, the
	 * second lowering of a boot ends with FE 0x200 and SYS 0x800 (bit 11) instead of 0x300 / 0x300.
	 */
	if (chain->is_main) {
		writel(readl(pwr->axi2af + 0x4) & ~1U, pwr->axi2af + 0x4);
		writel(readl(pwr->axi2af + 0x8) & ~1U, pwr->axi2af + 0x8);
		writel(0, pwr->pmc_dcp);
	}
	if (chain->fabric) {
		/*
		 * The internal display's SYS hangs off fab6_soc, which gates itself as soon as
		 * nothing under it is on. Lowered while the fabric is already going (second stop
		 * of a boot, the external pipes long off), SYS latches PARENT_OFF (reads 0x800,
		 * FE 0x200), the sleep engine waits on that bit and the chip resets. So: the
		 * fabric on by hand until SYS is down.
		 */
		rfab = chain->fabric;
		fab = readl(rfab);
		writel((fab & ~(BIT(28) | GENMASK(9, 8) | GENMASK(3, 0))) | 0xf, rfab);
		if (readl_poll_timeout(rfab, cur, FIELD_GET(GENMASK(7, 4), cur) == 0xf,
				       50, 20000)) {
			dev_err(dev, "dcp %s: fabric domain not on: %#x\n", chain->name, cur);
			ret = -ETIMEDOUT;
			goto restore_fab;
		}
	}
	writel(3, ra);
	writel(0, rb);
	writel((val & ~GENMASK(3, 0)) | GENMASK(9, 8), rcpu);
	val = readl(rfe);
	if (val & BIT(28))
		writel(val & ~(BIT(28) | GENMASK(9, 8)), rfe);
	writel((readl(rfe) & ~GENMASK(3, 0)) | GENMASK(9, 8), rfe);
	val = readl(rsys);
	if (val & BIT(28))
		writel(val & ~(BIT(28) | GENMASK(9, 8)), rsys);
	writel((readl(rsys) & ~GENMASK(3, 0)) | GENMASK(9, 8), rsys);
	/*
	 * Verify CPU, FE and SYS all reach off; macOS polls up to 50 ms here. The internal
	 * chain must also not have latched PARENT_OFF (bit 11), see above.
	 */
	if (readl_poll_timeout(rcpu, cur,
			       !FIELD_GET(GENMASK(7, 4), cur) &&
			       (!chain->is_main || !(cur & BIT(11))),
			       50, 100000)) {
		dev_err(dev, "dcp %s: cpu still %#x\n", chain->name, cur);
		ret = -ETIMEDOUT;
		goto restore_fab;
	}
	if (readl_poll_timeout(rfe, cur,
			       !FIELD_GET(GENMASK(7, 4), cur) &&
			       (!chain->is_main || !(cur & BIT(11))),
			       50, 100000)) {
		dev_err(dev, "dcp %s: fe still %#x\n", chain->name, cur);
		ret = -ETIMEDOUT;
		goto restore_fab;
	}
	if (readl_poll_timeout(rsys, cur,
			       !FIELD_GET(GENMASK(7, 4), cur) &&
			       (!chain->is_main || !(cur & BIT(11))),
			       50, 100000)) {
		dev_err(dev, "dcp %s: sys still %#x\n", chain->name, cur);
		ret = -ETIMEDOUT;
		goto restore_fab;
	}
restore_fab:
	if (rfab) {
		/* Back to automatic, as it was; the flag bits are write-one-to-clear, left alone. */
		writel((readl(rfab) & ~(GENMASK(9, 8) | BIT(28))) | (fab & BIT(28)), rfab);
		if (readl_poll_timeout(rfab, cur, (cur & BIT(28)) == (fab & BIT(28)), 10, 5000)) {
			dev_err(dev, "dcp %s: fabric auto-enable did not restore: %#x\n",
				chain->name, cur);
			if (!ret)
				ret = -ETIMEDOUT;
		}
	}

	return ret;
}

/*
 * After a real wake: the internal DCP back, as linux#1477 does it for the M4 Pro
 * (t6040_disp_back, dcp_t6041_s2r_domains_on, dcp_t6041_s2r_resume, the warm restart and the
 * mode set of dcp_hib_recommit): DISP_SYS on, the retention pair (A := 0, B := 1), DISP_FE on,
 * the GAPF protection off, DISP_CPU on, its child domains as the stop found them, the PMC voter,
 * both DARTs' streams, the idled firmware restarted, the pipe powered and the mode set again.
 */
static int dcp_t6041_recommit(struct apple_dcp *dcp)
{
	struct apple_crtc *acrtc = READ_ONCE(dcp->crtc);
	struct drm_modeset_acquire_ctx ctx;
	struct drm_atomic_commit *state;
	struct drm_crtc_state *cs;
	struct drm_crtc *crtc;
	ktime_t start = ktime_get();
	bool idle;
	int ret;

	reinit_completion(&dcp->s2r_hpd_done);
	iomfb_poweron_v26_6_desktop(dcp);
	if (dcp->desktop && dcp->desktop->poweron_result) {
		dev_err(dcp->dev, "display power-on after the sleep failed (%u)\n",
			dcp->desktop->poweron_result);
		return dcp->desktop->poweron_result == 1 ? -ETIMEDOUT : -EIO;
	}
	if (!wait_for_completion_timeout(&dcp->s2r_hpd_done, msecs_to_jiffies(1000))) {
		dev_err(dcp->dev, "no D575 hotplug %lld ms after power-on\n",
			ktime_ms_delta(ktime_get(), start));
		return -ETIMEDOUT;
	}
	dev_dbg(dcp->dev, "D575 hotplug ready %lld ms after power-on\n",
		ktime_ms_delta(ktime_get(), start));
	if (read_poll_timeout(iomfb_channels_idle, idle, idle, 1000, 200000, false, dcp)) {
		dev_err(dcp->dev, "display calls still in flight after D575\n");
		return -ETIMEDOUT;
	}
	if (!acrtc)
		return 0;
	crtc = &acrtc->base;
	DRM_MODESET_LOCK_ALL_BEGIN(crtc->dev, ctx, 0, ret);
	if (!crtc->state->active) {
		ret = 0;
		goto unlock;
	}
	state = drm_atomic_commit_alloc(crtc->dev);
	if (!state) {
		ret = -ENOMEM;
		goto unlock;
	}
	state->acquire_ctx = &ctx;
	cs = drm_atomic_get_crtc_state(state, crtc);
	if (IS_ERR(cs)) {
		ret = PTR_ERR(cs);
		goto put;
	}
	cs->mode_changed = true;
	ret = drm_atomic_add_affected_connectors(state, crtc);
	if (!ret)
		ret = drm_atomic_add_affected_planes(state, crtc);
	if (!ret)
		ret = drm_atomic_commit(state);
put:
	drm_atomic_commit_put(state);
unlock:
	DRM_MODESET_LOCK_ALL_END(crtc->dev, ctx, ret);
	return ret;
}

/*
 * The internal display's SYS, FE and CPU power words as they were before the first stop (from
 * boot: SYS and FE with no flags, the CPU word 0x1000030f, automatic). The restart leaves the CPU
 * word manual (0x0f0003ff) and SYS/FE with both flags, and the first display power-off after such
 * a wake hung the machine (11 Nov, run 6). Captured once and put back once the display runs again.
 */
static int dcp_t6041_boot_ps_io(struct apple_dcp *dcp, bool restore)
{
	static const char *const names[3] = { "sys", "fe", "cpu" };
	struct dcp_t6041_power *pwr = &dcp->t6041_power;
	const struct dcp_t6041_chain *main = pwr->main_chain;
	bool idle;
	u32 cur;
	int i;

	if (!main || main->num_domains < 3)
		return -EINVAL;

	if (!restore) {
		if (pwr->boot_ps_valid)
			return 0;
		for (i = 0; i < 3; i++)
			pwr->boot_ps[i] = readl(main->domains[i]);
		pwr->boot_ps_valid = true;
		return 0;
	}

	if (!pwr->boot_ps_valid)
		return 0;

	if (read_poll_timeout(iomfb_channels_idle, idle, idle, 1000, 200000, false, dcp)) {
		dev_err(dcp->dev, "display calls still in flight before restoring boot power words\n");
		return -ETIMEDOUT;
	}
	for (i = 0; i < 3; i++) {
		if (!pwr->boot_ps[i])
			continue;
		if (readl_poll_timeout(main->domains[i], cur,
				       FIELD_GET(GENMASK(7, 4), cur) == 0xf && !(cur & BIT(11)),
				       50, 10000)) {
			dev_err(dcp->dev, "display %s power word not on before restore: %#x\n",
				names[i], cur);
			return -ETIMEDOUT;
		}
	}
	for (i = 0; i < 3; i++) {
		u32 want = pwr->boot_ps[i] & ~0xf0U;

		if (!pwr->boot_ps[i])
			continue;
		writel(want, main->domains[i]);
		if (want & BIT(28)) {
			/*
			 * AUTO_ENABLE lets hardware drop PS_ACTUAL to 0 while the DCP CPU sits
			 * idle in WFI, so poll target + AUTO_ENABLE + !PARENT_OFF instead.
			 */
			if (readl_poll_timeout(main->domains[i], cur,
					       (cur & (BIT(28) | GENMASK(3, 0))) ==
					       (want & (BIT(28) | GENMASK(3, 0))) &&
					       !(cur & BIT(11)), 50, 10000)) {
				dev_err(dcp->dev,
					"display %s power word did not restore auto-enable: %#x\n",
					names[i], cur);
				return -ETIMEDOUT;
			}
		} else {
			if (readl_poll_timeout(main->domains[i], cur,
					       FIELD_GET(GENMASK(7, 4), cur) == 0xf &&
					       !(cur & BIT(11)), 50, 10000)) {
				dev_err(dcp->dev,
					"display %s power word did not stay on after restore: %#x\n",
					names[i], cur);
				return -ETIMEDOUT;
			}
		}
	}

	return 0;
}

static int dcp_t6041_start_one(struct device *dev, void *data)
{
	struct apple_dcp *dcp = dev_get_drvdata(dev);
	struct dcp_t6041_power *pwr;
	const struct dcp_t6041_chain *main;
	void __iomem *rsys, *rfe, *rcpu, *gapf, *pmc;
	unsigned int i;
	u32 v, cur, to = 0;
	int ret, ps_ret;

	if (!dcp || IS_ERR_OR_NULL(dcp->rtk) || !dcp->sleep_host_stop)
		return 0;
	pwr = &dcp->t6041_power;
	main = pwr->main_chain;
	if (!main || main->num_domains < 3)
		return -EINVAL;
	rsys = main->domains[0];
	rfe = main->domains[1];
	rcpu = main->domains[2];
	gapf = main->gapf;
	pmc = pwr->pmc_dcp;

	v = readl(rsys) & ~(GENMASK(9, 8) | GENMASK(3, 0) | BIT(28));
	/*
	 * As macOS's wake writes them: target on with both flag bits clear (0xf). Raised with the
	 * flags kept (0x30f) the word reads 0x3ff, a later write can't clear them, and the next
	 * lowering then latches bit 11 on SYS (0x800) and leaves FE at 0x200: the sleep engine waits
	 * on that bit and the chip resets (second sleep of a boot, 11 Nov).
	 */
	writel((v & ~0x30fU) | 0xf, rsys);
	if (readl_poll_timeout(rsys, cur,
			       FIELD_GET(GENMASK(7, 4), cur) == 0xf && !(cur & BIT(11)),
			       50, 10000))
		to |= BIT(0);
	writel(0, main->pg_a);
	writel(1, main->pg_b);
	/*
	 * Bridge 4 stays as boot has it (bit 0 of both words clear, 0x10000 / 0x101330), unlike
	 * macOS's wake: with it set, the driver's own display power-off after a wake froze the whole
	 * machine right after "dcp_poweroff() done" (login after a wake, sddm restart; 11 Nov).
	 */
	v = readl(rfe) & ~(GENMASK(9, 8) | GENMASK(3, 0) | BIT(28));
	writel((v & ~0x30fU) | 0xf, rfe);
	if (readl_poll_timeout(rfe, cur,
			       FIELD_GET(GENMASK(7, 4), cur) == 0xf && !(cur & BIT(11)),
			       50, 10000))
		to |= BIT(1);
	writel(readl(gapf) & ~BIT(4), gapf);
	if (readl_poll_timeout(gapf, cur, !(cur & BIT(4)), 10, 5000))
		to |= BIT(3);
	v = readl(rcpu);
	writel((v & ~(0x30fU | BIT(28))) | 0xf, rcpu);
	mb();
	if (readl_poll_timeout(rcpu, cur,
			       FIELD_GET(GENMASK(7, 4), cur) == 0xf && !(cur & BIT(11)),
			       50, 10000))
		to |= BIT(2);
	for (i = 3; i < main->num_domains && pwr->child_valid && main->child_saved; i++) {
		void __iomem *cw = main->domains[i];
		u32 want = main->child_saved[i - 3];

		if (!(want & 0xf) || (readl(cw) & 0xf0))
			continue;
		writel(want, cw);
		if (readl_poll_timeout(cw, cur, cur & 0xf0, 50, 2000))
			to |= (i - 3 < 24) ? BIT(8 + (i - 3)) : BIT(31);
	}
	dcp_pmc_set(dcp, pmc, true);
	if (to & 0xf) {
		dev_err(dev, "display domains not on after the sleep: %#x\n", to);
		return -ETIMEDOUT;
	}
	if (to)
		dev_warn(dev, "display child domains not on after the sleep: %#x\n", to);

	dcp_s2r_find_darts(dcp);
	ret = 0;
	if (dcp->s2r_disp_dart) {
		apple_dart_display_keep(dcp->s2r_disp_dart, DCP_S2R_DISP_STREAMS, false);
		ret = apple_dart_display_streams(dcp->s2r_disp_dart, DCP_S2R_DISP_STREAMS,
						 true, false);
	}
	if (!ret && dcp->s2r_dcp_dart) {
		apple_dart_display_keep(dcp->s2r_dcp_dart, DCP_S2R_DCP_STREAMS, false);
		ret = apple_dart_display_streams(dcp->s2r_dcp_dart, DCP_S2R_DCP_STREAMS,
						 true, false);
	}
	dcp_s2r_put_darts(dcp);
	if (ret) {
		dev_err(dev, "display DART stream restore after the sleep failed: %d\n", ret);
		WRITE_ONCE(dcp->crashed, true);
		return ret;
	}

	WRITE_ONCE(dcp->crashed, false);
	WRITE_ONCE(dcp->ext_dead, false);
	ret = apple_rtkit_power_cycled_return(dcp->rtk,
					      dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL);
	if (ret) {
		dev_err(dev, "the firmware's warm restart after the sleep failed: %d\n", ret);
		WRITE_ONCE(dcp->crashed, true);
		return ret;
	}
	WRITE_ONCE(dcp->s2r_fw_down, false);
	/*
	 * Before the mode set, not after it: the commit's swap is what hands the firmware the
	 * console's framebuffer, and fbcon draws into that memory without committing again. With
	 * presentation still paused the swap was dropped and the panel stayed black with everything
	 * else up (10 Nov).
	 */
	iomfb_pause_presentation(dcp, false);
	ret = dcp_t6041_recommit(dcp);
	if (ret)
		dev_err(dev, "mode set after the sleep failed: %d\n", ret);
	/*
	 * Always restore backlight and boot power words once domains and RTKit warm restart
	 * succeeded, even if recommit timed out (e.g., wake with lid closed): leaving disp_cpu
	 * manual hangs the next display power-off.
	 */
	dcp_backlight_s2r_restore(dcp);
	ps_ret = dcp_t6041_boot_ps_io(dcp, true);
	return ret ?: ps_ret;
}

static bool dcp_t6041_down, dcp_t6041_words;

/* @np's first DART, dark or lit if its driver is bound. */
static int dcp_t6041_dart_dark(struct device_node *np, bool dark)
{
	struct device_node *dart = np ? of_parse_phandle(np, "iommus", 0) : NULL;
	struct platform_device *pdev = dart ? of_find_device_by_node(dart) : NULL;
	int ret = 0;

	of_node_put(dart);
	if (!pdev)
		return 0;
	if (device_is_bound(&pdev->dev))
		ret = apple_dart_power_dark(&pdev->dev, dark);
	put_device(&pdev->dev);
	return ret;
}

/*
 * Every external chain's DARTs, dark before their domains go off. The display subsystem maps
 * every framebuffer through the display DARTs, and an unmap after the wake (an sddm restart, a
 * logout) flushed one behind a dead block and stopped the machine (12 Nov). By node, so a chain
 * whose DCP never bound, which the display subsystem skips as unusable, is covered too, and so
 * is every chain a board enables, not only the first two.
 */
static int dcp_t6041_ext_darts_dark(void)
{
	struct device_node *np, *piodma, *fail_np = NULL;
	bool fail_on_dcp = false;
	int ret = 0;

	for_each_compatible_node(np, NULL, "apple,t6041-dcpext") {
		if (!of_device_is_available(np))
			continue;
		piodma = of_get_child_by_name(np, "piodma");
		ret = dcp_t6041_dart_dark(piodma, true);
		of_node_put(piodma);
		if (ret) {
			fail_np = np;
			break;
		}
		ret = dcp_t6041_dart_dark(np, true);
		if (ret) {
			fail_np = np;
			fail_on_dcp = true;
			break;
		}
	}
	if (!ret)
		return 0;
	for_each_compatible_node(np, NULL, "apple,t6041-dcpext") {
		if (!of_device_is_available(np))
			continue;
		if (np == fail_np) {
			if (fail_on_dcp) {
				piodma = of_get_child_by_name(np, "piodma");
				dcp_t6041_dart_dark(piodma, false);
				of_node_put(piodma);
			}
			of_node_put(np);
			break;
		}
		dcp_t6041_dart_dark(np, false);
		piodma = of_get_child_by_name(np, "piodma");
		dcp_t6041_dart_dark(piodma, false);
		of_node_put(piodma);
	}
	of_node_put(fail_np);
	return ret;
}

enum dcp_t6041_step { DCP_S2R_FW_STOP, DCP_S2R_WORDS_DOWN, DCP_S2R_START };

/* Each step once per sleep. */
static int dcp_t6041_s2r_step(enum dcp_t6041_step step)
{
	struct apple_dcp *host = READ_ONCE(dcp_t6041_host);
	bool external = true;
	unsigned int i;
	int ret;

	if (!host)
		return -ENODEV;

	if (step == DCP_S2R_START) {
		if (!dcp_t6041_down)
			return 0;
		dcp_t6041_down = false;
		dcp_t6041_words = false;
		return driver_for_each_device(&apple_platform_driver.driver, NULL, NULL,
					      dcp_t6041_start_one);
	}
	if (step == DCP_S2R_WORDS_DOWN) {
		if (dcp_t6041_words || !dcp_t6041_down)
			return 0;
		ret = dcp_t6041_ext_darts_dark();
		if (ret)
			return ret;
		dcp_t6041_words = true;
		for (i = 0; i < host->t6041_power.num_chains; i++) {
			ret = dcp_t6041_word_try(host->dev, &host->t6041_power,
						 &host->t6041_power.chains[i]);
			if (ret)
				return ret;
		}
		return 0;
	}
	if (dcp_t6041_down)
		return 0;
	dcp_t6041_boot_ps_io(host, false);
	ret = driver_for_each_device(&apple_platform_driver.driver, NULL, &external,
				     dcp_t6041_stop_one);
	if (ret)
		return ret;
	external = false;
	ret = driver_for_each_device(&apple_platform_driver.driver, NULL, &external,
				     dcp_t6041_stop_one);
	if (ret) {
		if (READ_ONCE(host->s2r_fw_down))
			dcp_t6041_down = true;
		return ret;
	}
	dcp_t6041_down = true;
	return 0;
}

/* T6041: the display down for a real sleep and back after it. */
int dcp_t6041_s2r_all(bool start)
{
	int ret;

	if (!READ_ONCE(dcp_sleep_host_stop)) {
		if (!start && READ_ONCE(dcp_sleep_host_stop_missing)) {
			pr_err("apple-dcp: host-driven sleep required but apple,display-power unavailable\n");
			return -ENODEV;
		}
		return 0;
	}
	if (start)
		return dcp_t6041_s2r_step(DCP_S2R_START);
	if (dcp_t6041_down)
		return 0;
	ret = dcp_t6041_s2r_step(DCP_S2R_FW_STOP);
	if (ret) {
		if (dcp_t6041_down && dcp_t6041_s2r_step(DCP_S2R_START))
			pr_err("apple-dcp: T6041 S2R display unwind failed\n");
		return ret;
	}
	ret = dcp_t6041_s2r_step(DCP_S2R_WORDS_DOWN);
	if (ret) {
		if (dcp_t6041_s2r_step(DCP_S2R_START))
			pr_err("apple-dcp: T6041 S2R display unwind failed\n");
		return ret;
	}
	return 0;
}

int __init dcp_register(void)
{
	return platform_driver_register(&apple_platform_driver);
}

void dcp_unregister(void)
{
	platform_driver_unregister(&apple_platform_driver);
	t8152_typec_unregister();
}

#if IS_ENABLED(CONFIG_DRM_APPLE_DISPLAY_KUNIT_TEST)
#include "dcp_external_audio_test.c"
#include "dcp_handoff_test.c"
#include "dcp-firmware-test.c"
#endif
