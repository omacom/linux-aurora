// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Copyright 2021 Alyssa Rosenzweig */

#include <kunit/static_stub.h>
#include <kunit/visibility.h>
#include <linux/suspend.h>
#include <linux/align.h>
#include <linux/bitmap.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/component.h>
#include <linux/delay.h>
#include <linux/ktime.h>
#include <linux/device/driver.h>
#include <linux/dma-mapping.h>
#include <linux/dma-fence.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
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
#include <linux/soc/apple/chosen.h>
#include <linux/soc/apple/dcp-v27-sleep.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/random.h>
#include <linux/rwsem.h>
#include <linux/slab.h>
#include <linux/soc/apple/rtkit.h>
#include <linux/soc/apple/pmc.h>
#include <linux/soc/apple/pmp-report.h>
#include <linux/soc/apple/sleep.h>
#include <linux/soc/apple/t8132.h>
#include <linux/string.h>
#include <linux/suspend.h>
#include <linux/usb/typec_altmode.h>
#include <linux/usb/typec_dp.h>
#include <linux/usb/typec_mux.h>
#include <linux/vmalloc.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include <drm/drm_atomic.h>
#include <drm/drm_color_mgmt.h>
#include <drm/drm_atomic.h>
#include <drm/drm_edid.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_file.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_drv.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_modeset_lock.h>
#include <drm/drm_module.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>

#include "afk.h"
#include "audio.h"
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
#include "dcp-hdcp-drv.h"
#include "dcp-hdmi.h"
#include "dcp-syslog.h"
#include "dcp-refresh.h"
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

static int dcp_v27_early_services_start(struct apple_dcp *dcp);
static int dcp_v27_early_pmp_wait(struct apple_dcp *dcp);
/* T6030 dcpext on the 27.2 image (dcp-t6030-ext272.inc) */
static int dcp_ext272_init_native(struct apple_dcp *dcp);
static void dcp_ext272_mark_running(struct apple_dcp *dcp);
static void dcp_ext272_unbind_native(struct apple_dcp *dcp);
static int dcp_ext272_probe(struct apple_dcp *dcp);
static int dcp_ext272_suspend(struct apple_dcp *dcp);
static int dcp_ext272_resume(struct apple_dcp *dcp);
static void dcp_ext272_dark_finish(struct apple_dcp *dcp);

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
static DEFINE_SPINLOCK(dcp_retained_sessions_lock);

static bool dcp_session_retained(struct device *dev)
{
	struct dcp_session_ref *session;
	unsigned long flags;
	bool retained = false;

	spin_lock_irqsave(&dcp_retained_sessions_lock, flags);
	list_for_each_entry(session, &dcp_retained_sessions, link) {
		if (dev_fwnode(session->dev) == dev_fwnode(dev)) {
			retained = true;
			break;
		}
	}
	spin_unlock_irqrestore(&dcp_retained_sessions_lock, flags);
	return retained;
}

/*
 * Keep a live session's DMA device, domain use and this driver until reboot,
 * and refuse a new probe of its device after an unbind.
 */
struct dcp_session_ref *dcp_retain_live_session_prepare(struct apple_dcp *dcp)
{
	struct dcp_session_ref *session;

	if (READ_ONCE(dcp->retain_dma))
		return NULL;
	session = kzalloc_obj(*session);
	if (!session)
		return ERR_PTR(-ENOMEM);

	/* Keep the DMA device, domain usage and driver code valid until reset. */
	if (!try_module_get(THIS_MODULE)) {
		kfree(session);
		return ERR_PTR(-ENODEV);
	}
	session->dev = get_device(dcp->dev);
	session->group = iommu_group_get(dcp->dev);
	return session;
}

void dcp_retain_live_session_abort(struct dcp_session_ref *session)
{
	if (!session)
		return;
	if (session->group)
		iommu_group_put(session->group);
	put_device(session->dev);
	module_put(THIS_MODULE);
	kfree(session);
}

bool dcp_retain_live_session_commit(struct apple_dcp *dcp,
				    struct dcp_session_ref *session)
{
	unsigned long flags;
	bool committed = false;

	if (!session)
		return false;
	spin_lock_irqsave(&dcp_retained_sessions_lock, flags);
	if (!READ_ONCE(dcp->retain_dma)) {
		WRITE_ONCE(dcp->retain_dma, true);
		list_add_tail(&session->link, &dcp_retained_sessions);
		committed = true;
	}
	spin_unlock_irqrestore(&dcp_retained_sessions_lock, flags);
	if (committed)
		dev_dbg(dcp->dev, "live DCP DMA resources retained until reboot\n");
	return committed;
}

#if IS_ENABLED(CONFIG_DRM_APPLE_KUNIT_TEST)
bool dcp_test_session_retained(struct device *dev)
{
	struct dcp_session_ref *session;
	unsigned long flags;
	bool retained = false;

	spin_lock_irqsave(&dcp_retained_sessions_lock, flags);
	list_for_each_entry(session, &dcp_retained_sessions, link) {
		if (session->dev == dev) {
			retained = true;
			break;
		}
	}
	spin_unlock_irqrestore(&dcp_retained_sessions_lock, flags);
	return retained;
}

void dcp_test_release_retained_session(struct device *dev)
{
	struct dcp_session_ref *session, *next;
	LIST_HEAD(released);
	unsigned long flags;

	spin_lock_irqsave(&dcp_retained_sessions_lock, flags);
	list_for_each_entry_safe(session, next, &dcp_retained_sessions, link) {
		if (session->dev == dev)
			list_move_tail(&session->link, &released);
	}
	spin_unlock_irqrestore(&dcp_retained_sessions_lock, flags);

	list_for_each_entry_safe(session, next, &released, link) {
		list_del(&session->link);
		dcp_retain_live_session_abort(session);
	}
}
#endif

int dcp_retain_live_session(struct apple_dcp *dcp)
{
	struct dcp_session_ref *session;

	session = dcp_retain_live_session_prepare(dcp);
	if (IS_ERR(session))
		return PTR_ERR(session);
	if (session && !dcp_retain_live_session_commit(dcp, session))
		dcp_retain_live_session_abort(session);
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
 * tree stop the firmware by default; a SoC whose static layout is tied to a per-board
 * sleep gate (hw.s2r_sleep_tested_compat) enables it only when the board's DT marks that
 * sleep controller with apple,sleep-tested.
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
static int dcp_s2r_layout_from_dt(struct apple_dcp *dcp, bool ps_only)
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
	/* ps_only describes the T6020 display-power block's register layout. */
	if ((ps_only && !of_device_is_compatible(power, "apple,t6020-display-power")) ||
	    of_address_to_resource(power, of_property_match_string(power, "reg-names", "ps"),
				   &ps_res))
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
	*l = (struct dcp_s2r_layout){
		.disp_cpu = off[0],
		.disp_fe = off[1],
		.disp_sys = off[2],
	};
	/* The 13.5 restart only cycles the three power domains. */
	if (ps_only) {
		err = 0;
		goto out;
	}
	if (of_address_to_resource(power, of_property_match_string(power, "reg-names", "pwrgate"),
				   &gate_res))
		goto out;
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
	l->ret_ff = pmgr_res.start + ret[0] - gate_res.start;
	l->ret_ff_mask = ret[1];
	l->ret_ff_off = ret[2];
	l->ret_mem = pmgr_res.start + ret[3] - gate_res.start;
	l->ret_mem_mask = ret[4];
	l->ret_mem_off = ret[5];
	l->pmc_dcp = of_property_match_string(power, "reg-names", "pmc-dcp") >= 0;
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

static void dcp_s2r_t6020_ext_init(struct apple_dcp *dcp);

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
		int ret = dcp_s2r_layout_from_dt(dcp, false) ?: dcp_s2r_layout_streams(dcp);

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
	/*
	 * Without a layout from the device tree, an external DCP keeps the fixed DISPEXT0
	 * sequence it had before (T8140); a firmware-27 one is then not dcp_s2r_ext_capable()
	 * and refuses a deep sleep instead.
	 */
	if (dcp->hw.s2r_ext && !dcp->hw.s2r_layout) {
		int ret = dcp_s2r_layout_from_dt(dcp, false) ?: dcp_s2r_layout_streams(dcp);

		if (ret) {
			dev_dbg(dcp->dev, "no display power layout (%d)\n", ret);
			dcp->s2r_dt_layout_ok = false;
		}
	}
	if (dcp->hw.s2r && dcp->hw.s2r_sleep_tested_compat)
		dev_info(dcp->dev, "firmware stop enabled (apple,sleep-tested)\n");
}

static bool dcp_hibernating(void);

static bool dcp_shutdown_domains_off(struct apple_dcp *dcp)
{
	return system_state > SYSTEM_RUNNING &&
	       (dcp->dpms_powered_off || dcp->ext_idle_domains_off) &&
	       READ_ONCE(dcp->s2r_fw_down);
}

static bool dcp_unbind_wakes_ext_idle(struct apple_dcp *dcp)
{
	return system_state == SYSTEM_RUNNING ||
	       (dcp->t6041_ext_idle && !dcp_hibernating());
}

static void dcp_release_rtkit(void *data)
{
	struct apple_dcp *dcp = data;

	dcp_ext272_unbind_native(dcp);
	if (dcp->retain_dma || dcp_shutdown_domains_off(dcp)) {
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

/*
 * Firmware-27 admission for an H17P external display processor
 * (apple,t8140-dcpext): admitted when firmware-version and firmware-compat
 * agree on a 27.x release with a complete H17P method table
 * (DCP_V27_VARIANT_H17P).
 */
bool dcp_h17p_external_v27(struct device_node *np)
{
	const struct dcp_method_entry *methods;
	u32 firmware[DCP_EXTERNAL_FW_CELLS], compat[DCP_EXTERNAL_FW_CELLS];
	char compat_str[20];
	unsigned int num_missing;
	int firmware_cells, compat_cells;

	if (!of_device_is_compatible(np, "apple,t8140-dcpext"))
		return false;
	firmware_cells = of_property_read_variable_u32_array(
		np, "apple,firmware-version", firmware,
		DCP_EXTERNAL_FW_CELLS, DCP_EXTERNAL_FW_CELLS);
	compat_cells = of_property_read_variable_u32_array(
		np, "apple,firmware-compat", compat,
		DCP_EXTERNAL_FW_CELLS, DCP_EXTERNAL_FW_CELLS);
	if (firmware_cells != DCP_EXTERNAL_FW_CELLS ||
	    compat_cells != DCP_EXTERNAL_FW_CELLS ||
	    firmware[0] < 27 ||
	    firmware[0] != compat[0] || firmware[1] != compat[1] ||
	    firmware[2] != compat[2])
		return false;
	scnprintf(compat_str, sizeof(compat_str), "%u.%u.%u",
		  compat[0], compat[1], compat[2]);
	methods = iomfb_v27_variant_methods(compat_str, DCP_V27_VARIANT_H17P);
	return methods && !iomfb_v27_missing_method(methods, &num_missing);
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
 * An HDMI sink must be able to signal HPD with the converter rail down.
 * Keep runtime gating opt-in until that has been verified on hardware.
 */
static bool t6041_ext_idle;
module_param(t6041_ext_idle, bool, 0444);
MODULE_PARM_DESC(t6041_ext_idle, "Power off idle T6041 firmware-27 external displays");

#define DCP_EXT_IDLE_OFF_DELAY_MS	5000U
static struct platform_driver apple_platform_driver;
static bool dcp_s2r_ext_capable(struct apple_dcp *dcp);
static bool dcp_t6041_ext_idle_supported(struct apple_dcp *dcp);
static int dcp_t6041_ext_idle_off(struct apple_dcp *dcp);
static int dcp_t6041_ext_idle_wake(struct apple_dcp *dcp);
static bool dcp_ext_idle_capable(struct apple_dcp *dcp);
static void dcp_ext_idle_off_work(struct work_struct *work);
static void dcp_ext_idle_open(struct apple_dcp *dcp);
static void dcp_ext_idle_close(struct apple_dcp *dcp, bool wake);
static int dcp_ext_idle_suspend(struct apple_dcp *dcp);
static bool dcp_v27_ext_idle_capable(struct apple_dcp *dcp);
static int dcp_v27_ext_idle_prepare(struct apple_dcp *dcp);
static int dcp_v27_ext_idle_off(struct apple_dcp *dcp);
static int dcp_v27_ext_idle_wake(struct apple_dcp *dcp);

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

static bool dcp_s2r_sleep_tested(const char *compat)
{
	KUNIT_STATIC_STUB_REDIRECT(dcp_s2r_sleep_tested, compat);
	return apple_sleep_tested(compat);
}

/*
 * Apply the board policy once, after selecting the per-processor layout.
 * Keep the layout itself for the separate 13.5 restart path. H17P has
 * its own external stop sequence and does not use the firmware-27 gate.
 */
static void dcp_s2r_gate_static_layout(struct apple_dcp *dcp)
{
	struct apple_dcp_hw_data *hw = &dcp->hw;

	if (!hw->s2r_layout)
		return;
	if (dcp->fw_compat != DCP_FIRMWARE_V_27_0) {
		if (hw->s2r_v27_only)
			hw->s2r = false;
		return;
	}
	if (hw->s2r_sleep_tested_compat &&
	    !dcp_s2r_sleep_tested(hw->s2r_sleep_tested_compat)) {
		hw->s2r = false;
		hw->s2r_ext = false;
	}
}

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
static bool dcp_desktop_external_node(struct device *dev)
{
	const struct apple_dcp_hw_data *hw = of_device_get_match_data(dev);

	return (hw && hw->desktop_external) ||
	       apple_t8132_dcpext_hdmi_v27_2(dev->of_node);
}

/*
 * The register map of the T6041 internal DCP, from the macOS ADT capture
 * (/arm-io/dcp reg[0], /arm-io/disp0 reg[0..3]).  The firmware maps these
 * windows by index, so the device tree must describe exactly these.
 */
static const struct dcp_expected_reg t6041_dcp_regs[] = {
	{ "coproc", 0x402e00000ULL, 0x4000 },
	{ "disp-0", 0x400000000ULL, 0x4000000 },
	{ "disp-1", 0x402240000ULL, 0x10000 },
	{ "disp-2", 0x4023a8000ULL, 0x4000 },
	{ "disp-3", 0x402800000ULL, 0x800000 },
};

/* Refuse to touch the coprocessor on any mismatch with the captured ADT. */
static int dcp_validate_expected_regs(struct device *dev,
				      const struct apple_dcp_hw_data *hw)
{
	struct platform_device *pdev = to_platform_device(dev);
	struct device_node *piodma __free(device_node) =
		of_get_child_by_name(dev->of_node, "piodma");
	size_t i;

	if (!hw->expected_regs || !hw->num_expected_regs)
		return 0;

	if (pdev->num_resources != hw->num_expected_regs)
		return dev_err_probe(dev, -ENODEV,
				     "DCP: %u register windows, the ADT has %zu\n",
				     pdev->num_resources, hw->num_expected_regs);

	for (i = 0; i < hw->num_expected_regs; i++) {
		struct resource *r = platform_get_resource(pdev, IORESOURCE_MEM, i);

		if (!r || r->start != hw->expected_regs[i].start ||
		    resource_size(r) != hw->expected_regs[i].size ||
		    of_property_match_string(dev->of_node, "reg-names",
					     hw->expected_regs[i].name) != i)
			return dev_err_probe(dev, -ENODEV,
					     "DCP: register window %zu (%s) differs from the ADT\n",
					     i, hw->expected_regs[i].name);
	}

	if (!of_property_present(dev->of_node, "iommus") ||
	    !of_property_present(dev->of_node, "mboxes") || !piodma)
		return dev_err_probe(dev, -ENODEV,
				     "DCP: iommus, mboxes or piodma missing\n");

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

VISIBLE_IF_KUNIT void disconnected_hpd_event(struct apple_connector *con);

bool dcp_is_external_h17p(const struct apple_dcp *dcp)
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

/*
 * The CRTC's flip sequence at @now without a flip: the previous flip's, plus
 * the whole refresh periods since. It does not move the flip clock, and it is
 * never more than the next flip will count from the same previous flip, so the
 * sequence userspace sees stays non-decreasing.
 */
static u64 dcp_crtc_flip_seq_at(struct apple_crtc *crtc, ktime_t now)
{
	int hz = drm_mode_vrefresh(&crtc->base.mode);
	s64 ns;

	if (hz <= 0 || !crtc->flip_seq_time)
		return crtc->flip_seq;
	ns = ktime_to_ns(ktime_sub(now, crtc->flip_seq_time));
	if (ns <= 0)
		return crtc->flip_seq;

	return crtc->flip_seq + div64_u64(ns, div_u64(NSEC_PER_SEC, hz));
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
 * Complete the event of a commit that sent no swap, at @now. Nothing new
 * reached the panel, so report the flip sequence as it stands
 * (dcp_crtc_flip_seq_at()) rather than 0, and leave the flip clock to the
 * swaps: the next flip still counts its refresh periods from the previous one.
 */
void dcp_drm_crtc_no_swap(struct apple_dcp *dcp, ktime_t now)
{
	struct apple_crtc *crtc = dcp->crtc;
	struct drm_pending_vblank_event *e;
	unsigned long flags;

	spin_lock_irqsave(&crtc->base.dev->event_lock, flags);
	e = crtc->event;
	if (e) {
		if (e->event.base.type == DRM_EVENT_FLIP_COMPLETE) {
			e->pipe = drm_crtc_index(&crtc->base);
			send_vblank_event(crtc->base.dev, e,
					  dcp_crtc_flip_seq_at(crtc, now), now);
		} else {
			drm_crtc_send_vblank_event(&crtc->base, e);
		}
		crtc->event = NULL;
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
 * connector is not notified for ordinary DPMS wakes, except when a held
 * announcement or a completed 180 Hz exception-mode proof needs a re-probe.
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
	dcp_180hz_notify(dcp);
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
	dcp->panel.full_height_mm = dcp->panel.height_mm;
	/* The notch-free geometry's height (dcp-notch.h); optional. */
	dcp->panel.adj_height_mm = 0;
	of_property_read_u32(panel_np, "adj-height-mm", &dcp->panel.adj_height_mm);
	if (dcp->notch_height && dcp->panel.adj_height_mm)
		dcp->panel.height_mm = dcp->panel.adj_height_mm;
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
		.height_mm = dcp->panel.full_height_mm ?: dcp->panel.height_mm,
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
	dcp->panel.full_height_mm = panel.height_mm;
	if (!dcp->notch_height)
		dcp->panel.height_mm = panel.height_mm;
	if (dcp->panel_identity)
		dcp->panel_identity->adt = panel.identity;
	if (ret || !dcp_panel_gamut_color_space(panel.gamut))
		dev_info(dcp->dev, "panel ADT: no known colour gamut, EDID primaries default to Display P3\n");
	dcp->panel.gamut = ret ? DCP_PANEL_GAMUT_UNSPECIFIED : panel.gamut;
	dcp->panel.color_target = dcp_panel_color_target(dcp->panel.gamut);
	/*
	 * Whether the panel has EDR headroom at all is the machine's to say: an
	 * XDR panel's backlight node carries EDRPotentialHeadroom above 1.0, an
	 * SDR panel none.  Without it the panel gets no peak, so it shows no PQ
	 * content as EDR and offers userspace no HDR (dcp_panel_edr()).
	 */
	dcp->panel.edr_ceiling = dcp_edr_ceiling(panel.edr_potential_headroom);
	/*
	 * Firmware 13.5, 14.7, M4 (26.6.2) and 27 report no peak (desktop 26.x:
	 * res_max_panel_brightness()).  The ADT's LmaxProduct gives it (1600
	 * nits on XDR panels).  Only a peak above the SDR range gives headroom.
	 */
	if (dcp->panel.edr_ceiling &&
	    (dcp->fw_compat == DCP_FIRMWARE_V_27_0 ||
	     dcp->fw_compat == DCP_FIRMWARE_V_14_7 ||
	     dcp->fw_compat == DCP_FIRMWARE_V_13_5 ||
	     dcp->fw_compat == DCP_FIRMWARE_M4)) {
		u32 peak = panel.lmax_product >> 16;

		if (peak > dcp->brightness.maximum && peak <= 10000) {
			dev_dbg(dcp->dev, "panel peak luminance %u nits (ADT)\n", peak);
			WRITE_ONCE(dcp->panel.peak_nits, peak);
		}
	}
	dev_dbg(dcp->dev, "panel ADT: %s, panel node %s, dimensions %ux%u mm\n",
		 ret ? "unavailable" : "parsed", panel.found ? "present" : "absent",
		 dcp->panel.width_mm, dcp->panel.height_mm);
	if (dcp->panel.edr_ceiling)
		dev_dbg(dcp->dev, "panel EDR headroom up to %u.%03u\n",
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

/* The lowest rate a firmware 27 panel's timings are paced to, 0 for none. */
static u32 dcp_panel_paced_min(struct apple_dcp *dcp, const struct dcp_display_mode *modes,
			       unsigned int count)
{
	u32 low, high, min = 0;

	for (unsigned int i = 0; i < count && dcp->fw_compat == DCP_FIRMWARE_V_27_0; i++)
		if (dcp_refresh_swap_paced((u32)drm_mode_vrefresh(&modes[i].mode) << 16,
					   modes[i].vrr, dcp_has_panel(dcp), &low, &high))
			min = low >> 16;
	return min;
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
	if (READ_ONCE(dcp->panel.peak_nits)) {
		metadata.pq = true;
		metadata.static_metadata_type1 = true;
		metadata.bt2020_rgb = true;
		metadata.max_luminance = dcp->panel.peak_nits << 16;
		metadata.max_fall = metadata.max_luminance;
		metadata.min_luminance = 0;
	}
	/* Its range reaches the lowest rate the panel paces. */
	metadata.vrr_min_hz = dcp_panel_paced_min(dcp, modes, count);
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
	/* As get_modes() would: the notch-free geometry is shorter. */
	if (connector)
		dcp_update_connector_dimensions(dcp, connector);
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
	/* The notch-free geometry is physically shorter (dcp-notch.h). */
	if (READ_ONCE(dcp->notch_free_offered)) {
		u32 rows = READ_ONCE(dcp->notch_panel_rows);

		height_mm = dcp_notch_free_mm(height_mm, dcp->panel.adj_height_mm,
					      rows, rows - dcp->notch_rows);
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
	fsleep(5000);
	dcp_drm_crtc_vblank(crtc);
}

static struct apple_dcp_afkep *dcp_afkep(struct apple_dcp *dcp, u8 endpoint)
{
	if (dcp->v27_sleep_transport && endpoint >= 0x20 && endpoint < 0x40) {
		struct apple_dcp_afkep *ep = READ_ONCE(dcp->sleep_v27_ep[endpoint - 0x20]);

		if (ep)
			return ep;
	}
	if (endpoint >= 0x20 && endpoint < 0x40) {
		struct apple_dcp_afkep *ep = READ_ONCE(dcp->v27_early_svc_ep[endpoint - 0x20]);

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
	/* The DP device endpoint HDCP started. */
	if (dcp_hdcp_route(dcp, endpoint))
		return dcp_hdcp_route(dcp, endpoint);
	/* DPAV 0x2a on H17P overlaps the legacy DPTX endpoint number. */
	if (dcp->dcpavservep && endpoint == dcp->dcpavservep->endpoint)
		return dcp->dcpavservep;
	if (dcp->dptxep && endpoint == dcp->dptxep->endpoint)
		return dcp->dptxep;
	switch (endpoint) {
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

/* Whether something already drives @endpoint (HDCP starts only idle ones). */
bool dcp_endpoint_routed(struct apple_dcp *dcp, u8 endpoint)
{
	return !!dcp_afkep(dcp, endpoint);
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
	u64 attachment;

	if (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP) {
		if (time_before(jiffies, dcp->swap_watchdog_deadline) ||
		    !xchg(&dcp->desktop->present_pending, false))
			return;
		/* Retain displaced buffers until a later present really completes. */
		dcp_indicator_swap_abort(dcp);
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

	if (!iomfb_retire_dropped_present_h17p(dcp, &attachment))
		return;
	/*
	 * The display it was started for went (its attachment, carried from
	 * its SwapStart): nothing to retrain, and the pipeline's connector may
	 * hold another display by now. Only the flip is completed, so that the
	 * commit waiting for it goes on. Decided under hpd_mutex, where a
	 * detach counts itself, and retrained under it: a detach after the
	 * retirement is seen here, and one after this finds the retrain done
	 * for the display it takes away.
	 */
	guard(mutex)(&dcp->hpd_mutex);
	if (attachment != dcp->typec_unplugs) {
		dev_info(dcp->dev, "swap of a display that went retired\n");
		dcp_drm_crtc_vblank(dcp->crtc);
		return;
	}

	if ((dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP &&
	     READ_ONCE(dcp->vrr_enabled)) || dcp_vrr_live_armed(dcp)) {
		WRITE_ONCE(dcp->vrr_failed, true);
		WRITE_ONCE(dcp->vrr_enabled, false);
		dev_warn(dcp->dev, "adaptive swap timed out, restoring fixed refresh\n");
	}
	dev_warn(dcp->dev, "swap not completed, retraining the display\n");
	dcp_mode_invalidate(&dcp->mode_state);
	dcp_indicator_swap_abort(dcp);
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
	 * that would bring the display back waits behind it.  A panel's
	 * adaptive swaps are watched too: one that does not complete restores
	 * fixed refresh.
	 */
	if (dcp_is_typec_output(dcp) || !dcp_has_panel(dcp) ||
	    dcp_desktop_swap_watched(dcp) || dcp_vrr_live_armed(dcp)) {
		dcp->swap_watchdog_deadline = jiffies +
			msecs_to_jiffies(DCP_SWAP_WATCHDOG_MS);
		mod_delayed_work(system_dfl_wq, &dcp->swap_watchdog_wq,
				 msecs_to_jiffies(DCP_SWAP_WATCHDOG_MS));
	}
}

/*
 * The present in flight, accepted and not completed, was taken for a
 * display that went (see iomfb_present_lost()): the watchdog stays armed for
 * it, from now if something stopped it, and retires it without retraining
 * the pipeline, which may drive another display by then (the present
 * carries its attachment, iomfb_present_begun_h17p()). Under the IOMFB
 * queue's lock, as the firmware's acceptance and completion of the present
 * are.
 */
void dcp_swap_watchdog_keep(struct apple_dcp *dcp)
{
	lockdep_assert_held(&dcp->iomfb.lock);
	if (delayed_work_pending(&dcp->swap_watchdog_wq))
		return;
	dev_info(dcp->dev, "swap %u in flight as its display goes: retired if it does not complete\n",
		 dcp->present_state_h17p.swap_id);
	dcp->swap_watchdog_deadline = jiffies + msecs_to_jiffies(DCP_SWAP_WATCHDOG_MS);
	mod_delayed_work(system_dfl_wq, &dcp->swap_watchdog_wq,
			 msecs_to_jiffies(DCP_SWAP_WATCHDOG_MS));
}

/*
 * Cancel a pending swap watchdog without crediting a completed swap.
 * Retiring an uncompleted present must preserve retrain tracking and
 * unproved takeover state.
 */
void dcp_swap_watchdog_cancel(struct apple_dcp *dcp)
{
	cancel_delayed_work(&dcp->swap_watchdog_wq);
}

void dcp_swap_watchdog_complete(struct apple_dcp *dcp)
{
	dcp_swap_watchdog_cancel(dcp);
	dcp->swap_watchdog_retrains = 0;
	/* A completed swap on the adopted mode proves it. */
	dcp_takeover_adopt_proven(dcp);
}

/* A sink is attached: a Type-C route is claimed, or HDMI HPD is high. */
bool dcp_external_has_sink(struct apple_dcp *dcp)
{
	return READ_ONCE(dcp->active_typec_route) ||
	       (dcp->hdmi_hpd && gpiod_get_value_cansleep(dcp->hdmi_hpd) > 0);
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
	/* Resume from disk: the host session is being rebuilt, see dcp.c. */
	if (dcp_hib_tx_gated(dcp))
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
 * Validate one apple,rtkit-buffers tuple before translating it through the DART.
 * Firmware-placed buffers (is_mapped == 1) use RTKit's 4 KiB granularity inside
 * a pre-mapped firmware carveout (for example T8103's crashlog at 0x276000 on a
 * 16 KiB host kernel); loader-allocated buffers (is_mapped == 0) sit in no-map
 * reserved-memory regions and must be host page-aligned.
 *
 * Crashlog, syslog and IOReport buffers are requested in 4 KiB pages. OSLog (8)
 * states its size in bytes and only its address in pages, as RTKit takes it
 * over (apple_rtkit_inherit_buffers()): a firmware that placed its own OSLog
 * buffer may give a size that is not a whole page (T6050's external DCPs,
 * 0x5ff8 bytes).
 */
static bool dcp_rtkit_live_buf_valid(u32 ep, u64 iova, u64 size, u32 is_mapped)
{
	if ((ep != 1 && ep != 2 && ep != 4 && ep != 8) || is_mapped > 1)
		return false;
	if (!size || size > SZ_16M || iova + size < iova)
		return false;
	if (!is_mapped)
		return PAGE_ALIGNED(iova) && PAGE_ALIGNED(size);
	if (ep == 8)
		return IS_ALIGNED(iova, SZ_4K);
	return IS_ALIGNED(iova, SZ_4K) && IS_ALIGNED(size, SZ_4K);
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
		if (!dcp_rtkit_live_buf_valid(t[0], iova, size, t[4])) {
			dev_err(dcp->dev, "live RTKit buffer ep%u iova %#llx+%#llx (firmware-placed %u) is not valid\n",
				t[0], iova, size, t[4]);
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
		dev_dbg(dcp->dev,
			 "shmem_setup: iova: %lx -> pa: %lx -> iomem: %lx\n",
			 (uintptr_t)bfr->iova, (uintptr_t)phy_addr,
			 (uintptr_t)bfr->buffer);
	} else {
		bfr->buffer = dma_alloc_coherent(dcp->dev, bfr->size,
						 &bfr->iova, GFP_KERNEL);
		if (!bfr->buffer)
			return -ENOMEM;

		dev_dbg(dcp->dev, "shmem_setup: iova: %lx, buffer: %lx\n",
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
		return false;
	}
	return dcp_h17p_syslog_is_debug(context, message) ||
	       dcp_routine_syslog_is_debug(context, message);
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
	return dcp_h17p_syslog_is_debug(context, message) ||
	       dcp_routine_syslog_is_debug(context, message);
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

int dcp_send_message_ret(struct apple_dcp *dcp, u8 endpoint, u64 message)
{
	bool native_14_7 = dcp->fw_compat == DCP_FIRMWARE_V_14_7;
	bool may_sleep = native_14_7 || dcp_is_ext26(dcp);
	int ret;

	if (may_sleep)
		might_sleep();

	if (READ_ONCE(dcp->quiescing) ||
	    (dcp_is_ext26(dcp) && READ_ONCE(dcp->ext26_blocked)))
		return -ESHUTDOWN;
	/* Resume from disk: nothing reaches a firmware session not yet rebuilt. */
	if (dcp_hib_tx_gated(dcp))
		return -ESHUTDOWN;
#if IS_ENABLED(CONFIG_DRM_APPLE_KUNIT_TEST) || IS_ENABLED(CONFIG_DRM_APPLE_PARSER_KUNIT_TEST)
	if (dcp->test_send)
		return dcp->test_send(dcp, endpoint, message);
#endif
	trace_dcp_send_msg(dcp, endpoint, message);
	/*
	 * The adopted T6030 14.7 and native26 (ext26) sessions share this
	 * mailbox with the panel link. A non-sleeping send fails while that
	 * FIFO is full, and the DisplayPort handshake then waits for a reply
	 * that was never sent. Always use sleeping sends on 14.7/ext26 and
	 * keep atomic sends on other firmware so callers can serialize under
	 * spinlocks.
	 */
	ret = apple_rtkit_send_message(dcp->rtk, endpoint, message, NULL,
				       !may_sleep);
	if (ret)
		atomic_inc(&dcp->tx_errors);
	if (ret && dcp_is_ext26(dcp)) {
		WRITE_ONCE(dcp->crashed, true);
		dev_err(dcp->dev, "native26 mailbox send failed ep=%#x: %d\n", endpoint, ret);
	}
	if (ret && native_14_7)
		dev_warn_ratelimited(dcp->dev, "DCP send ep %02x failed: %d\n",
				     endpoint, ret);
	return ret;
}

void dcp_send_message(struct apple_dcp *dcp, u8 endpoint, u64 message)
{
	dcp_send_message_ret(dcp, endpoint, message);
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
		if (crtc_state->vrr_enabled ||
		    (crtc_state->ctm && !iomfb_m4_has_ctm(dcp)) ||
		    crtc_state->degamma_lut || crtc_state->gamma_lut)
			return -EINVAL;
		if (!crtc_state->enable)
			return 0;
		if (!(crtc_state->plane_mask & drm_plane_mask(crtc->primary)))
			return -EINVAL;
		ret = iomfb_m4_get_mode(dcp, &mode);
		if (ret)
			return ret;
		/* The panel's timing, full or notch-free (dcp-notch.h). */
		return dcp_notch_mode_known(dcp, &crtc_state->mode) ? 0 : -EINVAL;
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
	 * A panel that takes VRR_ENABLED live (dcp_vrr_live()) changes it with
	 * the next frame, without a mode set (see dcp_vrr_update()), once a
	 * mode set has armed adaptive sync: every mode set of a VRR timing
	 * does.  Compositors toggle VRR_ENABLED in page flips that do not
	 * allow a mode set, and a forced one fails them.  On desktop 26.6 and
	 * opted-in firmware 27 panels an adopted boot mode starts fixed, so
	 * the first enable needs one mode set to arm adaptive sync. Firmware
	 * 13.5 sets the mode on every enable. Other firmware 27 panels stay
	 * fixed and external outputs reselect their mode with the frame.
	 * Other template pipes change adaptive sync inside iomfb_modeset().
	 */
	if (READ_ONCE(dcp->iomfb_template_pq) &&
	    !dcp_vrr_reselects(dcp) &&
	    !(dcp->fw_compat == DCP_FIRMWARE_V_27_0 &&
	      (dcp->main_display || dcp_has_panel(dcp)) &&
	      !dcp_fw_vrr_live(dcp)) &&
	    crtc_state->enable &&
	    !(dcp_vrr_live(dcp) &&
	      (READ_ONCE(dcp->vrr_enabled) || !crtc_state->vrr_enabled ||
	       READ_ONCE(dcp->vrr_failed) ||
	       (dcp->fw_compat != DCP_FIRMWARE_V_26_6_DESKTOP &&
		dcp->fw_compat != DCP_FIRMWARE_V_27_0)))) {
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
						 dcp_crtc_phys_mode(crtc_state));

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
			     !dcp->ext_idle_paused &&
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
	/* Each request owns its budget; retries re-arm the work directly. */
	dcp->typec_reconnect_generation++;
	dcp->typec_reconnect_tries = 0;
	mod_delayed_work(system_freezable_wq, &dcp->typec_reconnect_wq, delay);
}

void dcp_queue_typec_reconnect(struct apple_dcp *dcp, unsigned long delay)
{
	guard(mutex)(&dcp->hpd_mutex);
	dcp_queue_typec_reconnect_locked(dcp, delay);
}

/*
 * Before a T8132 dcpext on the M4 backend connects, wait for the late
 * answers of an earlier teardown's timed-out compact calls (see
 * dcp_dptx_release_locked()). The answers wake the wait, and so does the
 * session's revocation: a tunnel that goes meanwhile ends it
 * (dcp_dptx_disconnect_oob()), and so does the CRTC's power-off for a
 * connect that must not wake it (@recovery, dcp_poweroff()). After
 * DCP_T8132_ORPHAN_WAIT the answers still missing are given up, as before.
 * Firmware 27 does not wait: its port is held until the firmware answers
 * (dcp_t8132_port_held_locked()).
 */
static int dcp_t8132_wait_teardown_answers(struct apple_dcp *dcp, u32 port,
					   const struct dcp_fabric_session *session,
					   bool cable, bool recovery)
{
	struct apple_dcp_afkep *ep = dcp->dptxep;
	u64 generation = READ_ONCE(dcp->typec_generation);

	if (session)
		generation = session->generation;
	dev_dbg(dcp->dev, "DPTX port %u connect waits for late teardown answers\n", port);
	wait_event_timeout(ep->compact_orphan_wq,
			   !afk_compact_orphans_pending(ep) ||
			   READ_ONCE(dcp->typec_generation) != generation ||
			   !READ_ONCE(dcp->typec_cable_connected) ||
			   (recovery && READ_ONCE(dcp->typec_crtc_off)),
			   DCP_T8132_ORPHAN_WAIT);
	if (!READ_ONCE(dcp->typec_cable_connected) ||
	    !dcp_connect_session_valid(dcp, session, cable, recovery)) {
		dev_dbg(dcp->dev, "DPTX port %u connect abandoned: the tunnel went\n", port);
		return -ESTALE;
	}
	if (afk_compact_orphans_pending(ep))
		afk_compact_orphans_drop(ep);
	return 0;
}

/*
 * Firmware 27: the display hardware of a T8132 dcpext driven as a pipeline
 * of the DRM device, not by the M4 backend. The hold-until-answered and
 * owed-release retry paths stay keyed on this helper because T8132 firmware
 * 27.2 completes release_display asynchronously after a withdrawn tunnel and
 * refuses subsequent display requests until that release finishes, whereas
 * other V2 display processors remain on their proven send-once release path.
 */
static bool dcp_t8132_fw27(const struct apple_dcp *dcp)
{
	return dcp_t8132_ext_hw(dcp) && !dcp_is_t8132_ext(dcp);
}

/*
 * Firmware 27: the DPTX port of a T8132 dcpext is held while the release
 * of a display whose tunnel went, or a release owed, is unanswered
 * (dcp_dptx_release_locked()): the firmware may still be working on it, and
 * its transport keeps the call's slot for the answer. No connect uses the
 * port meanwhile, nor sends a release again, and the firmware's link calls
 * are not acted on (dcp_t8132_late_release()). Only the answer to that call
 * ends it (dcp_t8132_settle_locked()).
 */
static bool dcp_t8132_port_held_locked(struct apple_dcp *dcp)
{
	lockdep_assert_held(&dcp->hpd_mutex);
	return dcp_t8132_fw27(dcp) && dcp->t8132_release_late;
}

/*
 * Firmware 27: end the hold of a port once the release it waits for is
 * answered, as that call's own ticket (t8132_release) tells. Carried out:
 * the port is free. Refused: the display is still requested, and its
 * release is owed to the next release, which a connect sends first
 * (dcp_dptx_connect_raw()). Unanswered: still held. Nothing else ends it:
 * another call's answer, a run of the work or a free command slot says
 * nothing of this release. Under hpd_mutex, as the hold is taken: of the
 * release that takes it and the work its answer queues, whichever runs
 * last sees the answer.
 */
static void dcp_t8132_settle_locked(struct apple_dcp *dcp)
{
	enum afk_ticket_state state = READ_ONCE(dcp->t8132_release.state);

	if (!dcp_t8132_port_held_locked(dcp) ||
	    state == AFK_TICKET_SENT || state == AFK_TICKET_LATE)
		return;
	if (state == AFK_TICKET_DONE) {
		dev_info(dcp->dev, "DPTX port 0: the earlier release is answered: the port is free\n");
	} else {
		dev_info(dcp->dev, "DPTX port 0: the firmware refused the earlier release: owed to the next connect\n");
		dcp->dptxport[0].release_owed = true;
	}
	WRITE_ONCE(dcp->t8132_release_late, false);
}

static int dcp_dptx_release_locked(struct apple_dcp *dcp, u32 port);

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
 * As dcp_connect_session_valid_locked(), before a DPTX call of the connect:
 * a Thunderbolt tunnel's provider revokes its binding before the fabric
 * retires the session (the detach that follows waits for this connect), and
 * no call is made for a revoked one. Only the binding the session holds is
 * checked: the session's cookie is the current binding's. The calls
 * themselves go out under the provider's admission (dcp_dptx_send_gated()):
 * this only spares the connect the calls that would be refused.
 */
static bool dcp_connect_admitted_locked(struct apple_dcp *dcp,
					const struct dcp_fabric_session *session,
					bool cable, bool recovery)
{
	if (!dcp_connect_session_valid_locked(dcp, session, cable, recovery))
		return false;
	return !session || !session->cookie || !dcp_tb_tunnel_withdrawn(dcp, 0);
}

static bool dcp_connect_admitted(struct apple_dcp *dcp,
				 const struct dcp_fabric_session *session,
				 bool cable, bool recovery)
{
	if (!session)
		return true;
	guard(mutex)(&dcp->hpd_mutex);
	return dcp_connect_admitted_locked(dcp, session, cable, recovery);
}

/*
 * The DPTX calls of a Thunderbolt tunnel's connect go out only while the
 * provider admits the session's binding. The provider revokes a binding
 * under its own lock, before the detach that follows reaches us, so a check
 * made before a call and released before it leaves a gap. Instead each
 * call is queued under the provider's admission
 * (apple_dp_tunnel_binding_call()): the revocation comes before it, and the
 * call is refused (-ESTALE), or after it. Only the queueing: the reply is
 * waited for after, as DCP's Activate for the binding takes the provider's
 * lock. The connect opens the gate around its calls (dcp_dptx_gate_open());
 * other senders and the connect's own release are not gated. Both
 * transports: a V2 command takes its slot and goes out under the
 * admission; a compact one (the M4 backend) commits with its first
 * fragment, written under it, and waits for ring space outside it
 * (afk_send_compact()). Neither waits for the firmware under the
 * admission; ringing the mailbox can wait for its FIFO, which the
 * coprocessor drains without any host lock.
 */
static void dcp_dptx_gate_open(struct apple_dcp *dcp)
{
	mutex_lock(&dcp->dptx_gate_lock);
}

/* The calls that follow, of a tunnel's @session, are gated. */
static void dcp_dptx_gate_arm(struct apple_dcp *dcp,
			      const struct dcp_fabric_session *session)
{
	lockdep_assert_held(&dcp->dptx_gate_lock);
	if (!session || !session->cookie)
		return;
	dcp->dptx_gate_cookie = session->cookie;
	WRITE_ONCE(dcp->dptx_gate_task, current);
}

/* ... and those that follow now are not: a release must go out. */
static void dcp_dptx_gate_disarm(struct apple_dcp *dcp)
{
	WRITE_ONCE(dcp->dptx_gate_task, NULL);
}

static void dcp_dptx_gate_close(struct apple_dcp *dcp)
{
	dcp_dptx_gate_disarm(dcp);
	mutex_unlock(&dcp->dptx_gate_lock);
}

int dcp_dptx_send_gated(struct apple_dcp_afkep *ep, int (*enqueue)(void *arg), void *arg)
{
	struct apple_dcp *dcp = ep->dcp;
	typeof(apple_dp_tunnel_binding_call) *call;
	int ret;

	/* Read without dereferencing: only the connect that set it matches. */
	if (ep != dcp->dptxep || READ_ONCE(dcp->dptx_gate_task) != current)
		return enqueue(arg);
	lockdep_assert_held(&dcp->dptx_gate_lock);
	guard(mutex)(&dcp->tb_lock);
	/* The session's binding: a cookie replaced or gone is not admitted. */
	if (!dcp->tb_dpin_ctx || dcp->tb_generation != dcp->dptx_gate_cookie)
		return -ESTALE;
	call = symbol_get(apple_dp_tunnel_binding_call);
	if (!call)
		return -ESTALE;
	ret = call(dcp->tb_dpin_ctx, enqueue, arg);
	symbol_put(apple_dp_tunnel_binding_call);
	return ret;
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
 * its own and linkcfg timeout is non-fatal).
 */
static int dcp_assert_hpd_before_link_wait(struct apple_dcp *dcp, u32 port,
					   bool late_hpd, bool skip_fixed_hdmi,
					   bool *sampled_low)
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
		*sampled_low = level == 0;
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
				bool recovery, bool *released_low)
{
	/* T8122 dcpext: HPD only after the link wait, see dcp_ext_dptx_607() */
	bool late_hpd = dcp_ext_dptx_607(dcp);
	bool t8132 = dcp_is_t8132_ext(dcp);
	/*
	 * On the 13.5 firmware line, a DP2HDMI output's converter holds HPD on
	 * its own and the firmware is never asked to detect the sink, so it
	 * never sends the link configuration the wait below looks for (and an
	 * adopted session may have a link the boot stage already trained).
	 * Treat the timeout as non-fatal there, as the compact and late-HPD
	 * cases do, instead of withdrawing the display.
	 *
	 * On newer firmware lines, assert AP HPD before the link wait even on
	 * an adopted fixed HDMI session (whose release at start dropped HPD):
	 * raising HPD only after link configuration has already completed makes
	 * the firmware tear down the newly enumerated sink ~500 ms later and
	 * stall ~10 s before re-probing it.
	 */
	bool dp2hdmi_13_5 = dcp->hdmi_hpd && !dcp_is_typec_output(dcp) &&
			    dcp->fw_compat == DCP_FIRMWARE_V_13_5;
	bool dp2hdmi = dp2hdmi_13_5 ||
		       (dcp->hdmi_hpd && !dcp_is_typec_output(dcp) &&
			dcp->rtkit_adopted);
	bool compact, withdrawn, sampled_low = false;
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
	if (t8132 && dcp->dptxep && afk_compact_orphans_pending(dcp->dptxep)) {
		ret = dcp_t8132_wait_teardown_answers(dcp, port, session, cable, recovery);
		if (ret)
			return ret;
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
	dcp_dptx_gate_open(dcp);
	compact = dptx_service_available(&dcp->dptxport[port]) &&
		  READ_ONCE(dcp->dptxport[port].service->ep->compact);
	if (!dcp_connect_admitted_locked(dcp, session, cable, recovery)) {
		ret = -ESTALE;
		goto out_unlock;
	}
	/*
	 * After the session's check: a detach that holds the port or leaves
	 * orphans revokes the session first.
	 */
	if (t8132 && dcp->dptxep && !afk_compact_orphans_pending(dcp->dptxep)) {
		/* M4 backend: nothing of an earlier teardown is outstanding any more. */
		WRITE_ONCE(dcp->t8132_release_late, false);
	} else if (dcp_t8132_port_held_locked(dcp)) {
		dev_info(dcp->dev, "DPTX port %u held for an earlier release: connects once it is answered\n",
			 port);
		ret = -EBUSY;
		goto out_unlock;
	}
	generation = dcp->typec_generation;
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

	/*
	 * Native ext272 drains the fixed HDMI work before masking its IRQ.
	 * A debounced attach can have taken a fresh generation after the
	 * drain started. Check admission under hpd_mutex before either
	 * port can start a new request.
	 */
	if (dcp->ext272 && !dcp->external && dcp->hdmi_hpd &&
	    dcp->fixed_connector_type == DRM_MODE_CONNECTOR_HDMIA &&
	    !READ_ONCE(dcp->active_typec_route) &&
	    !dcp->typec_work_enabled) {
		ret = -ESTALE;
		goto out_unlock;
	}

	if (dcp->dptxport[port].connected) {
		if (!dcp->dptxport[port].release_timed_out ||
		    dcp->dptxport[port].release_owed)
			goto out_unlock;
		/*
		 * The firmware may have released the display after all and now
		 * waits for a new request: release it again and connect anew.
		 * Not dcp_dptx_release_locked(): a refusal there would clear
		 * release_timed_out and strand the port. That helper's T8132
		 * steps are not missed: a T8132 dcpext never gets here, as it
		 * records no timed-out release on port 0 and never connects
		 * port 1 (no tiles). This connect redoes the rest
		 * (external_link_ready, the crossbar output).
		 */
		dev_info(dcp->dev, "DPTX port %u: its last release timed out, releasing it again\n",
			 port);
		ret = dptxport_release_display(dcp->dptxport[port].service);
		if (ret)
			goto out_unlock;
		dcp->dptxport[port].connected = false;
		dcp->dptxport[port].release_timed_out = false;
	}
	/*
	 * A release an earlier connect owes goes first, as a detach sends it.
	 * A timed-out release may still hold the port, or have settled with a
	 * late refusal that leaves the release owed.
	 */
	if (dcp->dptxport[port].release_owed) {
		ret = dcp_dptx_release_locked(dcp, port);
		if (!ret && (dcp_t8132_port_held_locked(dcp) ||
			     dcp->dptxport[port].release_owed))
			ret = -EBUSY;
		if (ret)
			goto out_unlock;
	}
	if (dcp->external || (!port && dcp_is_v27_external(dcp)))
		smp_store_release(&dcp->external_link_ready, false);
	/* Its calls go out under the provider's admission from here. */
	dcp_dptx_gate_arm(dcp, port ? NULL : session);
	ret = dcp_fabric_pmp_assert(dcp, "DPTX connect");
	if (ret) {
		if (retryable)
			*retryable = true;
		goto out_unlock;
	}

	reinit_completion(&dcp->dptxport[port].linkcfg_completion);
	WRITE_ONCE(dcp->dptxport[port].tile_hint, false);
	dcp->dptxport[port].tunnel_drive_count = 0;
	dcp->dptxport[port].link_rate = 0;
	dcp->dptxport[port].pending_link_rate = 0;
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
		/* -ESTALE: the provider revoked the binding (dcp_dptx_send_gated()). */
		if (ret == -ESTALE)
			goto out_unlock;
		if (ret) {
			dev_err(dcp->dev,
				"dcp_dptx_connect: failed to validate DPTX target %u:%u: %d\n",
				dcp->dptx_die, dcp->dptx_phy, ret);
			goto out_unlock;
		}
	}

	if (!dcp_connect_admitted_locked(dcp, session, cable, recovery)) {
		ret = -ESTALE;
		goto out_unlock;
	}
	ret = dptxport_connect(dcp->dptxport[port].service,
			       dfp_port,
			       dcp->dptx_phy, dcp->dptx_die,
			       dcp_is_typec_output(dcp) && !dcp_ext_dptx_607(dcp));
	if (ret == -ESTALE)
		goto out_unlock;
	if (ret) {
		dev_err(dcp->dev,
			"dcp_dptx_connect: failed to connect DPTX target %u:%u: %d\n",
			dcp->dptx_die, dcp->dptx_phy, ret);
		goto out_unlock;
	}

	if (!dcp_connect_admitted_locked(dcp, session, cable, recovery)) {
		ret = -ESTALE;
		goto out_unlock;
	}
	ret = dptxport_request_display(dcp->dptxport[port].service);
	if (ret == -ESTALE)
		goto out_unlock;
	/*
	 * From here a display may be requested, also by a request that
	 * failed: whatever fails releases it as a detach does.
	 */
	dcp->dptxport[port].connected = true;
	dcp->dptxport[port].release_timed_out = false;
	if (ret) {
		dev_err(dcp->dev,
			"dcp_dptx_connect: failed to request display: %d\n",
			ret);
		goto out_release;
	}
	if (!dcp_connect_admitted_locked(dcp, session, cable, recovery)) {
		ret = -ESTALE;
		goto out_release;
	}
	ret = dcp_assert_hpd_before_link_wait(dcp, port, late_hpd, dp2hdmi_13_5,
					      &sampled_low);
	if (ret) {
		if (ret == -ENOLINK)
			dev_dbg(dcp->dev,
				"dcp_dptx_connect: HDMI HPD dropped before assert\n");
		else if (ret != -ESTALE)
			dev_err(dcp->dev,
				"dcp_dptx_connect: failed to assert AP HPD: %d\n",
				ret);
		goto out_release;
	}

	dcp_dptx_gate_close(dcp);
	mutex_unlock(&dcp->hpd_mutex);
	/*
	 * Link rate, lane count, or catalog events that arrived while
	 * dptxport[0].connected was still false could not queue a 180 Hz
	 * re-probe; re-check now that port 0 is connected.
	 */
	if (port == 0)
		dcp_180hz_notify(dcp);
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
		 * On 13.5 DP2HDMI the converter holds HPD itself (and an
		 * adopted 13.5 session raises it below); newer adopted fixed
		 * HDMI already asserted HPD before the link wait.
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
	    (dp2hdmi_13_5 && dcp->rtkit_adopted)) {
		dcp_dptx_gate_open(dcp);
		dcp_dptx_gate_arm(dcp, port ? NULL : session);
		ret = dptxport_set_hpd(dcp->dptxport[port].service, true);
		dcp_dptx_gate_close(dcp);
		if (ret && late_hpd)
			dev_err(dcp->dev,
				"dcp_dptx_connect: failed to assert HPD after the link wait: %d\n",
				ret);
		/* T6030 external: out_withdraw drops the request as out_disconnect did. */
		if (ret && (dcp->external || late_hpd))
			goto out_withdraw;
	}
	/*
	 * Still admitted: a binding revoked during the wait leaves the display
	 * to its detach, which releases it.
	 */
	if (!dcp_connect_admitted(dcp, session, cable, recovery))
		return -ESTALE;
	if (dcp->external) {
		/*
		 * The port must still have its display: a Type-C cable, or HPD
		 * on the fixed HDMI output, which has no cable flag.
		 */
		mutex_lock(&dcp->hpd_mutex);
		if (!dcp->dptxport[port].connected ||
		    !(READ_ONCE(dcp->typec_cable_connected) || dcp_hdmi_port_attached(dcp)) ||
		    READ_ONCE(dcp->crashed)) {
			mutex_unlock(&dcp->hpd_mutex);
			return -ENOLINK;
		}
		smp_store_release(&dcp->external_link_ready, true);
		mutex_unlock(&dcp->hpd_mutex);
	} else if (!port && dcp_is_v27_external(dcp)) {
		/* The second port of a tiled display does not own the audio jack. */
		guard(mutex)(&dcp->hpd_mutex);
		if (dcp->dptxport[0].connected && !READ_ONCE(dcp->crashed)) {
			/* Publish the handshake to av_native_sink_present(). */
			smp_store_release(&dcp->external_link_ready, true);
		}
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
	/* Withdrawing is not gated: the release must go out. */
	dcp_dptx_gate_open(dcp);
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
	if (!dcp_is_retained_external(dcp))
		goto out_release;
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
	/* Nor is the release of a display requested. */
	dcp_dptx_gate_disarm(dcp);
	/*
	 * Sent once and not followed on any other processor: a refusal there
	 * must not keep the detach's route nor the next connect.
	 */
	if (!dcp_t8132_ext_hw(dcp)) {
		err = dptxport_release_display(dcp->dptxport[port].service);
		/* A failed release or an unrelated -ENOLINK cannot authorize a retry. */
		if (released_low && sampled_low && !err)
			*released_low = true;
		dcp->dptxport[port].connected = false;
		goto out_unlock;
	}
	/*
	 * A T8132 dcpext's takes the path of a detach's, owed from here: on
	 * firmware 27 one the firmware has not answered holds the port, live
	 * link or not, and one not sent or refused stays owed to the next
	 * release, which a later connect sends first.
	 */
	/* Its display is no longer wanted: owed until a release goes through. */
	dcp->dptxport[port].release_owed = true;
	err = dcp_dptx_release_locked(dcp, port);
	if (err) {
		dev_warn(dcp->dev, "dcp_dptx_connect: port %u not released (%d): its release is owed\n",
			 port, err);
		dcp->dptxport[port].connected = false;
	}

out_unlock:
	dcp_dptx_gate_close(dcp);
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
	dcp_fabric_pmp_idle(dcp);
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
	ret = dcp_dptx_connect_raw(dcp, 0, &retryable, NULL, false, false, NULL);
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

/* Display subsystems an external processor on the T6030 handoff can join. */
static const struct of_device_id dcp_ext_display_ids[] = {
	{ .compatible = "apple,t6030-display-subsystem" },
	{ .compatible = "apple,t6031-display-subsystem" },
	{ .compatible = "apple,t6034-display-subsystem" },
	{},
};

/*
 * The external processor images the 14.7 external path speaks to: the
 * T6030 image, and on T6031/T6034 external processors the M3 Max 14.7 image
 * (shared with the J514C/J516C/J514M/J516M internal panel).
 */
bool dcp_ext_firmware_admitted(const struct device_node *np)
{
	const char *uuid;

	if (of_property_read_string(np, "apple,firmware-uuid", &uuid))
		return false;
	if (!strcmp(uuid, "DDF38191-93B3-324A-BC8F-643006F5AC82"))
		return true;
	return (of_device_is_compatible(np, "apple,t6031-dcpext") ||
		of_device_is_compatible(np, "apple,t6034-dcpext")) &&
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
		const char *fe_label = NULL, *cpu_label = NULL;
		size_t prefix;
		bool match = false;

		parent = of_parse_phandle(ps, "power-domains", 0);
		if (dcp_ext_domain_is(parent, "_cpu") &&
		    !of_property_read_string(ps, "label", &fe_label) &&
		    !of_property_read_string(parent, "label", &cpu_label)) {
			prefix = strlen(fe_label) - strlen("_fe");
			match = strlen(cpu_label) - strlen("_cpu") == prefix &&
				!strncmp(fe_label, cpu_label, prefix);
		}
		of_node_put(ps);
		if (!match) {
			of_node_put(parent);
			return NULL;
		}
		return parent;
	}
	if (!dcp_ext_domain_is(ps, "_cpu")) {
		of_node_put(ps);
		return NULL;
	}
	return ps;
}

/*
 * A T6030 external processor runs as a pipe of the main DRM device when the
 * display gate handed it its display DART: a piodma child on stream 4 of
 * that DART, and stream 0 among the display subsystem's iommus, so that
 * framebuffers are mapped for it as for the panel.
 */
bool dcp_t6030_ext_native(const struct device_node *np)
{
	struct of_phandle_args dart, args;
	struct device_node *piodma, *display;
	bool native = false;
	u32 marker;
	int i, n;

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
	/* Block identity: T603x display-subsystem nodes have no generic fallback in DT. */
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
		dcp_queue_typec_reconnect_locked(dcp, 0);
	} else if (dcp->hdmi_hpd && dcp->active &&
		   gpiod_get_value_cansleep(dcp->hdmi_hpd)) {
		int ret = dcp_dptx_connect(dcp, 0);

		if (ret && ret != -EAGAIN && ret != -ESTALE && ret != -ESHUTDOWN)
			dcp_external_retry(dcp, "HDMI display link not set up", ret, 1000);
	}
}

#define DCP_EXTERNAL_RETRIES	3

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
	}
	guard(mutex)(&dcp->hpd_mutex);
	dcp_queue_typec_reconnect_locked(dcp, 0);
}

static void dcp_typec_attach_locked(struct apple_dcp *dcp);

static int dcp_sink_irq_forward(void *ctx)
{
	struct apple_dcp *dcp = ctx;
	struct apple_epic_service *service = READ_ONCE(dcp->dptxport[0].service);
	int ret = service ? dptxport_sink_irq(service) : -ENODEV;

	if (!ret)
		dev_dbg(dcp->dev, "display sink IRQ_HPD passed to the firmware\n");
	else
		dev_info(dcp->dev, "display sink IRQ_HPD not passed (%d): connecting the display anew\n",
			 ret);
	return ret;
}

static u64 dcp_sink_irq_generation(void *ctx)
{
	struct apple_dcp *dcp = ctx;

	guard(mutex)(&dcp->hpd_mutex);
	return dcp->typec_generation;
}

/*
 * The attachment of @generation, sampled before a sink IRQ, was only dropped
 * since: no detach, no other attachment and no component unbind came.
 */
static bool dcp_sink_irq_kept_locked(struct apple_dcp *dcp, u64 generation)
{
	lockdep_assert_held(&dcp->hpd_mutex);
	return dcp->typec_work_enabled &&
	       dcp_fabric_drop_only(generation, dcp->typec_generation);
}

static int dcp_sink_irq_drop(void *ctx)
{
	struct apple_dcp *dcp = ctx;

	return dcp_dptx_disconnect_oob(to_platform_device(dcp->dev), 0);
}

static int __dcp_dptx_connect_oob(struct apple_dcp *dcp, u32 port, const u64 *dropped);

static int dcp_sink_irq_connect(void *ctx, u64 generation)
{
	return __dcp_dptx_connect_oob(ctx, 0, &generation);
}

/*
 * The firmware kept the link of a display that never left, or did not take
 * it again: attach it again, as the relink does, so that the next IRQ_HPD
 * recovers it (dcp_dptx_recover_irq()) and a native external pipe retries
 * the link.
 */
static void dcp_sink_irq_reattach(void *ctx, u64 generation, int error)
{
	struct apple_dcp *dcp = ctx;

	if (dcp_is_retained_external(dcp))
		return;
	scoped_guard(mutex, &dcp->hpd_mutex) {
		if (!dcp_sink_irq_kept_locked(dcp, generation))
			return;
		dcp_typec_attach_locked(dcp);
	}
	dev_warn(dcp->dev, "display not connected anew after a sink IRQ_HPD (%d): display still attached\n",
		 error);
	dcp_external_retry(dcp, "display not connected anew after a sink IRQ_HPD", error, 1000);
}

static const struct dcp_fabric_sink_irq_ops dcp_sink_irq_ops = {
	.generation = dcp_sink_irq_generation,
	.forward = dcp_sink_irq_forward,
	.drop = dcp_sink_irq_drop,
	.connect = dcp_sink_irq_connect,
	.reattach = dcp_sink_irq_reattach,
};

/*
 * The sink of a connected DPTX link raised IRQ_HPD with HPD staying high: it
 * asks the source to read its status, because its link lost lock, a display
 * behind a branch device changed, or for HDCP, MCCS or a test request. Only
 * the firmware's DPTX port can read the sink's status over AUX, so pass the
 * request to it, as its own HPD input would: the DP source is the one to read
 * that status and train a link the sink lost again. The USB4 tunnel path
 * passes the request the same way (dcp_tb_event_work()). If the firmware
 * cannot take the request, connect the display link anew, which makes the
 * firmware train it and read the display again. Returns the error of a link
 * the firmware kept through that, or did not connect again.
 */
int dcp_dptx_sink_irq(struct apple_dcp *dcp)
{
	/* With no link up, the next connect reads the display anyway. */
	if (!READ_ONCE(dcp->dptxport[0].service) ||
	    !dptx_service_available(&dcp->dptxport[0]) ||
	    !READ_ONCE(dcp->dptxport[0].connected))
		return 0;
	return dcp_fabric_run_sink_irq(&dcp_sink_irq_ops, dcp);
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
	dptx->release_timed_out = false;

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
	dev_info(dcp->dev, "DPTX port %u: link configuration %s after %u ms\n",
		 port, left ? "ready" : "not ready",
		 jiffies_to_msecs(DPTX_CONNECT_TIMEOUT - left));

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

	/* The yield reports the display gone: an unplug held for it is moot. */
	dcp_hdmi_drop_hold(dcp, "the HDMI display yields");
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

	msleep(DCP_HDMI_HPD_DEBOUNCE_MS);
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

int dcp_dptx_connect_report(struct apple_dcp *dcp, u32 port, bool *released_low)
{
	struct dcp_fabric_session session = {};
	int ret;

	if (released_low)
		*released_low = false;
	ret = dcp_ext_idle_wake(dcp);
	if (ret)
		return ret;

	/* The fixed HDMI output of a desktop 26.x processor has no Type-C session. */
	if (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP && !dcp_is_typec_output(dcp))
		return dcp_desktop_dptx_connect(dcp, port);

	if (!dcp_is_retained_external(dcp)) {
		if (dcp_typec_sessionless(dcp)) {
			ret = dcp_dptx_connect_raw(dcp, port, NULL, NULL, false, false, NULL);
		} else {
			scoped_guard(mutex, &dcp->hpd_mutex)
				session = dcp_session_locked(dcp);
			/* A tunnel's connection also needs its cable; DP-alt/HDMI do not. */
			ret = dcp_dptx_connect_raw(dcp, port, NULL, &session,
						   !!session.cookie, false, released_low);
		}
		if (!ret && !port)
			ret = dcp_dptx_connect_tile(dcp);
		return ret;
	}
	guard(mutex)(&dcp->external_lock);
	return dcp_external_link_locked(dcp);
}

int dcp_dptx_connect(struct apple_dcp *dcp, u32 port)
{
	return dcp_dptx_connect_report(dcp, port, NULL);
}

#define DCP_EXTERNAL_STOP_RETRIES	3

/* Withdraw the DPTX link for an external stop; stubbed in S2R KUnit tests. */
static int dcp_external_withdraw_dptx_locked(struct apple_dcp *dcp)
{
	int ret;

	KUNIT_STATIC_STUB_REDIRECT(dcp_external_withdraw_dptx_locked, dcp);
	ret = dptxport_set_hpd(dcp->dptxport[0].service, false);
	if (!ret)
		ret = dptxport_release_display(dcp->dptxport[0].service);
	return ret;
}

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
			/*
			 * Non-retained Type-C pipes that keep DPTX up across
			 * DPMS off (dcp_typec_keep_dptx_on_dpms()) release the
			 * link only here for deep sleep. Prepare the same
			 * handoff to dcp_poweron() that dcp_poweroff() does on
			 * other Type-C pipes: reset typec_iomfb_hpd_ready so
			 * resume waits for IOMFB's new VideoInterface/HPD
			 * before powering on and setting the mode, and mark the
			 * CRTC off before lowering HPD so the synthetic unplug
			 * does not drop the still-attached connector.
			 */
			if (!dcp_is_retained_external(dcp) && dcp_is_typec_output(dcp)) {
				reinit_completion(&dcp->typec_iomfb_hpd_ready);
				if (READ_ONCE(dcp->typec_cable_connected))
					WRITE_ONCE(dcp->typec_crtc_off, true);
			}
			ret = dcp_external_withdraw_dptx_locked(dcp);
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
	/* An idle pass that found this stop outstanding did not re-arm itself. */
	dcp_fabric_pmp_idle(dcp);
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

	KUNIT_STATIC_STUB_REDIRECT(dcp_external_disconnect, dcp, physical);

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

/* The end of a stopped retrain window (dcp_hotplug_retrain_allowed()). */
static void dcp_hotplug_retrain_retry_work(struct work_struct *work)
{
	struct apple_dcp *dcp = container_of(to_delayed_work(work), struct apple_dcp,
					     hotplug_retrain_retry_wq);
	struct apple_connector *connector = READ_ONCE(dcp->connector);

	if (connector && READ_ONCE(connector->connected))
		schedule_work(&connector->hotplug_wq);
}

static void dcp_typec_reconnect_work(struct work_struct *work)
{
	struct apple_dcp *dcp =
		container_of(to_delayed_work(work), struct apple_dcp,
			     typec_reconnect_wq);
	struct dcp_fabric_session session;
	u32 generation;
	unsigned int tries, limit;
	bool recovery;
	int ret;

	/*
	 * A crashed processor answers nothing: each call of a connect would run to its limit
	 * (five tries, a dozen seconds of them). Its port is left alone instead, once and said.
	 */
	if (READ_ONCE(dcp->crashed) && dcp->hw.external_processor) {
		dev_warn(dcp->dev, "Type-C DPTX connect skipped: the display processor has crashed; its port is left alone until a reboot\n");
		return;
	}

	/* A route following its CRTC hands the link over itself. */
	if (!READ_ONCE(dcp->typec_cable_connected) ||
	    READ_ONCE(dcp->typec_follow_retiring))
		return;

	scoped_guard(mutex, &dcp->hpd_mutex) {
		/* A newer request is queued; leave its deadline and budget alone. */
		if (delayed_work_pending(&dcp->typec_reconnect_wq))
			return;
		generation = dcp->typec_reconnect_generation;
		session = dcp->typec_reconnect_session;
		recovery = dcp->typec_reconnect_recovery;
	}

	if (dcp_typec_sessionless(dcp)) {
		ret = dcp_dptx_connect(dcp, 0);
	} else {
		/* Only the session this work was queued for may connect. */
		scoped_guard(mutex, &dcp->hpd_mutex) {
			if (!dcp_session_valid_locked(dcp, session, true))
				return;
		}
		ret = dcp_dptx_connect_raw(dcp, 0, NULL, &session, true, recovery, NULL);
		if (!ret)
			ret = dcp_dptx_connect_tile(dcp);
		if (dcp_t8132_ext_hw(dcp) && ret && ret != -ESTALE)
			dev_warn(dcp->dev, "DPTX connect for the DP tunnel failed: %d\n", ret);
		scoped_guard(mutex, &dcp->hpd_mutex) {
			if (!dcp_session_valid_locked(dcp, session, true))
				return;
		}
	}
	if (!ret)
		return;
	/* A display held for this link will not get ready. */
	if (READ_ONCE(dcp->external_error))
		dcp_announce_kick(dcp);

	/*
	 * A T8132 dcpext connects once per tunnel, on either firmware: what
	 * fails it (a binding replaced or revoked, a link that did not come,
	 * an earlier release still unanswered) is not changed by trying again.
	 * The tunnel's next request, the CRTC's power-on, or on firmware 27
	 * the event that ends what kept it (dcp_typec_resume_locked())
	 * connects again.
	 */
	limit = dcp_uses_t6020_tunnel_flow(dcp) || dcp_t8132_ext_hw(dcp) ?
		1 : DPTX_RECONNECT_RETRIES;
	scoped_guard(mutex, &dcp->hpd_mutex) {
		if (generation != dcp->typec_reconnect_generation)
			return;
		tries = ++dcp->typec_reconnect_tries;
		if (tries < limit) {
			mod_delayed_work(system_freezable_wq, &dcp->typec_reconnect_wq,
					 DPTX_RECONNECT_DELAY);
			return;
		}
	}

	dev_err(dcp->dev, "Type-C DPTX reconnect failed after %u attempts: %d\n",
		tries, ret);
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
	/* A refused unplug's release is not this display's to finish. */
	WRITE_ONCE(dcp->typec_unplug_pending, false);
	dcp_firmware_metadata_connection(dcp, dcp->typec_generation, true);
	dcp->typec_reconnect_recovery = false;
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
	       !READ_ONCE(dcp->ext_idle_paused) &&
	       READ_ONCE(dcp->typec_cable_connected) &&
	       !READ_ONCE(dcp->typec_crtc_off) &&
	       !READ_ONCE(dcp->typec_hpd_held) &&
	       !READ_ONCE(dcp->typec_follow_retiring) &&
	       connector && READ_ONCE(connector->connected);
}

/* DCP reported an unplug of a Type-C sink that still asserts HPD */
bool dcp_typec_relink(struct apple_dcp *dcp)
{
	unsigned long flags, now = jiffies;
	u64 generation;
	unsigned int delay_ms = 0;
	bool start, probe = false;
	u32 tries;

	if (!dcp_typec_relink_eligible(dcp))
		return false;

	generation = READ_ONCE(dcp->typec_generation);
	spin_lock_irqsave(&dcp->relink_lock, flags);
	start = dcp_relink_unplug(&dcp->relink, generation, now);
	if (start) {
		mod_delayed_work(system_freezable_wq, &dcp->typec_relink_wq, 0);
	} else if (!dcp_is_usb4_output(dcp)) {
		probe = dcp_relink_drop_schedule(&dcp->relink, generation, now,
						 &delay_ms);
		if (probe)
			mod_delayed_work(system_freezable_wq,
					 &dcp->typec_dropped_wq,
					 msecs_to_jiffies(delay_ms));
	}
	tries = dcp->relink.tries;
	spin_unlock_irqrestore(&dcp->relink_lock, flags);

	if (start)
		dev_info(dcp->dev,
			 "DCP dropped a sink that asserts HPD, relinking the Type-C sink (%u/%u)\n",
			 tries, DCP_RELINK_RETRIES);
	else if (probe)
		dev_info(dcp->dev,
			 "DCP dropped a Type-C sink with HPD high, probing recovery in %u ms\n",
			 delay_ms);
	return start;
}

/*
 * Recovery worker for a Type-C sink that DCP dropped long after link-up while
 * HPD stayed high (e.g. a DP KVM switched away and back). Reuses the IRQ_HPD
 * recovery path without emitting spurious hotplugs while the sink is absent.
 */
static void dcp_typec_dropped_work(struct work_struct *work)
{
	struct apple_dcp *dcp =
		container_of(to_delayed_work(work), struct apple_dcp,
			     typec_dropped_wq);
	unsigned long flags;
	unsigned int delay_ms = 0;
	u64 generation;
	bool run, again;

	scoped_guard(mutex, &dcp->hpd_mutex) {
		generation = dcp->typec_generation;
		spin_lock_irqsave(&dcp->relink_lock, flags);
		run = dcp->relink.probing && dcp->relink.dropped &&
		      dcp->relink.generation == generation &&
		      dcp->typec_cable_connected && dcp->typec_work_enabled &&
		      !dcp->ext_idle_paused && !dcp->typec_crtc_off &&
		      !dcp->typec_hpd_held && !dcp->typec_follow_retiring &&
		      dcp->typec_connector &&
		      !READ_ONCE(dcp->typec_connector->connected);
		spin_unlock_irqrestore(&dcp->relink_lock, flags);
	}
	if (!run)
		goto out;

	dcp_dptx_recover_irq(dcp);

out:
	spin_lock_irqsave(&dcp->relink_lock, flags);
	again = run && dcp_relink_probe_end(&dcp->relink, jiffies, &delay_ms);
	if (again) {
		mod_delayed_work(system_freezable_wq, &dcp->typec_dropped_wq,
				 msecs_to_jiffies(delay_ms));
	} else if (!run) {
		dcp->relink.probing = false;
		dcp->relink.probe_auto = false;
	}
	spin_unlock_irqrestore(&dcp->relink_lock, flags);
}

static void dcp_typec_cancel_dropped_probe_locked(struct apple_dcp *dcp)
{
	bool cancelled;

	lockdep_assert_held(&dcp->relink_lock);
	cancelled = cancel_delayed_work(&dcp->typec_dropped_wq);
	dcp_relink_probe_cancel(&dcp->relink, cancelled);
}

static void dcp_typec_cancel_dropped_probe(struct apple_dcp *dcp)
{
	unsigned long flags;

	spin_lock_irqsave(&dcp->relink_lock, flags);
	dcp_typec_cancel_dropped_probe_locked(dcp);
	spin_unlock_irqrestore(&dcp->relink_lock, flags);
}

static void dcp_typec_cancel_dropped_probe_sync(struct apple_dcp *dcp)
{
	unsigned long flags;

	dcp_typec_cancel_dropped_probe(dcp);
	if (cancel_delayed_work_sync(&dcp->typec_dropped_wq)) {
		spin_lock_irqsave(&dcp->relink_lock, flags);
		if (!work_busy(&dcp->typec_dropped_wq.work))
			dcp_relink_probe_cancel(&dcp->relink, true);
		spin_unlock_irqrestore(&dcp->relink_lock, flags);
	}
}

/*
 * Called from forced DRM connector detection while disconnected: if DCP
 * dropped a native Type-C sink whose cable HPD stayed high, queue an
 * asynchronous recovery probe without blocking under DRM modeset locks.
 */
void dcp_typec_probe_dropped(struct apple_connector *connector)
{
	struct platform_device *pdev = READ_ONCE(connector->dcp);
	struct apple_dcp *dcp;
	unsigned long flags;
	bool queue;

	if (!pdev)
		return;
	dcp = platform_get_drvdata(pdev);
	if (!dcp || dcp->fw_compat == DCP_FIRMWARE_H17P ||
	    dcp->external_native || !dcp_is_typec_output(dcp) ||
	    dcp_is_usb4_output(dcp) || dcp_is_retained_external(dcp) ||
	    !dcp->typec_connector)
		return;
	if (!READ_ONCE(dcp->typec_work_enabled) ||
	    READ_ONCE(dcp->ext_idle_paused) ||
	    !READ_ONCE(dcp->typec_cable_connected) ||
	    READ_ONCE(dcp->typec_crtc_off) ||
	    READ_ONCE(dcp->typec_hpd_held) ||
	    READ_ONCE(dcp->typec_follow_retiring) ||
	    READ_ONCE(connector->connected))
		return;

	spin_lock_irqsave(&dcp->relink_lock, flags);
	queue = dcp_relink_probe(&dcp->relink, READ_ONCE(dcp->typec_generation),
				 jiffies);
	if (queue)
		mod_delayed_work(system_freezable_wq, &dcp->typec_dropped_wq, 0);
	spin_unlock_irqrestore(&dcp->relink_lock, flags);

	if (queue)
		dev_info(dcp->dev,
			 "Forced detect on dropped Type-C sink with HPD high, probing recovery\n");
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

VISIBLE_IF_KUNIT void disconnected_hpd_event(struct apple_connector *con)
{
	struct platform_device *pdev;

	if (!con)
		return;

	pdev = READ_ONCE(con->dcp);
	if (pdev) {
		struct apple_dcp *dcp = platform_get_drvdata(pdev);

		/*
		 * Userspace can disable the CRTC from the hotplug notification
		 * below before the firmware finishes tearing down the link and
		 * reports cb_hotplug(0). Invalidate the mode now so the CRTC
		 * power-off leaves the unplugged pipe to the firmware instead
		 * of submitting a clear swap that gets swallowed.
		 */
		dcp_mode_invalidate(&dcp->mode_state);
		WRITE_ONCE(dcp->ext_backlight, false);
		/* Nothing else reports an HDMI unplug to the firmware metadata. */
		if (dcp_sink_metadata(dcp))
			dcp_desktop_metadata_new_sink(dcp);
	}

	/* May run with DRM modeset locks held; defer property/cache cleanup. */
	WRITE_ONCE(con->connected, false);
	if (pdev)
		dcp_fabric_pmp_idle(platform_get_drvdata(pdev));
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

/*
 * The display of a T8132 dcpext on firmware 27 whose Thunderbolt DP tunnel
 * is gone: its provider has revoked the binding (dcp_tb_tunnel_withdrawn())
 * and the fabric is retiring the route.
 */
static bool dcp_t8132_tunnel_gone(struct apple_dcp *dcp, u32 port)
{
	return dcp_t8132_ext_hw(dcp) && !dcp_is_t8132_ext(dcp) && dcp->dptx_tunnel &&
	       dcp_tb_tunnel_withdrawn(dcp, port);
}

static int dcp_dptx_release_locked(struct apple_dcp *dcp, u32 port)
{
	int ret;

	lockdep_assert_held(&dcp->hpd_mutex);
	if (dcp->external || (!port && dcp_is_v27_external(dcp)))
		smp_store_release(&dcp->external_link_ready, false);
	if (dptx_service_available(&dcp->dptxport[port]) &&
	    (dcp->dptxport[port].connected || dcp->dptxport[port].release_owed)) {
		/* Firmware 27: followed past a timeout (dcp_t8132_settle_locked()). */
		struct afk_ticket *ticket = dcp_t8132_fw27(dcp) && !port ?
					    &dcp->t8132_release : NULL;
		/*
		 * A release owed is of a display no longer wanted: one a
		 * failed connect requested, or one whose release the firmware
		 * refused. It is that display's, whichever tunnel is bound now.
		 */
		bool owed = dcp->dptxport[port].release_owed;
		/*
		 * A T8132 dcpext's DRM swaps stop with the route, before
		 * the release, which can take the firmware a while to answer.
		 */
		if (dcp_is_t8132_ext(dcp))
			iomfb_m4_external_link_gone(dcp);
		ret = dptxport_release_display_ticket(dcp->dptxport[port].service, ticket);
		/*
		 * A T8132 dcpext's display is released even if the
		 * firmware refuses or has not answered in time: the route of a
		 * tunnel that is gone must not stay owned, or the next tunnel's
		 * setup fails on the same release. A timed-out call stays as an
		 * orphan until the firmware answers it; until then the
		 * firmware's Activate/Deactivate are not acted on, and the next
		 * connect waits for it (dcp_t8132_wait_teardown_answers()).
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
		} else if (ret == -ETIMEDOUT &&
			   ((ticket && owed) || dcp_t8132_tunnel_gone(dcp, port))) {
			/*
			 * Firmware 27: the firmware has the release of a
			 * display whose tunnel is gone, or a release owed, and
			 * has not answered it in time. The host's side ends
			 * here, so that the route goes back to the fabric and
			 * the next tunnel is not refused on it, but the DPTX
			 * port is held until the firmware answers
			 * (dcp_t8132_port_held_locked()): its transport keeps
			 * the call's slot for that answer, the link callbacks
			 * the firmware makes for the release meanwhile are not
			 * acted on (dcp_t8132_late_release()), and no connect
			 * uses the port nor sends the release again. An owed
			 * release holds also once a replacement tunnel is bound,
			 * whose connect sends it (dcp_dptx_connect_raw()), and
			 * after a failed connect on a live link. Any other
			 * failure, a release not sent or refused, or the release
			 * of a display connected on a live link, is returned as
			 * on every other path.
			 */
			dcp_t8132_dptx_teardown_log(dcp, port, "release_display", ret);
			WRITE_ONCE(dcp->t8132_release_late, true);
			dev_info(dcp->dev, "DPTX port %u: the release of a display no longer wanted is answered late: port held until then\n",
				 port);
			ret = 0;
		}
		/*
		 * A timed-out release leaves the port held; the next connect
		 * releases it again, except where a firmware-27 ticket or
		 * release_owed already follows the release.
		 */
		dcp->dptxport[port].release_timed_out =
			ret == -ETIMEDOUT && !ticket && !owed;
		if (ret)
			return ret;
		dcp->dptxport[port].connected = false;
		dcp->dptxport[port].release_owed = false;
		/* An answer may have come already. */
		dcp_t8132_settle_locked(dcp);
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

	if (dcp_is_retained_external(dcp)) {
		ret = dcp_external_disconnect(dcp, false);
		dcp_fabric_pmp_idle(dcp);
		return ret;
	}
	/* Release the caller's RemotePort service, not the downstream DFP port. */
	dev_info(dcp->dev, "%s(port=%d)\n", __func__, port);

	mutex_lock(&dcp->hpd_mutex);
	ret = dcp_dptx_release_locked(dcp, port);
	if (!ret)
		WRITE_ONCE(dcp->dptxport[port].tile_hint, false);
	mutex_unlock(&dcp->hpd_mutex);
	if (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP && !port)
		dcp_peer_release_26_6(dcp);
	dcp_fabric_pmp_idle(dcp);

	return ret;
}

/*
 * @dropped: only connect the attachment of this generation that a sink IRQ
 * dropped (dcp_sink_irq_kept_locked()), checked as the display is attached.
 */
static int __dcp_dptx_connect_oob(struct apple_dcp *dcp, u32 port, const u64 *dropped)
{
	int ret;

	ret = dcp_ext_idle_wake(dcp);
	if (ret)
		return ret;

	if (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP && !dcp_is_typec_output(dcp))
		return dcp_desktop_dptx_connect(dcp, port);


	if (dcp_is_retained_external(dcp)) {
		bool new_cable;

		if (dropped) {
			guard(mutex)(&dcp->hpd_mutex);
			if (!dcp_sink_irq_kept_locked(dcp, *dropped))
				return 0;
		}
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
		dcp_typec_cancel_dropped_probe_sync(dcp);
		guard(mutex)(&dcp->hpd_mutex);
		if (dropped && !dcp_sink_irq_kept_locked(dcp, *dropped))
			return 0;
		dcp_typec_attach_locked(dcp);
		scoped_guard(spinlock_irqsave, &dcp->relink_lock) {
			dcp_typec_cancel_dropped_probe_locked(dcp);
			dcp_relink_attach(&dcp->relink, dcp->typec_generation);
		}
	}

	return dcp_dptx_connect_attached(dcp, port);
}

int dcp_dptx_connect_oob(struct platform_device *pdev, u32 port)
{
	return __dcp_dptx_connect_oob(platform_get_drvdata(pdev), port, NULL);
}

/*
 * DPMS turns a Type-C output's CRTC off (dcp_poweroff()). Under hpd_mutex:
 * a connect of the reconnect work that must not wake the CRTC checks it
 * there before each DPTX call, and one that raised HPD already is released
 * by the power-off. A connect waiting for late teardown answers
 * (dcp_t8132_wait_teardown_answers()) is woken to see it.
 */
static void dcp_typec_crtc_turned_off(struct apple_dcp *dcp)
{
	scoped_guard(mutex, &dcp->hpd_mutex) {
		if (dcp->typec_cable_connected)
			WRITE_ONCE(dcp->typec_crtc_off, true);
	}
	if (dcp->dptxep)
		afk_late_replies_wake(dcp->dptxep);
}

/*
 * Firmware 27: a T8132 dcpext's display attached while its connect could
 * not run (its port held for an earlier release, its DPTX service not
 * published yet) or failed: connect it from the reconnect work, for the
 * session attached now. Called on the event that ended what kept it: the
 * firmware's answer to the release, the service's publication, the
 * tunnel's repeated request (dcp_t8132_port_work()). A CRTC turned off is
 * not woken: dcp_poweron() connects it.
 */
static void dcp_typec_resume_locked(struct apple_dcp *dcp)
{
	lockdep_assert_held(&dcp->hpd_mutex);
	if (!dcp_t8132_fw27(dcp) || !dcp->typec_work_enabled ||
	    !dcp->typec_cable_connected || READ_ONCE(dcp->typec_crtc_off) ||
	    dcp->dptxport[0].connected ||
	    delayed_work_pending(&dcp->typec_reconnect_wq))
		return;
	dcp->typec_reconnect_recovery = true;
	dcp_queue_typec_reconnect_locked(dcp, 0);
}

/*
 * Firmware 27: the firmware answered a timed-out DPTX call (queued by the
 * transport, see afk_recv_handle_reply()), published the DPTX service
 * (dptxport_init()), or the tunnel's provider repeated its request for the
 * tunnel attached (dcp_typec_attach_repeated()). A held port whose release
 * is answered is freed (dcp_t8132_settle_locked()), and a display attached
 * meanwhile is connected; a release refused goes out first.
 */
static void dcp_t8132_port_work(struct work_struct *work)
{
	struct apple_dcp *dcp = container_of(work, struct apple_dcp, t8132_port_work);

	guard(mutex)(&dcp->hpd_mutex);
	if (!dcp->typec_work_enabled)
		return;
	dcp_t8132_settle_locked(dcp);
	if (!dcp_t8132_port_held_locked(dcp))
		dcp_typec_resume_locked(dcp);
}

/* A display processor's DPTX service was published, or a tunnel's request repeated. */
void dcp_typec_attach_repeated(struct apple_dcp *dcp)
{
	if (dcp_t8132_fw27(dcp))
		schedule_work(&dcp->t8132_port_work);
}

/**
 * dcp_typec_attach_deferred - start a Type-C attachment, connect from the work
 * @dcp: a pipeline just routed to a display
 *
 * As dcp_dptx_connect_oob() for a Type-C output, but the link is connected
 * by the Type-C reconnect work for the session started here: the caller
 * holds the fabric lock, and the connect waits for the firmware's link
 * configuration. A Thunderbolt DP tunnel's provider waits for the fabric
 * call too, and could not act on the dock's next request for the tunnel
 * meanwhile.
 */
void dcp_typec_attach_deferred(struct apple_dcp *dcp)
{
	/* A display again, as in dcp_dptx_connect_oob(). */
	WRITE_ONCE(dcp->sleep_v27_torn, false);
	cancel_delayed_work_sync(&dcp->placeholder_edid_wq);
	guard(mutex)(&dcp->hpd_mutex);
	dcp_typec_attach_locked(dcp);
	scoped_guard(spinlock_irqsave, &dcp->relink_lock) {
		dcp_typec_cancel_dropped_probe_locked(dcp);
		dcp_relink_attach(&dcp->relink, dcp->typec_generation);
	}
	/*
	 * The session started here is the one the work connects, unless the
	 * CRTC is turned off before (dcp_poweroff()): dcp_poweron() connects
	 * it then.
	 */
	dcp->typec_reconnect_recovery = true;
	dcp_queue_typec_reconnect_locked(dcp, 0);
}

/*
 * @unplugged: the display is gone, not only its link: the caller does not
 * connect it again.
 */
static int dcp_dptx_drop_oob(struct platform_device *pdev, u32 port, bool unplugged)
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
			/* Presents begun before this are the going display's. */
			WRITE_ONCE(dcp->typec_unplugs, dcp->typec_unplugs + 1);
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
		/*
		 * A connect of the revoked session in the reconnect work ends
		 * its waits at once: the link wait (on a tunnel, whose link
		 * comes from nothing else) and the wait for an earlier
		 * release's answers. Each finds its session revoked.
		 */
		if (dcp->dptx_tunnel)
			complete(&dcp->dptxport[0].linkcfg_completion);
		if (dcp->dptxep)
			afk_late_replies_wake(dcp->dptxep);
		cancel_delayed_work_sync(&dcp->typec_reconnect_wq);
		cancel_delayed_work_sync(&dcp->placeholder_edid_wq);
		dcp_typec_cancel_dropped_probe_sync(dcp);
		/* A present the firmware took for the display that goes. */
		iomfb_present_lost(dcp, false);
		dcp_fabric_pmp_idle(dcp);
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

	/*
	 * Userspace has been told. Without a DRM master to act on it, make
	 * sure the CRTC comes back, or the next port routed to this pipeline
	 * is rejected by the atomic helper's clone check and stays dark; a
	 * master's commit takes it instead (apple_connector_release_crtc()).
	 * A display that stays attached keeps its CRTC: its next link replays
	 * the mode.
	 */
	if (unplugged && dcp->connector)
		apple_connector_queue_release_crtc(dcp->connector);

	if (dcp->avep)
		av_service_disconnect(dcp);

	/*
	 * A T8132 dcpext, as desktop 26.x compact DPTX does, still releases the
	 * display when the firmware refuses its HPD low: a refusal must not keep
	 * a released tunnel's route. It lowers only the HPD its connect raised.
	 */
	if (dcp_is_t8132_ext(dcp)) {
		dcp_t8132_hpd_low(dcp, port);
	} else {
		struct apple_epic_service *service = NULL;

		/*
		 * The port's service and link as one snapshot, but not held
		 * over the firmware call: IOMFB callbacks take hpd_mutex.
		 */
		scoped_guard(mutex, &dcp->hpd_mutex) {
			if (dptx_service_available(&dcp->dptxport[port]) &&
			    dcp->dptxport[port].connected)
				service = dcp->dptxport[port].service;
		}
		/*
		 * Refused: the link stays held, and the caller keeps the route
		 * until a later drop is acknowledged (dcp_fabric_finish_unplug()).
		 */
		if (service) {
			ret = dptxport_set_hpd(service, false);
			/* An unanswered HPD low on a gone tunnel still needs release. */
			if (ret == -ETIMEDOUT && dcp_t8132_tunnel_gone(dcp, port))
				dcp_t8132_dptx_teardown_log(dcp, port, "set_hpd(0)", ret);
			else if (ret)
				goto out;
		}
	}

	ret = dcp_dptx_disconnect(dcp, port);
	/* The firmware shuts a desktop external pipe down with its display. */
	if (!dcp->main_display) {
		if (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP)
			dcp->desktop->ext_pipe_off = true;
		else if (dcp->fw_compat == DCP_FIRMWARE_V_27_0 && dcp->desktop_external)
			WRITE_ONCE(dcp->ext272_pipe_off, true);
	}
out:
	/*
	 * Only a refused unplug leaves a release for the route to finish, not
	 * a relink's own drop, whose display is reattached.
	 */
	if (dcp_is_typec_output(dcp)) {
		guard(mutex)(&dcp->hpd_mutex);
		WRITE_ONCE(dcp->typec_unplug_pending,
			   dcp_fabric_unplug_pending(dcp->typec_unplug_pending,
						     unplugged, ret));
	}
	return ret;
}

/* Drop the link of a display that is, or may be, still attached. */
int dcp_dptx_disconnect_oob(struct platform_device *pdev, u32 port)
{
	KUNIT_STATIC_STUB_REDIRECT(dcp_dptx_disconnect_oob, pdev, port);
	return dcp_dptx_drop_oob(pdev, port, false);
}

/* The display was unplugged, or lost its pipeline with no other to take it. */
int dcp_dptx_unplug_oob(struct platform_device *pdev, u32 port)
{
	return dcp_dptx_drop_oob(pdev, port, true);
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
	if (!dcp->typec_work_enabled || dcp->ext_idle_paused || READ_ONCE(dcp->crashed) ||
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
	if (dcp->fw_compat != DCP_FIRMWARE_H17P) {
		scoped_guard(spinlock_irqsave, &dcp->relink_lock)
			dcp_relink_probe_reattach(&dcp->relink,
						  dcp->typec_generation);
	}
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
	return dcp_dptx_connect_raw(dcp, 0, NULL, checked, true, true, NULL);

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
	dcp_typec_cancel_dropped_probe(dcp);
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
 * Whether @pdev's firmware interface may keep presenting a cached copy of the
 * last swapped frame instead of scanning out the framebuffer (the M4 IOMFB
 * backend's idle cache, see iomfb_m4_idle_cache_work(), or firmware 27
 * static-frame idle caching, see dcp_v27_idle_cache_supported()). Drawing
 * into the scanout buffer without a swap is then not seen until the next
 * swap. The other interfaces scan the buffer out, so such drawing shows as
 * it is made.
 */
bool dcp_caches_scanout(struct platform_device *pdev)
{
	struct apple_dcp *dcp = pdev ? platform_get_drvdata(pdev) : NULL;

	return dcp && (iomfb_is_m4(dcp) || dcp_v27_idle_cache_supported(dcp));
}

/*
 * Whether @pdev's internal panel can show PQ content as EDR: the panel has
 * EDR headroom (the ADT's EDRPotentialHeadroom, see dcp_panel_read_adt()),
 * and the firmware interface is one whose swaps carry EDR, which the driver
 * implements for firmware 13.5, desktop 26.x and firmware 27
 * (dcp_panel_edr_supported()).
 */
bool dcp_panel_edr(struct platform_device *pdev)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);

	return dcp_fw_swap_has_edr(dcp) && dcp_has_panel(dcp) &&
	       dcp->panel.edr_ceiling;
}

/* External connectors driven by iomfb_template support full colour selection. */
bool dcp_ext_color_props_supported(struct platform_device *pdev)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);

	return !dcp_is_ext26(dcp) && !dcp_fw_compat_is_14_7(pdev);
}

bool dcp_pdev_scaling_supported(struct platform_device *pdev)
{
	struct apple_dcp *dcp = pdev ? platform_get_drvdata(pdev) : NULL;

	return dcp_scaling_supported(dcp);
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
 * A native 14.7 external pipe has no board record, so the colour matrix is never
 * sent on it (dcp_v14_ctm_locked()), and it scans out 8-bit RGB in the
 * catalog's SDR color mode only: the requested colorimetry is not sent
 * either, and dcp_crtc_check_hdr() refuses PQ.
 */
bool dcp_v14_7_is_external(struct platform_device *pdev)
{
	return dcp_is_v14_7_external(platform_get_drvdata(pdev));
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

static int dcp_dpavctrl_service_prepare(struct apple_epic_service *service,
					const char *name, const char *class,
					s64 unit)
{
	/* Interface 7 is opened only once the AV controllers are. */
	if ((service->channel & 7) == 7)
		service->defer_start = true;
	return 0;
}

static void dcp_dpavctrl_service_init(struct apple_epic_service *service,
				      const char *name, const char *class,
				      s64 unit)
{
	struct apple_dcp *dcp = service->ep->dcp;
	struct dcp_desktop_state *d = dcp->desktop;
	const char *service_class = class ?: name;

	if (service_class && strstr(service_class, "dcpav-controller-epic"))
		d->dpavctrl_av_controller[!!(service->channel & BIT(2))] = service;

	if ((service->channel & 7) == 7)
		d->dpavctrl_late_service = service;

	/*
	 * The internal processor announces only the AV controller on
	 * interface 5 and the deferred DP controller on interface 7, with a
	 * panel or without one (the J575c).
	 */
	if (!dcp_desktop_external(dcp)) {
		if (d->dpavctrl_av_controller[1] && d->dpavctrl_late_service)
			complete_all(&d->dpavctrl_ready);
	} else if (service->ep->num_channels >= 4) {
		complete_all(&d->dpavctrl_ready);
	}
}

static const struct apple_epic_service_ops dcp_dpavctrl_ops[] = {
	{
		.name = "AppleDCPDPTXController",
		.prepare = dcp_dpavctrl_service_prepare,
		.init = dcp_dpavctrl_service_init,
	},
	{
		.name = "dcpav-controller-epic",
		.prepare = dcp_dpavctrl_service_prepare,
		.init = dcp_dpavctrl_service_init,
	},
	{
		.name = "dcpdp-controller-epic",
		.prepare = dcp_dpavctrl_service_prepare,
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

/*
 * The link step of an external processor's start: a Type-C route powers the
 * PHY and selects the crossbar when it is claimed; until then there is no
 * link to bring up.
 *
 * The HDMI output's connect waits up to DPTX_CONNECT_TIMEOUT for a link
 * configuration, which without a sink never comes: with HPD low, leave the
 * connect to dcp_enable_dp2hdmi_hpd() once the processor is up and to the HPD
 * interrupt, so the start does not hold the display driver back by that wait.
 */
static void dcp_start_desktop_ext_link(struct apple_dcp *dcp)
{
	int ret;

	if (!dptx_service_available(&dcp->dptxport[0]) ||
	    !(dcp->fixed_phy || dcp->active_typec_route))
		return;
	if (!dcp->active_typec_route && dcp->hdmi_hpd &&
	    !gpiod_get_value_cansleep(dcp->hdmi_hpd)) {
		dev_dbg(dcp->dev, "no HDMI sink at startup: no DPTX link yet\n");
		return;
	}
	ret = dcp_dptx_connect(dcp, 0);
	if (ret)
		dev_info(dcp->dev, "no DPTX link at startup: %d\n", ret);
}

/*
 * Resume from disk: the restart work connects the link itself, once this
 * processor's DRM entry points are open again and the other external
 * processors run (see dcp_hib_ext_restore()).
 */
static bool dcp_hib_link_deferred(struct apple_dcp *dcp)
{
	return IS_ENABLED(CONFIG_HIBERNATION) &&
	       READ_ONCE(dcp->hib_phase) == DCP_HIB_RESTARTING;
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

	if (!dptx_ret && !dcp_hib_link_deferred(dcp))
		dcp_start_desktop_ext_link(dcp);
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
	    !dcp_has_external_output(dcp) || dcp->hw.dptx_endpoint)
		return;
	if (!apple_rtkit_has_endpoint(dcp->rtk, DPTX_CONTROLLER_ENDPOINT) ||
	    !apple_rtkit_has_endpoint(dcp->rtk, DPTX_ENDPOINT))
		return;
	dcp->hw.dptx_endpoint = DPTX_ENDPOINT;
	dcp->hw.dptx_controller = true;
	dev_dbg(dcp->dev, "firmware 27: DPTX controller on %#x, ports on %#x (advertised)\n",
		 DPTX_CONTROLLER_ENDPOINT, DPTX_ENDPOINT);
}

/*
 * A boot stage that handed this DCP over running (dcp-live-v1) left the port's
 * display up on a link it trained. Release it, so that the next connect trains
 * the link and reads the sink again: until then the firmware only has its
 * default modes and no EDID. Its HPD goes low as well; dcp_dptx_connect()
 * raises it again, so that the firmware sees the display plugged.
 */
static void dcp_release_adopted_dptx(struct apple_dcp *dcp)
{
	int ret;

	ret = dptxport_set_hpd(dcp->dptxport[0].service, false);
	if (!ret)
		ret = dptxport_release_display(dcp->dptxport[0].service);
	if (ret)
		dev_warn(dcp->dev, "adopted DPTX display not released: %d\n", ret);
}

/*
 * Whether that release runs right after iomfb_start_rtkit(). A Type-C output
 * (a USB-C connector in the device tree, or a Type-C route already bound)
 * releases right after iomfb_start_rtkit(): released before, the firmware
 * never sees the disconnect over IOMFB, and on the next Type-C connect it
 * trains the link and reads the sink but never sends the connect hotplug.
 *
 * A fixed HDMI or DisplayPort output defers the release until IOMFB has
 * finished booting (dcp->active, in dcp_enable_dp2hdmi_hpd() right before
 * dcp_fixed_hdmi_reconnect()): releasing before iomfb_start_rtkit() hides the
 * disconnect from IOMFB so the next connect gets no hotplug, while releasing
 * mid-boot right after iomfb_start_rtkit() races IOMFB startup and can leave
 * the boot scanout unretired.
 */
static bool dcp_adopted_release_after_iomfb(struct apple_dcp *dcp)
{
	return dcp_is_typec_output(dcp);
}

/*
 * The lid switch, for the internal pipe that also has a Type-C route
 * (dcp->clamshell, J613; one per machine). The driver tells the
 * panel's firmware the lid state and powers the panel off while the lid is
 * closed (iomfb_v14_7_set_lid()).
 *
 * A closed lid is a panel that is not there: its connector reads
 * disconnected until the lid opens (clamshell_panel_away), from boot on if
 * the lid is closed then, so that no compositor lights a panel nobody sees.
 * That is also what keeps the firmware alive: once told the lid is closed it
 * takes the pipe for a second external display at power-on and swallows
 * every panel frame, which then never completes.
 *
 * With the lid closed and the panel and its CRTC off the pipe is free for
 * the display on its Type-C route (dcp->clamshell_free), and ranked before
 * dcpext then: the compositor gives that display the pipe's one CRTC, the
 * lowest free one (see dcp_typec_pipeline_changed()). When the lid
 * opens, that display lets go of the pipe first, then IOMFB is told, and
 * the pipe is handed back to the panel (DCP_HANDBACK_*).
 */
static DEFINE_MUTEX(dcp_lid_lock);
static struct apple_dcp *dcp_lid_dcp;	/* dcp_lid_lock; the handler is registered */
static atomic_t dcp_lid_closed = ATOMIC_INIT(-1);	/* -1: no lid switch yet */

/*
 * Handing the pipe back to its panel as the lid opens, in the order a
 * compositor needs. A compositor pairs a connector that comes up with the
 * lowest free CRTC it can use, keeps that pairing, and learns of a change
 * only when it probes the connector. So nothing here goes by time:
 *
 * - DCP_HANDBACK_LEAVING: the display the pipe drove let go of it. The
 *   panel's connector stays disconnected until a probe has reported that
 *   display's connector disconnected and its CRTC is off, that is, until
 *   the compositor has let go of the panel's only CRTC.
 * - DCP_HANDBACK_PANEL: the panel's connector is connected again, or about
 *   to be. Until a probe has reported that, no display on a port this pipe
 *   has a route to takes another pipeline (dcp_typec_handback_done()):
 *   coming up before the panel, it would be paired with the panel's CRTC.
 *
 * Before a compositor has started nothing is paired, and nothing waits.
 */
enum {
	DCP_HANDBACK_NONE,
	DCP_HANDBACK_LEAVING,
	DCP_HANDBACK_PANEL,
};

bool dcp_clamshell_handback(struct apple_dcp *dcp)
{
	return atomic_read(&dcp->clamshell_handback) != DCP_HANDBACK_NONE;
}

/* Does a DRM client's probe reach @connector's detection? Not one forced on or off. */
static bool dcp_clamshell_probes(const struct apple_connector *connector)
{
	return connector && connector->base.force == DRM_FORCE_UNSPECIFIED;
}

/* The panel's connector reads disconnected until the lid opens. */
static void dcp_clamshell_panel_away(struct apple_dcp *dcp)
{
	struct apple_connector *panel = dcp->fixed_connector;

	if (!panel || !READ_ONCE(panel->connected))
		return;
	WRITE_ONCE(dcp->clamshell_panel_away, true);
	WRITE_ONCE(panel->connected, false);
	dcp_queue_hotplug(panel);
	dev_info(dcp->dev, "lid closed: %s disconnected until the lid opens\n",
		 panel->base.name);
}

/*
 * From the fabric, before the display on @connector lets go of the pipe for
 * the panel: a compositor that was told of it pairs it with the pipe's CRTC.
 */
void dcp_clamshell_leaving(struct apple_dcp *dcp, struct apple_connector *connector)
{
	if (!dcp_clamshell_probes(connector) ||
	    connector->base.status != connector_status_connected ||
	    atomic_read(&dcp->clamshell_handback) != DCP_HANDBACK_PANEL)
		return;
	WRITE_ONCE(dcp->clamshell_leaving, connector);
	atomic_set(&dcp->clamshell_handback, DCP_HANDBACK_LEAVING);
}

/*
 * A DRM client probed @connector (forced detection) and was told @connected:
 * what the steps of the hand-back wait for.
 *
 * dcp_lid_dcp is read without dcp_lid_lock here, and the work is queued after
 * that. The unbind needs no more than cancel_work_sync() against this: the
 * DRM device is unplugged and shut down (apple_drm_uninit()), or unregistered
 * on a failed bind, before the components unbind, so no probe is in flight.
 */
void dcp_clamshell_probed(struct apple_connector *connector, bool connected)
{
	struct apple_dcp *dcp = READ_ONCE(dcp_lid_dcp);

	if (!dcp)
		return;
	if (!connected) {
		if (cmpxchg(&dcp->clamshell_leaving, connector, NULL) == connector)
			queue_work(system_freezable_wq, &dcp->clamshell_panel_work);
	} else if (connector == dcp->fixed_connector &&
		   atomic_cmpxchg(&dcp->clamshell_handback, DCP_HANDBACK_PANEL,
				  DCP_HANDBACK_NONE) == DCP_HANDBACK_PANEL) {
		queue_work(system_freezable_wq, &dcp->clamshell_handback_work);
	}
}

static void dcp_lid_work_fn(struct work_struct *work)
{
	int closed = atomic_read(&dcp_lid_closed);
	struct apple_dcp *dcp;
	bool waited, free;

	guard(mutex)(&dcp_lid_lock);
	dcp = dcp_lid_dcp;
	if (!dcp || closed < 0)
		return;
	if (closed) {
		/* The pipe is not handed back after all. */
		waited = atomic_xchg(&dcp->clamshell_handback, DCP_HANDBACK_NONE) !=
			 DCP_HANDBACK_NONE;
		WRITE_ONCE(dcp->clamshell_leaving, NULL);
	} else {
		waited = false;
		/* Not anew while one runs: the panel's power changes queue this too. */
		if (READ_ONCE(dcp->clamshell_panel_away) && dcp_typec_compositor(dcp) &&
		    dcp_clamshell_probes(dcp->fixed_connector))
			atomic_cmpxchg(&dcp->clamshell_handback, DCP_HANDBACK_NONE,
				       DCP_HANDBACK_PANEL);
		if (READ_ONCE(dcp->clamshell_free)) {
			WRITE_ONCE(dcp->clamshell_free, false);
			dcp_typec_pipeline_changed(dcp);
		}
	}
	iomfb_v14_7_set_lid(dcp, closed);
	if (closed) {
		dcp_clamshell_panel_away(dcp);
	} else if (!iomfb_v14_7_lid_open(dcp)) {
		/* The firmware did not take the lid open: no panel comes back to wait for. */
		waited = atomic_xchg(&dcp->clamshell_handback, DCP_HANDBACK_NONE) !=
			 DCP_HANDBACK_NONE;
		WRITE_ONCE(dcp->clamshell_leaving, NULL);
	}
	free = closed && iomfb_v14_7_clamshell_panel_off(dcp);
	if (free != READ_ONCE(dcp->clamshell_free)) {
		WRITE_ONCE(dcp->clamshell_free, free);
		dcp_typec_pipeline_changed(dcp);
	}
	if (waited)
		dcp_typec_handback_done(dcp);
	if (!closed && READ_ONCE(dcp->clamshell_panel_away))
		queue_work(system_freezable_wq, &dcp->clamshell_panel_work);
}

/*
 * Freezable: a lid change seen while the system resumes (opening the lid
 * wakes it) is applied once the DRM device has restored its state. Applied
 * before, it hands the internal pipe back to the panel under the restore
 * commit, which then fails for every CRTC.
 */
static DECLARE_WORK(dcp_lid_work, dcp_lid_work_fn);

/* The panel was powered off or on: the pipe may be free, or not. */
void dcp_clamshell_changed(struct apple_dcp *dcp)
{
	queue_work(system_freezable_wq, &dcp_lid_work);
}

/*
 * The route took a display, with the lid closed and the panel off (from the
 * fabric, under its lock): the pipe drives that display now.
 */
void dcp_clamshell_attached(struct apple_dcp *dcp, struct device_node *connector_np)
{
	const char *label = NULL;

	iomfb_v14_7_typec_attach(dcp);
	of_property_read_string(connector_np, "label", &label);
	dev_info(dcp->dev, "lid closed, panel off: the internal pipe drives the display on %s\n",
		 label ?: "a USB-C port");
	/* already disconnected with the lid closed; makes sure */
	dcp_clamshell_panel_away(dcp);
}

/* The panel's connector is connected again, if the lid is open and the pipe its. */
static void dcp_clamshell_panel_work(struct work_struct *work)
{
	struct apple_dcp *dcp = container_of(work, struct apple_dcp, clamshell_panel_work);
	struct apple_connector *panel = dcp->fixed_connector;

	guard(mutex)(&dcp_lid_lock);
	if (dcp_lid_dcp != dcp || atomic_read(&dcp_lid_closed) != 0)
		return;
	/* Only once the display let go and IOMFB heard the lid open. */
	if (!panel || !READ_ONCE(dcp->clamshell_panel_away) ||
	    READ_ONCE(dcp->active_typec_route) || !iomfb_v14_7_lid_open(dcp))
		return;
	/* And once the compositor let go of that display's CRTC. */
	if (atomic_read(&dcp->clamshell_handback) == DCP_HANDBACK_LEAVING) {
		if (READ_ONCE(dcp->clamshell_leaving) || READ_ONCE(dcp->clamshell_crtc_on))
			return;
		atomic_set(&dcp->clamshell_handback, DCP_HANDBACK_PANEL);
	}
	WRITE_ONCE(dcp->clamshell_panel_away, false);
	WRITE_ONCE(panel->connected, true);
	dcp_queue_hotplug(panel);
	dev_info(dcp->dev, "lid open: %s connected again\n", panel->base.name);
}

/*
 * The pipe's one CRTC goes on or off, whatever the pipe does with it. Off: a
 * Type-C display's hold on the panel's CRTC is over, the panel can come back.
 */
static void dcp_clamshell_crtc(struct apple_dcp *dcp, bool on)
{
	if (!dcp->clamshell)
		return;
	WRITE_ONCE(dcp->clamshell_crtc_on, on);
	if (!on && READ_ONCE(dcp->clamshell_panel_away))
		queue_work(system_freezable_wq, &dcp->clamshell_panel_work);
}

/* A compositor was told that the panel is back: its CRTC is the panel's. */
static void dcp_clamshell_handback_work(struct work_struct *work)
{
	struct apple_dcp *dcp = container_of(work, struct apple_dcp, clamshell_handback_work);

	dcp_typec_handback_done(dcp);
}

/*
 * The handler takes every SW_LID switch that has a parent device, and
 * dcp_lid_closed holds what the last one said: a second switch would
 * overwrite the first, and one that goes away leaves its state behind. That
 * fits these machines, whose only lid switch is the SMC's.
 */
static void dcp_lid_event(struct input_handle *handle, unsigned int type,
			  unsigned int code, int value)
{
	if (type != EV_SW || code != SW_LID)
		return;
	atomic_set(&dcp_lid_closed, !!value);
	queue_work(system_freezable_wq, &dcp_lid_work);
}

static int dcp_lid_connect(struct input_handler *handler, struct input_dev *dev,
			   const struct input_device_id *id)
{
	struct input_handle *handle;
	int ret;

	/* A switch made from user space (uinput) has no parent: not the lid. */
	if (!dev->dev.parent)
		return -ENODEV;
	handle = kzalloc_obj(*handle);
	if (!handle)
		return -ENOMEM;
	handle->dev = dev;
	handle->handler = handler;
	handle->name = "appledrm-lid";
	ret = input_register_handle(handle);
	if (ret)
		goto free;
	ret = input_open_device(handle);
	if (ret)
		goto unregister;
	atomic_set(&dcp_lid_closed, test_bit(SW_LID, dev->sw));
	pr_info("appledrm: lid switch %s, lid %s\n", dev->name,
		test_bit(SW_LID, dev->sw) ? "closed" : "open");
	queue_work(system_freezable_wq, &dcp_lid_work);
	return 0;

unregister:
	input_unregister_handle(handle);
free:
	kfree(handle);
	return ret;
}

static void dcp_lid_disconnect(struct input_handle *handle)
{
	input_close_device(handle);
	input_unregister_handle(handle);
	kfree(handle);
}

static const struct input_device_id dcp_lid_ids[] = {
	{
		.flags = INPUT_DEVICE_ID_MATCH_EVBIT | INPUT_DEVICE_ID_MATCH_SWBIT,
		.evbit = { BIT_MASK(EV_SW) },
		.swbit = { [BIT_WORD(SW_LID)] = BIT_MASK(SW_LID) },
	},
	{}
};

static struct input_handler dcp_lid_handler = {
	.event = dcp_lid_event,
	.connect = dcp_lid_connect,
	.disconnect = dcp_lid_disconnect,
	.name = "appledrm-lid",
	.id_table = dcp_lid_ids,
};

static void dcp_lid_start(struct apple_dcp *dcp)
{
	int ret;

	scoped_guard(mutex, &dcp_lid_lock) {
		if (dcp_lid_dcp)
			return;
		dcp_lid_dcp = dcp;
	}
	ret = input_register_handler(&dcp_lid_handler);
	if (!ret)
		return;
	dev_err(dcp->dev, "lid switch not followed: %d\n", ret);
	scoped_guard(mutex, &dcp_lid_lock)
		dcp_lid_dcp = NULL;
}

static void dcp_lid_stop(struct apple_dcp *dcp)
{
	scoped_guard(mutex, &dcp_lid_lock) {
		if (dcp_lid_dcp != dcp)
			return;
		dcp_lid_dcp = NULL;
	}
	input_unregister_handler(&dcp_lid_handler);
	cancel_work_sync(&dcp_lid_work);
	atomic_set(&dcp_lid_closed, -1);
}

/* After the panel started, which the DRM device does not wait for. */
static void dcp_clamshell_start(struct work_struct *work)
{
	struct apple_dcp *dcp = container_of(work, struct apple_dcp, clamshell_start_work);

	if (iomfb_v14_7_clamshell_start(dcp))
		return;
	/* The bind already enabled the Type-C work (dcp_enable_typec_work()). */
	dcp_lid_start(dcp);
}

int dcp_start(struct platform_device *pdev)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);
	bool release_after_iomfb;
	int ret;

	if (iomfb_is_m4(dcp)) {
		iomfb_m4_configure_backlight(dcp);
		return iomfb_m4_health(dcp);
	}


	/* Before any endpoint announces its services: they are matched by name. */
	dcp_hdcp_init(dcp);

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
		if (dcp->clamshell)
			schedule_work(&dcp->clamshell_start_work);
		return 0;
	}

	if (IS_ERR_OR_NULL(dcp->rtk))
		return -ENODEV;
	if (dcp_is_ext26(dcp))
		return dcp_ext26_start_services(dcp);
	dcp_v27_dptx_layout(dcp);
	/* Read once: a route binding while IOMFB starts must not skip both releases. */
	WRITE_ONCE(dcp->adopted_dptx_release_pending, false);
	release_after_iomfb = dcp_adopted_release_after_iomfb(dcp);

	/* Make the H17P allocator available before external service discovery. */
	if (dcp->hw.iomfb_method_profile == DCP_IOMFB_METHODS_H17P_EXTERNAL) {
		ret = apple_rtkit_start_ep(dcp->rtk, REMOTE_ALLOC_ENDPOINT);
		if (ret)
			return dev_err_probe(dcp->dev, ret, "Failed to start remote allocator\n");
	}

	/* start RTKit endpoints */
	ret = dcp_v27_early_pmp_wait(dcp);
	if (ret)
		return ret;

	ret = systemep_init(dcp);
	if (ret)
		dev_warn(dcp->dev, "Failed to start system endpoint: %d\n", ret);
	else
		dcp_v27_early_services_start(dcp);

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
		} else if (dcp->rtkit_adopted && !release_after_iomfb &&
			   dptx_service_available(&dcp->dptxport[0])) {
			WRITE_ONCE(dcp->adopted_dptx_release_pending, true);
#ifdef DCP_DPTX_DISCONNECT_ON_INIT
		/*
		 * This disconnect / connect cycle on init is only necessary
		 * when using dcp0 on j473, j474s and presumedly j475c.
		 * Since dcp0 is not used at the moment let's avoid this
		 * since it is possibly the cause for startup issues.
		 */
		} else if (!dcp->rtkit_adopted &&
			   dptx_service_available(&dcp->dptxport[0])) {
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

	if (dcp->rtkit_adopted && release_after_iomfb &&
	    dptx_service_available(&dcp->dptxport[0]))
		dcp_release_adopted_dptx(dcp);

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
	dcp_hdcp_start_endpoints(dcp);
	if (!ret && dcp->ext272 && !dcp->external)
		dcp_ext272_mark_running(dcp);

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

/*
 * @pipe_unplugged: the firmware reported the unplug of the CRTC's display,
 * and powered the pipe off with it (dcp_typec_fw_display()). On firmware with
 * the IOMFB queue, the presents of the departing session end then, and the
 * pipe is sent nothing unless another display is on it since
 * (iomfb_end_unplugged_session_h17p()).
 */
static bool _dcp_poweroff(struct apple_dcp *dcp, bool pipe_unplugged)
{
	bool stop_confirmed = true;

	KUNIT_STATIC_STUB_REDIRECT(_dcp_poweroff, dcp, pipe_unplugged);
	switch (dcp->fw_compat) {
	case DCP_FIRMWARE_V_12_3:
		stop_confirmed = iomfb_poweroff_v12_3(dcp);
		break;
	case DCP_FIRMWARE_V_13_5:
		stop_confirmed = iomfb_poweroff_v13_3(dcp);
		if (dcp->edr_hm)
			dcp->edr_restart = true;
		dcp_v13_color_mark_unknown(dcp);
		break;
	case DCP_FIRMWARE_V_14_7_TEMPLATE:
		stop_confirmed = iomfb_poweroff_v14_7_0(dcp);
		break;
	case DCP_FIRMWARE_V_26_6_DESKTOP:
		stop_confirmed = iomfb_poweroff_v26_6_desktop(dcp);
		if (dcp->edr_hm)
			dcp->edr_restart = true;
		WRITE_ONCE(dcp->edr_bl_off, true);
		break;
	case DCP_FIRMWARE_V_26_6:
		iomfb_v26_6_poweroff(dcp);
		break;
	case DCP_FIRMWARE_V_14_7:
		iomfb_v14_7_poweroff(dcp);
		break;
	case DCP_FIRMWARE_H17P:
		if (!pipe_unplugged || !iomfb_end_unplugged_session_h17p(dcp))
			stop_confirmed = iomfb_poweroff_h17p(dcp);
		break;
	case DCP_FIRMWARE_V_27_0:
		if (!pipe_unplugged || !iomfb_end_unplugged_session_h17p(dcp)) {
			iomfb_edr_wind_down_v27(dcp);
			stop_confirmed = iomfb_poweroff_v27(dcp);
		}
		iomfb_edr_poweroff_v27(dcp);
		break;
	default:
		WARN_ONCE(true, "Unexpected firmware version: %u\n", dcp->fw_compat);
		stop_confirmed = false;
		break;
	}
	WRITE_ONCE(dcp->hdmi_link_settled, false);
	WRITE_ONCE(dcp->panel_curve_checked, false);
	/* The link set up again starts without HDR10 metadata. */
	scoped_guard(spinlock_irqsave, &dcp->hdr.lock) {
		dcp->active_color.score = -1;
		dcp->output_pq = false;
		dcp->output_hdr = false;
	}
	dcp_hdr_metadata_forget(dcp);
	return stop_confirmed;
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
			_dcp_poweroff(dcp, false);
		else if (dcp->connector)
			disconnected_hpd_event(dcp->connector);
	}
}

/*
 * An HDMI unplug held while the CRTC was off (dcpep_cb_hotplug()): HPD is still low, so the
 * display is gone. Report it as the firmware's unplug would have been.
 */
static void dcp_hdmi_off_unplug_work(struct work_struct *work)
{
	struct apple_dcp *dcp = container_of(to_delayed_work(work), struct apple_dcp,
					     hdmi_off_unplug_wq);
	struct apple_connector *hdmi;
	int hpd;

	/* Against dcp_hdmi_off_hold_end(): a wake or a new attachment wins outright. */
	guard(mutex)(&dcp->hdmi_off_lock);
	if (!dcp->hdmi_crtc_off || READ_ONCE(dcp->active_typec_route) || !dcp->hdmi_hpd)
		return;
	hpd = gpiod_get_value_cansleep(dcp->hdmi_hpd);
	if (hpd < 0) {
		/* HPD unknown is not HPD high: look again rather than lose the held unplug. */
		dev_dbg(dcp->dev, "held HDMI unplug: HPD read failed (%d), checking again\n", hpd);
		queue_delayed_work(system_dfl_wq, &dcp->hdmi_off_unplug_wq,
				   msecs_to_jiffies(DCP_HDMI_OFF_RETRY_MS));
		return;
	}
	if (hpd)
		return;
	/* The hold belongs to the HDMI attachment, never to whatever dcp->connector is now. */
	hdmi = dcp->fixed_connector;
	WRITE_ONCE(dcp->hdmi_crtc_off, false);
	if (!hdmi)
		return;
	dev_info(dcp->dev, "HDMI display unplugged while its CRTC was off\n");
	disconnected_hpd_event(hdmi);
}

/*
 * The held HDMI unplug is over: DPMS wake reconnects the link, or the DCP leaves its HDMI
 * attachment (dcp_hdmi_drop_hold()). A worker already past its check has reported under
 * hdmi_off_lock before this returns; one that runs later finds nothing held.
 */
void dcp_hdmi_off_hold_end(struct apple_dcp *dcp)
{
	if (!dcp->hdmi_off_ready)
		return;
	scoped_guard(mutex, &dcp->hdmi_off_lock)
		WRITE_ONCE(dcp->hdmi_crtc_off, false);
	cancel_delayed_work(&dcp->hdmi_off_unplug_wq);
}

/*
 * Unbind and remove: firmware callbacks still arrive until RTKit is released, and
 * dcpep_cb_hotplug() must not queue the timeout past this point. dcp_comp_bind_pipe()
 * enables it again.
 */
static void dcp_hdmi_off_hold_stop(struct apple_dcp *dcp)
{
	if (!dcp->hdmi_off_ready || dcp->hdmi_off_unplug_disabled)
		return;
	WRITE_ONCE(dcp->hdmi_crtc_off, false);
	disable_delayed_work_sync(&dcp->hdmi_off_unplug_wq);
	dcp->hdmi_off_unplug_disabled = true;
}

static int dcp_enable_dp2hdmi_hpd(struct apple_dcp *dcp)
{
	if (xchg(&dcp->adopted_dptx_release_pending, false) &&
	    dptx_service_available(&dcp->dptxport[0]))
		dcp_release_adopted_dptx(dcp);

	if (dcp_is_typec_output(dcp)) {
		if (READ_ONCE(dcp->typec_cable_connected))
			dcp_dptx_connect(dcp, 0);
	} else {
		dcp_fixed_hdmi_reconnect(dcp, true);
	}

	if (dcp->hdmi_hpd_irq)
		dcp_fabric_run_resume(&dcp_resume_ops, dcp);
	if (dcp->t6041_ext_idle)
		dcp_ext_idle_kick(dcp);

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

static bool dcp_t6041_dpms_capable(struct apple_dcp *dcp);
static bool dcp_dpms_power_off(struct apple_dcp *dcp);
static bool dcp_dpms_power_on(struct apple_dcp *dcp);
static void dcp_s2r_prewarm_work(struct work_struct *work);
static void dcp_ext_link_work(struct work_struct *work);
static void dcp_ext_plug_work(struct work_struct *work);
static void dcp_s2r_prewarm_off_work(struct work_struct *work);
static void dcp_dpms_ext_work(struct work_struct *work);
static void dcp_ext_hold(struct apple_dcp *ext);
static void dcp_ext_release(struct apple_dcp *ext);
static int dcp_ext_hold_register(struct apple_dcp *dcp);
static void dcp_ext_hold_unregister(void *data);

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

static void _dcp_poweron(struct apple_dcp *dcp)
{
	KUNIT_STATIC_STUB_REDIRECT(_dcp_poweron, dcp);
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
	_dcp_poweroff(dcp, false);
}

int dcp_poweron(struct platform_device *pdev)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);
	bool wait_for_typec_hpd = false;
	unsigned long remaining;
	int ret;

	/* A new link: DCP opens a new HDCP session once it is up. */
	dcp_hdcp_link_changed(dcp);

	/*
	 * Powered later: on T6040 S2R once the link is back
	 * (dcp_ext_link_down()), after a resume from disk by the
	 * firmware restart (dcp_hib_recommit()).
	 */
	if (READ_ONCE(dcp->ext_relinking) || dcp_hib_gated(dcp))
		return 0;

	/* The link comes back below: an HDMI unplug held meanwhile is over. */
	dcp_hdmi_off_hold_end(dcp);

	/* The takeover trial powered it on before the eviction. */
	if (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP &&
	    dcp->desktop->trial_powered) {
		dcp->desktop->trial_powered = false;
		return 0;
	}
	if (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP)
		dcp->desktop->ext_pipe_off = false;
	WRITE_ONCE(dcp->ext272_pipe_off, false);

	dcp_ext_hold(dcp);

	ret = dcp_ext_idle_wake(dcp);
	if (ret) {
		dcp_ext_release(dcp);
		WRITE_ONCE(dcp->crashed, true);
		return ret;
	}
	ret = dcp_fabric_pmp_crtc_on(dcp);
	if (ret) {
		dcp_ext_release(dcp);
		return ret;
	}

	if (iomfb_is_m4(dcp)) {
		ret = dcp_backlight_dpms(dcp, true);
		if (ret)
			dev_warn(dcp->dev, "panel brightness restore failed: %d\n", ret);
		return 0;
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
		return 0;
	}

	dcp_clamshell_crtc(dcp, true);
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
				return 0;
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
		/*
		 * The loader report or fallback may initialize the policy later. It has to know
		 * that the panel is on again, after a power-off that came before it too.
		 */
		ret = dcp_backlight_dpms(dcp, true);
		if (ret && ret != -ENODATA)
			dev_warn(dcp->dev, "backlight restore unavailable: %d\n", ret);
		return 0;
	}

	if (dcp_h17g_panel(dcp)) {
		/* The pipe never stopped; the next swap restores the level. */
		dcp->brightness.update = true;
		return 0;
	}

	/*
	 * Host-stop internal displays outside soft DPMS (such as T604x on
	 * 26.6 desktop firmware) warm-restart firmware, power on the pipe
	 * (including D575 readiness), and restore backlight state inside
	 * dcp_dpms_power_on(); atomic enable follows with the mode set.
	 */
	if (dcp_t6041_dpms_capable(dcp) && dcp_dpms_power_on(dcp))
		return 0;

	if (dcp_is_typec_output(dcp)) {
		/* This CRTC now owns the current Type-C display session. */
		dcp_typec_claim(dcp);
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
		if (connected && !READ_ONCE(dcp->hdmi_yielded)) {
			/* The converter may blink HPD as it powers up now. */
			dcp_hdmi_powered_on(dcp);
			dcp_dptx_connect(dcp, 0);
		}
	}

	dcp_cycle_handed_over_panel(dcp);
	_dcp_poweron(dcp);
	if (dcp->avep)
		av_service_connect(dcp);
	return 0;
}

/*
 * A desktop 26.x external pipe that the firmware powered off with its display: an unplug, or
 * the link released for a sleep. A mode set alone leaves it off ("Modeset done, but pipe not
 * enabled") and the firmware swallows every swap after it. The mode is valid from then on,
 * so the flush that would power the pipe on for the first swap (dcp_flush()) leaves it too.
 * A mode set on a CRTC that stayed active, as the hotplug worker's when the display is back
 * before the compositor has flipped once, powers such a pipe on first.
 */
bool dcp_external_pipe_off(struct platform_device *pdev)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);

	if (dcp->main_display)
		return false;
	if (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP)
		return dcp->desktop->ext_pipe_off;
	return dcp->fw_compat == DCP_FIRMWARE_V_27_0 &&
	       dcp->desktop_external && READ_ONCE(dcp->ext272_pipe_off);
}

/* Same-CRTC helper dependencies order this token refresh before later disables. */
int dcp_external_recover(struct platform_device *pdev)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);

	if (dcp_is_retained_external(dcp))
		return dcp_poweron(pdev);
	return 0;
}

#define DCP_TYPEC_FW_CONNECTED		BIT(0)
#define DCP_TYPEC_FW_UNPLUGS(state)	((state) >> 1)

/*
 * How long the firmware may take to report the unplug of a display whose HPD
 * low it was sent (dcp_dptx_disconnect_oob()), after the desktop, told of the
 * unplug first, turned its CRTC off. Without the report by then, the CRTC
 * powers the pipe off as for a display still there; the report, when it
 * comes, still recovers a present the pipe swallowed.
 */
#define DCP_TYPEC_FW_UNPLUG_MS		500

/*
 * The firmware's report of the Type-C display, once the reports that are not
 * a display change have been filtered out (dcpep_cb_hotplug()). It sends it
 * after acting on the change: for an unplug, once it has powered the pipe
 * off. Called on its receive path only, the one writer.
 */
void dcp_typec_fw_hotplug(struct apple_dcp *dcp, bool connected)
{
	u32 unplugs = DCP_TYPEC_FW_UNPLUGS(READ_ONCE(dcp->typec_fw_state)) + !connected;

	WRITE_ONCE(dcp->typec_fw_state,
		   unplugs << 1 | (connected ? DCP_TYPEC_FW_CONNECTED : 0));
	wake_up_all(&dcp->typec_fw_wq);
	if (connected) {
		scoped_guard(spinlock_irqsave, &dcp->relink_lock)
			dcp_relink_connected(&dcp->relink,
					     cancel_delayed_work(&dcp->typec_dropped_wq));
	} else {
		iomfb_watch_unplugged_present_h17p(dcp);
	}
}

/*
 * The CRTC claims the current Type-C display session: at its power-on
 * (dcp_poweron()), and at a mode set that succeeds with the CRTC kept on
 * (dcp_crtc_atomic_modeset()). Both the mux's and the firmware's unplugs are
 * counted from here.
 */
void dcp_typec_claim(struct apple_dcp *dcp)
{
	scoped_guard(mutex, &dcp->hpd_mutex)
		dcp->crtc_unplugs = dcp->typec_unplugs;
	WRITE_ONCE(dcp->crtc_fw_unplugs, DCP_TYPEC_FW_UNPLUGS(READ_ONCE(dcp->typec_fw_state)));
}

/* The unplugs the firmware reported so far. */
u32 dcp_typec_fw_unplugs(struct apple_dcp *dcp)
{
	return DCP_TYPEC_FW_UNPLUGS(READ_ONCE(dcp->typec_fw_state));
}

/*
 * The display of the CRTC's session is gone, and its pipe with it, once both
 * have happened since the CRTC claimed it (dcp_poweron()): the Type-C mux
 * announced its unplug (dcp_dptx_disconnect_oob()), and the firmware reported
 * an unplug. They come in either order: the USB4 port's teardown takes the
 * display away before the mux announces it. An unplug of the previous
 * display reported only after the claim would count for this session once
 * this session's own mux unplug comes: its display is physically gone then,
 * and its HPD low is sent or about to be; the pipe is sent nothing, and the
 * framebuffers stay referenced until a later present completes.
 */
enum dcp_typec_fw_display dcp_typec_fw_display(struct apple_dcp *dcp)
{
	u32 state = READ_ONCE(dcp->typec_fw_state);

	if (!dcp_is_typec_output(dcp) ||
	    READ_ONCE(dcp->typec_unplugs) == READ_ONCE(dcp->crtc_unplugs) ||
	    DCP_TYPEC_FW_UNPLUGS(state) == READ_ONCE(dcp->crtc_fw_unplugs))
		return DCP_TYPEC_FW_SESSION;
	return state & DCP_TYPEC_FW_CONNECTED ? DCP_TYPEC_FW_REPLACED :
						DCP_TYPEC_FW_UNPLUGGED;
}

/*
 * The CRTC of a display the Type-C mux announced unplugged turns off: the
 * desktop heard of the unplug before the firmware was sent its HPD low. Wait
 * for the firmware's report. True once it reported the unplug.
 */
static bool dcp_typec_fw_unplug_wait(struct apple_dcp *dcp)
{
	/* Only firmware with the IOMFB queue acts on it (_dcp_poweroff()). */
	if (!iomfb_uses_queue(dcp))
		return false;
	return wait_event_timeout(dcp->typec_fw_wq,
				  dcp_typec_fw_display(dcp) != DCP_TYPEC_FW_SESSION,
				  msecs_to_jiffies(DCP_TYPEC_FW_UNPLUG_MS)) > 0;
}

/*
 * A system sleep, with the display unplugged under a lit CRTC: its suspend
 * cancelled the swap watchdog, and a present the pipe accepted would hold
 * the queue's settle until it refuses the sleep. The mux announced the
 * unplug at the sleep's start; the firmware's report may still be on its
 * way, as at a CRTC's power-off.
 */
void dcp_typec_end_unplugged_for_sleep(struct apple_dcp *dcp)
{
	bool announced;

	if (!dcp_is_typec_output(dcp))
		return;
	scoped_guard(mutex, &dcp->hpd_mutex)
		announced = dcp->typec_unplugs != dcp->crtc_unplugs;
	if (announced)
		dcp_typec_fw_unplug_wait(dcp);
	if (dcp_typec_fw_display(dcp) != DCP_TYPEC_FW_SESSION)
		iomfb_end_unplugged_session_h17p(dcp);
}

/*
 * Firmware 27 direct Type-C DP outputs keep their DPTX session across CRTC
 * DPMS off: IOMFB closes the video interface in _dcp_poweroff(), services sink
 * IRQ_HPD, parks the PHY link after idle so the monitor enters DPMS standby
 * cleanly, and retrains the link on the next power-on modeset. Dropping
 * synthetic HPD and releasing DPTX here instead tears the link down while the
 * sink is still awake, causing DP Alt Mode monitors to treat it as link loss,
 * bounce HPD, and step down their advertised link rate/lane count on each
 * standby cycle.
 */
static bool dcp_typec_keep_dptx_on_dpms(struct apple_dcp *dcp)
{
	return dcp_is_typec_output(dcp) &&
	       dcp->fw_compat == DCP_FIRMWARE_V_27_0 &&
	       !dcp_is_usb4_output(dcp);
}

static bool dcp_crtc_poweroff(struct platform_device *pdev);

void dcp_poweroff(struct platform_device *pdev)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);
	bool scans_on = dcp_uses_soft_dpms(dcp) || dcp_h17g_panel(dcp);
	bool stop_confirmed = dcp_crtc_poweroff(pdev);

	if (!scans_on)
		dcp_fabric_pmp_crtc_off(dcp, stop_confirmed);
	dcp_ext_release(dcp);
}

static bool dcp_crtc_poweroff(struct platform_device *pdev)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);
	bool display_gone = false;
	bool stop_confirmed;
	int ret;

	/* DPMS off ends any HDCP session before the pipe goes down; the next power-on starts another. */
	dcp_hdcp_quiesce(dcp);

	/*
	 * Nothing to power off: on T6040 S2R this pipe is off until its link
	 * work is through, after a resume from disk there is no firmware
	 * session yet.
	 */
	if (READ_ONCE(dcp->ext_relinking) || dcp_hib_gated(dcp))
		return false;

	if (iomfb_is_m4(dcp)) {
		ret = dcp_backlight_dpms(dcp, false);
		if (!ret)
			ret = iomfb_m4_blank(dcp);
		if (ret)
			dev_warn(dcp->dev, "panel blank failed: %d\n", ret);
		return false;
	}


	if (dcp_is_ext26(dcp)) {
		if (!READ_ONCE(dcp->ext26_pm_preparing) && !READ_ONCE(dcp->external_stopped))
			queue_work(system_unbound_wq, &dcp->ext26_blank_work);
		return false;
	}
	if (dcp_is_retained_external(dcp)) {
		cancel_delayed_work_sync(&dcp->typec_reconnect_wq);
		cancel_delayed_work_sync(&dcp->placeholder_edid_wq);
		guard(mutex)(&dcp->external_lock);
		ret = dcp_external_stop_locked(dcp, dcp->external_crtc_generation);
		if (ret && !dcp->external_stop_deferred)
			dev_err(dcp->dev, "external display stop failed: %d\n", ret);
		dcp_external_crtc_released(dcp);
		return false;
	}

	/*
	 * A Type-C CRTC turned off after its display was unplugged (see
	 * below, where its own connection is left alone): a present in flight
	 * for that display may never complete, and the power-off waits behind
	 * it on the queue's firmware. Its watchdog retires it
	 * (iomfb_present_lost()). Any other power-off stops the watchdog, as
	 * the display that is still there completes its present.
	 */
	if (dcp_is_typec_output(dcp)) {
		scoped_guard(mutex, &dcp->hpd_mutex)
			display_gone = dcp->typec_unplugs != dcp->crtc_unplugs;
	}
	if (display_gone)
		iomfb_present_lost(dcp, true);
	else
		cancel_delayed_work(&dcp->swap_watchdog_wq);

	dcp_clamshell_crtc(dcp, false);

	/*
	 * Internal H17P DPMS is a brightness present, never a pipe stop. With hw.s2r the
	 * display then powers off as well, after the backlight.
	 */
	if (dcp_uses_soft_dpms(dcp)) {
		iomfb_v27_idle_cache_cancel(dcp);
		iomfb_edr_wind_down_v27(dcp);
		ret = dcp_backlight_dpms(dcp, false);
		if (ret)
			dev_warn(dcp->dev, "backlight blank unavailable: %d\n", ret);
		dcp_dpms_power_off(dcp);
		return false;
	}

	if (dcp_h17g_panel(dcp)) {
		iomfb_blank_h17p(dcp);
		return false;
	}

	/*
	 * Host-stop internal displays outside soft DPMS (such as T604x on
	 * 26.6 desktop firmware) stop the pipe inside
	 * dcp_t6041_internal_stop_locked(dcp, true) so D572(0), DART stream
	 * quiescence, and DISP0 power-word teardown run in one pass. When
	 * runtime DPMS power cycling is suppressed (system sleep, shutdown,
	 * crashed) or fails and unwinds, continue to _dcp_poweroff().
	 */
	if (dcp_t6041_dpms_capable(dcp) && dcp_dpms_power_off(dcp))
		return true;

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
			bool pipe_unplugged = dcp_typec_fw_unplug_wait(dcp);

			dev_dbg(dcp->dev,
				"CRTC off after its display was unplugged: leaving the current connection alone%s\n",
				pipe_unplugged ? ", and the pipe the unplug powered off" : "");
			return _dcp_poweroff(dcp, pipe_unplugged);
		}
	}

	if (dcp_typec_keep_dptx_on_dpms(dcp)) {
		cancel_delayed_work(&dcp->typec_reconnect_wq);
		return _dcp_poweroff(dcp, false);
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
		/* A connect that raised HPD already is released below. */
		dcp_typec_crtc_turned_off(dcp);
		/* dcp_poweron() reconnects the link on DPMS wake. */
		cancel_delayed_work(&dcp->typec_reconnect_wq);
	}
	/*
	 * The fixed HDMI output: a display left without a signal goes to standby, and some
	 * drop HPD for about a second as they do. Hold that unplug (see dcpep_cb_hotplug()).
	 */
	if (dcp->hdmi_off_ready && !dcp_is_typec_output(dcp) && dcp->hdmi_hpd &&
	    !READ_ONCE(dcp->active_typec_route)) {
		guard(mutex)(&dcp->hdmi_off_lock);
		WRITE_ONCE(dcp->hdmi_crtc_off, true);
	}

	stop_confirmed = _dcp_poweroff(dcp, false);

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
			/* The unplug timer may have found this CRTC still driving HDMI. */
			if (dcp->t6041_ext_idle)
				dcp_ext_idle_kick(dcp);
		}
	}
	return stop_confirmed;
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
		bool external = dcp->hw.external_processor;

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
		count += 1;
	} else {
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
	u32 version[3], marker;
	bool ok;

	ok = !aurora_chosen_read_string(chosen, "j613-25g83-dcpext", &opt) &&
		!strcmp(opt, "1") &&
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
	if (!IS_ENABLED(CONFIG_APPLE_SOC_SLEEP))
		return false;
	if (!dcp->hw.v27_sleep_transport ||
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
/* The firmware 27 method variant of @dev's match data; the common one for an unbound device. */
static enum dcp_v27_variant dcp_v27_variant(struct device *dev)
{
	const struct apple_dcp_hw_data *hw =
		dev->driver ? of_device_get_match_data(dev) : NULL;

	return hw ? hw->v27_variant : DCP_V27_VARIANT_COMMON;
}

static enum dcp_firmware_version dcp_v27_method_table(struct device *dev,
							const char *compat_str)
{
	const struct dcp_method_entry *methods =
		iomfb_v27_variant_methods(compat_str, dcp_v27_variant(dev));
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

/* TEST: a T6030 dcpext admitted on the 27.2 image for an idle-only session. */
static bool dcp_ext272_admitted(struct device *dev)
{
	char compat[DCP_FW_VERSION_STR_LEN];
	u32 marker;

	return !of_property_read_u32(dev->of_node, "apple,t6030-dcpext-272-idle", &marker) &&
	       marker == 1 && dcp_read_fw_version(dev, "apple,firmware-compat", compat) >= 0 &&
	       iomfb_v27_methods(compat) &&
	       iomfb_v27_methods(compat) == iomfb_v27_methods("27.2.0");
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
	 * T6050, T8142 dcpext, and T8152 internal DCP were introduced on
	 * firmware 27 and have no older interface.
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
	 * The M4 backend (iomfb_m4.c) adopts a T8132 processor only when that
	 * processor's own DT node carries a qualified 26.6.2 M4 retained
	 * handoff (apple,t8132-dcp-firmware-ready=1 or absent marker for
	 * internal; apple,t8132-dcpext-firmware-ready=1 for external, without
	 * firmware-27 clocks). Leave an un-handed-over processor alone before
	 * probe claims its IOMMU domain.
	 */
	if (hw->firmware_compat == DCP_FIRMWARE_M4 &&
	    !apple_t8132_dcp_m4_ready(dev->of_node) &&
	    !apple_t8132_dcpext_m4_ready(dev->of_node)) {
		dev_info(dev, "T8132 display processor left alone without an M4 handoff\n");
		return DCP_FIRMWARE_UNKNOWN;
	}

	/*
	 * A processor whose match data names its firmware 27 method variant
	 * (H17P: T8140) keeps its pinned interface for the firmware it was
	 * written for, and runs firmware 27 with the variant's table on a 27 or
	 * later build: the pinned interface makes that firmware panic, as on
	 * T8142 above. A 27 build without a table for the variant is refused.
	 */
	if (hw->v27_variant != DCP_V27_VARIANT_COMMON &&
	    dcp_firmware_27(dev, &version))
		return version;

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
	 * match. Firmware 27.2+ with 27.2.0 compatibility uses the firmware-27
	 * backend on internal and external display processors. Keep ahead of
	 * dcp_firmware_27() so other 27.x builds without a 27.2 handoff are
	 * refused cleanly.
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
	 * T8122 (M3 MacBook Air) internal and external DCPs require a 27.2
	 * firmware handoff on firmware 27.x: any other 27+ build is terminally
	 * refused rather than falling through to generic firmware-27 or legacy
	 * 14.x selection.
	 */
	if ((of_device_is_compatible(dev->of_node, "apple,t8122-dcp") ||
	     of_device_is_compatible(dev->of_node, "apple,t8122-dcpext")) &&
	    dcp_firmware_27(dev, &version)) {
		if (apple_t8122_dcp_v27_2(dev->of_node) ||
		    apple_t8122_dcpext_v27_2(dev->of_node))
			return version;
		dev_err(dev, "T8122 display not started: unsupported 27.x DCP firmware\n");
		return DCP_FIRMWARE_UNKNOWN;
	}

	if (of_device_is_compatible(dev->of_node, "apple,t6031-dcpext") &&
	    dcp_firmware_27(dev, &version)) {
		if (apple_t6031_dcpext_v27_2(dev->of_node))
			return version;
		dev_err(dev, "T6031 external display not started: unsupported 27.x DCP firmware\n");
		return DCP_FIRMWARE_UNKNOWN;
	}

	/*
	 * T6030 external processors on firmware 27 run either the native
	 * firmware-27 pipe (when the boot loader published disp-0..5 and the
	 * display gate enabled the display DART handoff) or the idle-only
	 * fallback session when admitted with apple,t6030-dcpext-272-idle.
	 */
	if (of_device_is_compatible(dev->of_node, "apple,t6030-dcpext") &&
	    dcp_firmware_27(dev, &version)) {
		if (version == DCP_FIRMWARE_V_27_0 &&
		    (dcp_ext272_admitted(dev) ||
		     (apple_t6030_dcpext_v27_2(dev->of_node) &&
		      dcp_t6030_ext_native(dev->of_node))))
			return version;
		dev_err(dev, "T6030 external display processor not started: incomplete or unsupported 27.x DCP handoff\n");
		return DCP_FIRMWARE_UNKNOWN;
	}

	if (dcp_firmware_27(dev, &version)) {
		if (of_device_is_compatible(dev->of_node, "apple,t6034-dcp")) {
			dev_err(dev, "T6034 display requires the 14.x handoff\n");
			return DCP_FIRMWARE_UNKNOWN;
		}
		return version;
	}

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

	if (of_device_is_compatible(dev->of_node, "apple,t6031-dcpext")) {
		if (apple_t6031_dcpext_v27_2(dev->of_node))
			return dcp_v27_method_table(dev, compat_str);
		if (!strcmp(compat_str, "14.7.0"))
			return DCP_FIRMWARE_V_14_7;
		dev_err(dev, "T6031 external display not started: DCP firmware-compat %s is neither 14.7.0 nor the 27.2 image\n",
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
		/*
		 * Sink-metadata processors (desktop 26.x / T6050 27.x) only
		 * receive DisplayAttributes on a new sink. Pausing link work
		 * across s2idle without releasing the cable keeps a fixed HDMI
		 * sink attached and the firmware does not resend its metadata
		 * on wake; real unplugs still advance the sink epoch via
		 * release_cable or disconnected_hpd_event().
		 */
		if (release_cable || !dcp_sink_metadata(dcp))
			dcp_firmware_metadata_connection(dcp, dcp->typec_generation, false);
		/* Nothing arms the timeout work past its drain below. */
		dcp->announce.stopped = true;
	}
	if (release_cable && dcp_is_retained_external(dcp))
		dpavservep_detach(dcp);
	/* Block new enqueues as well as draining users of the AFK endpoints. */
	disable_delayed_work_sync(&dcp->typec_reconnect_wq);
	disable_delayed_work_sync(&dcp->placeholder_edid_wq);
	/*
	 * The transport's late answers, the DPTX service's publication and
	 * the provider's repeated request queue it: none runs it from now
	 * until a bind enables it again, the DCP gone or not. An answer that
	 * comes meanwhile is kept in its ticket (dcp_enable_typec_work()).
	 */
	disable_work_sync(&dcp->t8132_port_work);
	scoped_guard(spinlock_irqsave, &dcp->relink_lock)
		dcp_relink_enable(&dcp->relink, false);
	disable_delayed_work_sync(&dcp->typec_relink_wq);
	disable_delayed_work_sync(&dcp->typec_dropped_wq);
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
	disable_delayed_work_sync(&dcp->hotplug_retrain_retry_wq);
	disable_delayed_work_sync(&dcp->hybrid_wq);
	dcp_fabric_pmp_stop(dcp, release_cable ? "driver unbind" : "work disabled");
}

VISIBLE_IF_KUNIT void dcp_enable_typec_work(struct apple_dcp *dcp)
{
	enable_delayed_work(&dcp->typec_reconnect_wq);
	enable_delayed_work(&dcp->placeholder_edid_wq);
	enable_delayed_work(&dcp->typec_relink_wq);
	enable_delayed_work(&dcp->typec_dropped_wq);
	scoped_guard(spinlock_irqsave, &dcp->relink_lock)
		dcp_relink_enable(&dcp->relink, true);
	enable_delayed_work(&dcp->announce_wq);
	enable_delayed_work(&dcp->hdmi_settle_wq);
	enable_delayed_work(&dcp->hdmi_recheck_wq);
	enable_delayed_work(&dcp->link_recovery_wq);
	enable_work(&dcp->tb_event_work);
	enable_work(&dcp->t8132_port_work);
	enable_delayed_work(&dcp->hotplug_retrain_retry_wq);
	enable_delayed_work(&dcp->hybrid_wq);
	dcp_fabric_pmp_start(dcp);
	dcp_hdmi_enable(dcp);
	scoped_guard(mutex, &dcp->hpd_mutex)
		dcp->typec_work_enabled = true;
	/* A release answered while the work was off frees its port now. */
	dcp_typec_attach_repeated(dcp);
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

	struct device_node *routes __free(device_node) =
		of_get_child_by_name(np, "typec-routes");

	/* A PHY that only serves Type-C routes counts with those routes. */
	return dcp->panel_identity && !dcp->dcpext &&
	       (routes || !of_property_present(np, "phys")) &&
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

/*
 * J516c, 27.2: DISP_FE is the leaf, while the two retention words still
 * belong to DISP_CPU.
 */
static const struct dcp_s2r_layout dcp_s2r_t6031 = {
	.disp_cpu = 0x2a0,
	.disp_fe = 0x298,
	.disp_sys = 0x200,
	.ret_ff = 0xa1c,
	.ret_mem = 0xa40,
	.fe_first = true,
};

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
	/* External processors without a provider clock table (T6030, T6031, T6041, T8122). */
	if (!of_property_present(dev->of_node, "apple,clock-ids") &&
	    dcp->hw.fw27_no_clock_ids)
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
		dev_dbg(dev, "no boot framebuffer\n");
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

	return !aurora_chosen_read_string(chosen, "show-notch", &val) &&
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
	bool required;
	int ret;

	required = dcp_ext_dptx_607(dcp) || dcp_is_ext26(dcp);
	entry = of_parse_phandle(dcp->dev->of_node, "apple,pmp-report", 0);
	if (!entry) {
		if (required)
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
		if (ret == -EPROBE_DEFER)
			return ret;
		if (required) {
			dev_err(dcp->dev,
				"the PMP has not acknowledged the DISPEXT request (%d); not starting the external display processor\n",
				ret);
			return ret;
		}
		if (ret != -ENODEV)
			dev_warn(dcp->dev,
				 "the PMP has not acknowledged the display request (%d); continuing without PMP clock scaling\n",
				 ret);
		return 0;
	}
	dev_info(dcp->dev, "PMP acknowledged the %s request\n",
		 required ? "DISPEXT" : "display");
	WRITE_ONCE(dcp->pmp_display_acked, true);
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

/* Runs the coprocessor CPU; returns CPU_CONTROL as it was before. */
static u32 dcp_coproc_assert_run(struct apple_dcp *dcp)
{
	u32 cpu_ctrl = readl_relaxed(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL);

	writel_relaxed(cpu_ctrl | APPLE_DCP_COPROC_CPU_CONTROL_RUN,
		       dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL);
	return cpu_ctrl;
}

/*
 * The notch rows are a fact of the panel; whether they are drawn on is the
 * boot loader's choice first, then the user's, at run time (see dcp-notch.h).
 */
static void dcp_read_notch(struct apple_dcp *dcp)
{
	struct device_node *np = dcp->dev->of_node;
	struct dcp_panel_geometry geo = {};
	int n;

	of_property_read_u32(np, "apple,notch-height", &dcp->notch_rows);
	dcp->notch_rows = min_t(u32, dcp->notch_rows, MAX_NOTCH_HEIGHT);
	dcp->camera_above_active_area = !dcp->notch_rows &&
		of_property_read_bool(np, "apple,panel-camera-above-active-area");
	if (of_property_count_u32_elems(np, "apple,panel-cutout") == 8) {
		u32 cells[8];

		if (!of_property_read_u32_array(np, "apple,panel-cutout",
						cells, ARRAY_SIZE(cells))) {
			struct dcp_panel_cutout cutout = {
				.panel_width = cells[0], .panel_height = cells[1],
				.x = cells[2], .y = cells[3],
				.width = cells[4], .height = cells[5],
				.top_radius = cells[6], .bottom_radius = cells[7],
			};

			if (dcp_panel_cutout_valid(&cutout, dcp->notch_rows))
				dcp->cutout = cutout;
			else
				dev_warn(dcp->dev, "invalid panel cutout geometry\n");
		}
	}
	if (of_property_present(np, "apple,panel-size")) {
		u32 size[2];

		if (of_property_count_u32_elems(np, "apple,panel-size") == 2 &&
		    !of_property_read_u32_array(np, "apple,panel-size",
						size, ARRAY_SIZE(size)) &&
		    size[0] && size[1]) {
			if (dcp->cutout.width &&
			    (size[0] != dcp->cutout.panel_width ||
			     size[1] != dcp->cutout.panel_height)) {
				dev_warn(dcp->dev,
					 "apple,panel-size mismatches apple,panel-cutout\n");
			} else {
				geo.panel_width = size[0];
				geo.panel_height = size[1];
			}
		} else {
			dev_warn(dcp->dev, "invalid panel size\n");
		}
	}
	if (!geo.panel_width && dcp->cutout.width) {
		geo.panel_width = dcp->cutout.panel_width;
		geo.panel_height = dcp->cutout.panel_height;
	}
	if (of_property_present(np, "apple,panel-corner-radius")) {
		u32 cells[4];

		n = of_property_count_u32_elems(np, "apple,panel-corner-radius");
		if ((n == 2 || n == 4) &&
		    !of_property_read_u32_array(np, "apple,panel-corner-radius",
						cells, n)) {
			struct dcp_panel_corner_radius corners = {
				.top_left = cells[0],
				.top_right = n == 4 ? cells[1] : cells[0],
				.bottom_right = n == 4 ? cells[2] : cells[1],
				.bottom_left = n == 4 ? cells[3] : cells[1],
				.valid = true,
			};

			if (dcp_panel_corner_radius_valid(&corners, geo.panel_width,
							  geo.panel_height))
				geo.corners = corners;
			else
				dev_warn(dcp->dev, "invalid panel corner radius\n");
		} else {
			dev_warn(dcp->dev, "invalid panel corner radius\n");
		}
	}
	geo.corner_exponent = DCP_PANEL_CORNER_EXPONENT_CIRCULAR;
	if (of_property_present(np, "apple,panel-corner-exponent")) {
		u32 exp;

		if (of_property_count_u32_elems(np, "apple,panel-corner-exponent") == 1 &&
		    !of_property_read_u32(np, "apple,panel-corner-exponent", &exp) &&
		    dcp_panel_corner_exponent_valid(exp))
			geo.corner_exponent = exp;
		else
			dev_warn(dcp->dev, "invalid panel corner exponent\n");
	}
	if (of_property_present(np, "apple,panel-cutout-join-radius")) {
		u32 cells[2];

		n = of_property_count_u32_elems(np, "apple,panel-cutout-join-radius");
		if ((n == 1 || n == 2) &&
		    !of_property_read_u32_array(np, "apple,panel-cutout-join-radius",
						cells, n)) {
			u32 jl = cells[0];
			u32 jr = n == 2 ? cells[1] : cells[0];

			if (dcp_panel_cutout_join_valid(jl, jr, &dcp->cutout,
							&geo.corners)) {
				geo.cutout_join_left = jl;
				geo.cutout_join_right = jr;
			} else {
				dev_warn(dcp->dev, "invalid panel cutout join radius\n");
			}
		} else {
			dev_warn(dcp->dev, "invalid panel cutout join radius\n");
		}
	}
	dcp_panel_default_safe_insets(&geo, dcp->notch_rows);
	if (of_property_present(np, "apple,panel-safe-insets")) {
		u32 cells[4];

		if (of_property_count_u32_elems(np, "apple,panel-safe-insets") == 4 &&
		    !of_property_read_u32_array(np, "apple,panel-safe-insets",
						cells, ARRAY_SIZE(cells)) &&
		    dcp_panel_safe_insets_valid(cells[0], cells[1], cells[2], cells[3],
						geo.panel_width, geo.panel_height,
						dcp->notch_rows, &geo.corners)) {
			geo.safe_top = cells[0];
			geo.safe_bottom = cells[1];
			geo.safe_left = cells[2];
			geo.safe_right = cells[3];
		} else {
			dev_warn(dcp->dev, "invalid panel safe insets\n");
		}
	}
	geo.valid = true;
	if (dcp_panel_geometry_valid(&geo, &dcp->cutout, dcp->notch_rows)) {
		dcp->panel_geom = geo;
	} else {
		/* Preserve standalone corner radii even without panel size. */
		dcp->panel_geom.corners = geo.corners;
	}
	dcp->notch_policy = boot_show_notch() ? DCP_NOTCH_SHOWN : DCP_NOTCH_HIDDEN;
	if (!dcp_notch_dynamic(dcp) && dcp->notch_policy == DCP_NOTCH_HIDDEN)
		dcp->notch_height = dcp->notch_rows;
	if (dcp->notch_rows)
		dev_info(dcp->dev, "Detected display with notch of %u pixel (%s%s)\n",
			 dcp->notch_rows,
			 dcp->notch_policy == DCP_NOTCH_SHOWN ? "shown" : "hidden",
			 dcp_notch_dynamic(dcp) ? "" : " for this boot");
}

/* J313 rejects requests above its highest working brightness level. */
#define DCP_J313_MAX_NITS 394U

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

	/* Disabled by the last unbind (dcp_hdmi_off_hold_stop()). */
	if (dcp->hdmi_off_unplug_disabled) {
		enable_delayed_work(&dcp->hdmi_off_unplug_wq);
		dcp->hdmi_off_unplug_disabled = false;
	}

	if (iomfb_is_m4(dcp)) {
		ret = dcp_pin_live_session(dcp);
		if (ret)
			return ret;
		dcp_read_notch(dcp);
		if (dcp->panel_identity) {
			panel_np = of_get_compatible_child(dev->of_node,
							   "apple,panel-mini-led");
			if (!panel_np)
				panel_np = of_get_compatible_child(dev->of_node,
								   "apple,panel");
			if (panel_np) {
				dcp_panel_read_dimensions(dcp, panel_np);
				of_node_put(panel_np);
			}
			of_property_read_u32(dev->of_node, "apple,panel-width-mm",
					     &dcp->panel.width_mm);
			if (!of_property_read_u32(dev->of_node, "apple,panel-height-mm",
						  &dcp->panel.height_mm))
				dcp->panel.full_height_mm = dcp->panel.height_mm;
			dcp_panel_read_adt(dcp);
		}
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
		dev_dbg(dev, "DCP index:%u dptx target phy: %u dptx die: %u\n",
			 dcp->index, dcp->dptx_phy, dcp->dptx_die);

	dcp_read_notch(dcp);

	/* initialize brightness scale to a sensible default to avoid divide by 0*/
	dcp->brightness.scale = 65536;
	panel_np = of_get_compatible_child(dev->of_node, "apple,panel-mini-led");
	if (panel_np)
		dcp->panel.has_mini_led = true;
	else
		panel_np = of_get_compatible_child(dev->of_node, "apple,panel");

	if (panel_np) {
		if (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP) {
			/*
			 * Desktop 26.x swaps carry nits, and the panel node
			 * describes the panel whether or not the boot loader
			 * enabled it.  Without apple,max-brightness take the
			 * J616s panel's user-accessible SDR maximum.
			 */
			if (of_property_read_u32(panel_np, "apple,max-brightness",
						 &dcp->brightness.maximum)) {
				dev_warn_once(dev,
					      "DT panel missing apple,max-brightness; falling back to %u nits\n",
					      DCP_DESKTOP_MAX_NITS);
				dcp->brightness.maximum = DCP_DESKTOP_MAX_NITS;
			}
		} else if (of_device_is_available(panel_np)) {
			ret = of_property_read_u32(panel_np, "apple,max-brightness",
						   &dcp->brightness.maximum);
			if (ret)
				dev_err(dev, "Missing property 'apple,max-brightness'\n");
			/* Checked and applied where the nits backlight is set up. */
			of_property_read_u32(panel_np, "apple,min-brightness",
					     &dcp->brightness.minimum);
		}

		dcp_panel_read_dimensions(dcp, panel_np);
		if (of_device_is_compatible(panel_np, "apple,panel-j313")) {
			dcp->panel_cold_poweron =
				dcp->fw_compat == DCP_FIRMWARE_V_13_5 &&
				dcp_panel_handed_over(panel_np);
			/* Scale 100% to the panel's highest working level. */
			if (dcp->brightness.maximum > DCP_J313_MAX_NITS) {
				dcp->brightness.maximum = DCP_J313_MAX_NITS;
				if (dcp->brightness.nits > (int)DCP_J313_MAX_NITS)
					dcp->brightness.nits = DCP_J313_MAX_NITS;
			}
		}
		of_node_put(panel_np);
		/* Read target metadata for H17P and desktop firmware alike. */
		dcp_panel_read_adt(dcp);
		dcp->fixed_connector_type = DRM_MODE_CONNECTOR_eDP;
		dcp->connector_type = DRM_MODE_CONNECTOR_eDP;
		dcp->scaling_mode = dcp_default_scaling_mode(dcp->fixed_connector_type);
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
		if (!panel_np && dcp->panel_identity)
			dcp_panel_read_adt(dcp);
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

	if (!dcp->hw.adopt_live_session)
		cpu_ctrl = dcp_coproc_assert_run(dcp);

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
	/* The host has mapped the DT power chains before component bind. */
	dcp->t6041_ext_idle = t6041_ext_idle && dcp_t6041_ext_idle_supported(dcp);
	/* After a warm restart its log counters need echoing, or it refuses its next idle. */
	if (dcp->hw.s2r || dcp->hw.s2r_ext || dcp->ext272 || dcp->t6041_ext_idle)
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
	dcp_ext_idle_open(dcp);
	if (dcp_ext_idle_capable(dcp))
		dcp_ext_idle_kick(dcp);
	return 0;

err_piodma:
	dcp_release_piodma_iommu_dev(dcp);
	return ret;
}

static void dcp_ext_give_up(struct apple_dcp *dcp, int err, const char *when);

/*
 * A panel's processor whose Type-C route the display gate enabled: the port
 * of that route waits for it to register. If the probe fails (any error, not
 * only the route's own), disable the route, so that the port goes on without
 * it, as for a route that does not register. A deferral is not a failure: the
 * processor may still bind, and its route register, later. The port is
 * probed again with the next driver that binds.
 */
static void dcp_panel_routes_give_up(struct device *dev, int err)
{
	struct device_node *panel __free(device_node) =
		of_get_compatible_child(dev->of_node, "apple,panel-mini-led") ?:
		of_get_compatible_child(dev->of_node, "apple,panel");

	if (err == -EPROBE_DEFER || !panel ||
	    !dcp_has_available_typec_routes(dev->of_node))
		return;
	dev_err(dev, "probe failed (%d): Type-C display route disabled, its port goes on without it\n",
		err);
	dcp_typec_routes_disable_dev(dev);
}

/*
 * The external processors whose failure must not take the DRM device down:
 * T8122's, T6041's, T6050's and T8142's dcpext, and the J773g's on 27.2. One
 * that fails to probe or bind joins as an unusable pipe (ext_dead), and the
 * other displays go on without it.
 * With every processor failed the DRM device has no pipe and does not bind.
 */
static bool dcp_ext_is_failsafe(struct device *dev)
{
	const struct apple_dcp_hw_data *hw = of_device_get_match_data(dev);

	return (hw && hw->ext_failsafe) ||
	       apple_t6030_dcpext_v27_2(dev->of_node) ||
	       apple_t8132_dcpext_v27_2(dev->of_node) ||
	       dcp_h17p_external_v27(dev->of_node);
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
static int dcp_v27_dpms_prepare(struct apple_dcp *dcp, bool deep_sleep);
static void dcp_v27_dpms_complete(struct apple_dcp *dcp);
static void dcp_v27_dpms_handoff(struct apple_dcp *dcp);
static void dcp_v27_dpms_off_locked(struct apple_dcp *dcp);
static int dcp_v27_dpms_on_locked(struct apple_dcp *dcp, bool present);

/*
 * Unbind after an S2R-style stop (DPMS off, or a sleep): the firmware no longer runs
 * and RTKit refuses every message to it, so asking an endpoint to shut down only waits
 * out its timeout. Let each shutdown below find it stopped.
 */
static void dcp_unbind_stopped_fw(struct apple_dcp *dcp)
{
	struct apple_dcp_afkep *eps[] = { dcp->avep, dcp->dptxep, dcp->dptx_controller_ep,
					  dcp->ibootep, dcp->systemep, dcp->dcpavservep };

	dev_info(dcp->dev, "unbind: firmware stopped, endpoints not asked to shut down\n");
	for (int i = 0; i < ARRAY_SIZE(eps); i++)
		if (!IS_ERR_OR_NULL(eps[i]))
			complete_all(&eps[i]->stopped);
}

/* Shutdown breadcrumbs, so the console names the step a hang is in. */
static void dcp_unbind_step(struct apple_dcp *dcp, const char *step)
{
	if (system_state > SYSTEM_RUNNING)
		dev_info(dcp->dev, "unbind: %s\n", step);
}

VISIBLE_IF_KUNIT void dcp_comp_unbind(struct device *dev, struct device *main, void *data)
{
	struct apple_dcp *dcp = dev_get_drvdata(dev);

	if (!dcp)
		return;
	/* Before any return below: late firmware hotplugs must not queue the HDMI timeout. */
	dcp_hdmi_off_hold_stop(dcp);
	dcp_ext272_unbind_native(dcp);
	/* The touch screen goes back to the whole panel (panel-notch.h). */
	if (dcp->notch_rows)
		apple_panel_notch_publish(0, 0);
	/*
	 * During system shutdown, component_del() on the first DCP unbinds every
	 * other DCP before its own platform shutdown runs. Match
	 * dcp_platform_shutdown(): keep already idle-off external DCPs powered
	 * down instead of booting their firmware only to tear it back down.
	 */
	dcp_ext_idle_close(dcp, dcp_unbind_wakes_ext_idle(dcp));
	dcp_hdcp_fini(dcp);
	if (IS_ENABLED(CONFIG_APPLE_SOC_SLEEP))
		apple_sleep_v27_unregister(dev);
	/* Restore a soft-off panel while the IOMFB queue is still active. */
	dcp_v27_dpms_handoff(dcp);
	dcp_indicator_release(dcp);
	dcp_peer_forget(dcp);
	dcp_peer_idle_drain(dcp);
	dcp_peer_retire_sync();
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
	if (READ_ONCE(dcp->ext_dead) ||
	    (dcp->sleep_host_stop && READ_ONCE(dcp->s2r_fw_down) &&
	     system_state > SYSTEM_RUNNING))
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
		} else if (dcp->clamshell) {
			cancel_work_sync(&dcp->clamshell_start_work);
			dcp_lid_stop(dcp);
			/* A display on the route lets go of the pipe going away. */
			if (READ_ONCE(dcp->clamshell_free)) {
				WRITE_ONCE(dcp->clamshell_free, false);
				dcp_typec_pipeline_changed(dcp);
			}
			/* Nothing queues these any more: no lid, no hand-back, no panel away. */
			WRITE_ONCE(dcp->clamshell_panel_away, false);
			WRITE_ONCE(dcp->clamshell_leaving, NULL);
			atomic_set(&dcp->clamshell_handback, 0);
			cancel_work_sync(&dcp->clamshell_panel_work);
			cancel_work_sync(&dcp->clamshell_handback_work);
			dcp_disable_typec_work(dcp, true);
		} else if (!dcp->external) {
			dcp_disable_typec_work(dcp, false);
		}
		iomfb_v14_7_unbind(dcp);
		return;
	}

	if (dcp_is_ext26(dcp))
		cancel_work_sync(&dcp->ext26_blank_work);
	iomfb_v27_idle_cache_cancel(dcp);
	if (READ_ONCE(dcp->retain_dma)) {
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
		for (int i = 0; i < ARRAY_SIZE(dcp->v27_early_svc_ep); i++)
			afk_quiesce(READ_ONCE(dcp->v27_early_svc_ep[i]));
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

	if (READ_ONCE(dcp->s2r_fw_down))
		dcp_unbind_stopped_fw(dcp);
	dcp_unbind_step(dcp, "av");
	if (!IS_ERR_OR_NULL(dcp->avep)) {
		av_service_disconnect(dcp);
		afk_shutdown(dcp->avep);
		dcp->avep = NULL;
	}

	dcp_unbind_step(dcp, "dptx");
	dcp_fabric_shutdown_dptx(dcp);

	if (!IS_ERR_OR_NULL(dcp->dptx_controller_ep)) {
		afk_shutdown(dcp->dptx_controller_ep);
		dcp->dptx_controller_ep = NULL;
	}

	if (dcp->ibootep) {
		afk_shutdown(dcp->ibootep);
		dcp->ibootep = NULL;
	}

	dcp_unbind_step(dcp, "systemep");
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

	dcp_unbind_step(dcp, "iomfb");
	if (dcp->shmem)
		iomfb_shutdown(dcp);

	iomfb_queue_stop(dcp);
	iomfb_v27_idle_cache_release_obj(dcp);
	dcp_unbind_step(dcp, "piodma");
	/*
	 * At shutdown, DPMS off has already stopped the firmware and powered the display
	 * domains off, display DART included: destroying the piodma device detaches it
	 * from that DART, whose registers no longer answer, and the restart hangs there.
	 * The system is going down; leave the device as it is.
	 */
	if (dcp_shutdown_domains_off(dcp))
		dev_info(dcp->dev, "unbind: display powered off, piodma DART left for the restart\n");
	else
		dcp_release_piodma_iommu_dev(dcp);

	dcp_unbind_step(dcp, "backlight");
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
 * The boot loader enables the fixed output's PHY node only when it hands that
 * output over. A disabled node never registers a PHY provider, so the PHY
 * lookup would defer until the deferred probe timeout and stall the whole DRM
 * device. Report it as absent instead.
 */
static bool dcp_fixed_phy_disabled(struct device *dev)
{
	struct of_phandle_args args;
	bool disabled;
	int idx;

	idx = of_property_match_string(dev->of_node, "phy-names", "dp-phy");
	if (idx < 0)
		return false;
	if (of_parse_phandle_with_args(dev->of_node, "phys", "#phy-cells", idx, &args))
		return false;
	disabled = !of_device_is_available(args.np);
	of_node_put(args.np);
	return disabled;
}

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
 * panel is not held up either. The same for the internal panel's processor
 * (J613): its route is an extra, the panel goes on without it.
 */
static int dcp_native_routes_error(struct apple_dcp *dcp, int err)
{
	if (!dcp->external_native && !dcp_is_v14_7_panel(dcp))
		return err;
	if (err == -EPROBE_DEFER) {
		err = driver_deferred_probe_check_state(dcp->dev);
		if (err == -EPROBE_DEFER)
			return err;
	}
	if (dcp->external_native)
		dev_err(dcp->dev, "Type-C display routes unusable: %d; USB-C ports go on without this processor\n",
			err);
	else
		dev_err(dcp->dev, "Type-C display route unusable: %d; the panel goes on without it\n",
			err);
	dcp_typec_routes_disable(dcp);
	return 0;
}

/* The fixed PHY probe powered, captured when its release was registered. */
struct dcp_desktop_phy_hold {
	struct apple_dcp *dcp;
	struct phy *phy;
};

static void dcp_desktop_phy_off(void *data)
{
	struct dcp_desktop_phy_hold *hold = data;

	/* A failed wake can leave the PHY off until unbind. */
	if (hold->dcp->hib_fixed_phy_off || hold->dcp->fixed_phy_off)
		return;
	phy_power_off(hold->phy);
	phy_exit(hold->phy);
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
	struct dcp_desktop_phy_hold *hold;
	struct device *dev = dcp->dev;
	int ret;

	if (!dcp_desktop_external(dcp) || !dcp->phy)
		return 0;

	hold = devm_kmalloc(dev, sizeof(*hold), GFP_KERNEL);
	if (!hold)
		return -ENOMEM;
	hold->dcp = dcp;
	hold->phy = dcp->phy;
	ret = phy_init(dcp->phy);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to initialize dp-phy\n");
	ret = phy_power_on(dcp->phy);
	if (ret) {
		phy_exit(dcp->phy);
		return dev_err_probe(dev, ret, "Failed to power on dp-phy\n");
	}
	ret = devm_add_action_or_reset(dev, dcp_desktop_phy_off, hold);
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
static void dcp_s2r_pm_unregister(void *data);
#ifdef CONFIG_HIBERNATION
static void dcp_hib_restore_work(struct work_struct *work);
static int dcp_hib_register(struct apple_dcp *dcp);
static void dcp_hib_release(void *data);
#endif

/* A DCP node with apple,sleep-host-stop: the SoC's sleep needs the display stopped from here. */
static bool dcp_sleep_host_stop;
static bool dcp_sleep_host_stop_missing;
static struct apple_dcp *dcp_t6041_host;
/* Set by the host-driven T6041 stop once every DCP is down; see dcp_t6041_s2r_step(). */
static bool dcp_t6041_down;
static bool dcp_t6041_words;
/* Set while the internal T6041 DCP firmware / main_chain power words are down. */
static bool dcp_t6041_internal_down;
static bool dcp_t6041_internal_words;
static bool dcp_t6041_s2idle_down;

static void dcp_t6041_host_release(void *data)
{
	struct apple_dcp *dcp = data;

	if (READ_ONCE(dcp_t6041_host) == dcp) {
		WRITE_ONCE(dcp_sleep_host_stop, false);
		WRITE_ONCE(dcp_t6041_host, NULL);
		WRITE_ONCE(dcp_t6041_down, false);
		dcp_t6041_words = false;
		WRITE_ONCE(dcp_t6041_internal_down, false);
		dcp_t6041_internal_words = false;
		dcp_t6041_s2idle_down = false;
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
	if (!chain->is_main) {
		struct device_node *dcp_np __free(device_node) =
			of_parse_phandle(child, "apple,dcp", 0);

		if (dcp_np)
			chain->dcp = dcp_np->phandle;
	}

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

	if ((chain->is_main || pwr->relink_ext || chain->dcp) && count > 3) {
		chain->child_saved = devm_kcalloc(dev, count - 3, sizeof(*chain->child_saved),
						  GFP_KERNEL);
		if (!chain->child_saved)
			return -ENOMEM;
	}

	return 0;
}

/*
 * Per-compatible data for apple,display-power. Another SoC only adds a table
 * entry; the general mapping code stays generic.
 */
struct dcp_display_power_data {
	/* The sleep takes the external links down and back, and restarts them. */
	bool relink_ext;
};

static const struct dcp_display_power_data dcp_display_power_t6041 = {
};

static const struct dcp_display_power_data dcp_display_power_t6040 = {
	.relink_ext = true,
};

static const struct of_device_id dcp_display_power_of_match[] = {
	{ .compatible = "apple,t6040-display-power", .data = &dcp_display_power_t6040 },
	{ .compatible = "apple,t6041-display-power", .data = &dcp_display_power_t6041 },
	{ }
};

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
	const struct of_device_id *id;
	const struct dcp_display_power_data *pdata;

	if (!np)
		return -ENODEV;
	id = of_match_node(dcp_display_power_of_match, np);
	if (!id)
		return -EINVAL;
	/* Per-compatible data: another SoC only adds a table entry. */
	pdata = id->data;
	pwr->relink_ext = pdata && pdata->relink_ext;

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
 * - no DPTX endpoint: its firmware advertises DPTX_CONTROLLER_ENDPOINT and
 *   DPTX_ENDPOINT, so dcp_v27_dptx_layout() opens the controller on the
 *   first and the ports on the second, where the 27.2 image serves them
 *   (DPTX_ENDPOINT_V2 announces nothing).
 * - s2r_ext: its deep-sleep stop and start (dcp_s2r_ext_suspend()), with the
 *   power words from the device tree; without them it keeps running and its
 *   deep sleep is refused.
 */
static const struct apple_dcp_hw_data apple_dcp_hw_t8132_dcpext_v27 = {
	.external_processor = true,
	.pinned_dual_stream = true,
	.firmware_dma_bits = 41,
	.num_dptx_ports = 2,
	.adopt_live_session = true,
	.firmware_compat = DCP_FIRMWARE_V_27_0,
	.sink_metadata_edid = true,
	/* Its sleep stop and start, with the power words from the device tree. */
	.s2r_ext = true,
	.s2r_no_secure_port = true,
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
 * - v27_idle_cache: static-frame idle caching reaches active state 4 with
 *   measured display power savings on J713.
 */
static const struct apple_dcp_hw_data apple_dcp_hw_t8132_v27 = {
	.firmware_dma_bits = 41,
	.num_dptx_ports = 0,
	.adopt_live_session = true,
	.firmware_compat = DCP_FIRMWARE_V_27_0,
	.s2r = true,
	.s2r_no_secure_port = true,
	.afk_name_fallback = true,
	.v27_idle_cache = true,
};

/*
 * Which primaries see XRGB's X byte blended as alpha (dcp->xrgb_alpha_only,
 * dcp->xrgb_x_alpha), from the final method profile, the firmware and the
 * match data (hw.fw27_xrgb_alpha_only, hw.fw27_xrgb_x_alpha).
 *
 * T8142 and T6041 run firmware 27 outside the H17G profile and blend
 * XRGB's fourth byte as straight alpha all the same (on AGX, B8G8R8X8
 * leaves PBE Swizzle A at channel 0, storing X = R and turning R = 0 blues
 * and cyans black on the panel): their primaries offer alpha formats only.
 * The T6050 panel blends it as alpha too but offers XRGB: the K114s blend
 * CRC of X = 0 is opaque black (linux#4453). The T8152 panel (J804) blends
 * it too and takes the property. These are the DCPs that send the opaque-X
 * property (iomfb_v27_opaque_x_id()).
 */
VISIBLE_IF_KUNIT void dcp_set_xrgb_alpha(struct apple_dcp *dcp,
					 enum dcp_firmware_version fw_compat)
{
	bool fw27 = fw_compat == DCP_FIRMWARE_V_27_0;

	dcp->xrgb_alpha_only =
		dcp->hw.iomfb_method_profile == DCP_IOMFB_METHODS_H17G ||
		(fw27 && dcp->hw.fw27_xrgb_alpha_only);
	dcp->xrgb_x_alpha = dcp->xrgb_alpha_only ||
		(fw27 && dcp->hw.fw27_xrgb_x_alpha);
}

/*
 * apple,display-lost-in-deep-sleep: a display attached to this processor is not
 * known to come back from a deep sleep. While one is, a deep sleep becomes s2idle
 * before anything is frozen (the sleep driver's deep veto list). Attached means a
 * DisplayPort alt-mode route held for it, a USB-C display link, a connector that
 * reports a display, or a high HDMI hot plug line. A monitor that leaves the port when
 * it is switched off or put in standby takes all of them with it, as an unplug does,
 * and the sleep stays deep.
 */
static bool dcp_deep_sleep_hdmi_attached(struct apple_dcp *dcp)
{
	KUNIT_STATIC_STUB_REDIRECT(dcp_deep_sleep_hdmi_attached, dcp);
	return dcp->hdmi_hpd && gpiod_get_value_cansleep(dcp->hdmi_hpd) > 0;
}

static bool dcp_deep_sleep_loses_display(struct device *dev)
{
	struct apple_dcp *dcp = dev_get_drvdata(dev);
	struct apple_connector *con;

	if (!dcp)
		return false;
	con = READ_ONCE(dcp->connector);
	if (!READ_ONCE(dcp->active_typec_route) && !READ_ONCE(dcp->typec_cable_connected) &&
	    !(con && READ_ONCE(con->connected)) && !dcp_deep_sleep_hdmi_attached(dcp))
		return false;
	dev_info(dev, "a display is attached and would not come back from a deep sleep\n");
	return true;
}

static int dcp_deep_sleep_veto_init(struct device *dev)
{
	if (!of_property_read_bool(dev->of_node, "apple,display-lost-in-deep-sleep"))
		return 0;
	return devm_apple_sleep_deep_veto(dev, dcp_deep_sleep_loses_display);
}

static const struct apple_dcp_hw_data apple_dcp_hw_t8140_dcpext_v27;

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
	if (hw->iomfb_method_profile == DCP_IOMFB_METHODS_H17P_EXTERNAL &&
	    !dcp_h17p_external_supported(dev->of_node) &&
	    !dcp_h17p_external_v27(dev->of_node)) {
		dev_err(dev, "Unsupported external display hardware or firmware handoff\n");
		dcp_typec_routes_disable_dev(dev);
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
	if (hw->expected_regs &&
	    (fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP || fw_compat == DCP_FIRMWARE_V_27_0)) {
		ret = dcp_validate_expected_regs(dev, hw);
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
	dcp_indicator_init(dcp);
	ret = devm_add_action_or_reset(dev, dcp_release_context, dcp);
	if (ret)
		return ret;

	INIT_LIST_HEAD(&dcp->swapped_out_fbs);
	mutex_init(&dcp->swapped_out_fbs_lock);
	mutex_init(&dcp->ext_idle_lock);
	INIT_DELAYED_WORK(&dcp->ext_idle_wq, dcp_ext_idle_off_work);
	dcp->ext_idle_initialized = true;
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
	} else if (of_property_present(dev->of_node, "apple,panel-width-mm")) {
		/* Its node describes the panel itself, without a child. */
		dcp->panel_identity = devm_kzalloc(dev, sizeof(*dcp->panel_identity),
						   GFP_KERNEL);
		if (!dcp->panel_identity)
			return -ENOMEM;
	}
	if (fw_compat == DCP_FIRMWARE_V_27_0) {
		char compat_str[DCP_FW_VERSION_STR_LEN];

		/* Checked by dcp_check_firmware_version(). */
		dcp_read_fw_version(dev, "apple,firmware-compat", compat_str);
		/* dcp->hw is filled in later; the variant is the match data's. */
		dcp->v27_methods = iomfb_v27_variant_methods(compat_str,
							     hw->v27_variant);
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
	dcp->ext_failsafe = dcp_ext_is_failsafe(dev);
	dcp->dcpext = of_device_is_compatible(dev->of_node, "apple,dcpext");
	dcp->external = hw->ext_session_14_7 &&
			!(fw_compat == DCP_FIRMWARE_V_27_0 &&
			  ((apple_t6030_dcpext_v27_2(dev->of_node) &&
			    dcp_t6030_ext_native(dev->of_node)) ||
			   apple_t6031_dcpext_v27_2(dev->of_node)));
	dcp->desktop_external = dcp_desktop_external_node(dev);
	dcp->external_native = dcp->external && dcp_t6030_ext_native(dev->of_node);
	/*
	 * Internal panel processors suspend and resume asynchronously, waiting only
	 * for their suppliers (DARTs, mailbox, power domains) through device links.
	 * The DRM device is a consumer of every DCP (apple_drv.c), so it still
	 * suspends before this processor and resumes after it. External processors
	 * and host-stopped display groups stay synchronous.
	 */
	if (dcp->panel_identity && !dcp->external && !dcp->dcpext &&
	    !of_property_read_bool(dev->of_node, "apple,sleep-host-stop"))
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
	mutex_init(&dcp->dptx_gate_lock);
	dcp_fabric_init(dcp);
	spin_lock_init(&dcp->mode_state.lock);
	spin_lock_init(&dcp->metadata.lock);
	spin_lock_init(&dcp->hdr.lock);
	spin_lock_init(&dcp->afk_tx_lock);
	dcp->active_color.score = -1;
	mutex_init(&dcp->dcpavserv.lock);
	INIT_WORK(&dcp->dcpavserv.close_wq, dcpavserv_close_work);
	ret = dcpavserv_edid_retry_init(dcp);
	if (ret)
		return ret;
	dcp->hw = *(struct apple_dcp_hw_data *)of_device_get_match_data(dev);
	dcp_apply_dt_profile(dcp);
	/*
	 * v27_early_stop's layout has no DART streams: firmware 26.6's sleep takes
	 * them from its own (dcp_v26_find_darts()).
	 */
	if (dcp->hw.v27_early_stop && fw_compat != DCP_FIRMWARE_V_27_0)
		dcp->hw.s2r_layout = NULL;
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
		/* Its stop and start are this firmware's, not 14.7's or 26.6's. */
		dcp->hw.s2r_ext = true;
		dcp->hw.s2r_dart_save_restore = true;
	}
	if (fw_compat == DCP_FIRMWARE_V_27_0 &&
	    of_device_is_compatible(dev->of_node, "apple,t6030-dcpext") &&
	    !dcp->external) {
		if (!dcp->hw.firmware_dma_bits)
			dcp->hw.firmware_dma_bits = 41;
		dcp->hw.num_dptx_ports = 2;
		dcp->hw.afk_name_fallback = true;
		dcp->hw.fw_14_7_endpoints = false;
		dcp->hw.adopt_live_session = false;
		dcp->hw.no_ext_idle = true;
		ret = dcp_ext272_init_native(dcp);
		if (ret)
			return ret;
	}
	if (fw_compat == DCP_FIRMWARE_V_27_0 &&
	    of_device_is_compatible(dev->of_node, "apple,t6031-dcpext") &&
	    !dcp->external) {
		if (!dcp->hw.firmware_dma_bits)
			dcp->hw.firmware_dma_bits = 41;
		dcp->hw.num_dptx_ports = 2;
		dcp->hw.fw_14_7_endpoints = false;
		dcp->hw.adopt_live_session = false;
		if (of_property_present(dev->of_node, "apple,ext-idle-power")) {
			ret = dcp_ext272_init_native(dcp);
			if (ret == -EOPNOTSUPP)
				dev_info(dev, "ext272: deep sleep unavailable, continuing without external S2R\n");
			else if (ret)
				return ret;
		}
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
		/*
		 * The DCPAV service, so HDR10 metadata and the sink's EDID, is on
		 * the same endpoint as on T6050. Firmware 26.x keeps its own
		 * start (dcp_start_desktop_external()).
		 */
		dcp->hw.dpavserv_endpoint = DPAVSERV_ENDPOINT_V2;
	}
	if (fw_compat == DCP_FIRMWARE_V_27_0 &&
	    of_device_is_compatible(dev->of_node, "apple,t8140-dcpext")) {
		dcp->hw = apple_dcp_hw_t8140_dcpext_v27;
		dcp->dcpext = true;
	}
	if (fw_compat == DCP_FIRMWARE_V_27_0 &&
	    of_device_is_compatible(dev->of_node, "apple,t8132-dcpext")) {
		dcp->hw = apple_dcp_hw_t8132_dcpext_v27;
		/*
		 * An external processor, though its node has no apple,dcpext: on
		 * the M4 firmware it is adopted outside the DRM device, see
		 * dcp_platform_probe_t8132_ext(). On firmware 27 it is an
		 * ordinary external pipe, with its DPTX services where its
		 * firmware advertises them (dcp_v27_dptx_layout()).
		 */
		dcp->dcpext = true;
	}
	if (fw_compat == DCP_FIRMWARE_V_27_0 &&
	    of_device_is_compatible(dev->of_node, "apple,t8132-dcp"))
		dcp->hw = apple_dcp_hw_t8132_v27;
	dcp_set_xrgb_alpha(dcp, fw_compat);
	/* Without a static layout the stop needs a device tree power layout. */
	if (dcp->hw.s2r && !dcp->hw.s2r_layout &&
	    !of_property_present(dev->of_node, "apple,display-power"))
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
	dcp->scaling_mode = dcp_default_scaling_mode(dcp->fixed_connector_type);
	of_property_read_u32(dev->of_node, "apple,dcp-index", &dcp->index);
	if (dcp->hw.t6020_tunnel_flow && dcp->hw.external_processor)
		dcp_s2r_t6020_ext_init(dcp);
	dcp_s2r_gate_static_layout(dcp);
	if (dcp->hw.s2r_indexed_layouts &&
	    (dcp->index < 1 || dcp->index > dcp->hw.s2r_indexed_layouts))
		return dev_err_probe(dev, -EINVAL, "invalid external display index\n");
	of_property_read_u32(dev->of_node, "apple,dcp-endpoint", &dcp->peer_endpoint);
	dcp->fw27_vrr_live = of_property_read_bool(dev->of_node, "apple,fw27-vrr-live");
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
	init_completion(&dcp->s2r_13_5_a500_done);
	init_waitqueue_head(&dcp->typec_fw_wq);
	init_completion(&dcp->typec_iomfb_hpd_ready);
	INIT_DELAYED_WORK(&dcp->typec_reconnect_wq,
			  dcp_typec_reconnect_work);
	INIT_DELAYED_WORK(&dcp->hdmi_off_unplug_wq, dcp_hdmi_off_unplug_work);
	mutex_init(&dcp->hdmi_off_lock);
	dcp->hdmi_off_ready = true;
	INIT_DELAYED_WORK(&dcp->link_recovery_wq, dcp_link_recovery_work);
	mutex_init(&dcp->tb_event_lock);
	INIT_WORK(&dcp->tb_event_work, dcp_tb_event_work);
	INIT_WORK(&dcp->t8132_port_work, dcp_t8132_port_work);
	INIT_DELAYED_WORK(&dcp->hotplug_retrain_retry_wq,
			  dcp_hotplug_retrain_retry_work);
	INIT_DELAYED_WORK(&dcp->placeholder_edid_wq,
			  dcp_placeholder_edid_work);
	INIT_DELAYED_WORK(&dcp->typec_relink_wq, dcp_typec_relink_work);
	INIT_DELAYED_WORK(&dcp->typec_dropped_wq, dcp_typec_dropped_work);
	spin_lock_init(&dcp->relink_lock);
	INIT_DELAYED_WORK(&dcp->announce_wq, dcp_announce_work);
	INIT_DELAYED_WORK(&dcp->bl_fallback_wq, dcp_work_backlight_fallback);
	/* System sleep and shutdown cancel these even if no bind succeeded. */
	INIT_WORK(&dcp->vblank_wq, dcp_delayed_vblank);
#ifdef CONFIG_HIBERNATION
	INIT_WORK(&dcp->hib_restore_work, dcp_hib_restore_work);
	/*
	 * From probe: the notifier flushes a restart before the next sleep,
	 * replays a link given back for a hibernation that failed, and is in
	 * the image for the restore.
	 */
	if (fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP ||
	    (fw_compat == DCP_FIRMWARE_V_13_5 && dcp->hw.hib_restart_13_5)) {
		ret = dcp_hib_register(dcp);
		if (ret)
			return dev_err_probe(dev, ret, "no PM notifier\n");
	}
#endif
	INIT_DELAYED_WORK(&dcp->swap_watchdog_wq, dcp_swap_watchdog);
	INIT_WORK(&dcp->s2r_prewarm_work, dcp_s2r_prewarm_work);
	INIT_WORK(&dcp->ext_link_work, dcp_ext_link_work);
	INIT_DELAYED_WORK(&dcp->ext_plug_wq, dcp_ext_plug_work);
	INIT_DELAYED_WORK(&dcp->s2r_prewarm_off_wq, dcp_s2r_prewarm_off_work);
	INIT_DELAYED_WORK(&dcp->dpms_ext_wq, dcp_dpms_ext_work);
	mutex_init(&dcp->s2r_prewarm_lock);
	ret = dcp_ext_hold_register(dcp);
	if (ret)
		return ret;
	INIT_WORK(&dcp->bl_register_wq, dcp_work_register_backlight);
	INIT_WORK(&dcp->bl_update_wq, dcp_work_update_backlight);
	mutex_init(&dcp->bl_register_mutex);
	/* Balanced by enable at successful component bind. */
	disable_delayed_work(&dcp->typec_reconnect_wq);
	disable_delayed_work(&dcp->placeholder_edid_wq);
	disable_delayed_work(&dcp->typec_relink_wq);
	disable_delayed_work(&dcp->typec_dropped_wq);
	disable_delayed_work(&dcp->announce_wq);
	disable_delayed_work(&dcp->link_recovery_wq);
	disable_work(&dcp->tb_event_work);
	disable_work(&dcp->t8132_port_work);
	disable_delayed_work(&dcp->hotplug_retrain_retry_wq);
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

	ret = dcp_deep_sleep_veto_init(dev);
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
		if (dcp->hw.external_processor) {
			ret = dcp_pin_live_session(dcp);
			if (!ret)
				ret = iomfb_m4_adopt_external(dcp);
			if (!ret) {
				dcp_t8132_ext_routes(dcp);
				iomfb_m4_ext_idle_kick(dcp);
			}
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

	/* TEST: the 27.2 image's idle-only session; nothing below applies to it. */
	if (dcp->external && fw_compat == DCP_FIRMWARE_V_27_0)
		return dcp_ext272_probe(dcp);

	if (dcp->external_native && dcp_fixed_phy_disabled(dev))
		dcp->phy = ERR_PTR(-ENODEV);
	else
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
	if (!of_property_present(dev->of_node, "apple,iomfb-surfaces")) {
		dev_warn_once(dev,
			      "DT missing apple,iomfb-surfaces; assuming legacy surface layout\n");
		num_surfs = 0;
	} else {
		num_surfs = of_property_count_elems_of_size(dev->of_node,
						    "apple,iomfb-surfaces",
						    sizeof(u32));
	}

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

	/*
	 * A loader that names surface zero rather than enabling it: one surface,
	 * described as apple,iomfb-surfaces = 0 (the J700's T8140 DCP).
	 */
	if (of_device_is_compatible(dev->of_node, "apple,t8140-dcp") &&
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
	/* The panel's pipe with a Type-C route that the display gate enabled. */
	dcp->clamshell = dcp_is_v14_7_panel(dcp) && dcp->nr_typec_routes;
	if (dcp->clamshell) {
		INIT_WORK(&dcp->clamshell_start_work, dcp_clamshell_start);
		INIT_WORK(&dcp->clamshell_panel_work, dcp_clamshell_panel_work);
		INIT_WORK(&dcp->clamshell_handback_work, dcp_clamshell_handback_work);
	}

	ret = dcp_s2r_pm_register(dcp);
	if (ret)
		return ret;

	if (!dcp_ext_idle_capable(dcp)) {
		ret = dcp_fabric_pmp_probe(dcp);
		if (ret)
			return ret;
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
	dcp_indicator_init(dcp);
	ret = devm_add_action_or_reset(dev, dcp_release_context, dcp);
	if (ret)
		return ret;
	dcp->dev = dev;
	spin_lock_init(&dcp->afk_tx_lock);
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

	/*
	 * The restore kernel must not start DCP firmware before the image is
	 * loaded: freezing a just-bound DCP around the jump leaves the
	 * coprocessor running against overwritten Linux state.  Defer until
	 * software_resume() has either jumped or given up.
	 */
	if (pm_hibernate_resume_pending())
		return -EPROBE_DEFER;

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
	if (!dcp_ext_is_failsafe(dev)) {
		ret = dcp_platform_probe_pipe(pdev);
		if (ret)
			dcp_panel_routes_give_up(dev, ret);
		return ret;
	}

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
	dcp_indicator_init(dcp);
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
		/*
		 * Unregister PM notifiers (and cancel hib_restore_work) before
		 * cancelling works or tearing down idle/component state: the
		 * devm actions otherwise run only after .remove() returns.
		 */
		dcp_s2r_pm_unregister(dcp);
#ifdef CONFIG_HIBERNATION
		dcp_hib_release(dcp);
#endif
		dcp_ext_hold_unregister(dcp);
		dcp_ext_release(dcp);
		cancel_work_sync(&dcp->s2r_prewarm_work);
		cancel_work_sync(&dcp->ext_link_work);
		cancel_delayed_work_sync(&dcp->ext_plug_wq);
		cancel_delayed_work_sync(&dcp->s2r_prewarm_off_wq);
		cancel_delayed_work_sync(&dcp->dpms_ext_wq);
		dcp_hdmi_off_hold_stop(dcp);
		if (system_state == SYSTEM_RUNNING && dcp->sleep_host_stop &&
		    dcp->dpms_powered_off)
			dcp_dpms_power_on(dcp);
		dcp_ext_idle_close(dcp, true);
	}
	/* Registration pins callback/provider lifetimes until same-task scope end. */
	if (IS_ENABLED(CONFIG_APPLE_SOC_SLEEP))
		apple_sleep_v27_unregister(&pdev->dev);

	/* TEST: the 27.2 idle-only session never joined anything; its DMA stays retained. */
	if (dcp && dcp->ext272 && dcp->external) {
		iomfb_queue_stop(dcp);
		return;
	}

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
		if (dcp) {
			disable_delayed_work_sync(&dcp->typec_reconnect_wq);
			iomfb_m4_ext_idle_close(dcp, true);
		}
		return;
	}
	component_del(&pdev->dev, &dcp_comp_ops);
	if (dcp) {
		dcp_peer_forget(dcp);
		dcp_peer_retire_sync();
	}
	if (dcp && dcp->fw_compat == DCP_FIRMWARE_V_26_6)
		iomfb_v26_6_unbind(dcp);
	/* Unbind does not wait for RTKit callbacks, or run if bind failed late. */
	if (dcp && dcp->fw_compat == DCP_FIRMWARE_V_14_7)
		iomfb_v14_7_remove(dcp);
}

/* A refused takeover left the DCP running untouched, see apple_drv.c. */
#ifdef CONFIG_HIBERNATION
/*
 * From PM_HIBERNATION_PREPARE/PM_RESTORE_PREPARE to
 * PM_POST_HIBERNATION/PM_POST_RESTORE, whatever /sys/power/disk says
 * (shutdown, platform, reboot, suspend): see dcp_hib_global_notify().
 * Set in the image as well.
 */
static bool dcp_hib_in_progress;

static bool dcp_hibernating(void)
{
	return READ_ONCE(dcp_hib_in_progress);
}

static int dcp_hib_prepare(struct apple_dcp *dcp);
static bool dcp_t6041_hib_capable(void);
#else
static bool dcp_hibernating(void)
{
	return false;
}
#endif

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
	if (dcp)
		dcp_v27_dpms_handoff(dcp);

	dcp_ext_idle_close(dcp, dcp && dcp->t6041_ext_idle && !dcp_hibernating());

	/*
	 * The S4 power-off after the image is on disk: the compositor is
	 * frozen, and the DRM/component teardown below waits on it.  The next
	 * boot restarts the firmware anyway, so only stop host submissions,
	 * as for a live session that has no stop sequence.
	 */
	if (dcp && dcp_hibernating()) {
		pr_emerg("dcp: hibernation power-off, skipping teardown\n");
		iomfb_queue_stop(dcp);
		cancel_delayed_work_sync(&dcp->bl_fallback_wq);
		dcp_backlight_stop(dcp);
		cancel_work_sync(&dcp->bl_register_wq);
		cancel_work_sync(&dcp->bl_update_wq);
		return;
	}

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
	if (dcp) {
		dcp_peer_forget(dcp);
		dcp_peer_retire_sync();
	}
}

/*
 * The display stays powered across system sleep, and the blanking present
 * queued by the DRM and backlight suspend handlers must reach the firmware
 * before its mailbox interrupt is suspended.
 */
static void dcp_drain_for_sleep_opts(struct apple_dcp *dcp, bool flush_bl)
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
		if (flush_bl && dcp_has_panel(dcp))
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

static void dcp_drain_for_sleep(struct apple_dcp *dcp)
{
	dcp_drain_for_sleep_opts(dcp, true);
}

/* An EDR step must not kick a present once the mailbox stops for sleep. The
 * tick re-arms while a present with a surface is prepared (dcp_edr_prepare_v27),
 * so every suspend path cancels it as its last step before the firmware goes
 * down or the mailbox is held, and nothing between cancel and stop can arm it
 * again.
 */
static void dcp_edr_tick_stop(struct apple_dcp *dcp)
{
	WRITE_ONCE(dcp->edr_ramping, false);
	cancel_delayed_work_sync(&dcp->iomfb.edr_tick);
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

	if (READ_ONCE(dcp->v27_dpms_soft_off)) {
		/* Panel is already soft-powered off with presentation paused. */
		apple_rtkit_hold_rx(dcp->rtk);
		dcp->rx_held = true;
		return;
	}

	iomfb_pause_presentation(dcp, true);
	if (iomfb_queue_settle(dcp, msecs_to_jiffies(500))) {
		iomfb_pause_presentation(dcp, false);
		return;
	}
	/*
	 * Only after the settle: a tick in flight can queue a brightness
	 * present that re-arms it, and nothing may kick once RX is held.
	 */
	dcp_edr_tick_stop(dcp);
	apple_rtkit_hold_rx(dcp->rtk);
	dcp->rx_held = true;
}

static void dcp_release_after_sleep(struct apple_dcp *dcp)
{
	if (!dcp->rx_held)
		return;
	dcp->rx_held = false;
	apple_rtkit_resume_rx(dcp->rtk);
	if (!READ_ONCE(dcp->v27_dpms_soft_off))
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
			(dcp->rtk && apple_rtkit_is_running(dcp->rtk))) ?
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
static bool dcp_v27_early_selected(struct apple_dcp *dcp);
static bool dcp_v27_sleep_active(struct apple_dcp *dcp);
static void dcp_v27_sleep_invalidate(struct apple_dcp *dcp);

static int dcp_platform_prepare(struct device *dev)
{
	struct apple_dcp *dcp = dev_get_drvdata(dev);
	const char *why;
	bool deep = dcp && pm_suspend_via_firmware();
	bool deep_v27 = deep && dcp_v27_sleep_selected(dcp);
	int ret;

#ifdef CONFIG_HIBERNATION
	if (dcp_hibernating()) {
		ret = dcp_hib_prepare(dcp);
		if (ret)
			return ret;
	}
#endif

	/* TEST: the 27.2 idle-only session has no display to refuse the sleep for. */
	if (dcp->ext272)
		return 0;

	if (READ_ONCE(dcp->sleep_cold_stopped))
		return 0;

	if (dcp) {
		/* Both stop paths power the panel back on before PM complete. */
		bool early = deep && dcp_v27_early_selected(dcp);

		ret = dcp_v27_dpms_prepare(dcp, deep_v27 || early);
		if (ret)
			return ret;
	}

	if (deep_v27) {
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
	if (dcp_is_iboot(dcp) || READ_ONCE(dcp->sleep_cold_stopped))
		return;
	if (dcp && dcp->ext272) {
		dcp_ext272_dark_finish(dcp);
		return;
	}
	if (dcp)
		dcp_v27_dpms_complete(dcp);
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
/* A late power-off's D572 and reply, in D572 timeouts: see dcp_s2r_quiesce(). */
#define DCP_S2R_LATE_OFF_FACTOR	3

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
 * T8140's external display processor (DISPEXT0): PMGR power words and
 * pmc-dcp matching dcp_s2r_ext_domains_on(), with dart-dcpext0 streams
 * 23/24 and dart-dispext0 streams 0/16.
 */
static const struct dcp_s2r_layout dcp_s2r_t8140_ext = {
	.disp_cpu = 0x328,
	.disp_fe = 0x320,
	.disp_sys = 0x288,
	.dcp_streams = BIT(23) | BIT(24),
	.disp_streams = BIT(0) | BIT(16),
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

static const struct dcp_s2r_layout dcp_s2r_t8112 = {
	.disp_cpu = 0x10000,
	.disp_fe = 0x378,
	.disp_sys = 0x370,
	.dcp_streams = BIT(5),
	.disp_streams = BIT(0) | BIT(4),
};

static const struct dcp_s2r_layout dcp_s2r_t8112_ext = {
	.disp_cpu = 0x3c8,
	.disp_fe = 0x388,
	.disp_sys = 0x380,
	.dcp_streams = BIT(5),
	.disp_streams = BIT(0) | BIT(4),
};

static const struct dcp_s2r_layout dcp_s2r_t6020 = {
	.disp_cpu = 0x1d8,
	.disp_fe = 0x1d0,
	.disp_sys = 0x1b0,
	.dcp_streams = BIT(5),
	.disp_streams = BIT(0) | BIT(4),
};

static const struct dcp_s2r_layout dcp_s2r_t6020_ext[] = {
	{ .disp_cpu = 0x2d8, .disp_fe = 0x2c0, .disp_sys = 0x258,
	  .dcp_streams = BIT(5), .disp_streams = BIT(0) | BIT(4) },
	{ .disp_cpu = 0x2b8, .disp_fe = 0x2b0, .disp_sys = 0x248,
	  .dcp_streams = BIT(5), .disp_streams = BIT(0) | BIT(4) },
};

/*
 * T6030's, from the J516s ADT's PMGR devices (DISP_CPU, DISP_FE and DISP_SYS) and DISP_CPU's
 * two retention words in the PMGR's power gates, which macOS 27.2 writes on J516s as T8140's
 * around every DCP stop and start (t29-mac-t331cap-8B9ClHbz). No pmc-dcp word, as on T8142.
 * Its sleep's DART hold keeps the streams that are enabled (apple_dart_v27_cycle_off()).
 */
static const struct dcp_s2r_layout dcp_s2r_t6030 = {
	.disp_cpu = 0x10000,
	.disp_fe = 0x258,
	.disp_sys = 0x1c0,
	.ret_ff = 0xe6c,
	.ret_mem = 0xe90,
	.pmc_dcp = false,
};

/*
 * T8122's internal and external display power words from the ADT/PMGR
 * (DISP_CPU/FE/SYS with its flip-flop and SRAM retention words, and
 * DISPEXT_CPU/FE/SYS with its DART streams). No pmc-dcp word.
 */
static const struct dcp_s2r_layout dcp_s2r_t8122 = {
	.disp_cpu = 0x10000,
	.disp_fe = 0x208,
	.disp_sys = 0x1d8,
	.ret_ff = 0xcac,
	.ret_mem = 0xcd0,
	.pmc_dcp = false,
};

static const struct dcp_s2r_layout dcp_s2r_t8122_ext = {
	.disp_cpu = 0x488,
	.disp_fe = 0x480,
	.disp_sys = 0x410,
	.dcp_streams = BIT(5),
	.disp_streams = BIT(0) | BIT(4),
	.pmc_dcp = false,
};

/*
 * T6000's internal and external display power words from the PMGR nodes
 * (pmgr_east DISP0_CPU0/FE, pmgr DISPEXT0/1_CPU0/FE, pmgr_south DISPEXT2/3_CPU0/FE),
 * with no DISP_SYS or retention words and the same DART stream layout as T8103.
 */
static const struct dcp_s2r_layout dcp_s2r_t6000 = {
	.disp_cpu = 0x350,
	.disp_fe = 0x328,
	.dcp_streams = BIT(0),
	.disp_streams = BIT(0) | BIT(4),
};

static const struct dcp_s2r_layout dcp_s2r_t6000_ext[] = {
	{ .disp_cpu = 0x280, .disp_fe = 0x258,
	  .dcp_streams = BIT(0), .disp_streams = BIT(0) | BIT(4) },
	{ .disp_cpu = 0x2a8, .disp_fe = 0x260,
	  .dcp_streams = BIT(0), .disp_streams = BIT(0) | BIT(4) },
	{ .disp_cpu = 0x1e8, .disp_fe = 0x1d0,
	  .dcp_streams = BIT(0), .disp_streams = BIT(0) | BIT(4) },
	{ .disp_cpu = 0x228, .disp_fe = 0x210,
	  .dcp_streams = BIT(0), .disp_streams = BIT(0) | BIT(4) },
};

/* TEST: J813 external processors, ADT DISPEXT0/1 power words. */
static const struct dcp_s2r_layout dcp_s2r_t8142_ext[] = {
	{ .disp_cpu = 0x428, .disp_fe = 0x418, .disp_sys = 0x308,
	  .dcp_streams = BIT(23) | BIT(24), .disp_streams = BIT(0) | BIT(16) },
	{ .disp_cpu = 0x3b8, .disp_fe = 0x3a8, .disp_sys = 0x2b8,
	  .dcp_streams = BIT(23) | BIT(24), .disp_streams = BIT(0) | BIT(16) },
};

static void dcp_s2r_t6020_ext_init(struct apple_dcp *dcp)
{
	if (dcp->index >= 1 && dcp->index <= ARRAY_SIZE(dcp_s2r_t6020_ext)) {
		dcp->hw.s2r_layout = &dcp_s2r_t6020_ext[dcp->index - 1];
		dcp->hw.s2r_ext = true;
		return;
	}

	/*
	 * DISPEXT2/3 have their own PMGR bank. Take the three words from this
	 * processor's domain chain only when its display-power window agrees.
	 * On firmware 27, populate the T602x DART streams and arm s2r_ext under
	 * the same s2r_sleep_tested_compat gate as DISPEXT0/1.
	 */
	if ((dcp->index == 3 || dcp->index == 4) &&
	    (dcp->fw_compat == DCP_FIRMWARE_V_13_5 ||
	     dcp->fw_compat == DCP_FIRMWARE_V_27_0) &&
	    !dcp_s2r_layout_from_dt(dcp, true)) {
		dcp->s2r_dt_layout.dcp_streams = BIT(5);
		dcp->s2r_dt_layout.disp_streams = BIT(0) | BIT(4);
		dcp->hw.s2r_layout = &dcp->s2r_dt_layout;
		if (dcp->fw_compat == DCP_FIRMWARE_V_27_0)
			dcp->hw.s2r_ext = true;
	}
}

/*
 * An external DCP powered by its layout's words (a static table such as T8142's or
 * T8103's, or the device tree's), not by the fixed DISPEXT0 sequence of the
 * firmware-12 external DCPs.
 */
static bool dcp_s2r_ext_by_layout(struct apple_dcp *dcp)
{
	return dcp->hw.s2r_layout || dcp->s2r_dt_layout_ok;
}

static const struct dcp_s2r_layout *dcp_s2r_layout(struct apple_dcp *dcp)
{
	if (dcp->hw.s2r_layout && dcp->hw.s2r_indexed_layouts &&
	    dcp->index >= 1 && dcp->index <= dcp->hw.s2r_indexed_layouts)
		return &dcp->hw.s2r_layout[dcp->index - 1];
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
	KUNIT_STATIC_STUB_REDIRECT(dcp_s2r_put_darts, dcp);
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

	KUNIT_STATIC_STUB_REDIRECT(dcp_s2r_find_darts, dcp);
	/* A suspend that failed after an earlier lookup still holds those. */
	dcp_s2r_put_darts(dcp);
	dcp->s2r_dcp_dart = dcp_s2r_find_dart(dcp->dev->of_node);
	piodma = of_get_child_by_name(dcp->dev->of_node, "piodma");
	if (piodma) {
		dcp->s2r_disp_dart = dcp_s2r_find_dart(piodma);
		of_node_put(piodma);
	}
}

/*
 * A device in the external display island that may still touch its registers
 * on its own: not bound yet (its probe and IOMMU link resume it), or not
 * runtime-suspended (the DART saves its registers when it suspends).
 */
static bool dcp_island_dev_busy(struct device *dev)
{
	return !device_is_bound(dev) || !pm_runtime_status_suspended(dev);
}

/*
 * The DP audio ADMAC and its DART sit in the external display island that the
 * idle power-off below cuts with direct PMGR writes, in their own genpd
 * domain. Cutting the island while either may still access its registers
 * makes that access an SError. Find them through the DCP's graph link to its
 * dpaudio node (dmas, iommus); a disabled node has no device and is skipped.
 */
static bool dcp_audio_dma_busy(struct apple_dcp *dcp)
{
	struct device_node *ep, *audio, *dma;
	struct platform_device *pdev;
	struct device *dart;
	bool busy = false;

	for_each_endpoint_of_node(dcp->dev->of_node, ep) {
		audio = of_graph_get_remote_port_parent(ep);
		if (!audio)
			continue;
		dma = of_device_is_compatible(audio, "apple,dpaudio") ?
		      of_parse_phandle(audio, "dmas", 0) : NULL;
		of_node_put(audio);
		if (!dma)
			continue;

		pdev = of_find_device_by_node(dma);
		if (pdev) {
			busy |= dcp_island_dev_busy(&pdev->dev);
			put_device(&pdev->dev);
		}
		dart = dcp_s2r_find_dart(dma);
		of_node_put(dma);
		if (dart) {
			busy |= dcp_island_dev_busy(dart);
			put_device(dart);
		}
		if (busy) {
			of_node_put(ep);
			break;
		}
	}

	return busy;
}

static int dcp_s2r_dart_gapf_ready(struct device *dev)
{
	KUNIT_STATIC_STUB_REDIRECT(dcp_s2r_dart_gapf_ready, dev);
	return apple_dart_gapf_ready(dev);
}

static int dcp_s2r_dart_power_dark(struct device *dev, bool dark)
{
	KUNIT_STATIC_STUB_REDIRECT(dcp_s2r_dart_power_dark, dev, dark);
	return apple_dart_power_dark(dev, dark);
}

static int dcp_s2r_dart_display_streams(struct device *dev, u32 streams, bool on, bool flush)
{
	KUNIT_STATIC_STUB_REDIRECT(dcp_s2r_dart_display_streams, dev, streams, on, flush);
	return apple_dart_display_streams(dev, streams, on, flush);
}

static int dcp_s2r_dart_streams(struct apple_dcp *dcp, struct device *dev, u32 streams,
				bool on, bool flush)
{
	if (dcp->hw.s2r_dart_save_restore)
		return apple_dart_display_streams_saved(dev, streams, on, flush);
	return dcp_s2r_dart_display_streams(dev, streams, on, flush);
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

	/*
	 * With no display at start (no HPD: a desktop internal DCP with no
	 * panel, or a laptop whose internal panel is disconnected) the firmware
	 * takes its pipe down itself, before the start is done, and Linux never
	 * powers it on. A sleep then has no power-off to ask for: a second
	 * set_power_state(0) gets no D572.
	 */
	if (!dcp_desktop_external(dcp) && !on &&
	    !READ_ONCE(dcp->s2r_active) && !dcp->active) {
		dev_dbg(dcp->dev, "display pipe off since start-up\n");
		WRITE_ONCE(dcp->pipe_off, true);
		WRITE_ONCE(dcp->pipe_off_since_start, true);
	}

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

/*
 * A primary DCP driving an external output (fixed DP/HDMI PHY, Type-C display
 * routes, or an explicit HDMI/DP/USB connector type) has no internal panel:
 * dcp_poweroff() already turns the display pipe off on DPMS off and DRM
 * suspend, so deep sleep must not send an internal-panel set_power_state(0)/D572
 * quiesce or wake it with dcp_s2r_display_on(). Route it through the external
 * S2R path instead so its link is withdrawn before sleep and reconnected after
 * wake.
 */
static bool dcp_s2r_primary_external(const struct apple_dcp *dcp)
{
	return dcp->hw.s2r &&
	       (dcp_has_external_output(dcp) ||
		dcp->fixed_connector_type == DRM_MODE_CONNECTOR_HDMIA ||
		dcp->fixed_connector_type == DRM_MODE_CONNECTOR_DisplayPort ||
		dcp->fixed_connector_type == DRM_MODE_CONNECTOR_USB);
}

static bool dcp_s2r_capable(struct apple_dcp *dcp)
{
	if (dcp_s2r_primary_external(dcp))
		return false;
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
	KUNIT_STATIC_STUB_REDIRECT(dcp_s2r_power, dcp, on, named_calls, oob);
#if IS_ENABLED(CONFIG_DRM_APPLE_DISPLAY_KUNIT_TEST)
	if (dcp->s2r_test_ops && on)
		return dcp->s2r_test_ops->display_on ? dcp->s2r_test_ops->display_on(dcp) : 0;
#endif
	if (dcp->fw_compat == DCP_FIRMWARE_V_27_0)
		return iomfb_s2r_power_v27(dcp, on, named_calls, oob);
	return iomfb_s2r_power_h17p(dcp, on, named_calls, oob);
}

static unsigned int dcp_s2r_d572_timeout_ms(struct apple_dcp *dcp)
{
#if IS_ENABLED(CONFIG_DRM_APPLE_DISPLAY_KUNIT_TEST)
	if (dcp->s2r_test_ops && dcp->s2r_test_ops->d572_timeout_ms)
		return dcp->s2r_test_ops->d572_timeout_ms;
#endif
	return DCP_S2R_D572_TIMEOUT_MS;
}

static int dcp_s2r_500(struct apple_dcp *dcp)
{
	KUNIT_STATIC_STUB_REDIRECT(dcp_s2r_500, dcp);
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

	KUNIT_STATIC_STUB_REDIRECT(dcp_s2r_idle_undo, dcp);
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

static int dcp_s2r_rtkit_idle(struct apple_dcp *dcp)
{
	KUNIT_STATIC_STUB_REDIRECT(dcp_s2r_rtkit_idle, dcp);
	return apple_rtkit_idle_with(dcp->rtk, dcp_secure_port_idle, dcp);
}

static bool dcp_s2r_rtkit_crashed(struct apple_dcp *dcp)
{
	KUNIT_STATIC_STUB_REDIRECT(dcp_s2r_rtkit_crashed, dcp);
	return apple_rtkit_is_crashed(dcp->rtk);
}

/*
 * macOS's order up to RTKit idle. On success the firmware is idle and its run bit
 * is still set.
 */
static int dcp_s2r_quiesce(struct apple_dcp *dcp, u32 *status)
{
	ktime_t start = ktime_get();
	bool pipe_off_start = READ_ONCE(dcp->pipe_off_since_start);
	/*
	 * Off since start-up or a refused idle: no second set_power_state(0),
	 * whose D572 may never come.
	 */
	bool display_off = dcp->s2r_refused_off || pipe_off_start;
	bool idle_sent = false;
	unsigned int d572_ms = dcp_s2r_d572_timeout_ms(dcp);
	bool late = false;
	s64 power_ms;
	int ret;

	WRITE_ONCE(dcp->s2r_dart_err, 0);
	reinit_completion(&dcp->s2r_dart_done);
	dcp_s2r_find_darts(dcp);
	WRITE_ONCE(dcp->s2r_active, true);

	if (display_off) {
		dev_info(dcp->dev, "display still off %s\n",
			 pipe_off_start ? "since start-up" : "from a refused idle");
		if (pipe_off_start && !dcp->hw.s2r_disp_dart_with_dcp &&
		    dcp->s2r_disp_dart) {
			ret = dcp_s2r_dart_streams(dcp, dcp->s2r_disp_dart,
						   dcp_s2r_layout(dcp)->disp_streams,
						   false, false);
			if (ret) {
				dev_err(dcp->dev,
					"display DART stream off failed (pipe off since start): %d\n",
					ret);
				goto err;
			}
		}
		goto display_is_off;
	}

	/* In band, 3 of 3 on macOS. */
	ret = dcp_s2r_power(dcp, false, true, false);
	/*
	 * set_power_state(0) ends a chain of calls that has one second in all. A firmware
	 * held up past that (seen with the AP taking interrupts for most of each second)
	 * still runs the rest of the chain and turns the display off late; its D572(0)
	 * then says so as on time. Given up here, the live firmware was marked crashed:
	 * the display stayed frozen and the next sleep stopped it cold mid-call.
	 */
	if (ret == -ETIMEDOUT && !READ_ONCE(dcp->crashed) && !dcp_s2r_rtkit_crashed(dcp)) {
		dev_warn(dcp->dev, "set_power_state(0) not answered in %lld ms: waiting for its D572\n",
			 ktime_ms_delta(ktime_get(), start));
		late = true;
		d572_ms *= DCP_S2R_LATE_OFF_FACTOR;
		ret = 0;
	}
	if (ret) {
		dev_err(dcp->dev, "no reply to set_power_state(0): %d\n", ret);
		goto err;
	}
	power_ms = ktime_ms_delta(ktime_get(), start);

	/* Without D572 the display isn't known to be off, and nothing below can undo this. */
	if (!wait_for_completion_timeout(&dcp->s2r_dart_done, msecs_to_jiffies(d572_ms))) {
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
	/*
	 * The display is off, but A500 can't be sent while set_power_state(0) is still
	 * unanswered. Refused here, the firmware runs on with the display off, and the next
	 * sleep starts from there.
	 */
	if (late && iomfb_wait_channels_idle(dcp, d572_ms)) {
		dev_err(dcp->dev, "set_power_state(0) still unanswered %lld ms after it was sent\n",
			ktime_ms_delta(ktime_get(), start));
		display_off = true;
		ret = -ETIMEDOUT;
		goto err;
	}
	if (late)
		dev_info(dcp->dev, "display off %lld ms after set_power_state(0)\n",
			 ktime_ms_delta(ktime_get(), start));
	dev_dbg(dcp->dev, "display off: set_power_state(0) %lld ms, D572 %lld ms\n", power_ms,
		ktime_ms_delta(ktime_get(), start));
	display_off = true;

display_is_off:
	/* D572 itself is still being answered, and a busy channel can't be sent on. */
	usleep_range(5000, 6000);
	if (iomfb_wait_channels_idle(dcp, 100))
		dev_warn(dcp->dev, "firmware calls still in flight before A500\n");

	ret = dcp_s2r_500(dcp);
	if (ret) {
		dev_err(dcp->dev, "no reply to A500: %d\n", ret);
		goto err;
	}
	dev_dbg(dcp->dev, "A500 replied after %lld ms\n", ktime_ms_delta(ktime_get(), start));

	/* The firmware's callbacks after A500 have to be answered first. */
	usleep_range(5000, 6000);
	if (iomfb_wait_channels_idle(dcp, 100))
		dev_warn(dcp->dev, "firmware calls still in flight before idle\n");

	idle_sent = true;
	/*
	 * Do not retry apple_rtkit_idle_with() on failure: if AP idle was
	 * accepted before IOP idle timed out, a second AP idle transitions an
	 * already-idle AP state and crashes the firmware ("Invalid AP power").
	 * Fall straight into the undo path while the firmware is still alive.
	 */
	ret = dcp_s2r_rtkit_idle(dcp);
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
	 * Refused with the display off and the firmware still alive: leave it
	 * running, never stop it under its own feet. DPMS on lights the display
	 * again on the running firmware. If the coprocessor crashed during the
	 * idle attempt, do not send AP on or leave s2r_refused_off set.
	 */
	if (display_off && !READ_ONCE(dcp->crashed) && !dcp_s2r_rtkit_crashed(dcp)) {
		if (idle_sent)
			dcp_s2r_idle_undo(dcp);
		dcp->s2r_refused_off = true;
		dev_warn(dcp->dev, "display left off with the firmware running\n");
		return ret;
	}
	/* The display may be off and the firmware half idle. Nothing here brings it back. */
	dcp->s2r_refused_off = false;
	WRITE_ONCE(dcp->crashed, true);

	return ret;
}

/* Its power state can only be lowered once this has finished. */
static int dcp_s2r_stop_streams(struct apple_dcp *dcp)
{
	int ret;

#if IS_ENABLED(CONFIG_DRM_APPLE_DISPLAY_KUNIT_TEST)
	if (dcp->s2r_test_ops && dcp->s2r_test_ops->stop_streams)
		return dcp->s2r_test_ops->stop_streams(dcp);
#endif
	if (!dcp->s2r_dcp_dart)
		return -ENODEV;
	if (dcp->hw.s2r_disp_dart_with_dcp && dcp->s2r_disp_dart) {
		ret = dcp_s2r_dart_streams(dcp, dcp->s2r_disp_dart,
					  dcp_s2r_layout(dcp)->disp_streams, false, true);
		if (ret)
			return ret;
	}

	return dcp_s2r_dart_streams(dcp, dcp->s2r_dcp_dart,
				    dcp_s2r_layout(dcp)->dcp_streams, false, true);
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
	bool ext_hw = dcp->hw.s2r_ext ||
		      (dcp_s2r_primary_external(dcp) && dcp->hw.s2r_no_secure_port);

	if (!ext_hw || !of_property_present(dcp->dev->of_node, "apple,display-power"))
		return false;
	if (dcp->fw_compat == DCP_FIRMWARE_V_27_0)
		/* Probe already checked the firmware and board for static layouts. */
		return (dcp->s2r_dt_layout_ok || dcp->hw.s2r_layout) &&
		       dcp->v27_methods &&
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
	if (!dcp->s2r_domains_up || !dcp->coproc_reg ||
	    !(readl(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL) &
	      APPLE_DCP_COPROC_CPU_CONTROL_RUN))
		return;
	dev_warn(dcp->dev, "a failed start left the firmware running: stopping it\n");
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
 * recovers a crashed DCP. A firmware-driven sleep only: DPMS off still refuses it, the DPMS
 * off of a suspend-to-idle included.
 */
static bool dcp_s2r_stops_crashed(struct apple_dcp *dcp)
{
	return READ_ONCE(dcp->crashed) && !IS_ERR_OR_NULL(dcp->rtk) &&
	       pm_suspend_target_state != PM_SUSPEND_ON && pm_suspend_via_firmware();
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

static bool dcp_pmc_interface_configured(struct device *dev)
{
	struct device_node *seen[5];
	struct device_node *cur, *next = NULL;
	const struct property *prop;
	int depth, len, seen_nr = 0;
	bool configured = false;

	if (!dev->of_node)
		return false;
	if (of_property_present(dev->of_node, "apple,pmc-interface"))
		return true;

	cur = of_node_get(dev->of_node);
	for (depth = 0; cur; depth++) {
		struct of_phandle_iterator it;
		bool on_pmgr = depth > 0;
		int j, rc;

		if (depth > 4) {
			configured = true;
			goto out;
		}
		for (j = 0; j < seen_nr; j++) {
			if (seen[j] == cur) {
				configured = true;
				goto out;
			}
		}
		seen[seen_nr++] = cur;
		cur = NULL;
		next = NULL;

		prop = of_find_property(seen[depth], "power-domains", &len);
		if (prop && (!len || (len % sizeof(__be32)))) {
			configured = true;
			goto out;
		}
		of_for_each_phandle(&it, rc, seen[depth], "power-domains",
				    "#power-domain-cells", -1) {
			if (!it.node)
				continue;
			if (on_pmgr &&
			    (of_property_present(it.node, "apple,bwr-bit") ||
			     of_property_present(it.node, "apple,boost-bit"))) {
				of_node_put(it.node);
				configured = true;
				goto out;
			}
			/* Block identity: T602x/T603x fall back to t8103-pmgr-pwrstate. */
			if ((of_device_is_compatible(it.node, "apple,pmgr-pwrstate") ||
			     of_device_is_compatible(it.node, "apple,t8103-pmgr-pwrstate")) &&
			    of_property_read_bool(it.node, "apple,firmware-owned") &&
			    of_property_read_bool(it.node, "apple,consumer-switched")) {
				if (next) {
					of_node_put(it.node);
					configured = true;
					goto out;
				}
				next = of_node_get(it.node);
			}
		}
		if (rc != -ENOENT) {
			configured = true;
			goto out;
		}
		cur = next;
		next = NULL;
	}

out:
	of_node_put(cur);
	of_node_put(next);
	while (seen_nr--)
		of_node_put(seen[seen_nr]);
	return configured;
}

static bool dcp_pmc_interface_absent(struct device *dev, int ret)
{
	return ret == -ENODEV ||
	       (ret == -EOPNOTSUPP && !dcp_pmc_interface_configured(dev));
}

/*
 * Check PMC interface availability before stopping firmware on paths that may
 * need dcp_s2r_domains_off() to power-cycle and recover after a refused sleep
 * or DPMS blank.
 */
static int dcp_s2r_pmc_preflight(struct apple_dcp *dcp)
{
	int ret;

	if (dcp->s2r_pmc_off)
		return 0;
	ret = apple_pmc_interface_consumer_check(dcp->dev);
	if (ret && !dcp_pmc_interface_absent(dcp->dev, ret)) {
		dev_err(dcp->dev, "PMC interface preflight failed: %d\n", ret);
		return ret;
	}
	return 0;
}

/*
 * Firmware 27 external DCPs can hold an HPD-low answer for up to 10 s when a
 * sink was not reported or its pipe is already off; share the 15 s bound with
 * dcp-v27-sleep.inc's V27_EXT_WITHDRAW_MS.
 */
#define DCP_V27_EXT_WITHDRAW_MS	15000

static int dcp_s2r_ext_withdraw_port(struct apple_dcp *dcp, u32 port)
{
	struct apple_epic_service *service;
	unsigned int hpd_ms = dcp->fw_compat == DCP_FIRMWARE_V_27_0 ?
			      DCP_V27_EXT_WITHDRAW_MS : MSEC_PER_SEC;
	int hpd_ret, ret;

	scoped_guard(mutex, &dcp->hpd_mutex) {
		if (!port && dcp_t8132_fw27(dcp)) {
			dcp_t8132_settle_locked(dcp);
			if (dcp_t8132_port_held_locked(dcp))
				return -EBUSY;
			if (dcp->dptxport[0].release_owed) {
				if (!dptx_service_available(&dcp->dptxport[0]))
					return -EBUSY;
				ret = dcp_dptx_release_locked(dcp, 0);
				if (!ret && (dcp_t8132_port_held_locked(dcp) ||
					     dcp->dptxport[0].release_owed))
					ret = -EBUSY;
				return ret;
			}
		}
		if (!dptx_service_available(&dcp->dptxport[port]) ||
		    !dcp->dptxport[port].connected)
			return 0;
		service = dcp->dptxport[port].service;
	}

	hpd_ret = dptxport_set_hpd_timeout(service, false, hpd_ms);
	if (hpd_ret)
		dev_warn(dcp->dev,
			 "DPTX port %u HPD low failed before sleep (%u ms): %d\n",
			 port, hpd_ms, hpd_ret);

	ret = dcp_dptx_disconnect(dcp, port);
	scoped_guard(mutex, &dcp->hpd_mutex) {
		if (!ret && !port && dcp_t8132_fw27(dcp) &&
		    (dcp_t8132_port_held_locked(dcp) ||
		     dcp->dptxport[0].release_owed))
			ret = -EBUSY;
	}
	if (ret)
		dev_warn(dcp->dev,
			 "DPTX port %u display release failed before sleep: %d\n",
			 port, ret);
	return ret;
}

/*
 * Withdraw an attached display's DPTX link before stopping the firmware for
 * deep sleep. Retained-external (H17P/ext26) pipes keep their own stop path
 * (dcp_external_disconnect()). Non-retained firmware-27 external pipes do not
 * hold a retained epoch: give HPD-low the firmware-27 withdrawal bound, still
 * attempt display release if HPD-low fails (matching dcp_poweroff()), and never
 * latch dcp->external_error on a suspend-time failure so later suspends can
 * retry cleanly.
 */
static int dcp_s2r_ext_disconnect(struct apple_dcp *dcp)
{
	bool set_crtc_off = false;
	bool prev_crtc_off = false;
	int ret;

	if (dcp_is_retained_external(dcp))
		return dcp_external_disconnect(dcp, false);

	if (dcp->avep)
		av_service_disconnect(dcp);

	if (dcp_is_typec_output(dcp) && READ_ONCE(dcp->typec_cable_connected)) {
		/* dcp_poweron() must wait for the hotplug after the wake, not an older one. */
		reinit_completion(&dcp->typec_iomfb_hpd_ready);
		prev_crtc_off = READ_ONCE(dcp->typec_crtc_off);
		WRITE_ONCE(dcp->typec_crtc_off, true);
		set_crtc_off = true;
	}

	if (READ_ONCE(dcp->split.active)) {
		ret = dcp_s2r_ext_withdraw_port(dcp, 1);
		if (ret)
			goto err_restore;
	}
	ret = dcp_s2r_ext_withdraw_port(dcp, 0);
	if (ret)
		goto err_restore;

	return 0;

err_restore:
	if (set_crtc_off)
		WRITE_ONCE(dcp->typec_crtc_off, prev_crtc_off);
	return ret;
}

static void dcp_s2r_ext_quiesce_endpoints(struct apple_dcp *dcp)
{
	struct apple_connector *con = READ_ONCE(dcp->connector);
	struct apple_connector *port = READ_ONCE(dcp->typec_connector);
	struct apple_dcp_afkep *eps[] = {
		dcp->systemep, dcp->ibootep, dcp->dptx_controller_ep,
		dcp->dptxep, dcp->dcpavservep, dcp->avep, dcp->dpavctrlep,
	};
	unsigned int i;

	if (con)
		flush_work(&con->hotplug_wq);
	if (port && port != con)
		flush_work(&port->hotplug_wq);

	apple_rtkit_poll(dcp->rtk);
	apple_rtkit_flush_rx(dcp->rtk);
	for (i = 0; i < ARRAY_SIZE(eps); i++)
		if (!IS_ERR_OR_NULL(eps[i]) && eps[i]->wq)
			flush_workqueue(eps[i]->wq);
	dcp_hdcp_flush_endpoints(dcp);
	apple_rtkit_flush_rx(dcp->rtk);
	if (iomfb_wait_channels_idle(dcp, 100))
		dev_warn(dcp->dev, "firmware calls still in flight before A500\n");
}

static int dcp_s2r_ext_idle_stop(struct apple_dcp *dcp)
{
	void __iomem *control = dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL;
	void __iomem *status = dcp->coproc_reg + APPLE_DCP_COPROC_CPU_STATUS;
	u32 ctrl, stat;
	bool running;
	int ret;

	/* Firmware callbacks and log counters after A500 must be answered before idle. */
	usleep_range(5000, 6000);
	if (iomfb_wait_channels_idle(dcp, 100))
		dev_warn(dcp->dev, "firmware calls still in flight before idle\n");
	apple_rtkit_poll(dcp->rtk);
	apple_rtkit_flush_rx(dcp->rtk);

	/*
	 * Do not retry apple_rtkit_sleep_stop() on failure: if AP idle was
	 * accepted or is already in flight before timing out, a second AP idle
	 * transitions an already-idle AP state and crashes the firmware
	 * ("Invalid AP power"). Fall straight into the undo path while the
	 * firmware is still alive (matching dcp_s2r_quiesce()).
	 */
	ret = apple_rtkit_sleep_stop(dcp->rtk, control);
	if (!ret)
		return 0;

	ctrl = readl(control);
	stat = readl(status);
	running = !READ_ONCE(dcp->crashed) &&
		  (ctrl & APPLE_DCP_COPROC_CPU_CONTROL_RUN);
	dev_err(dcp->dev, "firmware did not go idle: %d, control %#x status %#x\n",
		ret, ctrl, stat);
	dcp_typec_route_unpark(dcp);
	if (running) {
		/*
		 * Refused while the CPU still runs: leave the firmware alive
		 * instead of marking it crashed and stopping it cold on the
		 * next sleep (matching dcp_s2r_quiesce()).
		 */
		dcp_s2r_idle_undo(dcp);
		iomfb_pause_presentation(dcp, false);
		dcp_enable_typec_work(dcp);
		if (!dcp_is_typec_output(dcp) && dcp->hdmi_hpd &&
		    !READ_ONCE(dcp->active_typec_route))
			dcp_fixed_hdmi_reconnect(dcp, false);
		dcp_s2r_hdmi_irq_enable(dcp);
		dev_warn(dcp->dev, "external firmware left running after refused idle\n");
		return (ret == -ETIMEDOUT || ret == -ETIME) ? -EBUSY : ret;
	}

	WRITE_ONCE(dcp->crashed, true);
	/* Keep typec work and hdmi_hpd_irq disabled while firmware is crashed. */
	return ret == -ETIMEDOUT ? -EBUSY : ret;
}

static bool dcp_ext_idle_failed_dark_locked(struct apple_dcp *dcp)
{
	lockdep_assert_held(&dcp->ext_idle_lock);
	return dcp->ext_idle_state == DCP_EXT_IDLE_FAILED &&
	       dcp->ext_idle_domains_off &&
	       dcp->ext_idle_power == DCP_EXT_POWER_OFF;
}

static bool dcp_ext_idle_failed_dark(struct apple_dcp *dcp)
{
	if (!dcp || !dcp->ext_idle_initialized)
		return false;
	guard(mutex)(&dcp->ext_idle_lock);
	return dcp_ext_idle_failed_dark_locked(dcp);
}

static bool dcp_v27_ext_idle_dark_locked(struct apple_dcp *dcp)
{
	lockdep_assert_held(&dcp->ext_idle_lock);
	return dcp->hw.external_processor &&
	       dcp->ext_idle_state == DCP_EXT_IDLE_OFF &&
	       dcp->ext_idle_v27 &&
	       dcp->ext_idle_domains_off &&
	       dcp->ext_idle_power == DCP_EXT_POWER_OFF &&
	       READ_ONCE(dcp->s2r_fw_down);
}

static bool dcp_v27_ext_idle_dark(struct apple_dcp *dcp)
{
	if (!dcp || !dcp->ext_idle_initialized)
		return false;
	guard(mutex)(&dcp->ext_idle_lock);
	return dcp_v27_ext_idle_dark_locked(dcp);
}

/*
 * A DPTX call that timed out is still the firmware's: a connect to a dock
 * whose sink never comes up gives up on validate_connection or
 * release_display while the firmware still trains or tears down that link on
 * the DP PHY and the crossbar, and answers once it is done. The call's slot
 * stays taken until then (afk_host_idle()). Stopped and powered down under
 * that work, the firmware crashes: J773g dcpext1 took an SError and came back
 * crashed on the next wake, after a connect timed out just before the sleep.
 * Wait for those answers before the display is withdrawn, and for the
 * withdrawal's own, before the firmware is stopped. @deadline bounds both
 * waits together; past it the sleep goes on as before.
 */
static void dcp_s2r_ext_dptx_settle(struct apple_dcp *dcp, ktime_t deadline, const char *when)
{
	struct apple_dcp_afkep *eps[] = { dcp->dptx_controller_ep, dcp->dptxep };
	ktime_t start = ktime_get();
	unsigned int i;
	int busy;

	for (;;) {
		apple_rtkit_poll(dcp->rtk);
		apple_rtkit_flush_rx(dcp->rtk);
		busy = 0;
		for (i = 0; i < ARRAY_SIZE(eps); i++) {
			if (IS_ERR_OR_NULL(eps[i]) || !eps[i]->wq)
				continue;
			flush_workqueue(eps[i]->wq);
			if (!busy && !afk_host_idle(eps[i]))
				busy = eps[i]->endpoint;
		}
		if (!busy || READ_ONCE(dcp->crashed))
			break;
		if (ktime_after(ktime_get(), deadline)) {
			dev_warn(dcp->dev,
				 "DPTX endpoint %#x still owes an answer %s: stopping the firmware anyway\n",
				 busy, when);
			return;
		}
		usleep_range(5000, 10000);
	}
	if (ktime_ms_delta(ktime_get(), start) >= 10)
		dev_info(dcp->dev, "DPTX calls answered %s after %lld ms\n", when,
			 ktime_ms_delta(ktime_get(), start));
}

static int dcp_s2r_ext_suspend(struct apple_dcp *dcp)
{
	ktime_t settle;
	int ret;

	ret = dcp_ext_idle_suspend(dcp);
	if (ret)
		return ret;

	if (dcp_ext_idle_failed_dark(dcp)) {
		dcp_s2r_hdmi_irq_disable(dcp);
		dcp_s2r_stop_failed_start(dcp);
		dcp->s2r_stopped = true;
		dcp_pmc_forget(dcp);
		device_set_wakeup_path(dcp->dev);
		return 0;
	}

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

	ret = dcp_s2r_pmc_preflight(dcp);
	if (ret)
		return ret;

	if (READ_ONCE(dcp->active_typec_route) || READ_ONCE(dcp->typec_cable_connected))
		dev_dbg(dcp->dev, "a display is attached: released for the sleep, connected again after it\n");

	dcp_disable_typec_work(dcp, false);
	dcp_s2r_hdmi_irq_disable(dcp);
	/* The connects are drained above: what they left unanswered goes first. */
	settle = ktime_add_ms(ktime_get(), DCP_V27_EXT_WITHDRAW_MS);
	dcp_s2r_ext_dptx_settle(dcp, settle, "before the withdrawal");
	ret = dcp_s2r_ext_disconnect(dcp);
	if (ret) {
		dcp_enable_typec_work(dcp);
		dcp_s2r_hdmi_irq_enable(dcp);
		return ret;
	}
	dcp_s2r_ext_dptx_settle(dcp, settle, "after the withdrawal");

	dcp_drain_for_sleep(dcp);
	cancel_delayed_work_sync(&dcp->swap_watchdog_wq);
	iomfb_pause_presentation(dcp, true);
	dcp_typec_end_unplugged_for_sleep(dcp);
	if (iomfb_queue_settle(dcp, msecs_to_jiffies(500))) {
		iomfb_pause_presentation(dcp, false);
		dcp_enable_typec_work(dcp);
		dcp_s2r_hdmi_irq_enable(dcp);
		dev_err(dcp->dev, "display updates still pending, refusing sleep\n");
		return -EBUSY;
	}

	dcp_s2r_ext_quiesce_endpoints(dcp);

	/* The display's link went above: its crossbar output follows, as on macOS. */
	dcp_typec_route_park(dcp);

	dcp_edr_tick_stop(dcp);
	ret = dcp_s2r_500(dcp);
	if (ret) {
		dev_err(dcp->dev, "no reply to A500: %d\n", ret);
		WRITE_ONCE(dcp->crashed, true);
		dcp_typec_route_unpark(dcp);
		/* Keep typec work and hdmi_hpd_irq disabled while firmware is crashed. */
		return ret == -ETIMEDOUT ? -EBUSY : ret;
	}

	ret = dcp_s2r_ext_idle_stop(dcp);
	if (ret)
		return ret;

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

	iomfb_v27_idle_cache_cancel(dcp);
	/* Encryption off and the HDCP session ended while DCP still runs. */
	dcp_hdcp_quiesce(dcp);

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

	ret = dcp_s2r_pmc_preflight(dcp);
	if (ret)
		return ret;

	dcp_s2r_answer_secure_port(dcp);

	dcp_drain_for_sleep(dcp);
	cancel_delayed_work_sync(&dcp->swap_watchdog_wq);

	iomfb_pause_presentation(dcp, true);
	if (iomfb_queue_settle(dcp, msecs_to_jiffies(500))) {
		iomfb_pause_presentation(dcp, false);
		dev_err(dcp->dev, "display updates still pending, refusing sleep\n");
		return -EBUSY;
	}

	dcp_edr_tick_stop(dcp);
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

static void dcp_s2r_ps_sync(struct apple_dcp *dcp, void __iomem *reg)
{
#if IS_ENABLED(CONFIG_DRM_APPLE_DISPLAY_KUNIT_TEST)
	if (dcp->s2r_test_ops && dcp->s2r_test_ops->ps_sync)
		dcp->s2r_test_ops->ps_sync(dcp, reg);
#endif
}

static void dcp_s2r_ps_lower(struct apple_dcp *dcp, void __iomem *reg)
{
	u32 val = readl(reg);

	if (val & BIT(28)) {
		val &= ~(BIT(28) | GENMASK(9, 8));
		writel(val, reg);
	}
	writel((val & ~GENMASK(3, 0)) | GENMASK(9, 8), reg);
	dcp_s2r_ps_sync(dcp, reg);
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
#if IS_ENABLED(CONFIG_DRM_APPLE_DISPLAY_KUNIT_TEST)
	if (dcp->s2r_test_ops && dcp->s2r_test_ops->map_power)
		return dcp->s2r_test_ops->map_power(dcp, ps, pwrgate, pmc);
#endif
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

static void dcp_s2r_unmap_power(struct apple_dcp *dcp, void __iomem *ps,
				void __iomem *pwrgate, void __iomem *pmc)
{
#if IS_ENABLED(CONFIG_DRM_APPLE_DISPLAY_KUNIT_TEST)
	if (dcp->s2r_test_ops)
		return;
#endif
	if (ps)
		iounmap(ps);
	if (pwrgate)
		iounmap(pwrgate);
	if (pmc)
		iounmap(pmc);
}

static int dcp_s2r_pmc_check(struct apple_dcp *dcp)
{
#if IS_ENABLED(CONFIG_DRM_APPLE_DISPLAY_KUNIT_TEST)
	if (dcp->s2r_test_ops && dcp->s2r_test_ops->pmc_check)
		return dcp->s2r_test_ops->pmc_check(dcp);
#endif
	return apple_pmc_interface_consumer_check(dcp->dev);
}

static int dcp_s2r_pmc_off(struct apple_dcp *dcp)
{
#if IS_ENABLED(CONFIG_DRM_APPLE_DISPLAY_KUNIT_TEST)
	if (dcp->s2r_test_ops && dcp->s2r_test_ops->pmc_off)
		return dcp->s2r_test_ops->pmc_off(dcp);
#endif
	return apple_pmc_interface_consumer_off(dcp->dev);
}

static int dcp_s2r_pmc_on(struct apple_dcp *dcp)
{
#if IS_ENABLED(CONFIG_DRM_APPLE_DISPLAY_KUNIT_TEST)
	if (dcp->s2r_test_ops && dcp->s2r_test_ops->pmc_on)
		return dcp->s2r_test_ops->pmc_on(dcp);
#endif
	return apple_pmc_interface_consumer_on(dcp->dev);
}

/*
 * Domains a failed start could not drain and lower: nothing powers them on or
 * off again, and the DCP stays crashed, until the driver is bound again.
 */
static void dcp_s2r_start_stuck(struct apple_dcp *dcp)
{
	dcp->s2r_start_stuck = true;
	WRITE_ONCE(dcp->crashed, true);
}

static int dcp_s2r_poll_domain_off(struct apple_dcp *dcp, void __iomem *ps, u32 offset,
				   bool ext_bits, bool member, u32 *val)
{
	KUNIT_STATIC_STUB_REDIRECT(dcp_s2r_poll_domain_off, dcp, ps, offset, ext_bits,
				   member, val);
	if (ext_bits)
		return readl_poll_timeout(ps + offset, *val,
					  !(*val & GENMASK(7, 4)) && !(*val & BIT(11)) &&
					  (member || (*val & BIT(8))),
					  100, 50000);
	return readl_poll_timeout(ps + offset, *val, !FIELD_GET(GENMASK(7, 4), *val), 100,
				  50000);
}

static int dcp_s2r_domains_off_regs(struct apple_dcp *dcp, void __iomem *ps,
				    void __iomem *pwrgate, void __iomem *pmc)
{
	const struct dcp_s2r_layout *l = dcp_s2r_layout(dcp);
	bool pmc_present = false, lower_sys = true;
	u32 val;
	int pmc_err = 0;
	int ret;

	if (!dcp->s2r_pmc_off) {
		ret = dcp_s2r_pmc_check(dcp);
		if (ret && !dcp_pmc_interface_absent(dcp->dev, ret)) {
			dev_err(dcp->dev, "PMC interface check failed: %d\n", ret);
			return ret;
		}
		pmc_present = !ret;
	}

	/*
	 * The display DART goes off with these domains, and every framebuffer is mapped
	 * into it: an unmap while they are off, a client freeing a buffer after DPMS off,
	 * would reach its registers and reset the SoC. The firmware's D572 does not say
	 * so on every firmware (27.2 reports 1 at the stop). Dark until the domains are
	 * back, as for an external DCP.
	 */
	if (dcp->s2r_disp_dart) {
		ret = dcp_s2r_dart_power_dark(dcp->s2r_disp_dart, true);
		if (ret)
			return ret;
	}
	dcp->s2r_domains_up = false;
	if (dcp->hw.s2r_ext)
		dcp->ext_idle_domains_off = true;
	if (pmc)
		dcp_pmc_set(dcp, pmc, false);
	val = readl(ps + l->disp_cpu);
	if (val & BIT(28))
		writel(val & ~(BIT(28) | GENMASK(9, 8)), ps + l->disp_cpu);
	if (l->ret_ff) {
		dcp_s2r_ret_write(pwrgate + l->ret_ff, l->ret_ff_mask, l->ret_ff_off, 3);
		dcp_s2r_ret_write(pwrgate + l->ret_mem, l->ret_mem_mask, l->ret_mem_off, 0);
	}
	dcp_s2r_ps_lower(dcp, ps + l->disp_cpu);
	dcp_s2r_ps_lower(dcp, ps + l->disp_fe);
	if (pmc_present) {
		int pmc_ret;

		ret = readl_poll_timeout(ps + l->disp_fe, val,
					 !FIELD_GET(GENMASK(7, 4), val), 100, 50000);
		if (ret) {
			dev_err(dcp->dev, "DISP_FE did not power off: %#x\n", val);
			if (dcp->hw.s2r_ext)
				dcp->ext_idle_power = DCP_EXT_POWER_UNCERTAIN;
			return ret;
		}
		pmc_ret = dcp_s2r_pmc_off(dcp);
		if (!pmc_ret) {
			dcp->s2r_pmc_off = true;
			dcp->s2r_pmc_restore = true;
		} else {
			/*
			 * CPU and FE are already lowered. Keep DISP_SYS up even
			 * if PMC restoration or state verification fails, and
			 * still poll DISP_CPU off below so a later start never
			 * runs over a CPU that failed to power-cycle.
			 */
			int chk = dcp_s2r_pmc_check(dcp);

			if (chk == -EALREADY) {
				dcp->s2r_pmc_off = true;
				dcp->s2r_pmc_restore = true;
				chk = dcp_s2r_pmc_on(dcp);
				if (!chk) {
					dcp->s2r_pmc_off = false;
					dcp->s2r_pmc_restore = false;
				} else if (dcp_s2r_pmc_check(dcp) != -EALREADY) {
					dcp->s2r_pmc_off = false;
				}
			} else if (chk == -EIO) {
				/*
				 * BWR clear and boost rollback both failed: boost
				 * was cleared while BWR stayed set, so keep
				 * s2r_pmc_off clear (leaving DISP_SYS up) and
				 * require PMC restoration on the next power-on.
				 */
				dcp->s2r_pmc_restore = true;
			}
			if (chk) {
				dev_err(dcp->dev,
					"PMC interface off failed (%d) and state check failed (%d)\n",
					pmc_ret, chk);
				pmc_err = pmc_ret;
			} else {
				dev_warn(dcp->dev,
					 "PMC interface off failed (%d); keeping DISP_SYS and PMC on\n",
					 pmc_ret);
			}
			lower_sys = false;
		}
	}
	/* A layout without a system word has 0 there, a different domain's word. */
	if (l->disp_sys && lower_sys)
		dcp_s2r_ps_lower(dcp, ps + l->disp_sys);

	ret = dcp_s2r_poll_domain_off(dcp, ps, l->disp_cpu, false, false, &val);
	if (ret) {
		dev_err(dcp->dev, "DISP_CPU did not power off: %#x\n", val);
		dcp_s2r_start_stuck(dcp);
	} else {
		ret = pmc_err;
	}
	if (dcp->hw.s2r_ext) {
		bool all_off = !ret && lower_sys;

		if (all_off && l->disp_fe &&
		    dcp_s2r_poll_domain_off(dcp, ps, l->disp_fe, false, false, &val)) {
			dev_warn(dcp->dev, "DISP_FE did not power off: %#x\n", val);
			all_off = false;
		}
		if (all_off && l->disp_sys &&
		    dcp_s2r_poll_domain_off(dcp, ps, l->disp_sys, false, false, &val)) {
			dev_warn(dcp->dev, "DISP_SYS did not power off: %#x\n", val);
			all_off = false;
		}
		dcp->ext_idle_power = all_off ? DCP_EXT_POWER_OFF : DCP_EXT_POWER_UNCERTAIN;
	}
	dev_dbg(dcp->dev, "display domains off: CPU %#x FE %#x SYS %#x\n",
		readl(ps + l->disp_cpu), readl(ps + l->disp_fe),
		l->disp_sys ? readl(ps + l->disp_sys) : 0);

	return ret;
}

/* macOS's power-off, measured 3 of 3 on T8140. The firmware is stopped and its DARTs are off. */
static int dcp_s2r_domains_off(struct apple_dcp *dcp)
{
	void __iomem *ps, *pwrgate, *pmc;
	int ret;

	KUNIT_STATIC_STUB_REDIRECT(dcp_s2r_domains_off, dcp);

	/* Not over domains an earlier failed start left up: see dcp_s2r_start_stuck(). */
	if (dcp->s2r_start_stuck)
		return -EIO;

	ret = dcp_fabric_pmp_withdraw(dcp, "display power off");
	if (ret)
		return ret;

	ret = dcp_s2r_map_power(dcp, &ps, &pwrgate, &pmc);
	if (!ret)
		ret = dcp_s2r_domains_off_regs(dcp, ps, pwrgate, pmc);
	dcp_s2r_unmap_power(dcp, ps, pwrgate, pmc);
	if (ret)
		dcp_fabric_pmp_assert(dcp, "display power off rollback");

	return ret;
}

/*
 * Undo a power-on whose CPU domain never came up: the PMC word, CPU and FE
 * down, then the PMC interface this power-on raised, then SYS, as
 * dcp_s2r_domains_off() orders them. SYS stays up if the interface does not
 * go off. Nonzero when something is left up.
 */
static int dcp_s2r_domains_on_rollback(struct apple_dcp *dcp, const struct dcp_s2r_layout *l,
				       void __iomem *ps, void __iomem *pwrgate,
				       void __iomem *pmc, bool pmc_raised)
{
	u32 val;
	int ret;

	if (pmc)
		dcp_pmc_set(dcp, pmc, false);
	val = readl(ps + l->disp_cpu);
	writel(val & ~(BIT(28) | GENMASK(9, 8)), ps + l->disp_cpu);
	if (l->ret_ff) {
		dcp_s2r_ret_write(pwrgate + l->ret_ff, l->ret_ff_mask, l->ret_ff_off, 3);
		dcp_s2r_ret_write(pwrgate + l->ret_mem, l->ret_mem_mask, l->ret_mem_off, 0);
	}
	dcp_s2r_ps_lower(dcp, ps + l->disp_cpu);
	dcp_s2r_ps_lower(dcp, ps + l->disp_fe);
	if (pmc_raised) {
		ret = readl_poll_timeout(ps + l->disp_fe, val,
					 !FIELD_GET(GENMASK(7, 4), val), 100, 50000);
		if (ret)
			return ret;
		ret = dcp_s2r_pmc_off(dcp);
		if (ret)
			return ret;
		dcp->s2r_pmc_off = true;
		dcp->s2r_pmc_restore = true;
	}
	/* SYS only with the PMC interface off or absent, as dcp_s2r_domains_off(). */
	if (!dcp->s2r_pmc_off) {
		ret = dcp_s2r_pmc_check(dcp);
		if (!dcp_pmc_interface_absent(dcp->dev, ret))
			return ret ?: -EBUSY;
	}
	if (l->disp_sys)
		dcp_s2r_ps_lower(dcp, ps + l->disp_sys);
	return readl_poll_timeout(ps + l->disp_cpu, val, !FIELD_GET(GENMASK(7, 4), val),
				  100, 50000);
}

/*
 * Exact mirror of the writes in macOS's power-off, measured 3 of 3. DISP_SYS and
 * DISP_FE first, then DISP_CPU with AUTO_ENABLE last.
 */
static int dcp_s2r_domains_on(struct apple_dcp *dcp)
{
	const struct dcp_s2r_layout *l = dcp_s2r_layout(dcp);
	void __iomem *ps, *pwrgate, *pmc;
	bool pmc_raised = false;
	u32 val;
	int ret;

	KUNIT_STATIC_STUB_REDIRECT(dcp_s2r_domains_on, dcp);

	/* Not over domains an earlier failed start left up: see dcp_s2r_start_stuck(). */
	if (dcp->s2r_start_stuck)
		return -EIO;

	ret = dcp_s2r_map_power(dcp, &ps, &pwrgate, &pmc);
	if (ret)
		goto out;
	/* Raised words end a confirmed off: on again only once DISP_CPU reads on. */
	if (dcp->hw.s2r_ext)
		dcp->ext_idle_power = DCP_EXT_POWER_UNCERTAIN;

	if (l->disp_sys) {
		val = readl(ps + l->disp_sys) & ~(GENMASK(9, 8) | GENMASK(3, 0) | BIT(28));
		writel(val | 0xf, ps + l->disp_sys);
		writel(val | 0xf | BIT(28), ps + l->disp_sys);
		dcp_s2r_ps_sync(dcp, ps + l->disp_sys);
		if (dcp->s2r_pmc_off || dcp->s2r_pmc_restore) {
			ret = readl_poll_timeout(ps + l->disp_sys, val,
						 FIELD_GET(GENMASK(7, 4), val) == 0xf,
						 100, 50000);
			if (ret) {
				dev_err(dcp->dev, "DISP_SYS did not power on: %#x\n", val);
				goto out;
			}
		}
	}
	if (dcp->s2r_pmc_off || dcp->s2r_pmc_restore) {
		ret = dcp_s2r_pmc_on(dcp);
		if (ret) {
			int chk;

			dev_err(dcp->dev, "PMC interface on failed: %d\n", ret);
			chk = dcp_s2r_pmc_check(dcp);
			if (!chk && !dcp_s2r_pmc_off(dcp)) {
				dcp->s2r_pmc_off = true;
				dcp->s2r_pmc_restore = true;
				chk = dcp_s2r_pmc_check(dcp);
				if (chk != -EALREADY)
					dcp->s2r_pmc_off = false;
			}
			if (chk == -EALREADY || dcp_pmc_interface_absent(dcp->dev, chk)) {
				bool off = chk == -EALREADY;

				dcp->s2r_pmc_off = off;
				dcp->s2r_pmc_restore = off;
				if (l->disp_sys)
					dcp_s2r_ps_lower(dcp, ps + l->disp_sys);
			} else {
				dev_err(dcp->dev,
					"PMC interface not off (%d); keeping DISP_SYS on\n",
					chk);
				dcp_s2r_start_stuck(dcp);
			}
			goto out;
		}
		dcp->s2r_pmc_off = false;
		dcp->s2r_pmc_restore = false;
		pmc_raised = true;
	}
	val = readl(ps + l->disp_fe) & ~(GENMASK(9, 8) | GENMASK(3, 0));
	writel(val | 0xf, ps + l->disp_fe);
	dcp_s2r_ps_sync(dcp, ps + l->disp_fe);
	val = readl(ps + l->disp_cpu) & ~(GENMASK(9, 8) | GENMASK(3, 0) | BIT(28));
	if (dcp->hw.s2r_ext || (dcp->hw.external_processor && dcp->s2r_dt_layout_ok)) {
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
	dcp_s2r_ps_sync(dcp, ps + l->disp_cpu);
	if (pmc)
		dcp_pmc_set(dcp, pmc, true);

	ret = readl_poll_timeout(ps + l->disp_cpu, val, FIELD_GET(GENMASK(7, 4), val) == 0xf,
				 100, 50000);
	if (ret) {
		dev_err(dcp->dev, "DISP_CPU did not power on: %#x\n", val);
		/*
		 * s2r_domains_up stays clear, so no unwind lowers what came up
		 * here: lower it now, or say the DCP is gone.
		 */
		if (dcp_s2r_domains_on_rollback(dcp, l, ps, pwrgate, pmc, pmc_raised)) {
			dev_err(dcp->dev, "display domains left up after a failed power-on\n");
			dcp_s2r_start_stuck(dcp);
		}
		if (dcp->hw.s2r_ext)
			dcp->ext_idle_domains_off = true;
	} else {
		dcp->s2r_domains_up = true;
		if (dcp->hw.s2r_ext) {
			dcp->ext_idle_power = DCP_EXT_POWER_ON;
			dcp->ext_idle_domains_off = false;
		}
	}
out:
	dcp_s2r_unmap_power(dcp, ps, pwrgate, pmc);
	if (!ret)
		dcp_fabric_pmp_assert(dcp, "display power on");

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

	KUNIT_STATIC_STUB_REDIRECT(dcp_s2r_ext_domains_on, dcp);

	if (dcp_s2r_ext_by_layout(dcp))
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
		dcp->ext_idle_power = DCP_EXT_POWER_UNCERTAIN;
		dcp->ext_idle_domains_off = true;
	} else {
		dcp_pmc_set(dcp, pmc, true);
		dcp->s2r_domains_up = true;
		dcp->ext_idle_power = DCP_EXT_POWER_ON;
		dcp->ext_idle_domains_off = false;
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

static int dcp_s2r_ext_rtkit_wake(struct apple_dcp *dcp, void __iomem *control, bool cycled)
{
	KUNIT_STATIC_STUB_REDIRECT(dcp_s2r_ext_rtkit_wake, dcp, control, cycled);
	if (!cycled)
		return apple_rtkit_sleep_return(dcp->rtk, control);

	return apple_rtkit_power_cycled_return(dcp->rtk, control);
}

/*
 * Re-open and restore a woken DCP's DARTs in order. When s2r_disp_dart_with_dcp is
 * true, defer clearing display_dark to apple_dart_display_streams(..., true, false)
 * so TTBR/TCR restore runs before dark-exit invalidation.
 */
static int dcp_s2r_wake_darts(struct apple_dcp *dcp)
{
	const struct dcp_s2r_layout *l = dcp_s2r_layout(dcp);
	int ret;

	/* Powered again: the invalidations held while it was dark run now. */
	if (dcp->s2r_disp_dart && !dcp->hw.s2r_disp_dart_with_dcp) {
		ret = dcp_s2r_dart_power_dark(dcp->s2r_disp_dart, false);
		if (ret)
			return ret;
	}
	/* After the domains, whose writes it would reject, the DART protects them again. */
	if (dcp->s2r_dcp_dart) {
		ret = dcp_s2r_dart_streams(dcp, dcp->s2r_dcp_dart, l->dcp_streams, true, false);
		if (ret)
			return ret;
	}
	/* Set up again before the firmware runs, which uses it right away. */
	if (dcp->hw.s2r_disp_dart_with_dcp && dcp->s2r_disp_dart)
		return dcp_s2r_dart_streams(dcp, dcp->s2r_disp_dart, l->disp_streams, true, false);

	return 0;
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

	/* Not over domains an earlier failed start left up: see dcp_s2r_start_stuck(). */
	if (dcp->s2r_start_stuck)
		return -EIO;
	dcp_s2r_forget_crash(dcp);
	if (!dcp->s2r_dcp_dart)
		return -ENODEV;
	ret = dcp_s2r_dart_gapf_ready(dcp->s2r_dcp_dart);
	if (!ret)
		ret = dcp_s2r_ext_domains_on(dcp);
	if (!ret)
		ret = dcp_s2r_wake_darts(dcp);
	if (ret)
		return ret;
	if (dcp_t8132_fw27(dcp)) {
		/* The stopped firmware cannot complete the previous release. */
		guard(mutex)(&dcp->hpd_mutex);
		WRITE_ONCE(dcp->t8132_release_late, false);
		dcp->dptxport[0].release_owed = false;
	}
	return dcp_s2r_ext_rtkit_wake(dcp, control, cycled);
}

static int dcp_s2r_ext_domains_off_regs(struct apple_dcp *dcp, void __iomem *ps, void __iomem *pmc)
{
	static const struct {
		u16 offset;
		u32 first, second;
		bool member;
	} steps[] = {
		{ 0x328, 0xf0400ff, 0xf0403f0 }, { 0x320, 0, 0x23f0, true }, { 0x288, 0, 0x23f0 },
	};
	bool all_off = true;
	int i, ret;
	u32 val;

	/*
	 * Its display DART goes off with DISPEXT0, and every framebuffer is mapped into it: a
	 * map during the hold would reach its registers. Dark until the domains are back.
	 */
	if (dcp->s2r_disp_dart) {
		ret = dcp_s2r_dart_power_dark(dcp->s2r_disp_dart, true);
		if (ret)
			return ret;
	}
	dcp->s2r_domains_up = false;
	dcp->ext_idle_domains_off = true;
	dcp_pmc_set(dcp, pmc, false);
	ret = 0;
	for (i = 0; i < ARRAY_SIZE(steps); i++) {
		int gated;

		if (steps[i].first)
			writel(steps[i].first, ps + steps[i].offset);
		writel(steps[i].second, ps + steps[i].offset);
		gated = dcp_s2r_poll_domain_off(dcp, ps, steps[i].offset, true,
						steps[i].member, &val);
		dev_dbg(dcp->dev, "DISPEXT0 power word %#x reads %#x: %d\n", steps[i].offset, val,
			gated);
		if (gated) {
			all_off = false;
			if (i == 0)
				ret = gated;
		}
	}
	dcp->ext_idle_power = all_off ? DCP_EXT_POWER_OFF : DCP_EXT_POWER_UNCERTAIN;

	return ret;
}

/* DISPEXT0 off in its own order, CPU first. Only the CPU has to power-gate to start again. */
static int dcp_s2r_ext_domains_off(struct apple_dcp *dcp)
{
	struct device_node *np;
	void __iomem *ps = NULL, *pmc = NULL;
	int ret = -ENODEV;

	if (dcp_s2r_ext_by_layout(dcp))
		return dcp_s2r_domains_off(dcp);

	np = of_parse_phandle(dcp->dev->of_node, "apple,display-power", 0);
	if (!np)
		return -ENODEV;
	ps = of_iomap(np, of_property_match_string(np, "reg-names", "ps"));
	pmc = of_iomap(np, of_property_match_string(np, "reg-names", "pmc-dcp"));
	of_node_put(np);
	if (ps && pmc)
		ret = dcp_s2r_ext_domains_off_regs(dcp, ps, pmc);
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
	on = FIELD_GET(GENMASK(7, 4), readl(ps + (dcp_s2r_ext_by_layout(dcp) ?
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

	/* Not over domains an earlier failed start left up: see dcp_s2r_start_stuck(). */
	if (dcp->s2r_start_stuck)
		return -EIO;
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

static int dcp_s2r_warm_rtkit_boot(struct apple_dcp *dcp)
{
	int ret;

	KUNIT_STATIC_STUB_REDIRECT(dcp_s2r_warm_rtkit_boot, dcp);
	ret = apple_rtkit_warm_restart(dcp->rtk);
	if (ret)
		return ret;

	writel(APPLE_DCP_COPROC_CPU_CONTROL_RUN, dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL);

	return apple_rtkit_boot_with(dcp->rtk, dcp->secure_rtk ? dcp_secure_port_map : NULL, dcp);
}

/* Restore the stopped, powered-down state after a failed post-domain start. */
static void dcp_s2r_mailbox_off(struct apple_dcp *dcp)
{
#if IS_ENABLED(CONFIG_DRM_APPLE_DISPLAY_KUNIT_TEST)
	if (dcp->s2r_test_ops && dcp->s2r_test_ops->mailbox_off) {
		dcp->s2r_test_ops->mailbox_off(dcp);
		return;
	}
#endif
	if (!IS_ERR_OR_NULL(dcp->rtk))
		apple_rtkit_mailbox_off(dcp->rtk);
}

/*
 * The display DART's streams off where dcp_s2r_stop_streams() leaves them to the
 * firmware's D572: a start that failed after D572 turned them on has no firmware
 * left to turn them off.
 */
static int dcp_s2r_disp_streams_off(struct apple_dcp *dcp)
{
#if IS_ENABLED(CONFIG_DRM_APPLE_DISPLAY_KUNIT_TEST)
	if (dcp->s2r_test_ops && dcp->s2r_test_ops->disp_streams_off)
		return dcp->s2r_test_ops->disp_streams_off(dcp);
#endif
	if (dcp->hw.s2r_disp_dart_with_dcp || !dcp->s2r_disp_dart)
		return 0;
	return apple_dart_display_streams(dcp->s2r_disp_dart, dcp_s2r_layout(dcp)->disp_streams,
					  false, true);
}

static void dcp_s2r_unwind_failed_start(struct apple_dcp *dcp)
{
	if (!dcp->s2r_domains_up || dcp->s2r_start_stuck)
		return;
	if (dcp->secure_rtk)
		dcp_secure_poll_stop(dcp);
	dcp_s2r_mailbox_off(dcp);
	dcp_s2r_stop_failed_start(dcp);
	/*
	 * A display DART still streaming must not lose its power: both are drained
	 * first, or the domains stay up. Either way, domains left up are a DCP
	 * nothing restarts cleanly.
	 */
	if (dcp_s2r_disp_streams_off(dcp) || dcp_s2r_stop_streams(dcp) ||
	    dcp_s2r_domains_off(dcp))
		dcp_s2r_start_stuck(dcp);
}

static int dcp_s2r_warm_restart(struct apple_dcp *dcp)
{
	int ret;

	/* Not over domains an earlier failed start left up: see dcp_s2r_start_stuck(). */
	if (dcp->s2r_start_stuck)
		return -EIO;
	/* The restarted firmware has lost the opaque-X property. */
	iomfb_opaque_x_restarted(dcp);
	iomfb_edr_poweroff_v27(dcp);

#if IS_ENABLED(CONFIG_DRM_APPLE_DISPLAY_KUNIT_TEST)
	if (dcp->s2r_test_ops) {
		dcp_s2r_forget_crash(dcp);
		ret = dcp_s2r_domains_on(dcp);
		if (ret)
			return ret;
		writel(APPLE_DCP_COPROC_CPU_CONTROL_RUN,
		       dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL);
		return dcp->s2r_test_ops->boot ? dcp->s2r_test_ops->boot(dcp) : 0;
	}
#endif
	if (IS_ERR_OR_NULL(dcp->rtk))
		return -ENODEV;
	dcp_s2r_forget_crash(dcp);
	iomfb_v27_idle_cache_reset(dcp);
	ret = dcp_s2r_domains_on(dcp);
	if (ret)
		return ret;
	ret = dcp_s2r_wake_darts(dcp);
	if (ret)
		return ret;

	if (dcp->secure_rtk) {
		dcp_secure_poll_stop(dcp);
		ret = apple_rtkit_port_restart(dcp->secure_rtk);
		if (ret)
			return ret;
	}

	ret = dcp_s2r_warm_rtkit_boot(dcp);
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
		dcp_s2r_unwind_failed_start(dcp);
		return ret;
	}
	if (READ_ONCE(dcp->pipe_off_since_start))
		return 0;

	WRITE_ONCE(dcp->s2r_dart_err, 0);
	reinit_completion(&dcp->s2r_dart_done);
	WRITE_ONCE(dcp->s2r_active, true);

	/* Out of band; either channel answered on macOS. */
	ret = dcp_s2r_power(dcp, true, true, true);
	if (ret) {
		dev_err(dcp->dev, "no reply to set_power_state(1): %d\n", ret);
		dcp_s2r_dart_end(dcp);
		goto out;
	}
	done = wait_for_completion_timeout(&dcp->s2r_dart_done,
					   msecs_to_jiffies(dcp_s2r_d572_timeout_ms(dcp)));
	dcp_s2r_dart_end(dcp);
	if (!done && !completion_done(&dcp->s2r_dart_done)) {
		dev_warn(dcp->dev, "no D572 after set_power_state(1), scanout DART left off\n");
		ret = -ETIMEDOUT;
		goto out;
	}
	ret = READ_ONCE(dcp->s2r_dart_err);
	if (ret)
		dev_err(dcp->dev, "display DART stream on failed on D572: %d\n", ret);
out:
	if (ret)
		dcp_s2r_unwind_failed_start(dcp);

	return ret;
}

static bool dcp_s2r_ps_is_off(u32 val)
{
	return !(val & (GENMASK(7, 4) | GENMASK(3, 0) | BIT(28)));
}

/* Power kept: lowered as DPMS off does. A failed flush left the GAPF slice faulting that. */
static int dcp_s2r_refused_domains_off(struct apple_dcp *dcp)
{
	const struct dcp_s2r_layout *l = dcp_s2r_layout(dcp);
	int ret;

	/* Not over domains an earlier failed start left up: see dcp_s2r_start_stuck(). */
	if (dcp->s2r_start_stuck)
		return -EIO;
	if (l) {
		void __iomem *ps, *pwrgate, *pmc;
		bool all_off = false;

		if (!dcp_s2r_map_power(dcp, &ps, &pwrgate, &pmc))
			all_off = dcp_s2r_ps_is_off(readl(ps + l->disp_cpu)) &&
				  dcp_s2r_ps_is_off(readl(ps + l->disp_fe)) &&
				  (!l->disp_sys ||
				   dcp_s2r_ps_is_off(readl(ps + l->disp_sys)));
		dcp_s2r_unmap_power(dcp, ps, pwrgate, pmc);
		if (all_off) {
			dcp->s2r_domains_up = false;
			if (dcp->hw.s2r_ext) {
				dcp->ext_idle_domains_off = true;
				dcp->ext_idle_power = DCP_EXT_POWER_OFF;
			}
			return 0;
		}
	}
	ret = dcp->s2r_dcp_dart ? apple_dart_gapf_ready(dcp->s2r_dcp_dart) : -ENODEV;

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
		if (dcp->external_native || dcp->fixed_phy) {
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
	if (dcp->ext_idle_initialized && dcp_ext_idle_capable(dcp)) {
		scoped_guard(mutex, &dcp->ext_idle_lock) {
			scoped_guard(mutex, &dcp->hpd_mutex)
				WRITE_ONCE(dcp->ext_idle_paused, false);
			if (dcp->ext_idle_state != DCP_EXT_IDLE_CLOSED) {
				WRITE_ONCE(dcp->ext_idle_state, DCP_EXT_IDLE_ON);
				dcp->ext_idle_err = 0;
			}
		}
		dcp_ext_idle_kick(dcp);
	}
}

/*
 * If the display doesn't come back, the panel stays dark until reboot, and the driver
 * must not talk to the stopped firmware, so treat it as a crashed DCP. Nothing else in
 * the system depends on it.
 */
static int dcp_s2r_restart(struct apple_dcp *dcp, bool real)
{
	int ret = -EAGAIN;

	if (dcp_ext_idle_failed_dark(dcp)) {
		dcp_s2r_put_darts(dcp);
		return 0;
	}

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
	if (dcp_ext_idle_failed_dark(dcp))
		return 0;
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

static bool dcp_ext_idle_capable(struct apple_dcp *dcp)
{
	if (dcp->t6041_ext_idle || dcp_v27_ext_idle_capable(dcp))
		return true;
	return dcp_s2r_ext_capable(dcp) &&
	       !dcp->hw.no_ext_idle &&
	       dcp->fw_compat == DCP_FIRMWARE_V_27_0 &&
	       dcp->fixed_connector_type == DRM_MODE_CONNECTOR_USB &&
	       !dcp->hdmi_hpd;
}

static bool dcp_t6041_ext_idle_busy(struct apple_dcp *dcp)
{
	if (!READ_ONCE(dcp->active) || dcp_hibernating() || READ_ONCE(dcp_t6041_down) ||
	    READ_ONCE(dcp->s2r_fw_down) || READ_ONCE(dcp->ext_dead) ||
	    READ_ONCE(dcp->ext_relinking) || READ_ONCE(dcp->ext_plug_wait) ||
	    READ_ONCE(dcp->mode_state.valid) || READ_ONCE(dcp->split.active) ||
	    (dcp->fixed_connector && READ_ONCE(dcp->fixed_connector->connected)))
		return true;

	/* An unreadable HPD line is not evidence of an unplug. */
	return dcp->hdmi_hpd && (!dcp->hdmi_hpd_irq ||
				 gpiod_get_value_cansleep(dcp->hdmi_hpd) != 0);
}

static bool dcp_ext_idle_eligible(struct apple_dcp *dcp)
{
	return dcp_ext_idle_capable(dcp) &&
	       (!dcp->t6041_ext_idle || !dcp_t6041_ext_idle_busy(dcp)) &&
	       !READ_ONCE(dcp->ext_idle_unsupported) &&
	       !READ_ONCE(dcp->crashed) &&
	       !IS_ERR_OR_NULL(dcp->rtk) &&
	       pm_suspend_target_state == PM_SUSPEND_ON &&
	       !READ_ONCE(dcp->sleep_v27_closed) &&
	       !READ_ONCE(dcp->peer_reserved) &&
	       !READ_ONCE(dcp->peer_owner) &&
	       !READ_ONCE(dcp->active_typec_route) &&
	       !READ_ONCE(dcp->typec_cable_connected) &&
	       !READ_ONCE(dcp->external_cable) &&
	       !READ_ONCE(dcp->external_running) &&
	       !dcp->ext_idle_audio_users &&
	       !(dcp->connector && READ_ONCE(dcp->connector->connected));
}

static void dcp_ext_idle_open(struct apple_dcp *dcp)
{
	if (!dcp || !dcp->ext_idle_initialized)
		return;
	guard(mutex)(&dcp->ext_idle_lock);
	dcp->ext_idle_armed = false;
	if (dcp->ext_idle_domains_off || dcp->ext_idle_power != DCP_EXT_POWER_ON) {
		WRITE_ONCE(dcp->ext_idle_state, DCP_EXT_IDLE_FAILED);
		return;
	}
	dcp->ext_idle_v27 = false;
	dcp->ext_idle_disp_saved = false;
	WRITE_ONCE(dcp->ext_idle_unsupported, false);
	WRITE_ONCE(dcp->ext_idle_state, DCP_EXT_IDLE_ON);
	dcp->ext_idle_err = 0;
	scoped_guard(mutex, &dcp->hpd_mutex)
		WRITE_ONCE(dcp->ext_idle_paused, false);
}

static int dcp_ext_idle_wake_locked(struct apple_dcp *dcp)
{
	ktime_t start = ktime_get();
	int ret;

	lockdep_assert_held(&dcp->ext_idle_lock);
	dcp_s2r_find_darts(dcp);
	if (dcp->t6041_ext_idle)
		ret = dcp_t6041_ext_idle_wake(dcp);
	else if (dcp->ext_idle_v27)
		ret = dcp_v27_ext_idle_wake(dcp);
	else
		ret = dcp_s2r_ext_start(dcp, true);
	dcp_s2r_put_darts(dcp);
	if (ret) {
		WRITE_ONCE(dcp->ext_idle_state, DCP_EXT_IDLE_FAILED);
		dcp->ext_idle_err = ret;
		WRITE_ONCE(dcp->crashed, true);
		dev_err(dcp->dev, "dcpext idle: wake failed: %d\n", ret);
		return ret;
	}
	dcp->ext_idle_v27 = false;
	WRITE_ONCE(dcp->ext_idle_state, DCP_EXT_IDLE_ON);
	dcp->ext_idle_err = 0;
	WRITE_ONCE(dcp->crashed, false);
	WRITE_ONCE(dcp->s2r_fw_down, false);
	iomfb_pause_presentation(dcp, false);
	scoped_guard(mutex, &dcp->hpd_mutex)
		WRITE_ONCE(dcp->ext_idle_paused, false);
	dev_dbg(dcp->dev, "dcpext idle: woke in %lld ms\n",
		ktime_ms_delta(ktime_get(), start));
	return 0;
}

static void dcp_ext_idle_close(struct apple_dcp *dcp, bool wake)
{
	if (!dcp || !dcp->ext_idle_initialized)
		return;
	scoped_guard(mutex, &dcp->ext_idle_lock) {
		if (!dcp_ext_idle_capable(dcp) &&
		    dcp->ext_idle_state == DCP_EXT_IDLE_ON &&
		    !dcp->ext_idle_armed &&
		    !dcp->ext_idle_domains_off &&
		    dcp->ext_idle_power == DCP_EXT_POWER_ON)
			return;
		dcp->ext_idle_armed = false;
		if (!wake || dcp->ext_idle_state != DCP_EXT_IDLE_OFF)
			WRITE_ONCE(dcp->ext_idle_state, DCP_EXT_IDLE_CLOSED);
	}
	cancel_delayed_work_sync(&dcp->ext_idle_wq);
	scoped_guard(mutex, &dcp->ext_idle_lock) {
		if (wake && dcp->ext_idle_state == DCP_EXT_IDLE_OFF)
			dcp_ext_idle_wake_locked(dcp);
		WRITE_ONCE(dcp->ext_idle_state, DCP_EXT_IDLE_CLOSED);
	}
	dcp_peer_idle_drain(dcp);
}

/*
 * Disarm and drain idle work before system suspend. When @keep_v27_dark is set
 * (V27 firmware deep sleep), an external DCP already powered off by V27 idle
 * gating keeps its firmware stopped, domains off, and DARTs power-dark across
 * the sleep instead of waking only to be stopped again.
 */
static int __dcp_ext_idle_suspend(struct apple_dcp *dcp, bool keep_v27_dark)
{
	if (!dcp || !dcp->ext_idle_initialized)
		return 0;
	scoped_guard(mutex, &dcp->ext_idle_lock)
		dcp->ext_idle_armed = false;
	cancel_delayed_work_sync(&dcp->ext_idle_wq);

	guard(mutex)(&dcp->ext_idle_lock);
	if (dcp->ext_idle_state == DCP_EXT_IDLE_OFF) {
		if (keep_v27_dark && dcp_v27_ext_idle_dark_locked(dcp))
			return 0;
		return dcp_ext_idle_wake_locked(dcp);
	}
	/* Host stop needs every T6041 external pipe accessible. */
	if (dcp->t6041_ext_idle && dcp->ext_idle_state == DCP_EXT_IDLE_FAILED)
		return dcp->ext_idle_err ?: -EIO;
	if (dcp_ext_idle_failed_dark_locked(dcp))
		return 0;
	if (dcp->ext_idle_domains_off || dcp->ext_idle_power != DCP_EXT_POWER_ON)
		return dcp->ext_idle_err ?: -EIO;
	return 0;
}

static int dcp_ext_idle_suspend(struct apple_dcp *dcp)
{
	return __dcp_ext_idle_suspend(dcp, false);
}

void dcp_ext_idle_kick(struct apple_dcp *dcp)
{
	if (!dcp || !dcp->ext_idle_initialized || !dcp_ext_idle_capable(dcp))
		return;
	guard(mutex)(&dcp->ext_idle_lock);
	if (dcp->ext_idle_state != DCP_EXT_IDLE_ON || READ_ONCE(dcp->ext_idle_unsupported))
		return;
	dcp->ext_idle_armed = true;
	mod_delayed_work(system_dfl_wq, &dcp->ext_idle_wq,
			 msecs_to_jiffies(DCP_EXT_IDLE_OFF_DELAY_MS));
}

static bool dcp_t6041_ext_idle_settled(struct apple_dcp *dcp)
{
	struct apple_dcp_afkep *eps[] = { dcp->dptx_controller_ep, dcp->dptxep };
	unsigned int i;

	/* A timed-out DPTX request may still be using the PHY. */
	for (i = 0; i < ARRAY_SIZE(eps); i++)
		if (!IS_ERR_OR_NULL(eps[i]) && eps[i]->wq && !afk_host_idle(eps[i]))
			return false;
	return iomfb_channels_idle(dcp);
}

DEFINE_FREE(dcp_idle_xbar, struct apple_dcp *, dcp_fabric_release_fixed_xbar_idle(_T))

static void dcp_ext_idle_off_work(struct work_struct *work)
{
	struct apple_dcp *dcp = container_of(to_delayed_work(work),
					  struct apple_dcp, ext_idle_wq);
	/* Drop ext_idle_lock before acquiring the fabric lock as attach does. */
	struct apple_dcp *release_xbar __free(dcp_idle_xbar) = NULL;
	ktime_t start = ktime_get();
	bool defer = false, idle, use_v27;
	int ret;

	if (dcp->t6041_ext_idle) {
		/*
		 * Hotplug and endpoint callbacks can take ext_idle_lock. Join
		 * them without it, then recheck after any competing attach.
		 */
		scoped_guard(mutex, &dcp->ext_idle_lock) {
			if (dcp->ext_idle_state != DCP_EXT_IDLE_ON ||
			    !dcp->ext_idle_armed || !dcp_ext_idle_eligible(dcp))
				return;
		}
		dcp_s2r_ext_quiesce_endpoints(dcp);
	}

	guard(mutex)(&dcp->ext_idle_lock);
	if (dcp->ext_idle_state != DCP_EXT_IDLE_ON ||
	    !dcp->ext_idle_armed ||
	    !dcp_ext_idle_eligible(dcp))
		return;
	use_v27 = dcp_v27_ext_idle_capable(dcp);

	/*
	 * Once bound and suspended, the audio DMA only starts again through
	 * dcp_audio_dma_get(), which waits for this lock and wakes the DCP, or
	 * on a connected link, which the checks below exclude.
	 */
	if (dcp_audio_dma_busy(dcp)) {
		mod_delayed_work(system_dfl_wq, &dcp->ext_idle_wq,
				 msecs_to_jiffies(DCP_EXT_IDLE_OFF_DELAY_MS));
		dev_dbg(dcp->dev, "dcpext idle: audio DMA not suspended yet, deferring\n");
		return;
	}

	scoped_guard(mutex, &dcp->hpd_mutex) {
		if ((!dcp->typec_work_enabled && !(dcp->t6041_ext_idle && dcp->hdmi_hpd)) ||
		    dcp->ext_idle_paused ||
		    (dcp->t6041_ext_idle && dcp->dptxport[1].connected) ||
		    dcp->typec_cable_connected ||
		    dcp->dptxport[0].connected ||
		    READ_ONCE(dcp->typec_hpd_held) ||
		    READ_ONCE(dcp->active_typec_route))
			return;
		if (dcp_t8132_port_held_locked(dcp) ||
		    dcp->dptxport[0].release_owed ||
		    (dcp->t6041_ext_idle && dcp->dptxport[1].release_owed) ||
		    work_busy(&dcp->t8132_port_work) ||
		    work_busy(&dcp->typec_reconnect_wq.work) ||
		    work_busy(&dcp->placeholder_edid_wq.work) ||
		    work_busy(&dcp->typec_relink_wq.work) ||
		    work_busy(&dcp->typec_dropped_wq.work) ||
		    work_busy(&dcp->tb_event_work)) {
			defer = true;
		} else {
			WRITE_ONCE(dcp->ext_idle_paused, true);
			dcp->typec_generation++;
			dcp_firmware_metadata_connection(dcp, dcp->typec_generation, false);
		}
	}
	if (defer) {
		mod_delayed_work(system_dfl_wq, &dcp->ext_idle_wq,
				 msecs_to_jiffies(DCP_EXT_IDLE_OFF_DELAY_MS));
		dev_dbg(dcp->dev, "dcpext idle: Type-C work busy, deferring\n");
		return;
	}

	dcp_drain_for_sleep(dcp);
	cancel_delayed_work_sync(&dcp->swap_watchdog_wq);
	iomfb_pause_presentation(dcp, true);
	if (iomfb_queue_settle(dcp, msecs_to_jiffies(500))) {
		iomfb_pause_presentation(dcp, false);
		scoped_guard(mutex, &dcp->hpd_mutex)
			WRITE_ONCE(dcp->ext_idle_paused, false);
		mod_delayed_work(system_dfl_wq, &dcp->ext_idle_wq,
				 msecs_to_jiffies(DCP_EXT_IDLE_OFF_DELAY_MS));
		dev_dbg(dcp->dev, "dcpext idle: updates pending, deferring\n");
		return;
	}

	dcp_s2r_find_darts(dcp);
	if (!dcp->s2r_dcp_dart || ((use_v27 || dcp->t6041_ext_idle) && !dcp->s2r_disp_dart)) {
		ret = -ENODEV;
		goto err_defer_darts;
	}
	if (use_v27 || dcp->t6041_ext_idle) {
		bool peer_busy;

		scoped_guard(mutex, &dcp_peer_lock) {
			peer_busy = dcp->peer_reserved || dcp->peer_owner;
			if (!peer_busy)
				WRITE_ONCE(dcp->ext_idle_state, DCP_EXT_IDLE_STOPPING);
		}
		if (peer_busy) {
			ret = -EBUSY;
			goto err_defer_darts;
		}
	}
	if (dcp->t6041_ext_idle) {
		if (dcp_t6041_ext_idle_busy(dcp) || !dcp_t6041_ext_idle_settled(dcp)) {
			ret = -EBUSY;
			goto err_defer_darts;
		}
		ret = apple_dart_display_keep(dcp->s2r_disp_dart, DCP_S2R_DISP_STREAMS, true);
		if (ret < 0)
			goto err_defer_darts;
		ret = apple_dart_display_keep(dcp->s2r_dcp_dart, DCP_S2R_DCP_STREAMS, true);
		if (ret < 0)
			goto err_defer_darts;
	}
	if (use_v27) {
		ret = dcp_v27_ext_idle_prepare(dcp);
		if (ret)
			goto err_defer_darts;
	}
	if (dcp->s2r_disp_dart) {
		ret = apple_dart_power_dark(dcp->s2r_disp_dart, true);
		if (ret) {
			int un_ret = apple_dart_power_dark(dcp->s2r_disp_dart, false);

			if (un_ret) {
				dev_err(dcp->dev, "dcpext idle: display DART reopen failed: %d\n",
					un_ret);
				ret = un_ret;
				goto err_latch_fail;
			}
			goto err_defer_darts;
		}
	}
	ret = apple_dart_power_dark(dcp->s2r_dcp_dart, true);
	if (ret) {
		int un_ret = apple_dart_power_dark(dcp->s2r_dcp_dart, false);

		if (dcp->s2r_disp_dart)
			un_ret = apple_dart_power_dark(dcp->s2r_disp_dart, false) ?: un_ret;
		if (un_ret) {
			dev_err(dcp->dev, "dcpext idle: DART reopen failed after entry error: %d\n",
				un_ret);
			ret = un_ret;
			goto err_latch_fail;
		}
		goto err_defer_darts;
	}

	if (use_v27) {
		dcp->ext_idle_v27 = true;
		ret = dcp_v27_ext_idle_off(dcp);
		if (ret > 0)
			goto err_rollback;
		if (ret) {
			if (!READ_ONCE(dcp->s2r_fw_down) &&
			    dcp->ext_idle_power == DCP_EXT_POWER_ON) {
				dcp->ext_idle_v27 = false;
				goto err_prestop_fail;
			}
			if (dcp->ext_idle_power == DCP_EXT_POWER_ON) {
				if (dcp->s2r_disp_dart)
					apple_dart_power_dark(dcp->s2r_disp_dart, false);
				apple_dart_power_dark(dcp->s2r_dcp_dart, false);
			}
			goto err_latch_fail;
		}
		dcp_s2r_put_darts(dcp);
		dcp->ext_idle_armed = false;
		WRITE_ONCE(dcp->ext_idle_state, DCP_EXT_IDLE_OFF);
		dev_dbg(dcp->dev, "dcpext idle: powered off in %lld ms\n",
			ktime_ms_delta(ktime_get(), start));
		return;
	}

	ret = dcp_s2r_500(dcp);
	if (ret == -ENOMEM) {
		int un_ret = apple_dart_power_dark(dcp->s2r_dcp_dart, false);

		if (dcp->s2r_disp_dart)
			un_ret = apple_dart_power_dark(dcp->s2r_disp_dart, false) ?: un_ret;
		if (un_ret) {
			dev_err(dcp->dev, "dcpext idle: DART reopen failed after A500 -ENOMEM: %d\n",
				un_ret);
			ret = un_ret;
			goto err_latch_fail;
		}
		goto err_defer_darts;
	}
	if (ret) {
		dev_warn(dcp->dev, "dcpext idle: A500 failed: %d\n", ret);
		goto err_prestop_fail;
	}
	ret = read_poll_timeout(iomfb_channels_idle, idle, idle, 1000, 100000, false, dcp);
	if (ret) {
		dev_warn(dcp->dev, "dcpext idle: firmware calls still in flight, aborting: %d\n",
			 ret);
		goto err_prestop_fail;
	}

	if (dcp->t6041_ext_idle) {
		ret = dcp_t6041_ext_idle_off(dcp);
		if (ret > 0)
			goto err_rollback;
		if (ret) {
			dev_warn(dcp->dev, "dcpext idle: T6041 stop failed: %d\n", ret);
			if (!READ_ONCE(dcp->s2r_fw_down))
				goto err_prestop_fail;
			goto err_latch_fail;
		}
		if (dcp->fixed_phy_off)
			release_xbar = dcp;
		goto powered_off;
	}

	ret = apple_rtkit_sleep_stop(dcp->rtk,
				     dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL);
	if (ret) {
		dev_warn(dcp->dev, "dcpext idle: RTKit stop failed: %d\n", ret);
		goto err_prestop_fail;
	}

	WRITE_ONCE(dcp->s2r_fw_down, true);
	ret = dcp_s2r_stop_streams(dcp);
	if (ret) {
		dev_warn(dcp->dev, "dcpext idle: DART stream stop failed: %d\n", ret);
		if (!dcp->hw.s2r_disp_dart_with_dcp && dcp->s2r_disp_dart)
			apple_dart_power_dark(dcp->s2r_disp_dart, false);
		dcp_s2r_put_darts(dcp);
		WRITE_ONCE(dcp->ext_idle_state, DCP_EXT_IDLE_FAILED);
		dcp->ext_idle_err = ret;
		dcp->ext_idle_armed = false;
		WRITE_ONCE(dcp->crashed, true);
		return;
	}

	ret = dcp_s2r_ext_domains_off(dcp);
	dcp_pmc_forget(dcp);
	if (ret) {
		dev_warn(dcp->dev, "dcpext idle: domain power-off failed (%d), restarting\n", ret);
		ret = dcp_s2r_ext_cycle(dcp);
		dcp_s2r_put_darts(dcp);
		if (ret) {
			WRITE_ONCE(dcp->ext_idle_state, DCP_EXT_IDLE_FAILED);
			dcp->ext_idle_err = ret;
			dcp->ext_idle_armed = false;
			WRITE_ONCE(dcp->crashed, true);
			return;
		}
		WRITE_ONCE(dcp->s2r_fw_down, false);
		iomfb_pause_presentation(dcp, false);
		scoped_guard(mutex, &dcp->hpd_mutex)
			WRITE_ONCE(dcp->ext_idle_paused, false);
		return;
	}

powered_off:
	dcp_s2r_put_darts(dcp);

	dcp->ext_idle_armed = false;
	WRITE_ONCE(dcp->ext_idle_state, DCP_EXT_IDLE_OFF);
	dev_dbg(dcp->dev, "dcpext idle: powered off in %lld ms\n",
		ktime_ms_delta(ktime_get(), start));
	return;

err_rollback:
	/* Firmware is live again. Reopen both DARTs before admitting work. */
	dcp->ext_idle_v27 = false;
	ret = apple_dart_power_dark(dcp->s2r_dcp_dart, false);
	if (dcp->s2r_disp_dart)
		ret = apple_dart_power_dark(dcp->s2r_disp_dart, false) ?: ret;
	if (ret) {
		dev_err(dcp->dev, "dcpext idle: DART reopen failed after rollback: %d\n", ret);
		goto err_latch_fail;
	}
	if (READ_ONCE(dcp->ext_idle_unsupported))
		dcp->ext_idle_armed = false;
	ret = -EAGAIN;
err_defer_darts:
	dcp_s2r_put_darts(dcp);
	WRITE_ONCE(dcp->ext_idle_state, DCP_EXT_IDLE_ON);
	iomfb_pause_presentation(dcp, false);
	scoped_guard(mutex, &dcp->hpd_mutex)
		WRITE_ONCE(dcp->ext_idle_paused, false);
	if (!dcp->ext_idle_armed)
		return;
	mod_delayed_work(system_dfl_wq, &dcp->ext_idle_wq,
			 msecs_to_jiffies(DCP_EXT_IDLE_OFF_DELAY_MS));
	dev_dbg(dcp->dev, "dcpext idle: deferring before stop (%d)\n", ret);
	return;

err_prestop_fail:
	apple_dart_power_dark(dcp->s2r_dcp_dart, false);
	if (dcp->s2r_disp_dart)
		apple_dart_power_dark(dcp->s2r_disp_dart, false);
err_latch_fail:
	dcp_s2r_put_darts(dcp);
	WRITE_ONCE(dcp->ext_idle_state, DCP_EXT_IDLE_FAILED);
	dcp->ext_idle_err = ret;
	dcp->ext_idle_armed = false;
	WRITE_ONCE(dcp->crashed, true);
}

static int dcp_ext_idle_wake_internal(struct apple_dcp *dcp, bool pin_audio)
{
	int ret;

	if (!dcp || !dcp->ext_idle_initialized)
		return 0;
	guard(mutex)(&dcp->ext_idle_lock);
	dcp->ext_idle_armed = false;
	cancel_delayed_work(&dcp->ext_idle_wq);
	if (dcp->ext_idle_state == DCP_EXT_IDLE_CLOSED)
		return -ENODEV;
	if (dcp->ext_idle_state == DCP_EXT_IDLE_FAILED)
		return dcp->ext_idle_err ?: -EIO;
	if (dcp->ext_idle_state != DCP_EXT_IDLE_ON) {
		ret = dcp_ext_idle_wake_locked(dcp);
		if (ret)
			return ret;
	}
	if (pin_audio)
		dcp->ext_idle_audio_users++;
	return 0;
}

int dcp_ext_idle_wake(struct apple_dcp *dcp)
{
	return dcp_ext_idle_wake_internal(dcp, false);
}

/*
 * Keep an idle-capable external DCP powered while its DP audio device holds
 * an ADMA TX channel open (ps_dispext*_adma sits under DISPEXT*_SYS).
 */
int dcp_audio_dma_get(struct device *dev)
{
	KUNIT_STATIC_STUB_REDIRECT(dcp_audio_dma_get, dev);
	if (!dev || dev->driver != &apple_platform_driver.driver)
		return 0;
	return dcp_ext_idle_wake_internal(dev_get_drvdata(dev), true);
}

void dcp_audio_dma_put(struct device *dev)
{
	struct apple_dcp *dcp;

	KUNIT_STATIC_STUB_REDIRECT(dcp_audio_dma_put, dev);
	if (!dev || dev->driver != &apple_platform_driver.driver)
		return;
	dcp = dev_get_drvdata(dev);
	if (!dcp || !dcp->ext_idle_initialized)
		return;
	scoped_guard(mutex, &dcp->ext_idle_lock) {
		if (WARN_ON(!dcp->ext_idle_audio_users))
			return;
		dcp->ext_idle_audio_users--;
		if (dcp->ext_idle_audio_users)
			return;
	}
	dcp_ext_idle_kick(dcp);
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

	/*
	 * A T6030 27.2 external processor (ext272) is registered here only for the end of a
	 * dark wake that didn't resume it. Nothing else here is its path.
	 */
	if (dcp->ext272) {
		if (action == PM_POST_SUSPEND)
			dcp_ext272_dark_finish(dcp);
		return NOTIFY_DONE;
	}
	if (action == PM_POST_SUSPEND) {
		dcp_s2r_dark_finish(dcp);
		dcp_v27_dark_replug_owed(dcp);
		if (dcp_ext_idle_capable(dcp))
			dcp_ext_idle_kick(dcp);
	}
	/*
	 * An external display processor that has crashed cannot take its sleep calls, and
	 * the SoC cannot power down around it: the sleep is refused here, before the tasks
	 * freeze and before any device or port controller is told of it, so nothing has to be
	 * brought back. The processor stays as it is until a reboot.
	 */
	if (action == PM_SUSPEND_PREPARE && dcp->hw.external_processor &&
	    !pm_suspend_default_s2idle() && !pm_suspend_no_platform() &&
	    READ_ONCE(dcp->crashed) && !dcp_ext_idle_failed_dark(dcp)) {
		dev_warn(dcp->dev, "the external display processor has crashed: sleep refused before anything is stopped (a reboot brings it back)\n");
		return notifier_from_errno(-EBUSY);
	}

	return NOTIFY_DONE;
}

static void dcp_s2r_pm_unregister(void *data)
{
	struct apple_dcp *dcp = data;

	if (!dcp->s2r_pm_nb_registered)
		return;
	dcp->s2r_pm_nb_registered = false;
	unregister_pm_notifier(&dcp->s2r_pm_nb);
}

static int dcp_s2r_pm_register(struct apple_dcp *dcp)
{
	int ret;

	if (dcp->s2r_pm_nb_registered)
		return 0;
	if (!dcp_s2r_ext_capable(dcp) && !dcp->hw.external_processor &&
	    !dcp->ext272)
		return 0;
	dcp->s2r_pm_nb.notifier_call = dcp_s2r_pm_notify;
	ret = register_pm_notifier(&dcp->s2r_pm_nb);
	if (ret)
		return ret;
	dcp->s2r_pm_nb_registered = true;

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

static bool dcp_t6041_internal_capable(struct apple_dcp *dcp);
static int dcp_t6041_internal_stop_locked(struct apple_dcp *host, bool dpms);
static int dcp_t6041_internal_start_locked(struct apple_dcp *host);

static bool dcp_t6041_dpms_capable(struct apple_dcp *dcp)
{
	return dcp_t6041_internal_capable(dcp);
}

/*
 * DPMS on an internal panel with hw.s2r or T6041 host-stop as macOS does a
 * display sleep: the backlight to 0, then the firmware stopped and the display
 * domains off, and the reverse on wake. Not during a firmware-driven system
 * sleep: that path stops the firmware itself.
 *
 * A suspend-to-idle has no such path. Its CRTC goes off from the DRM device's
 * suspend, which comes here as a DPMS off: without the power-off the hw.s2r
 * firmware would run through the whole sleep unless the compositor had blanked
 * the display first. The flag is only current while a sleep is under way. The
 * T6041 host-stop keeps refusing during any system sleep.
 */
static bool dcp_dpms_power_cycles(struct apple_dcp *dcp)
{
	if (pm_suspend_target_state == PM_SUSPEND_ON)
		return dcp_s2r_capable(dcp) || dcp_t6041_dpms_capable(dcp);

	return dcp_s2r_capable(dcp) && !dcp_t6041_dpms_capable(dcp) &&
	       !pm_suspend_via_firmware();
}

/*
 * T8142 (J704): a dcpext whose display pipe is on, or powering on, while the internal DCP's
 * pipe is off crashes about 0.02 to 0.2 s later ("[CED] CLLT escalation detected"; it stays
 * down until a reboot). Seen when DPMS off stopped the internal firmware under a scanning
 * dcpext (lid close with an external display), and when a dcpext powered on with the internal
 * firmware stopped, or started again but with its pipe still off. With the internal pipe on
 * and its panel soft-powered off, neither happened.
 *
 * So a dcpext holds the internal pipe from before its power-on to the end of its power-off.
 * Taking the hold powers a stopped internal pipe on first, panel dark, as a wake with the lid
 * open does. While a hold is out, DPMS off of the internal DCP only soft-powers its panel
 * off, as without apple,display-power, and the firmware stops once the last hold is back.
 *
 * The count is raised before the internal DCP's s2r_prewarm_lock is taken and read under
 * that lock, so a stop either sees the hold or is over before the dcpext goes on.
 */
#define DCP_EXT_HOLD_STOP_MS	2000

static void dcp_s2r_light_running(struct apple_dcp *dcp);

static DEFINE_MUTEX(dcp_ext_hold_lock);
static struct apple_dcp *dcp_ext_hold_int;
static atomic_t dcp_ext_holds;

static bool dcp_ext_held(struct apple_dcp *dcp)
{
	return atomic_read(&dcp_ext_holds) > 0 &&
	       dcp->hw.ext_holds_int_pipe && !dcp->hw.external_processor;
}

static void dcp_ext_hold_unregister(void *data)
{
	guard(mutex)(&dcp_ext_hold_lock);
	if (dcp_ext_hold_int == data)
		dcp_ext_hold_int = NULL;
}

static int dcp_ext_hold_register(struct apple_dcp *dcp)
{
	if (!dcp->hw.ext_holds_int_pipe || dcp->hw.external_processor)
		return 0;
	scoped_guard(mutex, &dcp_ext_hold_lock)
		dcp_ext_hold_int = dcp;
	return devm_add_action_or_reset(dcp->dev, dcp_ext_hold_unregister, dcp);
}

/* The internal DCP's pipe on for a dcpext, panel dark, if DPMS off or a sleep stopped it. */
static void dcp_ext_hold_light(struct apple_dcp *dcp)
{
	ktime_t start = ktime_get();
	int ret;

	flush_work(&dcp->s2r_prewarm_work);
	guard(mutex)(&dcp->s2r_prewarm_lock);
	if (!dcp->dpms_powered_off || !dcp_dpms_power_cycles(dcp) || READ_ONCE(dcp->crashed) ||
	    IS_ERR_OR_NULL(dcp->rtk))
		return;
	if (READ_ONCE(dcp->s2r_fw_down)) {
		dcp_s2r_find_darts(dcp);
		ret = dcp_s2r_warm_restart(dcp);
		if (ret) {
			dcp_s2r_unwind_failed_start(dcp);
			dcp_s2r_put_darts(dcp);
			dev_err(dcp->dev, "firmware start for an external display failed: %d\n",
				ret);
			return;
		}
		dcp_s2r_put_darts(dcp);
		WRITE_ONCE(dcp->s2r_fw_down, false);
	} else if (!dcp->s2r_prewarmed && !dcp->s2r_refused_off) {
		return;
	}
	/* As dcp_s2r_prewarm_work() lights it: DPMS on finds it lit, or its timeout stops it. */
	dcp->s2r_prewarmed = false;
	dcp->s2r_refused_off = false;
	dcp->dpms_powered_off = false;
	dcp_s2r_light_running(dcp);
	if (READ_ONCE(dcp->crashed))
		return;
	dcp->s2r_wake_lit = true;
	dcp->s2r_wake_lit_at = ktime_get();
	mod_delayed_work(system_freezable_wq, &dcp->s2r_prewarm_off_wq,
			 msecs_to_jiffies(READ_ONCE(wake_prewarm_ms)));
	dev_info(dcp->dev, "external display powering on: display pipe on in %lld ms, panel dark\n",
		 ktime_ms_delta(dcp->s2r_wake_lit_at, start));
}

/* Before a dcpext's power-on. */
static void dcp_ext_hold(struct apple_dcp *ext)
{
	if (!ext->hw.ext_holds_int_pipe || !ext->hw.external_processor)
		return;
	guard(mutex)(&dcp_ext_hold_lock);
	if (!ext->ext_hold) {
		ext->ext_hold = true;
		atomic_inc(&dcp_ext_holds);
	}
	if (dcp_ext_hold_int)
		dcp_ext_hold_light(dcp_ext_hold_int);
}

/* After a dcpext's power-off, however it ended, and at its unbind. */
static void dcp_ext_release(struct apple_dcp *ext)
{
	guard(mutex)(&dcp_ext_hold_lock);
	if (!ext->ext_hold)
		return;
	ext->ext_hold = false;
	if (atomic_dec_and_test(&dcp_ext_holds) && dcp_ext_hold_int)
		mod_delayed_work(system_freezable_wq, &dcp_ext_hold_int->dpms_ext_wq,
				 msecs_to_jiffies(DCP_EXT_HOLD_STOP_MS));
}

static void __dcp_dpms_power_off(struct apple_dcp *dcp)
{
	ktime_t start = ktime_get();
	int ret;

	if (!dcp_dpms_power_cycles(dcp) || READ_ONCE(dcp->s2r_fw_down))
		return;

	if (dcp_ext_held(dcp)) {
		if (!dcp->dpms_ext_deferred)
			dev_info(dcp->dev,
				 "DPMS: an external display is on, firmware stop deferred\n");
		dcp->dpms_ext_deferred = true;
		return;
	}

	if (dcp_t6041_dpms_capable(dcp)) {
		if (system_state != SYSTEM_RUNNING || READ_ONCE(dcp->crashed))
			return;
		/*
		 * dpms=true skips flushing bl_update_wq (avoiding a crtc->mutex
		 * deadlock on blocking DPMS commits) and leaves crashed/ext_dead
		 * clear so dcp_crtc_atomic_check() permits DPMS-on while
		 * s2r_fw_down and dpms_powered_off track the stopped firmware.
		 */
		ret = dcp_t6041_internal_stop_locked(dcp, true);
		if (ret) {
			dev_warn(dcp->dev,
				 "DPMS: T6041 display stop failed, backlight only: %d\n",
				 ret);
			return;
		}
		dcp->dpms_powered_off = true;
		dev_dbg(dcp->dev, "DPMS: T6041 display powered off in %lld ms\n",
			ktime_ms_delta(ktime_get(), start));
		return;
	}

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

	/* A pipe powered on outside iomfb_poweron(): the property is sent again. */
	iomfb_opaque_x_restarted(dcp);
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

static bool dcp_dpms_power_on(struct apple_dcp *dcp)
{
	ktime_t start = ktime_get();
	int ret;

	/* A firmware start from the resume finishes first; then only the panel is left. */
	flush_work(&dcp->s2r_prewarm_work);
	cancel_delayed_work_sync(&dcp->s2r_prewarm_off_wq);
	cancel_delayed_work_sync(&dcp->dpms_ext_wq);
	guard(mutex)(&dcp->s2r_prewarm_lock);
	dcp->dpms_ext_deferred = false;
	/* Lit by the resume: only the mode set and the first frame are left, in the commit. */
	if (dcp->s2r_wake_lit) {
		dcp->s2r_wake_lit = false;
		dev_info(dcp->dev, "DPMS on: panel already on, %lld ms after the resume lit it\n",
			 ktime_ms_delta(start, dcp->s2r_wake_lit_at));
		return true;
	}
	if (dcp->s2r_prewarmed) {
		dcp->s2r_prewarmed = false;
		dcp->dpms_powered_off = false;
		dcp->s2r_refused_off = false;
		dcp_s2r_light_running(dcp);
		dev_info(dcp->dev, "DPMS on: panel lit on the firmware the resume started, %lld ms\n",
			 ktime_ms_delta(ktime_get(), start));
		return true;
	}
	if (dcp->s2r_refused_off) {
		dcp->s2r_refused_off = false;
		dcp_s2r_light_running(dcp);
		return true;
	}
	WRITE_ONCE(dcp->v27_dpms_was_soft_off, false);
	if (dcp->v27_dpms_soft_off) {
		dcp_v27_dpms_on_locked(dcp, true);
		return true;
	}
	if (!dcp->dpms_powered_off &&
	    !(dcp_t6041_dpms_capable(dcp) && READ_ONCE(dcp->s2r_fw_down)))
		return false;
	if (!READ_ONCE(dcp->s2r_fw_down)) {
		dcp->dpms_powered_off = false;
		return false;
	}

	if (dcp_t6041_dpms_capable(dcp)) {
		ret = dcp_t6041_internal_start_locked(dcp);
		if (ret) {
			if (!READ_ONCE(dcp_t6041_internal_down))
				dcp->dpms_powered_off = false;
			WRITE_ONCE(dcp->crashed, true);
			dev_err(dcp->dev,
				"DPMS: T6041 display power-on failed, it stays off: %d\n",
				ret);
			return true;
		}
		dcp->dpms_powered_off = false;
		dev_dbg(dcp->dev, "DPMS: T6041 display powered on in %lld ms\n",
			ktime_ms_delta(ktime_get(), start));
		return true;
	}

	dcp_s2r_find_darts(dcp);
	ret = dcp_s2r_display_on(dcp);
	dcp_s2r_put_darts(dcp);
	if (ret) {
		WRITE_ONCE(dcp->crashed, true);
		dev_err(dcp->dev, "DPMS: display power-on failed, it stays off: %d\n", ret);
		return true;
	}
	dcp->dpms_powered_off = false;
	WRITE_ONCE(dcp->s2r_fw_down, false);
	iomfb_pause_presentation(dcp, false);
	dev_dbg(dcp->dev, "DPMS: display powered on in %lld ms\n",
		ktime_ms_delta(ktime_get(), start));
	return true;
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
		dcp_s2r_unwind_failed_start(dcp);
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
		/* Kept running for a held dcpext: the panel goes dark the soft way. */
		if (dcp->dpms_ext_deferred)
			dcp_v27_dpms_off_locked(dcp);
		return;
	}
	if (!dcp->s2r_prewarmed)
		return;
	dcp->s2r_prewarmed = false;
	dev_info(dcp->dev, "wake: DPMS stayed off, display firmware stopped again\n");
	__dcp_dpms_power_off(dcp);
	if (dcp->dpms_ext_deferred)
		dcp_v27_dpms_off_locked(dcp);
}

/*
 * The last hold is back: stop the firmware DPMS off kept running. A sleep in between drops
 * dpms_ext_deferred, so a panel that is still soft-powered off counts too. A lit panel, or
 * one dcp_ext_hold_light() lit that still has its timeout, is not this work's.
 */
static void dcp_dpms_ext_work(struct work_struct *work)
{
	struct apple_dcp *dcp = container_of(to_delayed_work(work), struct apple_dcp,
					     dpms_ext_wq);

	guard(mutex)(&dcp->s2r_prewarm_lock);
	if (dcp->dpms_powered_off || READ_ONCE(dcp->crashed) || !dcp_dpms_power_cycles(dcp) ||
	    dcp_ext_held(dcp))
		return;
	if (!dcp->dpms_ext_deferred && !READ_ONCE(dcp->v27_dpms_soft_off))
		return;
	dcp->dpms_ext_deferred = false;
	/* Out of the soft power-off first, as before a deep sleep: the panel stays dark. */
	if (dcp_v27_dpms_on_locked(dcp, false))
		return;
	dev_info(dcp->dev, "DPMS: external displays off, stopping the display firmware\n");
	__dcp_dpms_power_off(dcp);
	if (!dcp->dpms_powered_off)
		dcp_v27_dpms_off_locked(dcp);
}

static bool dcp_dpms_power_off(struct apple_dcp *dcp)
{
	flush_work(&dcp->s2r_prewarm_work);
	cancel_delayed_work_sync(&dcp->s2r_prewarm_off_wq);
	cancel_delayed_work_sync(&dcp->dpms_ext_wq);
	guard(mutex)(&dcp->s2r_prewarm_lock);
	dcp->dpms_ext_deferred = false;
	dcp->s2r_prewarmed = false;
	dcp->s2r_wake_lit = false;
	__dcp_dpms_power_off(dcp);
	if (!dcp->dpms_powered_off)
		dcp_v27_dpms_off_locked(dcp);
	return dcp->dpms_powered_off || READ_ONCE(dcp->s2r_fw_down);
}

/*
 * Internal 26.6 DCP firmware stops and restarts warm across firmware-driven
 * deep sleep. In a sleep dry run the coprocessor is left running and takes
 * the ordinary suspend path instead.
 */
static bool dcp_sleep_owned(struct apple_dcp *dcp)
{
	return IS_ENABLED(CONFIG_APPLE_SOC_SLEEP) && dcp->fw_compat == DCP_FIRMWARE_V_26_6 &&
	       !dcp->external && apple_sleep_commit_stops_coprocs() && !apple_sleep_dry_run();
}

/* Interrupts off, one CPU, after the sleep's last refusal: the idle pair and receive off. */
static int dcp_commit_stop(void *data)
{
	struct apple_dcp *dcp = data;
	struct apple_rtkit *rtk = dcp->rtk ?: dcp_v26_rtkit(dcp);
	void __iomem *control = dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL;
	unsigned int us;
	int ret = -ENODEV;

	if (!IS_ERR_OR_NULL(rtk)) {
		ret = apple_rtkit_sleep_idle_polled(rtk, control, &us);
		apple_rtkit_mailbox_recv_off(rtk);
	}
	/* Registered first, it clears its run bit itself, twice as the engine does. */
	writel(readl(control) & ~APPLE_DCP_COPROC_CPU_CONTROL_RUN, control);
	writel(readl(control) & ~APPLE_DCP_COPROC_CPU_CONTROL_RUN, control);

	return ret;
}

/*
 * Any other internal DCP whose firmware a firmware-driven deep sleep's commit
 * powers down for good, as the SoC's sleep data says
 * (apple_sleep_display_no_restart(), the firmware-27 T8122 DCP for one): its
 * suspend is the ordinary one, which leaves the firmware running, and the
 * sleep engine idles and stops it after the sleep's last refusal
 * (dcp_commit_stop()), in its first pass of coprocessor stops, before the
 * wake is armed and macOS's off words drop, then powers the display down.
 * A sleep refused before then resumes it as usual; one that got that far
 * has stopped it, and it stays stopped until a reboot. If the stop can't be registered the
 * firmware is left running and the engine refuses the sleep.
 */
static void dcp_commit_stop_arm(struct apple_dcp *dcp)
{
	int ret;

	if (!IS_ENABLED(CONFIG_APPLE_SOC_SLEEP) || dcp->external ||
	    !apple_sleep_display_no_restart(dcp->dev) || !apple_sleep_commit_stops_coprocs() ||
	    apple_sleep_dry_run())
		return;
	ret = apple_sleep_coproc_register_first(dcp->dev, dcp_commit_stop, dcp);
	if (ret) {
		dev_warn(dcp->dev, "no stop registered for the sleep's commit (%d): the sleep is refused\n",
			 ret);
		return;
	}
	apple_sleep_coproc_set_ready(dcp->dev, true);
	dcp->commit_stop_armed = true;
}

/* True when the sleep's commit stopped the firmware (dcp_commit_stop_arm()). */
static bool dcp_commit_stop_disarm(struct apple_dcp *dcp)
{
	bool stopped;

	if (!dcp->commit_stop_armed)
		return false;
	dcp->commit_stop_armed = false;
	stopped = apple_sleep_coproc_stopped(dcp->dev);
	apple_sleep_coproc_unregister(dcp->dev);

	return stopped;
}

bool dcp_s2r_firmware_stopped(struct platform_device *pdev)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);

	/* Whichever of this and the display subsystem suspends first: nothing commits to it. */
	return READ_ONCE(dcp->s2r_fw_down) || READ_ONCE(dcp->sleep_cold_stopped);
}

#include "dcp-v27-sleep.inc"
#include "dcp-t6030-ext272.inc"

/*
 * The display subsystem's resume, before it restores outputs: an ext272 processor kept
 * stopped through a dark wake that ended without resuming it starts now. Only ext272:
 * every other processor's dark-wake end stays where it was, in its PM notifier.
 */
void dcp_dark_finish(struct platform_device *pdev)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);

	if (!dcp)
		return;
	if (dcp->ext272)
		dcp_ext272_dark_finish(dcp);
	else
		dcp_s2r_dark_finish(dcp);
}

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

static bool dcp_s2r_13_5_is_ext(const struct apple_dcp *dcp)
{
	return dcp->hw.external_processor || dcp->hw.s2r_ext ||
	       dcp_s2r_primary_external(dcp);
}

/* hw.sleep_13_5 on a processor with DPTX ports: an external one, no panel behind it. */
static bool dcp_sleep_13_5_ext(struct apple_dcp *dcp)
{
	return dcp->hw.num_dptx_ports && !dcp_has_panel(dcp);
}

/*
 * hw.sleep_13_5 on a processor whose firmware boots from scratch after a power loss and
 * nothing else: a panel's, or an external one's. Refused sleeps power-cycle it.
 */
static bool dcp_sleep_13_5_cold(struct apple_dcp *dcp)
{
	return dcp_has_panel(dcp) || dcp_sleep_13_5_ext(dcp);
}

/*
 * hw.sleep_13_5: A500, as macOS sends it, then the firmware is parked and its CPU stopped.
 * Not in a dry run. Returns whether the firmware was dealt with here.
 */
static bool dcp_sleep_13_5_stop(struct apple_dcp *dcp)
{
	void __iomem *control;
	int ret;

	if (!dcp->hw.sleep_13_5 || !pm_suspend_via_firmware() || apple_sleep_dry_run() ||
	    dcp->external || dcp->fw_compat != DCP_FIRMWARE_V_13_5 ||
	    IS_ERR_OR_NULL(dcp->rtk) || !dcp->coproc_reg)
		return false;
	/* Not started since an earlier sleep stopped it: a sleep that happens starts it. */
	if (READ_ONCE(dcp->s2r_fw_down)) {
		dcp->sleep_fw_runs = false;
		return true;
	}
	if (READ_ONCE(dcp->crashed) || !apple_rtkit_is_running(dcp->rtk))
		return false;

	if (dcp_sleep_13_5_ext(dcp)) {
		/*
		 * An external processor (T6000's dcpext0/1) loses its power in the sleep as
		 * the internal one does, with a display or without. Its firmware comes back
		 * with the link it held, on a PHY and crossbar the sleep reset, so the link
		 * is given back first and the resume connects it again, as for the 13.5
		 * restart (dcp_s2r_13_5_suspend()).
		 */
		if (dcp_s2r_ext_disconnect(dcp))
			dev_warn(dcp->dev, "DPTX link not released before the sleep\n");
		dcp_s2r_ext_quiesce_endpoints(dcp);
		dcp_typec_route_park(dcp);
		dcp->sleep_13_5_ext_released = true;
	} else if (!READ_ONCE(dcp->pipe_off)) {
		/*
		 * A headless or unblanked internal DCP never ran dcp_poweroff(),
		 * leaving DISP0 sub-domains powered and holding the DISPLAY cluster
		 * busy at commit. Power down the IOMFB pipe before A500.
		 */
		iomfb_sleep_v13_3(dcp);
	}
	ret = iomfb_s2r_500_v13_3(dcp);
	if (ret)
		dev_warn(dcp->dev, "A500 before the sleep: %d\n", ret);
	control = dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL;
	ret = apple_rtkit_sleep_stop(dcp->rtk, control);
	if (ret) {
		dev_warn(dcp->dev, "firmware did not stop for the sleep: %d\n", ret);
		apple_rtkit_mailbox_off(dcp->rtk);
		/* Twice, as apple_rtkit_sleep_stop() clears it. */
		writel(readl(control) & ~APPLE_DCP_COPROC_CPU_CONTROL_RUN, control);
		writel(readl(control) & ~APPLE_DCP_COPROC_CPU_CONTROL_RUN, control);
	}
	WRITE_ONCE(dcp->s2r_fw_down, true);
	dcp->sleep_fw_runs = false;
	return true;
}

/*
 * The 13.5 restart covers T602x (CPU, FE and SYS words; DISPEXT2/3 in the south
 * PMGR need their own described chain), T8112 (CPU, FE and SYS words with
 * T8110-family DARTs, gated on apple,display-power via hw.s2r / hw.s2r_ext),
 * and T8103 (CPU and FE words only, with disp_sys == 0, gated on
 * apple,display-power via hw.s2r / hw.s2r_ext).
 */
static const struct dcp_s2r_layout *dcp_s2r_13_5_layout(struct apple_dcp *dcp)
{
	if (dcp->fw_compat != DCP_FIRMWARE_V_13_5)
		return NULL;
	if (dcp->hw.s2r_layout == &dcp_s2r_t6020 ||
	    (dcp->hw.t6020_tunnel_flow && dcp->hw.external_processor))
		return dcp->hw.s2r_layout;
	if ((dcp->hw.s2r_layout == &dcp_s2r_t8112 && dcp->hw.s2r) ||
	    (dcp->hw.s2r_layout == &dcp_s2r_t8112_ext && dcp->hw.s2r_ext))
		return dcp->hw.s2r_layout;
	if (dcp->hw.s2r_13_5_retaining_context && (dcp->hw.s2r || dcp->hw.s2r_ext))
		return dcp->hw.s2r_layout;
	return NULL;
}

/*
 * The DCPs on 13.5 firmware (T602x on the 13.5 stub) have no stop of their own for a
 * deep sleep (dcp_s2r_capable() covers H17P and 27.x), and the sleep's commit takes its
 * coprocessor down: left running, it wakes to a dead firmware and the panel stays off
 * until reboot ("wait for power timed out"). So, as macOS does, put the AP link to sleep
 * (A500), idle the firmware and stop its CPU with its buffers kept, and at resume, before
 * the display subsystem's resume powers the panel on, power-cycle the coprocessor's block
 * and warm-restart the firmware.
 */
static bool dcp_s2r_13_5_wanted(struct apple_dcp *dcp)
{
	KUNIT_STATIC_STUB_REDIRECT(dcp_s2r_13_5_wanted, dcp);
	return IS_ENABLED(CONFIG_APPLE_SOC_SLEEP) && pm_suspend_via_firmware() &&
	       pm_suspend_target_state == PM_SUSPEND_MEM && !dcp->external &&
	       dcp_s2r_13_5_layout(dcp) && !IS_ERR_OR_NULL(dcp->rtk) &&
	       !IS_ERR_OR_NULL(dcp->coproc_reg) && !READ_ONCE(dcp->crashed) &&
	       apple_sleep_commit_stops_coprocs() && !apple_sleep_dry_run();
}

static void dcp_s2r_13_5_a500_done(struct apple_dcp *dcp, void *out, void *cookie)
{
	complete(cookie);
}

/* The AP link's sleep, which the 13.5 firmware takes before it idles. */
static int dcp_s2r_13_5_a500(struct apple_dcp *dcp)
{
	static const struct dcp_method_entry m = {
		.name = "s2r_link_sleep",
		.tag = { 'A', '5', '0', '0' },
	};
	u32 in = 0;

	KUNIT_STATIC_STUB_REDIRECT(dcp_s2r_13_5_a500, dcp);
	/*
	 * Not on the stack: after a timeout the ACK can still come, or already
	 * hold the callback and cookie, and complete it after this returns.
	 */
	reinit_completion(&dcp->s2r_13_5_a500_done);
	dcp_push(dcp, false, &m, sizeof(in), 0, &in, dcp_s2r_13_5_a500_done,
		 &dcp->s2r_13_5_a500_done);
	return wait_for_completion_timeout(&dcp->s2r_13_5_a500_done,
					   msecs_to_jiffies(2000)) ? 0 : -ETIMEDOUT;
}

/*
 * The DCP's DARTs are in DISP_CPU, which the resume power-cycles. Dark while
 * still powered, so nothing reaches their registers until a cycle that worked
 * lights them again (dcp_s2r_13_5_darts_lit()); after one that failed they
 * stay dark.
 */
static void dcp_s2r_13_5_darts_dark(struct apple_dcp *dcp)
{
	struct device *darts[2];
	int i;

	dcp_s2r_find_darts(dcp);
	darts[0] = dcp->s2r_disp_dart;
	darts[1] = dcp->s2r_dcp_dart;
	for (i = 0; i < ARRAY_SIZE(darts); i++)
		if (darts[i] && dcp_s2r_dart_power_dark(darts[i], true))
			dev_warn(dcp->dev, "13.5 S2R: %s DART not dark for the sleep\n",
				 i ? "DCP" : "display");
}

static void dcp_s2r_13_5_darts_lit(struct apple_dcp *dcp)
{
	struct device *darts[2] = { dcp->s2r_dcp_dart, dcp->s2r_disp_dart };
	int i;

	for (i = 0; i < ARRAY_SIZE(darts); i++)
		if (darts[i] && dcp_s2r_dart_power_dark(darts[i], false))
			dev_warn(dcp->dev, "13.5 S2R: %s DART not lit after the restart\n",
				 i ? "display" : "DCP");
}

/*
 * 0: stopped for the sleep. 1: not this path. -ENODEV: required T8103 DCP DART
 * unavailable; the firmware is untouched and the sleep is refused. -EBUSY: the
 * firmware refused to idle; it is running, and the sleep is refused, since the
 * sleep would cut its power anyway.
 */
static int dcp_s2r_13_5_suspend(struct apple_dcp *dcp)
{
	void __iomem *ctl;
	bool ext, t8103;
	int ret, a500;

	if (!dcp_s2r_13_5_wanted(dcp))
		return 1;
	ctl = dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL;
	ext = dcp_s2r_13_5_is_ext(dcp);
	t8103 = dcp->hw.s2r_13_5_retaining_context;

	if (t8103) {
		/*
		 * T8020 DARTs lose TTBR/TCR when DISP_CPU powers off and must
		 * be saved before stop and restored before resume. Verify the
		 * required DCP DART is present before touching links or state.
		 */
		dcp_s2r_find_darts(dcp);
		if (!dcp->s2r_dcp_dart) {
			dev_warn(dcp->dev, "13.5 S2R: DCP DART unavailable, refusing the sleep\n");
			dcp_s2r_put_darts(dcp);
			return -ENODEV;
		}
	}

	/*
	 * The restart resumes the firmware with the state it stopped with, so a
	 * link it still holds is one it thinks is up after the wake, while the
	 * sleep took the PHY and the converter: it never trains it again. Give
	 * the link back first, as the 27.x stop does (dcp_s2r_ext_suspend());
	 * the resume connects it again. A failed release is restarted over.
	 */
	if (ext) {
		if (dcp_s2r_ext_disconnect(dcp))
			dev_warn(dcp->dev, "13.5 S2R: DPTX link not released before the stop\n");
		/* What the release set off is answered before the stop. */
		dcp_s2r_ext_quiesce_endpoints(dcp);
		/* The sleep takes the crossbar output down: parked, as dcp_s2r_ext_suspend(). */
		dcp_typec_route_park(dcp);
	} else if (t8103 && !READ_ONCE(dcp->pipe_off)) {
		/*
		 * A headless or unblanked internal DCP never ran dcp_poweroff(),
		 * leaving DISP0 sub-domains powered. Power down the IOMFB pipe
		 * before A500 so the display block can gate cleanly.
		 */
		dev_dbg(dcp->dev, "13.5 S2R: internal pipe still on before A500\n");
		iomfb_sleep_v13_3(dcp);
	}

	/* A busy channel can't be sent on: the calls before it are answered first. */
	if (iomfb_wait_channels_idle(dcp, 100))
		dev_warn(dcp->dev, "13.5 S2R: firmware calls still in flight before A500\n");
	a500 = dcp_s2r_13_5_a500(dcp);
	/* The firmware's callbacks after A500 are answered before the idle. */
	usleep_range(5000, 6000);
	if (iomfb_wait_channels_idle(dcp, 100))
		dev_warn(dcp->dev, "13.5 S2R: firmware calls still in flight before idle\n");
	apple_rtkit_set_oslog_echo(dcp->rtk, true);
	ret = apple_rtkit_idle(dcp->rtk);
	if (ret) {
		/* Still running: AP power back on, then left as for s2idle. */
		dev_warn(dcp->dev, "13.5 S2R: firmware idle failed (%d), refusing the sleep\n", ret);
		dcp_s2r_idle_undo(dcp);
		if (ext) {
			dcp_typec_route_unpark(dcp);
			if (!dcp_is_typec_output(dcp) && dcp->hdmi_hpd &&
			    !READ_ONCE(dcp->active_typec_route))
				dcp_fixed_hdmi_reconnect(dcp, false);
		}
		if (t8103)
			dcp_s2r_put_darts(dcp);
		return -EBUSY;
	}
	/* No RX from here: the mailbox is detached and its work flushed. */
	apple_rtkit_mailbox_off(dcp->rtk);
	/*
	 * A call still unanswered (A500 timed out, or a settle above gave up) never
	 * will be: the restart starts every channel empty.
	 */
	if (a500)
		dev_warn(dcp->dev, "13.5 S2R: no reply to A500 (%d)\n", a500);
	dcp->ch_cmd.depth = 0;
	dcp->ch_oobcmd.depth = 0;
	dcp->ch_cb.depth = 0;
	dcp->ch_oobcb.depth = 0;
	dcp->ch_async.depth = 0;
	dcp->ch_oobasync.depth = 0;
	writel(readl(ctl) & ~APPLE_DCP_COPROC_CPU_CONTROL_RUN, ctl);
	if (t8103) {
		/*
		 * T8020 DARTs lose TTBR/TCR when DISP_CPU powers off: stop and
		 * flush their streams now so dcp_s2r_wake_darts() restores them.
		 */
		ret = dcp_s2r_stop_streams(dcp);
		if (ret)
			dev_warn(dcp->dev, "13.5 S2R: stopping T8103 DART streams failed (%d)\n",
				 ret);
	} else {
		dcp_s2r_13_5_darts_dark(dcp);
	}
	dcp->s2r_13_5_stopped = true;
	/* As dcp_s2r_suspend(): genpd leaves its domains to the resume's power cycle. */
	device_set_wakeup_path(dcp->dev);
	dev_info(dcp->dev, "13.5 S2R: firmware idled and stopped for the sleep\n");
	return 0;
}

static int dcp_s2r_13_5_ps_set(void __iomem *p, u32 val, u32 actual)
{
	u32 v;

	writel(val, p);
	return readl_poll_timeout(p, v, ((v >> 4) & 0xf) == actual, 10, 10000);
}

/*
 * DISP_CPU, DISP_FE and DISP_SYS off and on again, as macOS does around the 13.5 restart.
 * The DCP's DARTs are in DISP_CPU; their setup was back after every wake measured on the
 * J414s (framebuffers and the panel up), so nothing here saves or restores them.
 */
static int dcp_s2r_13_5_cycle(struct apple_dcp *dcp)
{
	const struct dcp_s2r_layout *l = dcp_s2r_13_5_layout(dcp);
	void __iomem *ps, *pwrgate, *pmc, *pc, *pf, *psys;
	int ret;

	if (!l)
		return -ENODEV;
	ret = dcp_s2r_map_power(dcp, &ps, &pwrgate, &pmc);
	if (ret)
		goto out;
	pc = ps + l->disp_cpu;
	pf = ps + l->disp_fe;
	psys = ps + l->disp_sys;

	writel(0xf0400ff, pc);
	ret = dcp_s2r_13_5_ps_set(pc, 0xf0403f0, 0) ?:
	      dcp_s2r_13_5_ps_set(pf, 0x3f0, 0) ?:
	      dcp_s2r_13_5_ps_set(psys, 0x3f0, 0);
	if (ret) {
		dev_err(dcp->dev, "13.5 S2R: display domains did not power off: cpu %#x fe %#x sys %#x\n",
			readl(pc), readl(pf), readl(psys));
		goto out;
	}
	msleep(12);
	ret = dcp_s2r_13_5_ps_set(psys, 0xf, 0xf);
	if (!ret) {
		writel(0x1000000f, psys);
		ret = dcp_s2r_13_5_ps_set(pf, 0xf, 0xf);
	}
	if (!ret) {
		writel(0x1000000f, pf);
		writel(0xf040000, pc);
		ret = dcp_s2r_13_5_ps_set(pc, 0xf04000f, 0xf);
	}
	if (!ret)
		writel(0x1f04000f, pc);
	dev_info(dcp->dev, "13.5 S2R: power cycle: cpu %#x fe %#x sys %#x (%d)\n",
		 readl(pc), readl(pf), readl(psys), ret);
out:
	dcp_s2r_unmap_power(dcp, ps, pwrgate, pmc);
	return ret;
}

/*
 * M1 (H13G/H13P) 13.5 firmware restarts from reset with its buffers and
 * started endpoints kept: restore mailbox enables (lost when DISP_CPU
 * powered off), set RUN, send SET_IOP_PWR_STATE(INIT) for the full HELLO and
 * EPMAP handshake, restart every started app endpoint, then set AP ON.
 */
static int dcp_s2r_13_5_t8103_rtkit_wake(struct apple_dcp *dcp)
{
	void __iomem *ctl = dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL;
	const char *step;
	int ret;

	KUNIT_STATIC_STUB_REDIRECT(dcp_s2r_13_5_t8103_rtkit_wake, dcp);
	apple_rtkit_set_oslog_echo(dcp->rtk, true);

	step = "reinit_retaining_context";
	ret = apple_rtkit_reinit_retaining_context(dcp->rtk);
	if (ret)
		goto fail;

	step = "mbox_restore";
	ret = apple_rtkit_mbox_restore(dcp->rtk);
	if (ret)
		goto fail;

	writel(readl(ctl) | APPLE_DCP_COPROC_CPU_CONTROL_RUN, ctl);

	step = "wake_defer_ap";
	ret = apple_rtkit_wake_defer_ap(dcp->rtk);
	if (ret)
		goto fail;

	step = "restart_started_eps";
	ret = apple_rtkit_restart_started_eps(dcp->rtk);
	if (ret)
		goto fail;

	step = "ap_power_on";
	ret = apple_rtkit_ap_power_timeout(dcp->rtk, true, 2000);
	if (ret)
		goto fail;

	dev_dbg(dcp->dev, "13.5 S2R: T8103 RTKit wake handshake complete\n");
	return 0;

fail:
	dev_err(dcp->dev, "13.5 S2R: T8103 RTKit wake failed at %s (%d)\n", step, ret);
	return ret;
}

/*
 * T8103 has no DISP_SYS word (l->disp_sys == 0) and uses T8020 DARTs whose
 * TTBR/TCR are lost on power-off. Reuse dcp_s2r_domains_off() (when a refused
 * sleep kept domain power), dcp_s2r_domains_on() and dcp_s2r_wake_darts(),
 * then run the M1 13.5 retaining-context RTKit wake.
 */
static bool dcp_s2r_13_5_t8103_resume(struct apple_dcp *dcp, bool real)
{
	void __iomem *ctl = dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL;
	int ret = 0;

	if (!dcp->s2r_dcp_dart) {
		dev_err(dcp->dev, "13.5 S2R: T8103 DCP DART missing on resume; the panel stays off until reboot\n");
		dcp_s2r_put_darts(dcp);
		WRITE_ONCE(dcp->crashed, true);
		WRITE_ONCE(dcp->sleep_cold_stopped, true);
		return false;
	}

	if (!real) {
		ret = dcp_s2r_domains_off(dcp);
		if (!ret)
			usleep_range(12000, 15000);
	} else {
		dcp->s2r_domains_up = false;
	}
	if (!ret)
		ret = dcp_s2r_domains_on(dcp);
	dev_info(dcp->dev, "13.5 S2R: T8103 domains %s (%d)\n",
		 real ? "powered on" : "power-cycled", ret);
	if (ret) {
		dev_err(dcp->dev, "13.5 S2R: T8103 domain restart failed (%d); the panel stays off until reboot\n",
			ret);
		dcp_s2r_put_darts(dcp);
		WRITE_ONCE(dcp->crashed, true);
		WRITE_ONCE(dcp->sleep_cold_stopped, true);
		return false;
	}

	ret = dcp_s2r_wake_darts(dcp);
	dcp_s2r_put_darts(dcp);
	if (ret) {
		dev_err(dcp->dev, "13.5 S2R: T8103 DART restore failed (%d); the panel stays off until reboot\n",
			ret);
		WRITE_ONCE(dcp->crashed, true);
		WRITE_ONCE(dcp->sleep_cold_stopped, true);
		return false;
	}

	WRITE_ONCE(dcp->crashed, false);
	ret = dcp_s2r_13_5_t8103_rtkit_wake(dcp);
	if (ret) {
		dev_err(dcp->dev, "13.5 S2R: T8103 restart failed (%d); the panel stays off until reboot\n",
			ret);
		dcp_s2r_mailbox_off(dcp);
		writel(readl(ctl) & ~APPLE_DCP_COPROC_CPU_CONTROL_RUN, ctl);
		WRITE_ONCE(dcp->crashed, true);
		WRITE_ONCE(dcp->sleep_cold_stopped, true);
		return false;
	}
	dev_info(dcp->dev, "13.5 S2R: T8103 firmware restarted%s\n",
		 real ? "" : " after a refused sleep");
	return true;
}

/* True when the firmware is back; false leaves it crashed, the panel off until reboot. */
static bool dcp_s2r_13_5_resume(struct apple_dcp *dcp)
{
	void __iomem *ctl = dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL;
	int ret;

	dcp->s2r_13_5_stopped = false;
	if (dcp->hw.s2r_13_5_retaining_context)
		return dcp_s2r_13_5_t8103_resume(dcp, pm_resume_via_firmware());
	/*
	 * An idled firmware doesn't wake where it is, even when a refused sleep kept its
	 * power: both ways it is power-cycled and warm-restarted.
	 */
	ret = dcp_s2r_13_5_cycle(dcp);
	if (ret) {
		/*
		 * DISP_CPU may be off: no coprocessor access, and its DARTs stay
		 * dark. The suspend already cleared RUN and took the mailbox off.
		 */
		dev_err(dcp->dev, "13.5 S2R: restart failed (%d); the panel stays off until reboot\n",
			ret);
		dcp_s2r_put_darts(dcp);
		WRITE_ONCE(dcp->crashed, true);
		WRITE_ONCE(dcp->sleep_cold_stopped, true);
		return false;
	}
	/* Powered again: the invalidations held while they were dark run before the firmware does. */
	dcp_s2r_13_5_darts_lit(dcp);
	dcp_s2r_put_darts(dcp);
	WRITE_ONCE(dcp->crashed, false);
	apple_rtkit_set_oslog_echo(dcp->rtk, true);
	ret = apple_rtkit_warm_restart(dcp->rtk);
	if (!ret) {
		writel(APPLE_DCP_COPROC_CPU_CONTROL_RUN, ctl);
		ret = apple_rtkit_boot(dcp->rtk);
	}
	if (ret) {
		dev_err(dcp->dev, "13.5 S2R: restart failed (%d); the panel stays off until reboot\n",
			ret);
		/* Its domains are on: nothing half-started is left running or answered. */
		apple_rtkit_mailbox_off(dcp->rtk);
		writel(readl(ctl) & ~APPLE_DCP_COPROC_CPU_CONTROL_RUN, ctl);
		WRITE_ONCE(dcp->crashed, true);
		WRITE_ONCE(dcp->sleep_cold_stopped, true);
		return false;
	}
	dev_info(dcp->dev, "13.5 S2R: firmware warm-restarted%s\n",
		 pm_resume_via_firmware() ? "" : " after a refused sleep");
	return true;
}

/*
 * The steps the platform suspend takes before dcp_s2r_13_5_suspend(), given
 * back when that refuses the sleep, the same way the resume's restore does.
 */
static void dcp_s2r_13_5_unwind(struct apple_dcp *dcp)
{
	dcp_enable_typec_work(dcp);
	if (dcp->hdmi_hpd_irq) {
		dcp_hdmi_unplugged_in_sleep(dcp);
		dcp_fabric_run_resume(&dcp_resume_ops, dcp);
	}
	if (dcp->external_native)
		enable_work(&dcp->external_audio_work);
	if (dcp->avep)
		av_service_connect(dcp);
}

/* The converter draws power through a suspend-to-RAM; macOS has it off. */
static void dcp_sleep_dp2hdmi_off(struct apple_dcp *dcp)
{
	if (!dcp->hw.sleep_dp2hdmi_off || !dcp->dp2hdmi_pwren ||
	    !pm_suspend_via_firmware() || apple_sleep_dry_run())
		return;
	gpiod_set_value_cansleep(dcp->dp2hdmi_pwren, 0);
	dcp->dp2hdmi_sleep_off = true;
}

static int dcp_platform_suspend(struct device *dev)
{
	struct apple_dcp *dcp = dev_get_drvdata(dev);
	bool ext_stop;
	int stop;

	dcp->sleep_fw_runs = false;
	/*
	 * The display subsystem's suspend already stopped this DCP and lowered its power words:
	 * its registers sit behind a powered-off block, and a read there stalls the CPU.
	 */
	if (READ_ONCE(dcp_t6041_down) ||
	    (dcp->sleep_host_stop && READ_ONCE(dcp_t6041_internal_down))) {
		dev_info(dev, "T6041 S2R: down by the host stop, own suspend skipped\n");
		return 0;
	}
	/* Its power sequences may crash the DCP and blank the panel. */
	if (dcp_takeover_was_aborted(dcp))
		return -EBUSY;
	/* Stop T8152 iBoot DCPs on deep sleep so firmware drops its PSD votes. */
	if (dcp_is_iboot(dcp))
		return dcp_iboot_suspend(dcp);
	/* TEST: the 27.2 idle-only session's stop (dcp-t6030-ext272.inc). */
	if (dcp->ext272)
		return dcp_ext272_suspend(dcp);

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

	iomfb_v27_idle_cache_cancel(dcp);

	if (pm_suspend_via_firmware() && dcp_v27_sleep_selected(dcp))
		return dcp_v27_sleep_suspend(dcp);
	if (pm_suspend_via_firmware() && dcp_v27_early_selected(dcp))
		return dcp_v27_early_suspend(dcp);

	if (READ_ONCE(dcp->sleep_cold_stopped))
		return 0;
	if (pm_suspend_via_firmware() && dcp_sleep_owned(dcp))
		return dcp_v26_sleep_suspend(dcp);
	if (pm_suspend_via_firmware() && dcp_is_ext26(dcp) &&
	    IS_ENABLED(CONFIG_APPLE_SOC_SLEEP) &&
	    apple_sleep_commit_stops_coprocs() && !apple_sleep_dry_run()) {
		u32 ctrl;

		WRITE_ONCE(dcp->quiescing, true);
		WRITE_ONCE(dcp->ext26_blocked, true);
		dcp_drain_for_sleep(dcp);
		cancel_delayed_work_sync(&dcp->swap_watchdog_wq);
		iomfb_pause_presentation(dcp, true);
		iomfb_queue_settle(dcp, msecs_to_jiffies(500));
		if (!IS_ERR_OR_NULL(dcp->rtk))
			apple_rtkit_mailbox_off(dcp->rtk);
		WRITE_ONCE(dcp->crashed, true);
		WRITE_ONCE(dcp->s2r_fw_down, true);
		WRITE_ONCE(dcp->sleep_cold_stopped, true);
		dcp_s2r_cpu_stop(dcp);
		readl_poll_timeout(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL, ctrl,
				   !(ctrl & APPLE_DCP_COPROC_CPU_CONTROL_RUN), 100, 10000);
		dcp_s2r_find_darts(dcp);
		if (dcp->s2r_disp_dart) {
			u32 mask = apple_dart_enabled_streams(dcp->s2r_disp_dart);

			if (mask)
				apple_dart_display_streams(dcp->s2r_disp_dart, mask, false, true);
			apple_dart_power_dark(dcp->s2r_disp_dart, true);
		}
		if (dcp->s2r_dcp_dart) {
			u32 mask = apple_dart_enabled_streams(dcp->s2r_dcp_dart);

			if (mask)
				apple_dart_display_streams(dcp->s2r_dcp_dart, mask, false, true);
			apple_dart_power_dark(dcp->s2r_dcp_dart, true);
		}
		dcp_s2r_put_darts(dcp);
		dev_info(dev, "external display coprocessor stopped for sleep (ctrl=%#x)\n", ctrl);
		return 0;
	}

	/*
	 * The same stop as DPMS off; without this system-suspend path an active
	 * panel leaves the DCP running. Probe already gates static layouts on
	 * firmware generation and the board's apple,sleep-tested state.
	 */
	if (pm_suspend_via_firmware() && dcp_s2r_capable(dcp)) {
		int ret;

		ret = dcp_fabric_pmp_assert(dcp, "system suspend");
		if (ret)
			return ret;
		ret = dcp_s2r_suspend(dcp);

		/* Lit by the last resume with its CRTC off: the next resume finds it off by DPMS. */
		if (!ret && dcp->s2r_wake_lit) {
			dcp->s2r_wake_lit = false;
			dcp->dpms_powered_off = true;
		} else if (ret) {
			dcp_fabric_pmp_idle(dcp);
		}
		return ret;
	}
	if (pm_suspend_via_firmware() && dcp_s2r_ext_capable(dcp)) {
		int ret = dcp_fabric_pmp_assert(dcp, "system suspend");

		if (ret)
			return ret;
		ret = dcp_s2r_ext_suspend(dcp);
		if (ret)
			dcp_fabric_pmp_idle(dcp);
		return ret;
	}
	if (dcp->ext_idle_initialized) {
		int idle_ret = dcp_ext_idle_suspend(dcp);

		if (idle_ret)
			return idle_ret;
	}
	/*
	 * A firmware-27 external display processor that none of the stops above took: a deep
	 * sleep stops its firmware cold and nothing starts it again, so its resume would wait
	 * on a dead firmware. Refuse the deep sleep instead; suspend-to-idle keeps it running.
	 */
	if (pm_suspend_via_firmware() && dcp->hw.external_processor &&
	    dcp->fw_compat == DCP_FIRMWARE_V_27_0) {
		dev_warn(dev, "no firmware stop for a deep sleep: refusing it\n");
		return -EBUSY;
	}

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
	if (dcp_is_ext26(dcp) && pm_suspend_target_state != PM_SUSPEND_TO_IDLE &&
	    !(IS_ENABLED(CONFIG_APPLE_SOC_SLEEP) && pm_suspend_via_firmware() &&
	      apple_sleep_dry_run())) {
		dev_warn(dev, "native26 refuses non-s2idle target %d\n", pm_suspend_target_state);
		return -EBUSY;
	}
	/* PM_SUSPEND_PREPARE flushed it; a restart still running is refused. */
	if (dcp_hib_busy(dcp)) {
		dev_warn(dev, "suspend refused: firmware restart after resume from disk still running\n");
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
			iomfb_v14_7_backlight_resume(dcp);
			return -EBUSY;
		}
		WRITE_ONCE(dcp->external_suspended, true);
		mutex_unlock(&dcp->hpd_mutex);
	}

	{
		int ret = dcp_fabric_pmp_assert(dcp, "system suspend");

		if (ret) {
			if (dcp->external)
				WRITE_ONCE(dcp->external_suspended, false);
			iomfb_v14_7_backlight_resume(dcp);
			return ret;
		}
	}

	if (dcp_is_retained_external(dcp)) {
		int ret;

		if (!dcp_is_ext26(dcp))
			dcp_disable_typec_work(dcp, false);
		ret = dcp_external_disconnect(dcp, false);
		if (ret) {
			if (!dcp_is_ext26(dcp))
				dcp_enable_typec_work(dcp);
			goto err_retained_suspend;
		}
		if (dcp_is_ext26(dcp) &&
		    !(readl(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL) &
		      APPLE_DCP_COPROC_CPU_CONTROL_RUN)) {
			ret = -EHOSTDOWN;
			goto err_retained_suspend;
		}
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

err_retained_suspend:
		dcp_fabric_pmp_idle(dcp);
		if (dcp->external)
			WRITE_ONCE(dcp->external_suspended, false);
		iomfb_v14_7_backlight_resume(dcp);
		return ret;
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
		dcp_hdmi_suspend(dcp);
	}
	/* Its block may power down: the firmware is stopped and warm-restarted at resume. */
	stop = dcp_s2r_13_5_suspend(dcp);
	if (stop <= 0) {
		/* Refused: the firmware runs on, with what the steps above took down given back. */
		if (stop)
			dcp_s2r_13_5_unwind(dcp);
		return stop;
	}
	/*
	 * Set the device as a wakeup device, which forces its power
	 * domains to stay on. We need this as we do not support full
	 * shutdown properly yet.
	 */
	dcp->sleep_fw_runs = true;
	device_set_wakeup_path(dev);
	/*
	 * An external processor stopped for the sleep gives its link back first (see
	 * dcp_sleep_13_5_stop()), and a link given back drives no PHY: its power is left
	 * to genpd, off before the commit and on again at the wake. Held on, it would
	 * keep a state the commit takes from under it. Everything else holds it as before.
	 */
	ext_stop = dcp->hw.sleep_13_5 && dcp_sleep_13_5_ext(dcp);
	if (!ext_stop)
		dcp_sleep_hold_phys(dcp);
	if (dcp_sleep_13_5_stop(dcp)) {
		if (ext_stop && !dcp->sleep_13_5_ext_released)
			dcp_sleep_hold_phys(dcp);
		/* After DPTX link release so converter power stays up during withdrawal. */
		dcp_sleep_dp2hdmi_off(dcp);
		return 0;
	}
	dcp_sleep_dp2hdmi_off(dcp);
	if (ext_stop)
		dcp_sleep_hold_phys(dcp);
	/* Last: the steps above still talk to the coprocessor. */
	dcp_hold_for_sleep(dcp);
	dcp_commit_stop_arm(dcp);

	return 0;
}

void dcp_hdmi_disconnect(struct apple_dcp *dcp)
{
	disconnected_hpd_event(dcp->connector);
	dcp_dptx_disconnect(dcp, 0);
}

/*
 * hw.sleep_13_5: a real sleep took the firmware's power, and it starts as from a wake. A
 * refused sleep left it parked with its power kept, after A500: it neither starts from that
 * nor completes a page flip again. A panel's firmware, or an external processor's, is then
 * given the power loss of a real sleep first, its CPU domain off and on again through the
 * sleep driver. Its DARTs keep their registers across that, and nothing maps through them
 * meanwhile: the display subsystem resumes after this device. Both boot from scratch after
 * the power loss, so both start with an IOP init.
 *
 * A firmware that does not start is left stopped, as dcp_sleep_13_5_stop() left it, and
 * marked crashed, so that nothing calls it: its display stays dark, and the next sleep that
 * happens starts it again from here. Returns whether the firmware runs.
 */
static bool dcp_sleep_13_5_start(struct apple_dcp *dcp)
{
	void __iomem *control = dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL;
	bool real = pm_resume_via_firmware();
	bool cold = dcp_sleep_13_5_cold(dcp);
	int ret;

	if (!dcp->hw.sleep_13_5 || dcp->external || dcp->fw_compat != DCP_FIRMWARE_V_13_5 ||
	    !READ_ONCE(dcp->s2r_fw_down))
		return true;

	if (cold && !real) {
		ret = apple_sleep_display_power_cycle(dcp->dev);
		/* Not started, so still stopped: after -EIO its registers may have no power. */
		if (ret) {
			dev_err(dcp->dev, "no power cycle after the refused sleep: %d; the display stays dark until %s\n",
				ret, ret == -EIO ? "a reboot" : "a sleep that happens");
			WRITE_ONCE(dcp->crashed, true);
			return false;
		}
	}

	/* No call of the last session is answered by this one. */
	iomfb_channels_reset(dcp);
	if (cold)
		ret = apple_rtkit_sleep_return_with_init(dcp->rtk, control);
	else
		ret = apple_rtkit_sleep_return(dcp->rtk, control);
	if (ret) {
		dev_err(dcp->dev, "firmware did not start after the %s: %d; the display stays dark until a sleep that happens\n",
			real ? "sleep" : "refused sleep", ret);
		WRITE_ONCE(dcp->crashed, true);
		apple_rtkit_mailbox_off(dcp->rtk);
		/* Twice, as apple_rtkit_sleep_stop() clears it. */
		writel(readl(control) & ~APPLE_DCP_COPROC_CPU_CONTROL_RUN, control);
		writel(readl(control) & ~APPLE_DCP_COPROC_CPU_CONTROL_RUN, control);
		return false;
	}
	WRITE_ONCE(dcp->crashed, false);
	WRITE_ONCE(dcp->s2r_fw_down, false);
	if (!real)
		dev_info(dcp->dev, "sleep refused: firmware restarted after a power cycle\n");

	return true;
}

/*
 * A DCP whose suspend left its firmware running (sleep_fw_runs: its power
 * domains held as a wakeup path) can still lose it in a deep sleep: on T6000
 * the sleep's commit resets the external display coprocessors, whose CPU
 * comes back with its run bit clear. Nothing restarts it, and every call
 * waits out its timeout (one second per endpoint at shutdown, so a restart
 * after a deep sleep was about 15 s late, linux#5639). Mark such a firmware
 * crashed, so that nothing calls it.
 */
static void dcp_resume_check_fw_lost(struct apple_dcp *dcp)
{
	struct device_node *cpu_pd;
	bool readable;

	/*
	 * A commit stop (dcp_commit_stop_arm()) is the sleep engine's own stop of the firmware,
	 * which may then leave the display domains off: dcp_commit_stop_disarm() handles it.
	 */
	if (!IS_ENABLED(CONFIG_APPLE_SOC_SLEEP) || !pm_resume_via_firmware() ||
	    dcp->commit_stop_armed || IS_ERR_OR_NULL(dcp->rtk) ||
	    IS_ERR_OR_NULL(dcp->coproc_reg) || READ_ONCE(dcp->crashed) ||
	    READ_ONCE(dcp->s2r_fw_down))
		return;
	/*
	 * Read the run bit only with the CPU block's power word at full power, as the sleep
	 * engine does (sleep_asc_running()): below it a read can stall the bus. The CPU block is
	 * the processor's reset domain; without one, its first power domain.
	 */
	cpu_pd = of_parse_phandle(dcp->dev->of_node, "resets", 0);
	if (!cpu_pd)
		cpu_pd = of_parse_phandle(dcp->dev->of_node, "power-domains", 0);
	readable = apple_sleep_domain_full(cpu_pd);
	of_node_put(cpu_pd);
	if (!readable ||
	    (readl(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL) &
	     APPLE_DCP_COPROC_CPU_CONTROL_RUN))
		return;
	dev_warn(dcp->dev, "the deep sleep stopped the coprocessor: firmware down until reboot\n");
	WRITE_ONCE(dcp->crashed, true);
	apple_rtkit_mailbox_off(dcp->rtk);
}

/*
 * A restarted external firmware has no DPTX link, and the sleep took the output's PHY and
 * crossbar setup: set a fixed HDMI output up and connect it again before the display
 * subsystem powers it on, as after the 27.x restart (dcp_s2r_restart_done()). Without it
 * the firmware gets no link configuration, the plug's prepareLink() fails and the monitor
 * reports unplugged. dcp_hdmi_suspend() kept the link of a display still attached, for a
 * firmware that runs through the sleep; this one was restarted, so the link it held is
 * gone and dcp_dptx_connect() must not skip the port as connected.
 */
static void dcp_restarted_hdmi_reconnect(struct apple_dcp *dcp)
{
	if (dcp_is_typec_output(dcp) || !dcp->hdmi_hpd || READ_ONCE(dcp->active_typec_route))
		return;
	if (dcp->external_native || dcp->fixed_phy) {
		dcp_fabric_hdmi_reinit(dcp, "after the 13.5 restart");
	} else {
		if (dcp->hdmi_pwren)
			gpiod_set_value_cansleep(dcp->hdmi_pwren, 1);
		if (dcp->dp2hdmi_pwren)
			gpiod_set_value_cansleep(dcp->dp2hdmi_pwren, 1);
	}
	scoped_guard(mutex, &dcp->hpd_mutex) {
		dcp->dptxport[0].connected = false;
		dcp->dptxport[1].connected = false;
	}
	dcp_fixed_hdmi_reconnect(dcp, false);
}

static int dcp_platform_resume(struct device *dev)
{
	struct apple_dcp *dcp = dev_get_drvdata(dev);
	bool fw_runs = true;

	if (dcp->sleep_fw_runs)
		dcp_resume_check_fw_lost(dcp);
	dcp->sleep_fw_runs = false;
	/* Here, not at complete: DCP offers its session when the display comes back. */
	dcp_hdcp_pm_sleep(dcp, false);
	/* Still down: the display subsystem's resume, after this one, starts this DCP. */
	if (READ_ONCE(dcp_t6041_down) ||
	    (dcp->sleep_host_stop && READ_ONCE(dcp_t6041_internal_down))) {
		dev_info(dev, "T6041 S2R: still down by the host stop, own resume skipped\n");
		return 0;
	}
	if (dcp_takeover_was_aborted(dcp))
		return 0;
	if (dcp_is_iboot(dcp))
		return dcp_iboot_resume(dcp);
	if (dcp->ext272)
		return dcp_ext272_resume(dcp);

	if (dcp_v27_sleep_selected(dcp) && dcp_v27_sleep_active(dcp))
		return dcp_v27_sleep_resume(dcp);
	if (dcp_v27_early_held(dcp))
		return dcp_v27_early_resume(dcp);

	if (dcp->s2r_13_5_stopped) {
		bool restarted = dcp_s2r_13_5_resume(dcp);
		bool ext = dcp_s2r_13_5_is_ext(dcp);

		/* Its crossbar output back, whether or not the firmware is (dcp_s2r_restart_done()). */
		if (ext)
			dcp_typec_route_unpark(dcp);
		if (!restarted)
			return 0;
		if (ext)
			dcp_restarted_hdmi_reconnect(dcp);
		/*
		 * The suspend took the same steps before its stop as for a sleep the
		 * firmware runs through (Type-C work, the HDMI HPD IRQ, AV): undo them
		 * the same way, or dcpext0/1 keep their HPD IRQ disabled.
		 */
		goto restore;
	}

	if (dcp_commit_stop_disarm(dcp)) {
		dev_warn(dev, "display coprocessor stopped by the sleep's commit; panel stays off until reboot\n");
		WRITE_ONCE(dcp->quiescing, true);
		WRITE_ONCE(dcp->sleep_cold_stopped, true);
	}

	if (dcp_v26_sleep_stopped(dcp))
		return dcp_v26_sleep_resume(dcp);

	/* Stopped cold, with no restart path until reboot. */
	if (READ_ONCE(dcp->sleep_cold_stopped))
		return 0;

	if (dcp->s2r_stopped) {
		dcp_fabric_pmp_resume(dcp);
		return dcp_s2r_resume(dcp);
	}

	/* The converter first, so that it is up by the time HPD is sampled below. */
	if (dcp->dp2hdmi_sleep_off) {
		dcp->dp2hdmi_sleep_off = false;
		gpiod_set_value_cansleep(dcp->dp2hdmi_pwren, 1);
	}

	fw_runs = dcp_sleep_13_5_start(dcp);
	if (dcp->sleep_13_5_ext_released) {
		/* Its crossbar output back, whether or not the firmware is. */
		dcp_typec_route_unpark(dcp);
		/* A Type-C display connects again through the Type-C work enabled below. */
		if (fw_runs) {
			dcp->sleep_13_5_ext_released = false;
			dcp_restarted_hdmi_reconnect(dcp);
		}
	}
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
restore:
	dcp_release_after_sleep(dcp);
	dcp_fabric_pmp_resume(dcp);
	iomfb_v14_7_backlight_resume(dcp);
	/* Its crossbar output, parked by the suspend, before the link connects again. */
	if (dcp_is_external_h17p(dcp))
		dcp_typec_route_unpark(dcp);
	dcp_enable_typec_work(dcp);
	/* The HDMI output's PHY and crossbar may have lost their setup in sleep. */
	if (dcp->external_native)
		dcp_fabric_hdmi_reinit(dcp, "after system sleep");
	/* Before the HPD IRQ comes back: an edge from now on is replayed. */
	if (dcp->hdmi_hpd_irq && fw_runs)
		dcp_hdmi_unplugged_in_sleep(dcp);
	/* Observe future edges before sampling any edges lost in sleep. */
	if (dcp->hdmi_hpd_irq)
		dcp_fabric_run_resume(&dcp_resume_ops, dcp);
	if (dcp->external_native)
		enable_work(&dcp->external_audio_work);

	if (dcp->avep && fw_runs)
		av_service_connect(dcp);

	if (dcp_ext_idle_capable(dcp))
		dcp_ext_idle_kick(dcp);

	return 0;
}

/*
 * The longest an external display's link work waits for the firmware to report the display
 * plugged after the restart. On the J616s that came 1.0 s after the link request for a Type-C
 * display and 6.1 s after it for a TV behind the HDMI port's converter (6.9 s at boot).
 */
#define DCP_S2R_PLUG_MS		10000

#ifdef CONFIG_HIBERNATION
/*
 * Hibernation.
 *
 * The image is written with the display left as it is: the firmware's own
 * power sequence is not run (it may crash the DCP), so the panel keeps
 * showing the last frame until the machine powers off.
 *
 * A resume from disk is a cold boot: the boot loader restarts the DCP
 * firmware and lights the panel with its boot framebuffer, and the boot
 * kernel (which does not load this driver) jumps into the image.  For the
 * desktop 26.x panel (T6041, not adopted: probe itself runs the coprocessor
 * and does the RTKit handshake) the restored driver rebuilds the firmware
 * session in place, the way probe built it:
 *
 *  freeze:   hold RTKit receive, so the image holds it held: what the new
 *            firmware sends before .restore (the AIC masks come back at
 *            syscore resume and the mailbox IRQ is IRQF_NO_SUSPEND) stays in
 *            the mailbox FIFO instead of reaching the old RTKit session.
 *  restore:  drop the old session on the host side (dcp_hib_quiesce()):
 *            mode invalid, endpoints quiesced, IOMFB channels, firmware
 *            mappings, retained framebuffers and pending flips released.
 *            From here the DRM entry points leave the firmware alone and a
 *            flip completes without a swap (dcp_hib_gated()).
 *  PM_POST_HIBERNATION (after the PMP is rebuilt), in a work item:
 *            CPU_CONTROL.RUN, apple_rtkit_reinit(), receive released, then
 *            dcp_start_desktop() as at probe (RTKit wake/HELLO/EPMAP, system
 *            and IOMFB endpoints, panel endpoints, set_shmem with the same
 *            arena), the IOMFB start sequence, pipe power on and a modeset
 *            commit of the current DRM state, which also swaps the frame.
 *
 * Every devm allocation, the DMA arena, the iommu mappings, clocks and
 * registers are reused; no probe primitive runs again.  The old endpoint
 * objects are quiesced and stay allocated until unbind (a bounded leak per
 * resume) because their services may still be referenced.  Any failing step
 * falls back to the previous behaviour: IOMFB traffic stopped, display left
 * to the boot loader, until the reboot.
 *
 * The T6041 external processors (dcpext: HDMI on dcpext0, the Type-C
 * routes on all of them, the dual-pipe peer of a display wider than one
 * pipe) are restarted the same way, and then their display link is set up
 * again through the paths a display plugged at runtime takes:
 *
 *  prepare (dcp_hib_prepare(), only for hibernation: dcp_hib_in_progress
 *            is set by a PM_HIBERNATION_PREPARE notifier), with every DCP's
 *            receive still live: the link work (dcp_disable_typec_work(),
 *            as for s2idle) and the HDMI HPD interrupt are stopped, a merged
 *            dual pipe is stopped as a pair, and the display link and the
 *            DP PHYs are given back as at a runtime unplug
 *            (dcp_hib_release_ext_link()): the T6040 PHY has no PM ops and
 *            the cold boot resets it, so the image must record it off.
 *  freeze:   as above.  The link stays given back through thaw and the
 *            image write; if this kernel goes on (the hibernation failed,
 *            or disk=suspend woke), PM_POST_HIBERNATION replays it, as
 *            below, once every DCP is thawed.
 *  restore_early, before any .restore (the Type-C port controllers'
 *            .restore may report their mode again, the crossbar rewrites
 *            its routes in its own): the old session is dropped on the
 *            host side as above, its DMA (firmware mappings, framebuffers)
 *            only in .restore, after the DARTs restored theirs; and also
 *            its DPTX port services, IBOOT, DPAVSERV and the HDR
 *            service, the mode list, the dual-pipe pairing and the
 *            HDR/rate state of the link.  A display that is shown is
 *            reported gone (disconnected_hpd_event(), as an unplug), so
 *            that its return is a hotplug to which the compositor answers
 *            with a full modeset; a Type-C display under DPMS off stays
 *            connected, as at runtime, and its wake connects it.  The Type-C
 *            route itself (crossbar selection, cable, generation) is kept.
 *  PM_POST_HIBERNATION, in the restart work: the firmware restart as
 *            above, with the start's DPTX connect held back
 *            (dcp_hib_link_deferred()), then the DRM entry points open
 *            (phase NONE).  A processor without a display then connects
 *            what its probe connects (the fixed HDMI output, sinkless);
 *            one with a display waits until every external processor's
 *            firmware runs and every idle one has done that, so that a
 *            display wider than one pipe finds its peer (the firmware asks
 *            for one during link training, dcp_peer_hints_26_6()), and
 *            then connects: the fixed PHY powered as at probe, the start's
 *            link step (its connect powers the route's PHY afresh,
 *            dcp_typec_phy_on()), dcp_enable_dp2hdmi_hpd()
 *            as dcp_wait_ready() does at probe (Type-C connect, HDMI HPD,
 *            HPD interrupt on) and the link work enabled again (the
 *            reconnect retries).  The firmware's hotplug then reports the
 *            display, the hotplug worker sets the link status BAD and
 *            resets an active CRTC, and userspace gets the event.
 *
 * Failure before the link step leaves the processor dead (ext_dead), as a
 * failed probe does: USB on its ports goes on.  A failing link is left to
 * the runtime reconnect and relink machinery.
 */
#define DCP_HIB_READY_TIMEOUT	msecs_to_jiffies(10000)

static bool dcp_hib_is_13_5(const struct apple_dcp *dcp)
{
	return dcp->fw_compat == DCP_FIRMWARE_V_13_5 &&
	       dcp->hw.hib_restart_13_5;
}

static bool dcp_hib_is_ext(struct apple_dcp *dcp)
{
	return dcp_desktop_external(dcp) ||
	       (dcp_hib_is_13_5(dcp) && dcp_s2r_13_5_is_ext(dcp));
}

static bool dcp_hib_can_restart(struct apple_dcp *dcp)
{
	if (dcp->external || dcp->hw.adopt_live_session ||
	    READ_ONCE(dcp->retain_dma) || IS_ERR_OR_NULL(dcp->rtk) ||
	    !dcp->coproc_reg || !dcp->shmem)
		return false;
	return (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP && dcp->desktop) ||
	       dcp_hib_is_13_5(dcp);
}

/*
 * External processors still starting their firmware, and idle ones (no
 * display) still connecting their link, in this restore.
 */
static atomic_t dcp_hib_ext_starting = ATOMIC_INIT(0);
static atomic_t dcp_hib_ext_idle = ATOMIC_INIT(0);
static DECLARE_WAIT_QUEUE_HEAD(dcp_hib_ext_wq);

static void dcp_hib_ext_put(struct apple_dcp *dcp, bool start, bool idle)
{
	bool wake = false;

	if (start && dcp->hib_ext_start_pending) {
		dcp->hib_ext_start_pending = false;
		atomic_dec(&dcp_hib_ext_starting);
		wake = true;
	}
	if (idle && dcp->hib_ext_idle_pending) {
		dcp->hib_ext_idle_pending = false;
		atomic_dec(&dcp_hib_ext_idle);
		wake = true;
	}
	if (wake)
		wake_up_all(&dcp_hib_ext_wq);
}

static bool dcp_hib_ext_settled(void)
{
	return !atomic_read(&dcp_hib_ext_starting) &&
	       !atomic_read(&dcp_hib_ext_idle);
}

static void dcp_hib_log_coproc(struct apple_dcp *dcp, const char *when)
{
	u32 ctl = readl_relaxed(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL);
	u32 sts = readl_relaxed(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_STATUS);

	dev_dbg(dcp->dev,
		"hibernation restore: %s: CPU_CONTROL %#x (RUN %d) CPU_STATUS %#x\n",
		when, ctl, !!(ctl & APPLE_DCP_COPROC_CPU_CONTROL_RUN), sts);
}

/*
 * The descriptors the old firmware allocated or mapped: nothing uses them
 * any more, and the new firmware asks for its own.  As release_mem_desc.
 */
static void dcp_hib_release_memdescs(struct apple_dcp *dcp)
{
	unsigned int id = 1, n = 0;

	/* Bit 0 is reserved at bind: descriptor IDs start at 1. */
	for_each_set_bit_from(id, dcp->memdesc_map, DCP_MAX_MAPPINGS) {
		if (!iomfb_release_mem_desc_slot(dcp, id, false)) {
			/* Keep pages the display could still read. */
			dev_warn(dcp->dev,
				 "hibernation restore: buffer %u stays mapped for piodma\n",
				 id);
			continue;
		}
		n++;
	}
	dev_dbg(dcp->dev, "hibernation restore: released %u firmware mappings\n", n);
}

/* Host side of the old firmware session; called with userspace frozen. */
static void dcp_hib_quiesce(struct apple_dcp *dcp)
{
	struct dcp_desktop_state *d = dcp->desktop;
	int i;

	WRITE_ONCE(dcp->hib_phase, DCP_HIB_QUIESCED);
	WRITE_ONCE(dcp->active, false);
	dcp_mode_invalidate(&dcp->mode_state);

	cancel_delayed_work_sync(&dcp->swap_watchdog_wq);
	dcp_backlight_stop(dcp);
	if (dcp->secure_rtk) {
		dcp_secure_poll_stop(dcp);
		dcp->secure_answered = false;
	}

	/* Endpoint objects stay allocated: their services may be referenced. */
	afk_quiesce(dcp->systemep);
	dcp->systemep = NULL;
	if (!dcp_hib_is_ext(dcp) && !IS_ERR_OR_NULL(dcp->avep)) {
		afk_quiesce(dcp->avep);
		av_service_disconnect(dcp);
		dcp->avep = NULL;
	}
	if (d) {
		for (i = 0; i < ARRAY_SIZE(d->graph); i++) {
			struct apple_dcp_afkep *ep = READ_ONCE(d->graph[i]);

			if (ep) {
				afk_quiesce(ep);
				WRITE_ONCE(d->graph[i], NULL);
			}
		}
		d->graph_started = 0;
		d->graph_skipped = 0;
		d->dpavctrl_av_controller[0] = NULL;
		d->dpavctrl_av_controller[1] = NULL;
		d->dpavctrl_late_service = NULL;
	}

	/* Calls in flight on the old session are never answered. */
	memset(&dcp->ch_cmd, 0, sizeof(dcp->ch_cmd));
	memset(&dcp->ch_oobcmd, 0, sizeof(dcp->ch_oobcmd));
	memset(&dcp->ch_cb, 0, sizeof(dcp->ch_cb));
	memset(&dcp->ch_oobcb, 0, sizeof(dcp->ch_oobcb));
	memset(&dcp->ch_async, 0, sizeof(dcp->ch_async));
	memset(&dcp->ch_oobasync, 0, sizeof(dcp->ch_oobasync));
	kfree(dcp->chunks.data);
	memset(&dcp->chunks, 0, sizeof(dcp->chunks));

	/* Start over as from probe: clear the surfaces on the first swap. */
	dcp->surfaces_cleared = false;
	dcp->have_swap_complete = false;
	dcp->last_swap_id = 0;
	if (dcp_hib_is_13_5(dcp)) {
		WRITE_ONCE(dcp->pipe_off, false);
		WRITE_ONCE(dcp->pipe_off_since_start, false);
	}
	dcp->vrr_floor.sent = 0;
	if (d) {
		d->mode_live = false;
		d->modeset_active = false;
		d->modeset_callback_error = false;
		d->trial_powered = false;
		d->trial_modeset_ok = false;
		d->poweron_result = 0;
		d->present_pending = false;
	}
}

/*
 * The old session's DMA: the firmware mappings and the framebuffers its
 * swaps held.  In .restore, not before: the DARTs restore their state in the
 * normal phase (pm_runtime_force_resume()), and these unmap through them.
 */
static void dcp_hib_release_dma(struct apple_dcp *dcp)
{
	dcp_hib_release_memdescs(dcp);
	/* Swaps of the old session never complete: drop what they held. */
	dcp_release_all_retained_framebuffers(dcp);

	/* A flip the old session took before the image completes now. */
	if (READ_ONCE(dcp->crtc))
		schedule_work(&dcp->vblank_wq);
}

/*
 * External processor at freeze (and, if freeze did not, at restore): no link
 * work and no HDMI HPD edge may reach the old session, nor, after the
 * restore, the new one before it runs.  As dcp_platform_suspend() stops them
 * for s2idle, without its firmware calls.
 */
static void dcp_hib_stop_ext_link_work(struct apple_dcp *dcp)
{
	if (!dcp->hib_typec_disabled) {
		dcp_disable_typec_work(dcp, false);
		dcp->hib_typec_disabled = true;
	}
	cancel_delayed_work_sync(&dcp->swap_watchdog_wq);
	if (dcp->hdmi_hpd_irq && !dcp->hib_irq_disabled) {
		disable_irq(dcp->hdmi_hpd_irq);
		dcp->hib_irq_disabled = true;
	}
}

/*
 * External processor at hibernation prepare (dcp_hib_prepare()), after the
 * link work is stopped, while every DCP's RTKit receive is still live:
 * release the display link and give back the DP PHYs, so that the image
 * records them off.  The T6040 PHY (apple,t6040-atcphy)
 * has no PM ops: the S4 cold boot resets it while its driver state, the PHY
 * core's init/power counts and phy_powered come back from the image as on,
 * and a later phy_power_on() would not set it up again.
 *
 * The link goes as at a runtime unplug of the sink (the HDMI
 * dcp_desktop_dptx_disconnect_oob(), which s2idle also runs for HDMI):
 * a shown display is reported gone, a merged dual pipe stopped as a pair
 * first (dcp_peer_stop_26_6(), as the pipe power-off does: a single-pipe
 * teardown of a merged pair loops the firmware), the AV service
 * disconnected, HPD dropped, the display released.  The peer pipe of a
 * pair has its owner stop the pair before its own link goes, whichever of
 * the two prepares first.
 * Unlike a cable unplug the Type-C route, its crossbar selection and the
 * cable flag stay.  A Type-C display under DPMS off has no link (its CRTC
 * disable released it) and stays connected, as at runtime.  Then the
 * route's PHY is given back as a route deactivation does, and the fixed
 * (HDMI) PHY, which probe powered for the life of the device, likewise.
 * The next connect powers the route's PHY again (dcp_typec_phy_on()),
 * dcp_hib_ext_relink() the fixed one.
 */
static void dcp_hib_release_ext_link(struct apple_dcp *dcp)
{
	struct platform_device *pdev = to_platform_device(dcp->dev);
	struct apple_connector *con = READ_ONCE(dcp->connector);
	bool typec = dcp_is_typec_output(dcp), shown, route_phy;
	struct apple_dcp *owner;
	int ret = 0;

	if (!dcp->fixed_phy && !READ_ONCE(dcp->active_typec_route))
		return;

	shown = con && READ_ONCE(con->connected) && READ_ONCE(con->dcp) == pdev &&
		!(typec && READ_ONCE(dcp->typec_crtc_off));
	if (shown)
		disconnected_hpd_event(con);
	/* A crashed session answers nothing: only the PHYs are given back. */
	if (READ_ONCE(dcp->crashed))
		goto phys;
	scoped_guard(mutex, &dcp_peer_lock)
		owner = dcp->peer_owner;
	if (owner)
		ret = dcp_peer_stop_26_6(owner);
	if (ret >= 0)
		ret = dcp_peer_stop_26_6(dcp);
	if (ret < 0)
		dev_warn(dcp->dev, "hibernation: dual-pipe pair not stopped: %d\n", ret);
	else if (ret > 0)
		dev_dbg(dcp->dev, "hibernation: dual-pipe pair stopped\n");
	ret = 0;
	if (dcp->avep)
		av_service_disconnect(dcp);
	scoped_guard(mutex, &dcp->hpd_mutex) {
		if (dptx_service_available(&dcp->dptxport[0]) &&
		    dcp->dptxport[0].connected)
			ret = dptxport_set_hpd(dcp->dptxport[0].service, false);
	}
	if (ret)
		dev_warn(dcp->dev, "hibernation: DPTX HPD not dropped: %d\n", ret);
	ret = dcp_dptx_disconnect(dcp, 0);
	if (ret)
		dev_warn(dcp->dev, "hibernation: display link not released: %d\n", ret);
	if (!dcp->main_display && dcp->desktop)
		dcp->desktop->ext_pipe_off = true;
	if (typec)
		reinit_completion(&dcp->typec_iomfb_hpd_ready);

phys:
	route_phy = dcp_typec_phy_release(dcp);
	if (dcp->fixed_phy && !dcp->hib_fixed_phy_off) {
		phy_power_off(dcp->fixed_phy);
		phy_exit(dcp->fixed_phy);
		dcp->hib_fixed_phy_off = true;
	}
	dev_dbg(dcp->dev,
		"hibernation: display link released (display %s), DP PHY off: route %d, fixed %d\n",
		shown ? "reported gone" :
		(con && READ_ONCE(con->connected)) ? "kept (DPMS off)" : "none",
		route_phy, dcp->hib_fixed_phy_off);
}

/* The fixed PHY back on, as probe powers it (dcp_desktop_probe_routes()). */
static void dcp_hib_fixed_phy_on(struct apple_dcp *dcp)
{
	int ret;

	if (!dcp->hib_fixed_phy_off)
		return;
	ret = phy_init(dcp->fixed_phy);
	if (!ret) {
		ret = phy_power_on(dcp->fixed_phy);
		if (ret)
			phy_exit(dcp->fixed_phy);
	}
	if (ret) {
		/*
		 * Stays off: the device action at unbind must not power off a
		 * PHY that is not on.  The HDMI output has no link then.
		 */
		dev_err(dcp->dev, "hibernation: fixed DP PHY not powered again: %d\n",
			ret);
		return;
	}
	dcp->hib_fixed_phy_off = false;
	msleep(25);
}

/*
 * The dual-pipe pairing (dcp-peer-v26_6.inc) belongs to the two firmware
 * sessions: both restart, and the next link training of the wide display
 * reserves its peer again.  peer_unbinding is the component's, kept.
 */
static void dcp_hib_peer_reset(struct apple_dcp *dcp)
{
	struct apple_dcp *peer, *owner;

	guard(mutex)(&dcp_peer_lock);
	peer = dcp->peer_reserved;
	owner = dcp->peer_owner;
	if (peer || owner)
		dev_dbg(dcp->dev, "hibernation restore: dual-pipe pairing with %s dropped\n",
			dev_name((peer ?: owner)->dev));
	if (peer) {
		peer->peer_owner = NULL;
		memset(&peer->peer_tiling, 0, sizeof(peer->peer_tiling));
		peer->peer_complete_logged = false;
		dcp_fabric_pmp_idle(peer);
	}
	if (owner) {
		owner->peer_reserved = NULL;
		owner->peer_active = false;
		memset(&owner->peer_tiling, 0, sizeof(owner->peer_tiling));
		dcp_fabric_pmp_idle(owner);
	}
	dcp->peer_reserved = NULL;
	dcp->peer_owner = NULL;
	memset(&dcp->peer_tiling, 0, sizeof(dcp->peer_tiling));
	dcp->peer_active = false;
	if (peer || owner)
		dcp_fabric_pmp_idle(dcp);
	dcp->peer_failed = false;
	dcp->peer_complete_logged = false;
	WRITE_ONCE(dcp->peer_starved, false);
}

/*
 * The external processor's part of the old session, after dcp_hib_quiesce():
 * the endpoints its start brought up beside the panel's, the DPTX ports
 * (so that the new firmware's port services bind: dptx_service_bind()
 * refuses a port that still has one), the HDR service, the mode list (as
 * at probe, so that the IOMFB start does not report the display connected
 * from it), and the display, reported gone.
 */
static void dcp_hib_quiesce_ext(struct apple_dcp *dcp)
{
	struct platform_device *pdev = to_platform_device(dcp->dev);
	struct apple_connector *con = READ_ONCE(dcp->connector);
	struct dcp_desktop_state *d = dcp->desktop;
	unsigned long flags;
	bool shown;
	int i;

	dcp_hib_stop_ext_link_work(dcp);

	/*
	 * Shown: report it gone now, as an unplug.  A Type-C display whose
	 * CRTC is off (DPMS) stays connected, as it does at runtime: the wake
	 * connects its link (dcp_poweron()).
	 */
	shown = con && READ_ONCE(con->connected) && READ_ONCE(con->dcp) == pdev &&
		!(dcp_is_typec_output(dcp) && READ_ONCE(dcp->typec_crtc_off));
	if (shown)
		disconnected_hpd_event(con);

	afk_quiesce(dcp->dptxep);
	dcp->dptxep = NULL;
	afk_quiesce(dcp->ibootep);
	dcp->ibootep = NULL;
	afk_quiesce(dcp->avep);
	dcp->avep = NULL;
	if (dcp->dcpavservep) {
		afk_quiesce(dcp->dcpavservep);
		dpavservep_detach(dcp);
		dcp->dcpavservep = NULL;
	}

	scoped_guard(mutex, &dcp->hpd_mutex) {
		for (i = 0; i < ARRAY_SIZE(dcp->dptxport); i++) {
			struct dptx_port *port = &dcp->dptxport[i];

			/* Pairs with dptx_service_available(): no reader uses the old service. */
			smp_store_release(&port->enabled, false);
			WRITE_ONCE(port->connected, false);
			WRITE_ONCE(port->closed, false);
			WRITE_ONCE(port->tile_hint, false);
			port->service = NULL;
			reinit_completion(&port->enable_completion);
			reinit_completion(&port->linkcfg_completion);
		}
		WRITE_ONCE(dcp->typec_poweron_hpd, false);
	}
	reinit_completion(&dcp->typec_iomfb_hpd_ready);
	dcp_180hz_invalidate(dcp);

	if (dcp->avep)
		av_service_disconnect(dcp);
	dcp_hdr_metadata_forget(dcp);

	/* No modes until the new firmware describes the display. */
	scoped_guard(mutex, &dcp->modes_lock) {
		dcp->modes_generation++;
		dcp->modes_admitted = false;
		dcp->modes_provisional = false;
		/* The replaced array is retained, as for dcp_modes_replace(). */
		spin_lock_irqsave(&dcp->metadata.lock, flags);
		dcp->modes = NULL;
		dcp->nr_modes = 0;
		spin_unlock_irqrestore(&dcp->metadata.lock, flags);
	}

	/* The new firmware has the pipe off, as after an unplug. */
	if (d)
		d->ext_pipe_off = true;
	dcp_hib_peer_reset(dcp);

	dev_dbg(dcp->dev,
		"hibernation restore: external session dropped: route %s, cable %d, display %s\n",
		READ_ONCE(dcp->active_typec_route) ? "Type-C" :
		dcp->fixed_phy ? "fixed" : "none",
		READ_ONCE(dcp->typec_cable_connected),
		shown ? "reported gone" :
		(con && READ_ONCE(con->connected)) ? "kept (DPMS off)" : "none");
}

/* Commits that started before the locks were taken finish first. */
static void dcp_hib_wait_commits(struct drm_crtc *crtc)
{
	struct drm_crtc_commit *commit;

	spin_lock(&crtc->commit_lock);
	commit = list_first_entry_or_null(&crtc->commit_list,
					  struct drm_crtc_commit, commit_entry);
	if (commit)
		drm_crtc_commit_get(commit);
	spin_unlock(&crtc->commit_lock);
	if (!commit)
		return;
	if (!wait_for_completion_timeout(&commit->cleanup_done, 10 * HZ))
		dev_warn(crtc->dev->dev,
			 "hibernation restore: earlier commit did not finish\n");
	drm_crtc_commit_put(commit);
}

/*
 * Power the pipe on and commit the current state of the CRTC with a mode
 * set and its planes: the firmware gets the mode and the frame, and the
 * compositor's next flip goes to the new session.  A CRTC switched off by
 * soft DPMS gets the pipe back with the backlight off; its enable sets the
 * mode.
 */
static int dcp_hib_recommit(struct apple_dcp *dcp)
{
	struct apple_crtc *acrtc = READ_ONCE(dcp->crtc);
	struct drm_modeset_acquire_ctx ctx;
	struct drm_atomic_commit *state;
	struct drm_crtc_state *cs;
	struct drm_crtc *crtc;
	bool powered = false;
	int ret;

	if (!acrtc) {
		/* No DRM pipeline: nothing to set, the firmware is up. */
		WRITE_ONCE(dcp->hib_phase, DCP_HIB_NONE);
		return 0;
	}
	crtc = &acrtc->base;

	DRM_MODESET_LOCK_ALL_BEGIN(crtc->dev, ctx, 0, ret);
	dcp_hib_wait_commits(crtc);

	if (!crtc->state->active) {
		if (!dcp_uses_soft_dpms(dcp)) {
			/* dcp_poweron() powers the pipe on the enable. */
			WRITE_ONCE(dcp->hib_phase, DCP_HIB_NONE);
			goto unlock;
		}
		if (!powered) {
			iomfb_poweron_v26_6_desktop(dcp);
			powered = true;
		}
		if (READ_ONCE(dcp->crashed) || dcp->desktop->poweron_result) {
			ret = -EIO;
			goto unlock;
		}
		WRITE_ONCE(dcp->hib_phase, DCP_HIB_NONE);
		ret = dcp_backlight_dpms(dcp, false);
		if (ret)
			dev_warn(dcp->dev,
				 "hibernation restore: backlight blank unavailable: %d\n",
				 ret);
		ret = 0;
		dev_dbg(dcp->dev,
			"hibernation restore: CRTC off, pipe powered, mode set on enable\n");
		goto unlock;
	}

	if (!powered) {
		if (dcp->fw_compat == DCP_FIRMWARE_V_13_5)
			iomfb_poweron_v13_3(dcp);
		else
			iomfb_poweron_v26_6_desktop(dcp);
		powered = true;
	}
	if (READ_ONCE(dcp->crashed) ||
	    (dcp->desktop && dcp->desktop->poweron_result)) {
		ret = -EIO;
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
	/* The same mode, set again on a firmware that has none. */
	cs->mode_changed = true;
	ret = drm_atomic_add_affected_connectors(state, crtc);
	if (!ret)
		ret = drm_atomic_add_affected_planes(state, crtc);
	if (ret)
		goto put;

	WRITE_ONCE(dcp->hib_phase, DCP_HIB_NONE);
	ret = drm_atomic_commit(state);
	if (!ret)
		dev_dbg(dcp->dev,
			"hibernation restore: mode " DRM_MODE_FMT " committed, valid %d\n",
			DRM_MODE_ARG(&cs->mode),
			READ_ONCE(dcp->mode_state.valid));
	else if (ret != -EDEADLK)
		WRITE_ONCE(dcp->hib_phase, DCP_HIB_RESTARTING);
put:
	drm_atomic_commit_put(state);
unlock:
	if (ret == -EDEADLK)
		WRITE_ONCE(dcp->hib_phase, DCP_HIB_RESTARTING);
	DRM_MODESET_LOCK_ALL_END(crtc->dev, ctx, ret);
	if (!ret && dcp->fw_compat == DCP_FIRMWARE_V_13_5 &&
	    dcp->brightness.bl_dev)
		schedule_work(&dcp->bl_update_wq);
	return ret;
}

static void dcp_hib_give_up(struct apple_dcp *dcp, const char *step, int ret)
{
	dev_err(dcp->dev,
		"hibernation restore: firmware restart failed at %s (%d). Display left to the boot loader, IOMFB traffic stopped\n",
		step, ret);
	WRITE_ONCE(dcp->hib_phase, DCP_HIB_FAILED);
	WRITE_ONCE(dcp->ext_dead, true);
	if (READ_ONCE(dcp->crtc))
		schedule_work(&dcp->vblank_wq);
	/* A display processor waiting for this one goes on without it. */
	dcp_hib_ext_put(dcp, true, true);
}

/* A display is attached: a Type-C route is claimed, or HDMI HPD is high. */
static bool dcp_hib_ext_has_display(struct apple_dcp *dcp)
{
	return READ_ONCE(dcp->active_typec_route) ||
	       (dcp->hdmi_hpd && gpiod_get_value_cansleep(dcp->hdmi_hpd) > 0);
}

/*
 * The link set up again as at probe and after s2idle, see the overview
 * above.  The HPD interrupt that dcp_enable_dp2hdmi_hpd() enables was
 * disabled at freeze, or at restore.
 */
static void dcp_fixed_phy_up(struct apple_dcp *dcp);
static bool dcp_fixed_hdmi(struct apple_dcp *dcp);

static void dcp_hib_ext_relink(struct apple_dcp *dcp)
{
	bool plug;

	dcp->hib_link_released = false;
	/*
	 * Taken down at .freeze by the T6040 sleep's stop (dcp_ext_link_down()): the
	 * fixed HDMI output's DP PHY and converter rail are off, and the output is held
	 * relinking, which keeps every power-on away. Come back as after that sleep
	 * (dcp_ext_link_work()): the PHY and the converter up before the link, and the
	 * output released once the firmware reports the display plugged, or never does.
	 */
	if (READ_ONCE(dcp->ext_relinking)) {
		if (dcp->fixed_phy_off)
			dcp_fixed_phy_up(dcp);
		plug = dcp_is_typec_output(dcp) && READ_ONCE(dcp->typec_cable_connected);
		if (!plug && dcp_fixed_hdmi(dcp) && !READ_ONCE(dcp->hdmi_yielded) &&
		    gpiod_get_value_cansleep(dcp->hdmi_hpd) > 0)
			plug = true;
		WRITE_ONCE(dcp->ext_plug_wait, plug);
		if (dcp->hib_typec_disabled) {
			dcp->hib_typec_disabled = false;
			dcp_enable_typec_work(dcp);
		}
		dcp_start_desktop_ext_link(dcp);
		if (dcp->hdmi_hpd_irq && !dcp->hib_irq_disabled)
			disable_irq(dcp->hdmi_hpd_irq);
		dcp->hib_irq_disabled = false;
		dcp_enable_dp2hdmi_hpd(dcp);
		if (plug)
			mod_delayed_work(system_dfl_wq, &dcp->ext_plug_wq,
					 msecs_to_jiffies(DCP_S2R_PLUG_MS));
		else
			WRITE_ONCE(dcp->ext_relinking, false);
		return;
	}
	/*
	 * The HDMI converter is powered through SMC GPIOs, which the cold boot
	 * of a resume from disk turned off behind the restored kernel's back:
	 * without them its HPD stays low and no plug is ever seen. Power it as
	 * probe did, and let the rails settle before the link (as the T6030
	 * output set-up does).
	 */
	if (dcp->hdmi_pwren || dcp->dp2hdmi_pwren) {
		if (dcp->hdmi_pwren)
			gpiod_set_value_cansleep(dcp->hdmi_pwren, 1);
		if (dcp->dp2hdmi_pwren)
			gpiod_set_value_cansleep(dcp->dp2hdmi_pwren, 1);
		msleep(100);
		dev_dbg(dcp->dev, "hibernation: HDMI converter powered again\n");
	}
	dcp_hib_fixed_phy_on(dcp);
	if (dcp_hib_is_13_5(dcp)) {
		if (dcp->hib_typec_disabled) {
			dcp->hib_typec_disabled = false;
			dcp_enable_typec_work(dcp);
		}
		if (dcp->hdmi_hpd_irq && !dcp->hib_irq_disabled)
			disable_irq(dcp->hdmi_hpd_irq);
		dcp->hib_irq_disabled = false;
		dcp_enable_dp2hdmi_hpd(dcp);
		if (dcp_is_typec_output(dcp) &&
		    READ_ONCE(dcp->typec_cable_connected))
			dcp_queue_typec_reconnect(dcp, 0);
		return;
	}
	if (dcp->hib_typec_disabled) {
		dcp->hib_typec_disabled = false;
		dcp_enable_typec_work(dcp);
	}
	dcp_start_desktop_ext_link(dcp);
	if (dcp->hdmi_hpd_irq && !dcp->hib_irq_disabled)
		disable_irq(dcp->hdmi_hpd_irq);
	dcp->hib_irq_disabled = false;
	dcp_enable_dp2hdmi_hpd(dcp);
}

/*
 * The link connected again in the order the dual-pipe pairing needs: a
 * processor without a display at once, one with a display once every
 * external processor's firmware runs and every idle one is done (see the
 * overview above).  After the restart in the restored kernel, or, in the
 * kernel that hibernated, after a hibernation that failed or a disk=suspend
 * wake (PM_POST_HIBERNATION: every DCP is thawed, userspace runs).
 */
static void dcp_hib_ext_link_up(struct apple_dcp *dcp, const char *when)
{
	bool display;

	/*
	 * The HDMI port's converter, off since the T6040 sleep's stop at .freeze, shows its
	 * sink on HPD only once powered: power it before asking whether a display is there.
	 */
	if (READ_ONCE(dcp->ext_relinking) && dcp->fixed_phy_off)
		dcp_fixed_phy_up(dcp);
	display = dcp_hib_ext_has_display(dcp);

	dcp_hib_ext_put(dcp, true, display);
	{
		ktime_t link_start = ktime_get();

		if (display &&
		    !wait_event_timeout(dcp_hib_ext_wq, dcp_hib_ext_settled(),
					DCP_HIB_READY_TIMEOUT))
			dev_warn(dcp->dev,
				 "hibernation %s: other display processors not up after 10 s (%d starting, %d idle), connecting anyway\n",
				 when, atomic_read(&dcp_hib_ext_starting),
				 atomic_read(&dcp_hib_ext_idle));

		dcp_hib_ext_relink(dcp);
		dcp_hib_ext_put(dcp, false, true);
		dev_info(dcp->dev,
			 "hibernation %s: external link replayed in %lld ms (display %d)\n",
			 when, ktime_ms_delta(ktime_get(), link_start), display);
	}
}

/*
 * After dcp_start_desktop(): dcp_wait_ready() without its link step, the
 * DRM entry points opened, then the link (dcp_hib_ext_link_up()).
 */
static void dcp_hib_ext_restore(struct apple_dcp *dcp)
{
	unsigned long left;

	left = wait_for_completion_timeout(&dcp->start_done, DCP_HIB_READY_TIMEOUT);
	if (!left || READ_ONCE(dcp->crashed) || !READ_ONCE(dcp->active)) {
		dcp_hib_give_up(dcp, "iomfb-ready", left ? -ENODEV : -ETIMEDOUT);
		return;
	}
	dev_dbg(dcp->dev,
		"hibernation restore: external firmware session up, endpoints %#010x, DPTX ports %d/%d\n",
		dcp->desktop ? dcp->desktop->graph_started : 0,
		dptx_service_available(&dcp->dptxport[0]),
		dptx_service_available(&dcp->dptxport[1]));

	WRITE_ONCE(dcp->hib_phase, DCP_HIB_NONE);
	dcp_hib_ext_link_up(dcp, "restore");
}

/*
 * The DARTs of a DCP across a hibernation. The restoring boot's loader locks
 * them again with fresh firmware roots and drives the display through them
 * until this DCP starts its firmware again; their registers are not this
 * kernel's to touch before that, and a display DART only needs programming
 * at its display's power-up anyway. So their .restore is deferred at .freeze
 * (apple_dart_display_unpowered()) and run where the firmware restarts
 * (dcp_hib_restore_work()); a DCP whose display stays with the loader leaves
 * them so. .thaw, the kernel that hibernated going on, only clears the mark.
 */
static void dcp_hib_darts(struct apple_dcp *dcp, bool defer)
{
	struct device_node *piodma;
	struct device *darts[2];
	int i, ret;

	piodma = of_get_child_by_name(dcp->dev->of_node, "piodma");
	darts[0] = piodma ? dcp_s2r_find_dart(piodma) : NULL;
	of_node_put(piodma);
	darts[1] = dcp_s2r_find_dart(dcp->dev->of_node);

	for (i = 0; i < ARRAY_SIZE(darts); i++) {
		if (!darts[i])
			continue;
		if (defer) {
			apple_dart_display_unpowered(darts[i]);
		} else {
			ret = apple_dart_display_restore(darts[i]);
			if (ret)
				dev_warn(dcp->dev,
					 "hibernation: restore of %s failed: %d\n",
					 dev_name(darts[i]), ret);
		}
		put_device(darts[i]);
	}
}

/*
 * Cold hibernation firmware start for T8103 (13.5): mirror the probe
 * handshake (RTKit wake, system/DPTX/IOMFB/AV endpoints, reusing the
 * existing IOMFB shmem arena via DCP_HIB_RESTARTING).
 */
static int dcp_hib_start_13_5(struct apple_dcp *dcp)
{
	int ret;

	if (IS_ERR_OR_NULL(dcp->rtk))
		return -ENODEV;

	/* Echo oslog counters so subsequent S2R idles succeed after cold S4. */
	if (dcp->hw.s2r || dcp->hw.s2r_ext)
		apple_rtkit_set_oslog_echo(dcp->rtk, true);

	ret = apple_rtkit_wake(dcp->rtk);
	if (ret) {
		dev_err(dcp->dev, "hibernation restore: RTKit wake failed: %d\n",
			ret);
		return ret;
	}

	ret = systemep_init(dcp);
	if (ret)
		dev_warn(dcp->dev, "hibernation restore: system endpoint failed: %d\n",
			 ret);

	if (dcp->phy) {
		ret = ibootep_init(dcp);
		if (ret)
			dev_warn(dcp->dev, "hibernation restore: IBOOT endpoint failed: %d\n",
				 ret);
		ret = dptxep_init(dcp);
		if (ret)
			dev_warn(dcp->dev, "hibernation restore: DPTX endpoint failed: %d\n",
				 ret);
	}

	ret = iomfb_start_rtkit(dcp);
	if (ret) {
		dev_err(dcp->dev, "hibernation restore: IOMFB endpoint failed: %d\n",
			ret);
		return ret;
	}

#if IS_ENABLED(CONFIG_DRM_APPLE_AUDIO)
	if (hdmi_audio) {
		ret = avep_init(dcp);
		if (ret)
			dev_warn(dcp->dev, "hibernation restore: AV endpoint failed: %d\n",
				 ret);
	}
#endif
	dcp_hdcp_start_endpoints(dcp);
	return 0;
}

static void dcp_hib_restore_work(struct work_struct *work)
{
	struct apple_dcp *dcp = container_of(work, struct apple_dcp,
					     hib_restore_work);
	struct platform_device *pdev = to_platform_device(dcp->dev);
	u32 cpu_ctrl;
	int ret;

	/* The kernel that hibernated: the hibernation failed, or disk=suspend woke. */
	if (READ_ONCE(dcp->hib_phase) == DCP_HIB_NONE && dcp->hib_link_released &&
	    !READ_ONCE(dcp->ext_dead)) {
		dcp_hib_ext_link_up(dcp, "aborted");
		return;
	}
	if (READ_ONCE(dcp->hib_phase) != DCP_HIB_QUIESCED) {
		dcp_hib_ext_put(dcp, true, true);
		return;
	}

	dcp_hib_log_coproc(dcp, "firmware restart");
	/* Before the firmware's first DMA: the .restore deferred at .freeze. */
	dcp_hib_darts(dcp, false);
	cpu_ctrl = dcp_coproc_assert_run(dcp);
	if (!(cpu_ctrl & APPLE_DCP_COPROC_CPU_CONTROL_RUN))
		dcp_hib_log_coproc(dcp, "CPU was halted, RUN asserted");

	WRITE_ONCE(dcp->hib_phase, DCP_HIB_RESTARTING);
	WRITE_ONCE(dcp->crashed, false);
	ret = apple_rtkit_reinit(dcp->rtk);
	/*
	 * T8103's apple,asc-mailbox-v4 does not set I2A_CONTROL bit 0 in
	 * apple_mbox_enable_hw(); ensure RX is enabled before unmasking it.
	 */
	if (!ret && dcp_hib_is_13_5(dcp))
		apple_rtkit_set_recv_enabled(dcp->rtk, true);
	/* Balances the hold at freeze; the new session reads the queued HELLO. */
	if (dcp->hib_rx_held) {
		dcp->hib_rx_held = false;
		apple_rtkit_resume_rx(dcp->rtk);
	}
	if (ret) {
		dcp_hib_give_up(dcp, "rtkit-reinit", ret);
		return;
	}

	/* The firmware-facing start of probe (RTKit wake through set_shmem). */
	init_completion(&dcp->start_done);
	if (dcp_hib_is_13_5(dcp))
		ret = dcp_hib_start_13_5(dcp);
	else
		ret = dcp_start_desktop(dcp);
	if (ret) {
		dcp_hib_give_up(dcp, "start", ret);
		return;
	}
	if (dcp_hib_is_ext(dcp)) {
		dcp_hib_ext_restore(dcp);
		return;
	}
	ret = dcp_wait_ready(pdev, DCP_HIB_READY_TIMEOUT);
	if (ret) {
		dcp_hib_give_up(dcp, "iomfb-ready", ret);
		return;
	}
	dev_dbg(dcp->dev,
		"hibernation restore: firmware session up, endpoints %#010x, main display %d\n",
		dcp->desktop ? dcp->desktop->graph_started : 0,
		dcp->main_display);

	ret = dcp_hib_recommit(dcp);
	if (ret) {
		dcp_hib_give_up(dcp, "modeset", ret);
		return;
	}
	dev_dbg(dcp->dev, "hibernation restore: display restored\n");
}

/*
 * The firmware restart waits for PM_POST_HIBERNATION: the PMP is rebuilt by
 * its own notifier (priority 10, pmp-export.c), and this one runs after it.
 * PM_POST_RESTORE: a restore through the snapshot device.  In the kernel
 * that hibernated, PM_POST_HIBERNATION comes only after a failure or a
 * disk=suspend wake: the link given back at prepare is replayed then.
 * Before the next system sleep the restart work has finished.
 */
static int dcp_hib_pm_notify(struct notifier_block *nb, unsigned long action,
			     void *unused)
{
	struct apple_dcp *dcp = container_of(nb, struct apple_dcp, hib_nb);

	switch (action) {
	case PM_HIBERNATION_PREPARE:
	case PM_RESTORE_PREPARE:
	case PM_SUSPEND_PREPARE:
		flush_work(&dcp->hib_restore_work);
		break;
	case PM_POST_HIBERNATION:
	case PM_POST_RESTORE:
		if (READ_ONCE(dcp->hib_phase) == DCP_HIB_QUIESCED ||
		    (READ_ONCE(dcp->hib_phase) == DCP_HIB_NONE &&
		     dcp->hib_link_released))
			queue_work(system_long_wq, &dcp->hib_restore_work);
		break;
	}
	return NOTIFY_DONE;
}

/*
 * Hibernation prepare (dpm_prepare(), before any freeze callback and before
 * the kernel threads freeze; every DCP's mailbox is live): an external
 * processor stops its link work and gives back its link and DP PHYs.  The
 * PM_HIBERNATION_PREPARE notifier set dcp_hib_in_progress; s2idle never
 * gets here.  The second prepare, for the power-off, finds it done.
 */
static int dcp_hib_prepare(struct apple_dcp *dcp)
{
	if (!dcp || dcp_takeover_was_aborted(dcp) || READ_ONCE(dcp->ext_dead))
		return 0;
	if (dcp_hib_busy(dcp)) {
		dev_warn(dcp->dev,
			 "refusing hibernation: firmware restart after the last resume still running\n");
		return -EBUSY;
	}
	/* Taken down at .freeze with the sleep's stop instead (apple_platform_freeze()). */
	if (dcp_t6041_hib_capable())
		return 0;
	if (!dcp_hib_can_restart(dcp) || !dcp_hib_is_ext(dcp))
		return 0;
	dcp_hib_stop_ext_link_work(dcp);
	if (!dcp->hib_link_released) {
		dcp_hib_release_ext_link(dcp);
		dcp->hib_link_released = true;
	}
	/* Its relink is waited for by the processors with a display. */
	if (!dcp->hib_ext_idle_pending) {
		dcp->hib_ext_idle_pending = true;
		atomic_inc(&dcp_hib_ext_idle);
	}
	return 0;
}

static void dcp_hib_release(void *data)
{
	struct apple_dcp *dcp = data;

	if (!dcp->hib_nb_registered)
		return;
	dcp->hib_nb_registered = false;
	unregister_pm_notifier(&dcp->hib_nb);
	cancel_work_sync(&dcp->hib_restore_work);
	dcp_hib_ext_put(dcp, true, true);
}

static int dcp_hib_register(struct apple_dcp *dcp)
{
	int ret;

	if (dcp->hib_nb_registered)
		return 0;
	dcp->hib_nb.notifier_call = dcp_hib_pm_notify;
	dcp->hib_nb.priority = -5;	/* after PMP (10), before the GPU drain (-10) */
	ret = register_pm_notifier(&dcp->hib_nb);
	if (ret)
		return ret;
	dcp->hib_nb_registered = true;
	ret = devm_add_action_or_reset(dcp->dev, dcp_hib_release, dcp);
	if (ret)
		return ret;
	return 0;
}

/*
 * The old firmware session dropped on the host side for the restart after
 * PM_POST_HIBERNATION (dcp_hib_restore_work()); @release_dma once the DARTs
 * have restored their state.
 */
static int dcp_hib_drop_session(struct apple_dcp *dcp, bool release_dma)
{
	int ret = dcp_hib_register(dcp);

	if (ret) {
		dev_err(dcp->dev, "hibernation restore: no PM notifier (%d)\n", ret);
		return ret;
	}
	dcp_hib_quiesce(dcp);
	if (dcp_hib_is_ext(dcp)) {
		dcp_hib_quiesce_ext(dcp);
		dcp->hib_ext_start_pending = true;
		atomic_inc(&dcp_hib_ext_starting);
		/* Counted at prepare, in the image, unless prepare did not run. */
		if (!dcp->hib_ext_idle_pending) {
			dcp->hib_ext_idle_pending = true;
			atomic_inc(&dcp_hib_ext_idle);
		}
	}
	if (release_dma)
		dcp_hib_release_dma(dcp);
	dev_dbg(dcp->dev,
		"hibernation restore: old firmware session dropped; restart after PM_POST_HIBERNATION\n");
	return 0;
}

static int dcp_platform_freeze_common(struct device *dev, bool keep_awake)
{
	struct apple_dcp *dcp = dev_get_drvdata(dev);
	int ret;

	/* The T8132 power-down keeps a retained session that no image can carry. */
	if (iomfb_is_m4(dcp))
		return -EBUSY;
	if (dcp_takeover_was_aborted(dcp) || READ_ONCE(dcp->ext_dead))
		return 0;
	if (dcp->external) {
		ret = dcp_platform_suspend(dev);
		if (ret)
			return ret;

		/*
		 * The boot loader relocks these DARTs for the restore boot.
		 * Mark them so .restore defers reimport until this DCP's
		 * power-up (dcp_hib_darts() / apple_dart_display_restore()).
		 */
		dcp_hib_darts(dcp, true);
		return 0;
	}
	/* PM_HIBERNATION_PREPARE flushed it; a restart still running is refused. */
	if (dcp_hib_busy(dcp))
		return -EBUSY;
	ret = dcp_fabric_pmp_assert(dcp, "hibernation");
	if (ret)
		return ret;
	/* Done at prepare (dcp_hib_prepare()); a no-op then. */
	if (dcp_hib_can_restart(dcp) && dcp_hib_is_ext(dcp))
		dcp_hib_stop_ext_link_work(dcp);
	if (dcp_hib_can_restart(dcp) && !READ_ONCE(dcp->crashed) &&
	    !dcp->hib_rx_held) {
		apple_rtkit_hold_rx(dcp->rtk);
		apple_rtkit_flush_rx(dcp->rtk);
		dcp->hib_rx_held = true;
	} else if (!dcp_hib_can_restart(dcp) && dcp->hw.adopt_live_session) {
		dcp_hold_for_sleep(dcp);
		if (dcp->rx_held)
			apple_rtkit_flush_rx(dcp->rtk);
	}
	/*
	 * On platforms where the display DART shares the DCP power domain
	 * (hw.s2r_disp_dart_with_dcp), keep the domain powered across
	 * freeze_noirq while the firmware stays running and un-crashed so
	 * genpd does not power-gate DISP_CPU and wipe locked display DART
	 * TTBRs before thaw/test_resume. Never hold during .poweroff.
	 */
	if (keep_awake && !READ_ONCE(dcp_t6041_down) &&
	    dcp->hw.s2r_disp_dart_with_dcp && !READ_ONCE(dcp->crashed))
		device_set_wakeup_path(dev);
	dcp_hib_darts(dcp, true);
	return 0;
}

static int dcp_platform_freeze(struct device *dev)
{
	return dcp_platform_freeze_common(dev, true);
}

/*
 * After the image is written.  Remembered so that a .restore in this same
 * kernel (the power-off failed) is told apart from one in the restored
 * kernel, whose image was taken before this ran.
 */
static int dcp_platform_poweroff(struct device *dev)
{
	struct apple_dcp *dcp = dev_get_drvdata(dev);

	dcp->hib_poweroff_entered = true;
	return dcp_platform_freeze_common(dev, false);
}

static int dcp_platform_thaw(struct device *dev)
{
	struct apple_dcp *dcp = dev_get_drvdata(dev);

	dcp->hib_poweroff_entered = false;
	/* The image is written, or hibernation failed: the firmware ran on. */
	dcp_hib_darts(dcp, false);
	if (dcp->hib_rx_held) {
		dcp->hib_rx_held = false;
		apple_rtkit_resume_rx(dcp->rtk);
	}
	dcp_release_after_sleep(dcp);
	if (dcp_takeover_was_aborted(dcp) || READ_ONCE(dcp->ext_dead))
		return 0;
	/*
	 * An external processor's link stays given back while the image is
	 * written: PM_POST_HIBERNATION replays it if this kernel goes on.
	 */
	if (dcp->external)
		return dcp_platform_resume(dev);
	dcp_fabric_pmp_idle(dcp);
	return 0;
}

/*
 * External processors drop their old session before any .restore: the
 * Type-C port controllers' .restore may report their mode again
 * (dcp_typec_route_set()), and every firmware call from there must fail
 * at once on the quiesced endpoints rather than wait on a session that is
 * gone.  The panel keeps its .restore (dcp_platform_restore()).
 */
static int dcp_platform_restore_early(struct device *dev)
{
	struct apple_dcp *dcp = dev_get_drvdata(dev);

	/* The power-off failed, or an in-place test_resume kept firmware live: .restore thaws. */
	if (!dcp || dcp->hib_poweroff_entered || !pm_hibernate_restored_cold())
		return 0;
	if (dcp_takeover_was_aborted(dcp) || READ_ONCE(dcp->ext_dead) ||
	    !dcp_hib_is_ext(dcp) || !dcp_hib_can_restart(dcp) ||
	    READ_ONCE(dcp->hib_phase) != DCP_HIB_NONE)
		return 0;

	dcp_hib_log_coproc(dcp, "entry");
	if (!dcp->hib_rx_held)
		dev_warn(dev,
			 "hibernation restore: RTKit receive was not held in the image\n");
	/* Host side only: the DMA of the old session goes in .restore. */
	dcp_hib_drop_session(dcp, false);
	return 0;
}

static int dcp_platform_restore(struct device *dev)
{
	struct apple_dcp *dcp = dev_get_drvdata(dev);

	/* The power-off failed: the firmware ran on, as after a thaw. */
	if (dcp->hib_poweroff_entered) {
		dcp->hib_poweroff_entered = false;
		dev_warn(dev, "hibernation power-off failed: firmware session kept\n");
		return dcp_platform_thaw(dev);
	}

	if (dcp_takeover_was_aborted(dcp) || READ_ONCE(dcp->ext_dead))
		return 0;
	/* Dropped at restore_early (dcp_platform_restore_early()); its DMA now. */
	if (dcp_hib_is_ext(dcp) &&
	    READ_ONCE(dcp->hib_phase) == DCP_HIB_QUIESCED) {
		dcp_hib_release_dma(dcp);
		return 0;
	}

	/* In-place test_resume without a cold boot: the firmware never restarted. */
	if (!pm_hibernate_restored_cold() &&
	    (!dcp_hib_can_restart(dcp) || dcp_hib_is_13_5(dcp)))
		return dcp_platform_thaw(dev);

	if (dcp_hib_can_restart(dcp) && !dcp_hib_is_ext(dcp)) {
		dcp_hib_log_coproc(dcp, "entry");
		if (!dcp->hib_rx_held)
			dev_warn(dev,
				 "hibernation restore: RTKit receive was not held in the image\n");
		if (!dcp_hib_drop_session(dcp, true)) {
			dcp_fabric_pmp_resume(dcp);
			return 0;
		}
	}

	if (READ_ONCE(dcp->retain_dma) || dcp->hw.adopt_live_session)
		dev_err(dev,
			"hibernation restore: the DCP firmware was restarted by the boot loader; its session was pinned for this boot and cannot be re-adopted without a reboot. Display left to the boot loader, IOMFB traffic stopped\n");
	else
		dev_err(dev,
			"hibernation restore: the DCP firmware was restarted by the boot loader and in-place re-adoption is not implemented for this processor. Display left to the boot loader, IOMFB traffic stopped\n");

	WRITE_ONCE(dcp->crashed, true);
	WRITE_ONCE(dcp->ext_dead, true);
	return 0;
}
#endif

static __maybe_unused int dcp_platform_pm_prepare(struct device *dev)
{
	struct apple_dcp *dcp = dev_get_drvdata(dev);
	int ret = dcp_platform_prepare(dev);

	if (ret >= 0 && dcp) {
		dcp_cec_pm_sleep(dcp, true);
		if (pm_suspend_via_firmware())
			dcp_hdcp_pm_sleep(dcp, true);
	}
	return ret;
}

static __maybe_unused void dcp_platform_pm_complete(struct device *dev)
{
	struct apple_dcp *dcp = dev_get_drvdata(dev);

	dcp_platform_complete(dev);
	if (dcp) {
		dcp_hdcp_pm_sleep(dcp, false);
		dcp_cec_pm_sleep(dcp, false);
	}
}

static const struct dev_pm_ops dcp_platform_pm_ops = {
	.prepare = pm_sleep_ptr(dcp_platform_pm_prepare),
	.complete = pm_sleep_ptr(dcp_platform_pm_complete),
	.suspend = pm_sleep_ptr(dcp_platform_suspend),
	.resume = pm_sleep_ptr(dcp_platform_resume),
#ifdef CONFIG_HIBERNATION
	.freeze = dcp_platform_freeze,
	.thaw = dcp_platform_thaw,
	.poweroff = dcp_platform_poweroff,
	.restore_early = dcp_platform_restore_early,
	.restore = dcp_platform_restore,
#else
	.freeze = pm_sleep_ptr(dcp_platform_suspend),
	.thaw = pm_sleep_ptr(dcp_platform_resume),
	.poweroff = pm_sleep_ptr(dcp_platform_suspend),
	.restore = pm_sleep_ptr(dcp_platform_resume),
#endif
};

static const struct apple_dcp_hw_data apple_dcp_hw_t6020 = {
	.num_dptx_ports = 1,
	.t6020_tunnel_flow = true,
	.s2r = true,
	.s2r_v27_only = true,
	.s2r_sleep_tested_compat = "apple,t6020-sleep",
	.s2r_no_secure_port = true,
	.map_reg_dart = true,
	.s2r_disp_dart_with_dcp = true,
	.s2r_layout = &dcp_s2r_t6020,
};

static const struct apple_dcp_hw_data apple_dcp_hw_t6020_dcpext = {
	.external_processor = true,
	.num_dptx_ports = 2,
	.t6020_tunnel_flow = true,
	.s2r_sleep_tested_compat = "apple,t6020-sleep",
	.s2r_no_secure_port = true,
	.map_reg_dart = true,
	.s2r_disp_dart_with_dcp = true,
};

static const struct apple_dcp_hw_data apple_dcp_hw_t8112 = {
	.num_dptx_ports = 2,
	.s2r = true,
	.s2r_no_secure_port = true,
	.map_reg_dart = true,
	.s2r_disp_dart_with_dcp = true,
	.s2r_layout = &dcp_s2r_t8112,
};

static const struct apple_dcp_hw_data apple_dcp_hw_t8112_dcpext = {
	.num_dptx_ports = 2,
	.s2r_ext = true,
	.s2r_no_secure_port = true,
	.map_reg_dart = true,
	.s2r_disp_dart_with_dcp = true,
	.s2r_layout = &dcp_s2r_t8112_ext,
};

/* The internal T8140 endpoint uses the H17P method profile. */
static const struct resource t8140_firmware_clock =
	DEFINE_RES_MEM(0x302800000, 0xbc000);

static const struct apple_dcp_hw_data apple_dcp_hw_t8140 = {
	.num_dptx_ports = 0,
	.adopt_live_session = true,
	.firmware_compat = DCP_FIRMWARE_H17P,
	.v27_variant = DCP_V27_VARIANT_H17P,
	.firmware_clock = &t8140_firmware_clock,
	.firmware_display_windows = 5,
	.firmware_scratch = 0x20000,
	.firmware_request = 0x68000,
	.s2r = true,
	.s2r_layout = &dcp_s2r_t8140,
	.supports_interchange = true,
	.surface_element_geometry = true,
};

/* Separate from the established internal-panel H17P profile. */
static const struct apple_dcp_hw_data apple_dcp_hw_t8140_external = {
	.external_processor = true,
	.num_dptx_ports = 1,
	.iomfb_method_profile = DCP_IOMFB_METHODS_H17P_EXTERNAL,
	.adopt_live_session = false,
	.firmware_compat = DCP_FIRMWARE_H17P,
	/*
	 * On firmware 27.2 (H17P method table), probe switches to
	 * apple_dcp_hw_t8140_dcpext_v27; 27.x builds without a complete H17P
	 * table are refused before bind and have their Type-C routes disabled.
	 */
	.v27_variant = DCP_V27_VARIANT_H17P,
	.firmware_clock = &t8140_firmware_clock,
	.firmware_display_windows = 4,
	/* Native PMGR BWR agent 2 and boost agent 3 for DISPEXT0. */
	.firmware_scratch = 0x28000,
	.firmware_request = 0x70000,
	.s2r_ext = true,
};

/*
 * T8140 external display processor on firmware 27.2: runs the H17P firmware-27
 * method table (dcp_methods_27_2_h17p) on the live bootloader session, opens
 * AppleDCPDPTXController on 0x24, DCPDP13Service (DPAV) on 0x2a, and
 * AppleDCPDPTXRemotePort on 0x2c (matching the H17P endpoint layout where 0x2a
 * overlaps the legacy DPTX endpoint), stops/restarts cleanly across deep sleep
 * (dcp_s2r_t8140_ext), and degrades failsafe if external init fails so the
 * internal display stays unaffected.
 */
static const struct apple_dcp_hw_data apple_dcp_hw_t8140_dcpext_v27 = {
	.external_processor = true,
	.num_dptx_ports = 1,
	.adopt_live_session = true,
	.firmware_compat = DCP_FIRMWARE_V_27_0,
	.v27_variant = DCP_V27_VARIANT_H17P,
	.firmware_clock = &t8140_firmware_clock,
	.firmware_display_windows = 4,
	/* Native PMGR BWR agent 2 and boost agent 3 for DISPEXT0. */
	.firmware_scratch = 0x28000,
	.firmware_request = 0x70000,
	.sink_metadata_edid = true,
	.dptx_endpoint = DPTX_ENDPOINT_V2,
	.dpavserv_endpoint = DPAVSERV_ENDPOINT_V2,
	.dptx_controller = true,
	.fw27_no_clock_ids = true,
	.s2r_ext = true,
	.s2r_no_secure_port = true,
	.s2r_layout = &dcp_s2r_t8140_ext,
	.ext_failsafe = true,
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
	/* Firmware 27.0's sleep calls (iomfb_v27.c); tested on J813/J815. */
	.s2r = true,
	.s2r_v27_only = true,
	.s2r_no_secure_port = true,
	.s2r_layout = &dcp_s2r_t8142,
	.fw27_xrgb_alpha_only = true,
	.ext_holds_int_pipe = true,
};

/* T8103's DCP: the firmware stop around DPMS off and system sleep, with its own power words */
static const struct apple_dcp_hw_data apple_dcp_hw_t8103 = {
	.num_dptx_ports = 0,
	.s2r = true,
	.s2r_no_secure_port = true,
	.s2r_13_5_retaining_context = true,
	.hib_restart_13_5 = true,
	.s2r_layout = &dcp_s2r_t8103,
	.map_reg_dart = true,
	.s2r_disp_dart_with_dcp = true,
};

/* T8103's external DCP: maps register windows through its DART and stops/restarts across S2R */
static const struct apple_dcp_hw_data apple_dcp_hw_t8103_dcpext = {
	.num_dptx_ports = 2,
	.s2r_ext = true,
	.s2r_no_secure_port = true,
	.s2r_13_5_retaining_context = true,
	.hib_restart_13_5 = true,
	.s2r_layout = &dcp_s2r_t8103_ext,
	.map_reg_dart = true,
	.s2r_disp_dart_with_dcp = true,
};

static const struct apple_dcp_hw_data apple_dcp_hw_dcp = {
	.num_dptx_ports = 0,
};

/*
 * T6000's DCP: firmware 13.5 stop around a suspend-to-RAM, and firmware 27.2
 * stop/restart with its PMGR display power words.
 */
static const struct apple_dcp_hw_data apple_dcp_hw_t6000 = {
	.num_dptx_ports = 0,
	.sleep_13_5 = true,
	.s2r = true,
	.s2r_no_secure_port = true,
	.s2r_layout = &dcp_s2r_t6000,
	.map_reg_dart = true,
	.s2r_disp_dart_with_dcp = true,
};

static const struct apple_dcp_hw_data apple_dcp_hw_t6030 = {
	.iboot_handoff = "apple,t6030-handoff",
	.pinned_dual_stream = true,
	.num_dptx_ports = 1,
	.afk_name_fallback = true,
	/* Firmware 27.2's sleep: only with the DT's sleep arguments and display power words */
	.v27_early_stop = true,
	.s2r_layout = &dcp_s2r_t6030,
	/* Firmware 27: the boot timing only, as on T6050, see dcp_mode_settable(). */
	.only_120hz_modes = true,
};

static const struct apple_dcp_hw_data apple_dcp_hw_t8122 = {
	.iboot_handoff = "apple,t8122-handoff",
	.num_dptx_ports = 2,
	.afk_name_fallback = true,
	/* Firmware 27.2's sleep: only with the DT's sleep arguments and display power words */
	.v27_early_stop = true,
	.s2r_layout = &dcp_s2r_t8122,
	.v27_idle_cache = true,
};

/* The internal panel only, through the 14.x or 27.2 IOMFB, as on T6030. */
static const struct apple_dcp_hw_data apple_dcp_hw_t6031 = {
	.iboot_handoff = "apple,t6031-handoff",
	.num_dptx_ports = 1,
	.afk_name_fallback = true,
	/* Firmware 27.2 sleep: only with the DT sleep arguments and display power words */
	.v27_early_stop = true,
	.s2r_layout = &dcp_s2r_t6031,
};

/* T6034 has a 14.x internal handoff only. */
static const struct apple_dcp_hw_data apple_dcp_hw_t6034 = {
	.num_dptx_ports = 1,
	.afk_name_fallback = true,
};

static const struct apple_dcp_hw_data apple_dcp_hw_t6030_dcpext = {
	.external_processor = true,
	.pinned_dual_stream = true,
	.num_dptx_ports = 1,
	.ext_session_14_7 = true,
	.fw27_no_clock_ids = true,
};

static const struct apple_dcp_hw_data apple_dcp_hw_t6031_dcpext = {
	.external_processor = true,
	.num_dptx_ports = 2,
	.afk_name_fallback = true,
	.no_ext_idle = true,
	.ext_failsafe = true,
	.ext_session_14_7 = true,
	.fw27_no_clock_ids = true,
};

static const struct apple_dcp_hw_data apple_dcp_hw_t8122_dcpext = {
	.external_processor = true,
	.num_dptx_ports = 2,
	.fw_14_7_endpoints = true,
	/* For firmware 27's s2r_ext, see dcp_platform_probe_pipe(). */
	.no_ext_idle = true,
	.s2r_no_secure_port = true,
	.s2r_disp_dart_with_dcp = true,
	.s2r_layout = &dcp_s2r_t8122_ext,
	.ext_failsafe = true,
	.fw27_no_clock_ids = true,
	.bw_scratch_ram = true,
};

static const struct apple_dcp_hw_data apple_dcp_hw_dcpext = {
	.external_processor = true,
	.num_dptx_ports = 2,
};

/*
 * T6000's external DCP: HDMI converter off through a suspend-to-RAM. On firmware 13.5 its
 * firmware is stopped for it and started again after it, as the internal one's: a T6000
 * deep sleep takes dispext0 and dispext1 down too. On firmware 27.2 it is stopped and
 * restarted across S2R using per-index PMGR power words.
 */
static const struct apple_dcp_hw_data apple_dcp_hw_t6000_dcpext = {
	.num_dptx_ports = 2,
	.sleep_13_5 = true,
	.sleep_dp2hdmi_off = true,
	.s2r_ext = true,
	.s2r_no_secure_port = true,
	.s2r_layout = &dcp_s2r_t6000_ext[0],
	.s2r_indexed_layouts = ARRAY_SIZE(dcp_s2r_t6000_ext),
	.map_reg_dart = true,
	.s2r_disp_dart_with_dcp = true,
};

#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T8132)
static const struct apple_dcp_hw_data apple_dcp_hw_t8132 = {
	.adopt_live_session = true,
	.firmware_compat = DCP_FIRMWARE_M4,
};

/* An external DCP: two DPTX port services, dcpdptx-port-epic units 0 and 1. */
static const struct apple_dcp_hw_data apple_dcp_hw_t8132_dcpext = {
	.external_processor = true,
	.adopt_live_session = true,
	.firmware_compat = DCP_FIRMWARE_M4,
	.num_dptx_ports = 2,
};
#endif

/* T6041 (M4 Pro/Max), desktop 26.6 firmware */
static const struct apple_dcp_hw_data apple_dcp_hw_t6041 = {
	.iboot_handoff = "apple,t6041-handoff",
	.num_dptx_ports = 2,
	.ready_timeout_ms = 10000,
	.afk_name_fallback = true,
	.fw27_xrgb_alpha_only = true,
	.expected_regs = t6041_dcp_regs,
	.num_expected_regs = ARRAY_SIZE(t6041_dcp_regs),
};

static const struct apple_dcp_hw_data apple_dcp_hw_t6041_dcpext = {
	.external_processor = true,
	.num_dptx_ports = 2,
	.sink_metadata_edid = true,
	.fw27_xrgb_alpha_only = true,
	.ext_failsafe = true,
	.desktop_external = true,
	.fw27_no_clock_ids = true,
};

static const struct apple_dcp_hw_data apple_dcp_hw_t6050 = {
	.pinned_dual_stream = true,
	.firmware_dma_bits = 41,
	.num_dptx_ports = 0,
	.adopt_live_session = true,
	.firmware_compat = DCP_FIRMWARE_V_27_0,
	.only_120hz_modes = true,
	/*
	 * v27_idle_cache stays off: T6050 firmware accepts applyProperty(138, 2)
	 * and swap_intent = 8 into setup state 2 with zero transitions to active
	 * replay state 4.
	 */
	.fw27_xrgb_x_alpha = true,
	.v27_sleep_transport = true,
};

static const struct apple_dcp_hw_data apple_dcp_hw_t6050_dcpext = {
	.external_processor = true,
	.pinned_dual_stream = true,
	.firmware_dma_bits = 41,
	.num_dptx_ports = 2,
	.adopt_live_session = true,
	.firmware_compat = DCP_FIRMWARE_V_27_0,
	.sink_metadata_edid = true,
	.link_report = true,
	/* Its ports are announced on firmware 27's default endpoint. */
	.dptx_endpoint = DPTX_ENDPOINT_V2,
	/* The HDMI port's DCPAV service (AppleDCPPS190): see dcpavserv_identity(). */
	.dpavserv_endpoint = DPAVSERV_ENDPOINT_V2,
	.ext_failsafe = true,
	.v27_sleep_transport = true,
	.v27_dual_pipe_peer = true,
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
	.external_processor = true,
	.num_dptx_ports = 2,
	.adopt_live_session = true,
	.firmware_compat = DCP_FIRMWARE_V_27_0,
	.sink_metadata_edid = true,
	.dptx_endpoint = DPTX_ENDPOINT,
	.dptx_controller = true,
	/* Firmware 27.2 link release on J813/J815. */
	.s2r_ext = true,
	.s2r_no_secure_port = true,
	.s2r_layout = &dcp_s2r_t8142_ext[0],
	.ext_failsafe = true,
	.s2r_indexed_layouts = ARRAY_SIZE(dcp_s2r_t8142_ext),
	.ext_holds_int_pipe = true,
	.typec_route_after_phy = true,
};

/*
 * T8152 (J804) internal panel DCP: iBoot leaves the 27.2 firmware running with
 * its locked Gen3 display DARTs in the 1 TiB + 64 GiB window (41-bit DVA).
 */
static const struct apple_dcp_hw_data apple_dcp_hw_t8152 = {
	.firmware_dma_bits = 41,
	.num_dptx_ports = 0,
	.adopt_live_session = true,
	.firmware_compat = DCP_FIRMWARE_V_27_0,
	.only_120hz_modes = true,
	.fw27_xrgb_x_alpha = true,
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
	{ .compatible = "apple,t8152-dcp", .data = &apple_dcp_hw_t8152 },
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T8152)
	{ .compatible = "apple,t8152-dcp-iboot", .data = &apple_dcp_hw_t8152_iboot },
#endif
	{ .compatible = "apple,t6041-dcp", .data = &apple_dcp_hw_t6041, },
	{ .compatible = "apple,t6041-dcpext", .data = &apple_dcp_hw_t6041_dcpext, },
	{ .compatible = "apple,t6050-dcp", .data = &apple_dcp_hw_t6050 },
	{ .compatible = "apple,t6050-dcpext", .data = &apple_dcp_hw_t6050_dcpext },
	{ .compatible = "apple,t6000-dcp", .data = &apple_dcp_hw_t6000,  },
	{ .compatible = "apple,t6000-dcpext", .data = &apple_dcp_hw_t6000_dcpext, },
	{ .compatible = "apple,t6020-dcp", .data = &apple_dcp_hw_t6020,  },
	{ .compatible = "apple,t6020-dcpext", .data = &apple_dcp_hw_t6020_dcpext, },
	{ .compatible = "apple,t8103-dcp", .data = &apple_dcp_hw_t8103,  },
	{ .compatible = "apple,t8103-dcpext", .data = &apple_dcp_hw_t8103_dcpext, },
	{ .compatible = "apple,t8112-dcp", .data = &apple_dcp_hw_t8112,  },
	{ .compatible = "apple,t8112-dcpext", .data = &apple_dcp_hw_t8112_dcpext, },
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
	{ .compatible = "apple,t6034-dcp", .data = &apple_dcp_hw_t6034, },
	{ .compatible = "apple,t6031-dcpext", .data = &apple_dcp_hw_t6031_dcpext, },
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
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
		.pm = pm_sleep_ptr(&dcp_platform_pm_ops),
	},
};

/*
 * T6041 suspend-to-RAM: each display firmware is stopped from Linux before the sleep, from the
 * display subsystem's own suspend, and the internal one is restarted warm after the wake. On
 * T6040 the external ones are restarted too (dcp_ext_start_one()).
 */
static int dcp_stop_poller(void *data)
{
	while (!kthread_should_stop()) {
		apple_rtkit_poll(data);
		usleep_range(500, 1000);
	}
	return 0;
}

static int dcp_t6041_display_poweron(struct apple_dcp *dcp);
static int dcp_t6041_recommit_planes(struct apple_dcp *dcp);

/*
 * T6040: the most to wait for the firmware's D572(0) after the power-off. Its internal DCP
 * doesn't always send it, and its external ones' streams go off here as well.
 */
#define DCP_EXT_D572_MS	100

/*
 * The chain of an external DCP that is restarted after the wake. T6040: by its label,
 * apple,dcp-endpoint 1 is ext0. T6041: the chain that names it (apple,dcp), if one does.
 */
static struct dcp_t6041_chain *dcp_ext_chain(struct apple_dcp *host,
					     struct apple_dcp *dcp)
{
	struct dcp_t6041_power *pwr = &host->t6041_power;
	phandle ph = dcp->dev->of_node ? dcp->dev->of_node->phandle : 0;
	char name[16];
	unsigned int i;

	if (!pwr->relink_ext) {
		for (i = 0; i < pwr->num_chains && ph; i++)
			if (!pwr->chains[i].is_main && pwr->chains[i].dcp == ph)
				return &pwr->chains[i];
		return NULL;
	}
	if (!dcp->peer_endpoint)
		return NULL;
	snprintf(name, sizeof(name), "ext%u", dcp->peer_endpoint - 1);
	for (i = 0; i < pwr->num_chains; i++)
		if (!pwr->chains[i].is_main && !strcmp(pwr->chains[i].name, name))
			return &pwr->chains[i];
	return NULL;
}

/*
 * T6040 (apple,t6040-display-power): its sleep takes the external links down and back, its
 * external DCPs being restarted after the wake as the internal one (dcp_ext_start_one()).
 * On T6041 only those whose chain names them (apple,dcp) are; the others are shut down and
 * stay off.
 */
bool dcp_ext_relinks(struct apple_dcp *dcp)
{
	struct apple_dcp *host = READ_ONCE(dcp_t6041_host);

	if (!host || !dcp)
		return false;
	if (host->t6041_power.relink_ext)
		return true;
	return dcp != host && dcp_ext_chain(host, dcp);
}

/*
 * T6041's display DARTs are locked (apple_dart_display_keep()): an external DCP restarted after
 * the wake keeps their words across the sleep, as the internal one does.
 */
static bool dcp_t6041_ext_keeps(struct apple_dcp *dcp)
{
	struct apple_dcp *host = READ_ONCE(dcp_t6041_host);

	return host && !host->t6041_power.relink_ext && dcp_ext_relinks(dcp);
}

static bool dcp_t6041_ext_idle_supported(struct apple_dcp *dcp)
{
	struct apple_dcp *host = READ_ONCE(dcp_t6041_host);
	struct dcp_t6041_chain *chain;

	if (!host || host->t6041_power.relink_ext || !dcp->hw.external_processor ||
	    dcp->hw.no_ext_idle || !dcp_desktop_external(dcp) ||
	    dcp->fw_compat != DCP_FIRMWARE_V_27_0 || !dcp->v27_methods ||
	    !dcp->v27_methods[dcpep_unnamed_500].tag[0])
		return false;

	/* Only an independent chain named by its DT phandle can idle alone. */
	chain = dcp_ext_chain(host, dcp);
	return chain && !chain->fabric;
}

/* The fixed HDMI output of a T6040 external DCP, not lent to a Type-C display. */
static bool dcp_fixed_hdmi(struct apple_dcp *dcp)
{
	return dcp_desktop_external(dcp) && dcp->fixed_phy && dcp->hdmi_hpd &&
	       !dcp->active_typec_route;
}

static void dcp_ext_drop_hpd(struct apple_dcp *dcp, u32 port)
{
	struct apple_epic_service *service = NULL;
	int ret;

	scoped_guard(mutex, &dcp->hpd_mutex) {
		if (dptx_service_available(&dcp->dptxport[port]) &&
		    dcp->dptxport[port].connected)
			service = dcp->dptxport[port].service;
	}
	if (!service)
		return;
	if (dcp->fw_compat == DCP_FIRMWARE_V_27_0)
		ret = dptxport_set_hpd_timeout(service, false, DCP_V27_EXT_WITHDRAW_MS);
	else
		ret = dptxport_set_hpd(service, false);
	if (ret)
		dev_warn(dcp->dev, "DPTX port %u HPD not dropped for the sleep: %d\n", port, ret);
}

/*
 * What the generic system suspend does to an external link, before its firmware stops. The
 * connector stays connected: a disconnect reported now reached the compositor after the thaw,
 * which then turned the pipe off and dropped the link of a display that was still there.
 * Until the link work is through after the wake, the CRTC's power and flips leave the firmware
 * alone; the firmware's hotplug once the link is back has the CRTC state that DRM kept active
 * applied again (dcp_hotplug()).
 */
static void dcp_ext_link_down(struct apple_dcp *dcp)
{
	bool drop_hpd;

	WRITE_ONCE(dcp->ext_relinking, true);
	dcp_disable_typec_work(dcp, false);
	if (dcp->avep)
		av_service_disconnect(dcp);
	if (dcp->hdmi_hpd_irq)
		disable_irq(dcp->hdmi_hpd_irq);
	/*
	 * A Type-C output's link too: only one released before the sleep is connected again
	 * after it. The HDMI DCP keeps the link of a Type-C display it drives.
	 */
	if (dcp->hdmi_hpd_irq && dcp->active_typec_route)
		return;
	/*
	 * Fixed HDMI outputs always drop HPD as at a sink unplug; firmware-27 Type-C outputs
	 * also drop HPD before releasing the display so the firmware shuts down the DP link and
	 * external pipe cleanly before A500/idle.
	 */
	drop_hpd = dcp_fixed_hdmi(dcp) ||
		   (dcp->fw_compat == DCP_FIRMWARE_V_27_0 && dcp_is_typec_output(dcp));
	if (READ_ONCE(dcp->split.active)) {
		if (drop_hpd)
			dcp_ext_drop_hpd(dcp, 1);
		dcp_dptx_disconnect(dcp, 1);
	}
	if (drop_hpd)
		dcp_ext_drop_hpd(dcp, 0);
	dcp_dptx_disconnect(dcp, 0);
	/*
	 * Its DP PHY and the converter's own rail go too, the PHY given back as a route
	 * deactivation does: powered off, the PHY is shut down to its boot state and the
	 * sleep entry leaves its port alone. A PHY left on got the sleep entry's ATCPHY_CFG
	 * S2R writes, which its power-up after the wake does not undo, and then every link
	 * rate failed clock recovery into the converter. The +5 V rail stays on: without it
	 * HPD stays low.
	 *
	 * A Type-C route's PHY goes the same way, for the same reason: left on, the link
	 * after the wake failed at four lanes, fell back to fewer lanes with DSC, and the
	 * sink dropped HPD. The connect after the wake powers it again (dcp_typec_phy_on()).
	 */
	if (dcp_is_typec_output(dcp) && dcp_typec_phy_release(dcp))
		dev_dbg(dcp->dev, "Type-C DP PHY off for the sleep\n");
	if (dcp_fixed_hdmi(dcp) && !dcp->fixed_phy_off) {
		phy_power_off(dcp->fixed_phy);
		phy_exit(dcp->fixed_phy);
		dcp->fixed_phy_off = true;
		if (dcp->dp2hdmi_pwren)
			gpiod_set_value_cansleep(dcp->dp2hdmi_pwren, 0);
	}
}

static int dcp_t6041_halt_cpu(struct apple_dcp *dcp)
{
	u32 ctrl;
	int ret;

	apple_rtkit_mailbox_off(dcp->rtk);
	dcp_s2r_cpu_stop(dcp);
	ret = readl_poll_timeout(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL, ctrl,
				 !(ctrl & APPLE_DCP_COPROC_CPU_CONTROL_RUN), 100, 10000);
	if (ret)
		dev_err(dcp->dev, "coprocessor RUN bit did not clear: control %#x\n", ctrl);
	return ret;
}

static int dcp_t6041_stop_dev(struct apple_dcp *dcp, bool external, bool recommit,
			      bool dpms)
{
	struct device *dev;
	struct task_struct *poller;
	bool keep_set = false;
	bool powered_off = false;
	/* The display DART's streams turned off here, not by a D572(0). */
	bool streams_off = false;
	bool idle_attempted = false;
	/* T6040's sleep, or a T6041 external DCP restarted after the wake as T6040's are. */
	bool relink_ext = dcp_ext_relinks(dcp);
	bool relink, v27_ext, bound_d572;
	u32 ctrl, status;
	int ret;

	/* T6040: a link still being set up after the last wake finishes first. */
	if (dcp && relink_ext) {
		flush_work(&dcp->ext_link_work);
		/* The stop takes the link down again (dcp_ext_link_down()). */
		cancel_delayed_work_sync(&dcp->ext_plug_wq);
		WRITE_ONCE(dcp->ext_plug_wait, false);
	}
	/* dcp->external is only set on T6030. */
	if (!dcp || IS_ERR_OR_NULL(dcp->rtk) || dcp->sleep_host_stop == external)
		return 0;

	if (!external)
		iomfb_v27_idle_cache_cancel(dcp);
	dev = dcp->dev;
	/* T6040's external DCPs come back after the wake: stopped as the internal one. */
	relink = external && relink_ext;
	v27_ext = relink && dcp->fw_compat == DCP_FIRMWARE_V_27_0;
	bound_d572 = relink_ext && !v27_ext;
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
	if (bound_d572) {
		/* The firmware may send its D572(0) as early as during the drain. */
		reinit_completion(&dcp->s2r_dart_done);
		WRITE_ONCE(dcp->s2r_active, true);
	}
	dcp_drain_for_sleep_opts(dcp, !dpms);
	if (relink)
		dcp_ext_link_down(dcp);
	cancel_delayed_work_sync(&dcp->swap_watchdog_wq);
	if (!external && dcp->fw_compat == DCP_FIRMWARE_V_27_0)
		iomfb_edr_wind_down_v27(dcp);
	iomfb_pause_presentation(dcp, true);
	iomfb_queue_settle(dcp, msecs_to_jiffies(500));
	if (v27_ext)
		dcp_s2r_ext_quiesce_endpoints(dcp);
	dcp_s2r_find_darts(dcp);
	if (!external || relink) {
		/* The internal pipe's DARTs only: the external ones' come back with the restart. */
		if (dcp->s2r_disp_dart && !external)
			apple_dart_display_keep(dcp->s2r_disp_dart, DCP_S2R_DISP_STREAMS, true);
		if (dcp->s2r_dcp_dart && !external)
			apple_dart_display_keep(dcp->s2r_dcp_dart, DCP_S2R_DCP_STREAMS, true);
		keep_set = !external;
		/* A T6041 external one's too: they are locked as well (dcp_t6041_ext_keeps()). */
		if (relink && dcp_t6041_ext_keeps(dcp)) {
			if (dcp->s2r_disp_dart)
				apple_dart_display_keep(dcp->s2r_disp_dart,
							DCP_S2R_DISP_STREAMS, true);
			if (dcp->s2r_dcp_dart)
				apple_dart_display_keep(dcp->s2r_dcp_dart,
							DCP_S2R_DCP_STREAMS, true);
			keep_set = true;
		}
		if (v27_ext) {
			/*
			 * Firmware-27 external DCPs power the pipe off when HPD drops in
			 * dcp_ext_link_down(); only stop scanout explicitly if a mode is still
			 * active. Display DART streams stop after CPU halt below.
			 */
			if (READ_ONCE(dcp->mode_state.valid)) {
				_dcp_poweroff(dcp, false);
				powered_off = true;
			}
			if (iomfb_wait_channels_idle(dcp, 200)) {
				dev_err(dev, "display calls still in flight after link teardown\n");
				ret = -ETIMEDOUT;
				goto err_unwind;
			}
		} else {
			/*
			 * As linux#1477 dcp_t6041_s2r_stop: the pipe off through the firmware, then
			 * wait for its calls to settle. No av_service_disconnect: the firmware
			 * answered it with an unplug (HPD removed), and after the warm restart it
			 * refused every mode set with "HPD is 0 link_status is 0" (10 Nov). No
			 * display sleep transition after the power-off either.
			 */
			/*
			 * The firmware's D572(0) after the power-off says it is done with the
			 * display, and dcp_s2r_dart_power() turns the display DART's streams off
			 * right there, as macOS does. Turned off while the pipe still scanned out,
			 * they crashed the firmware (axi_rd_err, 11 Nov). Without D572(0) abort
			 * sleep instead of tearing down domains while scanning out.
			 */
			/*
			 * A DPMS off before the sleep (the desktop blanking on a lid close) already
			 * ran set_power_state(0), and its scanout stop was confirmed: its D572(0)
			 * came then, while s2r_active was clear, and a second set_power_state(0)
			 * gets none. Turn the display DART's streams off as that D572(0) would
			 * have; the pipe no longer scans out. T6040 bounds its D572 wait and turns
			 * the streams off without it, so it keeps its own path.
			 */
			if (!bound_d572 && READ_ONCE(dcp->pipe_off)) {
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
				unsigned long d572 = msecs_to_jiffies(bound_d572 ?
								      DCP_EXT_D572_MS :
								      DCP_S2R_D572_TIMEOUT_MS);

				WRITE_ONCE(dcp->s2r_dart_err, 0);
				if (!bound_d572) {
					reinit_completion(&dcp->s2r_dart_done);
					WRITE_ONCE(dcp->s2r_active, true);
				}
				if (dcp->fw_compat == DCP_FIRMWARE_V_27_0) {
					ret = iomfb_s2r_power_v27(dcp, false, true, false);
					if (ret) {
						dcp_s2r_dart_end(dcp);
						dev_err(dev, "no reply to set_power_state(0): %d\n",
							ret);
						goto err_unwind;
					}
					iomfb_edr_poweroff_v27(dcp);
				} else {
					_dcp_poweroff(dcp, false);
				}
				powered_off = true;
				if (bound_d572) {
					if (iomfb_wait_channels_idle(dcp, 200))
						dev_warn(dev,
							 "display calls still in flight after the power-off\n");
					/*
					 * An external one's system power state off before the
					 * sleep: the firmware takes the same call with state 1
					 * after the wake only after this one.
					 */
					if (relink &&
					    dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP &&
					    iomfb_system_power_v26_6_desktop(dcp, false))
						dev_warn(dev,
							 "system power state not off for the sleep\n");
				}
				if (!wait_for_completion_timeout(&dcp->s2r_dart_done, d572)) {
					dcp_s2r_dart_end(dcp);
					if (!bound_d572) {
						dev_err(dev, "no D572 after the power-off\n");
						ret = -ETIMEDOUT;
						goto err_unwind;
					}
					dev_dbg(dev, "no D572(0) %u ms after the power-off\n",
						DCP_EXT_D572_MS);
				}
				dcp_s2r_dart_end(dcp);
				ret = READ_ONCE(dcp->s2r_dart_err);
				if (ret) {
					dev_err(dev, "display DART stream off failed on D572: %d\n",
						ret);
					goto err_unwind;
				}
				/*
				 * T6040: turn the streams off whether or not D572(0) came. Its
				 * handler turns off only the layout's streams; an external DCP's
				 * are flushed as well, as that DCP goes dark below.
				 */
				if (bound_d572 && dcp->s2r_disp_dart) {
					apple_dart_display_streams(dcp->s2r_disp_dart,
								   DCP_S2R_DISP_STREAMS,
								   false, relink);
					streams_off = true;
				}
			}
			/* T6040: nothing may be in flight through them once their blocks go off. */
			if (bound_d572 && dcp->s2r_disp_dart) {
				ret = apple_dart_display_streams_idle(dcp->s2r_disp_dart,
								      DCP_S2R_DISP_STREAMS);
				if (ret) {
					dev_err(dev, "display DART not idle for the sleep: %d\n",
						ret);
					goto err_unwind;
				}
			}
			if (iomfb_wait_channels_idle(dcp, 200)) {
				dev_err(dev, "display calls still in flight after the power-off\n");
				ret = -ETIMEDOUT;
				goto err_unwind;
			}
		}
	}
	if (dcp->fw_compat == DCP_FIRMWARE_V_27_0) {
		if (!dcp->v27_methods || !dcp->v27_methods[dcpep_unnamed_500].tag[0]) {
			dev_err(dev, "no AP-link release tag in firmware 27 method table\n");
			ret = -EOPNOTSUPP;
			goto err_unwind;
		}
		ret = iomfb_s2r_500_v27(dcp);
	} else {
		ret = iomfb_s2r_500_v26_6_desktop(dcp);
	}
	if (ret) {
		dev_err(dev, "no reply to A500: %d\n", ret);
		goto err_unwind;
	}
	if (iomfb_wait_channels_idle(dcp, 100)) {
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
	if (external)
		dcp->t6041_ext_seen = true;
	/* T6040's external ones are restarted warm, as the internal one. */
	if (external && !relink) {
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
	if (!dpms) {
		WRITE_ONCE(dcp->crashed, true);
		WRITE_ONCE(dcp->ext_dead, true);
	}
	WRITE_ONCE(dcp->s2r_fw_down, true);
	ret = dcp_t6041_halt_cpu(dcp);
	if (ret) {
		dcp_s2r_put_darts(dcp);
		return ret;
	}
	/*
	 * External display DARTs go dark while their block is still on, for good but on T6040:
	 * the power word step forces the external display domains off and nothing raises
	 * them, but the framebuffers are mapped through all display DARTs, so every
	 * later unmap would flush a DART behind a dead block (11 Nov).
	 * Marked dark, the flush only publishes to memory.
	 */
	ret = 0;
	if (external && dcp->s2r_disp_dart) {
		ret = apple_dart_display_streams(dcp->s2r_disp_dart, DCP_S2R_DISP_STREAMS,
						 false, true);
		if (!ret && v27_ext)
			ret = apple_dart_display_streams_idle(dcp->s2r_disp_dart,
							      DCP_S2R_DISP_STREAMS);
	}
	if (!ret)
		ret = dcp_s2r_stop_streams(dcp);
	dcp_s2r_put_darts(dcp);
	if (ret) {
		dev_err(dev, "failed to stop DCP DART streams: %d\n", ret);
		return ret;
	}
	if (external) {
		dcp->t6041_ext_seen = true;
		dcp_pmc_forget(dcp);
	}

	return 0;

err_unwind:
	{
		int dart_ret = 0;

		if (keep_set) {
			if (dcp->s2r_disp_dart)
				apple_dart_display_keep(dcp->s2r_disp_dart,
							DCP_S2R_DISP_STREAMS, false);
			if (dcp->s2r_dcp_dart)
				apple_dart_display_keep(dcp->s2r_dcp_dart,
							DCP_S2R_DCP_STREAMS, false);
		}
		if (!external && (powered_off || streams_off) && dcp->s2r_disp_dart)
			dart_ret = apple_dart_display_streams(dcp->s2r_disp_dart,
							      DCP_S2R_DISP_STREAMS,
							      true, false);
		if (relink && (powered_off || streams_off) && dcp->s2r_disp_dart)
			apple_dart_display_streams(dcp->s2r_disp_dart, DCP_S2R_DISP_STREAMS,
						   true, false);
		dcp_s2r_put_darts(dcp);
		if (dart_ret) {
			dev_err(dev, "display DART restore after failed stop failed: %d\n",
				dart_ret);
			WRITE_ONCE(dcp->crashed, true);
			return ret;
		}
	}
	if (!external && powered_off)
		iomfb_opaque_x_restarted(dcp);
	iomfb_pause_presentation(dcp, false);
	if (idle_attempted) {
		int ap_ret = apple_rtkit_ap_power(dcp->rtk, true);

		if (ap_ret)
			dev_warn(dev, "AP on after failed stop: %d\n", ap_ret);
	}
	if (relink) {
		dcp->t6041_ext_seen = false;
		/* Its link was taken down above: up again as after a wake. */
		queue_work(system_dfl_wq, &dcp->ext_link_work);
	}
	if (!external && powered_off) {
		if (dcp_t6041_display_poweron(dcp) ||
		    (recommit && dcp_t6041_recommit_planes(dcp)))
			dev_err(dev, "display recovery after failed stop failed\n");
		else
			dcp_backlight_s2r_restore(dcp);
	}
	return ret;
}

static int dcp_t6041_stop_one(struct device *dev, void *data)
{
	return dcp_t6041_stop_dev(dev_get_drvdata(dev), *(bool *)data, true, false);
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
	if (chain->child_saved) {
		for (i = 3; i < chain->num_domains; i++)
			chain->child_saved[i - 3] = readl(chain->domains[i]);
		if (chain->is_main)
			pwr->child_valid = true;
		else
			chain->child_valid = true;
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
		dcp_pmc_set(dev_get_drvdata(dev), pwr->pmc_dcp, false);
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

struct dcp_wake_swap_mark {
	u32 started;
	int shown;
};

static void dcp_wake_swap_mark(struct apple_dcp *dcp, struct dcp_wake_swap_mark *mark)
{
	mark->started = READ_ONCE(dcp->started_swap_id);
	mark->shown = atomic_read(&dcp->shown_swaps);
}

/*
 * The plane-only commit after a wake lit the panel only if it started a swap of its own and
 * the firmware completed that very swap with shown set. A completion with shown clear, or a
 * shown one of an older swap, leaves the panel dark.
 */
static bool dcp_wake_swap_shown(struct apple_dcp *dcp, const struct dcp_wake_swap_mark *before,
				u32 *started)
{
	struct dcp_wake_swap_mark now;

	dcp_wake_swap_mark(dcp, &now);
	smp_rmb();	/* the count before the id: pairs with dcp_note_swap_complete() */
	*started = now.started;
	return now.started != before->started && now.shown != before->shown &&
	       READ_ONCE(dcp->shown_swap_id) == now.started;
}

/*
 * After a real wake: the internal DCP back, as linux#1477 does it for the M4 Pro
 * (t6040_disp_back, dcp_t6041_s2r_domains_on, dcp_t6041_s2r_resume, the warm restart and the
 * mode set of dcp_hib_recommit): DISP_SYS on, the retention pair (A := 0, B := 1), DISP_FE on,
 * the GAPF protection off, DISP_CPU on, its child domains as the stop found them, the PMC voter,
 * both DARTs' streams, the idled firmware restarted, the pipe powered and the mode set again.
 */
static int dcp_t6041_display_poweron(struct apple_dcp *dcp)
{
	ktime_t start = ktime_get();
	int ret;

	/*
	 * A pipe the firmware took down at start, with no display, stays down: no power-on, so no
	 * D575 to wait for, and no mode to set (the J575c's internal DCP, the sleep host).
	 */
	if (READ_ONCE(dcp->pipe_off_since_start))
		return 0;

	if (dcp->fw_compat == DCP_FIRMWARE_V_27_0) {
		WRITE_ONCE(dcp->pipe_off, false);
		WRITE_ONCE(dcp->afk_power_gen, dcp->afk_power_gen + 1);
		WRITE_ONCE(dcp->s2r_dart_err, 0);
		reinit_completion(&dcp->s2r_dart_done);
		WRITE_ONCE(dcp->s2r_active, true);
		ret = iomfb_s2r_power_v27(dcp, true, true, true);
		if (ret) {
			dcp_s2r_dart_end(dcp);
			dev_err(dcp->dev, "display power-on after the sleep failed (%d)\n", ret);
			return ret;
		}
		if (!wait_for_completion_timeout(&dcp->s2r_dart_done,
						 msecs_to_jiffies(DCP_S2R_D572_TIMEOUT_MS)))
			dev_warn(dcp->dev, "no D572 %lld ms after power-on\n",
				 ktime_ms_delta(ktime_get(), start));
		dcp_s2r_dart_end(dcp);
	} else {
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
	}
	if (iomfb_wait_channels_idle(dcp, 200)) {
		dev_err(dcp->dev, "display calls still in flight after D575\n");
		return -ETIMEDOUT;
	}
	return 0;
}

static int dcp_t6041_recommit_planes(struct apple_dcp *dcp)
{
	struct apple_crtc *acrtc = READ_ONCE(dcp->crtc);
	struct drm_modeset_acquire_ctx ctx;
	struct drm_atomic_commit *state;
	struct drm_crtc_state *cs;
	struct drm_crtc *crtc;
	bool modeset;
	int ret;

	if (!acrtc)
		return 0;
	crtc = &acrtc->base;
	DRM_MODESET_LOCK_ALL_BEGIN(crtc->dev, ctx, 0, ret);
	if (!crtc->state->active) {
		ret = 0;
		goto unlock;
	}
	/*
	 * The mode is the one the panel had before the sleep, and the warm restart brings the
	 * firmware back with it: hand it the planes alone first. Set the mode again only if
	 * that commit fails or the firmware does not show the swap it started.
	 */
	for (modeset = false; ; modeset = true) {
		struct dcp_wake_swap_mark mark;
		ktime_t t = ktime_get();
		bool shown;
		u32 swap;

		dcp_wake_swap_mark(dcp, &mark);

		state = drm_atomic_commit_alloc(crtc->dev);
		if (!state) {
			ret = -ENOMEM;
			goto unlock;
		}
		state->acquire_ctx = &ctx;
		cs = drm_atomic_get_crtc_state(state, crtc);
		if (IS_ERR(cs)) {
			ret = PTR_ERR(cs);
			drm_atomic_commit_put(state);
			goto unlock;
		}
		cs->mode_changed = modeset;
		ret = drm_atomic_add_affected_connectors(state, crtc);
		if (!ret)
			ret = drm_atomic_add_affected_planes(state, crtc);
		if (!ret)
			ret = drm_atomic_commit(state);
		drm_atomic_commit_put(state);
		if (ret == -EDEADLK)
			goto unlock;
		shown = dcp_wake_swap_shown(dcp, &mark, &swap);
		dev_dbg(dcp->dev, "wake commit %s the mode set: %d, swap %u %s, %lld ms\n",
			modeset ? "with" : "without", ret, swap, shown ? "shown" : "not shown",
			ktime_ms_delta(ktime_get(), t));
		if (modeset || (!ret && shown))
			break;
	}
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

	if (iomfb_wait_channels_idle(dcp, 200)) {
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

/*
 * Through a boot (hibernation .restore, dcp_t6041_hib_restore()): the boot loader started the
 * firmware anew, so it takes the new handshake after PM_POST_HIBERNATION instead of the
 * sleep's warm return.
 */
static void dcp_t6041_hib_handshake(struct apple_dcp *dcp)
{
	WRITE_ONCE(dcp->s2r_fw_down, false);
	iomfb_pause_presentation(dcp, false);
#ifdef CONFIG_HIBERNATION
	if (dcp_hib_can_restart(dcp) && !dcp_hib_drop_session(dcp, true))
		return;
#endif
	dev_err(dcp->dev, "hibernation restore: firmware started by the boot loader cannot be restarted: output stays off\n");
	WRITE_ONCE(dcp->crashed, true);
	WRITE_ONCE(dcp->ext_dead, true);
}

/*
 * The internal display back up: the domains and DARTs as after a sleep, then the firmware's warm
 * return, or (@cold, through a boot) the new handshake.
 */
static int dcp_t6041_start_internal_hw(struct apple_dcp *dcp, bool cold)
{
	struct device *dev = dcp->dev;
	struct dcp_t6041_power *pwr;
	const struct dcp_t6041_chain *main;
	void __iomem *rsys, *rfe, *rcpu, *gapf, *pmc;
	unsigned int i;
	u32 v, cur, to = 0;
	int ret, ps_ret;

	KUNIT_STATIC_STUB_REDIRECT(dcp_t6041_start_internal_hw, dcp, cold);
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
	dcp_t6041_internal_words = false;
	if (to)
		dev_warn(dev, "display child domains not on after the sleep: %#x\n", to);

	dcp_s2r_find_darts(dcp);
	if (dcp->s2r_disp_dart)
		apple_dart_display_restore(dcp->s2r_disp_dart);
	if (dcp->s2r_dcp_dart)
		apple_dart_display_restore(dcp->s2r_dcp_dart);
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
	iomfb_v27_idle_cache_reset(dcp);
	/* The restarted firmware has lost the opaque-X property. */
	iomfb_opaque_x_restarted(dcp);
	iomfb_edr_poweroff_v27(dcp);
	if (cold) {
		WRITE_ONCE(dcp_t6041_internal_down, false);
		dcp_t6041_hib_handshake(dcp);
		return 0;
	}
	ret = apple_rtkit_power_cycled_return(dcp->rtk,
					      dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL);
	if (ret) {
		dev_err(dev, "the firmware's warm restart after the sleep failed: %d\n", ret);
		WRITE_ONCE(dcp->crashed, true);
		return ret;
	}
	WRITE_ONCE(dcp->s2r_fw_down, false);
	WRITE_ONCE(dcp_t6041_internal_down, false);
	/*
	 * Before the mode set, not after it: the commit's swap is what hands the firmware the
	 * console's framebuffer, and fbcon draws into that memory without committing again. With
	 * presentation still paused the swap was dropped and the panel stayed black with everything
	 * else up (10 Nov).
	 */
	iomfb_pause_presentation(dcp, false);
	ret = dcp_t6041_display_poweron(dcp);
	if (ret)
		dev_err(dev, "display power-on after the sleep failed: %d\n", ret);
	/*
	 * Always restore backlight and boot power words once domains and RTKit warm restart
	 * succeeded, even if power-on timed out (e.g., wake with lid closed): leaving disp_cpu
	 * manual hangs the next display power-off.
	 */
	dcp_backlight_s2r_restore(dcp);
	ps_ret = dcp_t6041_boot_ps_io(dcp, true);
	return ret ?: ps_ret;
}

static int dcp_t6041_internal_start_how(struct apple_dcp *host, bool cold)
{
	int ret;

	lockdep_assert_held(&host->s2r_prewarm_lock);
	dcp_t6041_s2idle_down = false;
	if (!READ_ONCE(dcp_t6041_internal_down) && !READ_ONCE(host->s2r_fw_down)) {
		host->dpms_powered_off = false;
		return 0;
	}

	ret = dcp_t6041_start_internal_hw(host, cold);
	if (!ret || !READ_ONCE(dcp_t6041_internal_down))
		host->dpms_powered_off = false;
	return ret;
}

static int dcp_t6041_internal_start_locked(struct apple_dcp *host)
{
	return dcp_t6041_internal_start_how(host, false);
}

static bool dcp_t6041_internal_capable(struct apple_dcp *dcp)
{
	return dcp && dcp->sleep_host_stop &&
	       !dcp_s2r_capable(dcp) && dcp == READ_ONCE(dcp_t6041_host) &&
	       dcp->t6041_power.main_chain &&
	       (dcp->fw_compat != DCP_FIRMWARE_V_27_0 ||
		(dcp->v27_methods && dcp->v27_methods[dcpep_unnamed_500].tag[0]));
}

static int dcp_t6041_internal_stop_locked(struct apple_dcp *host, bool dpms)
{
	struct dcp_t6041_power *pwr = &host->t6041_power;
	int ret;

	lockdep_assert_held(&host->s2r_prewarm_lock);
	KUNIT_STATIC_STUB_REDIRECT(dcp_t6041_internal_stop_locked, host, dpms);
	if (READ_ONCE(dcp_t6041_internal_down) && dcp_t6041_internal_words)
		return 0;
	if (!pwr->main_chain)
		return -EINVAL;

	if (!READ_ONCE(dcp_t6041_internal_down)) {
		iomfb_v27_idle_cache_cancel(host);
		dcp_t6041_boot_ps_io(host, false);
		ret = dcp_t6041_stop_dev(host, false, false, dpms);
		if (ret) {
			if (READ_ONCE(host->s2r_fw_down)) {
				WRITE_ONCE(dcp_t6041_internal_down, true);
				if (dcp_t6041_internal_start_locked(host))
					dev_err(host->dev,
						"T6041 internal display unwind failed\n");
			}
			return ret;
		}
		WRITE_ONCE(dcp_t6041_internal_down, true);
	}

	if (!dcp_t6041_internal_words) {
		if (!pwr->main_chain)
			return -EINVAL;
		/*
		 * Keep the display DART dark while DISP0 is powered off so any
		 * framebuffer unmap avoids touching powered-off DART registers.
		 */
		dcp_s2r_find_darts(host);
		ret = host->s2r_disp_dart ?
		      apple_dart_power_dark(host->s2r_disp_dart, true) : 0;
		dcp_s2r_put_darts(host);
		if (ret) {
			if (dcp_t6041_internal_start_locked(host))
				dev_err(host->dev,
					"T6041 internal display unwind failed\n");
			return ret;
		}
		dcp_t6041_internal_words = true;
		ret = dcp_t6041_word_try(host->dev, pwr, pwr->main_chain);
		if (ret) {
			if (dcp_t6041_internal_start_locked(host))
				dev_err(host->dev,
					"T6041 internal display unwind failed\n");
			return ret;
		}
	}

	return 0;
}

/* @data: whether through a boot (bool *), as for dcp_t6041_start(). */
static int dcp_t6041_start_one(struct device *dev, void *data)
{
	bool cold = data && *(bool *)data;
	struct apple_dcp *dcp = dev_get_drvdata(dev);
	int ret, commit_ret = 0;

	if (!dcp || IS_ERR_OR_NULL(dcp->rtk) || !dcp->sleep_host_stop)
		return 0;

	scoped_guard(mutex, &dcp->s2r_prewarm_lock) {
		/* Through a boot the firmware is new: it takes the handshake even with DPMS off. */
		if (dcp->dpms_powered_off && !cold && !READ_ONCE(dcp->crashed)) {
			dcp_t6041_s2idle_down = false;
			dev_info(dev,
				 "T6041 S2R: panel off by DPMS before sleep, staying off\n");
			return 0;
		}
		ret = dcp_t6041_internal_start_how(dcp, cold);
	}
	if (cold)
		return ret;
	if (!ret) {
		commit_ret = dcp_t6041_recommit_planes(dcp);
		if (commit_ret)
			dev_err(dev, "mode set after the sleep failed: %d\n", commit_ret);
	}
	return ret ?: commit_ret;
}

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
	const struct of_device_id *match;
	struct device_node *np, *piodma, *fail_np = NULL;
	bool fail_on_dcp = false;
	int ret = 0;

	for_each_matching_node_and_match(np, of_match, &match) {
		const struct apple_dcp_hw_data *hw = match->data;

		if (!hw || !hw->external_processor || !of_device_is_available(np))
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
	for_each_matching_node_and_match(np, of_match, &match) {
		const struct apple_dcp_hw_data *hw = match->data;

		if (!hw || !hw->external_processor || !of_device_is_available(np))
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

/* A power word to manual target on, as dcp_t6041_start_one() writes them; true once on. */
static bool dcp_ext_word_up(void __iomem *w)
{
	u32 v = readl(w) & ~(GENMASK(9, 8) | GENMASK(3, 0) | BIT(28)), cur;

	writel(v | 0xf, w);
	return !readl_poll_timeout(w, cur,
				   FIELD_GET(GENMASK(7, 4), cur) == 0xf && !(cur & BIT(11)),
				   50, 10000);
}

static int dcp_ext_domains_on(struct apple_dcp *host, struct apple_dcp *dcp,
			      struct dcp_t6041_chain *chain)
{
	struct device *dev = dcp->dev;
	unsigned int i;
	u32 cur, to = 0;

	if (!dcp_ext_word_up(chain->domains[0]))
		to |= BIT(0);
	writel(0, chain->pg_a);
	writel(1, chain->pg_b);
	if (!dcp_ext_word_up(chain->domains[1]))
		to |= BIT(1);
	writel(readl(chain->gapf) & ~BIT(4), chain->gapf);
	if (readl_poll_timeout(chain->gapf, cur, !(cur & BIT(4)), 10, 5000))
		dev_warn(dev, "GAPF bit 4 did not clear on %s\n", chain->name);
	if (!dcp_ext_word_up(chain->domains[2]))
		to |= BIT(2);
	for (i = 3; i < chain->num_domains && chain->child_valid; i++) {
		void __iomem *cw = chain->domains[i];
		u32 want = chain->child_saved[i - 3];

		if (!(want & 0xf) || (readl(cw) & 0xf0))
			continue;
		writel(want, cw);
		if (readl_poll_timeout(cw, cur, cur & 0xf0, 50, 2000))
			to |= BIT(8 + i - 3);
	}
	chain->child_valid = false;
	if (to) {
		dev_err(dev, "display domains not on (%#x): the output stays off\n",
			to);
		return -ETIMEDOUT;
	}
	dcp_pmc_set(dcp, host->t6041_power.pmc_dcp, true);
	return 0;
}

/*
 * T6040: an external DCP after the wake, as the internal one (dcp_t6041_start_one()): its
 * chain's domains in the same order (SYS, the retention pair, FE, the GAPF protection off, CPU,
 * its sub-domains as the stop found them, the PMC voter), its DARTs lit and their streams on,
 * the idled firmware restarted, then its link set up again as after any system sleep. A display
 * on it comes back through its hotplug. One that does not come back stays stopped, as before.
 */
static int dcp_ext_start_one(struct device *dev, void *data)
{
	bool cold = data && *(bool *)data;
	struct apple_dcp *dcp = dev_get_drvdata(dev);
	struct apple_dcp *host = READ_ONCE(dcp_t6041_host);
	struct dcp_t6041_chain *chain;
	struct device_node *piodma;
	int ret;

	if (!dcp || dcp == host || IS_ERR_OR_NULL(dcp->rtk) || !dcp->t6041_ext_seen ||
	    !READ_ONCE(dcp->s2r_fw_down))
		return 0;
	chain = dcp_ext_chain(host, dcp);
	if (!chain)
		return 0;

	if (dcp_ext_domains_on(host, dcp, chain))
		return 0;

	piodma = of_get_child_by_name(dev->of_node, "piodma");
	dcp_t6041_dart_dark(piodma, false);
	of_node_put(piodma);
	dcp_t6041_dart_dark(dev->of_node, false);
	dcp_s2r_find_darts(dcp);
	/* T6041: the words its locked DARTs had before the sleep (dcp_t6041_stop_one()). */
	if (!host->t6041_power.relink_ext) {
		if (dcp->s2r_disp_dart)
			apple_dart_display_keep(dcp->s2r_disp_dart, DCP_S2R_DISP_STREAMS, false);
		if (dcp->s2r_dcp_dart)
			apple_dart_display_keep(dcp->s2r_dcp_dart, DCP_S2R_DCP_STREAMS, false);
	}
	if (dcp->s2r_disp_dart)
		apple_dart_display_restore(dcp->s2r_disp_dart);
	if (dcp->s2r_dcp_dart)
		apple_dart_display_restore(dcp->s2r_dcp_dart);
	if (dcp->s2r_disp_dart)
		apple_dart_display_streams(dcp->s2r_disp_dart, DCP_S2R_DISP_STREAMS, true, false);
	if (dcp->s2r_dcp_dart)
		apple_dart_display_streams(dcp->s2r_dcp_dart, DCP_S2R_DCP_STREAMS, true, false);
	dcp_s2r_put_darts(dcp);

	WRITE_ONCE(dcp->crashed, false);
	WRITE_ONCE(dcp->ext_dead, false);
	if (cold) {
		dcp->t6041_ext_seen = false;
		dcp_t6041_hib_handshake(dcp);
		return 0;
	}
	ret = apple_rtkit_power_cycled_return(dcp->rtk,
					      dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL);
	if (ret) {
		dev_err(dev, "the firmware's warm restart after the sleep failed: %d\n", ret);
		WRITE_ONCE(dcp->crashed, true);
		WRITE_ONCE(dcp->ext_dead, true);
		WRITE_ONCE(dcp->ext_relinking, false);
		return 0;
	}
	WRITE_ONCE(dcp->s2r_fw_down, false);
	dcp->t6041_ext_seen = false;
	/* The restarted firmware has no mode and its pipe is off. */
	WRITE_ONCE(dcp->mode_state.valid, false);
	if (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP)
		dcp->desktop->ext_pipe_off = true;
	else if (dcp->fw_compat == DCP_FIRMWARE_V_27_0 && dcp->desktop_external)
		WRITE_ONCE(dcp->ext272_pipe_off, true);
	iomfb_pause_presentation(dcp, false);
	/* Its link takes a second or more: not in the resume. */
	queue_work(system_dfl_wq, &dcp->ext_link_work);
	return 0;
}

/* The most the converter's rails take to come up: probe's wait for them before the link. */
#define DCP_EXT_RAILS_MS	100

/*
 * The fixed HDMI output given back before the sleep (dcp_ext_link_down()): the converter's
 * rail on, its DP PHY set up from the start as probe does, then the converter up before the link
 * is requested: a sink behind it raises HPD once it is powered (dcp_ext_link_work()).
 */
static void dcp_fixed_phy_up(struct apple_dcp *dcp)
{
	ktime_t t = ktime_get();
	int ret, hpd;

	if (dcp->hdmi_pwren)
		gpiod_set_value_cansleep(dcp->hdmi_pwren, 1);
	if (dcp->dp2hdmi_pwren)
		gpiod_set_value_cansleep(dcp->dp2hdmi_pwren, 1);
	ret = phy_init(dcp->fixed_phy);
	if (!ret) {
		ret = phy_power_on(dcp->fixed_phy);
		if (ret)
			phy_exit(dcp->fixed_phy);
	}
	if (ret) {
		/*
		 * The PHY stays off (the unbind action must not power off a PHY that is not on),
		 * and so does the converter's rail. The +5 V rail stays on as the sleep left it
		 * (dcp_ext_link_down()): without it HPD stays low.
		 */
		dev_err(dcp->dev, "HDMI: DP PHY not powered again after the sleep: %d\n", ret);
		if (dcp->dp2hdmi_pwren)
			gpiod_set_value_cansleep(dcp->dp2hdmi_pwren, 0);
		return;
	}
	dcp->fixed_phy_off = false;
	/*
	 * Without an HPD line nothing reports the converter up: the same wait as probe's after
	 * the rails.
	 */
	if (!dcp->hdmi_hpd) {
		msleep(DCP_EXT_RAILS_MS);
		return;
	}
	/* A sink raises HPD once the converter is up; without one the whole wait. */
	ret = read_poll_timeout(gpiod_get_value_cansleep, hpd, hpd, 1000,
				DCP_EXT_RAILS_MS * USEC_PER_MSEC, false, dcp->hdmi_hpd);
	if (hpd < 0)
		dev_warn(dcp->dev, "HDMI: HPD not readable after the sleep: %d\n", hpd);
	else if (!ret)
		dev_dbg(dcp->dev, "HDMI: HPD %lld us after the rails\n",
			ktime_us_delta(ktime_get(), t));
}

static bool dcp_t6041_dp2hdmi_can_idle_off(struct apple_dcp *dcp, int hpd)
{
	return dcp_fixed_hdmi(dcp) && dcp->fixed_phy_off &&
	       dcp->dp2hdmi_pwren && dcp->hdmi_hpd_irq && hpd == 0;
}

static bool dcp_t6041_ext_idle_can_undo(int err, u32 ctrl, bool crashed)
{
	/* Only a non-IDLE IOP acknowledgment proves there is no idle in flight. */
	return err == APPLE_RTKIT_IDLE_RETAINED && !crashed &&
	       (ctrl & APPLE_DCP_COPROC_CPU_CONTROL_RUN);
}

/*
 * Unlike system sleep, an idle processor must wake on a cable edge. Leave
 * the HPD IRQ and +5 V supply alone. Never wait for an IRQ handler here:
 * the attach path takes ext_idle_lock to bring the processor back up.
 * Return 1 after a confirmed rollback, as dcp_v27_ext_idle_off() does.
 */
static int dcp_t6041_ext_idle_off(struct apple_dcp *dcp)
{
	struct apple_dcp *host = READ_ONCE(dcp_t6041_host);
	struct dcp_t6041_chain *chain = host ? dcp_ext_chain(host, dcp) : NULL;
	void __iomem *control = dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL;
	u32 status;
	int ret;

	lockdep_assert_held(&dcp->ext_idle_lock);
	if (!chain)
		return -ENODEV;

	/* As in dcp_t6041_stop_dev(), IDLE can be set without STOPPED. */
	ret = apple_rtkit_idle(dcp->rtk);
	if (ret) {
		bool crashed = READ_ONCE(dcp->crashed) || apple_rtkit_is_crashed(dcp->rtk);

		if (!dcp_t6041_ext_idle_can_undo(ret, readl(control), crashed))
			return ret;
		ret = apple_rtkit_ap_power(dcp->rtk, true);
		if (ret)
			return ret;
		if (READ_ONCE(dcp->crashed) || !apple_rtkit_is_running(dcp->rtk) ||
		    !(readl(control) & APPLE_DCP_COPROC_CPU_CONTROL_RUN))
			return -EIO;
		WRITE_ONCE(dcp->ext_idle_unsupported, true);
		dev_info(dcp->dev, "dcpext idle: firmware refused idle, leaving pipe on\n");
		return 1;
	}
	apple_rtkit_poll(dcp->rtk);
	ret = readl_poll_timeout(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_STATUS, status,
				 status & APPLE_DCP_COPROC_CPU_STATUS_IDLE, 100, 50000);
	if (ret)
		return ret;
	WRITE_ONCE(dcp->s2r_fw_down, true);
	ret = dcp_t6041_halt_cpu(dcp);
	if (ret)
		return ret;
	ret = apple_dart_display_streams(dcp->s2r_disp_dart, DCP_S2R_DISP_STREAMS,
					 false, true);
	if (ret)
		return ret;
	ret = apple_dart_display_streams_idle(dcp->s2r_disp_dart, DCP_S2R_DISP_STREAMS);
	if (ret)
		return ret;
	ret = dcp_s2r_stop_streams(dcp);
	if (ret)
		return ret;

	/* A partial power transition must never admit DART MMIO. */
	dcp->ext_idle_domains_off = true;
	dcp->ext_idle_power = DCP_EXT_POWER_UNCERTAIN;
	ret = dcp_t6041_word_try(host->dev, &host->t6041_power, chain);
	if (ret)
		return ret;
	dcp->ext_idle_power = DCP_EXT_POWER_OFF;
	dcp_pmc_set(dcp, host->t6041_power.pmc_dcp, false);

	if (dcp_fixed_hdmi(dcp) && !dcp->fixed_phy_off && !phy_power_off(dcp->fixed_phy)) {
		phy_exit(dcp->fixed_phy);
		dcp->fixed_phy_off = true;
		if (dcp_t6041_dp2hdmi_can_idle_off(dcp, gpiod_get_value_cansleep(dcp->hdmi_hpd)))
			gpiod_set_value_cansleep(dcp->dp2hdmi_pwren, 0);
	}
	return 0;
}

/* Attach needs the firmware synchronously. It selects its own route afterwards. */
static int dcp_t6041_ext_idle_wake(struct apple_dcp *dcp)
{
	struct apple_dcp *host = READ_ONCE(dcp_t6041_host);
	struct dcp_t6041_chain *chain = host ? dcp_ext_chain(host, dcp) : NULL;
	int ret;

	lockdep_assert_held(&dcp->ext_idle_lock);
	if (!chain || !dcp->s2r_disp_dart || !dcp->s2r_dcp_dart)
		return -ENODEV;
	dcp->ext_idle_power = DCP_EXT_POWER_UNCERTAIN;
	ret = dcp_ext_domains_on(host, dcp, chain);
	if (ret)
		return ret;
	dcp->ext_idle_power = DCP_EXT_POWER_ON;
	dcp->ext_idle_domains_off = false;

	/* Restore the locked translations before reopening either stream. */
	ret = apple_dart_display_keep(dcp->s2r_disp_dart, DCP_S2R_DISP_STREAMS, false);
	if (ret < 0)
		return ret;
	ret = apple_dart_display_keep(dcp->s2r_dcp_dart, DCP_S2R_DCP_STREAMS, false);
	if (ret < 0)
		return ret;
	ret = apple_dart_display_streams(dcp->s2r_disp_dart, DCP_S2R_DISP_STREAMS,
					 true, false);
	if (ret)
		return ret;
	ret = apple_dart_display_streams(dcp->s2r_dcp_dart, DCP_S2R_DCP_STREAMS,
					 true, false);
	if (ret)
		return ret;

	ret = apple_rtkit_power_cycled_return(dcp->rtk,
					      dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL);
	if (ret)
		return ret;
	WRITE_ONCE(dcp->mode_state.valid, false);
	WRITE_ONCE(dcp->ext272_pipe_off, true);
	if (dcp->fixed_phy_off) {
		dcp_fixed_phy_up(dcp);
		if (dcp->fixed_phy_off)
			return -EIO;
	}
	return 0;
}

/*
 * An external DCP's firmware back after a T6040 S2R: the system power state on again
 * after a wake (the controller is off until then), then the link as after the
 * firmware start at bind (dcp_wait_ready()): a Type-C cable or the HDMI port's HPD connects it
 * again, and the HPD interrupt is on again. The next sleep's stop waits for this.
 */
static void dcp_ext_link_work(struct work_struct *work)
{
	struct apple_dcp *dcp = container_of(work, struct apple_dcp, ext_link_work);
	bool plug;
	int ret;

	if (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP) {
		ret = iomfb_system_power_v26_6_desktop(dcp, true);
		if (ret)
			dev_warn(dcp->dev, "system power state not on after the sleep: %d\n", ret);
	}
	/*
	 * A display is back once the firmware reports it plugged (dcpep_cb_hotplug()), which
	 * comes seconds after its link is requested: a mode set before that leaves the pipe off
	 * ("Modeset done, but pipe not enabled") and fails. Set before the link is requested, so
	 * that the plug cannot come first.
	 */
	plug = dcp_is_typec_output(dcp) && READ_ONCE(dcp->typec_cable_connected);
	WRITE_ONCE(dcp->ext_plug_wait, plug);
	dcp_enable_typec_work(dcp);
	if (dcp->fixed_phy_off)
		dcp_fixed_phy_up(dcp);
	/* The HDMI port: a sink behind the converter, which its HPD shows once powered. */
	if (!plug && dcp_fixed_hdmi(dcp) && !READ_ONCE(dcp->hdmi_yielded) &&
	    gpiod_get_value_cansleep(dcp->hdmi_hpd) > 0) {
		plug = true;
		WRITE_ONCE(dcp->ext_plug_wait, true);
	}
	dcp_enable_dp2hdmi_hpd(dcp);
	if (dcp->avep)
		av_service_connect(dcp);
	if (plug && READ_ONCE(dcp->ext_plug_wait)) {
		mod_delayed_work(system_dfl_wq, &dcp->ext_plug_wq,
				 msecs_to_jiffies(DCP_S2R_PLUG_MS));
		return;
	}
	WRITE_ONCE(dcp->ext_relinking, false);
}

/*
 * The firmware reported the display plugged after the restart (plug), or never did
 * within DCP_S2R_PLUG_MS: either way the link work is through, and the hotplug worker applies
 * the CRTC state that DRM kept active, or the compositor learns that the display is gone.
 */
void dcp_ext_plug_done(struct apple_dcp *dcp, bool plug)
{
	if (!xchg(&dcp->ext_plug_wait, false))
		return;
	if (!plug)
		dev_info(dcp->dev, "display not reported back after the sleep\n");
	WRITE_ONCE(dcp->ext_relinking, false);
	/*
	 * The hotplug the plug itself queues may run first and skip this output while it is
	 * relinking, and an unchanged connector queues none: queue one now.
	 */
	if (dcp->connector)
		dcp_queue_hotplug(dcp->connector);
}

static void dcp_ext_plug_work(struct work_struct *work)
{
	struct apple_dcp *dcp = container_of(to_delayed_work(work), struct apple_dcp,
					     ext_plug_wq);

	dcp_ext_plug_done(dcp, false);
}

enum dcp_t6041_step { DCP_S2R_FW_STOP, DCP_S2R_WORDS_DOWN, DCP_S2R_START };

/*
 * The display back up after dcp_t6041_s2r_all(false): the domains and DARTs as after a sleep,
 * then the firmware's warm return, or (@cold, through a boot) the new handshake.
 */
static int dcp_t6041_start(bool cold)
{
	struct apple_dcp *host = READ_ONCE(dcp_t6041_host);
	int ret;

	if (!host)
		return -ENODEV;
	if (!READ_ONCE(dcp_t6041_down))
		return 0;
	WRITE_ONCE(dcp_t6041_down, false);
	dcp_t6041_words = false;
	ret = driver_for_each_device(&apple_platform_driver.driver, NULL, &cold,
				     dcp_t6041_start_one);
	/*
	 * The external DCPs once the internal display runs again: on T6040 all of them,
	 * on T6041 those whose chain names them (dcp_ext_chain()).
	 */
	if (!ret)
		ret = driver_for_each_device(&apple_platform_driver.driver, NULL, &cold,
					     dcp_ext_start_one);
	return ret;
}

static int dcp_t6041_ext_idle_prepare_one(struct device *dev, void *data)
{
	struct apple_dcp *dcp = dev_get_drvdata(dev);

	if (!dcp || !dcp->t6041_ext_idle)
		return 0;
	return dcp_ext_idle_suspend(dcp);
}

/* Each step once per sleep. */
static int dcp_t6041_s2r_step(enum dcp_t6041_step step)
{
	struct apple_dcp *host = READ_ONCE(dcp_t6041_host);
	bool external = true;
	unsigned int i;
	int ret;

	if (!host)
		return -ENODEV;

	if (step == DCP_S2R_START)
		return dcp_t6041_start(false);
	if (step == DCP_S2R_WORDS_DOWN) {
		if (dcp_t6041_words || !READ_ONCE(dcp_t6041_down))
			return 0;
		ret = dcp_t6041_ext_darts_dark();
		if (ret)
			return ret;
		dcp_t6041_words = true;
		for (i = 0; i < host->t6041_power.num_chains; i++) {
			struct dcp_t6041_chain *chain = &host->t6041_power.chains[i];

			if (chain->is_main) {
				bool words_down;

				scoped_guard(mutex, &host->s2r_prewarm_lock) {
					words_down = dcp_t6041_internal_words;
					if (!words_down)
						dcp_t6041_internal_words = true;
				}
				if (words_down) {
					dcp_pmc_set(host, host->t6041_power.pmc_dcp, false);
					continue;
				}
			}
			ret = dcp_t6041_word_try(host->dev, &host->t6041_power, chain);
			if (ret)
				return ret;
		}
		return 0;
	}
	if (READ_ONCE(dcp_t6041_down))
		return 0;
	/*
	 * Host stop runs before platform suspend. Wake every pipe before
	 * touching the first one, including on the hibernation freeze path.
	 */
	if (t6041_ext_idle) {
		ret = driver_for_each_device(&apple_platform_driver.driver, NULL, NULL,
					     dcp_t6041_ext_idle_prepare_one);
		if (ret)
			return ret;
	}
	dcp_t6041_boot_ps_io(host, false);
	ret = driver_for_each_device(&apple_platform_driver.driver, NULL, &external,
				     dcp_t6041_stop_one);
	if (ret)
		return ret;
	{
		bool internal_down;

		scoped_guard(mutex, &host->s2r_prewarm_lock) {
			internal_down = READ_ONCE(dcp_t6041_internal_down);
			if (!internal_down)
				host->dpms_powered_off = false;
		}
		if (!internal_down) {
			external = false;
			ret = driver_for_each_device(&apple_platform_driver.driver, NULL, &external,
						     dcp_t6041_stop_one);
			if (ret) {
				if (READ_ONCE(host->s2r_fw_down)) {
					WRITE_ONCE(dcp_t6041_internal_down, true);
					WRITE_ONCE(dcp_t6041_down, true);
				}
				return ret;
			}
			WRITE_ONCE(dcp_t6041_internal_down, true);
		}
	}
	WRITE_ONCE(dcp_t6041_down, true);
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
	if (READ_ONCE(dcp_t6041_down))
		return 0;
	ret = dcp_t6041_s2r_step(DCP_S2R_FW_STOP);
	if (ret) {
		if (READ_ONCE(dcp_t6041_down) && dcp_t6041_s2r_step(DCP_S2R_START))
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

#ifdef CONFIG_HIBERNATION
/* A display complex that hibernation takes down with the sleep's stop (from the DT). */
static bool dcp_t6041_hib_capable(void)
{
	return READ_ONCE(dcp_sleep_host_stop);
}

/*
 * Hibernation .restore of a display complex that .freeze took down (dcp_t6041_s2r_all()):
 * from the loading kernel, whose .freeze stopped it the same way, the sleep's warm return;
 * through a boot (pm_hibernate_restored_cold() not 0), the new handshake.
 */
void dcp_t6041_hib_restore(void)
{
	if (pm_hibernate_restored_cold())
		dcp_t6041_start(true);
	else
		dcp_t6041_s2r_all(true);
}
#endif

/*
 * T6041 suspend-to-idle: stop only the internal DCP and lower DISP0's power
 * words, leaving external DCPs untouched on their normal s2idle suspend path.
 */
int dcp_t6041_s2idle(bool start)
{
	struct apple_dcp *host;
	int ret;

	if (!READ_ONCE(dcp_sleep_host_stop))
		return 0;
	host = READ_ONCE(dcp_t6041_host);
	if (!host)
		return 0;

	guard(mutex)(&host->s2r_prewarm_lock);
	if (start) {
		if (!dcp_t6041_s2idle_down ||
		    (host->dpms_powered_off && !READ_ONCE(host->crashed))) {
			dcp_t6041_s2idle_down = false;
			return 0;
		}
		dcp_t6041_s2idle_down = false;
		return dcp_t6041_internal_start_locked(host);
	}
	if (!dcp_t6041_internal_capable(host) || READ_ONCE(dcp_t6041_down))
		return 0;
	if (READ_ONCE(dcp_t6041_internal_down) && dcp_t6041_internal_words) {
		if (READ_ONCE(host->crashed))
			dcp_t6041_s2idle_down = true;
		return 0;
	}
	ret = dcp_t6041_internal_stop_locked(host, false);
	if (!ret) {
		host->dpms_powered_off = false;
		dcp_t6041_s2idle_down = true;
	}
	return ret;
}

#ifdef CONFIG_HIBERNATION
/* Ahead of the per-DCP notifiers (priority -5). */
static int dcp_hib_global_notify(struct notifier_block *nb, unsigned long action,
				 void *unused)
{
	switch (action) {
	case PM_HIBERNATION_PREPARE:
	case PM_RESTORE_PREPARE:
		WRITE_ONCE(dcp_hib_in_progress, true);
		break;
	case PM_POST_HIBERNATION:
	case PM_POST_RESTORE:
		WRITE_ONCE(dcp_hib_in_progress, false);
		break;
	}
	return NOTIFY_DONE;
}

static struct notifier_block dcp_hib_global_nb = {
	.notifier_call = dcp_hib_global_notify,
	.priority = 10,
};
#endif

int __init dcp_register(void)
{
	int ret = dcp_panel_led_register();

	if (ret)
		return ret;
#ifdef CONFIG_HIBERNATION
	ret = register_pm_notifier(&dcp_hib_global_nb);
	if (ret) {
		dcp_panel_led_unregister();
		return ret;
	}
#endif
	ret = platform_driver_register(&apple_platform_driver);
	if (ret) {
#ifdef CONFIG_HIBERNATION
		unregister_pm_notifier(&dcp_hib_global_nb);
#endif
		dcp_panel_led_unregister();
	}
	return ret;
}

void dcp_unregister(void)
{
	platform_driver_unregister(&apple_platform_driver);
	dcp_panel_led_unregister();
	t8152_typec_unregister();

#ifdef CONFIG_HIBERNATION
	unregister_pm_notifier(&dcp_hib_global_nb);
#endif
}

#if IS_ENABLED(CONFIG_DRM_APPLE_DISPLAY_KUNIT_TEST)
#include "dcp_external_audio_test.c"
#include "dcp_handoff_test.c"
#include "dcp_pmp_test.c"
#include "dcp_t6041_wake_test.c"
#include "dcp-firmware-test.c"
#include "dcp_s2r_test.c"
#include "dcp_s2r_pmc_test.c"
#endif
