// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * TEST: a T6030 external display processor (dcpext0, dcpext1) on the 27.2 (26B123) image,
 * idle-only, for the J516s sleep engine's twelve DISPEXT group gate acknowledgements. Admitted
 * only by the display gate's apple_t6030_display.dcpext_272_idle=1 (the node then carries
 * apple,t6030-dcpext-272-idle): no DRM pipe, no display DART, no Type-C routes.
 *
 * At probe, once the PMP has acknowledged the processor's DISPEXT request: the boot loader's
 * memory handoff verified, RTKit woken (or booted, if iBoot left RUN clear), IOMFB's shared
 * memory set, and the system endpoint and the service endpoints macOS runs (0x21-0x2b, 0x31)
 * started, their reports consumed. Nothing else is sent until the sleep.
 *
 * At a system sleep's suspend, as macOS 27.2 stops each external processor on J516s (the t5
 * trace and three entry captures): A539, A534 with the sleep's arguments (its nested D300
 * callback answered on the way), A115, A550; the channels drained, 0x31 then 0x2b down to 0x20;
 * RTKit idle (AP then IOP idle, both acknowledged); RX off; RUN cleared twice; the firmware
 * DART held; the CPU's retention word set and the CPU, FE and SYS lowered. Its resume undoes
 * it: SYS, FE and CPU up, the DART back, the firmware restarted warm, as after a
 * pm_test=devices suspend. The twelve gate words are logged before the calls, after the idle
 * acknowledgements, after the teardown and after the resume (the sleep driver logs them at the
 * commit with apple_sleep.dispext_gates=1). A failure never refuses the sleep: from the first
 * failed call the firmware is stopped cold, and its transport is reset before the restart.
 */
#if IS_ENABLED(CONFIG_APPLE_SOC_SLEEP)

static bool ext272_stop = true;
module_param(ext272_stop, bool, 0644);
MODULE_PARM_DESC(ext272_stop, "TEST: T6030 27.2 dcpext idle-only: stop its firmware at system sleep (default Y; N leaves it running)");
static bool ext272_rpcs = true;
module_param(ext272_rpcs, bool, 0644);
MODULE_PARM_DESC(ext272_rpcs, "TEST: T6030 27.2 dcpext idle stop: macOS's A539, A534, A115 and A550 before the idle (default Y)");
/*
 * TEST (PLAN 3.60): the 27.2 external firmware maps display window 5 and asks for its realtime
 * bandwidth slot (D003) at start. macOS 27.2 on J516s gives it the ADT's dispextN reg[5], the
 * PMP report block at 0x3503c0000 (0x1000), and the slot 0x3503d0990 (dcpext0) / 0x3503d0998
 * (dcpext1), offset 0x10990 / 0x10998 into it (PLAN 29.22). Without them the firmware logs
 * "Couldn't map PMP Scratch registers" and skips its bandwidth setup.
 */
#define EXT272_WIN5		5
#define EXT272_WIN5_PA		0x3503c0000ULL
#define EXT272_WIN5_SIZE	0x1000
#define EXT272_SLOT_OFFSET	0x10990
static bool ext272_win5;
module_param(ext272_win5, bool, 0444);
MODULE_PARM_DESC(ext272_win5, "TEST: T6030 27.2 dcpext idle-only: display window 5 and the D003 slot as macOS gives them (default N)");
static bool ext272_power_off = true;
module_param(ext272_power_off, bool, 0644);
MODULE_PARM_DESC(ext272_power_off, "TEST: T6030 27.2 dcpext idle stop: the firmware DART held and CPU, FE and SYS lowered after RUN off (default Y)");

#define EXT272_GATES		12
#define EXT272_GATE_BIT		BIT(30)
#define EXT272_PMP_BOOT_MS	10000
#define EXT272_PMP_WAKE_MS	3000
#define EXT272_HOLD_MS		12
#define EXT272_POWER_US		50000
#define EXT272_RTKIT_RETRIES	3
#define EXT272_PLUG_MS		10000

enum { EXT272_CPU, EXT272_FE, EXT272_SYS, EXT272_NPS };

struct dcp_ext272 {
	/* ext272_win5: display window 5 (the PMP report block) */
	struct resource win5;
	/* The dispext-power window: optional gate words and CPU retention words */
	void __iomem *gates;
	u32 gate_off[EXT272_GATES];
	u32 ret_ff;
	u32 ret_mem;
	bool fe_first;
	bool has_ret_mem;
	bool has_gates;
	/* CPU, FE and SYS: their nodes (the processor's power-domains chain) and words */
	struct device_node *np[EXT272_NPS];
	void __iomem *ps[EXT272_NPS];
	u32 min[EXT272_NPS];
	bool min_saved;
	struct apple_dart_v27_cycle *dart;
	struct apple_dart_v27_cycle *disp_dart;
	/* Started at probe/bind; stopped (RUN off) by a suspend; its domains lowered by it */
	bool running, stopped, powered_off;
	/* Kept stopped through a dark wake; restarted on the next resume or sleep end */
	bool dark_held;
	/* Stopped without its idle: its transport is reset before it runs again */
	bool cold;
	/* Sleep RPCs (A534/A550) ran at suspend: send wake counterpart after restart */
	bool rpcs_sent;
	ktime_t off_at;
	char steps[256];
	unsigned int steps_len;
	ktime_t steps_start;
};

static const u8 dcp_ext272_service_eps[] = {
	0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27, 0x28, 0x29, 0x2a, 0x2b, 0x31,
};

static int dcp_ext272_step(struct dcp_ext272 *x, const char *what, int ret)
{
	if (x->steps_len < sizeof(x->steps) - 1)
		x->steps_len += scnprintf(x->steps + x->steps_len,
					  sizeof(x->steps) - x->steps_len, " %s %d@%lld", what,
					  ret, ktime_ms_delta(ktime_get(), x->steps_start));
	return ret;
}

/* The twelve DISPEXT group gate words, in the sleep engine's order, and their bit 30 */
static void dcp_ext272_gates_log(struct apple_dcp *dcp, const char *when)
{
	struct dcp_ext272 *x = dcp->ext272;
	u32 v[EXT272_GATES];
	unsigned int i, bit30 = 0;

	if (!x->has_gates)
		return;
	for (i = 0; i < EXT272_GATES; i++) {
		v[i] = readl(x->gates + x->gate_off[i]);
		if (v[i] & EXT272_GATE_BIT)
			bit30 |= BIT(i);
	}
	dev_info(dcp->dev, "ext272 gates %s: bit30 %#05x; ext1 %08x %08x %08x %08x %08x %08x ext0 %08x %08x %08x %08x %08x %08x\n",
		 when, bit30, v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8], v[9], v[10],
		 v[11]);
}

static void dcp_ext272_put_nodes(void *data)
{
	struct dcp_ext272 *x = data;
	unsigned int i;

	for (i = 0; i < EXT272_NPS; i++)
		of_node_put(x->np[i]);
}

/*
 * PMGR sits on T6030's nonposted bus: a posted write there resets the SoC. Map as the bus asks
 * (of_address_to_resource() flags it), as devm_ioremap_resource() would.
 */
static void dcp_ext272_iounmap(void *addr)
{
	iounmap((void __iomem *)addr);
}

static void __iomem *dcp_ext272_ioremap(struct device *dev, const struct resource *res,
					resource_size_t start, resource_size_t size)
{
	void __iomem *p;

	if (!(res->flags & IORESOURCE_MEM_NONPOSTED))
		return devm_ioremap(dev, start, size);
	/* Not requested: PMGR's driver owns these ranges. */
	p = ioremap_np(start, size);
	if (p && devm_add_action_or_reset(dev, dcp_ext272_iounmap, (void __force *)p))
		return NULL;
	return p;
}

/*
 * The CPU's, FE's and SYS's words, from the processor's power-domains chain as the display
 * gate checked it, each a word the sleep driver knows (apple_sleep_domain_set()); and the
 * dispext-power window (apple,ext-idle-power = <&window retention-offset>).
 */
static int dcp_ext272_map(struct apple_dcp *dcp, struct dcp_ext272 *x)
{
	struct device *dev = dcp->dev;
	struct device_node *from = dev->of_node, *pmgr;
	struct of_phandle_args win;
	struct resource res;
	unsigned int i;
	u32 off;
	int ret;

	ret = devm_add_action_or_reset(dev, dcp_ext272_put_nodes, x);
	if (ret)
		return ret;
	for (i = 0; i < EXT272_NPS; i++) {
		x->np[i] = of_parse_phandle(from, "power-domains", 0);
		from = x->np[i];
		if (!x->np[i] || of_property_read_u32(x->np[i], "reg", &off))
			return -ENODEV;
		/* -ENODEV: the sleep driver has not probed yet; -EOPNOTSUPP: no deep sleep. */
		ret = apple_sleep_domain_check(x->np[i]);
		if (ret)
			return ret == -ENODEV ? -EPROBE_DEFER : ret;
		pmgr = of_get_parent(x->np[i]);
		ret = pmgr ? of_address_to_resource(pmgr, 0, &res) : -ENODEV;
		of_node_put(pmgr);
		if (ret || off % 4 || off + 4 > resource_size(&res))
			return -EINVAL;
		x->ps[i] = dcp_ext272_ioremap(dev, &res, res.start + off, 4);
		if (!x->ps[i])
			return -ENOMEM;
	}

	x->fe_first = of_device_is_compatible(dev->of_node, "apple,t6031-dcpext") ||
		      of_device_is_compatible(dev->of_node, "apple,t6034-dcpext");
	if (x->fe_first) {
		ret = of_parse_phandle_with_fixed_args(dev->of_node, "apple,ext-idle-power",
						       2, 0, &win);
		if (!ret) {
			x->ret_ff = win.args[0];
			x->ret_mem = win.args[1];
			x->has_ret_mem = true;
		}
	} else {
		ret = of_parse_phandle_with_fixed_args(dev->of_node, "apple,ext-idle-power",
						       1, 0, &win);
		if (!ret)
			x->ret_ff = win.args[0];
	}
	if (ret)
		return ret;
	ret = of_address_to_resource(win.np, 0, &res);
	if (!ret && (x->ret_ff % 4 || x->ret_ff + 4 > resource_size(&res) ||
		     (x->has_ret_mem &&
		      (x->ret_mem % 4 || x->ret_mem + 4 > resource_size(&res)))))
		ret = -EINVAL;
	if (!ret) {
		if (of_property_present(win.np, "apple,gate-words")) {
			if (of_property_read_u32_array(win.np, "apple,gate-words",
						       x->gate_off, EXT272_GATES))
				ret = -EINVAL;
			else
				x->has_gates = true;
		} else if (!x->fe_first) {
			ret = -EINVAL;
		}
	}
	for (i = 0; !ret && x->has_gates && i < EXT272_GATES; i++)
		if (x->gate_off[i] % 4 || x->gate_off[i] + 4 > resource_size(&res))
			ret = -EINVAL;
	of_node_put(win.np);
	if (ret)
		return ret;
	x->gates = dcp_ext272_ioremap(dev, &res, res.start, resource_size(&res));
	return x->gates ? 0 : -ENOMEM;
}

/* The PMP's acknowledgment of this processor's DISPEXT request (apple,pmp-report) */
static int dcp_ext272_pmp(struct apple_dcp *dcp, unsigned int ms)
{
	struct device_node *entry = of_parse_phandle(dcp->dev->of_node, "apple,pmp-report", 0);
	unsigned long deadline = jiffies + msecs_to_jiffies(ms);
	int ret;

	if (!entry)
		return -ENODEV;
	for (;;) {
		ret = dcp_ext_pmp_wait_ready(entry, msecs_to_jiffies(ms));
		/* -EIO: the PMP runs, but has not acknowledged the request yet. */
		if (ret != -EIO || time_after(jiffies, deadline))
			break;
		msleep(20);
	}
	of_node_put(entry);
	return ret;
}

/* The system endpoint and the service endpoints macOS runs, reports consumed */
static void dcp_ext272_services_start(struct apple_dcp *dcp)
{
	struct apple_dcp_afkep *ep;
	unsigned int i, started = 0;
	int ret;

	if (apple_rtkit_has_endpoint(dcp->rtk, SYSTEM_ENDPOINT)) {
		ret = systemep_init(dcp);
		if (ret)
			dev_warn(dcp->dev, "ext272: system endpoint not started: %d\n", ret);
	}
	for (i = 0; i < ARRAY_SIZE(dcp_ext272_service_eps); i++) {
		u8 id = dcp_ext272_service_eps[i];

		if (!apple_rtkit_has_endpoint(dcp->rtk, id) ||
		    apple_rtkit_endpoint_started(dcp->rtk, id))
			continue;
		ep = afk_init(dcp, id, dcp_v27_early_any_service);
		if (IS_ERR(ep)) {
			dev_warn(dcp->dev, "ext272: service endpoint %#x not set up: %ld\n", id,
				 PTR_ERR(ep));
			continue;
		}
		ep->unmatched_ops = dcp_v27_early_any_service;
		/* Routed before the first message can come (dcp_afkep()). */
		WRITE_ONCE(dcp->v27_early_svc_ep[id - 0x20], ep);
		ret = afk_start(ep);
		if (ret) {
			dev_warn(dcp->dev, "ext272: service endpoint %#x not started: %d\n", id, ret);
			continue;
		}
		started++;
	}
	dev_info(dcp->dev, "ext272: %u service endpoints started\n", started);
}

/* What the endpoints received, consumed: 0x31, then 0x2b down to 0x20, as macOS drains them */
static void dcp_ext272_drain(struct apple_dcp *dcp)
{
	struct apple_dcp_afkep *ep;
	unsigned int i;

	apple_rtkit_flush_rx(dcp->rtk);
	for (i = ARRAY_SIZE(dcp->v27_early_svc_ep); i-- > 0;) {
		ep = READ_ONCE(dcp->v27_early_svc_ep[i]);
		if (ep)
			flush_workqueue(ep->wq);
	}
	if (!IS_ERR_OR_NULL(dcp->systemep))
		flush_workqueue(dcp->systemep->wq);
	apple_rtkit_flush_rx(dcp->rtk);
}

/* Each started endpoint with every command answered within @ms, or the first that is not */
static unsigned int dcp_ext272_busy(struct apple_dcp *dcp, unsigned int ms)
{
	ktime_t deadline = ktime_add_ms(ktime_get(), ms);
	struct apple_dcp_afkep *ep = NULL;
	unsigned int i;

	for (;;) {
		dcp_ext272_drain(dcp);
		ep = IS_ERR_OR_NULL(dcp->systemep) || afk_host_idle(dcp->systemep) ?
		     NULL : dcp->systemep;
		for (i = 0; !ep && i < ARRAY_SIZE(dcp->v27_early_svc_ep); i++) {
			ep = READ_ONCE(dcp->v27_early_svc_ep[i]);
			if (ep && afk_host_idle(ep))
				ep = NULL;
		}
		if (!ep)
			return 0;
		if (ktime_after(ktime_get(), deadline))
			return ep->endpoint;
		usleep_range(1000, 2000);
	}
}

/*
 * The CPU's retention word set, then the CPU, the FE and the SYS lowered, each read off before
 * the next, as macOS's tail (CPU 0x0f0400ff, +0x6c = 3, CPU 0x0f0403f0, FE and SYS 0x23f0). The
 * floor the PMGR's driver set (apple,min-state, from the display gate) is kept aside until the
 * power-on puts it back. Only with the firmware DART held.
 */
static int dcp_ext272_power_down(struct apple_dcp *dcp)
{
	struct dcp_ext272 *x = dcp->ext272;
	unsigned int i;
	u32 val;
	int ret;

	if (!dcp->s2r_dcp_dart || (!dcp->external && !dcp->s2r_disp_dart))
		dcp_s2r_find_darts(dcp);
	ret = apple_dart_v27_cycle_off(dcp->s2r_dcp_dart, dcp->dev, &x->dart);
	if (dcp_ext272_step(x, "dart", ret))
		return ret;
	if (!dcp->external && dcp->s2r_disp_dart) {
		ret = apple_dart_v27_cycle_off(dcp->s2r_disp_dart, dcp->dev, &x->disp_dart);
		if (dcp_ext272_step(x, "disp-dart", ret))
			return ret;
	}
	if (!x->min_saved) {
		for (i = 0; i < EXT272_NPS; i++)
			x->min[i] = readl(x->ps[i]) & DCP_PS_MIN;
		x->min_saved = true;
	}
	{
		unsigned int cpu_idx = x->fe_first ? 1 : EXT272_CPU;
		unsigned int lowered = 0, j;
		bool ret_gated = false;
		u32 now = 0;

		for (i = 0; !ret && i < EXT272_NPS; i++) {
			val = readl(x->ps[i]);
			if (val & (DCP_PS_AUTO_ENABLE | DCP_PS_MIN))
				writel(val & ~(DCP_PS_AUTO_ENABLE | DCP_PS_FLAGS | DCP_PS_MIN),
				       x->ps[i]);
			if (i == cpu_idx) {
				writel(DCP_RET_FF_GATED, x->gates + x->ret_ff);
				if (x->has_ret_mem)
					writel(DCP_RET_MEM_GATED, x->gates + x->ret_mem);
				ret_gated = true;
			}
			ret = apple_sleep_domain_set(x->np[i], false);
			if (!ret)
				lowered = i + 1;
		}
		x->off_at = ktime_get_boottime();
		if (!ret) {
			x->powered_off = true;
			return dcp_ext272_step(x, "power-off", 0);
		}
		dev_err(dcp->dev, "ext272: %pOFn not off: %d\n", x->np[i - 1], ret);
		if (ret_gated && lowered <= cpu_idx) {
			val = readl(x->ps[cpu_idx]) & ~(DCP_PS_AUTO_ENABLE | DCP_PS_STATE);
			writel(val | DCP_PS_ACTIVE, x->ps[cpu_idx]);
			if (!readl_poll_timeout(x->ps[cpu_idx], now,
						FIELD_GET(DCP_PS_ACTUAL, now) == DCP_PS_ACTIVE,
						10, EXT272_POWER_US)) {
				writel(DCP_RET_FF_ON, x->gates + x->ret_ff);
				if (x->has_ret_mem)
					writel(DCP_RET_MEM_ON, x->gates + x->ret_mem);
			}
			apple_sleep_domain_set(x->np[cpu_idx], true);
		}
		for (j = lowered; j-- > 0;) {
			if (j == cpu_idx) {
				val = readl(x->ps[cpu_idx]) & ~(DCP_PS_AUTO_ENABLE | DCP_PS_STATE);
				writel(val | DCP_PS_ACTIVE, x->ps[cpu_idx]);
				if (!readl_poll_timeout(x->ps[cpu_idx], now,
							FIELD_GET(DCP_PS_ACTUAL, now) ==
							DCP_PS_ACTIVE,
							10, EXT272_POWER_US)) {
					writel(DCP_RET_FF_ON, x->gates + x->ret_ff);
					if (x->has_ret_mem)
						writel(DCP_RET_MEM_ON, x->gates + x->ret_mem);
				}
			}
			apple_sleep_domain_set(x->np[j], true);
		}
		if (x->min_saved) {
			for (j = 0; j < EXT272_NPS; j++)
				writel((readl(x->ps[j]) & ~(DCP_PS_MIN | DCP_PS_FLAGS)) |
				       x->min[j], x->ps[j]);
			x->min_saved = false;
		}
		return dcp_ext272_step(x, "power-off", ret);
	}
}

/* SYS, then FE, then the CPU (auto-enable once it reads on), its retention word, the floors */
static int dcp_ext272_power_up(struct apple_dcp *dcp)
{
	struct dcp_ext272 *x = dcp->ext272;
	s64 off_ms = ktime_ms_delta(ktime_get_boottime(), x->off_at);
	unsigned int i;
	u32 val, now = 0;
	int ret = 0;

	if (off_ms < EXT272_HOLD_MS)
		msleep(EXT272_HOLD_MS - off_ms);
	for (i = EXT272_NPS; !ret && i-- > 0;) {
		unsigned int cpu_idx = x->fe_first ? 1 : EXT272_CPU;

		if (i == cpu_idx) {
			val = readl(x->ps[cpu_idx]) & ~(DCP_PS_AUTO_ENABLE | DCP_PS_STATE);
			writel(val | DCP_PS_ACTIVE, x->ps[cpu_idx]);
			ret = readl_poll_timeout(x->ps[cpu_idx], now,
						 FIELD_GET(DCP_PS_ACTUAL, now) == DCP_PS_ACTIVE,
						 10, EXT272_POWER_US);
			if (ret)
				break;
			writel(DCP_RET_FF_ON, x->gates + x->ret_ff);
			if (x->has_ret_mem)
				writel(DCP_RET_MEM_ON, x->gates + x->ret_mem);
		}
		ret = apple_sleep_domain_set(x->np[i], true);
	}
	if (x->min_saved) {
		for (i = 0; i < EXT272_NPS; i++)
			writel((readl(x->ps[i]) & ~(DCP_PS_MIN | DCP_PS_FLAGS)) | x->min[i],
			       x->ps[i]);
		x->min_saved = false;
	}
	if (ret)
		dev_err(dcp->dev, "ext272: power words not on: %d (CPU %#x)\n", ret, now);
	else
		x->powered_off = false;
	return ret;
}

static int dcp_ext272_init_native(struct apple_dcp *dcp)
{
	struct dcp_ext272 *x;
	int ret;

	x = devm_kzalloc(dcp->dev, sizeof(*x), GFP_KERNEL);
	if (!x)
		return -ENOMEM;
	ret = dcp_ext272_map(dcp, x);
	if (ret)
		return ret;
	dcp->ext272 = x;
	return 0;
}

static void dcp_ext272_mark_running(struct apple_dcp *dcp)
{
	if (dcp->ext272) {
		dcp->ext272->running = true;
		dcp->ext272->stopped = false;
		dcp->ext272->cold = false;
	}
}

static void dcp_ext272_unbind_native(struct apple_dcp *dcp)
{
	struct dcp_ext272 *x = dcp->ext272;

	if (!x || dcp->external)
		return;
	x->running = false;
	x->stopped = false;
	x->dark_held = false;
	x->rpcs_sent = false;
	WRITE_ONCE(dcp->ext272_pipe_off, false);
}

static int dcp_ext272_probe(struct apple_dcp *dcp)
{
	struct device *dev = dcp->dev;
	struct dcp_ext272 *x;
	const char *why;
	u32 control, marker;
	int ret, n;

	x = devm_kzalloc(dev, sizeof(*x), GFP_KERNEL);
	if (!x)
		return -ENOMEM;
	/* From here every PM callback of this processor is the idle-only one. */
	dcp->ext272 = x;
	why = "not admitted by the display gate";
	ret = -ENODEV;
	if (of_property_read_u32(dev->of_node, "apple,t6030-dcpext-272-idle", &marker) ||
	    marker != 1)
		goto refuse;
	why = "no idle-stop power words";
	ret = dcp_ext272_map(dcp, x);
	if (ret == -EPROBE_DEFER)
		return ret;
	if (ret)
		goto refuse;
	/* Nothing touched yet: the PMP may still be on its way. */
	why = "the PMP has not acknowledged its DISPEXT request";
	ret = dcp_ext272_pmp(dcp, EXT272_PMP_BOOT_MS);
	if (ret == -EPROBE_DEFER)
		return ret;
	if (ret)
		goto refuse;
	why = "no coprocessor registers";
	dcp->coproc_reg = devm_platform_ioremap_resource_byname(to_platform_device(dev), "coproc");
	if (IS_ERR(dcp->coproc_reg)) {
		ret = PTR_ERR(dcp->coproc_reg);
		dcp->coproc_reg = NULL;
		goto refuse;
	}
	/* The DART window starts at 1 TiB: as the 14.7 external path. */
	why = "its memory handoff did not verify";
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(42));
	if (!ret)
		ret = dcpext_verify_memory(dcp);
	if (ret)
		goto refuse;
	dcp_ext272_gates_log(dcp, "at probe");
	if (READ_ONCE(ext272_win5) && (dcp->index == 1 || dcp->index == 2)) {
		/* Only window 5: dcpep_cb_map_reg() refuses the others, as before */
		x->win5 = DEFINE_RES_MEM(EXT272_WIN5_PA, EXT272_WIN5_SIZE);
		dcp->disp_registers[EXT272_WIN5] = &x->win5;
		dcp->disp_firmware_base[EXT272_WIN5] = EXT272_WIN5_PA;
		dcp->nr_disp_registers = EXT272_WIN5 + 1;
		dcp->disp_bw_scratch_index = EXT272_WIN5;
		dcp->disp_bw_scratch_offset = EXT272_SLOT_OFFSET + 8 * (dcp->index - 1);
		dev_info(dev, "TEST ext272: window 5 %pR, D003 slot %#llx (+%#x)\n", &x->win5,
			 EXT272_WIN5_PA + dcp->disp_bw_scratch_offset, dcp->disp_bw_scratch_offset);
	}

	/*
	 * The firmware's IOMFB INITIALIZED runs the generic start sequence (iomfb_start()), which
	 * ends in res_is_main_display() completing start_done: initialise what the start path this
	 * probe skips would have.
	 */
	init_completion(&dcp->start_done);
	init_completion(&dcp->typec_display_ready);

	/* From the first mailbox message on, the firmware may hold DMA: kept until reboot. */
	why = "its session could not be retained";
	ret = dcp_retain_live_session(dcp);
	if (ret)
		goto refuse;
	control = readl(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL);
	dcp->rtk = apple_rtkit_init(dev, dcp, "mbox", 0, &rtkit_ops);
	why = "RTKit did not initialize";
	if (IS_ERR(dcp->rtk)) {
		ret = PTR_ERR(dcp->rtk);
		dcp->rtk = NULL;
		goto refuse;
	}
	ret = devm_add_action_or_reset(dev, dcp_release_rtkit, dcp);
	if (ret)
		goto refuse;
	why = "RTKit did not start";
	if (control & APPLE_DCP_COPROC_CPU_CONTROL_RUN) {
		ret = apple_rtkit_wake(dcp->rtk);
	} else {
		writel(control | APPLE_DCP_COPROC_CPU_CONTROL_RUN,
		       dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL);
		ret = -ETIME;
	}
	for (n = 0; ret == -ETIME && n < EXT272_RTKIT_RETRIES; n++)
		ret = apple_rtkit_boot(dcp->rtk);
	if (ret)
		goto stop;
	why = "IOMFB did not start";
	ret = iomfb_start_rtkit(dcp);
	if (ret)
		goto stop;
	why = "PM notifier registration failed";
	ret = dcp_s2r_pm_register(dcp);
	if (ret)
		goto stop;
	dcp_ext272_services_start(dcp);
	x->running = true;
	dev_info(dev, "TEST ext272: idle-only firmware 27.2 session running (control %#x at handoff, status %#x)\n",
		 control, readl(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_STATUS));
	return 0;
stop:
	/* A started firmware with no session: stopped cold, left as it is until reboot. */
	if (dcp->rtk)
		apple_rtkit_mailbox_off(dcp->rtk);
	dcp_s2r_cpu_stop(dcp);
	x->stopped = true;
	x->cold = true;
refuse:
	/* Bound regardless, so that the sleep driver sees it bound and stopped. */
	dev_err(dev, "TEST ext272: idle-only session not started: %s (%d)\n", why, ret);
	return 0;
}

/*
 * Stopped cold: RX off, RUN off twice, the transport reset before the next start. For a call
 * or the idle that failed; the sleep goes on.
 */
static void dcp_ext272_stop_cold(struct apple_dcp *dcp)
{
	struct dcp_ext272 *x = dcp->ext272;

	if (!IS_ERR_OR_NULL(dcp->rtk)) {
		apple_rtkit_mailbox_off(dcp->rtk);
		dcp_ext272_drain(dcp);
	}
	dcp_s2r_cpu_stop(dcp);
	x->stopped = true;
	x->cold = true;
}

static int dcp_ext272_suspend(struct apple_dcp *dcp)
{
	struct dcp_ext272 *x = dcp->ext272;
	void __iomem *control;
	unsigned int busy;
	u32 status = 0, run;
	bool idle;
	int ret = 0;

	/* Never started, unbound, or left stopped by a resume that failed: as it is. */
	if (!x->running || IS_ERR_OR_NULL(dcp->rtk) || !dcp->coproc_reg)
		return 0;
	if (x->stopped) {
		/* Kept down through a dark wake: still owns its domains until resume. */
		if (x->dark_held)
			device_set_wakeup_path(dcp->dev);
		return 0;
	}
	control = dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL;
	if (!pm_suspend_via_firmware() || !READ_ONCE(ext272_stop)) {
		dcp_ext272_gates_log(dcp, "at suspend, firmware left running");
		device_set_wakeup_path(dcp->dev);
		/* It keeps driving the PHY of its output, as in the retained s2idle stop. */
		dcp_sleep_hold_phys(dcp);
		return 0;
	}
	x->steps_len = 0;
	x->steps[0] = '\0';
	x->steps_start = ktime_get();
	if (!dcp->external) {
		cancel_delayed_work_sync(&dcp->ext_plug_wq);
		WRITE_ONCE(dcp->ext_plug_wait, false);
		WRITE_ONCE(dcp->ext_relinking, false);
		WRITE_ONCE(dcp->ext272_pipe_off, false);
		dcp_disable_typec_work(dcp, false);
		dcp_s2r_hdmi_irq_disable(dcp);
		dcp_s2r_ext_disconnect(dcp);
		dcp_drain_for_sleep(dcp);
		cancel_delayed_work_sync(&dcp->swap_watchdog_wq);
		iomfb_pause_presentation(dcp, true);
		dcp_typec_end_unplugged_for_sleep(dcp);
		iomfb_queue_settle(dcp, msecs_to_jiffies(500));
		dcp_s2r_ext_quiesce_endpoints(dcp);
		dcp_typec_route_park(dcp);
		dcp_edr_tick_stop(dcp);
	}
	dcp_ext272_gates_log(dcp, "before the calls");
	if (READ_ONCE(dcp->crashed) || !apple_rtkit_is_running(dcp->rtk) ||
	    !(readl(control) & APPLE_DCP_COPROC_CPU_CONTROL_RUN)) {
		ret = dcp_ext272_step(x, "live", -EHOSTDOWN);
		goto cold;
	}

	x->rpcs_sent = false;
	if (READ_ONCE(ext272_rpcs)) {
		/* 27.0's names, sent under 27.2's tags: A539, A534, A115, A550. */
		ret = dcp_ext272_step(x, "A539", iomfb_v27_sleep_call(dcp, "A489", NULL, 0, 4));
		if (!ret) {
			x->rpcs_sent = true;
			ret = dcp_ext272_step(x, "A534", iomfb_v27_sleep_rpc(dcp, false, false));
		}
		if (!ret)
			ret = dcp_ext272_step(x, "A115", iomfb_v27_sleep_a115(dcp, false));
		if (!ret)
			ret = dcp_ext272_step(x, "A550", iomfb_v27_sleep_rpc(dcp, true, false));
		if (ret)
			goto cold;
		/* What the firmware sends after A550 is answered before the idle. */
		usleep_range(5000, 6000);
		ret = read_poll_timeout(iomfb_channels_idle, idle, idle, 1000, 100000, false, dcp);
		if (dcp_ext272_step(x, "channels", ret))
			goto cold;
	}
	busy = dcp_ext272_busy(dcp, 250);
	if (busy)
		dev_warn(dcp->dev, "ext272: endpoint %#x has a command unanswered; idling anyway\n",
			 busy);
	dcp_ext272_drain(dcp);
	ret = apple_rtkit_idle(dcp->rtk);
	if (ret) {
		/* Answer what it still has queued, and ask once more. */
		apple_rtkit_poll(dcp->rtk);
		msleep(30);
		ret = apple_rtkit_idle(dcp->rtk);
	}
	if (dcp_ext272_step(x, "idle", ret))
		goto cold;
	dcp_ext272_gates_log(dcp, "after the idle acks");
	ret = readl_poll_timeout(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_STATUS, status,
				 status & APPLE_DCP_COPROC_CPU_STATUS_IDLE, 100, 5000);
	dcp_ext272_step(x, "cpu-idle", ret);
	/* RX off, then RUN off twice, as macOS. */
	apple_rtkit_mailbox_off(dcp->rtk);
	dcp_ext272_drain(dcp);
	dcp_s2r_cpu_stop(dcp);
	x->stopped = true;
	WRITE_ONCE(dcp->s2r_fw_down, true);
	goto teardown;
cold:
	dcp_ext272_stop_cold(dcp);
	WRITE_ONCE(dcp->s2r_fw_down, true);
teardown:
	ret = readl_poll_timeout(control, run, !(run & APPLE_DCP_COPROC_CPU_CONTROL_RUN), 10,
				 10000);
	dcp_ext272_step(x, "run-off", ret);
	if (!ret && READ_ONCE(ext272_power_off))
		dcp_ext272_power_down(dcp);
	dcp_ext272_gates_log(dcp, "after the teardown");
	dev_info(dcp->dev, "TEST ext272 stop%s: status %#x at the idle;%s\n",
		 x->cold ? " (cold)" : "", status, x->steps);
	/* The domains it lowered are its own until its resume. */
	device_set_wakeup_path(dcp->dev);
	return 0;
}

/*
 * Back from its stop, whether the sleep happened or was given up: the domains up, the DART
 * back, then the firmware restarted warm once the PMP has acknowledged its request again. One
 * that does not come back stays stopped, RUN off, until reboot; the next sleep leaves it so.
 */
/*
 * Match macOS 27.2's single stop/restart cycle after A550-wake (as on J516s internal
 * dcp_v27_early_rtkit_cycle() and T6050 external dcp_v27_rtkit_cycle()) so A539,
 * A534(1), A115(1) and the subsequent hotplug run in a fresh firmware session.
 */
static int dcp_ext272_wake_cycle(struct apple_dcp *dcp)
{
	struct dcp_ext272 *x = dcp->ext272;
	void __iomem *control = dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL;
	u32 status = 0, run;
	bool idle;
	int ret;

	ret = dcp_ext272_step(x, "cyc-settle", iomfb_queue_settle(dcp, msecs_to_jiffies(250)));
	if (ret)
		return ret;
	usleep_range(5000, 6000);
	ret = read_poll_timeout(iomfb_channels_idle, idle, idle, 1000, 100000, false, dcp);
	if (dcp_ext272_step(x, "cyc-ch", ret))
		return ret;
	if (!dcp->external)
		dcp_s2r_ext_quiesce_endpoints(dcp);
	dcp_ext272_drain(dcp);
	ret = apple_rtkit_idle(dcp->rtk);
	if (ret) {
		apple_rtkit_poll(dcp->rtk);
		msleep(30);
		ret = apple_rtkit_idle(dcp->rtk);
	}
	if (dcp_ext272_step(x, "cyc-idle", ret))
		return ret;
	ret = readl_poll_timeout(dcp->coproc_reg + APPLE_DCP_COPROC_CPU_STATUS, status,
				 status & APPLE_DCP_COPROC_CPU_STATUS_IDLE, 100, 5000);
	dcp_ext272_step(x, "cyc-cpu", ret);
	apple_rtkit_mailbox_off(dcp->rtk);
	dcp_ext272_drain(dcp);
	dcp_s2r_cpu_stop(dcp);
	x->stopped = true;
	WRITE_ONCE(dcp->s2r_fw_down, true);
	ret = readl_poll_timeout(control, run, !(run & APPLE_DCP_COPROC_CPU_CONTROL_RUN), 10,
				 10000);
	if (dcp_ext272_step(x, "cyc-run", ret))
		return ret;
	ret = dcp_ext272_power_down(dcp);
	if (ret)
		return ret;
	ret = dcp_ext272_step(x, "cyc-pwr", dcp_ext272_power_up(dcp));
	if (ret)
		return ret;
	if (x->dart) {
		ret = dcp_ext272_step(x, "cyc-dart", apple_dart_v27_cycle_on(x->dart));
		x->dart = NULL;
		if (ret)
			return ret;
	}
	if (x->disp_dart) {
		ret = dcp_ext272_step(x, "cyc-ddart", apple_dart_v27_cycle_on(x->disp_dart));
		x->disp_dart = NULL;
		if (ret)
			return ret;
	}
	ret = dcp_ext272_step(x, "cyc-pmp", dcp_ext272_pmp(dcp, EXT272_PMP_WAKE_MS));
	if (ret)
		return ret;
	dcp_s2r_forget_crash(dcp);
	iomfb_v27_idle_cache_reset(dcp);
	iomfb_opaque_x_restarted(dcp);
	ret = dcp_ext272_step(x, "cyc-rtk", apple_rtkit_warm_restart(dcp->rtk));
	if (ret)
		return ret;
	writel(readl(control) | APPLE_DCP_COPROC_CPU_CONTROL_RUN, control);
	ret = dcp_ext272_step(x, "cyc-boot", apple_rtkit_boot(dcp->rtk));
	if (ret) {
		dcp_s2r_cpu_stop(dcp);
		return ret;
	}
	x->stopped = false;
	WRITE_ONCE(dcp->s2r_fw_down, false);
	return 0;
}

static int dcp_ext272_resume(struct apple_dcp *dcp)
{
	struct dcp_ext272 *x = dcp->ext272;
	void __iomem *control;
	const char *step;
	int ret = 0;

	if (!x->running || !x->stopped || IS_ERR_OR_NULL(dcp->rtk) || !dcp->coproc_reg)
		return 0;
	/*
	 * A dark wake goes back to sleep with user space frozen and outputs off.
	 * Keep the external processor stopped until a full wake (or sleep end),
	 * matching dcp_s2r_resume(): restarting and reconnecting HDMI here gets
	 * interrupted milliseconds later by the dark re-suspend and crashes the
	 * firmware mid-connect.
	 */
	if (pm_dark_wake()) {
		x->dark_held = true;
		dev_info(dcp->dev, "dark wake: firmware and output stay off\n");
		return 0;
	}
	x->dark_held = false;
	control = dcp->coproc_reg + APPLE_DCP_COPROC_CPU_CONTROL;
	step = "power-on";
	if (x->powered_off) {
		ret = dcp_ext272_power_up(dcp);
		if (ret)
			goto lost;
	}
	step = "DART";
	if (x->dart) {
		ret = apple_dart_v27_cycle_on(x->dart);
		x->dart = NULL;
		if (ret)
			goto lost;
	}
	if (x->disp_dart) {
		ret = apple_dart_v27_cycle_on(x->disp_dart);
		x->disp_dart = NULL;
		if (ret)
			goto lost;
	}
	step = "PMP";
	ret = dcp_ext272_pmp(dcp, EXT272_PMP_WAKE_MS);
	if (ret)
		goto lost;
	step = "RTKit";
	if (x->cold)
		iomfb_reset_transport(dcp);
	x->steps_len = 0;
	x->steps[0] = '\0';
	x->steps_start = ktime_get();
	dcp_s2r_forget_crash(dcp);
	iomfb_v27_idle_cache_reset(dcp);
	iomfb_opaque_x_restarted(dcp);
	ret = apple_rtkit_warm_restart(dcp->rtk);
	if (ret)
		goto lost;
	writel(readl(control) | APPLE_DCP_COPROC_CPU_CONTROL_RUN, control);
	step = "boot";
	ret = apple_rtkit_boot(dcp->rtk);
	if (ret) {
		dcp_s2r_cpu_stop(dcp);
		goto lost;
	}
	x->stopped = false;
	x->cold = false;
	WRITE_ONCE(dcp->s2r_fw_down, false);
	if (x->rpcs_sent) {
		x->rpcs_sent = false;
		step = "wake-rpcs";
		ret = dcp_ext272_step(x, "A550-wake", iomfb_v27_sleep_rpc(dcp, true, true));
		if (!ret)
			ret = dcp_ext272_wake_cycle(dcp);
		if (!ret)
			ret = dcp_ext272_step(x, "A539",
					      iomfb_v27_sleep_call(dcp, "A489", NULL, 0, 4));
		if (!ret)
			ret = dcp_ext272_step(x, "A534(1)",
					      iomfb_v27_sleep_rpc(dcp, false, true));
		if (!ret)
			ret = dcp_ext272_step(x, "A115(1)", iomfb_v27_sleep_a115(dcp, true));
		if (!ret)
			ret = dcp_ext272_step(x, "settle",
					      iomfb_queue_settle(dcp, msecs_to_jiffies(1000)));
		if (ret) {
			dcp_s2r_put_darts(dcp);
			if (!x->stopped) {
				dcp_s2r_cpu_stop(dcp);
				x->stopped = true;
				WRITE_ONCE(dcp->s2r_fw_down, true);
			}
			goto lost;
		}
	}
	dcp_s2r_put_darts(dcp);
	if (!dcp->external) {
		WRITE_ONCE(dcp->mode_state.valid, false);
		WRITE_ONCE(dcp->ext272_pipe_off, true);
		dcp_typec_route_unpark(dcp);
		iomfb_pause_presentation(dcp, false);
		if (!READ_ONCE(dcp->typec_work_enabled))
			dcp_enable_typec_work(dcp);
		if (!dcp_is_typec_output(dcp) && dcp->hdmi_hpd &&
		    !READ_ONCE(dcp->active_typec_route)) {
			bool hpd = !READ_ONCE(dcp->hdmi_yielded) &&
				   gpiod_get_value_cansleep(dcp->hdmi_hpd) > 0;

			if (hpd) {
				WRITE_ONCE(dcp->ext_relinking, true);
				WRITE_ONCE(dcp->ext_plug_wait, true);
			}
			if (dcp->external_native || dcp->fixed_phy)
				dcp_fabric_hdmi_reinit(dcp, "after the ext272 restart");
			scoped_guard(mutex, &dcp->hpd_mutex) {
				dcp->dptxport[0].connected = false;
				dcp->dptxport[1].connected = false;
			}
			dcp_fixed_hdmi_reconnect(dcp, false);
			if (hpd && READ_ONCE(dcp->ext_plug_wait))
				mod_delayed_work(system_dfl_wq, &dcp->ext_plug_wq,
						 msecs_to_jiffies(EXT272_PLUG_MS));
		}
		dcp_s2r_hdmi_irq_enable(dcp);
	}
	dcp_ext272_gates_log(dcp, "after the restart");
	dev_info(dcp->dev, "TEST ext272: firmware restarted warm (%s)%s\n",
		 pm_resume_via_firmware() ? "after the sleep" : "the sleep given up",
		 x->steps);
	return 0;
lost:
	x->running = false;
	WRITE_ONCE(dcp->crashed, true);
	if (!dcp->external) {
		WRITE_ONCE(dcp->ext_plug_wait, false);
		WRITE_ONCE(dcp->ext_relinking, false);
		WRITE_ONCE(dcp->ext272_pipe_off, false);
		dcp_typec_route_unpark(dcp);
	}
	dcp_ext272_gates_log(dcp, "after the failed restart");
	dev_err(dcp->dev, "TEST ext272: firmware not back at %s: %d; stopped until reboot\n",
		step, ret);
	return 0;
}

/*
 * The suspend after a dark wake ended without resuming this processor: bring it
 * back now before the display subsystem restores outputs.
 */
static void dcp_ext272_dark_finish(struct apple_dcp *dcp)
{
	struct dcp_ext272 *x = dcp->ext272;

	if (!x || !x->dark_held || pm_dark_wake())
		return;
	dev_info(dcp->dev, "dark wake over without a resume: restarting firmware\n");
	dcp_ext272_resume(dcp);
}
#else
static int dcp_ext272_init_native(struct apple_dcp *dcp) { return 0; }
static void dcp_ext272_mark_running(struct apple_dcp *dcp) {}
static void dcp_ext272_unbind_native(struct apple_dcp *dcp) {}
static int dcp_ext272_probe(struct apple_dcp *dcp)
{
	dev_err(dcp->dev, "TEST ext272: needs CONFIG_APPLE_SOC_SLEEP\n");
	return -ENODEV;
}
static int dcp_ext272_suspend(struct apple_dcp *dcp) { return 0; }
static int dcp_ext272_resume(struct apple_dcp *dcp) { return 0; }
static void dcp_ext272_dark_finish(struct apple_dcp *dcp) {}
#endif
