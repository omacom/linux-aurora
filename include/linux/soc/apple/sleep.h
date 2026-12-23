/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * What drivers tell the code that takes an Apple SoC into a firmware-driven
 * suspend.
 */
#ifndef _LINUX_SOC_APPLE_SLEEP_H_
#define _LINUX_SOC_APPLE_SLEEP_H_

#include <linux/compiler_types.h>
#include <linux/errno.h>
#include <linux/kconfig.h>
#include <linux/of.h>
#include <linux/types.h>

struct device;
struct resource;

/* An available sleep controller matching @compat, optionally with @prop. */
static inline bool apple_sleep_property(const char *compat, const char *prop)
{
	struct device_node *np;
	bool ret;

	np = of_find_compatible_node(NULL, NULL, compat);
	ret = np && of_device_is_available(np) && (!prop || of_property_read_bool(np, prop));
	of_node_put(np);
	return ret;
}

/* Match the per-board gate in the sleep driver for untested SoCs. */
static inline bool apple_sleep_tested(const char *compat)
{
	return apple_sleep_property(compat, "apple,sleep-tested");
}

static inline bool apple_t6050_sleep_property(const char *prop)
{
	return apple_sleep_property("apple,t6050-sleep", prop);
}

static inline bool apple_t6050_sleep_described(void)
{
	return apple_t6050_sleep_property(NULL);
}

/*
 * A sleep controller in the device tree that takes the SMC through its saved-context policy
 * (apple,smc-sleep-policy): the SMC's last notices go out with interrupts off, on the
 * transport that runs without them.
 */
static inline bool apple_sleep_smc_policy_described(void)
{
	struct device_node *np;

	for_each_node_with_property(np, "apple,smc-sleep-policy") {
		if (of_device_is_available(np)) {
			of_node_put(np);
			return true;
		}
	}
	return false;
}

/* A machine whose device tree enables the T6000 or T6001 firmware-driven sleep. */
static inline bool apple_t6000_sleep_described(void)
{
	static const struct of_device_id ids[] = {
		{ .compatible = "apple,t6000-sleep" },
		{ .compatible = "apple,t6001-sleep" },
		{ }
	};
	struct device_node *np;

	for_each_matching_node(np, ids) {
		if (of_device_is_available(np)) {
			of_node_put(np);
			return true;
		}
	}
	return false;
}

/* The SMC's sleep messages: the pmVC value and the spacings between them, used as floors */
struct apple_sleep_smc_policy {
	u32 pmvc;
	u32 warn_to_pmvc_us, pmvc_to_slpa_us, slpa_to_idle_us;
	u32 idle_to_timer_us, waka_to_pmvc_us;
};

/* The M5 Pro's SMC lane: begin/end in the suspend task with IRQs on, device locked.
 * late_notice runs in saved context with IRQs off and parked/offline peers.
 */
struct apple_sleep_smc_saved_ops {
	int (*begin)(void *data);
	/* No TX/SRAM mutation: last returning check under the held scope. */
	int (*check)(void *data);
	/* Only after irreversible stops; nonzero is fatal, never cancellation. */
	int (*commit_notice)(void *data, u64 *sent, u64 *ack);
	int (*late_notice)(void *data, u64 *sent, u64 *ack);
	int (*end)(void *data);
	/*
	 * Optional, right after a clean .end at the platform wake, before the SoC's PMU wake steps:
	 * the SMC's first wake commands (its wake record, waka).
	 */
	void (*woken)(void *data);
	/* Optional, after the irreversible stops: pmVC alone, before late_notice (which then skips it). */
	int (*pmvc)(void *data);
	/*
	 * Optional: busy-wait until @us before the earliest slpa the policy allows (its pmVC to
	 * slpa spacing from the last pmVC's answer), so steps a SoC takes just before slpa can
	 * be taken there too.
	 */
	void (*until_before_slpa)(void *data, u32 us);
	/*
	 * Optional, after irreversible commit stops: write one u32 SMC key on
	 * the polled saved lane before the final sleep notice.
	 */
	int (*write_u32)(void *data, u32 key, u32 val);
};

/*
 * A conventional PCIe endpoint rail to power off only once the SoC sleep has
 * committed: PERST# is asserted on the AP pin before the PCIe domain powers
 * off, and the SMC GPIO key is driven low on the saved SMC lane right before
 * the final sleep notice. Refused sleeps and pm_test=platform leave the port
 * untouched.
 */
struct apple_sleep_pcie_pwren {
	int perst_pin;
	bool perst_active_low;
	u32 smc_key;
	u32 smc_off_val;
};

/*
 * A conventional reinit PCIe root port to quiesce past the deep-sleep commit
 * boundary (PME_Turn_Off -> L2, axi2af guard, PERST#, REFCLK/PHY/APPCLK off)
 * before the PCIe power domains lower. Refused sleeps and pm_test=platform
 * leave the port untouched.
 */
struct apple_sleep_pcie_port_quiesce {
	void __iomem *port;
	void __iomem *phy;
	void __iomem *axi2af;
	unsigned int port_idx;
	u32 pme_turn_off;
	u32 port_refclk;
	u32 port_perst;
	u32 phy_lane_ctl;
	int perst_pin;
	bool perst_active_low;
	bool pipe_rst;
};

#if IS_ENABLED(CONFIG_APPLE_SOC_SLEEP)
const struct apple_sleep_smc_policy *apple_sleep_smc_policy(void);
/* J813 experiment: send the final SMC notice after the peer idle handshakes. */
bool apple_sleep_smc_defer_notice(void);
/* Gen 1 (T8103): the SMC gets WKTP between slpw and slpa */
bool apple_sleep_smc_gen1_keys(void);
/* How long the SMC works on slpa after its answer, or 0 for the driver's own wait */
unsigned int apple_sleep_smc_settle_ms(void);
/* The enclave's power word sets DEV_DISABLE once it is down, and only that counts */
bool apple_sleep_sep_dev_disable(void);
int apple_sleep_smc_register_saved(struct device *dev,
	const struct apple_sleep_smc_saved_ops *ops, void *data);
void apple_sleep_smc_unregister(struct device *dev);
/* Driver attests firmware idle AND its DART/GAPF release, never a generic stop request. */
void apple_sleep_display_quiesced(struct device *dev, bool quiesced);
/* A display coprocessor's CPU domain off and on again, for its restart after a refused sleep. */
int apple_sleep_display_power_cycle(struct device *dev);
/* Read-only handoff: provider restored domains/gates, prior errors refuse. */
int apple_sleep_display_v27_power_ready(struct device *dev);
/* T6050: the internal display's power words around its coprocessor's restart after a wake. */
int apple_sleep_m5_display_power(bool on);
int apple_sleep_m5_display_pmc(struct device *dev, bool on);
/* T6050: one external display coprocessor's, by its device. */
int apple_sleep_m5_dispext_power(struct device *dev, bool on);
bool apple_sleep_m5_dispext_power_ready(struct device *dev);

/*
 * A coprocessor that can't be stopped until a sleep is certain, and can't be
 * restarted without one. While one is registered and not ready, a suspend is
 * refused. Once ready, the last step before the commit runs @last_stop, with
 * interrupts off and every refusal behind it, then clears its run bit. With
 * @pcie_ans, that also lowers the PCIe and ANS domains, which nothing else may do
 * under it. @last_stop can't refuse: a nonzero return means it failed, and the sleep
 * goes on.
 */
int apple_sleep_coproc_register(struct device *dev, void __iomem *asc, bool pcie_ans,
				int (*last_stop)(void *data), void *data);

/*
 * For a SoC sleep driver of its own (T6041): advertise commit-time stop
 * support and run the refusal checks, enclave stop, and coprocessor stops
 * with interrupts off.
 */
void apple_sleep_set_commit_stops_coprocs(bool enable);
void apple_sleep_set_smc_woke_alone(bool alone);
bool apple_sleep_wake_smc_only(void);
void apple_sleep_reset_wake_state(void);
int apple_sleep_coprocs_check_all(void);
int apple_sleep_enclave_stop_all(void);
bool apple_sleep_enclave_registered(void);
/* apple_sep's PM is registered now, before any sleep asks it: for a pre-freeze veto. */
bool apple_sleep_enclave_is_bound(void);
int apple_sleep_coprocs_stop_all(void);
bool apple_sleep_coprocs_ans_stopped(void);

/*
 * The same with no ASC to clear: @last_stop clears its own run bits and lowers its own power
 * domain, and runs before every other coprocessor's. The refusal checks leave that domain on.
 */
int apple_sleep_coproc_register_first(struct device *dev, int (*last_stop)(void *data),
				      void *data);
void apple_sleep_coproc_unregister(struct device *dev);

/*
 * During a suspend: a driver left something the DRAM-kept wake would stall on, so this
 * sleep takes the deep path. False if no sleep driver can do that.
 */
bool apple_sleep_request_deep_once(void);
/* A valid boot mailbox can have a zero resume count before the first sleep. */
bool apple_sleep_resume_count_available(void);
u64 apple_sleep_resume_count(void);

/*
 * Until @dev's driver unbinds: a deep sleep would be refused for @dev, as @vetoes says when
 * asked before each one starts (always when NULL). Such a sleep goes to s2idle instead.
 * @vetoes runs under a lock that the unbind also takes: it must not take device_lock(@dev).
 */
int devm_apple_sleep_deep_veto(struct device *dev, bool (*vetoes)(struct device *dev));
/* For a sleep driver's .deep_vetoed: whether a driver on that list objects now. */
bool apple_sleep_driver_vetoes_deep(struct device *dev);

/*
 * For a registered coprocessor: the last of its stop that may still refuse the sleep, run
 * with interrupts off before any coprocessor's @last_stop. A negative return refuses, and the
 * coprocessor must still be able to carry on.
 */
int apple_sleep_coproc_set_last_check(struct device *dev, int (*last_check)(void *data));

/*
 * The enclave's irreversible sleep request. @stop runs with interrupts off,
 * after every refusal and before other irreversible coprocessor stops. Nonzero
 * may refuse ONLY if no request was sent. Once sent, protocol failure is fatal;
 * success must continue through physical sleep/wake, even for a newly pending wake.
 * Unsupported/no-provider paths refuse before sending, never at device suspend.
 */
int apple_sleep_enclave_register(struct device *dev, int (*stop)(void *data), void *data);
void apple_sleep_enclave_unregister(struct device *dev);

/*
 * Whether apple_sep has a live PM registration for this boot: a SoC with
 * require_enclave vetoes deep sleep to s2idle while no enclave driver is bound.
 */
void apple_sleep_enclave_bound(bool bound);

/* Its driver has quiesced it for that last step, or has taken it back. */
void apple_sleep_coproc_set_ready(struct device *dev, bool ready);
/* Already stopped and powered down (e.g. runtime-suspended): skip commit MMIO. */
void apple_sleep_coproc_set_quiesced(struct device *dev);
void apple_sleep_coproc_set_early(struct device *dev);

/* Whether the last step stopped it: after a refused sleep, false means it still runs. */
bool apple_sleep_coproc_stopped(struct device *dev);

/* Platform wake error for a stopped coprocessor (0 if its power domain and fabric restored). */
int apple_sleep_coproc_wake_error(struct device *dev);

/* J516s PMP power restore result, available before device noirq resume. */
bool apple_sleep_pmp_sram_ok(void);
int apple_sleep_pmp_wake_error(void);

/*
 * Whether this sleep's commit stops the registered coprocessors. Then one that can't be
 * registered refuses the sleep: stopped any earlier, a later refusal would strand it.
 */
bool apple_sleep_commit_stops_coprocs(void);

/* This firmware sleep's commit stops @dev, the internal display CPU, for good: see sleep.c. */
bool apple_sleep_display_no_restart(struct device *dev);

/* This firmware sleep stops before its commit: a driver must stop nothing it can't restart. */
bool apple_sleep_dry_run(void);

/*
 * Untested SoCs: a coprocessor's last stop notes its own step in PMU scratch (kept across a
 * WD2 reset), next to the sleep driver's step and the coprocessor's slot.
 */
void apple_sleep_note_sub(u8 step);

/*
 * The USB host sleeps in place for this sleep, as macOS's does: its always-on domain stays
 * up through the commit. Its PHY sets it once the controller is in its hibernation state,
 * and clears it at the wake.
 */
void apple_sleep_usb_set_asleep(bool asleep);

/*
 * J714s: called at T6050's .prepare_late (no other SoC calls it), after every device's noirq suspend (the USB PHYs'
 * stops) and before the SMC's scope, with whether a USB host sleeps in place: macOS arms a
 * USB-C port controller's USB wake right after its PHY has stopped.
 */
struct notifier_block;
int apple_sleep_usb_asleep_notifier_register(struct notifier_block *nb);
void apple_sleep_usb_asleep_notifier_unregister(struct notifier_block *nb);

/*
 * The USB host is up, as macOS's USB_SLP_DDR vote has it: from the host's start to its stop,
 * awake and asleep. It sets bit 0 of the wake block's word 0 for every sleep in between.
 */
void apple_sleep_usb_slp_ddr(bool up);

/*
 * A coprocessor that stays live through a sleep with retained DRAM buffers
 * votes to keep DRAM powered across sleep on SoCs whose sleep engine drops it.
 */
void apple_sleep_coproc_slp_ddr(bool up);

/*
 * A Type-C port in use asks for its always-on USB domain to stay up through the next sleep,
 * and takes the request back after it. Returns whether the domain will be kept.
 */
bool apple_sleep_usb_aon_keep(unsigned int port, bool keep);

/*
 * The fixed hub's ports with a device at or below them that can wake the system, bit n for
 * port n. The host that sleeps in place sets them before the freeze and clears them after.
 */
void apple_sleep_usb_set_wake_ports(unsigned long ports);

/*
 * For a driver that takes its own power domain down for a sleep and up again, as macOS's USB
 * host does: @pd is the domain's power controller node. Lowering waits until it reads off.
 * 0, -ETIMEDOUT, -ENODEV without the sleep driver, or -EINVAL for another node, which leave
 * the domain alone and which apple_sleep_domain_check() reports beforehand.
 */
int apple_sleep_domain_set(struct device_node *pd, bool on);
int apple_sleep_domain_check(struct device_node *pd);

/* For the PMGR's driver at the wake: a driver took @pd down and brings it up itself. */
bool apple_sleep_domain_is_down(struct device_node *pd);
/* @pd at full power, so its block's registers answer (false if unknown). */
bool apple_sleep_domain_full(struct device_node *pd);
bool apple_sleep_domain_kept(struct device_node *pd);

/* For the port controller wired to the fixed hub's @port, as it arms USB wake. */
bool apple_sleep_usb_port_can_wake(unsigned int port);

/* The last sleep ended the debug link on @dev, whose driver may rearm it. */
bool apple_sleep_debug_link_was_cut(struct device *dev);

/* The same, without taking it: the port controller's own setup after its cold reset. */
bool apple_sleep_debug_link_cut_peek(struct device *dev);

/*
 * End the debug link now, if this sleep hasn't: true if this call did. For the SMC's driver,
 * ahead of its AP idle notice. It takes over a second, and doesn't sleep.
 */
bool apple_sleep_debug_link_cut(void);

/* This sleep will end the debug link: for the SMC's driver, which warns the SMC after it. */
bool apple_sleep_debug_link_up(void);

/*
 * From the SMC's driver, in its noirq resume: the SMC woke the AP for the lid alone, and the
 * lid reads closed. If nothing else woke the SoC, the PM core goes back to sleep once every
 * device has resumed, as macOS does from a dark wake.
 */
void apple_sleep_lid_closed_wake(unsigned int irq);
void apple_sleep_port_wake(bool lid_closed, unsigned int irq);

/*
 * From the SMC's driver, in its noirq resume: the lid as it reads now, after every
 * sleep the SMC was told of, whatever woke it.
 */
void apple_sleep_lid_at_wake(bool closed);

/*
 * For the display: 1 if the lid read closed in this wake's noirq resume, 0 if open,
 * -ENODATA if it wasn't read. macOS keeps the internal panel off with the lid closed.
 */
int apple_sleep_lid_closed_at_wake(void);

/*
 * From the SMC's driver, in its noirq resume: whether the SMC's record of the wake has the
 * radios' source.
 */
void apple_sleep_radio_at_wake(bool woke);

/*
 * For the radios: 1 if the SMC's record of this wake has their source, 0 if it was read
 * without it, -ENODATA if it wasn't read.
 */
int apple_sleep_radio_woke(void);

/* From the SMC's driver at probe: its wake record names the radios' source. */
void apple_sleep_set_radio_wake_relay(bool relayed);

/*
 * For the radios, as a sleep begins: true if it is a firmware sleep in which the SMC relays
 * the radio's wake to the AP (the SMC names the source and the tree arms the SMC's mailbox).
 */
bool apple_sleep_radio_wake_relayed(void);

#define APPLE_SLEEP_RADIO_WAKE_WIFI	BIT(0)
#define APPLE_SLEEP_RADIO_WAKE_BT	BIT(1)
#define APPLE_SLEEP_RADIO_WAKE_ALL	(APPLE_SLEEP_RADIO_WAKE_WIFI | APPLE_SLEEP_RADIO_WAKE_BT)

/*
 * From radio drivers that armed a firmware-sleep wake (WoWLAN or Bluetooth wake):
 * prevents SMC from classifying a wifibt wake as a dark wake while a radio wake is armed.
 */
void apple_sleep_radio_wake_set(unsigned int mask, bool armed);
bool apple_sleep_radio_wake_armed(void);

/*
 * From the SMC's driver, in its noirq resume: the SMC woke the AP for the port alone. If
 * this sleep cut the debug link and nothing else woke the SoC, it's a dark wake.
 */
void apple_sleep_debug_link_cut_wake(unsigned int irq);

/* The radio's host has its port back after a real sleep, so the next commit may stop it. */
void apple_sleep_radio_port_up(void);

/* T6050: whether the sleep driver can take the radio port down for a runtime recycle. */
bool apple_sleep_radio_port_ready(void);

/*
 * A PCIe host owns its APCIe ports across real sleep (re-clocking and retraining them itself),
 * so apple-sleep skips its fallback unowned-port clocking on wake.
 */
void apple_sleep_apcie_ports_owned(bool owned);

/* One APCIe port's host has that port back after a real sleep, so the next commit may stop it. */
void apple_sleep_apcie_port_up(unsigned int idx);

/* Extra T8122 ports whose clocks did not return and must stay disconnected. */
unsigned long apple_sleep_t8122_failed_ports(void);

/*
 * T6050: from the radio host's noirq suspend, with its DART saved and gated: the port's link
 * shutdown. An error means nothing was written and the sleep must be refused.
 */
int apple_sleep_radio_port_down(void);

/* T6050: from its noirq resume, the port's wake steps: 0 after its set-up, 1 after its DART's. */
void apple_sleep_radio_port_wake(unsigned int step);

/* T6050: from its noirq resume: 0 once the root complex runs again; else nothing there is read. */
int apple_sleep_radio_rc_ready(void);

/*
 * T6050: whether the last sleep entry, refused, switched the power word of @pd (a power
 * controller's node) off and on again. The block behind it then holds reset values, as after a
 * real sleep, though pm_resume_via_firmware() is false.
 */
bool apple_sleep_refusal_cycled(struct device_node *pd);

/* From RTKit: this coprocessor's firmware crashed. */
void apple_sleep_coproc_crashed(struct device *dev);

/* After a deep sleep, put back the pins it reset. ANS's driver calls it before the run bit. */
void apple_sleep_restore_pins(void);

/*
 * After a refused sleep, for a firmware that idled on a domain that can't gate alone: the
 * sleep engine's PMGR reset of its own domains, its DARTs kept. The caller starts it after.
 */
int apple_sleep_engine_reset(struct device *dev);

/*
 * Watchdog handoff over a firmware-driven suspend. Between .begin and .end the
 * sleep driver owns its suspend/resume safety net, WD2, or WD1 on a SoC whose
 * sleep uses WD1; while apple_sleep_wdt_active() the watchdog driver leaves that
 * timer alone. At .end the sleep driver puts WD1 back as it was at .begin, or
 * clears WD2 and invokes @restore so the watchdog driver can re-arm its active
 * timer. Registration matches @wdt against any available sleep node's "wdt"
 * region whose safety net is the timer the watchdog drives: WD2 if its node has
 * a "reconfig" region, WD1 otherwise. Others return 0 without registering.
 */
int apple_sleep_wdt_register(struct device *dev, const struct resource *wdt,
			     void (*restore)(void *data), void *data);
void apple_sleep_wdt_unregister(struct device *dev);
bool apple_sleep_wdt_active(struct device *dev);

/*
 * T8132 s2idle ANS + APCIe power-off coordination between nvme-apple,
 * pcie-apple, apple-dart, and apple-sleep.
 */
bool apple_sleep_s2idle_can_power_off_ans(void);
void apple_sleep_s2idle_arm_ans(struct device *dev, bool armed);
bool apple_sleep_s2idle_ans_armed(void);
void apple_sleep_s2idle_pcie_ready(bool ready);
bool apple_sleep_s2idle_apcie_lowered(void);
bool apple_sleep_s2idle_ans_failed(void);
int apple_sleep_pcie_pwren_arm(struct device_node *perst_np,
			       const struct apple_sleep_pcie_pwren *desc);
int apple_sleep_pcie_port_quiesce_arm(struct device_node *perst_np,
				      const struct apple_sleep_pcie_port_quiesce *desc);
int apple_sleep_pcie_wake_perst_arm(struct device_node *perst_np,
				    int pin, bool active_low);
#else
static inline const struct apple_sleep_smc_policy *apple_sleep_smc_policy(void) { return NULL; }
static inline bool apple_sleep_smc_defer_notice(void) { return false; }
static inline bool apple_sleep_smc_gen1_keys(void) { return false; }
static inline unsigned int apple_sleep_smc_settle_ms(void) { return 0; }
static inline bool apple_sleep_sep_dev_disable(void) { return false; }
static inline int apple_sleep_smc_register_saved(struct device *dev,
	const struct apple_sleep_smc_saved_ops *ops, void *data) { return -EOPNOTSUPP; }
static inline void apple_sleep_smc_unregister(struct device *dev) {}
static inline void apple_sleep_display_quiesced(struct device *dev, bool quiesced) {}
static inline int apple_sleep_display_power_cycle(struct device *dev) { return -EOPNOTSUPP; }
static inline int apple_sleep_coproc_register(struct device *dev, void __iomem *asc,
					      bool pcie_ans, int (*last_stop)(void *data),
					      void *data)
{
	return -EOPNOTSUPP;
}

static inline int apple_sleep_display_v27_power_ready(struct device *dev)
{
	return -EOPNOTSUPP;
}

static inline int apple_sleep_m5_display_power(bool on) { return -ENODEV; }
static inline int apple_sleep_m5_display_pmc(struct device *dev, bool on) { return -ENODEV; }
static inline int apple_sleep_m5_dispext_power(struct device *dev, bool on) { return -ENODEV; }
static inline bool apple_sleep_m5_dispext_power_ready(struct device *dev) { return false; }

static inline int apple_sleep_coproc_register_first(struct device *dev,
						    int (*last_stop)(void *data), void *data)
{
	return -EOPNOTSUPP;
}

static inline bool apple_sleep_request_deep_once(void)
{
	return false;
}

static inline bool apple_sleep_resume_count_available(void)
{
	return false;
}

static inline u64 apple_sleep_resume_count(void)
{
	return 0;
}

static inline int devm_apple_sleep_deep_veto(struct device *dev,
					     bool (*vetoes)(struct device *dev))
{
	return 0;
}

static inline bool apple_sleep_driver_vetoes_deep(struct device *dev)
{
	return false;
}

static inline void apple_sleep_coproc_unregister(struct device *dev)
{
}

static inline int apple_sleep_coproc_set_last_check(struct device *dev,
						    int (*last_check)(void *data))
{
	return -EOPNOTSUPP;
}

static inline int apple_sleep_enclave_register(struct device *dev, int (*tell)(void *data),
					       void *data)
{
	return -EOPNOTSUPP;
}

static inline void apple_sleep_enclave_unregister(struct device *dev)
{
}

static inline void apple_sleep_coproc_set_early(struct device *dev)
{
}

static inline void apple_sleep_coproc_set_ready(struct device *dev, bool ready)
{
}

static inline void apple_sleep_coproc_set_quiesced(struct device *dev)
{
}

static inline bool apple_sleep_coproc_stopped(struct device *dev)
{
	return false;
}

static inline bool apple_sleep_pmp_sram_ok(void)
{
	return true;
}

static inline int apple_sleep_pmp_wake_error(void)
{
	return 0;
}

static inline int apple_sleep_coproc_wake_error(struct device *dev)
{
	return -ENODEV;
}

static inline void apple_sleep_note_sub(u8 step) {}

static inline void apple_sleep_set_commit_stops_coprocs(bool enable)
{
}

static inline void apple_sleep_set_smc_woke_alone(bool alone)
{
}

static inline bool apple_sleep_wake_smc_only(void)
{
	return false;
}

static inline void apple_sleep_reset_wake_state(void)
{
}

static inline int apple_sleep_coprocs_check_all(void)
{
	return 0;
}

static inline int apple_sleep_enclave_stop_all(void)
{
	return 0;
}

static inline bool apple_sleep_enclave_registered(void)
{
	return false;
}

static inline bool apple_sleep_enclave_is_bound(void)
{
	return false;
}

static inline void apple_sleep_enclave_bound(bool bound)
{
}

static inline int apple_sleep_coprocs_stop_all(void)
{
	return 0;
}

static inline bool apple_sleep_coprocs_ans_stopped(void)
{
	return false;
}

static inline bool apple_sleep_commit_stops_coprocs(void)
{
	return false;
}

static inline bool apple_sleep_dry_run(void)
{
	return false;
}

static inline bool apple_sleep_display_no_restart(struct device *dev)
{
	return false;
}

static inline void apple_sleep_usb_set_asleep(bool asleep)
{
}

struct notifier_block;
static inline int apple_sleep_usb_asleep_notifier_register(struct notifier_block *nb)
{
	return 0;
}

static inline void apple_sleep_usb_asleep_notifier_unregister(struct notifier_block *nb)
{
}

static inline void apple_sleep_usb_slp_ddr(bool up)
{
}

static inline void apple_sleep_coproc_slp_ddr(bool up)
{
}

static inline bool apple_sleep_usb_aon_keep(unsigned int port, bool keep)
{
	return false;
}

static inline void apple_sleep_usb_set_wake_ports(unsigned long ports)
{
}

static inline int apple_sleep_domain_set(struct device_node *pd, bool on)
{
	return -ENODEV;
}

static inline int apple_sleep_domain_check(struct device_node *pd)
{
	return -ENODEV;
}

static inline bool apple_sleep_domain_is_down(struct device_node *pd)
{
	return false;
}

static inline bool apple_sleep_domain_full(struct device_node *pd)
{
	return false;
}

static inline bool apple_sleep_domain_kept(struct device_node *pd)
{
	return false;
}

static inline bool apple_sleep_usb_port_can_wake(unsigned int port)
{
	return false;
}

static inline bool apple_sleep_debug_link_was_cut(struct device *dev)
{
	return false;
}

static inline bool apple_sleep_debug_link_cut_peek(struct device *dev)
{
	return false;
}

static inline bool apple_sleep_debug_link_cut(void)
{
	return false;
}

static inline bool apple_sleep_debug_link_up(void)
{
	return false;
}

static inline void apple_sleep_lid_closed_wake(unsigned int irq)
{
}

static inline void apple_sleep_port_wake(bool lid_closed, unsigned int irq)
{
}

static inline void apple_sleep_lid_at_wake(bool closed)
{
}

static inline int apple_sleep_lid_closed_at_wake(void)
{
	return -ENODATA;
}

static inline void apple_sleep_radio_at_wake(bool woke)
{
}

static inline int apple_sleep_radio_woke(void)
{
	return -ENODATA;
}

static inline void apple_sleep_set_radio_wake_relay(bool relayed)
{
}

static inline bool apple_sleep_radio_wake_relayed(void)
{
	return false;
}

#ifndef APPLE_SLEEP_RADIO_WAKE_WIFI
#define APPLE_SLEEP_RADIO_WAKE_WIFI	BIT(0)
#define APPLE_SLEEP_RADIO_WAKE_BT	BIT(1)
#define APPLE_SLEEP_RADIO_WAKE_ALL	(APPLE_SLEEP_RADIO_WAKE_WIFI | APPLE_SLEEP_RADIO_WAKE_BT)
#endif

static inline void apple_sleep_radio_wake_set(unsigned int mask, bool armed)
{
}

static inline bool apple_sleep_radio_wake_armed(void)
{
	return false;
}

static inline void apple_sleep_debug_link_cut_wake(unsigned int irq)
{
}

static inline void apple_sleep_radio_port_up(void)
{
}

static inline void apple_sleep_apcie_ports_owned(bool owned)
{
}

static inline void apple_sleep_apcie_port_up(unsigned int idx)
{
}

static inline unsigned long apple_sleep_t8122_failed_ports(void)
{
	return 0;
}

static inline bool apple_sleep_radio_port_ready(void)
{
	return false;
}

static inline int apple_sleep_radio_port_down(void)
{
	return -ENODEV;
}

static inline void apple_sleep_radio_port_wake(unsigned int step)
{
}

static inline int apple_sleep_radio_rc_ready(void)
{
	return 0;
}

static inline bool apple_sleep_refusal_cycled(struct device_node *pd)
{
	return false;
}

static inline void apple_sleep_coproc_crashed(struct device *dev)
{
}

static inline void apple_sleep_restore_pins(void)
{
}

static inline int apple_sleep_engine_reset(struct device *dev)
{
	return -EOPNOTSUPP;
}

static inline int apple_sleep_wdt_register(struct device *dev, const struct resource *wdt,
					   void (*restore)(void *data), void *data)
{
	return 0;
}

static inline void apple_sleep_wdt_unregister(struct device *dev)
{
}

static inline bool apple_sleep_wdt_active(struct device *dev)
{
	return false;
}

static inline bool apple_sleep_s2idle_can_power_off_ans(void)
{
	return false;
}

static inline void apple_sleep_s2idle_arm_ans(struct device *dev, bool armed)
{
}

static inline bool apple_sleep_s2idle_ans_armed(void)
{
	return false;
}

static inline void apple_sleep_s2idle_pcie_ready(bool ready)
{
}

static inline bool apple_sleep_s2idle_apcie_lowered(void)
{
	return false;
}

static inline bool apple_sleep_s2idle_ans_failed(void)
{
	return false;
}

static inline int apple_sleep_pcie_pwren_arm(struct device_node *perst_np,
					     const struct apple_sleep_pcie_pwren *desc)
{
	return -EOPNOTSUPP;
}

static inline int
apple_sleep_pcie_port_quiesce_arm(struct device_node *perst_np,
				  const struct apple_sleep_pcie_port_quiesce *desc)
{
	return -EOPNOTSUPP;
}

static inline int
apple_sleep_pcie_wake_perst_arm(struct device_node *perst_np,
				int pin, bool active_low)
{
	return -EOPNOTSUPP;
}
#endif

#endif
