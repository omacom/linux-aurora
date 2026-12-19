# SPDX-License-Identifier: GPL-2.0-only

obj-$(CONFIG_APPLE_MCC_BOOT_DMA) += mcc-boot-dma.o

obj-$(CONFIG_APPLE_J613_DISPLAY_SYNC) += j613-display.o

obj-$(CONFIG_APPLE_PANEL_NOTCH) += panel-notch.o
obj-$(CONFIG_APPLE_PANEL_NOTCH_KUNIT_TEST) += panel-notch-test.o

obj-$(CONFIG_APPLE_DBGVIEW) += apple-dbgview.o
apple-dbgview-y = dbgview.o
obj-$(CONFIG_APPLE_DBGVIEW_KUNIT_TEST) += dbgview-test.o

obj-$(CONFIG_APPLE_DOCKCHANNEL) += apple-dockchannel.o
apple-dockchannel-y = dockchannel.o

obj-$(CONFIG_APPLE_MAILBOX) += apple-mailbox.o
apple-mailbox-y = mailbox.o

obj-$(CONFIG_APPLE_PMGR_MISC)	+= apple-pmgr-misc.o

obj-$(CONFIG_APPLE_CLUSTER_PWRGATE) += apple-cluster-pwrgate.o

obj-$(CONFIG_APPLE_SOC_SLEEP) += apple-sleep.o
obj-$(CONFIG_APPLE_SOC_SLEEP) += t6050-aop.o
apple-sleep-y = sleep.o sleep-perf-step.o
obj-$(CONFIG_APPLE_SOC_SLEEP) += t6041-sleep.o

obj-$(CONFIG_APPLE_RTKIT) += apple-rtkit.o
apple-rtkit-y = rtkit.o rtkit-crashlog.o rtkit-hib-handoff.o

obj-$(CONFIG_APPLE_RTKIT_HELPER) += apple-rtkit-helper.o
apple-rtkit-helper-y = rtkit-helper.o

obj-$(CONFIG_APPLE_SART) += apple-sart.o
apple-sart-y = sart.o

obj-$(CONFIG_APPLE_DISPLAY_GATE) += apple-display-gate.o
apple-display-gate-y := display-gate.o t6030-pmp.dtbo.o t6030-j516s-pmp.dtbo.o
apple-display-gate-$(CONFIG_APPLE_DISPLAY_GATE_KUNIT_TEST) += t6031-gate-test.dtbo.o \
							t6030-gate-test.dtbo.o \
							t8122-gate-test.dtbo.o \
							t6041-gate-test.dtbo.o \
							t8132-gate-test.dtbo.o
# The gate adds the interrupt parent from the base tree at boot.
DTC_FLAGS_t6030-pmp := -Wno-interrupts_property
DTC_FLAGS_t6030-j516s-pmp := -Wno-interrupts_property
# The KUnit trees add /chosen values and DCP nodes as fragments of /.
DTC_FLAGS_t6031-gate-test := -Wno-interrupts_property -Wno-chosen_node_is_root \
			     -Wno-avoid_unnecessary_addr_size
DTC_FLAGS_t6030-gate-test := -Wno-interrupts_property -Wno-chosen_node_is_root \
			     -Wno-avoid_unnecessary_addr_size
DTC_FLAGS_t8122-gate-test := -Wno-interrupts_property -Wno-chosen_node_is_root
DTC_FLAGS_t6041-gate-test := -Wno-unit_address_vs_reg -Wno-avoid_unnecessary_addr_size

obj-$(CONFIG_APPLE_TUNABLE) += apple-tunable.o
apple-tunable-y = tunable.o
obj-$(CONFIG_APPLE_TUNABLE_KUNIT_TEST) += tunable-test.o

obj-$(CONFIG_APPLE_AOP) += aop.o
obj-$(CONFIG_APPLE_AOP_VOICETRIGGER) += aop_voicetrigger.o

obj-$(CONFIG_APPLE_SEP_FV_INTERFACE) += fv_shim.o
obj-$(CONFIG_APPLE_SEP_HDCP_INTERFACE) += hdcp_shim.o
obj-$(CONFIG_APPLE_TOUCHID_BUSY) += touchid_busy.o

obj-$(CONFIG_APPLE_SEP) += apple-sep.o
apple-sep-y := sep.o hwrng_shim.o store_shim.o bio_shim.o sha_shim.o \
		crypto_shim.o sensor_shim.o p256_shim.o trusted_shim.o work_shim.o \
		pm_shim.o diag_shim.o key_shim.o key_wait_shim.o key_context_shim.o attach_shim.o \
		handoff_shim.o

obj-$(CONFIG_APPLE_PMP) += apple-pmp.o
apple-pmp-y := pmp.o pmp-export.o pmp-display.o pmp-telemetry.o
obj-$(CONFIG_APPLE_PMP_T8103) += pmp-t8103.o
obj-$(CONFIG_APPLE_T8132_PLATFORM_HANDOFF) += t8132-platform-handoff.o t8132-platform-data.dtb.o
obj-$(CONFIG_APPLE_T8132_PLATFORM_KUNIT_TEST) += t8132-platform-test.o

obj-$(CONFIG_APPLE_MCC) += apple-mcc.o
apple-mcc-y := mcc.o

obj-$(CONFIG_APPLE_CLPC) += clpc.o

obj-$(CONFIG_APPLE_REGVIEW) += apple-regview.o
apple-regview-y := regview.o
obj-$(CONFIG_APPLE_REGVIEW_KUNIT_TEST) += regview-test.o

obj-$(CONFIG_APPLE_ADT_SYSFS) += adt-sysfs.o
obj-$(CONFIG_APPLE_ADT_SYSFS_KUNIT_TEST) += adt-sysfs-test.o

obj-$(CONFIG_APPLE_AURORA_BOOT_SECURITY) += aurora-boot-security.o
obj-$(CONFIG_APPLE_AURA_HIBERNATE) += aura-hibernate.o
ifeq ($(CONFIG_APPLE_AURORA_BOOT_SECURITY_KUNIT_TEST),m)
obj-m += aurora-boot-security-test.o
endif
