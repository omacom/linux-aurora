# SPDX-License-Identifier: GPL-2.0
CFLAGS_trace.o				:= -I$(src)

obj-$(CONFIG_TYPEC_TPS6598X_CORE)	+= tps6598x-core.o
tps6598x-core-y				:= core.o
tps6598x-core-$(CONFIG_TRACING)		+= trace.o
tps6598x-core-$(CONFIG_DEBUG_FS)	+= debugfs.o

obj-$(CONFIG_TYPEC_TPS6598X)		+= tps6598x.o
tps6598x-y				:= i2c.o

obj-$(CONFIG_TYPEC_SN201202X)		+= sn201202x.o
sn201202x-y				:= spmi.o

obj-$(CONFIG_TYPEC_TIPD_KUNIT_TEST) += cd321x-pm-test.o cd321x-tbt-test.o \
					   cd321x-irq-test.o cd321x-mux-test.o cd321x-dp-test.o \
					   tipd-key-test.o tipd-pr-swap-test.o \
					   tipd-pd-contract-test.o tipd-charger-veto-test.o
obj-$(CONFIG_TYPEC_SN201202X_KUNIT_TEST) += sn201202x-pm-test.o
