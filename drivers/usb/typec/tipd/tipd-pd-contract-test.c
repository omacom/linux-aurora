// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests for Apple CD321x/SN201202x active PD contract and partner source PDOs
 */

#include <kunit/device.h>
#include <kunit/test.h>
#include <linux/module.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/unaligned.h>
#include <linux/usb/pd.h>
#include <linux/usb/typec.h>
#include <linux/workqueue.h>

#include "tps6598x.h"

#define TEST_REG_INT_EVENT1		0x14
#define TEST_REG_INT_CLEAR1		0x18
#define TEST_REG_STATUS			0x1a
#define TEST_REG_RX_SOURCE_CAPS		0x30
#define TEST_REG_ACTIVE_CONTRACT_RDO	0x35
#define TEST_REG_POWER_STATUS		0x3f
#define TEST_REG_RX_IDENTITY_SOP	0x48
#define TEST_REG_DATA_STATUS		0x5f

#define TEST_PWR_PD_SINK	(FIELD_PREP(TPS_POWER_STATUS_CONNECTION_MASK, 1) | \
				 FIELD_PREP(TPS_POWER_STATUS_SOURCESINK_MASK, 1) | \
				 FIELD_PREP(TPS_POWER_STATUS_TYPEC_CURRENT_MASK, \
					    TPS_POWER_STATUS_TYPEC_CURRENT_PD))
#define TEST_PWR_PD_SOURCE	(FIELD_PREP(TPS_POWER_STATUS_CONNECTION_MASK, 1) | \
				 FIELD_PREP(TPS_POWER_STATUS_TYPEC_CURRENT_MASK, \
					    TPS_POWER_STATUS_TYPEC_CURRENT_PD))
#define TEST_PWR_TYPEC(curr)	(FIELD_PREP(TPS_POWER_STATUS_CONNECTION_MASK, 1) | \
				 FIELD_PREP(TPS_POWER_STATUS_SOURCESINK_MASK, 1) | \
				 FIELD_PREP(TPS_POWER_STATUS_TYPEC_CURRENT_MASK, (curr)))

struct tipd_pd_test_ctrl {
	u64 latched;
	u32 status;
	u32 data_status;
	u16 pwr_status;
	__le32 contract[2];
	u8 rx_source_caps[1 + PDO_MAX_OBJECTS * sizeof(__le32)];
	int contract_err;
	int caps_err;
};

struct tipd_pd_test_ctx {
	struct cd321x cd;
	struct tipd_pd_test_ctrl ctrl;
};

static int tipd_pd_test_reg_read(void *context, const void *reg, size_t reg_size,
				 void *val, size_t val_size)
{
	struct tipd_pd_test_ctrl *ctrl = context;

	memset(val, 0, val_size);
	switch (*(const u8 *)reg) {
	case TEST_REG_INT_EVENT1:
		memcpy(val, &ctrl->latched, min(val_size, sizeof(ctrl->latched)));
		break;
	case TEST_REG_STATUS:
		memcpy(val, &ctrl->status, min(val_size, sizeof(ctrl->status)));
		break;
	case TEST_REG_POWER_STATUS:
		memcpy(val, &ctrl->pwr_status, min(val_size, sizeof(ctrl->pwr_status)));
		break;
	case TEST_REG_DATA_STATUS:
		memcpy(val, &ctrl->data_status, min(val_size, sizeof(ctrl->data_status)));
		break;
	case TEST_REG_ACTIVE_CONTRACT_RDO:
		if (ctrl->contract_err)
			return ctrl->contract_err;
		memcpy(val, ctrl->contract, min(val_size, sizeof(ctrl->contract)));
		break;
	case TEST_REG_RX_SOURCE_CAPS:
		if (ctrl->caps_err)
			return ctrl->caps_err;
		memcpy(val, ctrl->rx_source_caps,
		       min(val_size, sizeof(ctrl->rx_source_caps)));
		break;
	case TEST_REG_RX_IDENTITY_SOP:
		break;
	}

	return 0;
}

static int tipd_pd_test_reg_write(void *context, const void *data, size_t count)
{
	struct tipd_pd_test_ctrl *ctrl = context;
	const u8 *buf = data;

	if (buf[0] == TEST_REG_INT_CLEAR1 && count >= 1 + sizeof(u64)) {
		u64 clear;

		memcpy(&clear, buf + 1, sizeof(clear));
		ctrl->latched &= ~clear;
	}

	return 0;
}

static const struct regmap_bus tipd_pd_test_bus = {
	.read = tipd_pd_test_reg_read,
	.write = tipd_pd_test_reg_write,
	.reg_format_endian_default = REGMAP_ENDIAN_NATIVE,
	.val_format_endian_default = REGMAP_ENDIAN_NATIVE,
};

static void tipd_pd_test_cleanup(void *data)
{
	struct tipd_pd_test_ctx *ctx = data;

	cd321x_stop_work(&ctx->cd);
	tps6598x_unregister_partner_pd(&ctx->cd.tps);
	if (!IS_ERR(ctx->cd.tps.partner))
		typec_unregister_partner(ctx->cd.tps.partner);
	ctx->cd.tps.partner = NULL;
	typec_unregister_port(ctx->cd.tps.port);
}

static struct tipd_pd_test_ctx *tipd_pd_test_fixture(struct kunit *test,
						     enum tipd_hw_variant variant)
{
	struct typec_capability cap = {
		.type = TYPEC_PORT_DRP,
		.data = TYPEC_PORT_DRD,
		.prefer_role = TYPEC_NO_PREFERRED_ROLE,
	};
	struct tipd_pd_test_ctx *ctx;
	struct device *dev;

	dev = kunit_device_register(test, "tipd-pd-contract-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);

	mutex_init(&ctx->cd.tps.lock);
	ctx->cd.tps.dev = dev;
	ctx->cd.tps.data = tipd_hw_variants[variant];
	ctx->cd.tps.regmap = devm_regmap_init(dev, &tipd_pd_test_bus, &ctx->ctrl,
					      &tps6598x_regmap_config);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, ctx->cd.tps.regmap);

	cd321x_init_work(&ctx->cd);
	ctx->cd.pm.phase = CD321X_PM_RUNNING;

	KUNIT_ASSERT_EQ(test, devm_tps6598_psy_register(&ctx->cd.tps), 0);

	cap.driver_data = &ctx->cd.tps;
	ctx->cd.tps.port = typec_register_port(dev, &cap);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, ctx->cd.tps.port);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, tipd_pd_test_cleanup, ctx),
			0);

	return ctx;
}

static void tipd_pd_test_set_caps(struct tipd_pd_test_ctrl *ctrl,
				  const u32 *pdos, unsigned int nr)
{
	unsigned int i;

	memset(ctrl->rx_source_caps, 0, sizeof(ctrl->rx_source_caps));
	ctrl->rx_source_caps[0] = nr;
	for (i = 0; i < nr; i++)
		put_unaligned_le32(pdos[i],
				   &ctrl->rx_source_caps[1 + i * sizeof(__le32)]);
}

static int tipd_pd_test_psy_prop(struct power_supply *psy,
				 enum power_supply_property psp, int *out)
{
	union power_supply_propval val = { };
	int ret;

	ret = power_supply_get_property(psy, psp, &val);
	if (!ret)
		*out = val.intval;
	return ret;
}

static void tipd_pd_contract_fixed_test(struct kunit *test)
{
	struct tipd_pd_contract c;

	/* J616s MagSafe 9 V / 2.20 A active contract */
	tipd_decode_pd_contract(TEST_PWR_PD_SINK, 0x254370dc, 0x0002d0dc, &c);
	KUNIT_EXPECT_EQ(test, c.voltage_uv, 9000000);
	KUNIT_EXPECT_EQ(test, c.current_now_ua, 2200000);
	KUNIT_EXPECT_EQ(test, c.current_max_ua, 2200000);

	/*
	 * J615 MagSafe 20 V / 2.99 A with CAP_MISMATCH (RDO max 3.60 A > PDO
	 * max 2.99 A): current_max must reflect the source PDO cap, not RDO max.
	 */
	tipd_decode_pd_contract(TEST_PWR_PD_SINK, 0x4504ad68, 0x0006412b, &c);
	KUNIT_EXPECT_EQ(test, c.voltage_uv, 20000000);
	KUNIT_EXPECT_EQ(test, c.current_now_ua, 2990000);
	KUNIT_EXPECT_EQ(test, c.current_max_ua, 2990000);

	/* Standby sink (operating current 0 mA on a 5 V / 1.5 A PDO) */
	tipd_decode_pd_contract(TEST_PWR_PD_SINK, 0x13c00000, 0x2f019096, &c);
	KUNIT_EXPECT_EQ(test, c.voltage_uv, 5000000);
	KUNIT_EXPECT_EQ(test, c.current_now_ua, 0);
	KUNIT_EXPECT_EQ(test, c.current_max_ua, 1500000);

	/* Sourcing port with active 5 V / 1.5 A contract */
	tipd_decode_pd_contract(TEST_PWR_PD_SOURCE, 0x1782592c, 0x27019096, &c);
	KUNIT_EXPECT_EQ(test, c.voltage_uv, 5000000);
	KUNIT_EXPECT_EQ(test, c.current_now_ua, 1500000);
	KUNIT_EXPECT_EQ(test, c.current_max_ua, 1500000);
}

static void tipd_pd_contract_var_batt_apdo_test(struct kunit *test)
{
	struct tipd_pd_contract c;
	u32 pdo, rdo;

	/* Variable supply: 5..12 V, 3 A max, 1.8 A operating */
	pdo = PDO_VAR(5000, 12000, 3000);
	rdo = RDO_FIXED(2, 1800, 3000, 0);
	tipd_decode_pd_contract(TEST_PWR_PD_SINK, rdo, pdo, &c);
	KUNIT_EXPECT_EQ(test, c.voltage_uv, 5000000);
	KUNIT_EXPECT_EQ(test, c.current_now_ua, 1800000);
	KUNIT_EXPECT_EQ(test, c.current_max_ua, 3000000);

	/* Battery supply: 5..15 V, 15 W max, 10 W operating */
	pdo = PDO_BATT(5000, 15000, 15000);
	rdo = RDO_BATT(3, 10000, 15000, 0);
	tipd_decode_pd_contract(TEST_PWR_PD_SINK, rdo, pdo, &c);
	KUNIT_EXPECT_EQ(test, c.voltage_uv, 5000000);
	KUNIT_EXPECT_EQ(test, c.current_now_ua, 2000000);
	KUNIT_EXPECT_EQ(test, c.current_max_ua, 3000000);

	/* Battery supply with zero min voltage must not divide by zero */
	pdo = PDO_BATT(0, 15000, 15000);
	tipd_decode_pd_contract(TEST_PWR_PD_SINK, rdo, pdo, &c);
	KUNIT_EXPECT_EQ(test, c.voltage_uv, 0);
	KUNIT_EXPECT_EQ(test, c.current_now_ua, 0);
	KUNIT_EXPECT_EQ(test, c.current_max_ua, 0);

	/* PPS APDO: 3.3..11 V, 3 A max, requesting 9.2 V / 2.5 A */
	pdo = PDO_PPS_APDO(3300, 11000, 3000);
	rdo = RDO_PROG(4, 9200, 2500, 0);
	tipd_decode_pd_contract(TEST_PWR_PD_SINK, rdo, pdo, &c);
	KUNIT_EXPECT_EQ(test, c.voltage_uv, 9200000);
	KUNIT_EXPECT_EQ(test, c.current_now_ua, 2500000);
	KUNIT_EXPECT_EQ(test, c.current_max_ua, 3000000);

	/* EPR AVS APDO: 15..28 V, 140 W PDP, requesting 28 V / 4.5 A */
	pdo = (u32)PDO_TYPE(PDO_TYPE_APDO) | PDO_APDO_TYPE(APDO_TYPE_EPR_AVS) |
	      FIELD_PREP(PDO_EPR_AVS_APDO_MIN_VOLT, 150) |
	      FIELD_PREP(PDO_EPR_AVS_APDO_MAX_VOLT, 280) |
	      FIELD_PREP(PDO_EPR_AVS_APDO_PDP, 140);
	rdo = RDO_AVS(5, 28000, 4500, 0);
	tipd_decode_pd_contract(TEST_PWR_PD_SINK, rdo, pdo, &c);
	KUNIT_EXPECT_EQ(test, c.voltage_uv, 28000000);
	KUNIT_EXPECT_EQ(test, c.current_now_ua, 4500000);
	KUNIT_EXPECT_EQ(test, c.current_max_ua, 5000000);

	/* SPR AVS APDO: tier 1 (9..15 V, 3 A) and tier 2 (15..20 V, 2.25 A) */
	pdo = (u32)PDO_TYPE(PDO_TYPE_APDO) | PDO_APDO_TYPE(APDO_TYPE_SPR_AVS) |
	      FIELD_PREP(PDO_SPR_AVS_APDO_9V_TO_15V_MAX_CURR, 300) |
	      FIELD_PREP(PDO_SPR_AVS_APDO_15V_TO_20V_MAX_CURR, 225);
	rdo = RDO_AVS(6, 12000, 2000, 0);
	tipd_decode_pd_contract(TEST_PWR_PD_SINK, rdo, pdo, &c);
	KUNIT_EXPECT_EQ(test, c.voltage_uv, 12000000);
	KUNIT_EXPECT_EQ(test, c.current_now_ua, 2000000);
	KUNIT_EXPECT_EQ(test, c.current_max_ua, 3000000);

	rdo = RDO_AVS(6, 18000, 2000, 0);
	tipd_decode_pd_contract(TEST_PWR_PD_SINK, rdo, pdo, &c);
	KUNIT_EXPECT_EQ(test, c.voltage_uv, 18000000);
	KUNIT_EXPECT_EQ(test, c.current_now_ua, 2000000);
	KUNIT_EXPECT_EQ(test, c.current_max_ua, 2250000);
}

static void tipd_pd_contract_non_pd_and_unplugged_test(struct kunit *test)
{
	struct tipd_pd_contract c;

	/* Unplugged must always return zero even with stale RDO/PDO values */
	tipd_decode_pd_contract(0, 0x254370dc, 0x0002d0dc, &c);
	KUNIT_EXPECT_EQ(test, c.voltage_uv, 0);
	KUNIT_EXPECT_EQ(test, c.current_now_ua, 0);
	KUNIT_EXPECT_EQ(test, c.current_max_ua, 0);

	/* PD mode with empty PDO register returns zero */
	tipd_decode_pd_contract(TEST_PWR_PD_SINK, 0x254370dc, 0, &c);
	KUNIT_EXPECT_EQ(test, c.voltage_uv, 0);
	KUNIT_EXPECT_EQ(test, c.current_now_ua, 0);
	KUNIT_EXPECT_EQ(test, c.current_max_ua, 0);

	/* Non-PD Type-C current levels */
	tipd_decode_pd_contract(TEST_PWR_TYPEC(TPS_POWER_STATUS_TYPEC_CURRENT_USB),
				0, 0, &c);
	KUNIT_EXPECT_EQ(test, c.voltage_uv, 5000000);
	KUNIT_EXPECT_EQ(test, c.current_now_ua, 500000);
	KUNIT_EXPECT_EQ(test, c.current_max_ua, 500000);

	tipd_decode_pd_contract(TEST_PWR_TYPEC(TPS_POWER_STATUS_TYPEC_CURRENT_1A5),
				0, 0, &c);
	KUNIT_EXPECT_EQ(test, c.voltage_uv, 5000000);
	KUNIT_EXPECT_EQ(test, c.current_now_ua, 1500000);
	KUNIT_EXPECT_EQ(test, c.current_max_ua, 1500000);

	tipd_decode_pd_contract(TEST_PWR_TYPEC(TPS_POWER_STATUS_TYPEC_CURRENT_3A0),
				0, 0, &c);
	KUNIT_EXPECT_EQ(test, c.voltage_uv, 5000000);
	KUNIT_EXPECT_EQ(test, c.current_now_ua, 3000000);
	KUNIT_EXPECT_EQ(test, c.current_max_ua, 3000000);
}

static void tipd_parse_rx_source_caps_test(struct kunit *test)
{
	u8 buf[1 + PDO_MAX_OBJECTS * sizeof(__le32)] = { };
	u32 pdos[PDO_MAX_OBJECTS];

	KUNIT_EXPECT_EQ(test, tipd_parse_rx_source_caps(NULL, 0, pdos), 0U);
	KUNIT_EXPECT_EQ(test, tipd_parse_rx_source_caps(buf, 0, pdos), 0U);
	KUNIT_EXPECT_EQ(test, tipd_parse_rx_source_caps(buf, sizeof(buf), pdos), 0U);

	/* J616s MagSafe 2-PDO capture; upper bits in count byte are masked */
	buf[0] = 0xf2;
	put_unaligned_le32(0x08019128, &buf[1]);
	put_unaligned_le32(0x0002d0dc, &buf[5]);
	put_unaligned_le32(0xdeadbeef, &buf[9]);
	KUNIT_EXPECT_EQ(test, tipd_parse_rx_source_caps(buf, sizeof(buf), pdos), 2U);
	KUNIT_EXPECT_EQ(test, pdos[0], 0x08019128U);
	KUNIT_EXPECT_EQ(test, pdos[1], 0x0002d0dcU);
	KUNIT_EXPECT_EQ(test, pdos[2], 0U);

	/* Truncated buffer clamps count to available complete PDOs */
	buf[0] = 4;
	KUNIT_EXPECT_EQ(test, tipd_parse_rx_source_caps(buf, 1 + sizeof(__le32), pdos), 1U);
	KUNIT_EXPECT_EQ(test, pdos[0], 0x08019128U);
	KUNIT_EXPECT_EQ(test, pdos[1], 0U);

	/* Zero PDO stops parsing early so pd class sees contiguous PDOs */
	buf[0] = 3;
	put_unaligned_le32(0x08019128, &buf[1]);
	put_unaligned_le32(0, &buf[5]);
	put_unaligned_le32(0x0002d0dc, &buf[9]);
	KUNIT_EXPECT_EQ(test, tipd_parse_rx_source_caps(buf, sizeof(buf), pdos), 1U);
	KUNIT_EXPECT_EQ(test, pdos[0], 0x08019128U);
	KUNIT_EXPECT_EQ(test, pdos[1], 0U);
}

static void tipd_pd_contract_lifecycle_test(struct kunit *test)
{
	static const u32 magsafe_20w[] = { 0x08019128, 0x0002d0dc };
	static const u32 magsafe_60w[] = {
		0x08019128, 0x0002d12a, 0x0004b12b, 0x0006412b,
	};
	struct tipd_pd_test_ctx *ctx = tipd_pd_test_fixture(test, TIPD_VARIANT_SN201202X);
	struct tps6598x *tps = &ctx->cd.tps;
	struct typec_partner *partner;
	int val = -1;

	/* 1. Initial plug: MagSafe 9 V / 2.20 A with 2 source PDOs */
	ctx->ctrl.status = TPS_STATUS_PLUG_PRESENT;
	ctx->ctrl.pwr_status = TEST_PWR_PD_SINK;
	ctx->ctrl.contract[0] = cpu_to_le32(0x254370dc);
	ctx->ctrl.contract[1] = cpu_to_le32(0x0002d0dc);
	tipd_pd_test_set_caps(&ctx->ctrl, magsafe_20w, ARRAY_SIZE(magsafe_20w));
	ctx->ctrl.latched = APPLE_CD_REG_INT_PLUG_EVENT |
			    APPLE_CD_REG_INT_POWER_STATUS_UPDATE;

	KUNIT_ASSERT_EQ(test, tps->data->irq_handler(1, tps), IRQ_HANDLED);
	flush_delayed_work(&ctx->cd.update_work);

	KUNIT_ASSERT_EQ(test, tipd_pd_test_psy_prop(tps->psy, POWER_SUPPLY_PROP_ONLINE, &val), 0);
	KUNIT_EXPECT_EQ(test, val, 1);
	KUNIT_ASSERT_EQ(test, tipd_pd_test_psy_prop(tps->psy, POWER_SUPPLY_PROP_USB_TYPE, &val), 0);
	KUNIT_EXPECT_EQ(test, val, POWER_SUPPLY_USB_TYPE_PD);
	KUNIT_ASSERT_EQ(test, tipd_pd_test_psy_prop(tps->psy, POWER_SUPPLY_PROP_VOLTAGE_NOW, &val), 0);
	KUNIT_EXPECT_EQ(test, val, 9000000);
	KUNIT_ASSERT_EQ(test, tipd_pd_test_psy_prop(tps->psy, POWER_SUPPLY_PROP_CURRENT_NOW, &val), 0);
	KUNIT_EXPECT_EQ(test, val, 2200000);
	KUNIT_ASSERT_EQ(test, tipd_pd_test_psy_prop(tps->psy, POWER_SUPPLY_PROP_CURRENT_MAX, &val), 0);
	KUNIT_EXPECT_EQ(test, val, 2200000);

	KUNIT_ASSERT_NOT_NULL(test, tps->partner);
	partner = tps->partner;
	KUNIT_ASSERT_NOT_NULL(test, tps->partner_pd);
	KUNIT_ASSERT_NOT_NULL(test, tps->partner_source_caps);
	KUNIT_EXPECT_EQ(test, ctx->cd.cur_nr_source_caps, 2U);
	KUNIT_EXPECT_EQ(test, ctx->cd.cur_source_caps[0], magsafe_20w[0]);
	KUNIT_EXPECT_EQ(test, ctx->cd.cur_source_caps[1], magsafe_20w[1]);

	/* 2. Contract renegotiation to 20 V / 2.99 A and 4 source PDOs */
	ctx->ctrl.contract[0] = cpu_to_le32(0x4504ad68);
	ctx->ctrl.contract[1] = cpu_to_le32(0x0006412b);
	tipd_pd_test_set_caps(&ctx->ctrl, magsafe_60w, ARRAY_SIZE(magsafe_60w));
	ctx->ctrl.latched = APPLE_CD_REG_INT_POWER_STATUS_UPDATE;

	KUNIT_ASSERT_EQ(test, tps->data->irq_handler(1, tps), IRQ_HANDLED);
	flush_delayed_work(&ctx->cd.update_work);

	KUNIT_ASSERT_EQ(test, tipd_pd_test_psy_prop(tps->psy, POWER_SUPPLY_PROP_VOLTAGE_NOW, &val), 0);
	KUNIT_EXPECT_EQ(test, val, 20000000);
	KUNIT_ASSERT_EQ(test, tipd_pd_test_psy_prop(tps->psy, POWER_SUPPLY_PROP_CURRENT_NOW, &val), 0);
	KUNIT_EXPECT_EQ(test, val, 2990000);
	KUNIT_ASSERT_EQ(test, tipd_pd_test_psy_prop(tps->psy, POWER_SUPPLY_PROP_CURRENT_MAX, &val), 0);
	KUNIT_EXPECT_EQ(test, val, 2990000);
	KUNIT_EXPECT_PTR_EQ(test, tps->partner, partner);
	KUNIT_ASSERT_NOT_NULL(test, tps->partner_pd);
	KUNIT_ASSERT_NOT_NULL(test, tps->partner_source_caps);
	KUNIT_EXPECT_EQ(test, ctx->cd.cur_nr_source_caps, 4U);
	KUNIT_EXPECT_EQ(test, ctx->cd.cur_source_caps[3], magsafe_60w[3]);

	/* 3. Unplug clears power_supply telemetry and unregisters partner PD */
	ctx->ctrl.status = 0;
	ctx->ctrl.pwr_status = 0;
	ctx->ctrl.latched = APPLE_CD_REG_INT_PLUG_EVENT;

	KUNIT_ASSERT_EQ(test, tps->data->irq_handler(1, tps), IRQ_HANDLED);
	flush_delayed_work(&ctx->cd.update_work);

	KUNIT_ASSERT_EQ(test, tipd_pd_test_psy_prop(tps->psy, POWER_SUPPLY_PROP_ONLINE, &val), 0);
	KUNIT_EXPECT_EQ(test, val, 0);
	KUNIT_ASSERT_EQ(test, tipd_pd_test_psy_prop(tps->psy, POWER_SUPPLY_PROP_VOLTAGE_NOW, &val), 0);
	KUNIT_EXPECT_EQ(test, val, 0);
	KUNIT_ASSERT_EQ(test, tipd_pd_test_psy_prop(tps->psy, POWER_SUPPLY_PROP_CURRENT_NOW, &val), 0);
	KUNIT_EXPECT_EQ(test, val, 0);
	KUNIT_ASSERT_EQ(test, tipd_pd_test_psy_prop(tps->psy, POWER_SUPPLY_PROP_CURRENT_MAX, &val), 0);
	KUNIT_EXPECT_EQ(test, val, 0);
	KUNIT_EXPECT_NULL(test, tps->partner);
	KUNIT_EXPECT_NULL(test, tps->partner_pd);
	KUNIT_EXPECT_NULL(test, tps->partner_source_caps);
	KUNIT_EXPECT_EQ(test, ctx->cd.cur_nr_source_caps, 0U);
}

static void tipd_pd_contract_reg_error_nonfatal_test(struct kunit *test)
{
	struct tipd_pd_test_ctx *ctx = tipd_pd_test_fixture(test, TIPD_VARIANT_CD321X);
	struct tps6598x *tps = &ctx->cd.tps;
	int val = -1;

	/* Errors reading 0x35 or 0x30 must not block partner registration */
	ctx->ctrl.status = TPS_STATUS_PLUG_PRESENT;
	ctx->ctrl.pwr_status = TEST_PWR_PD_SINK;
	ctx->ctrl.contract_err = -EIO;
	ctx->ctrl.caps_err = -EIO;
	ctx->ctrl.latched = APPLE_CD_REG_INT_PLUG_EVENT;

	KUNIT_ASSERT_EQ(test, tps->data->irq_handler(1, tps), IRQ_HANDLED);
	flush_delayed_work(&ctx->cd.update_work);

	KUNIT_ASSERT_NOT_NULL(test, tps->partner);
	KUNIT_EXPECT_NULL(test, tps->partner_pd);
	KUNIT_EXPECT_NULL(test, tps->partner_source_caps);
	KUNIT_ASSERT_EQ(test, tipd_pd_test_psy_prop(tps->psy, POWER_SUPPLY_PROP_ONLINE, &val), 0);
	KUNIT_EXPECT_EQ(test, val, 1);
	KUNIT_ASSERT_EQ(test, tipd_pd_test_psy_prop(tps->psy, POWER_SUPPLY_PROP_VOLTAGE_NOW, &val), 0);
	KUNIT_EXPECT_EQ(test, val, 0);
}

static void tipd_pd_contract_non_apple_psy_unchanged_test(struct kunit *test)
{
	struct device *dev;
	struct tps6598x *tps;
	int val = 0;

	dev = kunit_device_register(test, "tipd-non-apple-psy-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	tps = kunit_kzalloc(test, sizeof(*tps), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, tps);

	tps->dev = dev;
	tps->data = tipd_hw_variants[TIPD_VARIANT_TPS6598X];
	KUNIT_ASSERT_EQ(test, devm_tps6598_psy_register(tps), 0);

	KUNIT_EXPECT_EQ(test, tps->psy_desc.num_properties, 2U);
	KUNIT_EXPECT_EQ(test, tipd_pd_test_psy_prop(tps->psy, POWER_SUPPLY_PROP_ONLINE, &val), 0);
}

static struct kunit_case tipd_pd_contract_test_cases[] = {
	KUNIT_CASE(tipd_pd_contract_fixed_test),
	KUNIT_CASE(tipd_pd_contract_var_batt_apdo_test),
	KUNIT_CASE(tipd_pd_contract_non_pd_and_unplugged_test),
	KUNIT_CASE(tipd_parse_rx_source_caps_test),
	KUNIT_CASE(tipd_pd_contract_lifecycle_test),
	KUNIT_CASE(tipd_pd_contract_reg_error_nonfatal_test),
	KUNIT_CASE(tipd_pd_contract_non_apple_psy_unchanged_test),
	{}
};

static struct kunit_suite tipd_pd_contract_test_suite = {
	.name = "tipd-pd-contract",
	.test_cases = tipd_pd_contract_test_cases,
};

kunit_test_suite(tipd_pd_contract_test_suite);

MODULE_IMPORT_NS("EXPORTED_FOR_KUNIT_TESTING");
MODULE_DESCRIPTION("KUnit tests for Apple CD321x/SN201202x PD contract and source PDOs");
MODULE_LICENSE("GPL");
