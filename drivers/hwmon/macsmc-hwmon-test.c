// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * KUnit tests for the Apple SMC hwmon driver: channel numbering of the
 * temperature sensors, which thermal zones depend on, and manual fan control
 * by userspace.
 *
 * Included by macsmc-hwmon.c.
 */

#include <kunit/static_stub.h>
#include <kunit/test.h>

/* What macsmc_hwmon_create_sensor() leaves behind for one node. */
static void macsmc_hwmon_test_add(struct macsmc_hwmon_sensors *temp,
				  const char *key, int create_ret)
{
	struct macsmc_hwmon_sensor *sensor = &temp->sensors[temp->count];

	sensor->macsmc_key = _SMC_KEY(key);
	strscpy_pad(sensor->label, key, sizeof(sensor->label));
	macsmc_hwmon_add_temp_channel(temp, create_ret);
}

/* A node that fails to set up keeps its channel; later channels do not move. */
static void macsmc_hwmon_test_failed_temp_keeps_slot(struct kunit *test)
{
	struct macsmc_hwmon_sensor sensors[3] = {};
	struct macsmc_hwmon hwmon = {
		.temp = { .sensors = sensors },
	};
	u32 configs[ARRAY_SIZE(sensors) + 1] = {};

	macsmc_hwmon_test_add(&hwmon.temp, "Te05", 0);
	macsmc_hwmon_test_add(&hwmon.temp, "Te0S", -EINVAL);
	macsmc_hwmon_test_add(&hwmon.temp, "Tp01", 0);

	KUNIT_ASSERT_EQ(test, hwmon.temp.count, 3);
	KUNIT_EXPECT_EQ(test, sensors[0].macsmc_key, _SMC_KEY("Te05"));
	KUNIT_EXPECT_EQ(test, sensors[2].macsmc_key, _SMC_KEY("Tp01"));

	KUNIT_EXPECT_EQ(test, macsmc_hwmon_is_visible(&hwmon, hwmon_temp,
						      hwmon_temp_input, 0), 0444);
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_is_visible(&hwmon, hwmon_temp,
						      hwmon_temp_input, 1), 0);
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_is_visible(&hwmon, hwmon_temp,
						      hwmon_temp_label, 1), 0);
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_is_visible(&hwmon, hwmon_temp,
						      hwmon_temp_input, 2), 0444);

	/* A zero entry would end the channel list at the failed sensor. */
	macsmc_hwmon_populate_configs(configs, &hwmon.temp);
	KUNIT_EXPECT_NE(test, configs[0], 0);
	KUNIT_EXPECT_NE(test, configs[1], 0);
	KUNIT_EXPECT_NE(test, configs[2], 0);
	KUNIT_EXPECT_EQ(test, configs[3], 0);
}

static void macsmc_hwmon_test_temp_label(struct kunit *test)
{
	struct macsmc_hwmon_sensor sensors[2] = {};
	struct macsmc_hwmon hwmon = {
		.temp = { .sensors = sensors },
	};

	macsmc_hwmon_test_add(&hwmon.temp, "Tp05", 0);
	sensors[1].macsmc_key = _SMC_KEY("Tp09");
	macsmc_hwmon_add_temp_channel(&hwmon.temp, 0);

	KUNIT_ASSERT_EQ(test, hwmon.temp.count, 2);
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_is_visible(&hwmon, hwmon_temp,
						      hwmon_temp_label, 0), 0444);
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_is_visible(&hwmon, hwmon_temp,
						      hwmon_temp_label, 1), 0);
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_is_visible(&hwmon, hwmon_temp,
						      hwmon_temp_input, 1), 0444);
}

/* The channel a gated die key joins the zone through (see populate_sensors). */
static void macsmc_hwmon_test_find_temp(struct kunit *test)
{
	struct macsmc_hwmon_sensor sensors[3] = {};
	struct macsmc_hwmon hwmon = {
		.temp = { .sensors = sensors },
	};

	macsmc_hwmon_test_add(&hwmon.temp, "Te05", 0);
	macsmc_hwmon_test_add(&hwmon.temp, "Tg0e", -EINVAL);
	macsmc_hwmon_test_add(&hwmon.temp, "Tg0f", 0);

	KUNIT_EXPECT_PTR_EQ(test, macsmc_hwmon_find_temp(&hwmon, SMC_KEY(Tg0f)),
			    &sensors[2]);
	KUNIT_EXPECT_PTR_EQ(test, macsmc_hwmon_find_temp(&hwmon, SMC_KEY(Te05)),
			    &sensors[0]);
	/* A node that failed to set up has no key and takes no die key. */
	KUNIT_EXPECT_NULL(test, macsmc_hwmon_find_temp(&hwmon, SMC_KEY(Tg0e)));
	KUNIT_EXPECT_NULL(test, macsmc_hwmon_find_temp(&hwmon, SMC_KEY(Tp01)));
}

#if IS_ENABLED(CONFIG_THERMAL) && IS_ENABLED(CONFIG_MFD_MACSMC_KUNIT_TEST)
#define DIE_TEST_F4_607	0x40936c8b	/* 4.607f, a GPU key with the GPU off */
#define DIE_TEST_F40	0x42200000	/* 40.0f */
#define DIE_TEST_F45_5	0x42360000	/* 45.5f */
#define DIE_TEST_F50	0x42480000	/* 50.0f */
#define DIE_TEST_FNEG127 0xc2fe0000	/* -127.0f, below lower die bound */
#define DIE_TEST_F151	0x43170000	/* 151.0f, above upper die bound */
#define DIE_TEST_FNAN	0x7fc00000	/* NaN, unavailable reading */

static u32 die_test_gpu;
static u32 die_test_opt_val;
static int die_test_opt_err;

static int die_test_read(struct apple_smc *smc, smc_key key, void *buf, size_t size)
{
	u32 value;

	switch (key) {
	case __SMC_KEY('T', 'g', '0', 'f'):
		value = die_test_gpu;
		break;
	case __SMC_KEY('T', 'e', '0', '5'):
		value = DIE_TEST_F40;
		break;
	case __SMC_KEY('T', 'p', '0', '1'):
		value = DIE_TEST_F45_5;
		break;
	case __SMC_KEY('T', 'p', '0', 'n'):
		if (die_test_opt_err)
			return die_test_opt_err;
		value = die_test_opt_val;
		break;
	default:
		return -EINVAL;
	}
	memcpy(buf, &value, min(size, sizeof(value)));
	return size;
}

static void die_test_sensor(struct macsmc_hwmon_sensor *sensor, smc_key key)
{
	sensor->macsmc_key = key;
	sensor->info.type_code = __SMC_KEY('f', 'l', 't', ' ');
	sensor->info.size = 4;
	sensor->die = true;
}

/* A GPU key below its no-data threshold is left out of the SoC die zone. */
static void macsmc_hwmon_test_die_skips_no_data(struct kunit *test)
{
	struct {
		struct apple_smc smc;
		struct macsmc_hwmon_sensor sensors[3];
		struct macsmc_hwmon hwmon;
	} *ctx;
	struct macsmc_hwmon_sensor *sensors;
	struct macsmc_hwmon *hwmon;
	int temp = 0;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	sensors = ctx->sensors;
	hwmon = &ctx->hwmon;
	hwmon->smc = &ctx->smc;
	hwmon->temp.sensors = sensors;
	hwmon->temp.count = 3;

	mutex_init(&hwmon->die_lock);
	die_test_sensor(&sensors[0], SMC_KEY(Tg0f));
	sensors[0].has_no_data_below = true;
	sensors[0].no_data_below = 10000;
	die_test_sensor(&sensors[1], SMC_KEY(Te05));
	die_test_sensor(&sensors[2], SMC_KEY(Tp01));
	kunit_activate_static_stub(test, apple_smc_read, die_test_read);

	/* GPU off: the placeholder neither fails the zone nor counts. */
	die_test_gpu = DIE_TEST_F4_607;
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_die_hottest(hwmon, &temp), 0);
	KUNIT_EXPECT_EQ(test, temp, 45500);

	/* GPU on and hottest: it counts. */
	die_test_gpu = DIE_TEST_F50;
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_die_hottest(hwmon, &temp), 0);
	KUNIT_EXPECT_EQ(test, temp, 50000);

	/* Only powered-down sensors: no data. */
	hwmon->temp.count = 1;
	die_test_gpu = DIE_TEST_F4_607;
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_die_hottest(hwmon, &temp), -ENODATA);
}

/*
 * A die sensor that has never returned a valid reading (e.g. a fused-off core
 * on a binned SKU, or a brief boot-time glitch) is skipped while other sensors
 * are live, joins as soon as it returns a valid reading, and fails the zone
 * strictly if it breaks or goes out of range afterwards.
 */
static void macsmc_hwmon_test_die_never_valid_and_recovery(struct kunit *test)
{
	struct {
		struct apple_smc smc;
		struct device dev;
		struct macsmc_hwmon_sensor sensors[3];
		struct macsmc_hwmon hwmon;
	} *ctx;
	int temp = 0;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	ctx->hwmon.dev = &ctx->dev;
	ctx->hwmon.smc = &ctx->smc;
	ctx->hwmon.temp.sensors = ctx->sensors;
	ctx->hwmon.temp.count = 3;

	mutex_init(&ctx->hwmon.die_lock);
	die_test_sensor(&ctx->sensors[0], SMC_KEY(Te05));
	die_test_sensor(&ctx->sensors[1], SMC_KEY(Tp01));
	die_test_sensor(&ctx->sensors[2], SMC_KEY(Tp0n));
	kunit_activate_static_stub(test, apple_smc_read, die_test_read);

	/* Never-valid sensor returning -EIO, -ETIMEDOUT, NaN, or -127 C does not break the zone. */
	die_test_opt_err = -EIO;
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_die_hottest(&ctx->hwmon, &temp), 0);
	KUNIT_EXPECT_EQ(test, temp, 45500);
	KUNIT_EXPECT_FALSE(test, ctx->sensors[2].die_seen);

	die_test_opt_err = -ETIMEDOUT;
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_die_hottest(&ctx->hwmon, &temp), 0);
	KUNIT_EXPECT_EQ(test, temp, 45500);

	die_test_opt_err = 0;
	die_test_opt_val = DIE_TEST_FNAN;
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_die_hottest(&ctx->hwmon, &temp), 0);
	KUNIT_EXPECT_EQ(test, temp, 45500);

	die_test_opt_val = DIE_TEST_FNEG127;
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_die_hottest(&ctx->hwmon, &temp), 0);
	KUNIT_EXPECT_EQ(test, temp, 45500);
	KUNIT_EXPECT_FALSE(test, ctx->sensors[2].die_seen);

	/* Once it produces a valid reading, it joins the aggregate and latches live. */
	die_test_opt_val = DIE_TEST_F50;
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_die_hottest(&ctx->hwmon, &temp), 0);
	KUNIT_EXPECT_EQ(test, temp, 50000);
	KUNIT_EXPECT_TRUE(test, ctx->sensors[2].die_seen);

	/* After latching live, any error or out-of-range value fails the zone strictly. */
	die_test_opt_val = DIE_TEST_F151;
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_die_hottest(&ctx->hwmon, &temp), -ERANGE);
	die_test_opt_val = DIE_TEST_FNAN;
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_die_hottest(&ctx->hwmon, &temp), -ENODATA);
	die_test_opt_err = -EIO;
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_die_hottest(&ctx->hwmon, &temp), -EIO);

	/* Single-key board: never hides failure when no sensor is valid, and recovers cleanly. */
	memset(&ctx->sensors[0], 0, sizeof(ctx->sensors[0]));
	die_test_sensor(&ctx->sensors[0], SMC_KEY(Tp0n));
	ctx->hwmon.temp.count = 1;
	die_test_opt_err = -ETIMEDOUT;
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_die_hottest(&ctx->hwmon, &temp), -ETIMEDOUT);
	die_test_opt_err = 0;
	die_test_opt_val = DIE_TEST_FNAN;
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_die_hottest(&ctx->hwmon, &temp), -ENODATA);
	die_test_opt_val = DIE_TEST_F50;
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_die_hottest(&ctx->hwmon, &temp), 0);
	KUNIT_EXPECT_EQ(test, temp, 50000);
	KUNIT_EXPECT_TRUE(test, ctx->sensors[0].die_seen);
}
#endif

static struct kunit_case macsmc_hwmon_test_cases[] = {
	KUNIT_CASE(macsmc_hwmon_test_failed_temp_keeps_slot),
	KUNIT_CASE(macsmc_hwmon_test_temp_label),
	KUNIT_CASE(macsmc_hwmon_test_find_temp),
#if IS_ENABLED(CONFIG_THERMAL) && IS_ENABLED(CONFIG_MFD_MACSMC_KUNIT_TEST)
	KUNIT_CASE(macsmc_hwmon_test_die_skips_no_data),
	KUNIT_CASE(macsmc_hwmon_test_die_never_valid_and_recovery),
#endif
	{}
};

static struct kunit_suite macsmc_hwmon_test_suite = {
	.name = "macsmc-hwmon",
	.test_cases = macsmc_hwmon_test_cases,
};

/*
 * Manual fan control against a model of the SMC fan keys. In "locked" firmware
 * the fans start in system mode (3) and refuse manual mode until Ftst is 1;
 * Ftst back to 0 returns them to system mode. "Legacy" firmware takes the mode
 * write directly. The model needs the SMC read/write stubs of
 * CONFIG_MFD_MACSMC_KUNIT_TEST.
 */
#define FAN_TEST_F1350	0x44a8c000	/* 1350.0f */
#define FAN_TEST_F2500	0x451c4000	/* 2500.0f */
#define FAN_TEST_F5777	0x45b48800	/* 5777.0f */
#define FAN_TEST_T60	0x42700000	/* 60.0f */
#define FAN_TEST_T89	0x42b20000	/* 89.0f */
#define FAN_TEST_T90	0x42b40000	/* 90.0f */
#define FAN_TEST_T95	0x42be0000	/* 95.0f */
#define FAN_TEST_T79	0x429e0000	/* 79.0f */
#define FAN_TEST_T80	0x42a00000	/* 80.0f */

struct macsmc_fan_test {
	struct apple_smc smc;
	struct kunit *test;
	struct macsmc_hwmon hwmon;
	struct macsmc_hwmon_fan fans[2];
	bool legacy;
	u8 mode[2];
	u32 target[2];
	u8 ftst;
	struct apple_smc_key_info fbad_info;
	u8 fbad[4];
	size_t fbad_short_read;
	int fbad_reads;
	int writes;
	int ftst_writes;
	int refused;
	int mode_reads;
	int manual_busy[2];
	int target_writes;
	smc_key fail_key;
	smc_key fail_read_key;
	bool relock_stuck;
	u8 relock_mode;
	/* Guard temperatures (TCMb, TVD0) as floats, and a read failure. */
	struct macsmc_hwmon_sensor temps[2];
	u32 temp[2];
	bool temp_fails;
};

static int fan_test_index(smc_key key)
{
	return ((key >> 16) & 0xff) - '0';
}

static int fan_test_read(struct apple_smc *smc, smc_key key, void *buf, size_t size)
{
	struct macsmc_fan_test *t = container_of(smc, struct macsmc_fan_test, smc);
	u32 value;
	int i = fan_test_index(key);

	if (key == SMC_KEY(FBAD)) {
		t->fbad_reads++;
		KUNIT_EXPECT_EQ(t->test, size, t->fbad_info.size);
		if (key == t->fail_read_key)
			return -EIO;
		if (size > sizeof(t->fbad))
			return -EINVAL;
		if (t->fbad_short_read)
			size = min(size, t->fbad_short_read);
		memcpy(buf, t->fbad, size);
		return size;
	}
	if (key == t->fail_read_key)
		return -EIO;
	if (key == SMC_KEY(TCMb) || key == SMC_KEY(TVD0)) {
		if (t->temp_fails)
			return -EIO;
		value = t->temp[key == SMC_KEY(TVD0)];
		memcpy(buf, &value, size);
		return size;
	}

	switch (key & 0xff00ffff) {
	case __SMC_KEY('F', 0, 'M', 'd'):
		t->mode_reads++;
		value = t->mode[i];
		break;
	case __SMC_KEY('F', 0, 'M', 'n'):
		value = FAN_TEST_F1350;
		break;
	case __SMC_KEY('F', 0, 'M', 'x'):
		value = FAN_TEST_F5777;
		break;
	case __SMC_KEY('F', 0, 'T', 'g'):
		value = t->target[i];
		break;
	default:
		KUNIT_FAIL(t->test, "unexpected read of %08x", key);
		return -EINVAL;
	}
	memcpy(buf, &value, size);
	return size;
}

static int fan_test_write(struct apple_smc *smc, smc_key key, const void *buf, size_t size)
{
	struct macsmc_fan_test *t = container_of(smc, struct macsmc_fan_test, smc);
	u32 value = 0;
	int i = fan_test_index(key);

	t->writes++;
	memcpy(&value, buf, min(size, sizeof(value)));
	if (key == t->fail_key)
		return -EIO;

	if (key == SMC_KEY(Ftst)) {
		t->ftst_writes++;
		t->ftst = value;
		for (i = 0; i < ARRAY_SIZE(t->mode); i++) {
			if (value && t->mode[i] == MACSMC_FAN_MODE_SYSTEM)
				t->mode[i] = MACSMC_FAN_MODE_AUTO;
			else if (!value && !t->relock_stuck)
				t->mode[i] = MACSMC_FAN_MODE_SYSTEM;
			else if (!value)
				t->mode[i] = t->relock_mode;
		}
		return size;
	}

	switch (key & 0xff00ffff) {
	case __SMC_KEY('F', 0, 'M', 'd'):
		if (!t->legacy && t->mode[i] == MACSMC_FAN_MODE_SYSTEM) {
			t->refused++;
			return -EIO;
		}
		if (value == MACSMC_FAN_MODE_MANUAL && t->manual_busy[i]) {
			t->manual_busy[i]--;
			return -EIO;
		}
		t->mode[i] = value;
		return size;
	case __SMC_KEY('F', 0, 'T', 'g'):
		KUNIT_EXPECT_EQ(t->test, t->mode[i], MACSMC_FAN_MODE_MANUAL);
		t->target_writes++;
		t->target[i] = value;
		return size;
	}
	KUNIT_FAIL(t->test, "unexpected write of %08x", key);
	return -EINVAL;
}

static void fan_test_key(struct macsmc_hwmon_sensor *sensor, const char *key, u32 type)
{
	sensor->macsmc_key = _SMC_KEY(key);
	sensor->info.type_code = type;
	sensor->info.flags = APPLE_SMC_READABLE | APPLE_SMC_WRITABLE;
}

static int macsmc_fan_test_init(struct kunit *test)
{
	static const char *const keys[2][5] = {
		{ "F0Ac", "F0Mn", "F0Mx", "F0Tg", "F0Md" },
		{ "F1Ac", "F1Mn", "F1Mx", "F1Tg", "F1Md" },
	};
	const u32 flt = __SMC_KEY('f', 'l', 't', ' '), ui8 = __SMC_KEY('u', 'i', '8', ' ');
	struct macsmc_fan_test *t;
	int i;

	if (!IS_ENABLED(CONFIG_MFD_MACSMC_KUNIT_TEST))
		kunit_skip(test, "needs CONFIG_MFD_MACSMC_KUNIT_TEST for the SMC stubs");

	t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	if (!t)
		return -ENOMEM;
	t->test = test;
	for (i = 0; i < 2; i++) {
		fan_test_key(&t->fans[i].now, keys[i][0], flt);
		fan_test_key(&t->fans[i].min, keys[i][1], flt);
		fan_test_key(&t->fans[i].max, keys[i][2], flt);
		fan_test_key(&t->fans[i].set, keys[i][3], flt);
		fan_test_key(&t->fans[i].mode, keys[i][4], ui8);
		t->fans[i].manual_control = true;
		t->mode[i] = MACSMC_FAN_MODE_SYSTEM;
	}
	t->hwmon.smc = &t->smc;
	t->hwmon.fan.fans = t->fans;
	t->hwmon.fan.count = 2;
	t->hwmon.fan.unlock_key = SMC_KEY(Ftst);
	mutex_init(&t->hwmon.fan.lock);
	INIT_DELAYED_WORK(&t->hwmon.fan.watch, macsmc_hwmon_fans_watch);
	fan_test_key(&t->temps[0], "TCMb", flt);
	fan_test_key(&t->temps[1], "TVD0", flt);
	t->hwmon.temp.sensors = t->temps;
	t->hwmon.temp.count = 2;
	t->temp[0] = t->temp[1] = FAN_TEST_T60;
	test->priv = t;
	fan_lease_s = 120;
	fan_guard_c = 0;
	kunit_activate_static_stub(test, apple_smc_read, fan_test_read);
	kunit_activate_static_stub(test, apple_smc_write, fan_test_write);
	return 0;
}

static void macsmc_fan_test_exit(struct kunit *test)
{
	struct macsmc_fan_test *t = test->priv;

	if (!t)
		return;

	/* The SMC model only answers inside the test, so the watch never runs by itself. */
	cancel_delayed_work_sync(&t->hwmon.fan.watch);
	fan_lease_s = 120;
	fan_guard_c = 0;
}

static void fan_test_released(struct kunit *test, struct macsmc_fan_test *t)
{
	KUNIT_EXPECT_EQ(test, t->ftst, 0);
	KUNIT_EXPECT_EQ(test, t->mode[0], MACSMC_FAN_MODE_SYSTEM);
	KUNIT_EXPECT_EQ(test, t->mode[1], MACSMC_FAN_MODE_SYSTEM);
	KUNIT_EXPECT_EQ(test, t->hwmon.fan.manual, 0);
	KUNIT_EXPECT_FALSE(test, t->hwmon.fan.unlocked);
	KUNIT_EXPECT_FALSE(test, t->fans[0].manual);
}

/* Locked firmware: unlock on the first manual request, release on auto. */
static void macsmc_fan_test_unlock_and_release(struct kunit *test)
{
	struct macsmc_fan_test *t = test->priv;

	KUNIT_ASSERT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 2500), 0);
	KUNIT_EXPECT_EQ(test, t->ftst, 1);
	KUNIT_EXPECT_EQ(test, t->mode[0], MACSMC_FAN_MODE_MANUAL);
	KUNIT_EXPECT_EQ(test, t->target[0], FAN_TEST_F2500);
	KUNIT_EXPECT_EQ(test, t->hwmon.fan.manual, 1);

	/* A second target needs no new unlock. */
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 2500), 0);
	KUNIT_EXPECT_EQ(test, t->ftst_writes, 1);

	KUNIT_ASSERT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 0), 0);
	fan_test_released(test, t);
	KUNIT_EXPECT_EQ(test, t->ftst_writes, 2);
	KUNIT_EXPECT_EQ(test, t->refused, 0);
}

/* Targets are clamped to [min, max]; negative ones are refused. */
static void macsmc_fan_test_clamp(struct kunit *test)
{
	struct macsmc_fan_test *t = test->priv;

	KUNIT_ASSERT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 100), 0);
	KUNIT_EXPECT_EQ(test, t->target[0], FAN_TEST_F1350);
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 100000), 0);
	KUNIT_EXPECT_EQ(test, t->target[0], FAN_TEST_F5777);
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, -1), -EINVAL);
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 0), 0);
	fan_test_released(test, t);
}

/* A failed target write hands the fan straight back. */
static void macsmc_fan_test_target_write_fails(struct kunit *test)
{
	struct macsmc_fan_test *t = test->priv;

	t->fail_key = SMC_KEY(F0Tg);
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 2500), -EIO);
	fan_test_released(test, t);
}

/* Two manual fans: the unlock is released only with the last one. */
static void macsmc_fan_test_two_fans(struct kunit *test)
{
	struct macsmc_fan_test *t = test->priv;

	KUNIT_ASSERT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 2500), 0);
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 1, 2500), 0);
	KUNIT_EXPECT_EQ(test, t->hwmon.fan.manual, 2);
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 0), 0);
	KUNIT_EXPECT_EQ(test, t->ftst, 1);
	KUNIT_EXPECT_EQ(test, t->mode[1], MACSMC_FAN_MODE_MANUAL);
	/* Removal, shutdown and suspend all restore through this. */
	macsmc_hwmon_fans_restore(&t->hwmon);
	fan_test_released(test, t);
}

/* System mode without an unlock key: fail without attempting a mode write. */
static void macsmc_fan_test_no_unlock_key(struct kunit *test)
{
	struct macsmc_fan_test *t = test->priv;

	t->hwmon.fan.unlock_key = 0;
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 2500), -EOPNOTSUPP);
	KUNIT_EXPECT_EQ(test, t->writes, 0);
	KUNIT_EXPECT_EQ(test, t->mode[0], MACSMC_FAN_MODE_SYSTEM);
	KUNIT_EXPECT_EQ(test, t->hwmon.fan.manual, 0);
}

/* A fan without apple,fan-manual-control refuses a target, with no SMC write. */
static void macsmc_fan_test_not_manual(struct kunit *test)
{
	struct macsmc_fan_test *t = test->priv;

	t->fans[0].manual_control = false;
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 2500), -EOPNOTSUPP);
	KUNIT_EXPECT_EQ(test, t->writes, 0);
	KUNIT_EXPECT_EQ(test, t->mode[0], MACSMC_FAN_MODE_SYSTEM);
	KUNIT_EXPECT_EQ(test, t->hwmon.fan.manual, 0);
}

/* Firmware that takes the mode directly keeps the mode 0 restore. */
static void macsmc_fan_test_legacy(struct kunit *test)
{
	struct macsmc_fan_test *t = test->priv;

	t->legacy = true;
	t->mode[0] = MACSMC_FAN_MODE_AUTO;
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 2500), 0);
	KUNIT_EXPECT_EQ(test, t->mode[0], MACSMC_FAN_MODE_MANUAL);
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 0), 0);
	KUNIT_EXPECT_EQ(test, t->mode[0], MACSMC_FAN_MODE_AUTO);
	KUNIT_EXPECT_EQ(test, t->ftst_writes, 0);
	KUNIT_EXPECT_EQ(test, t->refused, 0);
}

/* A legacy write-only mode key keeps working without a new read requirement. */
static void macsmc_fan_test_legacy_write_only(struct kunit *test)
{
	struct macsmc_fan_test *t = test->priv;

	t->legacy = true;
	t->mode[0] = MACSMC_FAN_MODE_AUTO;
	t->fans[0].mode.info.flags &= ~APPLE_SMC_READABLE;
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 2500), 0);
	KUNIT_EXPECT_EQ(test, t->mode[0], MACSMC_FAN_MODE_MANUAL);
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 0), 0);
	KUNIT_EXPECT_EQ(test, t->mode[0], MACSMC_FAN_MODE_AUTO);
	KUNIT_EXPECT_EQ(test, t->mode_reads, 0);
	KUNIT_EXPECT_EQ(test, t->ftst_writes, 0);
}

/* Suspend, resume and shutdown do not write untouched fan keys. */
static void macsmc_fan_test_untouched(struct kunit *test)
{
	struct macsmc_fan_test *t = test->priv;
	struct platform_device pdev = {};

	platform_set_drvdata(&pdev, &t->hwmon);
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_suspend(&pdev.dev), 0);
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_resume(&pdev.dev), 0);
	macsmc_hwmon_shutdown(&pdev);
	KUNIT_EXPECT_EQ(test, t->writes, 0);
	fan_test_released(test, t);
}

/* Suspend releases a manual target; resume never reapplies it. */
static void macsmc_fan_test_suspend_manual(struct kunit *test)
{
	struct macsmc_fan_test *t = test->priv;
	struct device dev = {};
	int writes;

	dev_set_drvdata(&dev, &t->hwmon);
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 2500), 0);
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_suspend(&dev), 0);
	fan_test_released(test, t);
	writes = t->writes;
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 2500), -EBUSY);
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_resume(&dev), 0);
	KUNIT_EXPECT_EQ(test, t->writes, writes);
	fan_test_released(test, t);
	/* A fresh userspace request is still accepted after resume. */
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 2500), 0);
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 0), 0);
	KUNIT_EXPECT_EQ(test, t->refused, 0);
}

/* A failed unlock leaves the fan with the firmware. */
static void macsmc_fan_test_unlock_fails(struct kunit *test)
{
	struct macsmc_fan_test *t = test->priv;

	t->fail_key = SMC_KEY(Ftst);
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 2500), -EIO);
	fan_test_released(test, t);
	KUNIT_EXPECT_EQ(test, t->refused, 0);
}

static void fan_test_enable_controllable(struct macsmc_fan_test *t)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(t->fans); i++)
		t->fans[i].attrs = HWMON_F_TARGET | HWMON_F_MIN | HWMON_F_MAX;
}

/* A live AUTO write failure keeps ownership so the next release retries. */
static void macsmc_fan_test_auto_write_fails(struct kunit *test)
{
	struct macsmc_fan_test *t = test->priv;
	struct device dev = {};

	dev_set_drvdata(&dev, &t->hwmon);
	fan_test_enable_controllable(t);

	KUNIT_ASSERT_EQ(test, macsmc_hwmon_fans_request(&dev, 1000, 0), 5777);
	t->fail_key = SMC_KEY(F0Md);
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_fans_request(&dev, 0, 0), -EIO);
	KUNIT_EXPECT_TRUE(test, t->fans[0].manual);
	KUNIT_EXPECT_TRUE(test, t->fans[0].kernel);
	KUNIT_EXPECT_FALSE(test, t->fans[1].manual);
	KUNIT_EXPECT_FALSE(test, t->fans[1].kernel);
	KUNIT_EXPECT_EQ(test, t->hwmon.fan.manual, 1);
	KUNIT_EXPECT_TRUE(test, t->hwmon.fan.unlocked);

	t->fail_key = 0;
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_fans_request(&dev, 0, 0), 0);
	fan_test_released(test, t);

	/* At suspend, failed AUTO writes still yield to the global relock. */
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_fans_request(&dev, 1000, 0), 5777);
	t->fail_key = SMC_KEY(F0Md);
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_suspend(&dev), 0);
	fan_test_released(test, t);
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_resume(&dev), 0);
}

/* A failed relock write leaves unlocked set so the next release retries. */
static void macsmc_fan_test_relock_write_fails(struct kunit *test)
{
	struct macsmc_fan_test *t = test->priv;
	struct device dev = {};

	dev_set_drvdata(&dev, &t->hwmon);
	fan_test_enable_controllable(t);

	KUNIT_ASSERT_EQ(test, macsmc_hwmon_fans_request(&dev, 1000, 0), 5777);
	t->fail_key = SMC_KEY(Ftst);
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_fans_request(&dev, 0, 0), -EIO);
	KUNIT_EXPECT_EQ(test, t->hwmon.fan.manual, 0);
	KUNIT_EXPECT_TRUE(test, t->hwmon.fan.unlocked);

	KUNIT_EXPECT_EQ(test, macsmc_hwmon_fans_request(&dev, 0, 0), -EIO);
	KUNIT_EXPECT_TRUE(test, t->hwmon.fan.unlocked);

	t->fail_key = 0;
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_fans_request(&dev, 0, 0), 0);
	fan_test_released(test, t);
}

/* Relock stays pending across readback errors so repeated releases recheck. */
static void macsmc_fan_test_relock_readback_fails(struct kunit *test)
{
	struct macsmc_fan_test *t = test->priv;
	struct device dev = {};
	int ftst_writes;

	dev_set_drvdata(&dev, &t->hwmon);
	fan_test_enable_controllable(t);

	KUNIT_ASSERT_EQ(test, macsmc_hwmon_fans_request(&dev, 1000, 0), 5777);
	t->fail_read_key = SMC_KEY(F1Md);
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_fans_request(&dev, 0, 0), -EIO);
	KUNIT_EXPECT_EQ(test, t->hwmon.fan.manual, 0);
	KUNIT_EXPECT_TRUE(test, t->hwmon.fan.unlocked);

	/* Repeated release still fails and retries relock once while readback fails. */
	ftst_writes = t->ftst_writes;
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_fans_request(&dev, 0, 0), -EIO);
	KUNIT_EXPECT_EQ(test, t->ftst_writes, ftst_writes + 1);
	KUNIT_EXPECT_TRUE(test, t->hwmon.fan.unlocked);

	t->fail_read_key = 0;
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_fans_request(&dev, 0, 0), 0);
	fan_test_released(test, t);

	/* A fresh manual request after a readback failure re-unlocks Ftst. */
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_fans_request(&dev, 1000, 0), 5777);
	t->fail_read_key = SMC_KEY(F1Md);
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_fans_request(&dev, 0, 0), -EIO);
	KUNIT_EXPECT_TRUE(test, t->hwmon.fan.unlocked);
	t->fail_read_key = 0;
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_fans_request(&dev, 1000, 0), 5777);
	KUNIT_EXPECT_EQ(test, t->hwmon.fan.manual, 2);
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_fans_request(&dev, 0, 0), 0);
	fan_test_released(test, t);
}

/* A relock readback timeout keeps unlocked set until a later release confirms system mode. */
static void macsmc_fan_test_relock_timeout(struct kunit *test)
{
	struct macsmc_fan_test *t = test->priv;
	struct device dev = {};

	dev_set_drvdata(&dev, &t->hwmon);
	fan_test_enable_controllable(t);

	KUNIT_ASSERT_EQ(test, macsmc_hwmon_fans_request(&dev, 1000, 0), 5777);
	t->relock_stuck = true;
	t->relock_mode = MACSMC_FAN_MODE_AUTO;
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_fans_request(&dev, 0, 0), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, t->hwmon.fan.manual, 0);
	KUNIT_EXPECT_TRUE(test, t->hwmon.fan.unlocked);

	t->relock_stuck = false;
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_fans_request(&dev, 0, 0), 0);
	fan_test_released(test, t);
}

/* A stopped fan may leave mode 3 before the manual-mode write is ready. */
static void macsmc_fan_test_stopped_manual_busy(struct kunit *test)
{
	struct macsmc_fan_test *t = test->priv;

	KUNIT_ASSERT_EQ(test, t->target[0], 0);
	t->manual_busy[0] = 2;
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 2500), 0);
	KUNIT_EXPECT_EQ(test, t->manual_busy[0], 0);
	KUNIT_EXPECT_EQ(test, t->target[0], FAN_TEST_F2500);
	KUNIT_EXPECT_EQ(test, t->target_writes, 1);
	KUNIT_EXPECT_EQ(test, t->hwmon.fan.manual, 1);
	/* Unlock, three mode attempts, then the target. No locked-mode write. */
	KUNIT_EXPECT_EQ(test, t->writes, 5);
	KUNIT_EXPECT_EQ(test, t->refused, 0);
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 0), 0);
	fan_test_released(test, t);
	KUNIT_EXPECT_EQ(test, t->ftst_writes, 2);
}

/* Exhausting the post-unlock retries must release Ftst, without a target. */
static void macsmc_fan_test_manual_busy_timeout(struct kunit *test)
{
	struct macsmc_fan_test *t = test->priv;

	t->fail_key = SMC_KEY(F0Md);
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 2500), -EIO);
	fan_test_released(test, t);
	KUNIT_EXPECT_GT(test, t->writes, 3);
	KUNIT_EXPECT_EQ(test, t->target_writes, 0);
	KUNIT_EXPECT_EQ(test, t->ftst_writes, 2);
	KUNIT_EXPECT_EQ(test, t->refused, 0);
}

/* Taking over an already spinning firmware fan needs no unlock or retry. */
static void macsmc_fan_test_spinning(struct kunit *test)
{
	struct macsmc_fan_test *t = test->priv;

	t->mode[0] = MACSMC_FAN_MODE_AUTO;
	t->target[0] = FAN_TEST_F1350;
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 2500), 0);
	KUNIT_EXPECT_EQ(test, t->target[0], FAN_TEST_F2500);
	KUNIT_EXPECT_EQ(test, t->writes, 2);
	KUNIT_EXPECT_EQ(test, t->ftst_writes, 0);
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 0), 0);
	KUNIT_EXPECT_EQ(test, t->mode[0], MACSMC_FAN_MODE_AUTO);
	KUNIT_EXPECT_EQ(test, t->hwmon.fan.manual, 0);
}

/* Manual-only kernel fan request touches only apple,fan-manual-control fans. */
static void macsmc_fan_test_manual_only_request(struct kunit *test)
{
	struct macsmc_fan_test *t = test->priv;
	struct macsmc_hwmon_fan_assist policy = {};
	struct device dev = {};

	dev_set_drvdata(&dev, &t->hwmon);
	t->fans[0].attrs = HWMON_F_TARGET | HWMON_F_MIN | HWMON_F_MAX;
	t->fans[1].attrs = HWMON_F_TARGET | HWMON_F_MIN | HWMON_F_MAX;
	t->fans[0].manual_control = true;
	t->fans[1].manual_control = false;
	t->hwmon.fan_assist.trigger_mc = 98000;
	t->hwmon.fan_assist.release_mc = 82000;
	t->hwmon.fan_assist.hold_ms = 30000;
	t->hwmon.fan_assist_valid = true;

	KUNIT_ASSERT_EQ(test, macsmc_hwmon_hotspot_assist_policy(&dev, &policy), 0);
	KUNIT_EXPECT_EQ(test, policy.trigger_mc, 98000);
	KUNIT_EXPECT_EQ(test, policy.release_mc, 82000);
	KUNIT_EXPECT_EQ(test, policy.hold_ms, 30000U);

	KUNIT_ASSERT_EQ(test, macsmc_hwmon_fans_request_manual(&dev, 1000, 0), 5777);
	KUNIT_EXPECT_EQ(test, t->mode[0], MACSMC_FAN_MODE_MANUAL);
	KUNIT_EXPECT_EQ(test, t->target[0], FAN_TEST_F5777);
	KUNIT_EXPECT_EQ(test, t->mode[1], MACSMC_FAN_MODE_AUTO);
	KUNIT_EXPECT_EQ(test, t->target[1], 0);
	KUNIT_EXPECT_TRUE(test, t->fans[0].kernel);
	KUNIT_EXPECT_FALSE(test, t->fans[1].kernel);
	KUNIT_EXPECT_FALSE(test, t->fans[1].manual);
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_fans_request_manual(&dev, 0, 0), 0);
	fan_test_released(test, t);

	/* Manual-only release leaves a non-manual fan held by the unrestricted API. */
	KUNIT_ASSERT_GT(test, macsmc_hwmon_fans_request(&dev, 500, 0), 0);
	KUNIT_EXPECT_TRUE(test, t->fans[0].kernel);
	KUNIT_EXPECT_TRUE(test, t->fans[1].kernel);
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_fans_request_manual(&dev, 0, 0), 0);
	KUNIT_EXPECT_FALSE(test, t->fans[0].kernel);
	KUNIT_EXPECT_FALSE(test, t->fans[0].manual);
	KUNIT_EXPECT_TRUE(test, t->fans[1].kernel);
	KUNIT_EXPECT_TRUE(test, t->fans[1].manual);
	KUNIT_EXPECT_EQ(test, t->hwmon.fan.manual, 1);
	KUNIT_EXPECT_TRUE(test, t->hwmon.fan.unlocked);
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_fans_request(&dev, 0, 0), 0);
	fan_test_released(test, t);

	/* Without any manual-control fan, policy and boost return -ENODEV. */
	t->fans[0].manual_control = false;
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_hotspot_assist_policy(&dev, NULL), -ENODEV);
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_fans_request_manual(&dev, 1000, 0), -ENODEV);
	KUNIT_EXPECT_EQ(test, t->hwmon.fan.manual, 0);

	/* Without DT-supplied trip thresholds, policy returns -ENODEV. */
	t->fans[0].manual_control = true;
	t->hwmon.fan_assist_valid = false;
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_hotspot_assist_policy(&dev, NULL), -ENODEV);
}

/* Guard keys as the device tree lists them: TCMb and TVD0 both present. */
static void fan_test_guard(struct macsmc_fan_test *t)
{
	t->hwmon.fan.guard_listed = true;
	t->hwmon.fan.guard_count = 2;
	t->hwmon.fan.guard_limit = 90000;
	t->hwmon.fan.guard_hyst = 10000;
	t->temps[0].guard = true;
	t->temps[1].guard = true;
}

/* Run the watch now, in the test's task, where the SMC model answers. */
static void fan_test_watch(struct macsmc_fan_test *t)
{
	cancel_delayed_work_sync(&t->hwmon.fan.watch);
	macsmc_hwmon_fans_watch(&t->hwmon.fan.watch.work);
}

/* A target arms the lease and the watch; a cool run leaves the fan alone and the watch armed. */
static void macsmc_fan_test_guard_cool(struct kunit *test)
{
	struct macsmc_fan_test *t = test->priv;

	fan_test_guard(t);
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 2500), 0);
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&t->hwmon.fan.watch));
	KUNIT_EXPECT_TRUE(test, time_after(t->fans[0].lease_until, jiffies));
	fan_test_watch(t);
	KUNIT_EXPECT_TRUE(test, t->fans[0].manual);
	KUNIT_EXPECT_EQ(test, t->target[0], FAN_TEST_F2500);
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&t->hwmon.fan.watch));
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 0), 0);
	fan_test_released(test, t);
}

/* Both fans held at their maximum by the guard. */
static void fan_test_held(struct kunit *test, struct macsmc_fan_test *t)
{
	int i;

	KUNIT_EXPECT_TRUE(test, t->hwmon.fan.guard_hot);
	for (i = 0; i < 2; i++) {
		KUNIT_EXPECT_EQ(test, t->mode[i], MACSMC_FAN_MODE_MANUAL);
		KUNIT_EXPECT_EQ(test, t->target[i], FAN_TEST_F5777);
		KUNIT_EXPECT_TRUE(test, t->fans[i].guard_held);
		KUNIT_EXPECT_FALSE(test, t->fans[i].kernel);
	}
	KUNIT_EXPECT_EQ(test, t->hwmon.fan.manual, 2);
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&t->hwmon.fan.watch));
}

/* Hot at the request: the target is refused with -EAGAIN and every fan runs at its maximum. */
static void macsmc_fan_test_guard_hot_refuses(struct kunit *test)
{
	struct macsmc_fan_test *t = test->priv;

	fan_test_guard(t);
	t->temp[1] = FAN_TEST_T95;
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 2500), -EAGAIN);
	fan_test_held(test, t);
	/* Neither a new target nor a hand-back from userspace while held. */
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 1, 2500), -EAGAIN);
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 0), -EAGAIN);
	fan_test_held(test, t);
	t->temp[1] = FAN_TEST_T60;
	fan_test_watch(t);
	fan_test_released(test, t);
	KUNIT_EXPECT_FALSE(test, t->hwmon.fan.guard_hot);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&t->hwmon.fan.watch));
}

/* The limit is inclusive: 89 C passes, 90 C does not. */
static void macsmc_fan_test_guard_boundary(struct kunit *test)
{
	struct macsmc_fan_test *t = test->priv;

	fan_test_guard(t);
	t->temp[0] = FAN_TEST_T89;
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 2500), 0);
	t->temp[0] = FAN_TEST_T90;
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 2500), -EAGAIN);
	fan_test_held(test, t);
}

/*
 * A guard temperature at the limit puts every fan at its maximum, also one the
 * user did not set; the hold lasts until the hysteresis below the limit (80 C
 * still holds, 79 C releases), and the lease does not end it.
 */
static void macsmc_fan_test_guard_trips(struct kunit *test)
{
	struct macsmc_fan_test *t = test->priv;

	fan_test_guard(t);
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 2500), 0);
	t->temp[0] = FAN_TEST_T95;
	fan_test_watch(t);
	fan_test_held(test, t);
	t->temp[0] = FAN_TEST_T89;
	t->fans[0].lease_until = jiffies - 1;
	fan_test_watch(t);
	fan_test_held(test, t);
	t->temp[0] = FAN_TEST_T80;
	fan_test_watch(t);
	fan_test_held(test, t);
	t->temp[0] = FAN_TEST_T79;
	fan_test_watch(t);
	fan_test_released(test, t);
	KUNIT_EXPECT_FALSE(test, t->fans[1].manual);
	KUNIT_EXPECT_FALSE(test, t->hwmon.fan.guard_hot);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&t->hwmon.fan.watch));
	/* Cool again: userspace may set a target. */
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 2500), 0);
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 0), 0);
	fan_test_released(test, t);
}

/*
 * A guard temperature that cannot be read is not a cool one: with a fan out of
 * the SMC's loop the fans go to their maximum until it reads cool again.
 */
static void macsmc_fan_test_guard_read_fails(struct kunit *test)
{
	struct macsmc_fan_test *t = test->priv;

	fan_test_guard(t);
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 2500), 0);
	t->temp_fails = true;
	fan_test_watch(t);
	fan_test_held(test, t);
	fan_test_watch(t);
	fan_test_held(test, t);
	t->temp_fails = false;
	fan_test_watch(t);
	fan_test_released(test, t);
	/* Unreadable with every fan at the SMC: refused, nothing written. */
	t->temp_fails = true;
	t->writes = 0;
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 2500), -EIO);
	KUNIT_EXPECT_EQ(test, t->writes, 0);
	KUNIT_EXPECT_FALSE(test, t->hwmon.fan.guard_hot);
	fan_test_released(test, t);
}

/* The guard takes a fan a kernel policy holds; kernel requests leave held fans alone. */
static void macsmc_fan_test_guard_takes_kernel(struct kunit *test)
{
	struct macsmc_fan_test *t = test->priv;
	struct device dev = {};

	dev_set_drvdata(&dev, &t->hwmon);
	t->fans[0].attrs = HWMON_F_TARGET | HWMON_F_MIN | HWMON_F_MAX;
	t->fans[1].attrs = HWMON_F_TARGET | HWMON_F_MIN | HWMON_F_MAX;
	fan_test_guard(t);
	KUNIT_ASSERT_GT(test, macsmc_hwmon_fans_request(&dev, 500, 0), 0);
	KUNIT_EXPECT_TRUE(test, t->fans[1].kernel);
	t->temp[0] = FAN_TEST_T95;
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 2500), -EAGAIN);
	fan_test_held(test, t);
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_fans_request(&dev, 500, 0), -ENODEV);
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_fans_request(&dev, 0, 0), 0);
	fan_test_held(test, t);
	t->temp[0] = FAN_TEST_T60;
	fan_test_watch(t);
	fan_test_released(test, t);
	KUNIT_EXPECT_FALSE(test, t->fans[1].manual);
	KUNIT_ASSERT_GT(test, macsmc_hwmon_fans_request(&dev, 500, 0), 0);
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_fans_request(&dev, 0, 0), 0);
	fan_test_released(test, t);
}

/* A fan that refuses its maximum goes back to the SMC; the hold retries it on each tick. */
static void macsmc_fan_test_guard_max_refused(struct kunit *test)
{
	struct macsmc_fan_test *t = test->priv;

	fan_test_guard(t);
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 2500), 0);
	t->temp[0] = FAN_TEST_T95;
	t->fail_key = SMC_KEY(F1Tg);
	fan_test_watch(t);
	KUNIT_EXPECT_TRUE(test, t->hwmon.fan.guard_hot);
	KUNIT_EXPECT_TRUE(test, t->fans[0].guard_held);
	KUNIT_EXPECT_EQ(test, t->target[0], FAN_TEST_F5777);
	KUNIT_EXPECT_FALSE(test, t->fans[1].manual);
	KUNIT_EXPECT_FALSE(test, t->fans[1].guard_held);
	t->fail_key = 0;
	fan_test_watch(t);
	fan_test_held(test, t);
	t->temp[0] = FAN_TEST_T60;
	fan_test_watch(t);
	fan_test_released(test, t);
}

/* Unbind, suspend and shutdown end a hold with the fans. */
static void macsmc_fan_test_guard_restore(struct kunit *test)
{
	struct macsmc_fan_test *t = test->priv;

	fan_test_guard(t);
	t->temp[0] = FAN_TEST_T95;
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 2500), -EAGAIN);
	fan_test_held(test, t);
	macsmc_hwmon_fans_restore_action(&t->hwmon);
	KUNIT_EXPECT_FALSE(test, t->hwmon.fan.guard_hot);
	KUNIT_EXPECT_FALSE(test, t->fans[1].guard_held);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&t->hwmon.fan.watch));
	fan_test_released(test, t);
}

/* Guard keys and a limit but no hysteresis in the device tree: manual control is refused. */
static void macsmc_fan_test_no_hyst_refuses(struct kunit *test)
{
	struct macsmc_fan_test *t = test->priv;

	fan_test_guard(t);
	t->hwmon.fan.guard_hyst = 0;
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 2500), -ENODEV);
	KUNIT_EXPECT_EQ(test, t->writes, 0);
	KUNIT_EXPECT_FALSE(test, t->hwmon.fan.guard_hot);
}

/* Keys listed but none on this SMC: manual control is refused. */
static void macsmc_fan_test_guard_none_present(struct kunit *test)
{
	struct macsmc_fan_test *t = test->priv;

	t->hwmon.fan.guard_listed = true;
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 2500), -ENODEV);
	KUNIT_EXPECT_EQ(test, t->writes, 0);
	fan_test_released(test, t);
}

/* Without guard keys in the device tree there is no temperature guard (the lease still applies). */
static void macsmc_fan_test_no_guard_keys(struct kunit *test)
{
	struct macsmc_fan_test *t = test->priv;

	t->temp[0] = FAN_TEST_T95;
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 2500), 0);
	fan_test_watch(t);
	KUNIT_EXPECT_TRUE(test, t->fans[0].manual);
	t->fans[0].lease_until = jiffies - 1;
	fan_test_watch(t);
	fan_test_released(test, t);
}

/* A target the writer does not repeat lapses; one written again keeps going. */
static void macsmc_fan_test_lease(struct kunit *test)
{
	struct macsmc_fan_test *t = test->priv;
	unsigned long first;

	fan_test_guard(t);
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 2500), 0);
	first = t->fans[0].lease_until;
	t->fans[0].lease_until = jiffies + 2;
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 2500), 0);
	KUNIT_EXPECT_TRUE(test, time_after_eq(t->fans[0].lease_until, first));
	fan_test_watch(t);
	KUNIT_EXPECT_TRUE(test, t->fans[0].manual);

	t->fans[0].lease_until = jiffies - 1;
	fan_test_watch(t);
	fan_test_released(test, t);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&t->hwmon.fan.watch));
}

/* A hand-back the SMC refuses keeps the watch running until it succeeds. */
static void macsmc_fan_test_watch_retries(struct kunit *test)
{
	struct macsmc_fan_test *t = test->priv;

	fan_test_guard(t);
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 2500), 0);
	t->fans[0].lease_until = jiffies - 1;
	t->fail_key = SMC_KEY(F0Md);
	fan_test_watch(t);
	KUNIT_EXPECT_TRUE(test, t->fans[0].manual);
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&t->hwmon.fan.watch));
	t->fail_key = 0;
	fan_test_watch(t);
	fan_test_released(test, t);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&t->hwmon.fan.watch));
}

/* The watch leaves a fan a kernel policy holds alone. */
static void macsmc_fan_test_watch_skips_kernel(struct kunit *test)
{
	struct macsmc_fan_test *t = test->priv;

	fan_test_guard(t);
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 2500), 0);
	t->fans[0].kernel = true;
	t->fans[0].lease_until = jiffies - 1;
	t->temp[0] = FAN_TEST_T95;
	fan_test_watch(t);
	KUNIT_EXPECT_TRUE(test, t->fans[0].manual);
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 0), 0);
}

/* Unbind, suspend and shutdown end the watch with the fans. */
static void macsmc_fan_test_restore_cancels_watch(struct kunit *test)
{
	struct macsmc_fan_test *t = test->priv;

	fan_test_guard(t);
	KUNIT_ASSERT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 2500), 0);
	KUNIT_ASSERT_TRUE(test, delayed_work_pending(&t->hwmon.fan.watch));
	macsmc_hwmon_fans_restore_action(&t->hwmon);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&t->hwmon.fan.watch));
	fan_test_released(test, t);
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 2500), -EBUSY);
}

/* The lease is clamped; the guard limit is the device tree's and fan_guard_c can only lower it. */
static void macsmc_fan_test_params_clamped(struct kunit *test)
{
	struct macsmc_fan_test *t = test->priv;

	fan_lease_s = 0;
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_lease_jiffies(), 10UL * HZ);
	fan_lease_s = 1000000;
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_lease_jiffies(), 3600UL * HZ);
	t->hwmon.fan.guard_limit = 90000;
	fan_guard_c = 0;
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_guard_limit(&t->hwmon), 90000L);
	fan_guard_c = 500;
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_guard_limit(&t->hwmon), 90000L);
	fan_guard_c = 70;
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_guard_limit(&t->hwmon), 70000L);
	t->hwmon.fan.guard_hyst = 10000;
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_guard_release(&t->hwmon), 60000L);
	fan_guard_c = 0;
	t->hwmon.fan.guard_limit = 0;
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_guard_limit(&t->hwmon), 0L);
}

/* Guard keys without a limit in the device tree: manual control is refused, nothing is written. */
static void macsmc_fan_test_no_limit_refuses(struct kunit *test)
{
	struct macsmc_fan_test *t = test->priv;

	fan_test_guard(t);
	t->hwmon.fan.guard_limit = 0;
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_set_fan(&t->hwmon, 0, 2500), -ENODEV);
	KUNIT_EXPECT_EQ(test, t->writes, 0);
}

static int fan_test_fault_info(struct apple_smc *smc, smc_key key,
			       struct apple_smc_key_info *info)
{
	struct macsmc_fan_test *t = container_of(smc, struct macsmc_fan_test, smc);

	KUNIT_EXPECT_EQ(t->test, key, SMC_KEY(FBAD));
	if (!t->fbad_info.type_code)
		return -ENOENT;
	*info = t->fbad_info;
	return 0;
}

static void macsmc_fan_test_fault_mask(struct kunit *test)
{
	struct macsmc_fan_test *t = test->priv;
	static const struct {
		const char *type;
		u8 size;
		u8 bytes[4];
		u32 mask;
	} valid[] = {
		{ "hex_", 1, { 0x80 }, 0x80 },
		{ "hex_", 2, { 0x02, 0x81 }, 0x8102 },
		{ "hex_", 4, { 0x04, 0x03, 0x02, 0x81 }, 0x81020304 },
		{ "ui8 ", 1, { 0 }, 0 },
		{ "ui8 ", 1, { 0x80 }, 0x80 },
		{ "ui16", 2, { 0x02, 0x81 }, 0x8102 },
		{ "ui32", 4, { 0x04, 0x03, 0x02, 0x81 }, 0x81020304 },
	};
	int i;

	kunit_activate_static_stub(test, apple_smc_get_key_info, fan_test_fault_info);
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_fan_fault_mask(&t->smc), 0);
	t->fbad_info.flags = APPLE_SMC_READABLE;
	for (i = 0; i < ARRAY_SIZE(valid); i++) {
		t->fbad_info.type_code = _SMC_KEY(valid[i].type);
		t->fbad_info.size = valid[i].size;
		memcpy(t->fbad, valid[i].bytes, valid[i].size);
		KUNIT_EXPECT_EQ(test, macsmc_hwmon_fan_fault_mask(&t->smc), valid[i].mask);
	}
	t->fail_read_key = SMC_KEY(FBAD);
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_fan_fault_mask(&t->smc), 0);
	t->fail_read_key = 0;
	t->fbad_info.flags = APPLE_SMC_WRITABLE;
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_fan_fault_mask(&t->smc), 0);
	t->fbad_info.flags = APPLE_SMC_READABLE;
	t->fbad_info.size = 3;
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_fan_fault_mask(&t->smc), 0);
	t->fbad_info.type_code = SMC_KEY(hex_);
	t->fbad_info.size = 8;
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_fan_fault_mask(&t->smc), 0);
	t->fbad_info.size = 4;
	t->fbad_info.type_code = SMC_KEY(si32);
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_fan_fault_mask(&t->smc), 0);
	KUNIT_EXPECT_EQ(test, t->fbad_reads, ARRAY_SIZE(valid) + 1);

	t->fbad_info.type_code = SMC_KEY(hex_);
	t->fbad_info.size = 4;
	t->fbad[0] = 0x02;
	t->fbad[1] = 0x81;
	t->fbad_short_read = 2;
	KUNIT_EXPECT_EQ(test, macsmc_hwmon_fan_fault_mask(&t->smc), 0);
	KUNIT_EXPECT_EQ(test, t->fbad_reads, ARRAY_SIZE(valid) + 2);
}

static struct kunit_case macsmc_fan_test_cases[] = {
	KUNIT_CASE(macsmc_fan_test_fault_mask),
	KUNIT_CASE(macsmc_fan_test_stopped_manual_busy),
	KUNIT_CASE(macsmc_fan_test_manual_busy_timeout),
	KUNIT_CASE(macsmc_fan_test_spinning),
	KUNIT_CASE(macsmc_fan_test_unlock_and_release),
	KUNIT_CASE(macsmc_fan_test_clamp),
	KUNIT_CASE(macsmc_fan_test_target_write_fails),
	KUNIT_CASE(macsmc_fan_test_two_fans),
	KUNIT_CASE(macsmc_fan_test_no_unlock_key),
	KUNIT_CASE(macsmc_fan_test_not_manual),
	KUNIT_CASE(macsmc_fan_test_legacy),
	KUNIT_CASE(macsmc_fan_test_legacy_write_only),
	KUNIT_CASE(macsmc_fan_test_untouched),
	KUNIT_CASE(macsmc_fan_test_suspend_manual),
	KUNIT_CASE(macsmc_fan_test_unlock_fails),
	KUNIT_CASE(macsmc_fan_test_auto_write_fails),
	KUNIT_CASE(macsmc_fan_test_relock_write_fails),
	KUNIT_CASE(macsmc_fan_test_relock_readback_fails),
	KUNIT_CASE(macsmc_fan_test_relock_timeout),
	KUNIT_CASE(macsmc_fan_test_manual_only_request),
	KUNIT_CASE(macsmc_fan_test_no_limit_refuses),
	KUNIT_CASE(macsmc_fan_test_guard_cool),
	KUNIT_CASE(macsmc_fan_test_guard_hot_refuses),
	KUNIT_CASE(macsmc_fan_test_guard_boundary),
	KUNIT_CASE(macsmc_fan_test_guard_trips),
	KUNIT_CASE(macsmc_fan_test_guard_read_fails),
	KUNIT_CASE(macsmc_fan_test_guard_takes_kernel),
	KUNIT_CASE(macsmc_fan_test_guard_max_refused),
	KUNIT_CASE(macsmc_fan_test_guard_restore),
	KUNIT_CASE(macsmc_fan_test_no_hyst_refuses),
	KUNIT_CASE(macsmc_fan_test_guard_none_present),
	KUNIT_CASE(macsmc_fan_test_no_guard_keys),
	KUNIT_CASE(macsmc_fan_test_lease),
	KUNIT_CASE(macsmc_fan_test_watch_retries),
	KUNIT_CASE(macsmc_fan_test_watch_skips_kernel),
	KUNIT_CASE(macsmc_fan_test_restore_cancels_watch),
	KUNIT_CASE(macsmc_fan_test_params_clamped),
	{}
};

static struct kunit_suite macsmc_fan_test_suite = {
	.name = "macsmc-hwmon-fan",
	.init = macsmc_fan_test_init,
	.exit = macsmc_fan_test_exit,
	.test_cases = macsmc_fan_test_cases,
};
kunit_test_suites(&macsmc_hwmon_test_suite, &macsmc_fan_test_suite);
