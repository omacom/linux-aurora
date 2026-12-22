// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * KUnit tests for the Apple SMC reboot driver: the MBSE key and NVMEM flag
 * sequence before a restart or power off, the boot error and panic counters,
 * and the ac_power_mode attribute over the PMU's power-on policy byte.
 *
 * SMC writes go to a static stub on apple_smc_write() (see
 * MFD_MACSMC_KUNIT_TEST). The PMU cells are real NVMEM cells of a RAM-backed
 * NVMEM device, found through a cell lookup table.
 *
 * Included by macsmc-reboot.c.
 */

#include <kunit/device.h>
#include <kunit/platform_device.h>
#include <kunit/static_stub.h>
#include <kunit/test.h>
#include <linux/atomic.h>
#include <linux/ktime.h>
#include <linux/nvmem-provider.h>

enum {
	REBOOT_TEST_SHUTDOWN_FLAG,
	REBOOT_TEST_BOOT_STAGE,
	REBOOT_TEST_BOOT_ERROR_COUNT,
	REBOOT_TEST_PANIC_COUNT,
	REBOOT_TEST_PM_SETTING,
	REBOOT_TEST_NR_CELLS,
};

static const char * const macsmc_reboot_test_cells[] = {
	[REBOOT_TEST_SHUTDOWN_FLAG]	= "shutdown_flag",
	[REBOOT_TEST_BOOT_STAGE]	= "boot_stage",
	[REBOOT_TEST_BOOT_ERROR_COUNT]	= "boot_error_count",
	[REBOOT_TEST_PANIC_COUNT]	= "panic_count",
	[REBOOT_TEST_PM_SETTING]	= "pm_setting",
};

struct macsmc_reboot_test_write {
	u32 where;	/* SMC key, or NVMEM offset */
	size_t size;
	u32 val;
};

struct macsmc_reboot_test {
	struct apple_smc smc;
	u8 shmem[256];
	struct macsmc_reboot reboot;
	struct device *dev;
	u8 nvmem[REBOOT_TEST_NR_CELLS];
	/* NVMEM writes and SMC writes, each in order */
	struct macsmc_reboot_test_write nv_writes[8];
	unsigned int nr_nv_writes;
	struct macsmc_reboot_test_write smc_writes[4];
	unsigned int nr_smc_writes;
	int smc_ret;
	int fail_offset;
	struct nvmem_cell_lookup lookups[REBOOT_TEST_NR_CELLS];
};

static int macsmc_reboot_test_smc_write(struct apple_smc *smc, smc_key key,
					const void *buf, size_t size)
{
	struct macsmc_reboot_test *ctx = container_of(smc, struct macsmc_reboot_test, smc);
	struct macsmc_reboot_test_write *w;

	if (ctx->nr_smc_writes < ARRAY_SIZE(ctx->smc_writes)) {
		w = &ctx->smc_writes[ctx->nr_smc_writes];
		w->where = key;
		w->size = size;
		w->val = 0;
		memcpy(&w->val, buf, min(size, sizeof(w->val)));
	}
	ctx->nr_smc_writes++;
	return ctx->smc_ret;
}

static int macsmc_reboot_test_reg_read(void *priv, unsigned int offset, void *val,
				       size_t bytes)
{
	struct macsmc_reboot_test *ctx = priv;

	memcpy(val, ctx->nvmem + offset, bytes);
	return 0;
}

static int macsmc_reboot_test_reg_write(void *priv, unsigned int offset, void *val,
					size_t bytes)
{
	struct macsmc_reboot_test *ctx = priv;
	struct macsmc_reboot_test_write *w;

	if (offset == ctx->fail_offset)
		return -EIO;
	if (ctx->nr_nv_writes < ARRAY_SIZE(ctx->nv_writes)) {
		w = &ctx->nv_writes[ctx->nr_nv_writes];
		w->where = offset;
		w->size = bytes;
		w->val = *(u8 *)val;
	}
	ctx->nr_nv_writes++;
	memcpy(ctx->nvmem + offset, val, bytes);
	return 0;
}

static void macsmc_reboot_test_del_lookups(void *data)
{
	struct macsmc_reboot_test *ctx = data;

	nvmem_del_cell_lookups(ctx->lookups, ARRAY_SIZE(ctx->lookups));
}

KUNIT_DEFINE_ACTION_WRAPPER(macsmc_reboot_test_cell_put, nvmem_cell_put,
			    struct nvmem_cell *);

static struct nvmem_cell *macsmc_reboot_test_cell(struct kunit *test,
						  struct macsmc_reboot_test *ctx,
						  unsigned int idx)
{
	struct nvmem_cell *cell = nvmem_cell_get(ctx->dev, macsmc_reboot_test_cells[idx]);

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, cell);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, macsmc_reboot_test_cell_put,
							cell), 0);
	return cell;
}

/* Delayed kobject release can leave the previous driver's name in sysfs. */
static struct device *macsmc_test_device(struct kunit *test, const char *role)
{
	static atomic_t id = ATOMIC_INIT(0);
	char name[32];

	snprintf(name, sizeof(name), "macsmc-%s-%d", role, atomic_inc_return(&id));
	return kunit_device_register(test, name);
}

/* A reboot handler with every cell, as macsmc_reboot_probe() leaves it. */
static struct macsmc_reboot_test *macsmc_reboot_test_setup(struct kunit *test)
{
	struct nvmem_config config = {};
	struct nvmem_cell_info *cells;
	struct macsmc_reboot_test *ctx;
	struct nvmem_device *nvmem;
	struct device *provider;
	int i;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	cells = kunit_kcalloc(test, REBOOT_TEST_NR_CELLS, sizeof(*cells), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, cells);
	ctx->fail_offset = -1;
	mutex_init(&ctx->smc.mutex);
	spin_lock_init(&ctx->smc.lock);
	/* Any SMC command fails: the SMC never booted. */
	ctx->smc.shmem.iomem = (void __force __iomem *)ctx->shmem;

	for (i = 0; i < REBOOT_TEST_NR_CELLS; i++) {
		cells[i].name = macsmc_reboot_test_cells[i];
		cells[i].offset = i;
		cells[i].bytes = 1;
	}

	provider = macsmc_test_device(test, "nvmem");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, provider);
	config.dev = provider;
	config.name = "macsmc-reboot-test";
	config.id = NVMEM_DEVID_AUTO;
	config.cells = cells;
	config.ncells = REBOOT_TEST_NR_CELLS;
	config.ignore_wp = true;
	config.reg_read = macsmc_reboot_test_reg_read;
	config.reg_write = macsmc_reboot_test_reg_write;
	config.size = REBOOT_TEST_NR_CELLS;
	config.priv = ctx;
	nvmem = devm_nvmem_register(provider, &config);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, nvmem);

	ctx->dev = macsmc_test_device(test, "reboot");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, ctx->dev);
	for (i = 0; i < REBOOT_TEST_NR_CELLS; i++) {
		ctx->lookups[i].nvmem_name = nvmem_dev_name(nvmem);
		ctx->lookups[i].cell_name = macsmc_reboot_test_cells[i];
		ctx->lookups[i].dev_id = dev_name(ctx->dev);
		ctx->lookups[i].con_id = macsmc_reboot_test_cells[i];
	}
	nvmem_add_cell_lookups(ctx->lookups, ARRAY_SIZE(ctx->lookups));
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, macsmc_reboot_test_del_lookups,
							ctx), 0);

	ctx->reboot.dev = ctx->dev;
	ctx->reboot.smc = &ctx->smc;
	mutex_init(&ctx->reboot.pm_setting_lock);
	for (i = 0; i < ARRAY_SIZE(nvmem_names); i++) {
		KUNIT_ASSERT_STREQ(test, nvmem_names[i], macsmc_reboot_test_cells[i]);
		ctx->reboot.nvm_cells[i] = macsmc_reboot_test_cell(test, ctx, i);
	}
	ctx->reboot.pm_setting = macsmc_reboot_test_cell(test, ctx, REBOOT_TEST_PM_SETTING);
	ctx->reboot.reboot_notify.notifier_call = macsmc_reboot_notify;
	dev_set_drvdata(ctx->dev, &ctx->reboot);

	kunit_activate_static_stub(test, apple_smc_write, macsmc_reboot_test_smc_write);
	return ctx;
}

static int macsmc_reboot_test_notify(struct macsmc_reboot_test *ctx, unsigned long action)
{
	return macsmc_reboot_notify(&ctx->reboot.reboot_notify, action, NULL);
}

static void macsmc_reboot_test_expect_nv(struct kunit *test, struct macsmc_reboot_test *ctx,
					 unsigned int idx, unsigned int cell, u8 val)
{
	KUNIT_ASSERT_LT(test, idx, ctx->nr_nv_writes);
	KUNIT_EXPECT_EQ_MSG(test, ctx->nv_writes[idx].where, cell, "write %u", idx);
	KUNIT_EXPECT_EQ_MSG(test, ctx->nv_writes[idx].size, 1, "write %u", idx);
	KUNIT_EXPECT_EQ_MSG(test, ctx->nv_writes[idx].val, val, "write %u", idx);
}

static void macsmc_reboot_test_expect_mbse(struct kunit *test, struct macsmc_reboot_test *ctx,
					   smc_key val)
{
	KUNIT_ASSERT_EQ(test, ctx->nr_smc_writes, 1);
	KUNIT_EXPECT_EQ(test, ctx->smc_writes[0].where, SMC_KEY(MBSE));
	KUNIT_EXPECT_EQ(test, ctx->smc_writes[0].size, sizeof(u32));
	KUNIT_EXPECT_EQ(test, ctx->smc_writes[0].val, val);
}

/* Restart: MBSE = rest, a clean boot_stage and shutdown_flag 0 (power back on). */
static void macsmc_reboot_test_notify_restart(struct kunit *test)
{
	struct macsmc_reboot_test *ctx = macsmc_reboot_test_setup(test);

	ctx->nvmem[REBOOT_TEST_BOOT_STAGE] = BOOT_STAGE_KERNEL_STARTED;
	ctx->nvmem[REBOOT_TEST_SHUTDOWN_FLAG] = 1;
	KUNIT_EXPECT_EQ(test, macsmc_reboot_test_notify(ctx, SYS_RESTART), NOTIFY_OK);
	macsmc_reboot_test_expect_mbse(test, ctx, SMC_KEY(rest));
	KUNIT_ASSERT_EQ(test, ctx->nr_nv_writes, 2);
	macsmc_reboot_test_expect_nv(test, ctx, 0, REBOOT_TEST_BOOT_STAGE, BOOT_STAGE_SHUTDOWN);
	macsmc_reboot_test_expect_nv(test, ctx, 1, REBOOT_TEST_SHUTDOWN_FLAG, 0);
}

/* Power off: MBSE = offw, a clean boot_stage and shutdown_flag 1 (stay off). */
static void macsmc_reboot_test_notify_power_off(struct kunit *test)
{
	struct macsmc_reboot_test *ctx = macsmc_reboot_test_setup(test);

	ctx->nvmem[REBOOT_TEST_BOOT_STAGE] = BOOT_STAGE_KERNEL_STARTED;
	KUNIT_EXPECT_EQ(test, macsmc_reboot_test_notify(ctx, SYS_POWER_OFF), NOTIFY_OK);
	macsmc_reboot_test_expect_mbse(test, ctx, SMC_KEY(offw));
	KUNIT_ASSERT_EQ(test, ctx->nr_nv_writes, 2);
	macsmc_reboot_test_expect_nv(test, ctx, 0, REBOOT_TEST_BOOT_STAGE, BOOT_STAGE_SHUTDOWN);
	macsmc_reboot_test_expect_nv(test, ctx, 1, REBOOT_TEST_SHUTDOWN_FLAG, 1);
}

/* A halt is not ours to prepare: nothing is written. */
static void macsmc_reboot_test_notify_other(struct kunit *test)
{
	struct macsmc_reboot_test *ctx = macsmc_reboot_test_setup(test);

	KUNIT_EXPECT_EQ(test, macsmc_reboot_test_notify(ctx, SYS_HALT), NOTIFY_DONE);
	KUNIT_EXPECT_EQ(test, macsmc_reboot_test_notify(ctx, SYS_DOWN + 100), NOTIFY_DONE);
	KUNIT_EXPECT_EQ(test, ctx->nr_smc_writes, 0);
	KUNIT_EXPECT_EQ(test, ctx->nr_nv_writes, 0);
}

/* Missing cells are skipped; MBSE is still written. */
static void macsmc_reboot_test_notify_no_cells(struct kunit *test)
{
	struct macsmc_reboot_test *ctx = macsmc_reboot_test_setup(test);

	ctx->reboot.nvm.shutdown_flag = NULL;
	ctx->reboot.nvm.boot_stage = NULL;
	KUNIT_EXPECT_EQ(test, macsmc_reboot_test_notify(ctx, SYS_POWER_OFF), NOTIFY_OK);
	macsmc_reboot_test_expect_mbse(test, ctx, SMC_KEY(offw));
	KUNIT_EXPECT_EQ(test, ctx->nr_nv_writes, 0);
}

/* A failed MBSE write does not stop the PMU flags from being written. */
static void macsmc_reboot_test_notify_mbse_error(struct kunit *test)
{
	struct macsmc_reboot_test *ctx = macsmc_reboot_test_setup(test);

	ctx->smc_ret = -ETIMEDOUT;
	KUNIT_EXPECT_EQ(test, macsmc_reboot_test_notify(ctx, SYS_POWER_OFF), NOTIFY_OK);
	KUNIT_EXPECT_EQ(test, ctx->nr_nv_writes, 2);
	KUNIT_EXPECT_EQ(test, ctx->nvmem[REBOOT_TEST_SHUTDOWN_FLAG], 1);

	/* Nor does a failed boot_stage write stop shutdown_flag. */
	ctx->smc_ret = 0;
	ctx->fail_offset = REBOOT_TEST_BOOT_STAGE;
	KUNIT_EXPECT_EQ(test, macsmc_reboot_test_notify(ctx, SYS_RESTART), NOTIFY_OK);
	KUNIT_EXPECT_EQ(test, ctx->nvmem[REBOOT_TEST_SHUTDOWN_FLAG], 0);
}

/* Logged boot errors and panics are cleared: panic_count first. */
static void macsmc_reboot_test_error_counts(struct kunit *test)
{
	struct macsmc_reboot_test *ctx = macsmc_reboot_test_setup(test);

	ctx->nvmem[REBOOT_TEST_BOOT_ERROR_COUNT] = 2;
	ctx->nvmem[REBOOT_TEST_PANIC_COUNT] = 0;
	macsmc_power_init_error_counts(&ctx->reboot);
	KUNIT_ASSERT_EQ(test, ctx->nr_nv_writes, 2);
	macsmc_reboot_test_expect_nv(test, ctx, 0, REBOOT_TEST_PANIC_COUNT, 0);
	macsmc_reboot_test_expect_nv(test, ctx, 1, REBOOT_TEST_BOOT_ERROR_COUNT, 0);

	ctx->nr_nv_writes = 0;
	ctx->nvmem[REBOOT_TEST_PANIC_COUNT] = 0xff;
	macsmc_power_init_error_counts(&ctx->reboot);
	KUNIT_EXPECT_EQ(test, ctx->nr_nv_writes, 2);
	KUNIT_EXPECT_EQ(test, ctx->nvmem[REBOOT_TEST_PANIC_COUNT], 0);

	/* Nothing logged: nothing written. */
	ctx->nr_nv_writes = 0;
	macsmc_power_init_error_counts(&ctx->reboot);
	KUNIT_EXPECT_EQ(test, ctx->nr_nv_writes, 0);
}

/* Without both counter cells the counters are left alone. */
static void macsmc_reboot_test_error_counts_missing(struct kunit *test)
{
	struct macsmc_reboot_test *ctx = macsmc_reboot_test_setup(test);

	ctx->nvmem[REBOOT_TEST_BOOT_ERROR_COUNT] = 3;
	ctx->nvmem[REBOOT_TEST_PANIC_COUNT] = 4;
	ctx->reboot.nvm.panic_count = NULL;
	macsmc_power_init_error_counts(&ctx->reboot);
	KUNIT_EXPECT_EQ(test, ctx->nr_nv_writes, 0);
	KUNIT_EXPECT_EQ(test, ctx->nvmem[REBOOT_TEST_BOOT_ERROR_COUNT], 3);
}

/* Bit 5 clear powers on at connect; otherwise bit 0 picks off or restore. */
static void macsmc_reboot_test_ac_mode_decode(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, macsmc_ac_power_mode(0x21), AC_POWER_OFF);
	KUNIT_EXPECT_EQ(test, macsmc_ac_power_mode(0xff), AC_POWER_OFF);
	KUNIT_EXPECT_EQ(test, macsmc_ac_power_mode(0x20), AC_POWER_RESTORE);
	KUNIT_EXPECT_EQ(test, macsmc_ac_power_mode(0xfe), AC_POWER_RESTORE);
	KUNIT_EXPECT_EQ(test, macsmc_ac_power_mode(0x01), AC_POWER_ALWAYS);
	KUNIT_EXPECT_EQ(test, macsmc_ac_power_mode(0x00), AC_POWER_ALWAYS);
	KUNIT_EXPECT_EQ(test, macsmc_ac_power_mode(0xde), AC_POWER_ALWAYS);
}

static void macsmc_reboot_test_expect_show(struct kunit *test, struct macsmc_reboot_test *ctx,
					   u8 setting, const char *expect)
{
	char *buf = kunit_kzalloc(test, PAGE_SIZE, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, buf);
	ctx->nvmem[REBOOT_TEST_PM_SETTING] = setting;
	KUNIT_EXPECT_EQ(test, ac_power_mode_show(ctx->dev, &dev_attr_ac_power_mode, buf),
			strlen(expect));
	KUNIT_EXPECT_STREQ(test, buf, expect);
}

static void macsmc_reboot_test_ac_mode_show(struct kunit *test)
{
	struct macsmc_reboot_test *ctx = macsmc_reboot_test_setup(test);

	macsmc_reboot_test_expect_show(test, ctx, 0x21, "[off] restore always\n");
	macsmc_reboot_test_expect_show(test, ctx, 0xa0, "off [restore] always\n");
	macsmc_reboot_test_expect_show(test, ctx, 0x80, "off restore [always]\n");
	KUNIT_EXPECT_EQ(test, ctx->nr_nv_writes, 0);
}

static ssize_t macsmc_reboot_test_store(struct macsmc_reboot_test *ctx, const char *buf)
{
	return ac_power_mode_store(ctx->dev, &dev_attr_ac_power_mode, buf, strlen(buf));
}

/* A store changes bits 0 and 5 only, and only when the mode changes. */
static void macsmc_reboot_test_ac_mode_store(struct kunit *test)
{
	struct macsmc_reboot_test *ctx = macsmc_reboot_test_setup(test);

	ctx->nvmem[REBOOT_TEST_PM_SETTING] = 0x80 | PM_SETTING_AC_POWER_MASK;
	KUNIT_EXPECT_EQ(test, macsmc_reboot_test_store(ctx, "restore\n"), 8);
	KUNIT_EXPECT_EQ(test, ctx->nvmem[REBOOT_TEST_PM_SETTING], 0xa0);
	KUNIT_EXPECT_EQ(test, macsmc_reboot_test_store(ctx, "always"), 6);
	KUNIT_EXPECT_EQ(test, ctx->nvmem[REBOOT_TEST_PM_SETTING], 0x81);
	KUNIT_EXPECT_EQ(test, macsmc_reboot_test_store(ctx, "off"), 3);
	KUNIT_EXPECT_EQ(test, ctx->nvmem[REBOOT_TEST_PM_SETTING], 0xa1);
	KUNIT_ASSERT_EQ(test, ctx->nr_nv_writes, 3);
	macsmc_reboot_test_expect_nv(test, ctx, 0, REBOOT_TEST_PM_SETTING, 0xa0);

	/* Unchanged: no write. */
	KUNIT_EXPECT_EQ(test, macsmc_reboot_test_store(ctx, "off\n"), 4);
	KUNIT_EXPECT_EQ(test, ctx->nr_nv_writes, 3);
}

static void macsmc_reboot_test_ac_mode_store_errors(struct kunit *test)
{
	struct macsmc_reboot_test *ctx = macsmc_reboot_test_setup(test);

	ctx->nvmem[REBOOT_TEST_PM_SETTING] = 0x21;
	KUNIT_EXPECT_EQ(test, macsmc_reboot_test_store(ctx, "on"), -EINVAL);
	KUNIT_EXPECT_EQ(test, macsmc_reboot_test_store(ctx, ""), -EINVAL);
	KUNIT_EXPECT_EQ(test, ctx->nr_nv_writes, 0);

	ctx->fail_offset = REBOOT_TEST_PM_SETTING;
	KUNIT_EXPECT_EQ(test, macsmc_reboot_test_store(ctx, "always"), -EIO);
	KUNIT_EXPECT_EQ(test, ctx->nvmem[REBOOT_TEST_PM_SETTING], 0x21);
}

/* ac_power_mode exists only with a pm_setting cell. */
static void macsmc_reboot_test_ac_mode_visible(struct kunit *test)
{
	struct macsmc_reboot_test *ctx = macsmc_reboot_test_setup(test);
	struct attribute *attr = &dev_attr_ac_power_mode.attr;

	KUNIT_EXPECT_EQ(test, macsmc_reboot_attr_visible(&ctx->dev->kobj, attr, 0), 0644);
	ctx->reboot.pm_setting = NULL;
	KUNIT_EXPECT_EQ(test, macsmc_reboot_attr_visible(&ctx->dev->kobj, attr, 0), 0);
	dev_set_drvdata(ctx->dev, NULL);
	KUNIT_EXPECT_EQ(test, macsmc_reboot_attr_visible(&ctx->dev->kobj, attr, 0), 0);
}

/*
 * off1 and phra are atomic writes. On a booted SMC that has not entered
 * atomic mode they are refused. The restart handler returns at once; the
 * power-off handler retries a refused off1 three times, 100 ms apart, and
 * then returns. Neither waits for the power to go (5 s, then a warning).
 */
static void macsmc_reboot_test_atomic_refused(struct kunit *test)
{
	struct macsmc_reboot_test *ctx = macsmc_reboot_test_setup(test);
	struct sys_off_data data = { .cb_data = &ctx->reboot };
	ktime_t start;

	ctx->smc.boot_stage = APPLE_SMC_INITIALIZED;
	ctx->smc.atomic_mode = false;
	/* What refuses is the atomic mode check, not the boot stage. */
	KUNIT_ASSERT_EQ(test, apple_smc_write_u32_atomic(&ctx->smc, SMC_KEY(MBSE),
							 SMC_KEY(off1)), -EIO);

	start = ktime_get();
	KUNIT_EXPECT_EQ(test, macsmc_power_off(&data), NOTIFY_OK);
	KUNIT_EXPECT_GE(test, ktime_ms_delta(ktime_get(), start), 300);
	KUNIT_EXPECT_LT(test, ktime_ms_delta(ktime_get(), start), 1000);
	start = ktime_get();
	KUNIT_EXPECT_EQ(test, macsmc_restart(&data), NOTIFY_OK);
	KUNIT_EXPECT_LT(test, ktime_ms_delta(ktime_get(), start), 50);
}

struct macsmc_mess_case {
	const char *name;
	int info_ret;
	bool unreadable;
	bool bad_type;
	bool bad_size;
	int read_ret;
	u8 value;
	int error;
	int reads;
};

static const struct macsmc_mess_case macsmc_mess_cases[] = {
	{ "missing", .info_ret = -ENOENT, .error = -ENOENT },
	{ "lookup_error", .info_ret = -EIO, .error = -EIO },
	{ "unreadable", .unreadable = true, .error = -EACCES },
	{ "wrong_type", .bad_type = true, .error = -EINVAL },
	{ "wrong_size", .bad_size = true, .error = -EMSGSIZE },
	{ "read_error", .read_ret = -EIO, .value = 0xfe, .error = -EIO, .reads = 1 },
	{ "timeout", .read_ret = -ETIMEDOUT, .error = -ETIMEDOUT, .reads = 1 },
	{ "short_read", .read_ret = 0, .value = 0xfe, .error = -EIO, .reads = 1 },
	{ "zero", .read_ret = 1, .reads = 1 },
	{ "nonzero", .read_ret = 1, .value = 0x42, .reads = 1 },
	{ "positive_info", .info_ret = 6, .read_ret = 1, .value = 1, .reads = 1 },
	{ "high_bit", .read_ret = 1, .value = 0xfe, .reads = 1 },
};

KUNIT_ARRAY_PARAM_DESC(macsmc_mess, macsmc_mess_cases, name);

struct macsmc_shutdown_test {
	struct device_node *root;
	bool want_smc_first;
	struct apple_smc smc;
	struct device_node node;
	const struct macsmc_mess_case *mess_case;
	int fail_handler;
	int lookups;
	int reads;
	int handlers;
	int notifiers;
	int notifier_ret;
	struct kunit *test;
	struct macsmc_mess trace;
	int events;
};

static int macsmc_shutdown_test_info(struct apple_smc *smc, smc_key key,
				     struct apple_smc_key_info *info)
{
	struct macsmc_shutdown_test *ctx = container_of(smc, struct macsmc_shutdown_test, smc);
	struct kunit *test = kunit_get_current_test();
	const struct macsmc_mess_case *param = ctx->mess_case;

	KUNIT_ASSERT_NOT_NULL(test, param);
	KUNIT_EXPECT_EQ(test, key, SMC_KEY(MESS));
	ctx->lookups++;
	info->flags = param->unreadable ? APPLE_SMC_WRITABLE : APPLE_SMC_READABLE;
	info->type_code = param->bad_type ? _SMC_KEY("si8 ") : _SMC_KEY("ui8 ");
	info->size = param->bad_size ? 2 : 1;
	return param->info_ret;
}

static int macsmc_shutdown_test_read(struct apple_smc *smc, smc_key key, void *buf, size_t size)
{
	struct macsmc_shutdown_test *ctx = container_of(smc, struct macsmc_shutdown_test, smc);
	struct kunit *test = kunit_get_current_test();
	const struct macsmc_mess_case *param = ctx->mess_case;

	KUNIT_ASSERT_NOT_NULL(test, param);
	KUNIT_EXPECT_EQ(test, key, SMC_KEY(MESS));
	KUNIT_EXPECT_EQ(test, size, sizeof(param->value));
	ctx->reads++;
	/* A failed operation may still have touched the output buffer. */
	*(u8 *)buf = param->value;
	return param->read_ret;
}

static int macsmc_shutdown_test_write(struct apple_smc *smc, smc_key key,
				      const void *buf, size_t size)
{
	KUNIT_FAIL(kunit_get_current_test(), "unexpected SMC write to %p4ch", &key);
	return -EIO;
}

static struct macsmc_shutdown_test *
macsmc_shutdown_setup(struct kunit *test, const struct macsmc_mess_case *param)
{
	struct macsmc_shutdown_test *ctx;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	ctx->test = test;
	ctx->mess_case = param;
	ctx->fail_handler = -1;
	kunit_activate_static_stub(test, apple_smc_get_key_info, macsmc_shutdown_test_info);
	kunit_activate_static_stub(test, apple_smc_read, macsmc_shutdown_test_read);
	kunit_activate_static_stub(test, apple_smc_write, macsmc_shutdown_test_write);
	return ctx;
}

static void macsmc_expect_mess(struct kunit *test, struct macsmc_mess mess)
{
	const struct macsmc_mess_case *param = test->param_value;

	KUNIT_EXPECT_EQ(test, mess.read_attempted, !!param->reads);
	KUNIT_EXPECT_EQ(test, mess.error, param->error);
	KUNIT_EXPECT_EQ(test, mess.valid, !param->error);
	KUNIT_EXPECT_EQ(test, mess.raw_value, param->error ? 0 : param->value);
}

static void macsmc_reboot_test_mess(struct kunit *test)
{
	const struct macsmc_mess_case *param = test->param_value;
	struct macsmc_shutdown_test *ctx = macsmc_shutdown_setup(test, param);
	struct macsmc_mess mess = macsmc_read_mess(&ctx->smc);

	KUNIT_EXPECT_EQ(test, ctx->lookups, 1);
	KUNIT_EXPECT_EQ(test, ctx->reads, param->reads);
	macsmc_expect_mess(test, mess);
}

/* Never install test callbacks on the system's live shutdown chains. */
static int macsmc_test_register_handler(struct device *dev, enum sys_off_mode mode,
					int priority, int (*callback)(struct sys_off_data *data),
					void *data)
{
	static const struct {
		enum sys_off_mode mode;
		int priority;
		int (*callback)(struct sys_off_data *data);
	} expected[] = {
		{ SYS_OFF_MODE_POWER_OFF_PREPARE, SYS_OFF_PRIO_HIGH, macsmc_prepare_atomic },
		{ SYS_OFF_MODE_POWER_OFF, SYS_OFF_PRIO_HIGH, macsmc_power_off },
		{ SYS_OFF_MODE_RESTART_PREPARE, SYS_OFF_PRIO_HIGH, macsmc_prepare_atomic },
		{ SYS_OFF_MODE_RESTART, SYS_OFF_PRIO_DEFAULT, macsmc_restart },
	};
	struct macsmc_reboot *reboot = dev_get_drvdata(dev);
	struct apple_smc *smc = reboot->smc;
	struct macsmc_shutdown_test *ctx = container_of(smc, struct macsmc_shutdown_test, smc);
	struct kunit *test = kunit_get_current_test();
	int i = ctx->handlers++;

	KUNIT_ASSERT_LT(test, i, ARRAY_SIZE(expected));
	KUNIT_EXPECT_EQ(test, mode, expected[i].mode);
	if (mode == SYS_OFF_MODE_RESTART && ctx->want_smc_first)
		KUNIT_EXPECT_EQ(test, priority, SYS_OFF_PRIO_HIGH);
	else
		KUNIT_EXPECT_EQ(test, priority, expected[i].priority);
	KUNIT_EXPECT_PTR_EQ(test, callback, expected[i].callback);
	KUNIT_EXPECT_PTR_EQ(test, data, reboot);
	return i == ctx->fail_handler ? -ENOMEM : 0;
}

static int macsmc_test_register_notifier(struct device *dev, struct notifier_block *nb)
{
	struct macsmc_reboot *reboot = dev_get_drvdata(dev);
	struct apple_smc *smc = reboot->smc;
	struct macsmc_shutdown_test *ctx = container_of(smc, struct macsmc_shutdown_test, smc);
	struct kunit *test = kunit_get_current_test();

	KUNIT_EXPECT_EQ(test, ctx->handlers, 4);
	KUNIT_EXPECT_EQ(test, ctx->lookups, 0);
	KUNIT_EXPECT_PTR_EQ(test, nb, &reboot->reboot_notify);
	KUNIT_EXPECT_PTR_EQ(test, nb->notifier_call, &macsmc_reboot_notify);
	ctx->notifiers++;
	return ctx->notifier_ret;
}

static void macsmc_test_trace_mess(void *data, bool valid, int error, u8 raw_value,
				   bool read_attempted)
{
	struct macsmc_shutdown_test *ctx = data;

	if (kunit_get_current_test() != ctx->test)
		return;
	ctx->events++;
	ctx->trace.valid = valid;
	ctx->trace.error = error;
	ctx->trace.raw_value = raw_value;
	ctx->trace.read_attempted = read_attempted;
}

static void macsmc_test_remove_trace(void *data)
{
	unregister_trace_macsmc_reboot_mess(macsmc_test_trace_mess, data);
	tracepoint_synchronize_unregister();
}

static void macsmc_test_clear_node(void *data)
{
	struct platform_device *pdev = data;

	pdev->dev.of_node = NULL;
}

static int macsmc_shutdown_probe(struct kunit *test, struct macsmc_shutdown_test *ctx)
{
	const struct macsmc_reboot_ops ops = {
		.register_handler = macsmc_test_register_handler,
		.register_notifier = macsmc_test_register_notifier,
		.root = ctx->root,
	};
	struct platform_device *pdev;
	struct device *parent;
	int ret;

	parent = macsmc_test_device(test, "smc");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, parent);
	dev_set_drvdata(parent, &ctx->smc);
	pdev = kunit_platform_device_alloc(test, "macsmc-reboot-test", PLATFORM_DEVID_NONE);
	KUNIT_ASSERT_NOT_NULL(test, pdev);
	/* Drop the borrowed node before the put, which may defer device release. */
	ret = kunit_add_action_or_reset(test, macsmc_test_clear_node, pdev);
	KUNIT_ASSERT_EQ(test, ret, 0);
	pdev->dev.parent = parent;
	pdev->dev.of_node = &ctx->node;
	pdev->dev.init_name = pdev->name;

	if (IS_ENABLED(CONFIG_TRACEPOINTS)) {
		ret = register_trace_macsmc_reboot_mess(macsmc_test_trace_mess, ctx);
		KUNIT_ASSERT_EQ(test, ret, 0);
		ret = kunit_add_action_or_reset(test, macsmc_test_remove_trace, ctx);
		KUNIT_ASSERT_EQ(test, ret, 0);
	}

	return macsmc_reboot_probe_with_ops(pdev, &ops);
}

struct macsmc_handler_case {
	const char *name;
	int index;
};

static const struct macsmc_handler_case macsmc_handler_cases[] = {
	{ "power_off_prepare", 0 },
	{ "power_off", 1 },
	{ "restart_prepare", 2 },
	{ "restart", 3 },
};

KUNIT_ARRAY_PARAM_DESC(macsmc_handler, macsmc_handler_cases, name);

static void macsmc_reboot_test_handler_error(struct kunit *test)
{
	const struct macsmc_handler_case *param = test->param_value;
	struct macsmc_shutdown_test *ctx = macsmc_shutdown_setup(test, NULL);

	ctx->fail_handler = param->index;
	KUNIT_EXPECT_EQ(test, macsmc_shutdown_probe(test, ctx), -ENOMEM);
	KUNIT_EXPECT_EQ(test, ctx->handlers, param->index + 1);
	KUNIT_EXPECT_EQ(test, ctx->notifiers, 0);
	KUNIT_EXPECT_EQ(test, ctx->lookups, 0);
	KUNIT_EXPECT_EQ(test, ctx->reads, 0);
	KUNIT_EXPECT_EQ(test, ctx->events, 0);
}

static void macsmc_reboot_test_notifier_error(struct kunit *test)
{
	struct macsmc_shutdown_test *ctx = macsmc_shutdown_setup(test, NULL);

	ctx->notifier_ret = -EBUSY;
	KUNIT_EXPECT_EQ(test, macsmc_shutdown_probe(test, ctx), -EBUSY);
	KUNIT_EXPECT_EQ(test, ctx->handlers, 4);
	KUNIT_EXPECT_EQ(test, ctx->notifiers, 1);
	KUNIT_EXPECT_EQ(test, ctx->lookups, 0);
	KUNIT_EXPECT_EQ(test, ctx->reads, 0);
	KUNIT_EXPECT_EQ(test, ctx->events, 0);
}

static void macsmc_reboot_test_probe(struct kunit *test)
{
	const struct macsmc_mess_case *param = test->param_value;
	struct macsmc_shutdown_test *ctx = macsmc_shutdown_setup(test, param);

	KUNIT_EXPECT_EQ(test, macsmc_shutdown_probe(test, ctx), 0);
	KUNIT_EXPECT_EQ(test, ctx->notifiers, 1);
	KUNIT_EXPECT_EQ(test, ctx->lookups, 1);
	KUNIT_EXPECT_EQ(test, ctx->reads, param->reads);
	if (IS_ENABLED(CONFIG_TRACEPOINTS)) {
		KUNIT_EXPECT_EQ(test, ctx->events, 1);
		macsmc_expect_mess(test, ctx->trace);
	}
}

struct macsmc_restart_order_case {
	const char *name;
	const char *compatible;
	bool smc_first;
};

static const struct macsmc_restart_order_case macsmc_restart_order_cases[] = {
	{ "j614s", "apple,j614s", true },
	{ "j616s", "apple,j616s", true },
	{ "j714s", "apple,j714s", true },
	{ "j716s", "apple,j716s", true },
	{ "k114s", "apple,k114s", true },
	{ "k116s", "apple,k116s", true },
	{ "j773s", "apple,j773s", false },
	{ "j873s", "apple,j873s", false },
	{ "j614c", "apple,j614c", false },
	{ "j616c", "apple,j616c", false },
	{ "j714c", "apple,j714c", false },
	{ "k114c", "apple,k114c", false },
	{ "j775d", "apple,j775d", false },
	{ "j473", "apple,j473", false },
};

KUNIT_ARRAY_PARAM_DESC(macsmc_restart_order, macsmc_restart_order_cases, name);

static void macsmc_reboot_test_restart_order(struct kunit *test)
{
	const struct macsmc_restart_order_case *param = test->param_value;
	struct macsmc_shutdown_test *ctx = macsmc_shutdown_setup(test, &macsmc_mess_cases[0]);
	struct property *compat = kunit_kzalloc(test, sizeof(*compat), GFP_KERNEL);
	struct device_node *node = kunit_kzalloc(test, sizeof(*node), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, compat);
	KUNIT_ASSERT_NOT_NULL(test, node);
	compat->name = "compatible";
	compat->value = (void *)param->compatible;
	compat->length = strlen(param->compatible) + 1;
	node->properties = compat;
	ctx->root = node;
	ctx->want_smc_first = param->smc_first;

	KUNIT_EXPECT_EQ(test, macsmc_shutdown_probe(test, ctx), 0);
	KUNIT_EXPECT_EQ(test, ctx->handlers, 4);
}

static struct kunit_case macsmc_reboot_test_cases[] = {
	KUNIT_CASE_PARAM(macsmc_reboot_test_restart_order, macsmc_restart_order_gen_params),
	KUNIT_CASE_PARAM(macsmc_reboot_test_mess, macsmc_mess_gen_params),
	KUNIT_CASE_PARAM(macsmc_reboot_test_probe, macsmc_mess_gen_params),
	KUNIT_CASE_PARAM(macsmc_reboot_test_handler_error, macsmc_handler_gen_params),
	KUNIT_CASE(macsmc_reboot_test_notifier_error),
	KUNIT_CASE(macsmc_reboot_test_notify_restart),
	KUNIT_CASE(macsmc_reboot_test_notify_power_off),
	KUNIT_CASE(macsmc_reboot_test_notify_other),
	KUNIT_CASE(macsmc_reboot_test_notify_no_cells),
	KUNIT_CASE(macsmc_reboot_test_notify_mbse_error),
	KUNIT_CASE(macsmc_reboot_test_error_counts),
	KUNIT_CASE(macsmc_reboot_test_error_counts_missing),
	KUNIT_CASE(macsmc_reboot_test_ac_mode_decode),
	KUNIT_CASE(macsmc_reboot_test_ac_mode_show),
	KUNIT_CASE(macsmc_reboot_test_ac_mode_store),
	KUNIT_CASE(macsmc_reboot_test_ac_mode_store_errors),
	KUNIT_CASE(macsmc_reboot_test_ac_mode_visible),
	KUNIT_CASE(macsmc_reboot_test_atomic_refused),
	{}
};

static struct kunit_suite macsmc_reboot_test_suite = {
	.name = "macsmc-reboot",
	.test_cases = macsmc_reboot_test_cases,
};

kunit_test_suite(macsmc_reboot_test_suite);
