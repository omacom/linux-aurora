// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Included by apple-sio.c: the T6041 SIO boot contract. */
#include <kunit/of.h>
#include <kunit/platform_device.h>
#include <kunit/test.h>

struct sio_t6041_test {
	struct device dev;
	struct sio_data sio;
	u32 keys[32];
	u32 values[32];
	unsigned int count;
	u32 fail_key;
	int fail_errno;
};

#define T6041_WIN	0x10000118000ULL	/* a window the loader mapped */

/* What a T6041-aware loader passes: J616s has no optional tables. */
static const u32 sio_t6041_loader[] = {
	0x1e, 0x10000118, 0x1f, 0x30,
	0x0f, 0x1000011c, 0x10, 0x1e000,
	0x30d, 0x1000013c, 0x30e, 0x4000,
	0x1a, 0x10000140, 0x1b, 0x40,
	0x22, 0x10000141, 0x23, 0xd8,
	0x1c, 0x10000142, 0x1d, 0x48,
};

/* The firmware's order, the scalar after the register tables, before the shims. */
static const u32 sio_t6041_expected[][2] = {
	{ 0x0f, 0x1000011c }, { 0x10, 0x1e000 },
	{ 0x1a, 0x10000140 }, { 0x1b, 0x40 },
	{ 0x1e, 0x10000118 }, { 0x1f, 0x30 },
	{ 0x2a, 0 },
	{ 0x22, 0x10000141 }, { 0x23, 0xd8 },
	{ 0x1c, 0x10000142 }, { 0x1d, 0x48 },
	{ 0x30d, 0x1000013c }, { 0x30e, 0x4000 },
};

static const struct sio_t6030_window sio_t6041_windows[] = {
	{ T6041_WIN, 0x2d000 },
};

static struct sio_t6041_test *sio_t6041_alloc(struct kunit *test)
{
	struct sio_t6041_test *t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, t);
	t->sio.dev = &t->dev;
	t->sio.hw = &sio_hw_t6041;
	t->fail_key = U32_MAX;
	return t;
}

static int sio_t6041_set_param(struct sio_data *sio, u32 key, u32 val)
{
	struct sio_t6041_test *t = container_of(sio, struct sio_t6041_test, sio);

	if (t->count >= ARRAY_SIZE(t->keys))
		return -E2BIG;
	t->keys[t->count] = key;
	t->values[t->count++] = val;
	return key == t->fail_key ? t->fail_errno : 0;
}

static int sio_t6041_run(struct sio_t6041_test *t, const u32 *params, unsigned int n)
{
	u32 addr[ARRAY_SIZE(sio_t6041_params)] = {};
	u32 size[ARRAY_SIZE(sio_t6041_params)] = {};
	int err;

	t->count = 0;
	err = sio_t6041_collect(params, n, sio_t6041_windows, ARRAY_SIZE(sio_t6041_windows),
				addr, size, false);
	if (err)
		return err;
	return sio_t6041_send_params(&t->sio, addr, size, sio_t6041_set_param);
}

static void sio_t6041_order_test(struct kunit *test)
{
	struct sio_t6041_test *t = sio_t6041_alloc(test);
	u32 params[ARRAY_SIZE(sio_t6041_loader)];
	unsigned int i, n = ARRAY_SIZE(sio_t6041_loader), rev;

	for (rev = 0; rev < 2; rev++) {
		for (i = 0; i < n; i += 2) {
			unsigned int src = rev ? n - i - 2 : i;

			params[i] = sio_t6041_loader[src];
			params[i + 1] = sio_t6041_loader[src + 1];
		}
		KUNIT_ASSERT_EQ(test, sio_t6041_run(t, params, n), 0);
		KUNIT_ASSERT_EQ(test, t->count, ARRAY_SIZE(sio_t6041_expected));
		for (i = 0; i < t->count; i++) {
			KUNIT_EXPECT_EQ(test, t->keys[i], sio_t6041_expected[i][0]);
			KUNIT_EXPECT_EQ(test, t->values[i], sio_t6041_expected[i][1]);
		}
	}
}

static void sio_t6041_optional_test(struct kunit *test)
{
	struct sio_t6041_test *t = sio_t6041_alloc(test);
	u32 params[ARRAY_SIZE(sio_t6041_loader) + 8];
	unsigned int n = ARRAY_SIZE(sio_t6041_loader);

	memcpy(params, sio_t6041_loader, sizeof(sio_t6041_loader));
	/* SIO registers, then misc tunables: both go before the scalar, in table order */
	params[n++] = 0x28; params[n++] = 0x10000143;
	params[n++] = 0x29; params[n++] = 0x18;
	params[n++] = 0x20; params[n++] = 0x10000144;
	params[n++] = 0x21; params[n++] = 0x30;
	KUNIT_ASSERT_EQ(test, sio_t6041_run(t, params, n), 0);
	KUNIT_ASSERT_EQ(test, t->count, ARRAY_SIZE(sio_t6041_expected) + 4);
	KUNIT_EXPECT_EQ(test, t->keys[6], 0x20U);
	KUNIT_EXPECT_EQ(test, t->keys[7], 0x21U);
	KUNIT_EXPECT_EQ(test, t->keys[8], 0x28U);
	KUNIT_EXPECT_EQ(test, t->values[9], 0x18U);
	KUNIT_EXPECT_EQ(test, t->keys[10], 0x2aU);
	KUNIT_EXPECT_EQ(test, t->keys[11], 0x22U);
	/* Half an optional table */
	KUNIT_EXPECT_EQ(test, sio_t6041_run(t, params, n - 2), -EINVAL);
	KUNIT_EXPECT_EQ(test, t->count, 0U);
}

static void sio_t6041_reject_test(struct kunit *test)
{
	struct sio_t6041_test *t = sio_t6041_alloc(test);
	u32 params[ARRAY_SIZE(sio_t6041_loader) + 2];
	unsigned int n = ARRAY_SIZE(sio_t6041_loader), i;
	/* Each required size, one off: protocol-9 shims, eight device types... */
	static const u32 wrong[][2] = {
		{ 0x23, 0xa0 }, { 0x23, 6 * 32 }, { 0x1d, 0x40 }, { 0x1b, 0x50 },
		{ 0x10, 0x1d000 }, { 0x1f, 0x18 }, { 0x30e, 0x8000 },
	};
	/* Keys the loader must not pass: arrays, the scalar, unknown */
	static const u32 foreign[] = { 0x0b, 0x0c, 0x01, 0x02, 0x2a, 0x1234, 0x10b };

	for (i = 0; i < ARRAY_SIZE(wrong); i++) {
		unsigned int j;

		memcpy(params, sio_t6041_loader, sizeof(sio_t6041_loader));
		for (j = 0; j < n; j += 2)
			if (params[j] == wrong[i][0])
				params[j + 1] = wrong[i][1];
		KUNIT_EXPECT_EQ(test, sio_t6041_run(t, params, n), -EINVAL);
	}
	for (i = 0; i < ARRAY_SIZE(foreign); i++) {
		memcpy(params, sio_t6041_loader, sizeof(sio_t6041_loader));
		params[n] = foreign[i];
		params[n + 1] = 0x10000145;
		KUNIT_EXPECT_EQ(test, sio_t6041_run(t, params, n + 2), -EINVAL);
	}
	/* A duplicate, a missing required table, an odd count, nothing */
	memcpy(params, sio_t6041_loader, sizeof(sio_t6041_loader));
	params[n] = 0x1e;
	params[n + 1] = 0x10000118;
	KUNIT_EXPECT_EQ(test, sio_t6041_run(t, params, n + 2), -EINVAL);
	KUNIT_EXPECT_EQ(test, sio_t6041_run(t, params, n - 2), -EINVAL);
	KUNIT_EXPECT_EQ(test, sio_t6041_run(t, params, n - 1), -EINVAL);
	KUNIT_EXPECT_EQ(test, sio_t6041_run(t, params, 0), -EINVAL);
	/* Outside the mapped window: below it, and running past its end */
	params[1] = 0x10000100;
	KUNIT_EXPECT_EQ(test, sio_t6041_run(t, params, n), -EINVAL);
	params[1] = 0x10000143;	/* 0x30 bytes from the window's last page: fits */
	KUNIT_EXPECT_EQ(test, sio_t6041_run(t, params, n), 0);
	params[5] = 0x10000130;	/* the panic buffer would end past the window */
	KUNIT_EXPECT_EQ(test, sio_t6041_run(t, params, n), -EINVAL);
	KUNIT_EXPECT_EQ(test, t->count, 0U);
}

static const int sio_ack_errors[] = { -ETIME, -EIO };

static void sio_t6041_ack_failure_test(struct kunit *test)
{
	struct sio_t6041_test *t = sio_t6041_alloc(test);
	unsigned int fail, j;

	for (fail = 0; fail < ARRAY_SIZE(sio_t6041_expected); fail++) {
		t->fail_key = sio_t6041_expected[fail][0];
		for (j = 0; j < ARRAY_SIZE(sio_ack_errors); j++) {
			int ret;

			t->fail_errno = sio_ack_errors[j];
			ret = sio_t6041_run(t, sio_t6041_loader, ARRAY_SIZE(sio_t6041_loader));
			KUNIT_EXPECT_EQ(test, ret, sio_ack_errors[j]);
			/* Nothing follows a refused parameter, a table's size included. */
			KUNIT_EXPECT_EQ(test, t->count, fail + 1);
		}
	}
}

static void sio_t6041_arrays_test(struct kunit *test)
{
	struct sio_t6041_test *t = sio_t6041_alloc(test);
	static const u32 keys[] = { 1, 2, 0x0b, 0x0c };
	static const u32 values[] = { 0x10200000, 0xaaa, 0x10300000, 0x1cc0 };
	unsigned int i, j;

	KUNIT_EXPECT_EQ(test, sio_t6041_arrays.segments * sio_t6041_arrays.segment_size,
			0x7ff8U);
	KUNIT_EXPECT_EQ(test, sio_t6041_arrays.responses * sio_t6041_arrays.response_size,
			0x1cc00U);
	/* Every endpoint and tag has its response: index endpoint * 32 + tag - 1. */
	KUNIT_EXPECT_LT(test, (NCHANNELS_MAX - 1) * 32 + SIO_NTAGS - 2,
			(int)sio_t6041_arrays.responses);
	t->sio.arrays = &sio_t6041_arrays;
	t->sio.shmem_iova = 0x10200000000ULL;
	t->sio.responses_iova = 0x10300000000ULL;
	KUNIT_ASSERT_EQ(test, sio_send_v9_shmem(&t->sio, sio_t6041_set_param), 0);
	KUNIT_ASSERT_EQ(test, t->count, ARRAY_SIZE(keys));
	for (i = 0; i < t->count; i++) {
		KUNIT_EXPECT_EQ(test, t->keys[i], keys[i]);
		KUNIT_EXPECT_EQ(test, t->values[i], values[i]);
	}
	/* Each DMA array address and count needs its own acknowledgment. */
	for (i = 0; i < ARRAY_SIZE(keys); i++) {
		t->fail_key = keys[i];
		for (j = 0; j < ARRAY_SIZE(sio_ack_errors); j++) {
			t->count = 0;
			t->fail_errno = sio_ack_errors[j];
			KUNIT_EXPECT_EQ(test, sio_send_v9_shmem(&t->sio, sio_t6041_set_param),
					sio_ack_errors[j]);
			KUNIT_EXPECT_EQ(test, t->count, i + 1);
		}
	}
}

static void sio_t6041_config_test(struct kunit *test)
{
	struct sio_shmem_chan_config cfg = {
		.datashape = 2, .timeout = 0, .fifo = 0x800,
		.threshold = sio_hw_t6041.fifo_threshold, .limit = sio_hw_t6041.cfg_word4,
	};
	/* macOS 26.6 DisplayPort audio records */
	static const u32 t6041[] = { 2, 0, 0x800, 0x600, 0x800, 0 };
	static const u32 t8140[] = { 2, 0, 0x800, 0x800, 0x800, 0 };
	u32 words[8];

	memset(words, 0xa5, sizeof(words));
	sio_write_config(&sio_hw_t6041, words, &cfg);
	KUNIT_EXPECT_MEMEQ(test, words, t6041, sizeof(t6041));
	KUNIT_EXPECT_EQ(test, words[6], 0xa5a5a5a5U);

	memset(words, 0xa5, sizeof(words));
	cfg.threshold = sio_hw_t8140.fifo_threshold;
	cfg.limit = sio_hw_t8140.cfg_word4;
	sio_write_config(&sio_hw_t8140, words, &cfg);
	KUNIT_EXPECT_MEMEQ(test, words, t8140, sizeof(t8140));
	KUNIT_EXPECT_EQ(test, words[6], 0xa5a5a5a5U);
	cfg.threshold = sio_hw_t6041.fifo_threshold;
	cfg.limit = sio_hw_t6041.cfg_word4;

	/* The other layouts keep their five words and leave the sixth alone. */
	memset(words, 0xa5, sizeof(words));
	cfg.threshold = sio_hw_t6030.fifo_threshold;
	cfg.limit = sio_hw_t6030.cfg_word4;
	sio_write_config(&sio_hw_t6030, words, &cfg);
	KUNIT_EXPECT_EQ(test, words[3], 0x600U);
	KUNIT_EXPECT_EQ(test, words[4], 0x800U);
	KUNIT_EXPECT_EQ(test, words[5], 0xa5a5a5a5U);
}

static void sio_t6041_match_test(struct kunit *test)
{
	const struct of_device_id *id;

	for (id = sio_of_match; id->compatible[0]; id++)
		if (!strcmp(id->compatible, "apple,t6041-sio"))
			break;
	KUNIT_ASSERT_TRUE(test, id->compatible[0] != '\0');
	KUNIT_EXPECT_PTR_EQ(test, id->data, (const void *)&sio_hw_t6041);
	/* T8140 and T8142 take the T6041 tables, with T8140's channel record */
	for (id = sio_of_match; id->compatible[0]; id++)
		if (!strcmp(id->compatible, "apple,t8140-sio"))
			break;
	KUNIT_ASSERT_TRUE(test, id->compatible[0] != '\0');
	KUNIT_EXPECT_PTR_EQ(test, id->data, (const void *)&sio_hw_t8140);
	for (id = sio_of_match; id->compatible[0]; id++)
		if (!strcmp(id->compatible, "apple,t8142-sio"))
			break;
	KUNIT_ASSERT_TRUE(test, id->compatible[0] != '\0');
	KUNIT_EXPECT_PTR_EQ(test, id->data, (const void *)&sio_hw_t8140);
	for (id = sio_of_match; id->compatible[0]; id++)
		if (!strcmp(id->compatible, "apple,t8152-sio"))
			break;
	KUNIT_ASSERT_TRUE(test, id->compatible[0] != '\0');
	KUNIT_EXPECT_PTR_EQ(test, id->data, (const void *)&sio_hw_t8140);
	KUNIT_EXPECT_EQ(test, sio_hw_t8140.protocol, 10U);
	KUNIT_EXPECT_PTR_EQ(test, sio_hw_t8140.arrays, &sio_t6041_arrays);
	KUNIT_EXPECT_TRUE(test, sio_hw_t8140.check_boot_tables == sio_t6041_check_boot_tables);
	KUNIT_EXPECT_EQ(test, sio_hw_t6041.protocol, 10U);
	KUNIT_EXPECT_TRUE(test, sio_hw_t6041.stop_at_commit);
	KUNIT_EXPECT_TRUE(test, sio_hw_t6041.clear_period_desc);
	KUNIT_EXPECT_PTR_EQ(test, sio_hw_t6041.arrays, &sio_t6041_arrays);
	/* Protocol 10 alone is T6030's too, which keeps its own contract. */
	KUNIT_EXPECT_EQ(test, sio_hw_t6030.protocol, 0U);
	KUNIT_EXPECT_NULL(test, sio_hw_t6030.arrays);
	/* The one-segment descriptor overlay: handle slot * 4, IOVA at +72, length at +80 */
	KUNIT_EXPECT_EQ(test, 56 + offsetof(struct sio_coproc_desc, flag), 60U);
	KUNIT_EXPECT_EQ(test, 56 + offsetof(struct sio_coproc_desc, iova), 72U);
	KUNIT_EXPECT_EQ(test, 56 + offsetof(struct sio_coproc_desc, size), 80U);
	KUNIT_EXPECT_EQ(test, sizeof(struct sio_coproc_desc), 4U * SIO_T6041_SEGMENT_SIZE);
}

/* T6031 takes the T6041 contract: its loader passes the same six tables. */
static void sio_t6041_t6031_test(struct kunit *test)
{
	struct sio_t6041_test *t = sio_t6041_alloc(test);
	u32 params[ARRAY_SIZE(sio_t6041_loader)];
	unsigned int i, n = ARRAY_SIZE(sio_t6041_loader), rot;
	const struct of_device_id *id;

	for (id = sio_of_match; id->compatible[0]; id++)
		if (!strcmp(id->compatible, "apple,t6031-sio"))
			break;
	KUNIT_ASSERT_TRUE(test, id->compatible[0] != '\0');
	KUNIT_EXPECT_PTR_EQ(test, id->data, (const void *)&sio_hw_t6031);
	KUNIT_EXPECT_PTR_EQ(test, sio_hw_t6031.arrays, &sio_t6041_arrays);
	KUNIT_EXPECT_TRUE(test, sio_hw_t6031.check_boot_tables == sio_t6041_check_boot_tables);
	KUNIT_EXPECT_TRUE(test, sio_hw_t6031.send_dt_params == sio_t6041_send_dt_params);
	KUNIT_EXPECT_TRUE(test, sio_hw_t6031.stop_at_commit);
	KUNIT_EXPECT_TRUE(test, sio_hw_t6031.commit_no_cpu_down);
	KUNIT_EXPECT_TRUE(test, sio_hw_t6031.commit_early);
	/* A table mismatch leaves the SIO stopped rather than firmware-only. */
	KUNIT_EXPECT_FALSE(test, sio_hw_t6031.firmware_without_tables);

	/* Any loader order: the firmware's order, with 0x2a = 0 before the shims */
	for (rot = 0; rot < n; rot += 2) {
		for (i = 0; i < n; i++)
			params[i] = sio_t6041_loader[(i + rot) % n];
		KUNIT_ASSERT_EQ(test, sio_t6041_run(t, params, n), 0);
		KUNIT_ASSERT_EQ(test, t->count, ARRAY_SIZE(sio_t6041_expected));
		for (i = 0; i < t->count; i++) {
			KUNIT_EXPECT_EQ(test, t->keys[i], sio_t6041_expected[i][0]);
			KUNIT_EXPECT_EQ(test, t->values[i], sio_t6041_expected[i][1]);
		}
	}
}

#if IS_ENABLED(CONFIG_OF_OVERLAY) && IS_ENABLED(CONFIG_OF_EARLY_FLATTREE)
static void sio_t6031_revert(void *data)
{
	struct of_changeset *cs = data;

	of_changeset_revert(cs);
	of_changeset_destroy(cs);
}

static void sio_t6031_add_params(struct kunit *test, struct device_node *np, unsigned int first)
{
	struct of_changeset *cs;
	int ret;

	cs = kunit_kzalloc(test, sizeof(*cs), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, cs);
	of_changeset_init(cs);
	ret = of_changeset_add_prop_u32_array(cs, np, "apple,sio-firmware-params",
					      sio_t6041_loader + first,
					      ARRAY_SIZE(sio_t6041_loader) - first);
	KUNIT_ASSERT_EQ(test, ret, 0);
	ret = of_changeset_apply(cs);
	if (ret)
		of_changeset_destroy(cs);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, sio_t6031_revert, cs), 0);
}

static void sio_t6031_clear_node(void *data)
{
	/* Platform device release may be delayed past overlay removal. */
	platform_device_set_of_node(data, NULL);
}

KUNIT_DEFINE_ACTION_WRAPPER(sio_t6031_put_node, of_node_put, struct device_node *);

static void sio_t6031_manage_node(struct kunit *test, struct device_node *np)
{
	KUNIT_ASSERT_NOT_NULL(test, np);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, sio_t6031_put_node, np), 0);
}

static void sio_t6031_probe_test(struct kunit *test)
{
	static const struct {
		const char *name;
		unsigned int first;
		int result;
	} cases[] = {
		{ "sio-t6031-stage1", ARRAY_SIZE(sio_t6041_loader), -ENODEV },
		{ "sio-t6031-partial", 4, -ENODEV }, /* Missing tunables */
		{ "sio-t6031-sibling", 0, -ENODEV },
		{ "sio-t6031-short", 0, -ENODEV },
		{ "sio-t6031-complete", 0, -EINVAL },
	};
	struct device_node *root, *np;
	unsigned int i;

	KUNIT_ASSERT_EQ(test, of_overlay_apply_kunit(test, apple_sio_probe_test), 0);
	root = of_find_node_by_path("/sio-probe-test");
	sio_t6031_manage_node(test, root);

	/* Stage 2 leaves the node disabled on an append failure. */
	np = of_get_child_by_name(root, "sio-t6031-stage2");
	sio_t6031_manage_node(test, np);
	KUNIT_EXPECT_FALSE(test, of_device_is_available(np));

	for (i = 0; i < ARRAY_SIZE(cases); i++) {
		unsigned int first = cases[i].first;
		struct platform_device *pdev;
		u64 mask;

		np = of_get_available_child_by_name(root, cases[i].name);
		sio_t6031_manage_node(test, np);

		/* Stage 1 can publish the node with no parameters at all. */
		if (first < ARRAY_SIZE(sio_t6041_loader))
			sio_t6031_add_params(test, np, first);

		pdev = kunit_platform_device_alloc(test, cases[i].name, i);
		KUNIT_ASSERT_NOT_ERR_OR_NULL(test, pdev);
		KUNIT_ASSERT_EQ(test, dev_set_name(&pdev->dev, "%s", cases[i].name), 0);
		platform_device_set_of_node(pdev, np);
		KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, sio_t6031_clear_node, pdev),
				0);
		/* Only good tables reach DMA setup. No dma-channels stops probe there. */
		mask = pdev->dev.coherent_dma_mask;
		if (cases[i].result == -EINVAL)
			mask = DMA_BIT_MASK(42);
		KUNIT_EXPECT_EQ_MSG(test, sio_probe(pdev), cases[i].result, "%s", cases[i].name);
		KUNIT_EXPECT_EQ_MSG(test, pdev->dev.coherent_dma_mask, mask, "%s", cases[i].name);
	}
}
#endif

static struct kunit_case sio_t6041_test_cases[] = {
	KUNIT_CASE(sio_t6041_order_test),
	KUNIT_CASE(sio_t6041_optional_test),
	KUNIT_CASE(sio_t6041_reject_test),
	KUNIT_CASE(sio_t6041_ack_failure_test),
	KUNIT_CASE(sio_t6041_arrays_test),
	KUNIT_CASE(sio_t6041_config_test),
	KUNIT_CASE(sio_t6041_match_test),
	KUNIT_CASE(sio_t6041_t6031_test),
#if IS_ENABLED(CONFIG_OF_OVERLAY) && IS_ENABLED(CONFIG_OF_EARLY_FLATTREE)
	KUNIT_CASE(sio_t6031_probe_test),
#endif
	{}
};

static struct kunit_suite sio_t6041_test_suite = {
	.name = "apple-sio-t6041",
	.test_cases = sio_t6041_test_cases,
};

kunit_test_suite(sio_t6041_test_suite);
