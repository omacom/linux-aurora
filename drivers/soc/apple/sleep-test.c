// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Included by sleep.c: each matched SoC's data. A word a list names but the SoC's full list
 * lacks is skipped silently at the wake, and a duplicate splits its books.
 */
#include <kunit/test.h>

/* Qualified, commit-gated and explicitly unavailable inventory-only profiles. */
static const char *const apple_sleep_test_profiles[] = {
	"apple,t8140-sleep",
	"apple,t8132-sleep",
	"apple,t8142-sleep",
	"apple,t6040-sleep",
	"apple,t6050-sleep",
	"apple,t6050-j716c-sleep",
	"apple,t8103-sleep",
	"apple,t8112-sleep",
	"apple,t8122-sleep",
	"apple,t6030-sleep",
	"apple,t6020-sleep",
};

/*
 * Region-based profiles, and those whose operations drive every word themselves (T8103),
 * keep their words in their own tables, not in the shared lists checked here.
 */
static bool apple_sleep_test_own_tables(const struct apple_sleep_soc *soc)
{
	return soc->regions || !soc->ps_all.count;
}

static bool apple_sleep_test_has(const struct apple_sleep_words *all, u32 offset)
{
	return sleep_ps_find(all->offset, all->count, offset) >= 0;
}

static void apple_sleep_test_in(struct kunit *test, const char *compat, const char *list,
				const struct apple_sleep_words *all, u32 offset)
{
	KUNIT_EXPECT_TRUE_MSG(test, apple_sleep_test_has(all, offset),
			      "%s: %s word %#x isn't in its full list", compat, list, offset);
}

static void apple_sleep_test_list_in(struct kunit *test, const char *compat, const char *list,
				     const struct apple_sleep_words *all,
				     const struct apple_sleep_words *words)
{
	int i;

	for (i = 0; i < words->count; i++)
		apple_sleep_test_in(test, compat, list, all, words->offset[i]);
}

static void apple_sleep_test_full(struct kunit *test, const char *compat, const char *list,
				  const struct apple_sleep_words *all)
{
	int i;

	KUNIT_EXPECT_GT_MSG(test, all->count, 0, "%s: %s is empty", compat, list);
	for (i = 0; i < all->count; i++) {
		KUNIT_EXPECT_EQ_MSG(test, all->offset[i] % 4, 0, "%s: %s word %#x", compat, list,
				    all->offset[i]);
		KUNIT_EXPECT_EQ_MSG(test, sleep_ps_find(all->offset, all->count, all->offset[i]), i,
				    "%s: %s has %#x twice", compat, list, all->offset[i]);
	}
}

static void apple_sleep_test_known_profiles(struct kunit *test)
{
	const struct of_device_id *id;
	int n = 0;

	for (id = apple_sleep_of_match; id->compatible[0]; id++, n++) {
		KUNIT_EXPECT_NOT_NULL_MSG(test, id->data, "%s has no data", id->compatible);
		KUNIT_ASSERT_LT(test, n, ARRAY_SIZE(apple_sleep_test_profiles));
		KUNIT_EXPECT_STREQ(test, id->compatible, apple_sleep_test_profiles[n]);
		if (!strcmp(id->compatible, "apple,t8142-sleep") ||
		    !strcmp(id->compatible, "apple,t8122-sleep")) {
			const struct apple_sleep_soc *soc = id->data;

			KUNIT_ASSERT_NOT_NULL(test, soc);
			KUNIT_EXPECT_TRUE(test, soc->derived);
			/* T8142 has run full deep sleeps and wakes; T8122 has not yet. */
			KUNIT_EXPECT_EQ(test, (int)soc->untested,
					!strcmp(id->compatible, "apple,t8122-sleep"));
		} else if (!strcmp(id->compatible, "apple,t8112-sleep") ||
			   !strcmp(id->compatible, "apple,t6020-sleep")) {
			const struct apple_sleep_soc *soc = id->data;

			KUNIT_ASSERT_NOT_NULL(test, soc);
			KUNIT_EXPECT_TRUE(test, soc->untested);
		}
	}
	KUNIT_EXPECT_EQ(test, n, ARRAY_SIZE(apple_sleep_test_profiles));
}

static void apple_sleep_test_words(struct kunit *test)
{
	const struct of_device_id *id;

	for (id = apple_sleep_of_match; id->compatible[0]; id++) {
		const struct apple_sleep_soc *soc = id->data;
		const struct apple_sleep_domains *d = &soc->ps;
		const struct apple_sleep_words *all = &soc->ps_all, *aon = &soc->ps_aon_all;
		const char *c = id->compatible;
		u32 named[] = {
			d->disp[0][0], d->disp[0][1], d->disp[0][2], d->disp[1][0], d->disp[1][1],
			d->disp[1][2], d->sio_cpu, d->sep, d->usb_aon, d->usb_common, d->usb,
			d->ap_tmm, d->gpio, d->ans, d->apcie_gp, d->apcie_sys_gp, d->apcie_st,
			d->apcie_sys_st, d->apcie_phy_sw,
		};
		int i;

		if (apple_sleep_test_own_tables(soc))
			continue;
		apple_sleep_test_full(test, c, "ps_all", all);
		apple_sleep_test_full(test, c, "ps_aon_all", aon);
		/* 0: a word the SoC doesn't name (a second display, T8142's USB words). */
		for (i = 0; i < ARRAY_SIZE(named); i++)
			if (named[i])
				apple_sleep_test_in(test, c, "named", all, named[i]);
		/* A SoC with derived data only reads its debug switch, outside the lists. */
		if (!soc->derived)
			apple_sleep_test_in(test, c, "debug switch", aon, soc->ps_aon_debug_switch);
		apple_sleep_test_list_in(test, c, "ps_macos_on", all, &soc->ps_macos_on);
		apple_sleep_test_list_in(test, c, "ps_macos_off", all, &soc->ps_macos_off);
		apple_sleep_test_list_in(test, c, "ps_wake_order", all, &soc->ps_wake_order);
		apple_sleep_test_list_in(test, c, "ps_still_on", all, &soc->ps_still_on);
		apple_sleep_test_list_in(test, c, "ps_aon_macos_off", aon, &soc->ps_aon_macos_off);
		apple_sleep_test_list_in(test, c, "ps_aon_macos_no_auto", aon,
					 &soc->ps_aon_macos_no_auto);
		apple_sleep_test_list_in(test, c, "ps_aon_wake_order", aon,
					 &soc->ps_aon_wake_order);
		apple_sleep_test_list_in(test, c, "s2idle_ps_off", all,
					 &soc->s2idle_ps_off);
		apple_sleep_test_list_in(test, c, "s2idle_ps_extra", all,
					 &soc->s2idle_ps_extra);
		apple_sleep_test_list_in(test, c, "s2idle_aon_off", aon,
					 &soc->s2idle_aon_off);
		apple_sleep_test_list_in(test, c, "s2idle_aon_auto", aon,
					 &soc->s2idle_aon_auto);
		for (i = 0; i < soc->nstray; i++)
			apple_sleep_test_in(test, c, soc->stray[i].name, all, soc->stray[i].offset);
		for (i = 0; i < soc->ngate_off; i++)
			apple_sleep_test_in(test, c, soc->gate_off[i].name, all,
					    soc->gate_off[i].offset);
		for (i = 0; i < soc->ngate_coprocs; i++) {
			KUNIT_EXPECT_TRUE(test, soc->gate_coprocs[i].path[0] == '/');
			if (soc->gate_coprocs[i].ps)
				apple_sleep_test_in(test, c, soc->gate_coprocs[i].path, all,
						    soc->gate_coprocs[i].ps);
		}
	}
}

/* Every matched SoC brings its own operations for each SoC-specific step. */
static void apple_sleep_test_ops(struct kunit *test)
{
	const struct of_device_id *id;

	for (id = apple_sleep_of_match; id->compatible[0]; id++) {
		const struct apple_sleep_soc *soc = id->data;
		const struct apple_sleep_ops *ops = soc->ops;

		if (soc->unavailable_reason) {
			KUNIT_EXPECT_EQ(test, apple_sleep_profile_validate(soc), -EOPNOTSUPP);
			continue;
		}
		KUNIT_EXPECT_EQ(test, apple_sleep_profile_validate(soc), 0);
		KUNIT_ASSERT_NOT_NULL_MSG(test, ops, "%s has no operations", id->compatible);
		KUNIT_EXPECT_NOT_NULL(test, ops->deep_wfi_arm);
		/* Its own irreversible steps and preparation, or the shared ones around these two */
		if (ops->commit_regs) {
			KUNIT_EXPECT_NOT_NULL(test, ops->prepare_regs);
			KUNIT_EXPECT_NOT_NULL(test, ops->undo_regs);
			KUNIT_EXPECT_NOT_NULL(test, ops->display_off);
		} else {
			KUNIT_EXPECT_NOT_NULL(test, ops->lower_io);
			KUNIT_EXPECT_NOT_NULL(test, ops->last_mile);
		}
		KUNIT_EXPECT_NOT_NULL(test, ops->resume);
		KUNIT_EXPECT_NOT_NULL(test, ops->wake);
		KUNIT_EXPECT_NOT_NULL(test, ops->aic_mask_all);
		KUNIT_EXPECT_NOT_NULL(test, ops->aic_ack);
		KUNIT_EXPECT_NOT_NULL(test, ops->aic_restore);
	}
}

/* The books keep one bit for each stray word and one gate for each coprocessor. */
static void apple_sleep_test_books(struct kunit *test)
{
	const struct of_device_id *id;

	for (id = apple_sleep_of_match; id->compatible[0]; id++) {
		const struct apple_sleep_soc *soc = id->data;

		KUNIT_EXPECT_LE(test, soc->nstray, BITS_PER_LONG);
		KUNIT_EXPECT_LE(test, soc->ngate_coprocs,
				ARRAY_SIZE(((struct apple_sleep *)0)->gate));
	}
}

static void apple_sleep_test_wake_names(struct kunit *test)
{
	const struct of_device_id *id;

	for (id = apple_sleep_of_match; id->compatible[0]; id++) {
		const struct apple_sleep_soc *soc = id->data;
		int i, j;

		/* A profile without a "wake" block (T6040 arms its own) has no last word */
		if (soc->regions || !soc->wake_words)
			continue;
		KUNIT_EXPECT_NE(test, soc->wake_last_word, 0);
		for (i = 0; i < soc->nwake_names; i++) {
			u32 n = soc->wake_names[i].id;

			KUNIT_EXPECT_LT_MSG(test, n, soc->wake_words * 32, "%s",
					    soc->wake_names[i].name);
			if (n / 32 == soc->wake_words - 1)
				KUNIT_EXPECT_TRUE_MSG(test, soc->wake_last_word & BIT(n % 32), "%s",
						      soc->wake_names[i].name);
			for (j = 0; j < i; j++)
				KUNIT_EXPECT_NE(test, soc->wake_names[j].id, n);
		}
	}
}

/* The SoC's counts fit the driver's arrays, and each list is set. */
static void apple_sleep_test_layout(struct kunit *test)
{
	const struct of_device_id *id;

	for (id = apple_sleep_of_match; id->compatible[0]; id++) {
		const struct apple_sleep_soc *soc = id->data;

		/* Its memory controller and NI words are its operations' own, too. */
		if (apple_sleep_test_own_tables(soc))
			continue;
		KUNIT_EXPECT_GE(test, soc->ncluster_cpu, 1);
		KUNIT_EXPECT_LE(test, soc->ncluster_cpu, SLEEP_CPU_CLUSTERS_MAX);
		KUNIT_EXPECT_GT(test, soc->cpu_start_stride, 0);
		KUNIT_EXPECT_LE(test, soc->nclk_mux_parked, SLEEP_CLK_MUX_MAX);
		KUNIT_EXPECT_LE(test, soc->ncllt, SLEEP_CLLT_MAX);
		/* T6030 steps its memory controller via DT sequences rather than the shared MCC list. */
		if (soc->ops != &t6030_sleep_ops)
			KUNIT_EXPECT_GE(test, soc->nmcc, 1);
		KUNIT_EXPECT_LE(test, soc->nmcc, MCC_CHANNELS);
		KUNIT_EXPECT_LE(test, soc->namcc, SLEEP_AMCC_MAX);
		/* Each SoC NI table is mapped 0x80 bytes long (the T8142 sleep node). */
		KUNIT_EXPECT_LE(test, soc->nsocni, SLEEP_SOCNI_MAX);
		KUNIT_EXPECT_EQ(test, !!soc->socni_words, !!soc->nsocni);
		for (int j = 0; j < soc->nsocni; j++)
			KUNIT_EXPECT_LE(test, soc->socni_words[j] * 4, 0x80);
		KUNIT_EXPECT_GE(test, soc->wake_words, 1);
		KUNIT_EXPECT_LE(test, soc->wake_words, WAKE_WORDS);
		KUNIT_EXPECT_GE(test, soc->wake_status, soc->wake_mask + soc->wake_words * 4);
		KUNIT_EXPECT_LT(test, soc->pmu_usid, 16);
		/* PS write-disable words: in "ps" (0x18000 on T8142), aligned, one bit each */
		KUNIT_EXPECT_LE(test, soc->nps_wr_dis, SLEEP_PS_WR_DIS_MAX);
		for (int i = 0; i < soc->nps_wr_dis; i++) {
			KUNIT_EXPECT_EQ(test, soc->ps_wr_dis[i].offset % 4, 0);
			KUNIT_EXPECT_LT(test, soc->ps_wr_dis[i].offset, 0x18000);
			KUNIT_EXPECT_LT(test, soc->ps_wr_dis[i].bit, 32);
		}
	}
}

static void apple_sleep_test_t6050(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, t6050_sleep_plan_complex_request(0xf, NULL), -EINVAL);
	KUNIT_EXPECT_NOT_NULL(test, t6050_sleep_soc.ops->commit_regs);
	KUNIT_EXPECT_NOT_NULL(test, t6050_sleep_soc.ops->display_off);
	KUNIT_EXPECT_EQ(test, sleep_region_validate(t6050_sleep_soc.regions), 0);
	KUNIT_EXPECT_EQ(test, t6050_sleep_soc.cpu_cluster_affinity, 1U);
	KUNIT_EXPECT_EQ(test, t6050_sleep_soc.cpu_start_stride, 6U);
}

/* The Max extends, rather than replaces or reorders, the common inventory. */
static void apple_sleep_test_j716c_inventory(struct kunit *test)
{
	const struct apple_sleep_words *common = &t6050_region_profile.power;
	const struct apple_sleep_words *max = &t6050_j716c_region_profile.power;
	unsigned int i, group, lane;
	static const u32 amcc_base[] = { 0x418, 0x498, 0x518, 0x598 };

	KUNIT_ASSERT_EQ(test, sleep_region_validate(&t6050_j716c_region_profile), 0);
	KUNIT_ASSERT_EQ(test, max->count, common->count + 22);
	for (i = 0; i < common->count; i++)
		KUNIT_EXPECT_EQ(test, max->offset[i], common->offset[i]);
	for (group = 0; group < ARRAY_SIZE(amcc_base); group++)
		for (lane = 0; lane < 4; lane++) {
			u32 word = SLEEP_REGION_WORD(T6050_PS_MEDIA, amcc_base[group] + 8 * lane);

			KUNIT_EXPECT_TRUE(test, apple_sleep_test_has(max, word));
			KUNIT_EXPECT_FALSE(test, apple_sleep_test_has(common, word));
		}
	KUNIT_EXPECT_TRUE(test, apple_sleep_test_has(max,
			  SLEEP_REGION_WORD(T6050_PS_MEDIA, 0x1f0)));
	KUNIT_EXPECT_FALSE(test, apple_sleep_test_has(common,
			   SLEEP_REGION_WORD(T6050_PS_MEDIA, 0x1f0)));
	for (i = 0; i < 5; i++) {
		u32 word = SLEEP_REGION_WORD(T6050_PS_MEDIA, 0x8028 + 8 * i);

		KUNIT_EXPECT_TRUE(test, apple_sleep_test_has(max, word));
		KUNIT_EXPECT_FALSE(test, apple_sleep_test_has(common, word));
	}
}

/* An inventory must never authorize unqualified hardware entry callbacks. */
static void apple_sleep_test_unavailable(struct kunit *test)
{
	struct apple_sleep_soc incomplete = t6050_j716c_sleep_soc;

	incomplete.unavailable_reason = "not qualified";
	KUNIT_EXPECT_EQ(test, apple_sleep_profile_validate(&incomplete), -EOPNOTSUPP);
	/* Deleting the explanation alone still cannot enable a profile without operations. */
	incomplete.unavailable_reason = NULL;
	incomplete.ops = NULL;
	KUNIT_EXPECT_EQ(test, apple_sleep_profile_validate(&incomplete), -EINVAL);
}

/* The J716c runs the J714s's steps: only its map, inventory, board and PMP differ. */
static void apple_sleep_test_j716c_full(struct kunit *test)
{
	const struct apple_sleep_soc *max = &t6050_j716c_sleep_soc, *pro = &t6050_sleep_soc;
	struct apple_sleep_ops ops = *max->ops;
	struct apple_sleep *state = kunit_kzalloc(test, sizeof(*state), GFP_KERNEL);
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, state);
	KUNIT_EXPECT_EQ(test, apple_sleep_profile_validate(max), 0);
	KUNIT_EXPECT_PTR_EQ(test, max->unavailable_reason, NULL);
	KUNIT_EXPECT_STREQ(test, max->machine, "apple,j716c");
	KUNIT_EXPECT_PTR_EQ(test, max->regions, &t6050_j716c_region_profile);
	KUNIT_EXPECT_EQ(test, sleep_region_validate(max->regions), 0);
	KUNIT_EXPECT_EQ(test, max->regions->ntables, pro->regions->ntables);
	for (i = 0; i < max->regions->ntables; i++)
		KUNIT_EXPECT_MEMEQ(test, &max->regions->table[i], &pro->regions->table[i],
				   sizeof(pro->regions->table[i]));
	KUNIT_EXPECT_TRUE(test, max->pmp_unstarted);
	KUNIT_EXPECT_TRUE(test, max->ops->map_regs == t6050_j716c_sleep_map);
	ops.map_regs = pro->ops->map_regs;
	KUNIT_EXPECT_MEMEQ(test, &ops, pro->ops, sizeof(ops));
	KUNIT_EXPECT_PTR_EQ(test, max->smc_policy, pro->smc_policy);
	KUNIT_EXPECT_PTR_EQ(test, max->gate_coprocs, pro->gate_coprocs);
	KUNIT_EXPECT_EQ(test, max->ngate_coprocs, pro->ngate_coprocs);
	KUNIT_EXPECT_PTR_EQ(test, max->gate_off, pro->gate_off);
	KUNIT_EXPECT_EQ(test, max->ngate_off, pro->ngate_off);
	KUNIT_EXPECT_EQ(test, max->strict_gate_inventory, pro->strict_gate_inventory);
	KUNIT_EXPECT_EQ(test, max->early_context, pro->early_context);
	KUNIT_EXPECT_EQ(test, max->own_wake, pro->own_wake);
	KUNIT_EXPECT_EQ(test, max->spmi_notify_sleep, pro->spmi_notify_sleep);
	KUNIT_EXPECT_EQ(test, max->boot_mpidr, pro->boot_mpidr);
	KUNIT_EXPECT_EQ(test, max->cpu_count, pro->cpu_count);
	KUNIT_EXPECT_EQ(test, max->cpu_cluster_affinity, pro->cpu_cluster_affinity);
	KUNIT_EXPECT_EQ(test, max->cpu_clusters, pro->cpu_clusters);
	KUNIT_EXPECT_EQ(test, max->cpu_cores_per_cluster, pro->cpu_cores_per_cluster);
	KUNIT_EXPECT_EQ(test, max->cpu_start_stride, pro->cpu_start_stride);
	KUNIT_EXPECT_PTR_EQ(test, max->cpu_valid, pro->cpu_valid);
	KUNIT_EXPECT_EQ(test, max->ndisp, pro->ndisp);
	KUNIT_EXPECT_MEMEQ(test, &max->ps, &pro->ps, sizeof(max->ps));
	/* Every word the J714s's steps name by index is the J716c's too, at the same index. */
	for (i = 0; i < pro->regions->power.count; i++)
		KUNIT_EXPECT_EQ(test, max->regions->power.offset[i], pro->regions->power.offset[i]);
	state->soc = max;
	KUNIT_EXPECT_TRUE(test, apple_sleep_t6050_full(state));
	state->soc = pro;
	KUNIT_EXPECT_TRUE(test, apple_sleep_t6050_full(state));
}

/* The J714s's profile is as it was: its own map, its inventory, a PMP that runs. */
static void apple_sleep_test_j714s_unchanged(struct kunit *test)
{
	const struct apple_sleep_soc *pro = &t6050_sleep_soc;

	KUNIT_EXPECT_PTR_EQ(test, pro->unavailable_reason, NULL);
	KUNIT_EXPECT_STREQ(test, pro->machine, "apple,j714s");
	KUNIT_EXPECT_PTR_EQ(test, pro->ops, &t6050_sleep_ops);
	KUNIT_EXPECT_TRUE(test, pro->ops->map_regs == t6050_sleep_map_regs);
	KUNIT_EXPECT_PTR_EQ(test, pro->regions, &t6050_region_profile);
	KUNIT_EXPECT_PTR_EQ(test, pro->regions->power.offset, &t6050_ps_all[0]);
	KUNIT_EXPECT_EQ(test, pro->regions->power.count, ARRAY_SIZE(t6050_ps_all));
	KUNIT_EXPECT_FALSE(test, pro->pmp_unstarted);
	KUNIT_EXPECT_EQ(test, apple_sleep_profile_validate(pro), 0);
}

static void apple_sleep_test_region_rejects_bad_inventory(struct kunit *test)
{
	struct apple_sleep_region_profile p = t6050_j716c_region_profile;
	u32 words[] = { SLEEP_REGION_WORD(T6050_PS_MEDIA, 0x418),
			SLEEP_REGION_WORD(T6050_PS_MEDIA, 0x418) };

	p.power = (struct apple_sleep_words)SLEEP_WORDS(words);
	KUNIT_EXPECT_EQ(test, sleep_region_validate(&p), -EINVAL);
	words[1] = SLEEP_REGION_WORD(T6050_PS_MEDIA, 0xc000);
	KUNIT_EXPECT_EQ(test, sleep_region_validate(&p), -EINVAL);
	words[1] = SLEEP_REGION_WORD(T6050_CLK, 0x418);
	KUNIT_EXPECT_EQ(test, sleep_region_validate(&p), -EINVAL);
}

struct apple_sleep_test_wdt_saved {
	struct device *dev;
	void (*restore)(void *data);
	void *data;
	bool owned;
};

struct apple_sleep_test_wdt_ctx {
	u32 *wdt_regs;
	int calls;
	u32 ctl_at_restore;
	bool owned_at_restore;
};

struct apple_sleep_test_wdt_state {
	struct device dev1;
	struct device dev2;
	u32 fake_wdt[16];
	struct apple_sleep_test_wdt_saved saved;
};

static void apple_sleep_test_wdt_restore_global(void *data)
{
	struct apple_sleep_test_wdt_saved *saved = data;
	unsigned long flags;

	spin_lock_irqsave(&apple_sleep_wdt_lock, flags);
	apple_sleep_wdt_dev = saved->dev;
	apple_sleep_wdt_restore = saved->restore;
	apple_sleep_wdt_data = saved->data;
	apple_sleep_wd2_owned = saved->owned;
	spin_unlock_irqrestore(&apple_sleep_wdt_lock, flags);
}

static void apple_sleep_test_wdt_restore_cb(void *data)
{
	struct apple_sleep_test_wdt_ctx *ctx = data;

	ctx->calls++;
	ctx->ctl_at_restore = ctx->wdt_regs[WDT_WD2_CTL / 4];
	ctx->owned_at_restore = apple_sleep_wd2_owned;
}

static void apple_sleep_test_wdt_handoff(struct kunit *test)
{
	struct resource t6050_sleep_wdt = DEFINE_RES_MEM(0x28836c000ULL, 0x4000);
	struct resource t6050_dev_wdt = DEFINE_RES_MEM(0x28836c000ULL, 0x4000);
	struct resource t8142_sleep_wdt = DEFINE_RES_MEM(0x23d2b0000ULL, 0x30);
	struct resource t8142_dev_wdt = DEFINE_RES_MEM(0x23d2b0000ULL, 0x4000);
	struct resource die1_wdt = DEFINE_RES_MEM(0x228836c000ULL, 0x4000);
	struct apple_sleep_test_wdt_state *st;
	struct apple_sleep_test_wdt_ctx ctx;
	unsigned long flags;

	st = kunit_kzalloc(test, sizeof(*st), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, st);

	/* Isolate global handoff state so a probed apple_wdt on J714S/J716C is untouched. */
	spin_lock_irqsave(&apple_sleep_wdt_lock, flags);
	st->saved.dev = apple_sleep_wdt_dev;
	st->saved.restore = apple_sleep_wdt_restore;
	st->saved.data = apple_sleep_wdt_data;
	st->saved.owned = apple_sleep_wd2_owned;
	apple_sleep_wdt_dev = NULL;
	apple_sleep_wdt_restore = NULL;
	apple_sleep_wdt_data = NULL;
	apple_sleep_wd2_owned = false;
	spin_unlock_irqrestore(&apple_sleep_wdt_lock, flags);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, apple_sleep_test_wdt_restore_global,
						  &st->saved), 0);

	ctx = (struct apple_sleep_test_wdt_ctx){ .wdt_regs = st->fake_wdt };

	/* Block matching compares resource start across differing map sizes. */
	KUNIT_EXPECT_TRUE(test, apple_sleep_wdt_same_block(&t6050_sleep_wdt, &t6050_dev_wdt));
	KUNIT_EXPECT_TRUE(test, apple_sleep_wdt_same_block(&t8142_sleep_wdt, &t8142_dev_wdt));
	KUNIT_EXPECT_FALSE(test, apple_sleep_wdt_same_block(&t6050_sleep_wdt, &die1_wdt));
	KUNIT_EXPECT_FALSE(test, apple_sleep_wdt_same_block(NULL, &t6050_dev_wdt));
	KUNIT_EXPECT_FALSE(test, apple_sleep_wdt_same_block(&t6050_sleep_wdt, NULL));

	/* Invalid arguments and unmatched watchdogs. */
	KUNIT_EXPECT_EQ(test, apple_sleep_wdt_register_matched(NULL, true,
							       apple_sleep_test_wdt_restore_cb,
							       &ctx), -EINVAL);
	KUNIT_EXPECT_EQ(test, apple_sleep_wdt_register_matched(&st->dev1, true, NULL, &ctx),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, apple_sleep_wdt_register_matched(&st->dev2, false,
							       apple_sleep_test_wdt_restore_cb,
							       &ctx), 0);
	KUNIT_EXPECT_FALSE(test, apple_sleep_wdt_active(&st->dev2));

	/* Matching watchdog claims the single slot; a second claiming it gets -EBUSY. */
	KUNIT_EXPECT_EQ(test, apple_sleep_wdt_register_matched(&st->dev1, true,
							       apple_sleep_test_wdt_restore_cb,
							       &ctx), 0);
	KUNIT_EXPECT_EQ(test, apple_sleep_wdt_register_matched(&st->dev2, true,
							       apple_sleep_test_wdt_restore_cb,
							       &ctx), -EBUSY);
	KUNIT_EXPECT_EQ(test, apple_sleep_wdt_register_matched(&st->dev2, false,
							       apple_sleep_test_wdt_restore_cb,
							       &ctx), 0);
	KUNIT_EXPECT_FALSE(test, apple_sleep_wdt_active(&st->dev1));

	/* Ownership applies only to the registered watchdog; .end orders CTL=0, restore, clear. */
	spin_lock_irqsave(&apple_sleep_wdt_lock, flags);
	apple_sleep_wd2_owned = true;
	spin_unlock_irqrestore(&apple_sleep_wdt_lock, flags);
	KUNIT_EXPECT_TRUE(test, apple_sleep_wdt_active(&st->dev1));
	KUNIT_EXPECT_FALSE(test, apple_sleep_wdt_active(&st->dev2));

	st->fake_wdt[WDT_WD2_CTL / 4] = 1;
	apple_sleep_wdt_end((void __iomem __force *)st->fake_wdt);
	KUNIT_EXPECT_EQ(test, ctx.calls, 1);
	KUNIT_EXPECT_EQ(test, ctx.ctl_at_restore, 0u);
	KUNIT_EXPECT_TRUE(test, ctx.owned_at_restore);
	KUNIT_EXPECT_FALSE(test, apple_sleep_wdt_active(&st->dev1));

	/* Unregistering a non-holder leaves the slot intact; unregistering the holder frees it. */
	apple_sleep_wdt_unregister(&st->dev2);
	KUNIT_EXPECT_EQ(test, apple_sleep_wdt_register_matched(&st->dev2, true,
							       apple_sleep_test_wdt_restore_cb,
							       &ctx), -EBUSY);
	apple_sleep_wdt_unregister(&st->dev1);
	KUNIT_EXPECT_EQ(test, apple_sleep_wdt_register_matched(&st->dev2, true,
							       apple_sleep_test_wdt_restore_cb,
							       &ctx), 0);
	apple_sleep_wdt_unregister(&st->dev2);
}

static bool apple_sleep_test_spmi_wake_armed(struct device *dev, unsigned int hwirq)
{
	const unsigned long *armed = dev_get_drvdata(dev);

	return test_bit(hwirq, armed);
}

static void apple_sleep_test_t6050_spmi_ack(struct kunit *test)
{
	DECLARE_BITMAP(armed, 32 * T6050_SPMI_SRC_WORDS) = {};
	struct device bus = { .driver_data = armed };
	u32 first = BIT(2) | BIT(11) | BIT(15);
	u32 later = BIT(4) | BIT(31);

	set_bit(2, armed);
	set_bit(15, armed);
	set_bit(127, armed);
	KUNIT_EXPECT_EQ(test, t6050_spmi_ack_mask(first, 0, &bus,
						apple_sleep_test_spmi_wake_armed), (u32)BIT(11));
	KUNIT_EXPECT_EQ(test, t6050_spmi_ack_mask(later, 3, &bus,
						apple_sleep_test_spmi_wake_armed), (u32)BIT(4));
	KUNIT_EXPECT_EQ(test, t6050_spmi_ack_mask(later, 2, &bus,
						apple_sleep_test_spmi_wake_armed), later);
	KUNIT_EXPECT_EQ(test, t6050_spmi_ack_mask(first, 0, NULL,
						apple_sleep_test_spmi_wake_armed), first);
	bitmap_zero(armed, 32 * T6050_SPMI_SRC_WORDS);
	KUNIT_EXPECT_EQ(test, t6050_spmi_ack_mask(first, 0, &bus,
						apple_sleep_test_spmi_wake_armed), first);
}

struct apple_sleep_test_apcie_child {
	int devfn;
	int slot;
};

static void apple_sleep_test_apcie_children(struct kunit *test, struct apple_sleep *s,
					    const struct apple_sleep_test_apcie_child *c,
					    unsigned int n)
{
	static u32 fake_port[APCIE_SLEEP_PORTS_MAX], fake_phy[APCIE_SLEEP_PORTS_MAX];
	unsigned int i;
	int slot;

	/* What apple_sleep_map_apcie() does per available child, with the blocks mapped. */
	for (i = 0; i < n; i++) {
		slot = apple_sleep_apcie_slot(s, c[i].devfn);
		KUNIT_EXPECT_EQ_MSG(test, slot, c[i].slot, "child %u (devfn %d)", i, c[i].devfn);
		if (slot >= 0)
			apple_sleep_apcie_add_port(s, slot,
					(void __iomem __force *)&fake_port[s->napcie_ports],
					(void __iomem __force *)&fake_phy[s->napcie_ports], true);
	}
}

/*
 * Ports are keyed by the PCI slot, decoded as the PERST# lookup decodes it: two functions
 * of one slot are one port, mapped and stopped once, and a second function never takes
 * another port's entry.
 */
static void apple_sleep_test_apcie_slots(struct kunit *test)
{
	/* Radio in slot 0 with two functions, Ethernet in slot 2 (J773g-like). */
	static const struct apple_sleep_test_apcie_child two_fn[] = {
		{ PCI_DEVFN(0, 0), 0 },
		{ PCI_DEVFN(0, 1), -EEXIST },
		{ PCI_DEVFN(2, 0), 2 },
	};
	/* Extra functions come before the fourth port: the array still holds all four. */
	static const struct apple_sleep_test_apcie_child full[] = {
		{ PCI_DEVFN(0, 0), 0 },
		{ PCI_DEVFN(0, 1), -EEXIST },
		{ PCI_DEVFN(2, 0), 2 },
		{ PCI_DEVFN(2, 3), -EEXIST },
		{ -EINVAL, -EINVAL },
		{ PCI_DEVFN(1, 0), 1 },
		{ PCI_DEVFN(0, 2), -EEXIST },
		{ PCI_DEVFN(3, 0), 3 },
		{ PCI_DEVFN(3, 1), -EEXIST },
		{ PCI_DEVFN(4, 0), -ENOSPC },
	};
	static const int full_order[] = { 0, 2, 1, 3 };
	struct apple_sleep *s;
	unsigned int i;

	s = kunit_kzalloc(test, sizeof(*s), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, s);
	apple_sleep_test_apcie_children(test, s, two_fn, ARRAY_SIZE(two_fn));
	KUNIT_ASSERT_EQ(test, s->napcie_ports, 2u);
	KUNIT_EXPECT_EQ(test, s->apcie_ports[0].idx, 0);
	KUNIT_EXPECT_EQ(test, s->apcie_ports[1].idx, 2);
	KUNIT_EXPECT_PTR_NE(test, s->apcie_ports[0].port, s->apcie_ports[1].port);
	/* PERST# from the slot 2 node lands on that port only. */
	apple_sleep_set_apcie_perst(s, PCI_SLOT(PCI_DEVFN(2, 0)), 17, true);
	KUNIT_EXPECT_EQ(test, s->apcie_ports[0].perst, -1);
	KUNIT_EXPECT_EQ(test, s->apcie_ports[1].perst, 17);
	KUNIT_EXPECT_TRUE(test, s->apcie_ports[1].perst_low);

	s = kunit_kzalloc(test, sizeof(*s), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, s);
	apple_sleep_test_apcie_children(test, s, full, ARRAY_SIZE(full));
	KUNIT_ASSERT_EQ(test, s->napcie_ports, (unsigned int)APCIE_SLEEP_PORTS_MAX);
	for (i = 0; i < ARRAY_SIZE(full_order); i++) {
		KUNIT_EXPECT_EQ(test, s->apcie_ports[i].idx, full_order[i]);
		KUNIT_EXPECT_TRUE(test, s->apcie_ports[i].enabled);
	}
}

static void apple_sleep_test_t6040_wdt_span(struct kunit *test)
{
	struct resource full = DEFINE_RES_MEM(T6040_WDT_PA, 0x4000);
	struct resource exact = DEFINE_RES_MEM(T6040_WDT_PA, T6040_WDT_SIZE);
	struct resource short_wd2 = DEFINE_RES_MEM(T6040_WDT_PA, WDT_WD2_CTL);
	struct resource wd0_only = DEFINE_RES_MEM(T6040_WDT_PA, 0x10);
	struct resource elsewhere = DEFINE_RES_MEM(0x23d2b0000ULL, 0x4000);

	KUNIT_EXPECT_EQ(test, T6040_WDT_SIZE, (size_t)0x30);
	KUNIT_EXPECT_TRUE(test, t6040_wdt_resource_ok(&full));
	KUNIT_EXPECT_TRUE(test, t6040_wdt_resource_ok(&exact));
	/* At the right address but short of WD2_CTL: rejected. */
	KUNIT_EXPECT_FALSE(test, t6040_wdt_resource_ok(&short_wd2));
	KUNIT_EXPECT_FALSE(test, t6040_wdt_resource_ok(&wd0_only));
	KUNIT_EXPECT_FALSE(test, t6040_wdt_resource_ok(&elsewhere));
}

struct apple_sleep_test_slp_ddr_saved {
	bool usb;
	unsigned int coproc;
	bool coproc_en;
	void __iomem *word;
	bool crashed;
	bool deep_once;
};

struct apple_sleep_test_slp_ddr_state {
	u32 fake_wake;
	struct apple_sleep_soc soc;
	struct apple_sleep sleep;
	struct apple_sleep_test_slp_ddr_saved saved;
};

static void apple_sleep_test_slp_ddr_restore(void *data)
{
	struct apple_sleep_test_slp_ddr_saved *saved = data;

	guard(spinlock_irqsave)(&sleep_slp_ddr_lock);
	sleep_slp_ddr_usb = saved->usb;
	sleep_slp_ddr_coproc = saved->coproc;
	sleep_slp_ddr_coproc_en = saved->coproc_en;
	sleep_slp_ddr_word = saved->word;
	sleep_slp_ddr_crashed = saved->crashed;
	sleep_slp_ddr_deep_once = saved->deep_once;
}

static void apple_sleep_test_slp_ddr_voters(struct kunit *test)
{
	struct apple_sleep_test_slp_ddr_state *st;

	st = kunit_kzalloc(test, sizeof(*st), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, st);

	scoped_guard(spinlock_irqsave, &sleep_slp_ddr_lock) {
		st->saved.usb = sleep_slp_ddr_usb;
		st->saved.coproc = sleep_slp_ddr_coproc;
		st->saved.coproc_en = sleep_slp_ddr_coproc_en;
		st->saved.word = sleep_slp_ddr_word;
		st->saved.crashed = sleep_slp_ddr_crashed;
		st->saved.deep_once = sleep_slp_ddr_deep_once;
		sleep_slp_ddr_usb = false;
		sleep_slp_ddr_coproc = 0;
		sleep_slp_ddr_coproc_en = false;
		sleep_slp_ddr_word = NULL;
		sleep_slp_ddr_crashed = false;
		sleep_slp_ddr_deep_once = false;
	}
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, apple_sleep_test_slp_ddr_restore,
						  &st->saved), 0);

	st->fake_wake = 0xdead0000U;
	st->sleep.soc = &st->soc;
	st->sleep.wake = (void __iomem __force *)&st->fake_wake;

	/* A coprocessor vote taken before sleep probes stays deferred until bind. */
	apple_sleep_coproc_slp_ddr(true);
	KUNIT_EXPECT_EQ(test, st->fake_wake, 0xdead0000U);

	/* A SoC without coproc_slp_ddr ignores coprocessor votes (USB still works). */
	st->soc.coproc_slp_ddr = false;
	sleep_slp_ddr_bind(&st->sleep);
	KUNIT_EXPECT_EQ(test, st->fake_wake, 0xdead0000U);

	apple_sleep_usb_slp_ddr(true);
	KUNIT_EXPECT_EQ(test, st->fake_wake, 0xdead0000U | WAKE_SLP_DDR_USB);
	apple_sleep_usb_slp_ddr(false);
	KUNIT_EXPECT_EQ(test, st->fake_wake, 0xdead0000U);

	/* A SoC with coproc_slp_ddr applies the deferred vote and preserves other bits. */
	st->soc.coproc_slp_ddr = true;
	sleep_slp_ddr_bind(&st->sleep);
	KUNIT_EXPECT_EQ(test, st->fake_wake, 0xdead0000U | WAKE_SLP_DDR_USB);

	/* Coprocessor votes are refcounted and guard against underflow. */
	apple_sleep_coproc_slp_ddr(true);
	apple_sleep_coproc_slp_ddr(false);
	KUNIT_EXPECT_EQ(test, st->fake_wake, 0xdead0000U | WAKE_SLP_DDR_USB);
	apple_sleep_coproc_slp_ddr(false);
	KUNIT_EXPECT_EQ(test, st->fake_wake, 0xdead0000U);
	apple_sleep_coproc_slp_ddr(false);
	apple_sleep_coproc_slp_ddr(true);
	KUNIT_EXPECT_EQ(test, st->fake_wake, 0xdead0000U | WAKE_SLP_DDR_USB);

	/* deep_once overrides active votes for one sleep and restores on clear. */
	sleep_slp_ddr_set_deep_once(true);
	KUNIT_EXPECT_EQ(test, st->fake_wake, 0xdead0000U);
	sleep_slp_ddr_set_deep_once(false);
	KUNIT_EXPECT_EQ(test, st->fake_wake, 0xdead0000U | WAKE_SLP_DDR_USB);

	/* A crashed unmanaged coprocessor permanently clears bit 0. */
	scoped_guard(spinlock_irqsave, &sleep_slp_ddr_lock) {
		sleep_slp_ddr_crashed = true;
		sleep_slp_ddr_write();
	}
	KUNIT_EXPECT_EQ(test, st->fake_wake, 0xdead0000U);
	apple_sleep_usb_slp_ddr(true);
	KUNIT_EXPECT_EQ(test, st->fake_wake, 0xdead0000U);

	/* Only T8112 enables coprocessor SLP_DDR votes among matched profiles. */
	for (const struct of_device_id *id = apple_sleep_of_match; id->compatible[0]; id++) {
		const struct apple_sleep_soc *soc = id->data;
		bool want = !strcmp(id->compatible, "apple,t8112-sleep");

		KUNIT_EXPECT_EQ_MSG(test, soc->coproc_slp_ddr, want, "%s", id->compatible);
	}
}

/* T8103 refuses S2R entry when SEP or AOP is unbound or SEP has no stop callback. */
static void apple_sleep_test_t8103_gates(struct kunit *test)
{
	const struct apple_sleep_soc *soc = &t8103_sleep_soc;
	struct apple_sleep *s;
	bool saw_sep = false, saw_aop = false;
	unsigned int i;

	KUNIT_EXPECT_TRUE(test, soc->strict_gate_inventory);
	KUNIT_ASSERT_EQ(test, soc->ngate_coprocs, 2u);
	for (i = 0; i < soc->ngate_coprocs; i++) {
		const struct apple_sleep_gate_coproc *g = &soc->gate_coprocs[i];

		KUNIT_ASSERT_NOT_NULL(test, g->compatible);
		KUNIT_EXPECT_TRUE(test, g->strict_unbound);
		if (!strcmp(g->compatible, "apple,sep"))
			saw_sep = true;
		else if (!strcmp(g->compatible, "apple,t8103-aop"))
			saw_aop = true;
	}
	KUNIT_EXPECT_TRUE(test, saw_sep);
	KUNIT_EXPECT_TRUE(test, saw_aop);

	s = kunit_kzalloc(test, sizeof(*s), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, s);

	s->soc = soc;
	s->gate_count = 2;
	s->gate[0] = (struct apple_sleep_gate){
		.name = "sep",
		.bound = true,
		.sep = true,
		.strict_unbound = true,
	};
	s->gate[1] = (struct apple_sleep_gate){
		.name = "aop",
		.bound = true,
		.strict_unbound = true,
	};

	/* SEP bound without registered stop callback must refuse. */
	KUNIT_EXPECT_TRUE(test, apple_sleep_gate_failed(s, false));

	/* Both SEP (with stop callback) and AOP bound must pass. */
	KUNIT_EXPECT_FALSE(test, apple_sleep_gate_failed(s, true));

	/* Unbound SEP must refuse even if a stop callback exists. */
	s->gate[0].bound = false;
	KUNIT_EXPECT_TRUE(test, apple_sleep_gate_failed(s, true));
	s->gate[0].bound = true;

	/* Unbound AOP must refuse. */
	s->gate[1].bound = false;
	KUNIT_EXPECT_TRUE(test, apple_sleep_gate_failed(s, true));
}

struct apple_sleep_test_coproc_state {
	struct apple_sleep *saved_sleep;
	struct apple_sleep_coproc saved_coprocs[SLEEP_COPROCS];
	struct apple_sleep_soc soc;
	struct apple_sleep sleep;
	struct device dummy_dev;
};

static void apple_sleep_test_coproc_restore(void *data)
{
	struct apple_sleep_test_coproc_state *st = data;

	guard(mutex)(&apple_sleep_coprocs_lock);
	apple_sleep = st->saved_sleep;
	memcpy(apple_sleep_coprocs, st->saved_coprocs, sizeof(apple_sleep_coprocs));
}

static void apple_sleep_test_coproc_lowers(struct kunit *test)
{
	struct apple_sleep_test_coproc_state *st;

	st = kunit_kzalloc(test, sizeof(*st), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, st);

	scoped_guard(mutex, &apple_sleep_coprocs_lock) {
		st->saved_sleep = apple_sleep;
		memcpy(st->saved_coprocs, apple_sleep_coprocs, sizeof(apple_sleep_coprocs));
		memset(apple_sleep_coprocs, 0, sizeof(apple_sleep_coprocs));
		st->sleep.soc = &st->soc;
		apple_sleep = &st->sleep;
	}
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, apple_sleep_test_coproc_restore, st), 0);

	/* Ready second-pass coprocessor (e.g. SIO) must keep its power domain up. */
	apple_sleep_coprocs[0].dev = &st->dummy_dev;
	apple_sleep_coprocs[0].ready = true;
	apple_sleep_coprocs[0].first = false;
	apple_sleep_coprocs[0].ps = T8122_PS_SIO_CPU;
	KUNIT_EXPECT_TRUE(test, apple_sleep_coproc_lowers(T8122_PS_SIO_CPU));
	KUNIT_EXPECT_FALSE(test, apple_sleep_coproc_lowers(0x218));

	/* An unready coprocessor does not block stray lowering. */
	apple_sleep_coprocs[0].ready = false;
	KUNIT_EXPECT_FALSE(test, apple_sleep_coproc_lowers(T8122_PS_SIO_CPU));

	/* A ready coprocessor without a power domain (ps == 0) never matches offset 0. */
	apple_sleep_coprocs[0].ready = true;
	apple_sleep_coprocs[0].ps = 0;
	KUNIT_EXPECT_FALSE(test, apple_sleep_coproc_lowers(0));
}

struct apple_sleep_test_quiesced_cb {
	unsigned int checks;
	unsigned int stops;
};

static int apple_sleep_test_quiesced_check(void *data)
{
	struct apple_sleep_test_quiesced_cb *cb = data;

	cb->checks++;
	return -EBUSY;
}

static int apple_sleep_test_quiesced_stop(void *data)
{
	struct apple_sleep_test_quiesced_cb *cb = data;

	cb->stops++;
	return -EIO;
}

/*
 * A coprocessor already stopped and powered down (for example runtime-suspended
 * SIO) passes readiness while skipping stray hold, last_check, last_stop, and
 * commit-time ASC MMIO.
 */
static void apple_sleep_test_coproc_quiesced(struct kunit *test)
{
	static const struct apple_sleep_ops empty_ops = {};
	struct apple_sleep_test_coproc_state *st;
	struct apple_sleep_test_quiesced_cb cb = {};
	struct apple_sleep_coproc *c;

	st = kunit_kzalloc(test, sizeof(*st), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, st);

	scoped_guard(mutex, &apple_sleep_coprocs_lock) {
		st->saved_sleep = apple_sleep;
		memcpy(st->saved_coprocs, apple_sleep_coprocs, sizeof(apple_sleep_coprocs));
		memset(apple_sleep_coprocs, 0, sizeof(apple_sleep_coprocs));
		st->soc.ops = &empty_ops;
		st->sleep.soc = &st->soc;
		apple_sleep = &st->sleep;

		/*
		 * Populate slot 0 directly (apple_sleep_coproc_register() checks EL2),
		 * using an unmapped non-NULL ASC sentinel so any MMIO touch would fault.
		 */
		c = &apple_sleep_coprocs[0];
		c->dev = &st->dummy_dev;
		c->asc = (void __iomem *)0x1000;
		c->last_check = apple_sleep_test_quiesced_check;
		c->last_stop = apple_sleep_test_quiesced_stop;
		c->data = &cb;
		c->ps = T8122_PS_SIO_CPU;
	}
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, apple_sleep_test_coproc_restore, st), 0);

	apple_sleep_coproc_set_quiesced(&st->dummy_dev);
	KUNIT_EXPECT_TRUE(test, c->ready);
	KUNIT_EXPECT_TRUE(test, c->stopped);
	KUNIT_EXPECT_TRUE(test, apple_sleep_coproc_stopped(&st->dummy_dev));
	KUNIT_EXPECT_FALSE(test, apple_sleep_coproc_lowers(T8122_PS_SIO_CPU));

	KUNIT_EXPECT_EQ(test, apple_sleep_coprocs_check(&st->sleep), 0);
	KUNIT_EXPECT_EQ(test, apple_sleep_coprocs_check_all(), 0);
	apple_sleep_coprocs_stop(&st->sleep, false);
	KUNIT_EXPECT_EQ(test, apple_sleep_coprocs_stop_all(), 0);
	KUNIT_EXPECT_NULL(test, apple_sleep_coprocs_stop_failed());
	KUNIT_EXPECT_EQ(test, cb.checks, 0U);
	KUNIT_EXPECT_EQ(test, cb.stops, 0U);

	/* Resuming clears both ready and stopped so the next sleep must re-arm. */
	apple_sleep_coproc_set_ready(&st->dummy_dev, false);
	KUNIT_EXPECT_FALSE(test, c->ready);
	KUNIT_EXPECT_FALSE(test, c->stopped);
	KUNIT_EXPECT_FALSE(test, apple_sleep_coproc_stopped(&st->dummy_dev));
}

/* s2idle lists fit the driver's books, have no duplicates, and exclude wake/core domains. */
static void apple_sleep_test_s2idle_safety(struct kunit *test)
{
	static const u32 core_ps[] = {
		0x110, 0x120, 0x138, 0x538, 0x540, 0x548, 0xc00,
	};
	static const u32 t8132_active_ps[] = {
		0x290, 0x2a0, 0x2e8, 0x380, 0x390,
	};
	static const u32 wake_aon[] = {
		0x90, 0xb0, 0xc0,
	};
	const struct of_device_id *id;

	for (id = apple_sleep_of_match; id->compatible[0]; id++) {
		const struct apple_sleep_soc *soc = id->data;
		int i, j;

		KUNIT_EXPECT_LE(test, soc->s2idle_ps_off.count, SLEEP_S2IDLE_PS_MAX);
		KUNIT_EXPECT_LE(test, soc->s2idle_ps_extra.count, SLEEP_S2IDLE_PS_EXTRA_MAX);
		KUNIT_EXPECT_LE(test, soc->s2idle_aon_off.count, SLEEP_S2IDLE_AON_MAX);
		KUNIT_EXPECT_LE(test, soc->s2idle_aon_auto.count, SLEEP_S2IDLE_AON_MAX);

		for (i = 0; i < soc->s2idle_ps_off.count; i++) {
			u32 off = soc->s2idle_ps_off.offset[i];

			for (j = 0; j < i; j++)
				KUNIT_EXPECT_NE(test, soc->s2idle_ps_off.offset[j], off);
			for (j = 0; j < ARRAY_SIZE(core_ps); j++)
				KUNIT_EXPECT_NE_MSG(test, off, core_ps[j],
						    "%s: core word %#x in s2idle_ps_off",
						    id->compatible, off);
		}
		for (i = 0; i < soc->s2idle_ps_extra.count; i++) {
			u32 off = soc->s2idle_ps_extra.offset[i];

			for (j = 0; j < i; j++)
				KUNIT_EXPECT_NE(test, soc->s2idle_ps_extra.offset[j], off);
			for (j = 0; j < ARRAY_SIZE(core_ps); j++)
				KUNIT_EXPECT_NE_MSG(test, off, core_ps[j],
						    "%s: core word %#x in s2idle_ps_extra",
						    id->compatible, off);
			KUNIT_EXPECT_LT(test, sleep_ps_find(soc->s2idle_ps_off.offset,
							    soc->s2idle_ps_off.count, off), 0);
			KUNIT_EXPECT_GE(test, sleep_ps_find(soc->ps_macos_off.offset,
							    soc->ps_macos_off.count, off), 0);
		}
		if (soc == &t8132_sleep_soc) {
			for (i = 0; i < ARRAY_SIZE(t8132_active_ps); i++)
				KUNIT_EXPECT_LT_MSG(test,
						    sleep_ps_find(soc->s2idle_ps_extra.offset,
								  soc->s2idle_ps_extra.count,
								  t8132_active_ps[i]),
						    0,
						    "%s: active DT word %#x in s2idle_ps_extra",
						    id->compatible, t8132_active_ps[i]);
		}
		for (i = 0; i < soc->s2idle_aon_off.count; i++) {
			u32 off = soc->s2idle_aon_off.offset[i];

			for (j = 0; j < i; j++)
				KUNIT_EXPECT_NE(test, soc->s2idle_aon_off.offset[j], off);
			for (j = 0; j < ARRAY_SIZE(wake_aon); j++)
				KUNIT_EXPECT_NE_MSG(test, off, wake_aon[j],
						    "%s: wake word %#x in s2idle_aon_off",
						    id->compatible, off);
			KUNIT_EXPECT_LT(test, sleep_ps_find(soc->s2idle_aon_auto.offset,
							    soc->s2idle_aon_auto.count, off), 0);
		}
		for (i = 0; i < soc->s2idle_aon_auto.count; i++) {
			u32 off = soc->s2idle_aon_auto.offset[i];

			for (j = 0; j < i; j++)
				KUNIT_EXPECT_NE(test, soc->s2idle_aon_auto.offset[j], off);
		}
	}
}

static void apple_sleep_test_t8132_amcc1_stop(struct kunit *test)
{
	struct apple_sleep *s;
	u8 (*amcc_mem)[0x1000];
	u32 (*mcc_mem)[4];
	unsigned int i;

	s = kunit_kzalloc(test, sizeof(*s), GFP_KERNEL);
	amcc_mem = kunit_kcalloc(test, 4, sizeof(*amcc_mem), GFP_KERNEL);
	mcc_mem = kunit_kcalloc(test, 4, sizeof(*mcc_mem), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, s);
	KUNIT_ASSERT_NOT_NULL(test, amcc_mem);
	KUNIT_ASSERT_NOT_NULL(test, mcc_mem);

	s->soc = &t8132_sleep_soc;
	for (i = 0; i < 4; i++) {
		s->amcc[i] = (__force void __iomem *)amcc_mem[i];
		s->mcc[i] = (__force void __iomem *)mcc_mem[i];
		*(u64 *)(amcc_mem[i] + T8132_AMCC_ENABLES) = GENMASK_ULL(9, 0);
		*(u64 *)(amcc_mem[i] + T8132_AMCC_STAGES) = 0x7;
		mcc_mem[i][MCC_ENABLES / 4] = 0x3f;
		mcc_mem[i][MCC_LANES / 4] = 0xf;
	}

	/* Older 2-plane/2-channel DTB leaves AMCC1 (planes 2..3, channels 2..3) untouched. */
	s->namcc_mapped = 2;
	s->nmcc_mapped = 2;
	t8132_sleep_mcc_stop(s);
	for (i = 0; i < 2; i++) {
		KUNIT_EXPECT_EQ(test, *(u64 *)(amcc_mem[i] + T8132_AMCC_ENABLES), 0ULL);
		KUNIT_EXPECT_EQ(test, *(u64 *)(amcc_mem[i] + T8132_AMCC_STAGES), 0ULL);
		KUNIT_EXPECT_EQ(test, mcc_mem[i][MCC_ENABLES / 4], 0U);
	}
	KUNIT_EXPECT_EQ(test, mcc_mem[0][MCC_LANES / 4], 0U);
	KUNIT_EXPECT_EQ(test, mcc_mem[1][MCC_LANES / 4], 0xfU);
	for (i = 2; i < 4; i++) {
		KUNIT_EXPECT_EQ(test, *(u64 *)(amcc_mem[i] + T8132_AMCC_ENABLES),
				GENMASK_ULL(9, 0));
		KUNIT_EXPECT_EQ(test, *(u64 *)(amcc_mem[i] + T8132_AMCC_STAGES), 0x7ULL);
		KUNIT_EXPECT_EQ(test, mcc_mem[i][MCC_ENABLES / 4], 0x3fU);
		KUNIT_EXPECT_EQ(test, mcc_mem[i][MCC_LANES / 4], 0xfU);
	}

	/* Updated 4-plane/4-channel DTB steps down both AMCC0 and AMCC1 planes/channels. */
	for (i = 0; i < 4; i++) {
		*(u64 *)(amcc_mem[i] + T8132_AMCC_ENABLES) = GENMASK_ULL(9, 0);
		*(u64 *)(amcc_mem[i] + T8132_AMCC_STAGES) = 0x7;
		mcc_mem[i][MCC_ENABLES / 4] = 0x3f;
		mcc_mem[i][MCC_LANES / 4] = 0xf;
	}
	s->namcc_mapped = 4;
	s->nmcc_mapped = 4;
	t8132_sleep_mcc_stop(s);
	for (i = 0; i < 4; i++) {
		KUNIT_EXPECT_EQ(test, *(u64 *)(amcc_mem[i] + T8132_AMCC_ENABLES), 0ULL);
		KUNIT_EXPECT_EQ(test, *(u64 *)(amcc_mem[i] + T8132_AMCC_STAGES), 0ULL);
		KUNIT_EXPECT_EQ(test, mcc_mem[i][MCC_ENABLES / 4], 0U);
	}
	KUNIT_EXPECT_EQ(test, mcc_mem[0][MCC_LANES / 4], 0U);
	for (i = 1; i < 4; i++)
		KUNIT_EXPECT_EQ(test, mcc_mem[i][MCC_LANES / 4], 0xfU);
}

static struct kunit_case apple_sleep_test_cases[] = {
	KUNIT_CASE(apple_sleep_test_layout),
	KUNIT_CASE(apple_sleep_test_t6050),
	KUNIT_CASE(apple_sleep_test_j716c_inventory),
	KUNIT_CASE(apple_sleep_test_unavailable),
	KUNIT_CASE(apple_sleep_test_j716c_full),
	KUNIT_CASE(apple_sleep_test_j714s_unchanged),
	KUNIT_CASE(apple_sleep_test_region_rejects_bad_inventory),
	KUNIT_CASE(apple_sleep_test_known_profiles),
	KUNIT_CASE(apple_sleep_test_ops),
	KUNIT_CASE(apple_sleep_test_words),
	KUNIT_CASE(apple_sleep_test_books),
	KUNIT_CASE(apple_sleep_test_wake_names),
	KUNIT_CASE(apple_sleep_test_wdt_handoff),
	KUNIT_CASE(apple_sleep_test_t6050_spmi_ack),
	KUNIT_CASE(apple_sleep_test_apcie_slots),
	KUNIT_CASE(apple_sleep_test_t6040_wdt_span),
	KUNIT_CASE(apple_sleep_test_slp_ddr_voters),
	KUNIT_CASE(apple_sleep_test_t8103_gates),
	KUNIT_CASE(apple_sleep_test_coproc_lowers),
	KUNIT_CASE(apple_sleep_test_coproc_quiesced),
	KUNIT_CASE(apple_sleep_test_s2idle_safety),
	KUNIT_CASE(apple_sleep_test_t8132_amcc1_stop),
	{}
};

static struct kunit_suite apple_sleep_test_suite = {
	.name = "apple-sleep-soc-data",
	.test_cases = apple_sleep_test_cases,
};
kunit_test_suite(apple_sleep_test_suite);
