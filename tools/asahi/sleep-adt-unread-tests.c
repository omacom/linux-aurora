// SPDX-License-Identifier: GPL-2.0-only
/*
 * A board whose ADT doesn't give the sleep driver its power-word lists (none, unmappable,
 * malformed, or a list with no words): the probe step that reads them still succeeds, so the
 * driver stays bound, deep sleep is no longer offered (not even by name), and s2idle is what
 * "mem" means. sleep-adt.h, apple_sleep_alloc_books(), apple_sleep_valid() and the PM core's
 * valid_state() and suspend_set_ops() are the production functions; the rest is stubbed.
 */
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef uint8_t u8;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int suspend_state_t;

#define PM_SUSPEND_ON 0
#define PM_SUSPEND_TO_IDLE 1
#define PM_SUSPEND_STANDBY 2
#define PM_SUSPEND_MEM 3
#define PM_SUSPEND_MAX 4
#define READ_ONCE(x) (x)
#define GFP_KERNEL 0
#define MEMREMAP_WB 1
#define SZ_16M 0x01000000
#define BIT(n) (1UL << (n))
#define GENMASK(h, l) (((~0U) << (l)) & (~0U >> (31 - (h))))
#define BITS_PER_LONG 64
#define BITS_PER_TYPE(t) (sizeof(t) * 8)
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define ALIGN(x, a) (((x) + (a) - 1) & ~((typeof(x))(a) - 1))
#define ERR_PTR(e) ((void *)(long)(e))
#define SLEEP_GATES_MAX 16
#define SLEEP_PS_WR_DIS_MAX 8

static int failed;

#define CHECK(cond)                                                                \
	do {                                                                       \
		if (!(cond)) {                                                     \
			fprintf(stderr, "FAIL line %d: %s (%s)\n", __LINE__, #cond, \
				scenario);                                         \
			failed = 1;                                                \
		}                                                                  \
	} while (0)

static const char *scenario = "";

static u32 get_unaligned_le32(const void *p)
{
	u32 v;

	memcpy(&v, p, sizeof(v));
	return v;
}

static u64 get_unaligned_le64(const void *p)
{
	u64 v;

	memcpy(&v, p, sizeof(v));
	return v;
}

/* APPLE_ADT_* from drivers/soc/apple/adt-sysfs-internal.h */
/* ADT_CONSTANTS */

struct resource {
	u64 start, end;
};

static u64 resource_size(const struct resource *r)
{
	return r->end - r->start + 1;
}

/* /reserved-memory, aura's phram "adt" child (or not), and the sleep controller's node */
struct device_node {
	const char *compatible, *label;
	bool available;
	struct resource reg[2];
	const char *reg_names[2];
	struct device_node *child, *sibling;
};

static struct device_node rmem, adt_node, other_phram;

static struct device_node *of_find_node_by_path(const char *path)
{
	return strcmp(path, "/reserved-memory") ? NULL : &rmem;
}

#define for_each_child_of_node(parent, np) \
	for (np = (parent)->child; np; np = np->sibling)

static void of_node_put(struct device_node *np)
{
	(void)np;
}

static bool of_device_is_available(const struct device_node *np)
{
	return np->available;
}

static bool of_device_is_compatible(const struct device_node *np, const char *compat)
{
	return np->compatible && !strcmp(np->compatible, compat);
}

static int of_property_read_string(const struct device_node *np, const char *name,
				   const char **out)
{
	if (strcmp(name, "label") || !np->label)
		return -EINVAL;
	*out = np->label;
	return 0;
}

static int of_property_match_string(const struct device_node *np, const char *prop,
				    const char *name)
{
	unsigned int i;

	for (i = 0; !strcmp(prop, "reg-names") && i < ARRAY_SIZE(np->reg_names); i++)
		if (np->reg_names[i] && !strcmp(np->reg_names[i], name))
			return i;
	return -ENODATA;
}

static int of_address_to_resource(const struct device_node *np, int idx, struct resource *r)
{
	if (idx < 0 || idx >= (int)ARRAY_SIZE(np->reg) || !np->reg[idx].end)
		return -EINVAL;
	*r = np->reg[idx];
	return 0;
}

/* The ADT's "physical address" is the test buffer's own. */
static bool memremap_fails;
static int mapped;

static void *memremap(u64 pa, size_t size, int flags)
{
	(void)size;
	(void)flags;
	if (memremap_fails)
		return NULL;
	mapped++;
	return (void *)(uintptr_t)pa;
}

static void memunmap(void *p)
{
	(void)p;
	mapped--;
}

struct device {
	struct device_node *of_node;
	void *allocs[64];
	unsigned int nallocs;
};

static int kcalloc_calls, kcalloc_fail_at;

static void *devm_kcalloc(struct device *dev, size_t n, size_t size, int gfp)
{
	void *p;

	(void)gfp;
	if (++kcalloc_calls == kcalloc_fail_at)
		return NULL;
	/* As the kernel's: zero bytes is a pointer that isn't NULL. */
	p = calloc(n ? n : 1, size ? size : 1);
	if (!p || dev->nallocs == ARRAY_SIZE(dev->allocs))
		abort();
	dev->allocs[dev->nallocs++] = p;
	return p;
}

static int warnings, infos, errors;
static char last_warning[256];

#define dev_warn(dev, fmt, ...) \
	((void)(dev), warnings++, snprintf(last_warning, sizeof(last_warning), "%s", fmt))
#define dev_info(dev, fmt, ...) ((void)(dev), infos++)
#define dev_err_probe(dev, err, fmt, ...) ((void)(dev), errors++, (err))

struct apple_sleep_words {
	const u32 *offset;
	unsigned int count;
};

#define SLEEP_WORDS(a) { a, ARRAY_SIZE(a) }

struct apple_sleep_soc {
	struct apple_sleep_words ps_all, ps_aon_all;
	bool ps_adt;
	struct apple_sleep_words ps_macos_on, ps_macos_off, ps_aon_macos_off;
	struct apple_sleep_words ps_aon_macos_no_auto, ps_aon_macos_on;
	unsigned int nps_wr_dis, nstray, ngate_coprocs;
};

struct apple_sleep {
	struct device *dev;
	const struct apple_sleep_soc *soc;
	bool fewer_cpus, untested;
	struct apple_sleep_words ps_all, ps_aon_all;
	bool ps_unread;
	u32 *ps_commit, *ps_aon_commit, *ps_woke, *ps_aon_woke;
	bool *ps_late, *ps_aon_late, *ps_done, *ps_aon_done;
	u32 *ps_on_saved, *ps_off_saved, *ps_aon_on_saved, *ps_aon_saved, *ps_aon_auto_saved;
};

static struct apple_sleep *apple_sleep;
static bool sleep_deep;

/* The PM core's state */
struct platform_suspend_ops {
	int (*valid)(suspend_state_t state);
	int (*enter)(suspend_state_t state);
};

static const struct platform_suspend_ops *suspend_ops;
static const char *const mem_sleep_labels[] = {
	[PM_SUSPEND_TO_IDLE] = "s2idle", [PM_SUSPEND_STANDBY] = "shallow",
	[PM_SUSPEND_MEM] = "deep",
};
static const char *const pm_labels[] = {
	[PM_SUSPEND_TO_IDLE] = "freeze", [PM_SUSPEND_STANDBY] = "standby",
	[PM_SUSPEND_MEM] = "mem",
};
static const char *mem_sleep_states[PM_SUSPEND_MAX];
static const char *pm_states[PM_SUSPEND_MAX];
static suspend_state_t mem_sleep_current, mem_sleep_default;

static unsigned int lock_system_sleep(void)
{
	return 0;
}

static void unlock_system_sleep(unsigned int flags)
{
	(void)flags;
}

#define EXPORT_SYMBOL_GPL(x)

/* ACTUAL_FUNCTIONS */

static int fake_enter(suspend_state_t state)
{
	(void)state;
	return 0;
}

static const struct platform_suspend_ops ops = {
	.valid = apple_sleep_valid,
	.enter = fake_enter,
};

/* A small ADT, as the KUnit case builds it: J773g's /arm-io ranges and pmgr reg layout. */
static u8 adt[1024];
static size_t adt_len;

static void put32(u32 v)
{
	memcpy(adt + adt_len, &v, sizeof(v));
	adt_len += 4;
}

static void node(u32 nprops, u32 nchildren)
{
	put32(nprops);
	put32(nchildren);
}

static void prop(const char *name, const void *val, u32 len)
{
	memset(adt + adt_len, 0, APPLE_ADT_PROP_NAME_SIZE);
	strcpy((char *)adt + adt_len, name);
	adt_len += APPLE_ADT_PROP_NAME_SIZE;
	put32(len);
	memcpy(adt + adt_len, val, len);
	adt_len += ALIGN((size_t)len, APPLE_ADT_ALIGN);
}

static void prop_u32(const char *name, u32 v)
{
	prop(name, &v, sizeof(v));
}

static void build_adt(const u32 *ps_regs, u32 len)
{
	static const u64 ranges[] = { 0x0, 0x200000000, 0x3a0000000 };
	static const u64 reg[] = { 0x180700000, 0xcc000, 0x188280000, 0x80000 };

	adt_len = 0;
	node(3, 1);
	prop("name", "device-tree", sizeof("device-tree"));
	prop_u32("#address-cells", 2);
	prop_u32("#size-cells", 2);
	node(4, 1);
	prop("name", "arm-io", sizeof("arm-io"));
	prop_u32("#address-cells", 2);
	prop_u32("#size-cells", 2);
	prop("ranges", ranges, sizeof(ranges));
	node(3, 0);
	prop("name", "pmgr", sizeof("pmgr"));
	prop("reg", reg, sizeof(reg));
	prop("ps-regs", ps_regs, len);
}

/* ps: 0x0, 0x10, 0xf8, 0x10000; ps-aon: 0x58, 0x60 */
static const u32 good[] = {
	0, 0x0, 0x80000005, 0, 0x10000, 0x1, 1, 0x58, 0x3, 1, 0x4000, 0x0,
};
/* ps-aon's block marks no word */
static const u32 no_aon[] = { 0, 0x0, 0x1, 1, 0x58, 0x0 };
/* reg 2: past pmgr's two */
static const u32 bad_reg[] = { 2, 0x0, 0x1 };
/* 0x8 in reg 0 twice */
static const u32 dup[] = { 0, 0x0, 0x2, 0, 0x8, 0x1 };
/* An offset past both mappings */
static const u32 outside[] = { 0, 0x0, 0x1, 1, 0x20000, 0x1 };

static const u32 t8122_ps[] = { 0x0, 0x8, 0x100 };
static const u32 macos[] = { 0x100, 0x108 };

static const struct apple_sleep_soc t8132_like = {
	.ps_adt = true,
	.ps_macos_on = SLEEP_WORDS(macos),
	.ps_macos_off = SLEEP_WORDS(macos),
	.ps_aon_macos_off = SLEEP_WORDS(macos),
};
static const struct apple_sleep_soc t8122_like = {
	.ps_all = SLEEP_WORDS(t8122_ps),
	.ps_adt = true,
	.ps_macos_on = SLEEP_WORDS(macos),
	.ps_aon_macos_off = SLEEP_WORDS(macos),
};

static struct device_node sleep_np = {
	.available = true,
	.reg = { { 0x380700000, 0x380717fff }, { 0x388280000, 0x38828ffff } },
	.reg_names = { "ps", "ps-aon" },
};
static struct device dev = { .of_node = &sleep_np };
static struct apple_sleep s;

enum adt_case { ADT_GOOD, ADT_NONE, ADT_UNMAPPED, ADT_TRUNCATED };

/* The probe's step, from a clean state: what apple_sleep_alloc_books() returns. */
static int probe_books(const struct apple_sleep_soc *soc, enum adt_case c, const u32 *ps_regs,
		       u32 len)
{
	unsigned int i;

	for (i = 0; i < dev.nallocs; i++)
		free(dev.allocs[i]);
	dev.nallocs = 0;
	memset(&s, 0, sizeof(s));
	s.dev = &dev;
	s.soc = soc;
	warnings = infos = errors = mapped = kcalloc_calls = 0;
	last_warning[0] = '\0';
	memremap_fails = c == ADT_UNMAPPED;
	build_adt(ps_regs, len);
	if (c == ADT_TRUNCATED)
		adt_len -= 4;
	/* Another phram region first, as aura publishes more than one */
	other_phram = (struct device_node){ .compatible = "phram", .label = "other",
					    .available = true, .reg = { { 0x1000, 0x1fff } } };
	adt_node = (struct device_node){ .compatible = "phram", .label = "adt", .available = true };
	adt_node.reg[0].start = (uintptr_t)adt;
	adt_node.reg[0].end = (uintptr_t)adt + adt_len - 1;
	other_phram.sibling = c == ADT_NONE ? NULL : &adt_node;
	rmem.child = &other_phram;
	return apple_sleep_alloc_books(&s);
}

/* What the PM core offers once the driver installs its ops, for a default of deep */
static void pm_core_offers(void)
{
	memset(mem_sleep_states, 0, sizeof(mem_sleep_states));
	memset(pm_states, 0, sizeof(pm_states));
	/* pm_states_init(): s2idle is always there */
	mem_sleep_states[PM_SUSPEND_TO_IDLE] = mem_sleep_labels[PM_SUSPEND_TO_IDLE];
	pm_states[PM_SUSPEND_TO_IDLE] = pm_labels[PM_SUSPEND_TO_IDLE];
	mem_sleep_current = PM_SUSPEND_TO_IDLE;
	mem_sleep_default = PM_SUSPEND_MEM;
	apple_sleep = &s;
	suspend_set_ops(&ops);
}

/* Bound, deep refused even by name, s2idle offered and the default: one warning says why. */
static void expect_unread(void)
{
	CHECK(errors == 0);
	CHECK(s.ps_unread);
	CHECK(warnings == 1);
	CHECK(strstr(last_warning, "deep sleep is refused"));
	CHECK(mapped == 0);
	CHECK(s.ps_aon_all.count == 0);
	pm_core_offers();
	CHECK(!valid_state(PM_SUSPEND_MEM));
	sleep_deep = true;
	CHECK(!valid_state(PM_SUSPEND_MEM));
	sleep_deep = false;
	CHECK(!mem_sleep_states[PM_SUSPEND_MEM]);
	CHECK(mem_sleep_states[PM_SUSPEND_TO_IDLE]);
	CHECK(mem_sleep_current == PM_SUSPEND_TO_IDLE);
}

int main(void)
{
	scenario = "J773g-like, ADT reads";
	CHECK(probe_books(&t8132_like, ADT_GOOD, good, sizeof(good)) == 0);
	CHECK(!s.ps_unread && !warnings && infos == 2 && mapped == 0);
	CHECK(s.ps_all.count == 4 && s.ps_all.offset[2] == 0xf8);
	CHECK(s.ps_aon_all.count == 2 && s.ps_aon_all.offset[1] == 0x60);
	pm_core_offers();
	CHECK(valid_state(PM_SUSPEND_MEM));
	CHECK(mem_sleep_states[PM_SUSPEND_MEM] && mem_sleep_current == PM_SUSPEND_MEM);

	scenario = "no ADT";
	CHECK(probe_books(&t8132_like, ADT_NONE, good, sizeof(good)) == 0);
	CHECK(s.ps_all.count == 0);
	expect_unread();

	scenario = "ADT not mapped";
	CHECK(probe_books(&t8132_like, ADT_UNMAPPED, good, sizeof(good)) == 0);
	CHECK(s.ps_all.count == 0);
	expect_unread();

	scenario = "ADT cut short";
	CHECK(probe_books(&t8132_like, ADT_TRUNCATED, good, sizeof(good)) == 0);
	CHECK(s.ps_all.count == 0);
	expect_unread();

	scenario = "reg index past pmgr's reg";
	CHECK(probe_books(&t8132_like, ADT_GOOD, bad_reg, sizeof(bad_reg)) == 0);
	CHECK(s.ps_all.count == 0);
	expect_unread();

	scenario = "a word twice";
	CHECK(probe_books(&t8132_like, ADT_GOOD, dup, sizeof(dup)) == 0);
	CHECK(s.ps_all.count == 0);
	expect_unread();

	scenario = "a word outside both mappings";
	CHECK(probe_books(&t8132_like, ADT_GOOD, outside, sizeof(outside)) == 0);
	CHECK(s.ps_all.count == 0);
	expect_unread();

	scenario = "no ps-aon word";
	CHECK(probe_books(&t8132_like, ADT_GOOD, no_aon, sizeof(no_aon)) == 0);
	CHECK(s.ps_all.count == 0);
	expect_unread();

	/* T8122 reads only ps-aon: its own ps table stays either way. */
	scenario = "T8122-like, ADT reads";
	CHECK(probe_books(&t8122_like, ADT_GOOD, good, sizeof(good)) == 0);
	CHECK(!s.ps_unread && infos == 1);
	CHECK(s.ps_all.offset == t8122_ps && s.ps_all.count == ARRAY_SIZE(t8122_ps));
	CHECK(s.ps_aon_all.count == 2);

	scenario = "T8122-like, no ADT";
	CHECK(probe_books(&t8122_like, ADT_NONE, good, sizeof(good)) == 0);
	CHECK(s.ps_all.offset == t8122_ps && s.ps_all.count == ARRAY_SIZE(t8122_ps));
	expect_unread();

	/* An allocation that fails is still the probe's error. */
	scenario = "allocation fails";
	kcalloc_fail_at = 1;
	CHECK(probe_books(&t8132_like, ADT_GOOD, good, sizeof(good)) == -ENOMEM);
	CHECK(!s.ps_unread && mapped == 0);
	kcalloc_fail_at = 0;

	while (dev.nallocs)
		free(dev.allocs[--dev.nallocs]);
	if (!failed)
		printf("ok - ADT lists: bound, deep refused without them, s2idle kept\n");
	return failed;
}
