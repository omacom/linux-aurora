// SPDX-License-Identifier: GPL-2.0-only
/* Typed host boundaries for the actual T6030 PMP probe/start/consumer graph. */
#define _GNU_SOURCE
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
typedef unsigned long long u64;
typedef u64 resource_size_t;
typedef uint32_t u32;
typedef uint16_t u16;
typedef uint8_t u8;
#define BIT_ULL(n) (1ULL << (n))
#define __ffs64(v) __builtin_ctzll(v)
#define BIT(n) (1U << (n))
#define IS_ENABLED(x) (x)
#define CONFIG_APPLE_T6030_GPU_PMP_LINK 1
#define CONFIG_APPLE_T8122_GPU_PMP_LINK 0
#define PMP_REPORT_READY 1
#define GFP_KERNEL 0
#define GENPD_FLAG_ACTIVE_WAKEUP 1
#define GENPD_FLAG_IRQ_SAFE 2
#define GENPD_FLAG_ALWAYS_ON 4
#define MAX_PHANDLE_ARGS 4
#define EPROBE_DEFER 517
#define SZ_4K 4096
#define SZ_16K 16384
#define SZ_128K 131072
#define IORESOURCE_MEM 0x200
#define PMP_ANE_ID 10
#define __iomem
#define __force
#define __maybe_unused __attribute__((__unused__))
#define container_of(p, t, m) ((t *)((char *)(p) - offsetof(t, m)))
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define EXPORT_SYMBOL_GPL(x)
#define IS_ERR(p) false
#define PTR_ERR(p) (-ENOMEM)
static void host_log(const char *format, ...)
{
	(void)format;
}
#define dev_err(dev, ...) ((void)(dev), host_log(__VA_ARGS__))
#define dev_info dev_err
#define dev_warn dev_err
#define dev_warn_once dev_err
#define dev_err_probe(dev, err, ...) ((void)(dev), (err))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define max_t(type, x, y) ({ type __x = (x); type __y = (y); __x > __y ? __x : __y; })
#define max3(x, y, z) max_t(u64, max_t(u64, (x), (y)), (z))
struct device_node {
	const char *name, *compatible;
	bool available, always_on, no_ack, deferred, irq_safe, uuid, soc_record, release_sleep;
	bool has_board_id, has_dram_vendor_id;
	u32 reg;
	const u32 *dvfs, *levels;
	int cells;
	u32 legacy_class;
	int refs;
	struct device_node *parent, *child, *sibling, *pmp;
};
struct device {
	struct device_node *of_node;
	struct device *parent;
	void *data;
};
#include "dram-type.h"
#if HOST_HAS_DRAM
struct fwnode_handle { int unused; };
struct attribute {
	const char *name;
	unsigned int mode;
};
struct device_attribute {
	struct attribute attr;
	ssize_t (*show)(struct device *, struct device_attribute *, char *);
};
struct attribute_group {
	const char *name;
	struct attribute **attrs;
};
#define DEVICE_ATTR_RO(n) struct device_attribute dev_attr_##n = { { #n, 0444 }, n##_show }
static int sysfs_emit(char *buf, const char *format, ...)
	__attribute__((format(printf, 2, 3)));
static int sysfs_emit(char *buf, const char *format, ...)
{
	va_list args;
	va_start(args, format);
	int ret = vsnprintf(buf, 4096, format, args);
	va_end(args);
	return ret;
}
static int devm_device_add_group(struct device *, const struct attribute_group *);
#endif
struct platform_device {
	struct device dev;
};
struct generic_pm_domain {
	char *name;
	int flags;
	int (*power_on)(struct generic_pm_domain *),
		(*power_off)(struct generic_pm_domain *);
};
struct apple_pmp_report_offsets {
	u32 tgt_read, tgt_write, actual, status, fast_die, fast_die_lanes;
	bool fast_die_wide;
	u32 update, dvfs_first, dvfs_count;
	u64 sleep_keep;
	bool starts_pmp, start_at_probe;
	bool floor_through_sleep_entry;
	const char *name, *fallback, *pwrstate;
	bool devices_ordered;
	/* Request deferral (unused by T6030): any status bit means running. */
	bool running_any, defer_requests;
};
struct list_head {
	struct list_head *next, *prev;
};
#define INIT_LIST_HEAD(h) ((h)->next = (h), (h)->prev = (h))
static bool list_empty(const struct list_head *h)
{
	return h->next == h;
}
static void list_add_tail(struct list_head *n, struct list_head *h)
{
	n->prev = h->prev;
	n->next = h;
	h->prev->next = n;
	h->prev = n;
}
static void list_del(struct list_head *n)
{
	n->prev->next = n->next;
	n->next->prev = n->prev;
	INIT_LIST_HEAD(n);
}
#define list_add_tail_rcu list_add_tail
#define list_for_each_entry(p, h, m)                               \
	for (struct list_head *cursor = (h)->next;                 \
	     cursor != (h) &&                                      \
	     ((p) = container_of(cursor, __typeof__(*(p)), m), 1); \
	     cursor = cursor->next)
#define list_for_each_entry_rcu list_for_each_entry
struct apple_pmp_start;
struct work_struct {
	void (*func)(struct work_struct *);
	bool pending;
};
struct delayed_work {
	struct work_struct work;
};
/* The T600x ANE window; T6030 reports never name one. */
struct apple_pmp_ane {
	void __iomem *dvfs;
	void __iomem *report;
	unsigned int level;
	unsigned int timeouts;
	bool owned;
	bool reserved;
};
struct apple_pmp_report {
	struct device *dev;
	struct apple_pmp_dram dram;
	const struct apple_pmp_report_offsets *offsets;
	void *base;
	int lock;
	struct list_head list;
	void *debugfs;
	struct apple_pmp_start *start;
	/* Requests held until the PMP runs; T6030 does not defer them. */
	u64 shadow, known;
	u64 replayed_orig, replayed_mask;
	resource_size_t reg_size;
	/* Always-on entries: a sleep doesn't wait for their acknowledgment. */
	u64 always_on;
	/* Entries the PMP never acknowledges: a wake doesn't wait for them. */
	u64 no_ack;
	bool defer;
	bool crashed;
	/* Firmware-driven sleep: the request word at its start, the DVFS words kept. */
	u64 sleep_request, commit_owned;
	u64 *dvfs_shadow;
	unsigned int polls;
	struct delayed_work ready_work;
	struct apple_pmp_ane ane;
	struct device_node *native_pmp;
	u64 native_claimed;
};
struct completion {
	bool done;
};
typedef struct {
	u8 b[16];
} uuid_t;
struct apple_pmp_start_ops {
	int (*check)(struct apple_pmp_start *, uuid_t *);
	int (*enable)(struct apple_pmp_start *);
	bool (*bound)(struct apple_pmp_start *);
};
struct apple_pmp_start_timing {
	unsigned int bind, quiet, ready, ack;
};
struct apple_pmp_start {
	struct apple_pmp_report *rep;
	struct list_head list;
	struct device_node *pmp;
	u64 seed, ack, startup_ack, record_seed;
	const struct apple_pmp_start_ops *ops;
	const struct apple_pmp_start_timing *timing;
	struct work_struct work;
	bool queued, enabling, enabled, ready;
	struct completion started;
	struct completion enable_done;
	int result;
	bool stopping;
	unsigned int waiters;
	struct completion waiters_done;
};
#define genpd_to_apple_pmp_report_entry(p) \
	container_of(p, struct apple_pmp_report_entry, genpd)
struct of_phandle_iterator {
	struct device_node *node;
};
struct of_phandle_args {
	struct device_node *np;
	int args_count, args[MAX_PHANDLE_ARGS];
};
#define of_for_each_phandle(it, ret, node, ...) for ((ret) = 0; false;)
static int of_genpd_add_subdomains(struct device_node *np,
				   struct generic_pm_domain *pd)
{
	(void)np;
	(void)pd;
	return 0;
}
static int pm_genpd_init(struct generic_pm_domain *pd, void *gov, bool off)
{
	(void)pd;
	(void)gov;
	(void)off;
	return 0;
}
static int pm_genpd_remove(struct generic_pm_domain *pd)
{
	(void)pd;
	return 0;
}
static void pm_genpd_remove_device(struct device *d)
{
	(void)d;
}
static int of_genpd_add_provider_simple(struct device_node *n,
					struct generic_pm_domain *pd)
{
	(void)n;
	(void)pd;
	return 0;
}
static int apple_pmp_start_mutex, apple_pmp_reports_lock;
struct lock_guard {
	int *lock;
	bool once;
};
static struct lock_guard lock_take(int *l)
{
	assert(!*l);
	*l = 1;
	return (struct lock_guard){ l, true };
}
static void lock_drop(struct lock_guard *l)
{
	assert(*l->lock);
	*l->lock = 0;
}
#define guard(kind)                   \
	struct lock_guard local_guard \
		__attribute__((cleanup(lock_drop))) = lock_take
#define scoped_guard(kind, lock)                                    \
	for (struct lock_guard scoped                               \
	     __attribute__((cleanup(lock_drop))) = lock_take(lock); \
	     scoped.once; scoped.once = false)
static void mutex_lock(int *l)
{
	assert(!*l);
	*l = 1;
}
static void mutex_unlock(int *l)
{
	assert(*l);
	*l = 0;
}

#define lockdep_assert_held(l) assert(*(l))
#define spin_lock_init(l) (*(l) = 0)
#define spin_lock_irqsave(l, f) ((f) = 0, mutex_lock(l))
#define spin_unlock_irqrestore(l, f) ((void)(f), mutex_unlock(l))
static void rcu_read_lock(void)
{
}
static void rcu_read_unlock(void)
{
}
static struct list_head apple_pmp_starts, apple_pmp_reports;
static struct device_node report_node, pmp_node, entries[4];
static struct platform_device report_dev, entry_devs[4];
#if HOST_HAS_DRAM
/* Typed parser boundary: the real property parser is tested by pmp-dram KUnit. */
static struct fwnode_handle report_fwnode;
static int dram_parse_error, dram_group_error;
static unsigned int dram_parse_calls, dram_group_calls;
static const struct attribute_group *registered_group;
static const struct apple_pmp_dram parsed_dram = {
	.type = "lpddr5", .width = 256, .state_count = 4,
	.max_rate = 6400000000ULL, .peak_bandwidth = 204800000000ULL,
	.bandwidth_class = 200000000000ULL,
};
static struct fwnode_handle *dev_fwnode(struct device *dev)
{
	assert(dev == &report_dev.dev);
	return &report_fwnode;
}
static int apple_pmp_dram_parse(const struct fwnode_handle *node,
				struct apple_pmp_dram *dram)
{
	struct apple_pmp_report *rep = report_dev.dev.data;
	assert(node == &report_fwnode && rep && dram == &rep->dram);
	assert(++dram_parse_calls == 1);
	if (!dram_parse_error)
		*dram = parsed_dram;
	return dram_parse_error;
}
#endif
static u64 regs[0x14000 / 8];
static u8 ranges[64], devices[17 * 0x7c];
static struct work_struct *pending;
static unsigned long jiffies;
static unsigned int ack_polls;
#define msecs_to_jiffies(v) (v)
#define time_before(a, b) ((long)((a) - (b)) < 0)
#define time_after(a, b) time_before(b, a)
static void msleep(unsigned int n)
{
	jiffies += n ? n : 1;
}

/* The bind poll sleeps 5-10 ms a turn; advance simulated time the same way. */
static void usleep_range(unsigned long min, unsigned long max)
{
	(void)max;
	msleep(min / 1000);
}
static void init_completion(struct completion *c)
{
	c->done = false;
}
static void complete_all(struct completion *c)
{
	c->done = true;
}
#define complete complete_all
#define INIT_WORK(w, f) ((w)->func = (f), (w)->pending = false)
#define system_dfl_wq NULL
/* Deferred requests are not part of the T6030 graph: never queued here. */
#define INIT_DELAYED_WORK(w, f) INIT_WORK(&(w)->work, f)
#define system_freezable_power_efficient_wq NULL
static void apple_pmp_report_ready_work(struct work_struct *w)
{
	(void)w;
	assert(!"T6030 reports do not defer requests");
}
static bool queue_delayed_work(void *q, struct delayed_work *w, unsigned long d)
{
	(void)q;
	(void)w;
	(void)d;
	assert(!"T6030 reports do not defer requests");
	return false;
}
static bool queue_work(void *q, struct work_struct *w)
{
	assert(!q && !pending);
	pending = w;
	w->pending = true;
	return true;
}
static unsigned long wait_for_completion_timeout(struct completion *c,
						 unsigned long n)
{
	assert(!apple_pmp_start_mutex);
	if (pending) {
		struct work_struct *w = pending;
		pending = NULL;
		w->pending = false;
		w->func(w);
	}
	jiffies++;
	return c->done ? n : 0;
}
static void wait_for_completion(struct completion *c)
{
	assert(c->done);
}
static void cancel_work_sync(struct work_struct *w)
{
	if (pending == w)
		pending = NULL;
	w->pending = false;
}

static inline bool apple_sleep_pmp_sram_ok(void)
{
	return true;
}

static u64 readq(const void *a)
{
	return *(const u64 *)a;
}
/* The sleep cases: the PMP acknowledges the requests it is given, ack_late writes late. */
static bool ack_follows;
static unsigned int ack_late;
static void writeq(u64 v, void *a)
{
	if (a >= (void *)&regs[0x10900 / 8] && a < (void *)&regs[0x10980 / 8]) {
		*(u64 *)a = v;
		return;
	}
	assert(a == (char *)regs + 0x108c0);
	*(u64 *)a = v;
	regs[0x1180 / 8] = v;
	if (ack_follows && ack_late)
		ack_late--;
	else if (ack_follows)
		regs[0x11c0 / 8] = v;
}
#define readq_poll_timeout(address, value, condition, delay, timeout) \
	({                                                            \
		int r = -ETIMEDOUT;                                   \
		ack_polls++;                                          \
		for (int i = 0; i < 4; i++) {                         \
			(value) = readq(address);                     \
			if (condition) {                              \
				r = 0;                                \
				break;                                \
			}                                             \
		}                                                     \
		(void)(delay);                                        \
		(void)(timeout);                                      \
		r;                                                    \
	})
#define readq_poll_timeout_atomic readq_poll_timeout
static u32 get_unaligned_le32(const void *p)
{
	u32 v;
	memcpy(&v, p, 4);
	return v;
}
static void put32(u8 *p, u32 v)
{
	memcpy(p, &v, 4);
}
static struct device_node *of_node_get(struct device_node *n)
{
	if (n)
		n->refs++;
	return n;
}
static void of_node_put(struct device_node *n)
{
	if (n) {
		assert(n->refs > 0);
		n->refs--;
	}
}
static bool of_device_is_available(const struct device_node *n)
{
	return n && n->available;
}
static bool of_device_is_compatible(const struct device_node *n, const char *s)
{
	return n && n->compatible && !strcmp(n->compatible, s);
}
static bool of_property_read_bool(const struct device_node *n, const char *p)
{
	if (!strcmp(p, "apple,always-on"))
		return n->always_on;
	if (!strcmp(p, "apple,no-ack"))
		return n->no_ack;
	if (!strcmp(p, "apple,defer-startup-ack"))
		return n->deferred;
	if (!strcmp(p, "apple,irq-safe"))
		return n->irq_safe;
	if (!strcmp(p, "apple,soc-device-record"))
		return n->soc_record;
	if (!strcmp(p, "apple,release-for-sleep"))
		return n->release_sleep;
	return false;
}
static bool of_property_present(const struct device_node *n, const char *p)
{
	if (!strcmp(p, "apple,dvfs"))
		return n->dvfs;
	if (!strcmp(p, "apple,dvfs-request-levels"))
		return n->levels;
	if (!strcmp(p, "apple,dvfs-request-class"))
		return n->legacy_class;
	if (!strcmp(p, "apple,tunable-uuid"))
		return n->uuid;
	if (!strcmp(p, "apple,pmp"))
		return !!n->pmp;
	return false;
}
static int of_property_read_u32(const struct device_node *n, const char *p,
				u32 *v)
{
	if (!strcmp(p, "apple,board-id") || !strcmp(p, "apple,dram-vendor-id")) {
		bool present = !strcmp(p, "apple,board-id") ? n->has_board_id : n->has_dram_vendor_id;

		if (!present)
			return -EINVAL;
		*v = 0;
		return 0;
	}
	if (!strcmp(p, "apple,dvfs-request-class")) {
		*v = n->legacy_class;
		return 0;
	}
	assert(!strcmp(p, "reg"));
	*v = n->reg;
	return 0;
}
static int of_property_read_u32_array(const struct device_node *n,
				      const char *p, u32 *v, size_t count)
{
	if (!strcmp(p, "apple,dvfs") && count == 2)
		memcpy(v, n->dvfs, 2 * sizeof(*v));
	else if (!strcmp(p, "apple,dvfs-request-levels") && count == (size_t)n->cells)
		memcpy(v, n->levels, count * sizeof(*v));
	else
		return -EINVAL;
	return 0;
}
static int of_property_count_u32_elems(const struct device_node *n,
				       const char *p)
{
	if (!strcmp(p, "apple,dvfs"))
		return 2;
	if (!strcmp(p, "apple,dvfs-request-levels"))
		return n->cells;
	if (!strcmp(p, "reg"))
		return 1;
	assert(!strcmp(p, "apple,pmp"));
	return n->pmp ? 1 : -EINVAL;
}
static int of_property_read_string(const struct device_node *n, const char *p,
				   const char **v)
{
	assert(!strcmp(p, "label"));
	*v = n->name;
	return 0;
}
static const void *of_get_property(const struct device_node *n, const char *p,
				   int *len)
{
	assert(n == &pmp_node);
	if (!strcmp(p, "apple,tunable-ptd-range")) {
		*len = sizeof(ranges);
		return ranges;
	}
	assert(!strcmp(p, "apple,tunable-soc-device"));
	*len = sizeof(devices);
	return devices;
}
static struct device_node *of_parse_phandle(const struct device_node *n,
					    const char *p, int i)
{
	assert(!i);
	if (!strcmp(p, "apple,pmp"))
		return of_node_get(n->pmp);
	assert(!strcmp(p, "apple,pmp-report"));
	return NULL;
}
static struct device_node *of_get_parent(struct device_node *n)
{
	return of_node_get(n->parent);
}
static struct device_node *next_child(struct device_node *p,
				      struct device_node *old, bool available)
{
	struct device_node *n = old ? old->sibling : p->child;
	of_node_put(old);
	while (n && available && !n->available)
		n = n->sibling;
	return of_node_get(n);
}
#define for_each_child_of_node(p, n)                \
	for ((n) = next_child(p, NULL, false); (n); \
	     (n) = next_child(p, n, false))
#define for_each_available_child_of_node(p, n) \
	for ((n) = next_child(p, NULL, true); (n); (n) = next_child(p, n, true))
static struct device_node *find_report(struct device_node *old, const char *c)
{
	of_node_put(old);
	return !old && of_device_is_compatible(&report_node, c) ?
		       of_node_get(&report_node) :
		       NULL;
}
#define for_each_compatible_node(n, t, c) \
	for ((n) = find_report(NULL, c); (n); (n) = find_report(n, c))
static void *dev_get_drvdata(struct device *d)
{
	return d->data;
}
static void platform_set_drvdata(struct platform_device *p, void *v)
{
	p->dev.data = v;
}
static void *platform_get_drvdata(struct platform_device *p)
{
	return p->dev.data;
}
static bool device_is_bound(struct device *d)
{
	(void)d;
	return false;
}
static bool device_trylock(struct device *d)
{
	(void)d;
	return false;
}
static void device_unlock(struct device *d)
{
	(void)d;
}
static void put_device(struct device *d)
{
	(void)d;
}
static struct platform_device *of_find_device_by_node(struct device_node *n)
{
	(void)n;
	return NULL;
}
struct action {
	void (*f)(void *);
	void *p;
};
static struct action actions[8];
static unsigned int action_count;
static void *allocations[8];
static unsigned int allocation_count;
static void *devm_kzalloc(struct device *d, size_t n, int g)
{
	(void)d;
	(void)g;
	void *v = calloc(1, n);
	assert(v);
	allocations[allocation_count++] = v;
	return v;
}

static void *devm_kcalloc(struct device *d, size_t n, size_t size, int g)
{
	return devm_kzalloc(d, n * size, g);
}
#define kzalloc_obj(v) calloc(1, sizeof(v))
#define kfree free
static char *kstrdup(const char *s, int g)
{
	(void)g;
	return strdup(s);
}
static int devm_add_action_or_reset(struct device *d, void (*f)(void *),
				    void *p)
{
	(void)d;
	assert(action_count < 8);
	actions[action_count++] = (struct action){ f, p };
	return 0;
}
struct resource {
	u64 start, end;
};
static int of_property_match_string(const struct device_node *n,
				    const char *p, const char *s)
{
	(void)n; (void)p; (void)s;
	return -EINVAL;
}

static struct resource report_res = { .start = 0, .end = SZ_128K - 1 };

static struct resource *platform_get_resource(struct platform_device *p,
					      unsigned int t, unsigned int i)
{
	if (p == &report_dev && t == IORESOURCE_MEM && !i)
		return &report_res;
	assert(!"T6030 reports have no ANE window");
	return NULL;
}
static struct resource *platform_get_resource_byname(struct platform_device *p,
						     unsigned int t,
						     const char *n)
{
	(void)p; (void)t; (void)n;
	assert(!"T6030 reports have no ANE window");
	return NULL;
}
static u64 resource_size(const struct resource *r)
{
	return r->end - r->start + 1;
}
static void *devm_ioremap_resource(struct device *d, struct resource *r)
{
	if (d == &report_dev.dev && r == &report_res)
		return regs;
	assert(!"T6030 reports have no ANE window");
	return NULL;
}

static void *__maybe_unused
devm_platform_ioremap_resource(struct platform_device *p, int i)
{
	assert(p == &report_dev && !i);
	return regs;
}
static const struct apple_pmp_report_offsets *
of_device_get_match_data(struct device *d);
static void apple_pmp_report_release(void *p)
{
	struct apple_pmp_report *r = p;
	list_del(&r->list);
}
static void *apple_pmp_report_debugfs;
static int apple_pmp_report_status_fops;
static const char *dev_name(struct device *d)
{
	(void)d;
	return "host-report";
}
static void *debugfs_create_file(const char *n, int mode, void *dir, void *data,
				 void *ops)
{
	(void)n;
	(void)mode;
	(void)dir;
	(void)data;
	(void)ops;
	return NULL;
}
static int of_platform_populate(struct device_node *n, void *a, void *b,
				struct device *d);
static int check_error, enable_error;
static bool hw_binds, hw_ready;
static u64 hw_ack;
static unsigned int enables, commands;
static int hw_check(struct apple_pmp_start *s, uuid_t *u)
{
	(void)s;
	memset(u, 0, sizeof(*u));
	return check_error;
}
static int hw_enable(struct apple_pmp_start *s)
{
	assert(!pmp_node.available);
	enables++;
	if (!enable_error)
		pmp_node.available = true;
	(void)s;
	return enable_error;
}
static bool hw_bound(struct apple_pmp_start *s)
{
	if (!hw_binds)
		return false;
	regs[s->rep->offsets->status / 8] = hw_ready ? 1 : 0;
	regs[s->rep->offsets->actual / 8] = hw_ack;
	return true;
}
static const struct apple_pmp_start_ops apple_pmp_start_hw_ops = { hw_check,
								   hw_enable,
								   hw_bound };
static const struct apple_pmp_start_timing apple_pmp_start_timing = { 2, 0, 2,
								      2 };
/* Native26 table admission is exercised by its separate actual-body fixture. */
static int apple_pmp_native_records(struct apple_pmp_report *rep)
{
	assert(!rep->native_pmp);
	return 0;
}

/* The extracted probe compares rep->offsets with the T6001 table and tells the AGX vote that a report came back. This harness has neither: the table is empty and
 * never matches, and the call does nothing. */
static const struct apple_pmp_report_offsets apple_pmp_offsets_t600x;
static void __attribute__((unused)) apple_pmp_agx_activity_resume(void) {}
static void __attribute__((unused)) apple_pmp_agx_publish_report(struct apple_pmp_report *rep)
{
	(void)rep;
}
static void __attribute__((unused)) apple_pmp_agx_unpublish_report(struct apple_pmp_report *rep)
{
	(void)rep;
}
/* Floor admission is covered independently by the pmp-floor fixture. */
static int pmp_floor_probe(struct apple_pmp_report *rep)
{
	(void)rep;
	return 0;
}

#include "production.h"
#if HOST_HAS_DRAM
static int devm_device_add_group(struct device *dev, const struct attribute_group *group)
{
	assert(dev == &report_dev.dev && group == &apple_pmp_dram_group);
	assert(dram_parse_calls == 1 && !dram_parse_error);
	assert(++dram_group_calls == 1 && !registered_group);
	if (!dram_group_error)
		registered_group = group;
	return dram_group_error;
}
static void check_dram_attributes(void)
{
	static const char * const names[] = {
		"type", "data_bus_width", "state_count", "max_data_rate",
		"peak_bandwidth", "bandwidth_class",
	};
	static const char * const values[] = {
		"lpddr5\n", "256\n", "4\n", "6400000000\n",
		"204800000000\n", "200000000000\n",
	};
	assert(registered_group && !strcmp(registered_group->name, "dram"));
	for (unsigned int i = 0; i < ARRAY_SIZE(names); i++) {
		struct attribute *attr = registered_group->attrs[i];
		assert(attr && !strcmp(attr->name, names[i]) && attr->mode == 0444);
		struct device_attribute *da = container_of(attr, struct device_attribute, attr);
		char buf[4096];
		assert(da->show(&report_dev.dev, da, buf) == (ssize_t)strlen(values[i]));
		assert(!strcmp(buf, values[i]));
	}
	assert(!registered_group->attrs[ARRAY_SIZE(names)]);
}
#endif
static const struct apple_pmp_report_offsets *
of_device_get_match_data(struct device *d)
{
	assert(d == &report_dev.dev);
	return &apple_pmp_offsets_t6030;
}
static int of_platform_populate(struct device_node *n, void *a, void *b,
				struct device *d)
{
	assert(n == &report_node && !a && !b && d == &report_dev.dev);
	/* Actual child probe seeds each request while PMP status is still halted. */
	for (unsigned int i = 0; i < 4; i++) {
		int r = apple_pmp_report_entry_probe(&entry_devs[i]);
		if (r)
			return r;
	}
	return 0;
}
struct overlay_entry {
	u32 reg;
	bool always_on, no_ack, deferred, irq_safe;
};
#include "overlay.h"
static void cleanup(void)
{
	for (unsigned int i = 0; i < 4; i++) {
		struct apple_pmp_report_entry *e = entry_devs[i].dev.data;
		if (e)
			apple_pmp_report_entry_free(e);
		entry_devs[i].dev.data = NULL;
	}
	while (action_count) {
		struct action a = actions[--action_count];
		a.f(a.p);
	}
	for (unsigned int i = 0; i < allocation_count; i++)
		free(allocations[i]);
	allocation_count = 0;
	assert(!report_node.refs && !pmp_node.refs);
	for (unsigned int i = 0; i < 4; i++)
		assert(!entries[i].refs);
	assert(!apple_pmp_start_mutex && !apple_pmp_reports_lock && !pending);
}
static struct apple_pmp_report *setup(void)
{
	INIT_LIST_HEAD(&apple_pmp_starts);
	INIT_LIST_HEAD(&apple_pmp_reports);
	memset(regs, 0, sizeof(regs));
	memset(ranges, 0, sizeof(ranges));
	memset(devices, 0, sizeof(devices));
	report_node =
		(struct device_node){ .name = "report",
				      .compatible = "apple,t6030-pmp-v2-report",
				      .available = true,
				      .child = &entries[0],
				      .pmp = &pmp_node };
	pmp_node = (struct device_node){ .name = "PMP",
					 .compatible = "apple,t6000-pmp-v2",
					 .uuid = true };
	for (unsigned int i = 0; i < 4; i++) {
		const struct overlay_entry *o = &overlay_entries[i];
		entries[i] = (struct device_node){
			.name = "entry",
			.compatible = "apple,t6000-pmp-v2-report-entry",
			.available = true,
			.reg = o->reg,
			.always_on = o->always_on,
			.no_ack = o->no_ack,
			.deferred = o->deferred,
			.irq_safe = o->irq_safe,
			.parent = &report_node,
			.sibling = i < 3 ? &entries[i + 1] : NULL
		};
		entry_devs[i] = (struct platform_device){
			.dev = { .of_node = &entries[i],
				 .parent = &report_dev.dev }
		};
	}
	report_dev =
		(struct platform_device){ .dev = { .of_node = &report_node } };
	put32(ranges, 10);
	put32(ranges + 4, 0x118);
	put32(ranges + 8, 4);
	put32(ranges + 32, 11);
	put32(ranges + 36, 0x11c);
	put32(ranges + 40, 4);
	for (unsigned int i = 0; i < 17; i++) {
		put32(devices + i * 0x7c, i + 1);
		if (i >= 7 && i <= 9)
			put32(devices + i * 0x7c + 8, 2);
	}
	ack_polls = 0;
	ack_follows = false;
	ack_late = 0;
	check_error = enable_error = 0;
	hw_binds = hw_ready = true;
	hw_ack = BIT_ULL(7);
	enables = commands = 0;
#if HOST_HAS_DRAM
	dram_parse_error = -ENODATA;
	dram_group_error = 0;
	dram_parse_calls = dram_group_calls = 0;
	registered_group = NULL;
#endif
	return NULL;
}
static int g15_vote(void)
{
	struct device supplier = { .of_node = &pmp_node };
	/* Scoped supplier has its first, more specific compatible as on the real DT. */
	pmp_node.compatible = "apple,t6030-pmp-v2";
	int ret = apple_pmp_report_wait_supplier_ready(&supplier, 5000);
	if (!ret)
		commands++;
	return ret;
}
#if HOST_HAS_PMP_HANDOFF
static void test_pmp_handoff(void)
{
	struct device_node pmp = {};
	struct device_node report = {};
	struct device dev = { .of_node = &report };
	struct apple_pmp_report rep = { .dev = &dev };

	assert(apple_pmp_report_pmp_handed_over(&rep));
	report.pmp = &pmp;
	assert(apple_pmp_report_pmp_handed_over(&rep));
	pmp.available = true;
	assert(!apple_pmp_report_pmp_handed_over(&rep));
	pmp.has_board_id = true;
	assert(!apple_pmp_report_pmp_handed_over(&rep));
	pmp.has_board_id = false;
	pmp.has_dram_vendor_id = true;
	assert(!apple_pmp_report_pmp_handed_over(&rep));
	pmp.has_board_id = true;
	assert(apple_pmp_report_pmp_handed_over(&rep));
	assert(pmp.refs == 0);
}
#endif

/* Exercise the non-seed path without changing the overlay's four seed entries. */
static void test_dvfs(void)
{
	u32 dvfs[] = { 0x120, 2 };
	u32 levels[] = { 0x21, 3, 0x25, 15 };
	struct device_node node = {
		.name = "engine", .reg = 11, .parent = &report_node,
		.dvfs = dvfs, .levels = levels, .cells = 4, .no_ack = true,
	};
	struct platform_device engine = {
		.dev = { .of_node = &node, .parent = &report_dev.dev },
	};
	struct device pmp = { .of_node = &pmp_node };
	struct apple_pmp_report_entry *ent;
	u64 *slot = &regs[0x10900 / 8];

	setup();
	assert(!apple_pmp_report_probe(&report_dev));
	node.cells = 3;
	assert(apple_pmp_report_entry_probe(&engine) == -EINVAL);
	node.cells = 4;
	levels[2] = 0x21;
	assert(apple_pmp_report_entry_probe(&engine) == -EINVAL);
	levels[2] = 0x25;
	node.legacy_class = 0x22;
	assert(apple_pmp_report_entry_probe(&engine) == -EINVAL);
	node.legacy_class = 0;
	dvfs[0] = 0x130;
	assert(apple_pmp_report_entry_probe(&engine) == -EINVAL);
	assert(!node.refs);
	dvfs[0] = 0x120;
	assert(!apple_pmp_report_entry_probe(&engine));
	ent = engine.dev.data;
	assert(!apple_pmp_report_entry_power_on(&ent->genpd));
	assert(!slot[0]);
	assert(!apple_pmp_report_wait_ready(&entries[0], 30000));
	assert(slot[0] == 0x200f000300000002ULL);
	assert(regs[0x1180 / 8] & BIT_ULL(11));

	/* A release while stopped must clear all lanes, leaving other slots alone. */
	ack_follows = true;
	apple_pmp_report_sleep(&pmp, false);
	assert(!apple_pmp_report_entry_power_off(&ent->genpd));
	assert(slot[0] == 0x200f000300000002ULL);
	slot[1] = 42;
	apple_pmp_report_wake(&pmp, true);
	assert(slot[0] == BIT_ULL(61) && slot[1] == 42);
	assert(!(regs[0x1180 / 8] & BIT_ULL(11)));
	apple_pmp_report_entry_free(ent);

	/* A legacy class takes its level from the second cell. */
	node.legacy_class = 0x22;
	node.levels = NULL;
	dvfs[0] = 0x12f;
	assert(!apple_pmp_report_entry_probe(&engine));
	ent = engine.dev.data;
	assert(!apple_pmp_report_entry_power_on(&ent->genpd));
	assert(slot[15] == 0x2000002000000000ULL);
	apple_pmp_report_sleep(&pmp, false);
	slot[15] = 0;
	apple_pmp_report_wake(&pmp, false);
	assert(slot[15] == 0x2000002000000000ULL);
	assert(!apple_pmp_report_entry_power_off(&ent->genpd));
	assert(slot[15] == BIT_ULL(61));
	apple_pmp_report_entry_free(ent);
	assert(!node.refs);
	cleanup();
}

int main(void)
{
#if HOST_HAS_PMP_HANDOFF
	test_pmp_handoff();
#endif
	test_dvfs();
	unsigned int cases = 1;
	(void)apple_pmp_start_init;
	(void)apple_pmp_report_wait_t6030_14;
	setup();
	assert(apple_pmp_report_probe(&report_dev) == 0);
	struct apple_pmp_report *r = report_dev.dev.data;
#if HOST_HAS_DRAM
	assert(dram_parse_calls == 1 && !dram_group_calls && !registered_group);
#endif
	/* The old passive descriptor fails the real DCP entry waiter here. */
	if (!r->start)
		assert(apple_pmp_report_wait_ready(&entries[0], 30000) == 0);
	assert(r->start);
	assert(r->start->seed ==
	       (BIT_ULL(7) | BIT_ULL(8) | BIT_ULL(9) | BIT_ULL(16)));
	assert(r->start->ack == (BIT_ULL(7) | BIT_ULL(8) | BIT_ULL(9)) &&
	       r->start->startup_ack == BIT_ULL(7));
	assert(!pmp_node.available && regs[0x10 / 8] == 0 && enables == 0);
	assert(regs[0x1180 / 8] == r->start->seed);
	assert(((struct apple_pmp_report_entry *)entry_devs[3].dev.data)
		       ->no_ack);
	/* genpd flags follow the overlay: always-on wakes, irq-safe opts in. */
	for (unsigned int i = 0; i < 4; i++) {
		const struct apple_pmp_report_entry *e = entry_devs[i].dev.data;
		assert(!!(e->genpd.flags & GENPD_FLAG_ACTIVE_WAKEUP) ==
		       overlay_entries[i].always_on);
		assert(!!(e->genpd.flags & GENPD_FLAG_IRQ_SAFE) ==
		       overlay_entries[i].irq_safe);
		/* A sleep doesn't wait for an always-on entry's acknowledgment. */
		assert(!!(r->always_on & BIT_ULL(e->id)) ==
		       overlay_entries[i].always_on);
	}
	assert(apple_pmp_report_wait_ready(&entries[0], 30000) == 0 &&
	       enables == 1 && pmp_node.available);
	assert(g15_vote() == 0 && commands == 1 && enables == 1);
	cases++;
	assert(apple_pmp_report_wait_ready(&entries[1], 3000) == -EIO);
	cases++;
	regs[0x11c0 / 8] |= BIT_ULL(8);
	assert(apple_pmp_report_wait_ready(&entries[1], 3000) == 0);
	cases++;
	assert(apple_pmp_report_wait_ready(&entries[3], 3000) == -EINVAL);
	cases++;
	unsigned int polls = ack_polls;
	struct apple_pmp_report_entry *storage = entry_devs[3].dev.data;
	assert(apple_pmp_report_entry_power_on(&storage->genpd) == 0 &&
	       ack_polls == polls);
	cases++;
	regs[0x11c0 / 8] &= ~BIT_ULL(7);
	assert(g15_vote() == -EIO && commands == 1);
	cases++;
	cleanup();
	/* Only an entry that carries apple,irq-safe becomes an IRQ-safe domain. */
	setup();
	entries[1].irq_safe = true;
	assert(apple_pmp_report_probe(&report_dev) == 0);
	for (unsigned int i = 0; i < 4; i++) {
		const struct apple_pmp_report_entry *e = entry_devs[i].dev.data;
		assert(!!(e->genpd.flags & GENPD_FLAG_IRQ_SAFE) ==
		       (i == 1 || overlay_entries[i].irq_safe));
	}
	cases++;
	cleanup();
	/* Missing display acknowledgement cannot release G15, even if bound+READY. */
	setup();
	assert(apple_pmp_report_probe(&report_dev) == 0);
	hw_ack = BIT_ULL(8);
	assert(apple_pmp_report_wait_ready(&entries[1], 3000) == -EIO);
	cases++;
	assert(g15_vote() == -EIO && commands == 0 && enables == 1);
	cases++;
	cleanup();
	setup();
	assert(apple_pmp_report_probe(&report_dev) == 0);
	hw_ready = false;
	assert(g15_vote() == -ETIMEDOUT && commands == 0);
	cases++;
	cleanup();
	setup();
	assert(apple_pmp_report_probe(&report_dev) == 0);
	hw_binds = false;
	assert(g15_vote() == -ETIMEDOUT && commands == 0);
	cases++;
	cleanup();
	setup();
	assert(apple_pmp_report_probe(&report_dev) == 0);
	check_error = -EIO;
	assert(g15_vote() == -EIO && !enables && !pmp_node.available);
	cases++;
	cleanup();
	setup();
	assert(apple_pmp_report_probe(&report_dev) == 0);
	enable_error = -EINVAL;
	assert(g15_vote() == -EINVAL && enables == 1 && !pmp_node.available);
	cases++;
	cleanup();
	setup();
	assert(apple_pmp_report_probe(&report_dev) == 0);
	regs[0x1180 / 8] = 0;
	assert(g15_vote() == -EBUSY && !enables);
	cases++;
	cleanup();
	setup();
	assert(apple_pmp_report_probe(&report_dev) == 0);
	regs[0x10 / 8] = 1;
	assert(g15_vote() == -EBUSY && !enables);
	cases++;
	cleanup();
	/* No valid handoff means no startup owner; a bound report isn't enough. */
	setup();
	pmp_node.uuid = false;
	assert(apple_pmp_report_probe(&report_dev) == 0);
	assert(!((struct apple_pmp_report *)report_dev.dev.data)->start);
	assert(g15_vote() == -ENODEV && !enables);
	cases++;
	cleanup();
	/* A drained managed owner is unavailable even while the report stays bound. */
	setup();
	assert(apple_pmp_report_probe(&report_dev) == 0);
	r = report_dev.dev.data;
#ifdef HAVE_START_BEFORE_RELEASE
	assert(action_count == 2 && actions[0].p == r->start && actions[1].p == r);
	actions[0] = actions[1];
#else
	assert(action_count == 2 && actions[1].p == r->start);
#endif
	action_count--;
	apple_pmp_start_drain(r->start);
	assert(g15_vote() == -ENODEV && commands == 0 && !enables);
	cases++;
	cleanup();
	/* Actual describe rejects malformed handoff layouts before any enable. */
	setup();
	put32(ranges + 4, 0x100);
	assert(apple_pmp_report_probe(&report_dev) == 0);
	assert(g15_vote() == -EINVAL && commands == 0 && !enables);
	cases++;
	cleanup();
	setup();
	put32(devices + 16 * 0x7c + 8, 2);
	assert(apple_pmp_report_probe(&report_dev) == 0);
	assert(g15_vote() == -EINVAL && commands == 0 && !enables);
	cases++;
	cleanup();

#if HOST_HAS_DRAM
	/* Metadata registration leaves the original managed-start graph intact. */
	setup();
	dram_parse_error = 0;
	assert(apple_pmp_report_probe(&report_dev) == 0);
	assert(dram_parse_calls == 1 && dram_group_calls == 1);
	/* Reads use cached values, even if a subsequent parse would fail. */
	dram_parse_error = -EIO;
	check_dram_attributes();
	assert(dram_parse_calls == 1 && dram_group_calls == 1);
	assert(!enables && !pmp_node.available);
	assert(g15_vote() == 0 && enables == 1 && commands == 1);
	cases++;
	cleanup();

	/* Errors must propagate before child seeding or startup ownership. */
	const int errors[] = { -EINVAL, -EPROBE_DEFER, -EIO };
	for (unsigned int i = 0; i < ARRAY_SIZE(errors); i++) {
		setup();
		dram_parse_error = errors[i];
		assert(apple_pmp_report_probe(&report_dev) == errors[i]);
		assert(dram_parse_calls == 1 && !dram_group_calls && !registered_group);
		assert(!action_count && !enables && !commands && !pending);
		assert(!regs[0x1180 / 8] && !pmp_node.available);
		cases++;
		cleanup();
	}
	setup();
	dram_parse_error = 0;
	dram_group_error = -ENOMEM;
	assert(apple_pmp_report_probe(&report_dev) == -ENOMEM);
	assert(dram_parse_calls == 1 && dram_group_calls == 1 && !registered_group);
	assert(!action_count && !enables && !commands && !pending);
	assert(!regs[0x1180 / 8] && !pmp_node.available);
	cases++;
	cleanup();
#endif

#ifdef HAVE_SLEEP_RELEASE
	/* System sleep withdraws an acknowledged request marked for it, then asserts it again. */
	setup();
	entries[1].release_sleep = true;
	assert(apple_pmp_report_probe(&report_dev) == 0);
	assert(apple_pmp_report_wait_ready(&entries[0], 30000) == 0);
	struct apple_pmp_report_entry *disp = entry_devs[0].dev.data;
	struct apple_pmp_report_entry *ext = entry_devs[1].dev.data;

	assert(ext->sleep_release && !disp->sleep_release);
	ack_follows = true;
	regs[0x11c0 / 8] = regs[0x1180 / 8];
	u64 target = regs[0x1180 / 8];

	assert(target & BIT_ULL(8));
	assert(apple_pmp_report_entry_suspend_noirq(&entry_devs[0].dev) == 0 &&
	       !disp->released && regs[0x1180 / 8] == target);
	assert(apple_pmp_report_entry_suspend_noirq(&entry_devs[1].dev) == 0);
	assert(ext->released && regs[0x1180 / 8] == (target & ~BIT_ULL(8)));
	assert(apple_pmp_report_entry_resume_noirq(&entry_devs[1].dev) == 0);
	assert(!ext->released && regs[0x1180 / 8] == target);
	cases++;
	/* A request the PMP has not acknowledged is left as it is. */
	regs[0x11c0 / 8] &= ~BIT_ULL(8);
	assert(apple_pmp_report_entry_suspend_noirq(&entry_devs[1].dev) == 0);
	assert(!ext->released && regs[0x1180 / 8] == target);
	assert(apple_pmp_report_entry_resume_noirq(&entry_devs[1].dev) == 0 &&
	       regs[0x1180 / 8] == target);
	cases++;
	/* A re-assert the PMP acknowledges late is written again, three times at most. */
	regs[0x11c0 / 8] = target;
	assert(apple_pmp_report_entry_suspend_noirq(&entry_devs[1].dev) == 0 && ext->released);
	ack_late = 2;
	assert(apple_pmp_report_entry_resume_noirq(&entry_devs[1].dev) == 0 &&
	       !ack_late && regs[0x11c0 / 8] == target);
	assert(apple_pmp_report_entry_suspend_noirq(&entry_devs[1].dev) == 0 && ext->released);
	ack_late = 5;
	assert(apple_pmp_report_entry_resume_noirq(&entry_devs[1].dev) == -ETIMEDOUT &&
	       ack_late == 2 && regs[0x1180 / 8] == target);
	cases++;
	cleanup();
#endif
	printf("PASS: %u actual overlay/probe/entry/DCP7/managed-start/supplier graph cases\n",
	       cases);
	return 0;
}
