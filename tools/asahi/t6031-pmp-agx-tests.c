// SPDX-License-Identifier: GPL-2.0-only
/*
 * Host boundaries for the extracted M3 Max (T6031/T6034) AGX request of the PMP report:
 * apple_pmp_report_t6031_gfx(), the report's word update and the soc-device
 * table lookup and validator run as written; OF lookup, the report list, locks and the
 * PTD request/acknowledge registers are host models.
 */
#include <assert.h>
#include <stddef.h>
#include <errno.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uint64_t u64;
typedef uint32_t u32;
typedef uint8_t u8;
#define __iomem
#define BIT(n) (1U << (n))
#define BIT_ULL(n) (1ULL << (n))
#define PMP_REPORT_READY 0x1
#define PMP_ANE_ID 10
#define PMP_FLOOR_READ(entry)		((entry) * 16)
#define PMP_FLOOR_UPDATE_BASE		0x10000
#define PMP_FLOOR_UPDATE(entry)		(PMP_FLOOR_UPDATE_BASE + (entry) * 8)
#define PMP_PTD_OFFSETS(_req, _ack) \
	.tgt_read = PMP_FLOOR_READ(_req), \
	.tgt_write = PMP_FLOOR_UPDATE(_req), \
	.actual = PMP_FLOOR_READ(_ack), \
	.status = PMP_FLOOR_READ(1)
#define READ_ONCE(x) (x)
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))

struct device_node {
	const char *compatible;
	const u8 *table;
	int table_len, refs;
	struct device_node *pmp;
};

struct device {
	struct device_node *of_node;
};

struct ane {
	bool reserved;
};

struct apple_pmp_start {
	u64 seed;
	bool ready;
};

struct apple_pmp_report;
struct host_list {
	struct apple_pmp_report *first;
};

#include "t6031-pmp-production-types.h"

struct apple_pmp_report {
	struct device *dev;
	struct ane ane;
	struct apple_pmp_start *start;
	const struct apple_pmp_report_offsets *offsets;
	void __iomem *base;
	int lock;
	struct apple_pmp_report *list;
	u64 shadow, known;
	bool defer, crashed;
	struct device_node *native_pmp;
};

static struct host_list apple_pmp_reports;
static struct apple_pmp_report *host_iter;
static struct apple_pmp_report *host_next(struct apple_pmp_report *it, size_t link)
{
	return *(struct apple_pmp_report **)((char *)it + link);
}

#define list_for_each_entry_rcu(it, head, member) \
	for (host_iter = (head)->first; ((it) = host_iter); \
	     host_iter = host_next(host_iter, offsetof(struct apple_pmp_report, member)))

static int rcu_depth, lock_depth, warns;
static void rcu_read_lock(void) { assert(!rcu_depth++); }
static void rcu_read_unlock(void) { assert(rcu_depth-- == 1); }
#define spin_lock_irqsave(l, f) do { (void)(l); (f) = 0; assert(!lock_depth++); } while (0)
#define spin_unlock_irqrestore(l, f) \
	do { (void)(l); (void)(f); assert(lock_depth-- == 1); } while (0)
static void host_log(int *count, const void *dev, const char *fmt, ...)
{
	(void)dev;
	(void)fmt;
	if (count)
		(*count)++;
}

#define dev_warn(dev, ...) host_log(&warns, dev, __VA_ARGS__)
#define dev_info(dev, ...) host_log(NULL, dev, __VA_ARGS__)

static u32 get_unaligned_le32(const void *p)
{
	const u8 *b = p;

	return b[0] | b[1] << 8 | (u32)b[2] << 16 | (u32)b[3] << 24;
}

static bool sram_ok;
static struct apple_pmp_report rep, rep2;
static bool apple_sleep_pmp_sram_ok(void) { return sram_ok; }
static bool of_device_is_compatible(const struct device_node *np, const char *c)
{
	return np && np->compatible && !strcmp(np->compatible, c);
}

static struct device_node *of_parse_phandle(const struct device_node *np, const char *name, int i)
{
	assert(!strcmp(name, "apple,pmp") && !i);
	if (np->pmp)
		np->pmp->refs++;
	return np->pmp;
}

static void of_node_put(struct device_node *np)
{
	if (np)
		assert(np->refs-- > 0);
}

static const void *of_get_property(const struct device_node *np, const char *name, int *len)
{
	assert(!strcmp(name, "apple,tunable-soc-device"));
	*len = np->table_len;
	return np->table;
}

/* The PTD model: request word, acknowledge word that follows it, status. */
struct ptd {
	u64 request, ack, status;
	bool ack_follows;
	/* acknowledge never reaches this value of bit 13 */
	int stuck13;
	/* the store numbered drop_at stops the firmware: no ACK, status 0 */
	int drop_at;
	/* the store numbered ignore_at is not latched */
	int ignore_at;
	int writes;
	u64 log[8];
	/* every read, and reads and stores made while the report is not live */
	int reads, dead_reads, dead_writes;
	/* after read number lose_at, *lose is set to lose_val */
	int lose_at;
	bool *lose, lose_val;
};

static struct ptd ptd;
static const struct apple_pmp_report_offsets *cur_offsets;

static bool host_dead(void)
{
	return rep.crashed || rep.defer || !sram_ok;
}

static u64 host_read(const void __iomem *addr);

static u64 readq(const void __iomem *addr)
{
	u64 val;

	ptd.dead_reads += host_dead();
	val = host_read(addr);
	if (++ptd.reads == ptd.lose_at)
		*ptd.lose = ptd.lose_val;
	return val;
}

static u64 host_read(const void __iomem *addr)
{
	unsigned long off = (unsigned long)((const char *)addr - (const char *)&ptd);

	if (off == cur_offsets->tgt_read)
		return ptd.request;
	if (off == cur_offsets->actual)
		return ptd.ack;
	if (off == cur_offsets->status)
		return ptd.status;
	assert(!"unexpected read");
	return 0;
}

static void writeq(u64 val, void __iomem *addr)
{
	unsigned long off = (unsigned long)((char *)addr - (char *)&ptd);

	assert(off == cur_offsets->tgt_write);
	assert(ptd.writes < 8);
	ptd.dead_writes += host_dead();
	ptd.log[ptd.writes++] = val;
	if (ptd.writes == ptd.ignore_at)
		return;
	if (ptd.writes == ptd.drop_at) {
		ptd.status = 0;
		ptd.ack_follows = false;
	}
	ptd.request = val;
	if (ptd.ack_follows) {
		u64 want = val & BIT_ULL(13);

		if (ptd.stuck13 >= 0 && !!want == ptd.stuck13)
			want = ptd.ack & BIT_ULL(13);
		ptd.ack = (val & ~BIT_ULL(13)) | want;
	}
}

#define readq_poll_timeout_atomic(addr, val, cond, delay, timeout) ({	\
	int __ret = -ETIMEDOUT, __i;					\
	(void)(delay);							\
	(void)(timeout);						\
	for (__i = 0; __i < 3; __i++) {					\
		(val) = readq(addr);					\
		if (cond) {						\
			__ret = 0;					\
			break;						\
		}							\
	}								\
	__ret;								\
})

#include "t6031-pmp-production.h"

#define T6031_RECORDS 35
static u8 table[T6031_RECORDS * PMP_SOC_DEVICE_SIZE];
static struct device_node pmp_node, report_node, report2_node, other_pmp;
static struct device report_dev, report2_dev;
static int cases;

/* J516C and J514M: 35 records in ID order; AGX is ID 14 (record 13) with ACK. */
static void j516c(void)
{
	unsigned int i;

	memset(table, 0, sizeof(table));
	for (i = 0; i < T6031_RECORDS; i++) {
		u8 *r = table + i * PMP_SOC_DEVICE_SIZE;

		r[0] = i + 1;
		r[8] = PMP_SOC_DEVICE_ACK;
	}
	memcpy(table + 13 * PMP_SOC_DEVICE_SIZE + 116, "AGX\0\0\0\0\0", 8);
}

static void reset(void)
{
	/* invariant of every case: no register access while the report is not live */
	assert(!ptd.dead_reads && !ptd.dead_writes);
	j516c();
	sram_ok = true;
	pmp_node = (struct device_node){ "apple,t6031-pmp-v2", table, sizeof(table), 0, NULL };
	other_pmp = (struct device_node){ "apple,t6030-pmp-v2", table, sizeof(table), 0, NULL };
	report_node = (struct device_node){ NULL, NULL, 0, 0, &pmp_node };
	report2_node = report_node;
	report_dev.of_node = &report_node;
	report2_dev.of_node = &report2_node;
	cur_offsets = &apple_pmp_offsets_t6031;
	rep = (struct apple_pmp_report){ .dev = &report_dev, .offsets = &apple_pmp_offsets_t6031,
					 .base = &ptd };
	rep2 = rep;
	rep2.dev = &report2_dev;
	apple_pmp_reports.first = &rep;
	/* display (bit 11) and storage (bit 19) on, as the start seeds them */
	ptd = (struct ptd){ .request = BIT_ULL(11) | BIT_ULL(19), .ack = BIT_ULL(11) | BIT_ULL(19),
			    .status = PMP_REPORT_READY, .ack_follows = true, .stuck13 = -1 };
	warns = 0;
	cases++;
}

/* J514M (T6034): its own report offsets and PMP compatible, the same table. */
static void j514m(void)
{
	pmp_node.compatible = "apple,t6034-pmp-v2";
	rep.offsets = &apple_pmp_offsets_t6034;
	cur_offsets = &apple_pmp_offsets_t6034;
}

static void check_untouched(void)
{
	assert(ptd.writes == 0);
	assert(rep.known == 0 && rep.shadow == 0);
	assert(!rcu_depth && !lock_depth && !pmp_node.refs && !other_pmp.refs);
}

static void expect_edge(u64 seed)
{
	/* clear first, then set, both preserving every neighbor */
	assert(ptd.writes == 2);
	assert(ptd.log[0] == (seed & ~BIT_ULL(13)));
	assert(ptd.log[1] == (seed | BIT_ULL(13)));
	assert(ptd.request == (seed | BIT_ULL(13)) && (ptd.ack & BIT_ULL(13)));
}

int main(void)
{
	u64 seed;

	/* valid J516C table: clear-then-set edge, neighbors kept */
	reset();
	seed = ptd.request;
	assert(apple_pmp_report_t6031_gfx(true) == 0);
	expect_edge(seed);
	assert(!warns && !rcu_depth && !lock_depth && !pmp_node.refs);
	assert(rep.known == BIT_ULL(13) && rep.shadow == BIT_ULL(13));

	/* valid J514M (T6034) report and PMP: the same edge */
	reset();
	j514m();
	seed = ptd.request;
	assert(apple_pmp_report_t6031_gfx(true) == 0);
	expect_edge(seed);
	assert(!warns && !rcu_depth && !lock_depth && !pmp_node.refs);
	assert(rep.known == BIT_ULL(13) && rep.shadow == BIT_ULL(13));

	/* A report with startup complete also admits the non-seed AGX request. */
	reset();
	rep.start = &(struct apple_pmp_start){ .ready = true };
	seed = ptd.request;
	assert(apple_pmp_report_t6031_gfx(true) == 0);
	expect_edge(seed);

	/* firmware already seeded bit 13: the edge is still produced */
	reset();
	ptd.request |= BIT_ULL(13);
	ptd.ack |= BIT_ULL(13);
	seed = ptd.request;
	assert(apple_pmp_report_t6031_gfx(true) == 0);
	expect_edge(seed);

	/* neighbor-bit preservation with a dense word */
	reset();
	ptd.request = ~BIT_ULL(13);
	ptd.ack = ptd.request;
	assert(apple_pmp_report_t6031_gfx(true) == 0);
	expect_edge(~BIT_ULL(13));
	assert(ptd.request == ~0ULL);

	/* disable: one clear, no set */
	reset();
	ptd.request |= BIT_ULL(13);
	ptd.ack |= BIT_ULL(13);
	assert(apple_pmp_report_t6031_gfx(false) == 0);
	assert(ptd.writes == 1 && ptd.log[0] == (BIT_ULL(11) | BIT_ULL(19)));

	/* AGX found by name at another record: that record's request bit */
	reset();
	memcpy(table + 13 * PMP_SOC_DEVICE_SIZE + 116, "GFX\0\0\0\0\0", 8);
	memcpy(table + 20 * PMP_SOC_DEVICE_SIZE + 116, "AGX\0\0\0\0\0", 8);
	seed = ptd.request;
	assert(apple_pmp_report_t6031_gfx(true) == 0);
	assert(ptd.writes == 2 && ptd.log[0] == (seed & ~BIT_ULL(20)) &&
	       ptd.log[1] == (seed | BIT_ULL(20)));
	assert(rep.known == BIT_ULL(20) && rep.shadow == BIT_ULL(20) && !warns);

	/* no record named AGX, or two */
	reset();
	memcpy(table + 13 * PMP_SOC_DEVICE_SIZE + 116, "GFX\0\0\0\0\0", 8);
	assert(apple_pmp_report_t6031_gfx(true) == -EINVAL);
	check_untouched();
	reset();
	memcpy(table + 20 * PMP_SOC_DEVICE_SIZE + 116, "AGX\0\0\0\0\0", 8);
	assert(apple_pmp_report_t6031_gfx(true) == -EINVAL);
	check_untouched();

	/* AGX record without ACK */
	reset();
	table[13 * PMP_SOC_DEVICE_SIZE + 8] = 0;
	assert(apple_pmp_report_t6031_gfx(true) == -EINVAL);
	check_untouched();

	/* AGX record out of ID order */
	reset();
	table[13 * PMP_SOC_DEVICE_SIZE] = 15;
	table[14 * PMP_SOC_DEVICE_SIZE] = 14;
	assert(apple_pmp_report_t6031_gfx(true) == -EINVAL);
	check_untouched();

	/* truncated tables: record 13 missing, partial record, empty */
	reset();
	pmp_node.table_len = 13 * PMP_SOC_DEVICE_SIZE;
	assert(apple_pmp_report_t6031_gfx(true) == -EINVAL);
	check_untouched();
	reset();
	pmp_node.table_len = 14 * PMP_SOC_DEVICE_SIZE - 1;
	assert(apple_pmp_report_t6031_gfx(true) == -EINVAL);
	check_untouched();
	reset();
	pmp_node.table = NULL;
	pmp_node.table_len = 0;
	assert(apple_pmp_report_t6031_gfx(true) == -EINVAL);
	check_untouched();

	/* supplier is not an M3 Max PMP, or no supplier */
	reset();
	report_node.pmp = &other_pmp;
	assert(apple_pmp_report_t6031_gfx(true) == -EINVAL);
	check_untouched();
	reset();
	report_node.pmp = NULL;
	assert(apple_pmp_report_t6031_gfx(true) == -EINVAL);
	check_untouched();

	/* PMP not READY */
	reset();
	ptd.status = 0;
	assert(apple_pmp_report_t6031_gfx(true) == -EAGAIN);
	check_untouched();
	reset();
	ptd.status = PMP_REPORT_READY | 0x2;
	assert(apple_pmp_report_t6031_gfx(true) == -EAGAIN);
	check_untouched();

	/* two T6031 reports: ambiguous */
	reset();
	rep.list = &rep2;
	assert(apple_pmp_report_t6031_gfx(true) == -ENODEV);
	check_untouched();

	/* a T6031 and a T6034 report: ambiguous */
	reset();
	rep.list = &rep2;
	rep2.offsets = &apple_pmp_offsets_t6034;
	assert(apple_pmp_report_t6031_gfx(true) == -ENODEV);
	check_untouched();

	/* no report bound, or only another SoC's report */
	reset();
	apple_pmp_reports.first = NULL;
	assert(apple_pmp_report_t6031_gfx(true) == -ENODEV);
	check_untouched();
	{
		static const struct apple_pmp_report_offsets other = { 0 };

		reset();
		rep.offsets = &other;
		assert(apple_pmp_report_t6031_gfx(true) == -ENODEV);
		check_untouched();
	}

	/* enable whose set is never acknowledged: rolled back to clear */
	reset();
	ptd.stuck13 = 1;
	seed = ptd.request;
	assert(apple_pmp_report_t6031_gfx(true) == -ETIMEDOUT);
	assert(ptd.writes == 3);
	assert(ptd.log[0] == seed && ptd.log[1] == (seed | BIT_ULL(13)) && ptd.log[2] == seed);
	assert(!(ptd.request & BIT_ULL(13)) && !(rep.shadow & BIT_ULL(13)));
	assert(!warns && !pmp_node.refs);

	/* clear never acknowledged: no set, cleanup clear is attempted and reported */
	reset();
	ptd.request |= BIT_ULL(13);
	ptd.ack |= BIT_ULL(13);
	ptd.stuck13 = 0;
	assert(apple_pmp_report_t6031_gfx(true) == -ETIMEDOUT);
	assert(ptd.writes == 2 && !(ptd.log[0] & BIT_ULL(13)) && !(ptd.log[1] & BIT_ULL(13)));
	assert(warns == 1 && !rcu_depth && !lock_depth && !pmp_node.refs);

	/* PD1: READY with software deferral: retryable, nothing written or recorded */
	reset();
	rep.defer = true;
	assert(apple_pmp_report_t6031_gfx(true) == -EAGAIN);
	check_untouched();

	/* PMP SRAM not usable (sleep transition): retryable, no register touched */
	reset();
	sram_ok = false;
	assert(apple_pmp_report_t6031_gfx(true) == -EAGAIN);
	check_untouched();

	/* PD2: firmware stops at the set store: never success without the set ACK */
	reset();
	ptd.drop_at = 2;
	seed = ptd.request;
	assert(apple_pmp_report_t6031_gfx(true) == -EIO);
	assert(ptd.writes == 3 && ptd.log[1] == (seed | BIT_ULL(13)) && ptd.log[2] == seed);
	assert(!(ptd.request & BIT_ULL(13)) && !(ptd.ack & BIT_ULL(13)));
	assert(!warns && !rcu_depth && !lock_depth && !pmp_node.refs);

	/* PD3: set unacknowledged, rollback store ignored: original error, state reported */
	reset();
	ptd.stuck13 = 1;
	ptd.ignore_at = 3;
	assert(apple_pmp_report_t6031_gfx(true) == -ETIMEDOUT);
	assert(ptd.writes == 3 && (ptd.request & BIT_ULL(13)) && !(ptd.ack & BIT_ULL(13)));
	assert(warns == 1 && !rcu_depth && !lock_depth && !pmp_node.refs);

	/* PD3, then a disable whose clear is ignored: REQ13 high under a low ACK fails */
	reset();
	ptd.stuck13 = 1;
	ptd.ignore_at = 3;
	assert(apple_pmp_report_t6031_gfx(true) == -ETIMEDOUT);
	ptd.stuck13 = -1;
	ptd.ignore_at = 4;
	assert(apple_pmp_report_t6031_gfx(false) == -EIO);
	assert(ptd.writes == 4 && (ptd.request & BIT_ULL(13)) && !(ptd.ack & BIT_ULL(13)));
	assert(warns == 1 && !rcu_depth && !lock_depth && !pmp_node.refs);

	/* PD3, then an enable whose clear is ignored: no set store, rollback clears */
	reset();
	ptd.stuck13 = 1;
	ptd.ignore_at = 3;
	assert(apple_pmp_report_t6031_gfx(true) == -ETIMEDOUT);
	ptd.stuck13 = -1;
	ptd.ignore_at = 4;
	assert(apple_pmp_report_t6031_gfx(true) == -EIO);
	assert(ptd.writes == 5 && !(ptd.log[3] & BIT_ULL(13)) && !(ptd.log[4] & BIT_ULL(13)));
	assert(!(ptd.request & BIT_ULL(13)) && !(ptd.ack & BIT_ULL(13)));
	assert(warns == 1 && !rcu_depth && !lock_depth && !pmp_node.refs);

	/* crashed firmware, stale READY, REQ/ACK already low: refused before any access */
	reset();
	rep.crashed = true;
	assert(apple_pmp_report_t6031_gfx(false) == -EAGAIN);
	check_untouched();
	assert(ptd.reads == 0);
	reset();
	rep.crashed = true;
	assert(apple_pmp_report_t6031_gfx(true) == -EAGAIN);
	check_untouched();
	assert(ptd.reads == 0);

	/*
	 * The report stops being live mid-handshake. Reads of a full enable:
	 * 1 entry status; the clear's store: 2 request, 3 running status, 4 ACK
	 * poll; 5-7 its confirmation; the set: 8-10 and 11-13 likewise.
	 */
	{
		static const struct { int at; bool *what; bool val; int writes; } lose[] = {
			{ 1, &sram_ok, false, 0 },	/* after the entry status */
			{ 5, &sram_ok, false, 1 },	/* inside the clear's confirmation */
			{ 7, &rep.crashed, true, 1 },	/* between the two steps */
			{ 10, &rep.crashed, true, 2 },	/* at the set's ACK */
			{ 11, &rep.defer, true, 2 },	/* inside the set's confirmation */
		};
		unsigned int i;

		for (i = 0; i < ARRAY_SIZE(lose); i++) {
			reset();
			ptd.lose_at = lose[i].at;
			ptd.lose = lose[i].what;
			ptd.lose_val = lose[i].val;
			assert(apple_pmp_report_t6031_gfx(true) == -EAGAIN);
			assert(ptd.reads == lose[i].at && ptd.writes == lose[i].writes);
			/* no rollback was attempted, and that is reported */
			assert(warns == 1 && !rcu_depth && !lock_depth && !pmp_node.refs);
			assert(!ptd.dead_reads && !ptd.dead_writes);
		}
	}

	/* a full enable reads exactly the 13 words above */
	reset();
	assert(apple_pmp_report_t6031_gfx(true) == 0);
	assert(ptd.reads == 13 && ptd.writes == 2);

	reset();
	printf("t6031-pmp-agx: %d cases passed\n", cases - 1);
	return 0;
}
