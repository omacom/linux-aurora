// SPDX-License-Identifier: GPL-2.0
/*
 * Confine the kernel's executable code to a fixed physical window.
 *
 * On Apple-silicon machines whose boot firmware arms a CTXR (code text execute
 * range) on the secondary CPUs, privileged code may only be fetched from inside
 * that hardware window. To run the kernel at EL2 rather than dropping it to EL1,
 * every executable physical page must live inside one such window: the static
 * image (placed there by the bootloader) and every run-time executable
 * allocation (modules, BPF, kprobes, ftrace).
 *
 * This file owns the arm64 end of that contract:
 *   - it learns the window from the device tree (/chosen/aurora,ctxr-exec-window,
 *     emitted by the bootloader) or the command line (ctxr_exec_window=, used
 *     for VM/simulated bring-up),
 *   - reserves it from memblock and checks the image fits,
 *   - carves the memory still free when it was reserved into a gen_pool and
 *     hands it to the generic execmem confinement core, and
 *   - provides the page-table sweep that the verifier uses to prove, in a VM
 *     without real CTXR hardware, that no EL1-executable mapping escapes.
 */

#define pr_fmt(fmt) "ctxr-execmem: " fmt

#include <linux/crash_dump.h>
#include <linux/efi.h>
#include <linux/execmem.h>
#include <linux/genalloc.h>
#include <linux/kasan.h>
#include <linux/kernel.h>
#include <linux/memblock.h>
#include <linux/mm.h>
#include <linux/of_fdt.h>
#include <linux/sizes.h>
#include <linux/string.h>
#include <linux/types.h>

#include <asm/cacheflush.h>
#include <asm/cpufeature.h>
#include <asm/ctxr_execmem.h>
#include <asm/memory.h>
#include <asm/pgtable.h>
#include <asm/pgtable-hwdef.h>
#include <asm/sections.h>
#include <asm/virt.h>

static phys_addr_t ctxr_base __initdata;
static phys_addr_t ctxr_size __initdata;
static bool ctxr_enforce __initdata = true;
static bool ctxr_active __initdata;
/* What the executable pool will get, known as soon as the window is reserved. */
static u64 ctxr_pool_bytes __ro_after_init;
static bool ctxr_hold_cpus __initdata;

/* Read with the MMU off by cores entering init_kernel_el. */
u32 ctxr_stay_el2 __section(".mmuoff.data.read");

/*
 * Free, linear-mapped RAM inside the window, snapshotted just before the
 * window is reserved. Anything already reserved at that point (the kernel
 * image, the device tree, an initrd, /reserved-memory and memreserve entries,
 * firmware or loader regions) and any hole or no-map region is excluded, so
 * the executable pool can never hand out memory something else owns.
 */
#define CTXR_MAX_FREE		64
static struct {
	phys_addr_t start;
	phys_addr_t end;
} ctxr_free[CTXR_MAX_FREE] __initdata;
static int ctxr_nr_free __initdata;

/* From the command line. A size of 0 means none was given. */
static phys_addr_t ctxr_cmd_base __initdata;
static phys_addr_t ctxr_cmd_size __initdata;

/* A page-aligned base and size, neither of them 0, that don't wrap. */
static bool __init ctxr_window_valid(phys_addr_t base, phys_addr_t size)
{
	return base && size && PAGE_ALIGNED(base) && PAGE_ALIGNED(size) &&
	       base + size > base;
}

/* ctxr_exec_window=<size>@<base> */
static int __init ctxr_exec_window_param(char *arg)
{
	phys_addr_t base, size;
	char *p, *end;

	if (!arg)
		goto bad;
	size = memparse(arg, &end);
	if (end == arg || *end != '@')
		goto bad;
	p = end + 1;
	base = memparse(p, &end);
	if (end == p || *end || !ctxr_window_valid(base, size))
		goto bad;

	ctxr_cmd_base = base;
	ctxr_cmd_size = size;
	return 0;

bad:
	pr_warn("ignoring ctxr_exec_window=%s\n", arg ?: "");
	return 0;
}
early_param("ctxr_exec_window", ctxr_exec_window_param);

static int __init ctxr_exec_enforce_param(char *arg)
{
	if (kstrtobool(arg, &ctxr_enforce))
		pr_warn("ignoring ctxr_exec_enforce=%s\n", arg ?: "");
	return 0;
}
early_param("ctxr_exec_enforce", ctxr_exec_enforce_param);

/* 1 for a window, 0 for none, -EINVAL for one that can't be used as given. */
static int __init ctxr_parse_dt(phys_addr_t *base, phys_addr_t *size)
{
	unsigned long chosen;
	const __be32 *prop;
	int len;

	chosen = of_get_flat_dt_subnode_by_name(of_get_flat_dt_root(), "chosen");
	if ((long)chosen < 0)
		return 0;

	/* <base_hi base_lo size_hi size_lo> */
	prop = of_get_flat_dt_prop(chosen, "aurora,ctxr-exec-window", &len);
	if (!prop)
		return 0;
	if (len != 4 * sizeof(__be32))
		return -EINVAL;

	*base = ((u64)be32_to_cpu(prop[0]) << 32) | be32_to_cpu(prop[1]);
	*size = ((u64)be32_to_cpu(prop[2]) << 32) | be32_to_cpu(prop[3]);
	return ctxr_window_valid(*base, *size) ? 1 : -EINVAL;
}

/* Returns how much the pool would get, in whole pages. */
static phys_addr_t __init ctxr_snapshot_free(phys_addr_t base, phys_addr_t size)
{
	phys_addr_t start, end, wend = base + size, usable = 0;
	u64 i;

	ctxr_nr_free = 0;
	for_each_free_mem_range(i, NUMA_NO_NODE, MEMBLOCK_NONE, &start, &end,
				NULL) {
		if (start >= wend)
			break;
		start = max(start, base);
		end = min(end, wend);
		if (start >= end)
			continue;
		if (ctxr_nr_free == CTXR_MAX_FREE) {
			pr_warn("more than %d free ranges in the window; ignoring the rest\n",
				CTXR_MAX_FREE);
			break;
		}
		ctxr_free[ctxr_nr_free].start = start;
		ctxr_free[ctxr_nr_free].end = end;
		ctxr_nr_free++;
		if (round_down(end, PAGE_SIZE) > PAGE_ALIGN(start))
			usable += round_down(end, PAGE_SIZE) - PAGE_ALIGN(start);
	}

	return usable;
}

/* Reserve a window. False, with the reason logged, if it can't work. */
static bool __init ctxr_establish(phys_addr_t base, phys_addr_t size)
{
	phys_addr_t img_start = __pa_symbol(_text), img_end = __pa_symbol(_end);
	phys_addr_t usable;
	phys_addr_t dram_start = memblock_start_of_DRAM();
	phys_addr_t dram_end = memblock_end_of_DRAM();

	if (img_start < base || img_end > base + size) {
		pr_err("kernel image [%pa, %pa) does not fit window [%pa, +%llu MiB)\n",
		       &img_start, &img_end, &base,
		       (unsigned long long)(size >> 20));
		return false;
	}

	if (base < dram_start || base + size > dram_end) {
		pr_err("window [%pa, +%llu MiB) is not within DRAM\n",
		       &base, (unsigned long long)(size >> 20));
		return false;
	}

	/*
	 * Must run before the window is reserved, or every range looks taken.
	 * The pool is built after the secondaries start, so check it now.
	 */
	usable = ctxr_snapshot_free(base, size);
	if (!usable) {
		pr_err("window has no free space for executable allocations\n");
		return false;
	}

	if (memblock_reserve(base, size)) {
		pr_err("failed to reserve window [%pa, +%llu MiB)\n",
		       &base, (unsigned long long)(size >> 20));
		return false;
	}

	execmem_confine_set_window(base, size);

	ctxr_base = base;
	ctxr_size = size;
	ctxr_pool_bytes = usable;
	ctxr_active = true;

	pr_info("reserved exec window [%pa, +%llu MiB), %s\n",
		&base, (unsigned long long)(size >> 20),
		ctxr_enforce ? "enforcing" : "reporting");
	return true;
}

/*
 * A reserved-memory node whose init fails goes back to memblock, which can leave a
 * hole in the window for memblock_free_all() to release.
 */
void __init ctxr_exec_keep_reserved(void)
{
	if (ctxr_active)
		memblock_reserve(ctxr_base, ctxr_size);
}

/*
 * The secondaries are confined to a window this kernel can't use, so they
 * can't run it. The boot CPU isn't confined and carries on alone.
 */
static void __init ctxr_hold_secondaries(const char *why)
{
	ctxr_hold_cpus = true;
	pr_err("%s: keeping the secondary CPUs offline\n", why);
}

bool __init ctxr_exec_secondaries_held(void)
{
	return ctxr_hold_cpus;
}

void __init ctxr_exec_reserve(void)
{
	phys_addr_t base = 0, size = 0;
	int dt = ctxr_parse_dt(&base, &size);
	bool cmd = ctxr_cmd_size;

	/*
	 * A command-line window and a device-tree window take the same EL2 and
	 * hold checks: a core confined to the firmware's window can't run this
	 * kernel from outside it, whichever supplied the bounds. The whole
	 * device-tree window must be reserved, or the part the kernel doesn't
	 * use reaches the page allocator and EL0 stalls on it on a confined
	 * core. So a command-line window can only replace the device-tree one
	 * when it is identical; a different one (a sub-window, say) is ignored.
	 */
	if (is_kdump_kernel() && (dt || cmd)) {
		/*
		 * A crash kernel runs on the boot CPU only, from ordinary memory.
		 * The confined secondaries stay parked in the crashed kernel,
		 * whose window holds that kernel's code, not this one's.
		 */
		ctxr_hold_cpus = true;
		pr_info("crash kernel: running on the boot CPU, outside the window\n");
	} else if (dt < 0) {
		ctxr_hold_secondaries("malformed aurora,ctxr-exec-window");
	} else if (dt || cmd) {
		if (!is_kernel_in_hyp_mode()) {
			ctxr_hold_secondaries("window given but the kernel is not at EL2");
		} else if (cmd && dt &&
			   (ctxr_cmd_base != base || ctxr_cmd_size != size)) {
			pr_warn("ignoring ctxr_exec_window=; using the device-tree window\n");
			if (!ctxr_establish(base, size))
				ctxr_hold_secondaries("unusable window");
		} else if (cmd) {
			if (!ctxr_establish(ctxr_cmd_base, ctxr_cmd_size))
				ctxr_hold_secondaries("unusable ctxr_exec_window=");
		} else if (!ctxr_establish(base, size)) {
			ctxr_hold_secondaries("unusable window");
		}
	}

	/*
	 * Secondaries and resuming CPUs read ctxr_stay_el2 with the MMU off, so
	 * set it on every boot (0 when no window is active) and clean it to the
	 * PoC here, before any secondary is released. The boot CPU never reads
	 * it. See init_kernel_el.
	 */
	WRITE_ONCE(ctxr_stay_el2, ctxr_active && is_kernel_in_hyp_mode());
	dcache_clean_inval_poc((unsigned long)&ctxr_stay_el2,
			       (unsigned long)&ctxr_stay_el2 + sizeof(ctxr_stay_el2));
}

static void __init ctxr_pool_add_gap(struct gen_pool *pool, phys_addr_t from,
				     phys_addr_t to)
{
	from = PAGE_ALIGN(from);
	to = round_down(to, PAGE_SIZE);
	if (to <= from)
		return;

	if (gen_pool_add_virt(pool, (unsigned long)__va(from), from, to - from,
			      NUMA_NO_NODE))
		pr_err("failed to add [%pa, %pa) to the pool\n", &from, &to);
}

bool __init ctxr_exec_execmem_setup(void)
{
	struct gen_pool *pool;
	int i;

	if (!ctxr_active)
		return false;

	pool = gen_pool_create(PAGE_SHIFT, NUMA_NO_NODE);
	if (!pool)
		goto fail;

	/*
	 * Only memory that was free before the window was reserved joins the
	 * pool; the image and everything else already reserved stays out.
	 */
	for (i = 0; i < ctxr_nr_free; i++)
		ctxr_pool_add_gap(pool, ctxr_free[i].start, ctxr_free[i].end);

	if (!gen_pool_size(pool) || execmem_confine_init(pool, ctxr_enforce))
		goto fail;

	pr_info("executable pool: %zu MiB usable in %d range(s) of a %llu MiB window (%llu MiB already reserved)\n",
		gen_pool_size(pool) >> 20, ctxr_nr_free,
		(unsigned long long)(ctxr_size >> 20),
		(unsigned long long)((ctxr_size - gen_pool_size(pool)) >> 20));
	return true;

fail:
	/* Only an allocation failure gets here, and confined CPUs are running. */
	panic("ctxr-execmem: cannot build the executable pool\n");
}

u64 ctxr_exec_pool_bytes(void)
{
	return ctxr_pool_bytes;
}

bool __init ctxr_exec_window_reserved(void)
{
	return ctxr_active;
}

/*
 * True if a window is active and the kernel mapping for @addr resolves to a
 * physical page outside it: a CTXR fetch refusal, not ordinary non-exec memory.
 * Walks the kernel page tables; safe to call from the fault path.
 */
bool ctxr_exec_fetch_outside_window(unsigned long addr)
{
	pgd_t *pgdp;
	p4d_t *p4dp, p4d;
	pud_t *pudp, pud;
	pmd_t *pmdp, pmd;
	pte_t *ptep, pte;
	unsigned long pfn;

	if (!execmem_confine_active())
		return false;

	pgdp = pgd_offset_k(addr);
	if (pgd_none(READ_ONCE(*pgdp)))
		return false;
	p4dp = p4d_offset(pgdp, addr);
	p4d = READ_ONCE(*p4dp);
	if (p4d_none(p4d))
		return false;
	pudp = pud_offset(p4dp, addr);
	pud = READ_ONCE(*pudp);
	if (pud_none(pud))
		return false;
	if (pud_leaf(pud)) {
		pfn = pud_pfn(pud) + ((addr & ~PUD_MASK) >> PAGE_SHIFT);
		goto out;
	}
	pmdp = pmd_offset(pudp, addr);
	pmd = READ_ONCE(*pmdp);
	if (pmd_none(pmd))
		return false;
	if (pmd_leaf(pmd)) {
		pfn = pmd_pfn(pmd) + ((addr & ~PMD_MASK) >> PAGE_SHIFT);
		goto out;
	}
	ptep = pte_offset_kernel(pmdp, addr);
	pte = READ_ONCE(*ptep);
	if (!pte_valid(pte))
		return false;
	pfn = pte_pfn(pte);
out:
	return !execmem_confine_pfn_in_window(pfn);
}

/*
 * A core enforcing the window can't fetch firmware code outside it, and
 * efi_rts_wq can run on any core. Misaligned code also makes the misaligned
 * regions after it executable, wherever they are.
 */
bool __init ctxr_exec_efi_runtime_ok(void)
{
	efi_memory_desc_t *md;

	if (!IS_ENABLED(CONFIG_EFI) || !ctxr_active)
		return true;

	for_each_efi_memory_desc(md) {
		phys_addr_t start = md->phys_addr;
		phys_addr_t end = start + (md->num_pages << EFI_PAGE_SHIFT);

		if (md->type != EFI_RUNTIME_SERVICES_CODE)
			continue;
		if (start >= ctxr_base && end <= ctxr_base + ctxr_size &&
		    PAGE_ALIGNED(start) && PAGE_ALIGNED(end))
			continue;

		pr_warn("EFI runtime services off: firmware code [%pa, %pa) is outside the window or misaligned\n",
			&start, &end);
		return false;
	}

	return true;
}

/*
 * Page-table sweep used by the confinement verifier. For every privileged
 * (PXN-clear) executable leaf in the kernel and EFI page tables, count it and
 * flag any whose physical output lies outside the window. This is what stands
 * in, in a VM, for the hardware CTXR fault.
 */
struct ctxr_verify {
	phys_addr_t base;
	phys_addr_t end;
	unsigned long nr_exec;
	unsigned long violations;
	bool table_pxn_ok;
};

static void ctxr_check_leaf(struct ctxr_verify *v, unsigned long addr,
			    pteval_t val, phys_addr_t leaf_size)
{
	phys_addr_t pa, last;

	if (!(val & PTE_VALID))
		return;
	if (val & PTE_PXN)		/* not executable at EL1/EL2 */
		return;

	v->nr_exec++;

	pa = PFN_PHYS(pte_pfn(__pte(val)));
	last = pa + leaf_size - 1;
	if (pa < v->base || last >= v->end) {
		v->violations++;
		pr_warn("EL1-exec mapping va %#lx -> phys [%pa, %pa] outside window\n",
			addr, &pa, &last);
	}
}

#if defined(CONFIG_KASAN_GENERIC) || defined(CONFIG_KASAN_SW_TAGS)
static void ctxr_check_kasan_shadow(struct ctxr_verify *v, unsigned long addr)
{
	pteval_t val = pte_val(kasan_early_shadow_pte[0]);

	if ((val & (PTE_VALID | PTE_PXN)) == PTE_VALID)
		ctxr_check_leaf(v, addr, val, PAGE_SIZE);
}
#endif

static void ctxr_walk_pte(struct ctxr_verify *v, pmd_t pmd,
			  unsigned long addr, unsigned long end)
{
	pte_t *ptep = (pte_t *)pmd_page_vaddr(pmd) + pte_index(addr);

	for (;;) {
		pteval_t val = pte_val(ptep_get(ptep));

		if ((val & (PTE_VALID | PTE_PXN)) == PTE_VALID)
			ctxr_check_leaf(v, addr, val, PAGE_SIZE);
		if (addr >= end - PAGE_SIZE)
			break;
		addr += PAGE_SIZE;
		ptep++;
	}
}

static void ctxr_walk_pmd(struct ctxr_verify *v, pud_t *pudp, pud_t pud,
			  unsigned long addr, unsigned long end)
{
#ifndef __PAGETABLE_PMD_FOLDED
	pmd_t *pmdp = pud_pgtable(pud) + pmd_index(addr);
#else
	pmd_t *pmdp = pmd_offset(pudp, addr);
#endif
	unsigned long next;

	do {
		pmd_t pmd = pmdp_get(pmdp);

		next = pmd_addr_end(addr, end);
		if (pmd_none(pmd))
			continue;
#if defined(CONFIG_KASAN_GENERIC) || defined(CONFIG_KASAN_SW_TAGS)
		if (pmd_table(pmd) &&
		    pmd_page(pmd) == virt_to_page(lm_alias(kasan_early_shadow_pte))) {
			ctxr_check_kasan_shadow(v, addr);
			continue;
		}
#endif
		if (pmd_leaf(pmd)) {
			if ((pmd_val(pmd) & (PTE_VALID | PTE_PXN)) == PTE_VALID)
				ctxr_check_leaf(v, addr, pmd_val(pmd), PMD_SIZE);
		} else if (pmd_table(pmd) &&
			   !(v->table_pxn_ok && (pmd_val(pmd) & PMD_TABLE_PXN))) {
			ctxr_walk_pte(v, pmd, addr, next);
		}
	} while (pmdp++, addr = next, addr != end);
}

static void ctxr_walk_pud(struct ctxr_verify *v, p4d_t *p4dp,
			  unsigned long addr, unsigned long end)
{
	pud_t *pudp = pud_offset(p4dp, addr);
	unsigned long next;

	do {
		pud_t pud = pudp_get(pudp);

		next = pud_addr_end(addr, end);
		if (pud_none(pud))
			continue;
#if CONFIG_PGTABLE_LEVELS > 2 && \
	(defined(CONFIG_KASAN_GENERIC) || defined(CONFIG_KASAN_SW_TAGS))
		if (pud_table(pud) &&
		    pud_page(pud) == virt_to_page(lm_alias(kasan_early_shadow_pmd))) {
			ctxr_check_kasan_shadow(v, addr);
			continue;
		}
#endif
		if (pud_leaf(pud)) {
			if ((pud_val(pud) & (PTE_VALID | PTE_PXN)) == PTE_VALID)
				ctxr_check_leaf(v, addr, pud_val(pud), PUD_SIZE);
		} else if (pud_table(pud) &&
			   !(v->table_pxn_ok && (pud_val(pud) & PUD_TABLE_PXN))) {
			ctxr_walk_pmd(v, pudp, pud, addr, next);
		}
	} while (pudp++, addr = next, addr != end);
}

static void ctxr_walk_p4d(struct ctxr_verify *v, pgd_t *pgdp,
			  unsigned long addr, unsigned long end)
{
	p4d_t *p4dp = p4d_offset(pgdp, addr);
	unsigned long next;

	do {
		p4d_t p4d = p4dp_get(p4dp);

		next = p4d_addr_end(addr, end);
		if (p4d_none(p4d))
			continue;
#if CONFIG_PGTABLE_LEVELS > 3 && \
	(defined(CONFIG_KASAN_GENERIC) || defined(CONFIG_KASAN_SW_TAGS))
		if (pgtable_l4_enabled() &&
		    p4d_page(p4d) == virt_to_page(lm_alias(kasan_early_shadow_pud))) {
			ctxr_check_kasan_shadow(v, addr);
			continue;
		}
#endif
		if (v->table_pxn_ok && pgtable_l4_enabled() &&
		    (p4d_val(p4d) & P4D_TABLE_PXN))
			continue;
		ctxr_walk_pud(v, p4dp, addr, next);
	} while (p4dp++, addr = next, addr != end);
}

static void ctxr_walk_mm(struct ctxr_verify *v, struct mm_struct *mm,
			 unsigned long start, unsigned long end)
{
	pgd_t *pgdp;
	unsigned long addr = start, next;

	if (start >= end)
		return;

	get_online_mems();
	mmap_write_lock(mm);
	if (mm != &init_mm)
		mmap_write_lock_nested(&init_mm, SINGLE_DEPTH_NESTING);

	pgdp = pgd_offset(mm, addr);
	do {
		pgd_t pgd = pgdp_get(pgdp);

		next = pgd_addr_end(addr, end);
		if (pgd_none(pgd))
			continue;
#if CONFIG_PGTABLE_LEVELS > 4 && \
	(defined(CONFIG_KASAN_GENERIC) || defined(CONFIG_KASAN_SW_TAGS))
		if (pgtable_l5_enabled() &&
		    pgd_page(pgd) == virt_to_page(lm_alias(kasan_early_shadow_p4d))) {
			ctxr_check_kasan_shadow(v, addr);
			continue;
		}
#endif
		if (v->table_pxn_ok && pgtable_l5_enabled() &&
		    (pgd_val(pgd) & PGD_TABLE_PXN))
			continue;
		ctxr_walk_p4d(v, pgdp, addr, next);
	} while (pgdp++, addr = next, addr != end);

	if (mm != &init_mm)
		mmap_write_unlock(&init_mm);
	mmap_write_unlock(mm);
	put_online_mems();
}

unsigned long execmem_confine_arch_verify(phys_addr_t base, phys_addr_t size,
					  unsigned long *nr_exec)
{
	struct ctxr_verify v = {
		.base = base,
		.end = base + size,
		/*
		 * Enabling FEAT_S1PIE or FEAT_S1POE disables hierarchical
		 * table permissions, so PXNTable (bit 59) is ignored by
		 * hardware on those CPUs.
		 */
		.table_pxn_ok = !cpus_have_final_cap(ARM64_HAS_S1PIE) &&
				!system_supports_poe(),
	};

	ctxr_walk_mm(&v, &init_mm, _PAGE_OFFSET(vabits_actual), ~0UL);

	/* EFI runtime code has its own page tables, at user addresses. */
	if (efi_enabled(EFI_RUNTIME_SERVICES))
		ctxr_walk_mm(&v, &efi_mm, 0, TASK_SIZE_64);

	if (nr_exec)
		*nr_exec = v.nr_exec;
	return v.violations;
}
