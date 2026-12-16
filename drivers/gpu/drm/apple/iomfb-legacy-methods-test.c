// SPDX-License-Identifier: GPL-2.0-only
/* Included by the 13.3 IOMFB backend shared by firmware 13.5. */
#include <kunit/test.h>
#include <linux/iommu.h>
#include <linux/mm.h>

#define IOMFB_LEGACY_PIODMA_SLOTS	4

struct iomfb_legacy_piodma_dom {
	struct iommu_domain domain;
	unsigned long iova[IOMFB_LEGACY_PIODMA_SLOTS];
	size_t size[IOMFB_LEGACY_PIODMA_SLOTS];
	bool used[IOMFB_LEGACY_PIODMA_SLOTS];
	unsigned int map_calls;
	unsigned int unmap_calls;
};

static int iomfb_legacy_piodma_map_pages(struct iommu_domain *domain,
					 unsigned long iova, phys_addr_t paddr,
					 size_t pgsize, size_t pgcount,
					 int prot, gfp_t gfp, size_t *mapped)
{
	struct iomfb_legacy_piodma_dom *dom =
		container_of(domain, struct iomfb_legacy_piodma_dom, domain);
	size_t len = pgsize * pgcount;
	unsigned int i;
	int free_slot = -1;

	dom->map_calls++;
	for (i = 0; i < IOMFB_LEGACY_PIODMA_SLOTS; i++) {
		if (!dom->used[i]) {
			if (free_slot < 0)
				free_slot = i;
			continue;
		}
		if (iova < dom->iova[i] + dom->size[i] &&
		    dom->iova[i] < iova + len)
			return -EEXIST;
	}
	if (free_slot < 0)
		return -ENOMEM;

	dom->used[free_slot] = true;
	dom->iova[free_slot] = iova;
	dom->size[free_slot] = len;
	*mapped = len;
	return 0;
}

static size_t iomfb_legacy_piodma_unmap_pages(struct iommu_domain *domain,
					      unsigned long iova, size_t pgsize,
					      size_t pgcount,
					      struct iommu_iotlb_gather *gather)
{
	struct iomfb_legacy_piodma_dom *dom =
		container_of(domain, struct iomfb_legacy_piodma_dom, domain);
	size_t len = pgsize * pgcount;
	unsigned int i;

	dom->unmap_calls++;
	for (i = 0; i < IOMFB_LEGACY_PIODMA_SLOTS; i++) {
		if (dom->used[i] && dom->iova[i] == iova && dom->size[i] == len) {
			dom->used[i] = false;
			return len;
		}
	}
	return 0;
}

static const struct iommu_domain_ops iomfb_legacy_piodma_ops = {
	.map_pages = iomfb_legacy_piodma_map_pages,
	.unmap_pages = iomfb_legacy_piodma_unmap_pages,
};

static void iomfb_legacy_piodma_tracks_mapping(struct kunit *test)
{
	const unsigned int order = get_order(SZ_16K);
	struct iomfb_legacy_piodma_dom *dom;
	struct apple_dcp *dcp;
	struct device *dev;
	struct page *page;
	struct sg_table sgt = {};
	unsigned int cycle;

	dev = kunit_kzalloc(test, sizeof(*dev), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dev);
	dcp = kunit_kzalloc(test, sizeof(*dcp), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dcp);
	dom = kunit_kzalloc(test, sizeof(*dom), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dom);
	page = alloc_pages(GFP_KERNEL | __GFP_ZERO, order);
	KUNIT_ASSERT_NOT_NULL(test, page);

	if (sg_alloc_table(&sgt, 1, GFP_KERNEL)) {
		__free_pages(page, order);
		KUNIT_FAIL_AND_ABORT(test, "sg_alloc_table failed");
	}
	sg_set_page(sgt.sgl, page, SZ_16K, 0);

	dom->domain.type = IOMMU_DOMAIN_UNMANAGED;
	dom->domain.pgsize_bitmap = SZ_16K;
	dom->domain.ops = &iomfb_legacy_piodma_ops;

	dcp->dev = dev;
	dcp->iommu_dom = &dom->domain;
	set_bit(0, dcp->memdesc_map);

	for (cycle = 0; cycle < 4; cycle++) {
		struct dcp_mem_descriptor *memdesc = &dcp->memdesc[1];
		struct dcp_map_buf_req map_req = { .buffer = 1 };
		struct dcp_map_buf_resp_v13_3 map_resp = {};
		struct dcp_unmap_buf_resp unmap_req = {
			.buffer = 1,
			.dva = 0xfbd40000,
		};
		unsigned int maps_before, unmaps_before;

		set_bit(1, dcp->memdesc_map);
		memdesc->buf = page_address(page);
		memdesc->dva = 0xfbd40000;
		memdesc->size = SZ_16K;
		memdesc->map = sgt;
		memdesc->piodma_mapped = false;

		KUNIT_EXPECT_TRUE(test, dcpep_map_piodma(dcp, &map_req, &map_resp));
		KUNIT_EXPECT_EQ(test, map_resp.dva, (u64)0xfbd40000);
		KUNIT_EXPECT_TRUE(test, memdesc->piodma_mapped);

		/* Duplicate map on an already-mapped descriptor is rejected. */
		maps_before = dom->map_calls;
		KUNIT_EXPECT_FALSE(test, dcpep_map_piodma(dcp, &map_req, &map_resp));
		KUNIT_EXPECT_EQ(test, dom->map_calls, maps_before);

		KUNIT_EXPECT_TRUE(test, dcpep_unmap_piodma(dcp, &unmap_req));
		KUNIT_EXPECT_FALSE(test, memdesc->piodma_mapped);

		/* Unmap on a non-mapped descriptor does not touch page tables. */
		unmaps_before = dom->unmap_calls;
		KUNIT_EXPECT_FALSE(test, dcpep_unmap_piodma(dcp, &unmap_req));
		KUNIT_EXPECT_EQ(test, dom->unmap_calls, unmaps_before);

		clear_bit(1, dcp->memdesc_map);
	}

	sg_free_table(&sgt);
	__free_pages(page, order);
}

static void iomfb_legacy_required_methods(struct kunit *test)
{
	static const enum dcpep_method required[] = {
		dcpep_start_signal,
		dcpep_set_digital_out_mode,
		dcpep_swap_start,
		dcpep_swap_submit,
		dcpep_set_power_state,
	};
	char empty[sizeof(dcp_methods[0].tag)] = {};
	unsigned int i, j;

	for (i = 0; i < ARRAY_SIZE(required); i++) {
		const struct dcp_method_entry *entry = &dcp_methods[required[i]];

		KUNIT_EXPECT_NOT_NULL(test, entry->name);
		KUNIT_EXPECT_MEMNEQ(test, entry->tag, empty, sizeof(entry->tag));
		for (j = 0; j < i; j++)
			KUNIT_EXPECT_MEMNEQ(test, entry->tag, dcp_methods[required[j]].tag,
					    sizeof(entry->tag));
	}
}

static struct kunit_case iomfb_legacy_methods_cases[] = {
	KUNIT_CASE(iomfb_legacy_required_methods),
	KUNIT_CASE(iomfb_legacy_piodma_tracks_mapping),
	{}
};

static struct kunit_suite iomfb_legacy_methods_suite = {
	.name = "apple-iomfb-legacy-methods",
	.test_cases = iomfb_legacy_methods_cases,
};

kunit_test_suite(iomfb_legacy_methods_suite);
