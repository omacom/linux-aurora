/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * Included by sleep.c: a board's full power-state lists, read from the ADT at the probe.
 *
 * aura keeps the ADT that iBoot handed over in the /reserved-memory phram node labelled
 * "adt". Its /arm-io/pmgr "ps-regs" holds (reg index, offset, mask) triples: bit k of the
 * mask marks the power word at offset + 8 * k of that reg as the OS's. The tree iBoot hands
 * over is not the restore image's: it leaves out the blocks a board doesn't have or leaves
 * to firmware (J773g, 27.2: 123 of the restore image's 158 words in "ps", 18 of its 20 in
 * "ps-aon"), so the board's own tree is read, not a list per SoC.
 */

#include "adt-sysfs-internal.h"

/* "ps-regs": a (reg index, offset, mask) triple of u32s, a bit per word, words 8 apart */
#define SLEEP_ADT_PS_TRIPLE	12
#define SLEEP_ADT_PS_STRIDE	8

/* An ADT node: its properties, all inside the tree, and where its first child starts. */
struct sleep_adt_node {
	const u8 *props;
	u32 nprops;
	u32 nchildren;
	size_t children;
};

static int sleep_adt_node(const u8 *adt, size_t size, size_t pos, struct sleep_adt_node *n)
{
	u32 i, len;

	if (pos > size || size - pos < APPLE_ADT_HEADER_SIZE)
		return -EINVAL;
	n->nprops = get_unaligned_le32(adt + pos);
	n->nchildren = get_unaligned_le32(adt + pos + sizeof(u32));
	if (n->nprops > APPLE_ADT_MAX_PROPS || n->nchildren > APPLE_ADT_MAX_CHILDREN)
		return -E2BIG;
	pos += APPLE_ADT_HEADER_SIZE;
	n->props = adt + pos;
	for (i = 0; i < n->nprops; i++) {
		if (size - pos < APPLE_ADT_PROP_HDR_SIZE)
			return -EINVAL;
		len = get_unaligned_le32(adt + pos + APPLE_ADT_PROP_NAME_SIZE) &
		      APPLE_ADT_PROP_SIZE_MASK;
		pos += APPLE_ADT_PROP_HDR_SIZE;
		if (size - pos < ALIGN((size_t)len, APPLE_ADT_ALIGN))
			return -EINVAL;
		pos += ALIGN((size_t)len, APPLE_ADT_ALIGN);
	}
	n->children = pos;

	return 0;
}

/* @name's value in @n and its length, or NULL. As aura, the first of that name. */
static const u8 *sleep_adt_prop(const struct sleep_adt_node *n, const char *name, u32 *len)
{
	const u8 *p = n->props;
	u32 i, l;

	for (i = 0; i < n->nprops; i++) {
		l = get_unaligned_le32(p + APPLE_ADT_PROP_NAME_SIZE) & APPLE_ADT_PROP_SIZE_MASK;
		if (!strncmp((const char *)p, name, APPLE_ADT_PROP_NAME_SIZE)) {
			*len = l;
			return p + APPLE_ADT_PROP_HDR_SIZE;
		}
		p += APPLE_ADT_PROP_HDR_SIZE + ALIGN((size_t)l, APPLE_ADT_ALIGN);
	}

	return NULL;
}

/* Past the node at *@pos and everything under it: its children follow its properties. */
static int sleep_adt_skip(const u8 *adt, size_t size, size_t *pos)
{
	struct sleep_adt_node n;
	unsigned long owed = 1;
	int ret;

	while (owed) {
		ret = sleep_adt_node(adt, size, *pos, &n);
		if (ret)
			return ret;
		*pos = n.children;
		owed = owed - 1 + n.nchildren;
	}

	return 0;
}

/* @parent's child named @name */
static int sleep_adt_child(const u8 *adt, size_t size, const struct sleep_adt_node *parent,
			   const char *name, struct sleep_adt_node *child)
{
	size_t pos = parent->children, want = strlen(name) + 1;
	const u8 *v;
	u32 i, len;
	int ret;

	for (i = 0; i < parent->nchildren; i++) {
		ret = sleep_adt_node(adt, size, pos, child);
		if (ret)
			return ret;
		v = sleep_adt_prop(child, "name", &len);
		if (v && len >= want && !memcmp(v, name, want))
			return 0;
		ret = sleep_adt_skip(adt, size, &pos);
		if (ret)
			return ret;
	}

	return -ENOENT;
}

static int sleep_adt_u32(const struct sleep_adt_node *n, const char *name, u32 *val)
{
	const u8 *v;
	u32 len;

	v = sleep_adt_prop(n, name, &len);
	if (!v || len != sizeof(u32))
		return -EINVAL;
	*val = get_unaligned_le32(v);

	return 0;
}

/* One or two little-endian cells */
static u64 sleep_adt_cells(const u8 *p, u32 cells)
{
	return cells == 2 ? get_unaligned_le64(p) : cells ? get_unaligned_le32(p) : 0;
}

/* An /arm-io reg as the CPU sees it: through the first of /arm-io's ranges holding it. */
static u64 sleep_adt_translate(const u8 *ranges, u32 len, u32 ac, u32 pac, u32 sc, u64 addr,
			       u64 size)
{
	size_t entry = sizeof(u32) * (ac + pac + sc);
	u64 child, parent, csize;
	size_t i;

	for (i = 0; ranges && i + entry <= len; i += entry) {
		child = sleep_adt_cells(ranges + i, ac);
		parent = sleep_adt_cells(ranges + i + sizeof(u32) * ac, pac);
		csize = sleep_adt_cells(ranges + i + sizeof(u32) * (ac + pac), sc);
		if (addr >= child && addr + size <= child + csize)
			return addr - child + parent;
	}

	return addr;
}

/*
 * Every power word /arm-io/pmgr "ps-regs" marks, as an offset into the one of @res that holds
 * it: @count[r] words for @res[r], written to @words[r] in ADT order (only counted where
 * @words[r] is NULL). A malformed tree, a word outside every @res or a word twice is an error.
 */
static int sleep_adt_ps_words(const u8 *adt, size_t size, const struct resource *res,
			      unsigned int nres, u32 *const *words, unsigned int *count)
{
	struct sleep_adt_node root, armio, pmgr;
	const u8 *reg, *ps, *ranges;
	u32 ac, sc, pac, rlen, plen, glen = 0;
	unsigned int i, k, r;
	int ret;

	ret = sleep_adt_node(adt, size, 0, &root);
	if (!ret)
		ret = sleep_adt_child(adt, size, &root, "arm-io", &armio);
	if (!ret)
		ret = sleep_adt_child(adt, size, &armio, "pmgr", &pmgr);
	if (ret)
		return ret;
	if (sleep_adt_u32(&root, "#address-cells", &pac) ||
	    sleep_adt_u32(&armio, "#address-cells", &ac) ||
	    sleep_adt_u32(&armio, "#size-cells", &sc) ||
	    ac < 1 || ac > 2 || pac < 1 || pac > 2 || sc > 2)
		return -EINVAL;
	reg = sleep_adt_prop(&pmgr, "reg", &rlen);
	ps = sleep_adt_prop(&pmgr, "ps-regs", &plen);
	if (!reg || !ps)
		return -ENOENT;
	if (!plen || plen % SLEEP_ADT_PS_TRIPLE)
		return -EINVAL;
	ranges = sleep_adt_prop(&armio, "ranges", &glen);

	memset(count, 0, nres * sizeof(*count));
	for (i = 0; i < plen / SLEEP_ADT_PS_TRIPLE; i++) {
		const u8 *t = ps + i * SLEEP_ADT_PS_TRIPLE;
		u32 idx = get_unaligned_le32(t), off = get_unaligned_le32(t + 4);
		u32 mask = get_unaligned_le32(t + 8);
		size_t cell = sizeof(u32) * (ac + sc);
		u64 base, bsize;

		if ((u64)idx * cell + cell > rlen)
			return -EINVAL;
		base = sleep_adt_cells(reg + idx * cell, ac);
		bsize = sleep_adt_cells(reg + idx * cell + sizeof(u32) * ac, sc);
		base = sleep_adt_translate(ranges, glen, ac, pac, sc, base, bsize);

		for (k = 0; k < BITS_PER_TYPE(mask); k++) {
			u64 pa = base + off + (u64)SLEEP_ADT_PS_STRIDE * k;
			u32 w;

			if (!(mask & BIT(k)))
				continue;
			for (r = 0; r < nres; r++)
				if (pa >= res[r].start && pa + sizeof(u32) - 1 <= res[r].end)
					break;
			if (r == nres)
				return -ERANGE;
			w = pa - res[r].start;
			if (words[r]) {
				if (sleep_ps_find(words[r], count[r], w) >= 0)
					return -EEXIST;
				words[r][count[r]] = w;
			}
			count[r]++;
		}
	}

	return 0;
}

/* aura's copy of the ADT: the /reserved-memory phram node labelled "adt" */
static int sleep_adt_find(struct resource *res)
{
	struct device_node *rmem, *np;
	const char *label;
	int ret = -ENODEV;

	rmem = of_find_node_by_path("/reserved-memory");
	if (!rmem)
		return -ENODEV;
	for_each_child_of_node(rmem, np) {
		if (!of_device_is_available(np) || !of_device_is_compatible(np, "phram") ||
		    of_property_read_string(np, "label", &label) || strcmp(label, "adt"))
			continue;
		if (!of_address_to_resource(np, 0, res) &&
		    resource_size(res) >= APPLE_ADT_HEADER_SIZE &&
		    resource_size(res) <= APPLE_ADT_MAX_SIZE)
			ret = 0;
		of_node_put(np);
		break;
	}
	of_node_put(rmem);

	return ret;
}

/* The DT resources the ADT's words are offsets into, in the order of the lists */
static const char *const sleep_adt_ps_names[] = { "ps", "ps-aon" };

/*
 * Fills each list the SoC leaves empty with every word @adt (@size bytes, NULL when there is no
 * ADT) marks in that one of @res. A tree that can't be read, or that marks no word for such a
 * list, leaves the list empty and refuses deep sleep only: the driver stays bound, and s2idle
 * reads no list. A failed allocation is the only error.
 */
static int sleep_adt_ps_lists(struct apple_sleep *s, const u8 *adt, size_t size,
			      const struct resource *res)
{
	struct apple_sleep_words *lists[] = { &s->ps_all, &s->ps_aon_all };
	unsigned int count[ARRAY_SIZE(sleep_adt_ps_names)];
	u32 *words[ARRAY_SIZE(sleep_adt_ps_names)] = {};
	unsigned int i;
	int ret;

	ret = adt ? sleep_adt_ps_words(adt, size, res, ARRAY_SIZE(lists), words, count) : -ENODEV;
	for (i = 0; !ret && i < ARRAY_SIZE(lists); i++) {
		if (lists[i]->count)
			continue;
		if (!count[i]) {
			ret = -ENODATA;
			break;
		}
		words[i] = devm_kcalloc(s->dev, count[i], sizeof(u32), GFP_KERNEL);
		if (!words[i])
			return -ENOMEM;
	}
	if (!ret)
		ret = sleep_adt_ps_words(adt, size, res, ARRAY_SIZE(lists), words, count);
	if (ret) {
		s->ps_unread = true;
		dev_warn(s->dev, "no power words from the ADT's /arm-io/pmgr ps-regs (%pe): deep sleep is refused, s2idle is unaffected\n",
			 ERR_PTR(ret));
		return 0;
	}

	for (i = 0; i < ARRAY_SIZE(lists); i++) {
		if (!words[i])
			continue;
		lists[i]->offset = words[i];
		lists[i]->count = count[i];
		dev_info(s->dev, "%u power words in %s, from the ADT\n", count[i],
			 sleep_adt_ps_names[i]);
	}

	return 0;
}

/*
 * The board's full lists: the SoC's, and on a SoC with ps_adt each one its table leaves
 * empty is every word the ADT marks in that block ("ps", then "ps-aon").
 */
static int apple_sleep_ps_lists(struct apple_sleep *s)
{
	struct resource res[ARRAY_SIZE(sleep_adt_ps_names)], adt_res;
	struct device_node *np = s->dev->of_node;
	void *adt = NULL;
	unsigned int i;
	int ret;

	s->ps_all = s->soc->ps_all;
	s->ps_aon_all = s->soc->ps_aon_all;
	if (!s->soc->ps_adt)
		return 0;

	for (i = 0; i < ARRAY_SIZE(sleep_adt_ps_names); i++) {
		ret = of_property_match_string(np, "reg-names", sleep_adt_ps_names[i]);
		if (ret >= 0)
			ret = of_address_to_resource(np, ret, &res[i]);
		if (ret)
			return dev_err_probe(s->dev, ret, "no %s registers\n",
					     sleep_adt_ps_names[i]);
	}
	if (!sleep_adt_find(&adt_res))
		adt = memremap(adt_res.start, resource_size(&adt_res), MEMREMAP_WB);
	ret = sleep_adt_ps_lists(s, adt, adt ? resource_size(&adt_res) : 0, res);
	if (adt)
		memunmap(adt);

	return ret;
}
