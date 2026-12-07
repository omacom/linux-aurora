// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * The memory cgroup of a GPU client, for kernel objects allocated on its
 * behalf (memacct.rs). Their pages are charged to the active memory cgroup
 * wherever they are populated, an ioctl of another process or a kernel
 * thread among them.
 */

#include <linux/memcontrol.h>
#include <linux/sched.h>
#include <linux/sched/mm.h>

#include "memcg_scope.h"

/* The current task's memory cgroup, referenced; NULL without memory cgroups. */
struct mem_cgroup *asahi_memcg_get(void)
{
	return get_mem_cgroup_from_mm(current->mm);
}

/*
 * The root memory cgroup, which device-wide objects a client's ioctl allocates are charged to;
 * NULL without memory cgroups.
 */
struct mem_cgroup *asahi_memcg_root(void)
{
#ifdef CONFIG_MEMCG
	return root_mem_cgroup;
#else
	return NULL;
#endif
}

void asahi_memcg_put(struct mem_cgroup *memcg)
{
	mem_cgroup_put(memcg);
}

/* Makes @memcg the one new pages are charged to; returns the previous one. */
struct mem_cgroup *asahi_memcg_enter(struct mem_cgroup *memcg)
{
	return set_active_memcg(memcg);
}

void asahi_memcg_leave(struct mem_cgroup *old)
{
	set_active_memcg(old);
}
