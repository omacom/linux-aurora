/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef _ASAHI_MEMCG_SCOPE_H
#define _ASAHI_MEMCG_SCOPE_H

struct mem_cgroup;

/* Called from memacct.rs. */
struct mem_cgroup *asahi_memcg_get(void);
struct mem_cgroup *asahi_memcg_root(void);
void asahi_memcg_put(struct mem_cgroup *memcg);
struct mem_cgroup *asahi_memcg_enter(struct mem_cgroup *memcg);
void asahi_memcg_leave(struct mem_cgroup *old);

#endif
