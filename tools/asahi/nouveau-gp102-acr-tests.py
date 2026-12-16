#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Execute the GP102 WPR layout and patch routines against a checked shadow."""

import argparse
from pathlib import Path
import subprocess

NV = Path(__file__).resolve().parents[2] / "drivers/gpu/drm/nouveau"
MUTATIONS = {
    "whole-wpr": ("nvkm_memory_size(acr->wpr) >> 1", "nvkm_memory_size(acr->wpr)"),
    "short-bld": ("lsb.tail.bl_data_size < lsfw->func->bld_size", "false"),
    "wrap-bld": ("(u64)lsb.tail.bl_data_off +", "lsb.tail.bl_data_off +"),
    "late-sentinel": ("i == GP102_ACR_MAX_LSF", "false"),
}

HEAD = r"""
#include <assert.h>
#include <errno.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int64_t s64;
struct nvkm_subdev;
#define __aligned(x) __attribute__((aligned(x)))
#define __packed __attribute__((packed))
#include <nvfw/acr.h>
#define ALIGN(x, a) (((x) + (a) - 1) & ~((a) - 1))
#define IS_ALIGNED(x, a) (((x) & ((a) - 1)) == 0)
#define wpr_header_v1_dump(...) ((void)0)
#define lsb_header_v1_dump(...) ((void)0)
#define list_for_each_entry(v, list, field) for (v = *(list); v; v = v->next)

struct nvkm_acr;
struct funcs {
    u32 bld_size;
    bool bld_write;
    void (*bld_patch)(struct nvkm_acr *, u32, s64);
};
struct nvkm_acr_lsfw {
    struct nvkm_acr_lsfw *next;
    struct funcs *func;
    u32 id, bl_data_size;
    struct { u32 size; } img;
    struct { u32 lsb, img, bld; } offset;
};
struct nvkm_acr {
    u8 *wpr;
    struct nvkm_acr_lsfw *lsfw;
};

static u8 shadow[0x40000];
static u32 limit, calls, expected;
#define nvkm_memory_size(m) ((u64)limit * 2)
static void nvkm_robj(u8 *mem, u32 off, void *dst, u32 size)
{
    assert(!(off & 3) && (u64)off + size <= limit);
    memcpy(dst, mem + off, size);
}
static void patch(struct nvkm_acr *acr, u32 off, s64 adjust)
{
    assert(off == expected && adjust == -8);
    assert((u64)off + acr->lsfw->func->bld_size <= limit);
    calls++;
}
"""

TESTS = r"""
static struct funcs ops = { .bld_write = true, .bld_patch = patch };
static struct nvkm_acr_lsfw fw = { .id = 7, .func = &ops, .img.size = 1024 };
static struct nvkm_acr acr = { .wpr = shadow, .lsfw = &fw };

static void check(u32 index, u32 lsb_off, u32 bld_off, u32 bld_len, int want)
{
    struct wpr_header_v1 hdr = { .falcon_id = fw.id, .lsb_offset = lsb_off };
    struct lsb_header_v1 lsb = { .tail = { .bl_data_off = bld_off, .bl_data_size = bld_len } };
    u32 end = WPR_HEADER_V1_FALCON_ID_INVALID;

    memset(shadow, 0, sizeof(shadow));
    memcpy(shadow + index * sizeof(hdr), &hdr, sizeof(hdr));
    memcpy(shadow + (index + 1) * sizeof(hdr), &end, sizeof(end));
    if ((u64)lsb_off + sizeof(lsb) <= sizeof(shadow))
        memcpy(shadow + lsb_off, &lsb, sizeof(lsb));
    calls = 0;
    expected = bld_off;
    assert(gp102_acr_wpr_patch(&acr, -8) == want);
    assert(calls == (want == 0));
}

int main(void)
{
    const u32 sizes[] = { sizeof(struct loader_config_v1), sizeof(struct flcn_bl_dmem_desc_v1),
                          sizeof(struct flcn_bl_dmem_desc_v2) };
    _Static_assert(sizeof(struct wpr_header_v1) == 24, "WPR header");
    _Static_assert(sizeof(struct lsb_header_v1) == 240, "LSB header");
    for (unsigned i = 0; i < sizeof(sizes) / sizeof(*sizes); i++) {
        ops.bld_size = sizes[i];
        limit = gp102_acr_wpr_layout(&acr);
        assert(fw.offset.lsb == 0x300 && fw.offset.img == 0x1000);
        assert(fw.offset.bld == 0x1400 && limit == 0x1500);
        check(0, fw.offset.lsb, fw.offset.bld, fw.bl_data_size, 0);
        check(10, 0x300, limit - sizes[i], sizes[i], 0);
        check(11, 0x300, 0x1400, 256, -EIO);
        check(0, 0x300, 0x1400, sizes[i] - 1, -EIO);
        check(0, 0x300, 0x1400, 260, -EIO);
        check(0, 0x300, 0x1401, sizes[i], -EIO);
        check(0, 0x300, UINT32_MAX - 3, 256, -EIO);
        check(0, 0x300, 0x1400, UINT32_MAX, -EIO);
        check(0, 0x301, 0x1400, 256, -EIO);
        check(0, limit - sizeof(struct lsb_header_v1) + 4, 0x1400, 256, -EIO);
        check(0, UINT32_MAX - 3, 0x1400, 256, -EIO);
        limit = sizeof(struct wpr_header_v1) - 1;
        check(0, 0x300, 0x1400, 256, -EIO);
    }
    return 0;
}
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--mutation", choices=MUTATIONS)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    body = (NV / "nvkm/subdev/acr/gp102.c").read_text()
    code = body[body.index("#define GP102_ACR_MAX_LSF"):body.index("int\ngp102_acr_wpr_build_lsb(")]
    code += body[body.index("u32\ngp102_acr_wpr_layout("):body.index("int\ngp102_acr_wpr_parse(")]
    if args.mutation:
        old, new = MUTATIONS[args.mutation]
        if old not in code:
            raise ValueError("missing mutation target")
        code = code.replace(old, new, 1)
    flcn = (NV / "include/nvfw/flcn.h").read_text().replace("#include <core/os.h>", "")
    src = args.out / "acr.c"
    src.write_text(HEAD + flcn + code + TESTS)
    for cc in ("clang", "gcc"):
        exe = args.out / ("acr-" + cc)
        cmd = [cc, "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-O1",
               "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
               "-I", NV / "include", src, "-o", exe]
        if subprocess.run(cmd).returncode or subprocess.run([exe]).returncode:
            return 1
    print("GP102 ACR layout and WPR shadow checks passed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
